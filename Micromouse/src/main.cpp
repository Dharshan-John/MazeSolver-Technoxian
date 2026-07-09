// ================================================================
//  MAZE SOLVER — Technoxian 8×8  (25×25 cm cells)
//
//  BUTTON FLOW:
//    Press 1 → Calibrate (keep still, 3 blinks = done, LED solid)
//    Press 2 → Training run (explore + return home)
//    Press 3 → Final run (speed run with known map)
//    During any run: button = STOP. Crashes = recover + continue.
//
//  WIFI DASHBOARD (active from power-on):
//    ESP32 creates AP: "MazeSolver" / password: "maze1234"
//    Connect phone/laptop → open http://192.168.4.1
//    Live sensors, tunable params, test actions, save to flash.
//
//  CALIBRATION AT THE VENUE (all from the dashboard, ~2 min):
//    1. "Init Sensors"      — or press D4. Boots ToF + gyro (2 s,
//                             keep still). Gyro offset saved to flash.
//    2. "Cal Gyro"          — full 3 s gyro recal any time. Auto-saved.
//    3. "Cal Trim"          — place in a straight corridor. Drives
//                             1.5 cells OPEN-LOOP, measures L/R ticks,
//                             auto-computes + saves motor trim.
//    4. "Cal WallStop"      — place robot at the exact spot it should
//                             stop before a front wall. Captures the
//                             front ToF reading + saves.
//    5. "Drive Cell" ± Cell MM — nudge cell length until one cell
//                             lands dead-centre. Hit "Save to Flash".
//    All cal actions auto-save. Params survive power cycles.
// ================================================================

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <Preferences.h>
#include "pins.h"
#include "config.h"
#include "robot.h"
#include "motor.h"
#include "encoders.h"
#include "sensors.h"
#include "maze.h"
#include "floodfill.h"

// ── Runtime parameters (tunable via dashboard, saved to flash) ────
static float g_cellMM      = Config::CELL_MM;
static int   g_turnPWM     = Config::TURN_PWM;
static float g_turnAngle   = Config::TURN_ANGLE;   // feed-forward turn target (dashboard)
static int   g_explorePWM  = Config::EXPLORE_PWM;
static int   g_sprintPWM   = 180;   // conservative default
static float g_wallStopMM  = Config::WALL_STOP_MM;
static float g_decelMM     = Config::DECEL_MM;
// g_motorTrimRight   is in motors.cpp  (extern float)
// g_wallThresholdMM  is in sensors.cpp (extern float)

static Preferences prefs;

template<typename T> static T clampT(T v, T lo, T hi){ return v<lo?lo:(v>hi?hi:v); }

// Sanity-clamp everything loaded from flash — a corrupt or stale value
// must never produce an undrivable robot.
static void loadParams() {
    prefs.begin("maze", true);
    g_cellMM          = clampT(prefs.getFloat("cell",    Config::CELL_MM),        150.0f, 300.0f);
    g_turnPWM         = clampT(prefs.getInt  ("turnpwm", Config::TURN_PWM),        50,    200);
    g_turnAngle       = clampT(prefs.getFloat("turnang", Config::TURN_ANGLE),      80.0f, 100.0f);
    g_explorePWM      = clampT(prefs.getInt  ("explpwm", Config::EXPLORE_PWM),     60,    200);
    g_sprintPWM       = clampT(prefs.getInt  ("sprint",  180),                     80,    255);
    g_wallStopMM      = clampT(prefs.getFloat("wstop",   Config::WALL_STOP_MM),    40.0f, 150.0f);
    g_decelMM         = clampT(prefs.getFloat("decel",   Config::DECEL_MM),         0.0f, 150.0f);
    g_motorTrimRight  = clampT(prefs.getFloat("trim",    Config::MOTOR_TRIM_RIGHT), 0.70f, 1.30f);
    g_wallThresholdMM = clampT(prefs.getFloat("wallth",  Config::WALL_THRESHOLD),  100.0f, 240.0f);
    // Gyro offset from the last calibration — restored so a power cycle
    // at the venue doesn't need a full recal (resetHeading() re-trims
    // before every move anyway).
    Sensors::setGyroOffset((int16_t)prefs.getInt("gzoff", 0));
    prefs.end();
}
static void saveParams() {
    prefs.begin("maze", false);
    prefs.putFloat("cell",   g_cellMM);
    prefs.putInt  ("turnpwm",g_turnPWM);
    prefs.putFloat("turnang",g_turnAngle);
    prefs.putInt  ("explpwm",g_explorePWM);
    prefs.putInt  ("sprint", g_sprintPWM);
    prefs.putFloat("wstop",  g_wallStopMM);
    prefs.putFloat("decel",  g_decelMM);
    prefs.putFloat("trim",   g_motorTrimRight);
    prefs.putFloat("wallth", g_wallThresholdMM);
    prefs.putInt  ("gzoff",  Sensors::getGyroOffset());
    prefs.end();
}

// ── Constants ─────────────────────────────────────────────────────
static const int MAZE_SIZE = Config::MAZE_N;   // 8 or 16 — set in config.h
static const char* DIR_NAME[4] = {"NORTH","EAST","SOUTH","WEST"};
static const int8_t DX[4] = { 0, 1, 0,-1 };
static const int8_t DY[4] = { 1, 0,-1, 0 };

// ── State ─────────────────────────────────────────────────────────
enum RunState { WAIT_CAL, WAIT_TRAIN, TRAINING, WAIT_RUN, FINAL_RUN, STOPPED, DONE };
static RunState         state     = WAIT_CAL;
static int              posX=0, posY=0;
static robot::Direction facing    = robot::NORTH;
static int              stepCount = 0;
static bool             foundGoal = false;
static String           dashLog   = "";   // latest message shown on dashboard
static String           dashErr   = "";   // persistent error banner (ToF fail etc.)
static float            g_lastTurnDeg = 0.0f;  // last measured turn magnitude (dashboard readout)

static const char* stateStr() {
    switch(state){
        case WAIT_CAL:   return "WAIT_CAL";
        case WAIT_TRAIN: return "WAIT_TRAIN";
        case TRAINING:   return "TRAINING";
        case WAIT_RUN:   return "WAIT_RUN";
        case FINAL_RUN:  return "FINAL_RUN";
        case STOPPED:    return "STOPPED";
        case DONE:       return "DONE";
        default:         return "?";
    }
}

// ── Helpers ───────────────────────────────────────────────────────
inline bool isAtGoal(int x,int y){
    return x>=Config::GOAL_LO && x<=Config::GOAL_HI &&
           y>=Config::GOAL_LO && y<=Config::GOAL_HI;
}
inline bool isAtHome(int x,int y){ return x==0&&y==0; }
inline int  relTurnSteps(robot::Direction n){ return ((int)n-(int)facing+4)%4; }

static bool buttonPressed() {
    if (digitalRead(Pins::BUTTON)!=LOW) return false;
    delay(50);
    if (digitalRead(Pins::BUTTON)!=LOW) return false;
    while (digitalRead(Pins::BUTTON)==LOW) delay(5);
    return true;
}
static void ledBlink(int n,int ms=100){
    for(int i=0;i<n;i++){digitalWrite(Pins::LED,HIGH);delay(ms);digitalWrite(Pins::LED,LOW);delay(ms);}
}

// ── WiFi Dashboard ────────────────────────────────────────────────
static WiFiServer dashServer(80);
static bool dashReady = false;

// Pending action queued from dashboard
enum DashAction { DA_NONE, DA_DRIVE, DA_TURN_R, DA_TURN_L, DA_TURN_180,
                  DA_CALIBRATE, DA_CAL_GYRO, DA_CAL_TRIM, DA_CAL_WALL };
static DashAction pendingAction = DA_NONE;

// Extract URL query param: ?k=cell&v=245.0 → getQP(req,"v") → "245.0"
static String getQP(const String& req, const char* name) {
    String s = String(name) + "=";
    int i = req.indexOf(s);
    if (i<0) return "";
    i += s.length();
    int e = req.indexOf('&',i);
    if (e<0) e = req.indexOf(' ',i);
    if (e<0) e = req.indexOf('\r',i);
    return (e>0) ? req.substring(i,e) : req.substring(i);
}

static const char DASH_HTML[] PROGMEM = R"rawhtml(<!DOCTYPE html>
<html><head><meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MazeSolver</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{background:#111;color:#ddd;font-family:monospace;font-size:14px;padding:8px}
h2{color:#4fc;margin:8px 0;font-size:18px}
.card{background:#222;border-radius:8px;padding:10px;margin:6px 0}
.card h3{color:#fa0;margin-bottom:8px;font-size:12px;text-transform:uppercase}
.g3{display:grid;grid-template-columns:repeat(3,1fr);gap:5px;text-align:center}
.box{background:#333;border-radius:6px;padding:8px}
.val{font-size:20px;font-weight:bold;color:#4fc}
.lbl{font-size:10px;color:#777;margin-top:2px}
.prow{display:flex;align-items:center;justify-content:space-between;padding:6px 0;border-bottom:1px solid #2a2a2a}
.prow:last-child{border-bottom:none}
.pname{color:#aaa;flex:1;font-size:13px}
.pval{color:#4fc;font-weight:bold;width:75px;text-align:center;font-size:15px}
.pb{background:#444;color:#eee;border:none;border-radius:4px;padding:5px 12px;cursor:pointer;font-size:17px;font-weight:bold}
.pb:active{background:#666}
.ab{background:#264;color:#fff;border:none;border-radius:6px;padding:10px;margin:3px;cursor:pointer;font-size:13px;flex:1;min-width:120px}
.ab.r{background:#622}.ab.b{background:#246}.ab.c{background:#530}.ab:active{opacity:.7}
.ar{display:flex;flex-wrap:wrap}
.st{display:inline-block;background:#333;padding:3px 7px;border-radius:4px;margin:2px;font-size:11px}
#lg{background:#1a1a1a;border-radius:6px;padding:8px;height:90px;overflow-y:auto;font-size:11px;color:#8f8;margin-top:6px;white-space:pre-wrap}
.savebtn{margin-top:8px;background:#336;color:#fff;border:none;border-radius:6px;padding:9px;width:100%;cursor:pointer;font-size:14px}
</style></head><body>
<h2>&#129302; MazeSolver Cal</h2>

<div class="card">
<h3>&#9889; Status</h3>
<div id="sb">connecting...</div>
</div>

<div class="card">
<h3>&#128225; Sensors (mm)</h3>
<div class="g3">
<div class="box"><div class="val" id="sf">-</div><div class="lbl">FRONT</div></div>
<div class="box"><div class="val" id="sl">-</div><div class="lbl">LEFT</div></div>
<div class="box"><div class="val" id="sr">-</div><div class="lbl">RIGHT</div></div>
<div class="box"><div class="val" id="sfl">-</div><div class="lbl">FR-L</div></div>
<div class="box"><div class="val" id="si">-</div><div class="lbl">IMU&deg;</div></div>
<div class="box"><div class="val" id="sfr">-</div><div class="lbl">FR-R</div></div>
</div>
</div>

<div class="card">
<h3>&#128295; Calibration (auto-saves)</h3>
<div class="ar">
<button class="ab c" onclick="ac('startcal')">&#128268; Init Sensors</button>
<button class="ab c" onclick="ac('calgyro')">&#127777;&#65039; Cal Gyro (still, 3s)</button>
<button class="ab c" onclick="ac('caltrim')">&#8597;&#65039; Cal Trim (1.5 cells)</button>
<button class="ab c" onclick="ac('calwall')">&#129521; Cal WallStop (here)</button>
</div>
</div>

<div class="card">
<h3>&#9881;&#65039; Parameters</h3>
<div id="pd"></div>
<button class="savebtn" onclick="sv()">&#128190; Save to Flash</button>
</div>

<div class="card">
<h3>&#127918; Test Actions (idle only)</h3>
<div class="ar">
<button class="ab" onclick="ac('drive')">&#9654; Drive Cell</button>
<button class="ab" onclick="ac('turnR')">&#8635; Turn R 90&deg;</button>
<button class="ab" onclick="ac('turnL')">&#8634; Turn L 90&deg;</button>
<button class="ab b" onclick="ac('turn180')">&#8634; U-Turn</button>
<button class="ab r" onclick="ac('stop')">&#9209; STOP</button>
</div>
<div id="ta" style="margin-top:8px;color:#4fc;font-size:15px">Last turn measured: &#8212;</div>
</div>

<div class="card"><h3>&#128203; Log</h3><div id="lg"></div></div>

<script>
const PS=[
{k:'cell',   lb:'Cell MM',      st:1,   fr:v=>v.toFixed(1)},
{k:'turn',   lb:'Turn PWM',     st:1,   fr:v=>v.toFixed(0)},
{k:'tangle', lb:'Turn Angle',   st:0.5, fr:v=>v.toFixed(1)},
{k:'expl',   lb:'Explore PWM',  st:5,   fr:v=>v.toFixed(0)},
{k:'sprint', lb:'Sprint PWM',   st:5,   fr:v=>v.toFixed(0)},
{k:'wstop',  lb:'Wall Stop MM', st:1,   fr:v=>v.toFixed(1)},
{k:'decel',  lb:'Decel MM',     st:5,   fr:v=>v.toFixed(0)},
{k:'wallth', lb:'Wall Thresh',  st:5,   fr:v=>v.toFixed(0)},
{k:'trim',   lb:'Motor Trim R', st:0.001,fr:v=>v.toFixed(3)},
];
let V={};
const pd=document.getElementById('pd');
PS.forEach(p=>{pd.innerHTML+=`<div class="prow"><span class="pname">${p.lb}</span><button class="pb" onclick="adj('${p.k}',-${p.st})">&#8722;</button><span class="pval" id="pv_${p.k}">&#x2026;</span><button class="pb" onclick="adj('${p.k}',${p.st})">+</button></div>`;});

function lg(m){const e=document.getElementById('lg');e.textContent+=m+'\n';e.scrollTop=e.scrollHeight;}
async function poll(){
try{
const d=await(await fetch('/status')).json();
document.getElementById('sf').textContent=d.f;
document.getElementById('sl').textContent=d.l;
document.getElementById('sr').textContent=d.r;
document.getElementById('sfl').textContent=d.fl;
document.getElementById('sfr').textContent=d.fr;
document.getElementById('si').textContent=(d.imu>=0?'+':'')+d.imu.toFixed(1);
document.getElementById('sb').innerHTML='<span class="st">'+d.st+'</span><span class="st">('+d.x+','+d.y+')</span><span class="st">'+d.fc+'</span><span class="st">step '+d.sp+'</span>'+(d.er?'<span class="st" style="background:#822">&#9888; '+d.er+'</span>':'');
{const t=document.getElementById('ta');if(t)t.textContent='Last turn measured: '+d.tang.toFixed(1)+'° (target 90/180)';}
PS.forEach(p=>{V[p.k]=d.p[p.k];const e=document.getElementById('pv_'+p.k);if(e)e.textContent=p.fr(d.p[p.k]);});
if(d.lg){lg(d.lg);}
}catch(e){document.getElementById('sb').innerHTML='<span class="st" style="background:#555">no reply&#8230; bot busy or link lost</span>';}}
setInterval(poll,450);poll();
async function adj(k,dt){V[k]=Math.round(((V[k]||0)+dt)*1000)/1000;document.getElementById('pv_'+k).textContent=V[k].toFixed(k==='trim'?3:k==='cell'||k==='wstop'||k==='tangle'?1:0);await fetch('/param?k='+k+'&v='+V[k]);lg('Set '+k+'='+V[k].toFixed(3));}
async function ac(a){lg('> '+a);await fetch('/action?a='+a);}
async function sv(){await fetch('/save');lg('Saved to flash!');}
</script></body></html>)rawhtml";

// quick=true → called from inside a motion control loop: never wait
// more than ~3 ms for the request, and never stream the 5 KB HTML page
// (a phone re-opening the page mid-sprint must not stall the PID loop).
static void handleDash(bool quick=false) {
    WiFiClient c = dashServer.accept();
    if (!c) return;
    uint32_t budget = quick ? 3 : 80;
    uint32_t t0 = millis();
    while (!c.available() && millis()-t0 < budget) delay(1);
    if (!c.available()) { c.stop(); return; }

    String req = "";
    while (c.available() && req.length() < 512) req += (char)c.read();

    auto respond = [&](int code, const char* ct, const String& body) {
        c.print("HTTP/1.0 "); c.print(code); c.println(" OK");
        c.print("Content-Type: "); c.println(ct);
        c.println("Access-Control-Allow-Origin: *");
        c.println();
        c.print(body);
        c.stop();
    };

    if (req.startsWith("GET /status")) {
        if (!quick) Sensors::update();   // motion loops already update
        static char j[700];
        snprintf(j, sizeof(j),
            "{\"f\":%u,\"l\":%u,\"r\":%u,\"fl\":%u,\"fr\":%u,\"imu\":%.1f,"
            "\"st\":\"%s\",\"x\":%d,\"y\":%d,\"fc\":\"%s\",\"sp\":%d,\"lg\":\"%s\",\"er\":\"%s\",\"tang\":%.1f,"
            "\"p\":{\"cell\":%.1f,\"turn\":%d,\"tangle\":%.1f,\"expl\":%d,\"sprint\":%d,"
            "\"wstop\":%.1f,\"decel\":%.1f,\"wallth\":%.1f,\"trim\":%.3f}}",
            Sensors::getDistFront(), Sensors::getDistLeft(), Sensors::getDistRight(),
            Sensors::getDistLeftDiag(), Sensors::getDistRightDiag(), Sensors::getHeading(),
            stateStr(), posX, posY, DIR_NAME[(int)facing], stepCount, dashLog.c_str(), dashErr.c_str(), g_lastTurnDeg,
            g_cellMM, g_turnPWM, g_turnAngle, g_explorePWM, g_sprintPWM,
            g_wallStopMM, g_decelMM, g_wallThresholdMM, g_motorTrimRight);
        dashLog = "";
        respond(200, "application/json", j);

    } else if (req.startsWith("GET /param")) {
        String k = getQP(req,"k");
        float  v = getQP(req,"v").toFloat();
        if      (k=="cell")   g_cellMM          = clampT(v, 150.0f, 300.0f);
        else if (k=="turn")   g_turnPWM         = clampT((int)v, 50, 200);
        else if (k=="tangle") g_turnAngle       = clampT(v, 80.0f, 100.0f);
        else if (k=="expl")   g_explorePWM      = clampT((int)v, 60, 200);
        else if (k=="sprint") g_sprintPWM       = clampT((int)v, 80, 255);
        else if (k=="wstop")  g_wallStopMM      = clampT(v, 40.0f, 150.0f);
        else if (k=="decel")  g_decelMM         = clampT(v, 0.0f, 150.0f);
        else if (k=="wallth") g_wallThresholdMM = clampT(v, 100.0f, 240.0f);
        else if (k=="trim")   g_motorTrimRight  = clampT(v, 0.70f, 1.30f);
        respond(200,"text/plain","ok");

    } else if (req.startsWith("GET /action")) {
        String a = getQP(req,"a");
        if (a=="stop") {
            Motors::stopMotors(); state=STOPPED;
        } else if (state==WAIT_CAL) {
            // Sensors not initialised yet — only calibration boot allowed
            if (a=="startcal") pendingAction = DA_CALIBRATE;
            else dashLog = "Init sensors first (startcal / D4)";
        } else if (state==WAIT_TRAIN || state==STOPPED || state==WAIT_RUN) {
            if      (a=="drive")    pendingAction = DA_DRIVE;
            else if (a=="turnR")    pendingAction = DA_TURN_R;
            else if (a=="turnL")    pendingAction = DA_TURN_L;
            else if (a=="turn180")  pendingAction = DA_TURN_180;
            else if (a=="calgyro")  pendingAction = DA_CAL_GYRO;
            else if (a=="caltrim")  pendingAction = DA_CAL_TRIM;
            else if (a=="calwall")  pendingAction = DA_CAL_WALL;
            else if (a=="startcal") {
                // Re-init allowed while idle (loose cable recovery) but not
                // after training: doCalibration() wipes the learned maze.
                if (state==WAIT_RUN) dashLog = "Map trained - reinit would wipe it. Power cycle if needed.";
                else pendingAction = DA_CALIBRATE;
            }
        }
        respond(200,"text/plain","ok");

    } else if (req.startsWith("GET /save")) {
        saveParams();
        respond(200,"text/plain","saved");

    } else if (quick) {
        // No HTML page mid-motion — tell the browser to retry
        respond(503,"text/plain","busy");

    } else {
        // Serve dashboard HTML
        c.println("HTTP/1.0 200 OK");
        c.println("Content-Type: text/html");
        c.println();
        // Stream PROGMEM string in chunks to avoid large stack alloc
        const char* p = DASH_HTML;
        char buf[128];
        while (true) {
            size_t n = 0;
            while (n < sizeof(buf)-1 && pgm_read_byte(p)) buf[n++] = pgm_read_byte(p++);
            if (n==0) break;
            buf[n]=0; c.print(buf);
        }
        c.stop();
        return;
    }
}

// ── Calibration ───────────────────────────────────────────────────
// Returns false if any ToF failed init — caller must NOT advance state,
// so Init Sensors stays available for a retry after fixing the wiring.
static bool doCalibration() {
    Serial.println(F("\n[CAL] Keep still on flat surface..."));
    digitalWrite(Pins::LED,LOW);
    if (!Sensors::init()) {          // ToF bring-up + IMU config (~1 s)
        String bad = "";
        for (int i=0;i<5;i++)
            if (Sensors::getFailMask() & (1<<i)) {
                if (bad.length()) bad += "+";
                bad += Sensors::tofLabel(i);
            }
        dashErr = String("ToF-") + bad + " FAIL: check wiring/power, retry Init Sensors";
        dashLog = dashErr;
        Serial.println("[FAIL] " + dashErr);
        ledBlink(6,60);              // brief error flourish, then back to slow blink
        return false;
    }
    dashErr = "";
    if (Sensors::getWarnMask()) {
        String bad = "";
        for (int i=0;i<5;i++)
            if (Sensors::getWarnMask() & (1<<i)) {
                if (bad.length()) bad += "+";
                bad += Sensors::tofLabel(i);
            }
        dashErr = String("ToF-") + bad + " XSHUT wire broken (auto-recovered, all sensors OK) - fix wire before competition";
    }
    Sensors::calibrateGyro(400);     // 2 s gyro offset (was 10 s)
    saveParams();                    // persist gyro offset immediately
    ledBlink(3,200);
    digitalWrite(Pins::LED,HIGH);

    Maze::init();
    floodfill::runFloodFill();
    Serial.printf("[OK] Cal done. dist(0,0)=%d dist(goal)=%d\n",
        floodfill::getDistanceValue(0,0),
        floodfill::getDistanceValue(Config::GOAL_LO,Config::GOAL_LO));
    Serial.println(F("[OK] Connect to 'MazeSolver' wifi → 192.168.4.1"));
    Serial.println(F("[OK] Press D4 to start TRAINING."));
    dashLog = "[CAL] Sensors ready. Gyro offset saved.";
    return true;
}

// ── printPos ─────────────────────────────────────────────────────
static void printPos(const char* pfx="") {
    char buf[80];
    snprintf(buf,sizeof(buf),"%s(%d,%d) %s dist=%d step=%d",
        pfx,posX,posY,DIR_NAME[(int)facing],
        floodfill::getDistanceValue(posX,posY),stepCount);
    Serial.println(buf);
    dashLog = buf;
}

// ── Wait until the chassis is genuinely still ─────────────────────
// Turns are measured by integrating the gyro from a zero captured at the
// start. If that zero is grabbed while the robot is still coasting (very
// common right after a fast open-space drive), the whole turn integrates
// against a false baseline → the SAME commanded turn reads 86° one time
// and 92° the next. So we spin-wait for the yaw rate to actually settle
// before zeroing. Bounded by timeout so it can never hang.
static void waitStill(uint32_t timeoutMs=350) {
    uint32_t t0=millis();
    while (millis()-t0 < timeoutMs) {
        Sensors::update();
        if (fabsf(Sensors::getYawRate()) < Config::TURN_STILL_DPS) {
            uint32_t s=millis(); bool ok=true;      // must hold still, not just dip
            while (millis()-s < 40) {
                Sensors::update();
                if (fabsf(Sensors::getYawRate()) >= Config::TURN_STILL_DPS){ok=false;break;}
                delay(3);
            }
            if (ok) return;
        }
        delay(3);
    }
}

// ── Turn — single smooth motion, NO correction pass ───────────────
// One clean, constant-speed spin to the target. No mid-turn PWM ramp
// (that stalled on stiction and stuttered) and no post-turn corrector
// (that jerked/stammered). Repeatability comes from:
//   1. A CLEAN gyro zero — waitStill() before zeroing so the baseline
//      isn't captured while the robot is still coasting.
//   2. A rate-compensated stop — a faster spin brakes earlier, so the
//      landing is the same regardless of battery/speed.
//   3. One active brake, then measure.
// Any consistent offset is trimmed out with the dashboard "Turn Angle".
static void doTurn(int dir, float degrees) {
    Motors::stopMotors();
    waitStill();                     // clean baseline — the key repeatability fix
    Encoders::resetEncoders();
    Sensors::resetHeading();
    int lDir = dir>0 ? 1 : -1;

    while (true) {
        // Physical-button emergency stop (no WiFi latency inside the loop)
        if (digitalRead(Pins::BUTTON)==LOW) {
            Motors::stopMotors();
            while(digitalRead(Pins::BUTTON)==LOW) delay(5);
            state=STOPPED; return;
        }
        Sensors::update();
        float h    = fabsf(Sensors::getHeading());
        float rate = fabsf(Sensors::getYawRate());
        // Rate-compensated stop: predict where a brake now would land us.
        if (h + rate*Config::TURN_COAST_S >= degrees) break;
        // Constant speed — smooth, no ramp-down stutter.
        Motors::setMotorSpeed(lDir*g_turnPWM, -lDir*g_turnPWM);
        delay(3);
    }

    // Active brake (counter-pulse) then short-brake. That's the whole stop —
    // no correction hunting afterwards.
    Motors::setMotorSpeed(-lDir*Config::BRAKE_PWM, lDir*Config::BRAKE_PWM);
    delay(Config::BRAKE_MS);
    Motors::stopMotors();
    waitStill(150);
    Sensors::update();

    g_lastTurnDeg = fabsf(Sensors::getHeading());
    Serial.printf("[TURN] %.0f -> IMU=%.1f\n", degrees, g_lastTurnDeg);
    dashLog = String("[TURN] ") + String((int)degrees) + "deg -> " + String(g_lastTurnDeg,1) + "deg";
}

// Feed-forward target from the dashboard: a 90° turn aims for g_turnAngle,
// a 180° turn aims for 2×g_turnAngle, so one trim covers both.
static void turnRight()  { doTurn(+1,g_turnAngle);      facing=(robot::Direction)((facing+1)%4); }
static void turnLeft()   { doTurn(-1,g_turnAngle);      facing=(robot::Direction)((facing+3)%4); }
static void turnAround() { doTurn(+1,2.0f*g_turnAngle); facing=(robot::Direction)((facing+2)%4); }

// ── Forward drive ─────────────────────────────────────────────────
// Trapezoidal speed profile:
//   accel  — ramp up over ACCEL_MS (kills wheelspin at sprint PWM)
//   cruise — requested pwm
//   decel  — linear ramp to DECEL_FLOOR_PWM over the last g_decelMM.
// Decel makes the stop distance nearly PWM-independent, so a cell
// length calibrated at explore speed stays valid at sprint speed.
// (Set Decel MM = 0 on the dashboard to restore the old hard-stop.)
// Returns the number of cells ACTUALLY travelled (from the encoders), or
// -1 if the button stopped it. A normal completed drive returns exactly the
// requested cell count; a drive cut short (wall mid-merge, emergency) returns
// fewer — so the caller advances position by the real distance and the run
// can't silently desync.
static int driveForward(float distMM, int pwm) {
    Encoders::resetEncoders();
    Sensors::resetHeading();
    int targetTicks=(int)(distMM/Config::MM_PER_TICK);
    const float EMERGENCY=25.0f;
    const uint32_t ACCEL_MS=150;
    uint32_t startT=millis();
    int32_t avg=0;

    while (true) {
        if (dashReady) handleDash(true);
        Sensors::update();

        if (digitalRead(Pins::BUTTON)==LOW) {
            Motors::stopMotors();
            while(digitalRead(Pins::BUTTON)==LOW) delay(5);
            Serial.println(F("[STOP] Button."));
            state=STOPPED; return -1;
        }

        avg=(Encoders::getLeftEncoderCount()+Encoders::getRightEncoderCount())/2;
        if (avg>=targetTicks) break;

        // Wall-reference stop (after 40% travel, uses physical wall)
        uint16_t fn=Sensors::getDistFront();
        if (avg>targetTicks*2/5 && fn>(uint16_t)EMERGENCY && fn<(uint16_t)g_wallStopMM) {
            Serial.printf("[WALL-REF] front=%dmm\n",fn);
            break;
        }

        // Emergency: a wall is right in front — just stop this move.
        // No back-up-and-turn recovery (it was firing spuriously in open
        // areas and spinning the bot). Worst case it stops short of a wall.
        if (fn<EMERGENCY) { Serial.println(F("[STOP] wall <25mm")); break; }

        // ── Speed profile ──────────────────────────────────────
        int cmd = pwm;
        float remMM = (float)(targetTicks-avg)*Config::MM_PER_TICK;
        if (g_decelMM>1.0f && cmd>Config::DECEL_FLOOR_PWM && remMM<g_decelMM)
            cmd = Config::DECEL_FLOOR_PWM
                + (int)((cmd-Config::DECEL_FLOOR_PWM)*(remMM/g_decelMM));
        uint32_t el = millis()-startT;
        if (el<ACCEL_MS) {
            int a = Config::DECEL_FLOOR_PWM
                  + (int)((pwm-Config::DECEL_FLOOR_PWM)*((float)el/ACCEL_MS));
            if (a<cmd) cmd=a;
        }

        // ── Steering: SPEED-SCALED wall-centering + heading PD ──
        // A fixed steering offset bends the path in proportion to
        // (offset / forward speed), so gains tuned at explore PWM
        // under-correct at sprint PWM — the bot drifts into a wall before
        // centering catches up. Scaling the gains AND the clamps by
        // (pwm / explore) restores the training response at speed.
        // D term (gyro rate) damps the weave pure P develops at sprint.
        float sscale = (float)pwm / (float)Config::EXPLORE_PWM;
        if (sscale < 1.0f) sscale = 1.0f;
        float wLim = 30.0f * sscale, hLim = 40.0f * sscale;
        float wc = constrain(Config::POSITION_Kp * sscale * Sensors::getCellCenterError(),
                             -wLim, wLim);
        float hc = constrain((-Config::ORIENTATION_Kp * Sensors::getHeading()
                              -Config::ORIENTATION_Kd * Sensors::getYawRate()) * sscale,
                             -hLim, hLim);
        float co=wc+hc;
        Motors::setMotorSpeed(
            constrain((int)(cmd+co),Config::MIN_PWM,255),
            constrain((int)(cmd-co),Config::MIN_PWM,255));
        delay(Config::CTRL_DT_MS);
    }
    // Active brake: cancel forward coast so the stop point is repeatable
    // across battery levels and speeds. Fixed offset is absorbed by Cell MM.
    Motors::setMotorSpeed(-Config::BRAKE_PWM, -Config::BRAKE_PWM);
    delay(Config::BRAKE_MS);
    Motors::stopMotors(); delay(80);

    // Cells actually covered = measured distance / one cell, rounded.
    // Completed drive → exactly the requested count; short stop → fewer.
    int cellsTraveled = (int)((float)avg * Config::MM_PER_TICK / g_cellMM + 0.5f);
    if (cellsTraveled < 0) cellsTraveled = 0;
    return cellsTraveled;
}

// ── Dashboard calibration routines ────────────────────────────────

// Cal Gyro: full 3 s offset calibration, auto-saved.
static void calGyro() {
    dashLog = "[CAL] Gyro: keep still 3s...";
    Serial.println(F("[CAL] Gyro recal"));
    Motors::stopMotors();
    delay(300);                       // let vibrations die
    int16_t off = Sensors::calibrateGyro(600);
    saveParams();
    dashLog = String("[CAL] Gyro offset=") + off + " saved";
}

// Cal Trim: drive 1.5 cells OPEN-LOOP (no steering) in a straight
// corridor. If the right wheel runs fast the robot arcs left and the
// right encoder logs more ticks — newTrim = oldTrim × L/R corrects it.
// Auto-applied + saved. Repeat once or twice until IMU drift < ~2°.
static void calTrim() {
    dashLog = "[CAL] Trim: driving 1.5 cells open-loop...";
    Serial.println(F("[CAL] Trim run"));
    Encoders::resetEncoders();
    Sensors::resetHeading();
    int target=(int)(1.5f*g_cellMM/Config::MM_PER_TICK);
    uint32_t t0=millis();
    while (true) {
        Sensors::update();
        int32_t avg=(Encoders::getLeftEncoderCount()+Encoders::getRightEncoderCount())/2;
        if (avg>=target) break;
        if (Sensors::getDistFront()<60) break;          // wall guard
        if (millis()-t0>4000) break;                    // hard timeout
        if (digitalRead(Pins::BUTTON)==LOW) break;
        Motors::setMotorSpeed(g_explorePWM,g_explorePWM); // trim applies inside
        delay(5);
    }
    Motors::stopMotors(); delay(100); Sensors::update();

    int32_t L=Encoders::getLeftEncoderCount(), R=Encoders::getRightEncoderCount();
    float drift=Sensors::getHeading();
    if (L>200 && R>200) {
        float newTrim = clampT(g_motorTrimRight*(float)L/(float)R, 0.70f, 1.30f);
        char buf[96];
        snprintf(buf,sizeof(buf),"[CAL] L=%ld R=%ld drift=%.1fdeg trim %.3f->%.3f saved",
                 (long)L,(long)R,drift,g_motorTrimRight,newTrim);
        g_motorTrimRight = newTrim;
        saveParams();
        Serial.println(buf); dashLog = buf;
    } else {
        dashLog = "[CAL] Trim aborted - too few ticks";
    }
}

// Cal WallStop: place the robot exactly where it should stop before a
// front wall (nose at cell-centre stop point) and press. Captures the
// live front ToF reading as the wall-reference stop distance + saves.
static void calWall() {
    // average 10 readings over ~250 ms
    float sumF=0, sumL=0, sumR=0;
    for (int i=0;i<10;i++){ Sensors::update(); sumF+=Sensors::getDistFront();
        sumL+=Sensors::getDistLeft(); sumR+=Sensors::getDistRight(); delay(25); }
    float f=sumF/10, l=sumL/10, r=sumR/10;
    if (f>20 && f<160) {
        g_wallStopMM=f;
        saveParams();
        char buf[96];
        snprintf(buf,sizeof(buf),"[CAL] wallStop=%.0fmm saved (L=%.0f R=%.0f)",f,l,r);
        Serial.println(buf); dashLog=buf;
    } else {
        char buf[80];
        snprintf(buf,sizeof(buf),"[CAL] front=%.0fmm not in 20-160 range - place at stop point",f);
        dashLog=buf;
    }
}

// ── Wall scan (majority vote — rejects ToF glitches) ──────────────
// A single VL53L0X sample used to be enough to commit a wall, and walls
// are only ever ADDED, never cleared. So one noisy reading during training
// wrote a PHANTOM wall that detoured every later run (the "not shortest
// path" symptom), or a dropped reading MISSED a real wall (a dash cause).
// Sampling several times, spaced past the sensor's 20 ms refresh, and
// requiring a majority makes each wall decision robust. The robot is
// already stopped when this is called, so the ~90 ms cost is free.
static void scanWalls(int x,int y){
    const int N = 5, NEED = 3;         // wall committed only if >=3 of 5 agree
    int vF=0, vR=0, vL=0;
    for(int i=0;i<N;i++){
        Sensors::update();
        if(Sensors::hasWallFront()) vF++;
        if(Sensors::hasWallRight()) vR++;
        if(Sensors::hasWallLeft())  vL++;
        delay(22);                     // > 20 ms ToF period → independent samples
    }
    auto aw=[](int cx,int cy,robot::Direction d){
        if(cx<0||cx>=MAZE_SIZE||cy<0||cy>=MAZE_SIZE) return;
        Maze::setWall((uint8_t)cx,(uint8_t)cy,d);
        int nx=cx+DX[(int)d],ny=cy+DY[(int)d];
        if(nx>=0&&nx<MAZE_SIZE&&ny>=0&&ny<MAZE_SIZE)
            Maze::setWall((uint8_t)nx,(uint8_t)ny,(robot::Direction)(((int)d+2)%4));
    };
    if(vF>=NEED) aw(x,y,facing);
    if(vR>=NEED) aw(x,y,(robot::Direction)((facing+1)%4));
    if(vL>=NEED) aw(x,y,(robot::Direction)((facing+3)%4));
}

// ── Nav step ─────────────────────────────────────────────────────
static void navStep(bool useHome){
    scanWalls(posX,posY);
    if(useHome) floodfill::runFloodFillHome();
    else        floodfill::runFloodFill();
    robot::Direction next=floodfill::suggestBestDirection(posX,posY,facing);
    int nx=posX+DX[(int)next],ny=posY+DY[(int)next];
    Serial.printf("[MOVE] (%d,%d)->(%d,%d) %s dist=%d\n",
        posX,posY,nx,ny,DIR_NAME[(int)next],floodfill::getDistanceValue(nx,ny));
    int s=relTurnSteps(next);
    if(s==1) turnRight(); else if(s==2) turnAround(); else if(s==3) turnLeft();
    if(state==STOPPED) return;
    int trav=driveForward(g_cellMM,g_explorePWM);
    if(trav>0){
        posX=constrain(posX+DX[(int)facing]*trav,0,MAZE_SIZE-1);
        posY=constrain(posY+DY[(int)facing]*trav,0,MAZE_SIZE-1);
        stepCount++; Maze::markVisited((uint8_t)posX,(uint8_t)posY);
        printPos("[POS] ");
    }
}

// ── Speed run (max 2 cells per segment — reliable at high speed) ──
static void speedRun(){
    floodfill::runFloodFill();
    posX=0; posY=0; facing=robot::NORTH; stepCount=0;
    Serial.println(F("[SPRINT] GO!"));

    // Safety cap: a healthy sprint solves an 8×8 in well under this many
    // segments. Hitting it means position desynced badly — stop instead of
    // driving forever into walls.
    int guard=0;
    const int GUARD_MAX = 4*MAZE_SIZE*MAZE_SIZE;

    while(!isAtGoal(posX,posY) && state==FINAL_RUN){
        if(++guard > GUARD_MAX){
            Motors::stopMotors();
            Serial.println(F("[SPRINT] aborted - too many steps (lost position)"));
            dashLog = "[SPRINT] aborted - lost position";
            state=STOPPED; return;
        }
        if(dashReady) handleDash();
        scanWalls(posX,posY);
        // Re-flood: a wall discovered just now must update the distance
        // field before we pick a direction, or we navigate stale data.
        floodfill::runFloodFill();

        if(digitalRead(Pins::BUTTON)==LOW){
            Motors::stopMotors();
            while(digitalRead(Pins::BUTTON)==LOW) delay(5);
            Serial.println(F("[STOP] Button."));
            state=STOPPED; return;
        }

        // isSpeedRun=true → tie-breaks onto VISITED cells: never steer
        // into unmapped territory at sprint PWM.
        robot::Direction next=floodfill::suggestBestDirection(posX,posY,facing,true);

        // Merge max 2 straight cells — but ONLY through a cell that was
        // actually VISITED in training. An unvisited cell has unknown walls
        // that floodfill treats as open, so merging through it drives blind
        // into a possibly-real wall (the dash). Requiring the pass-through
        // cell to be visited means its walls are known, so a merge can only
        // cross gaps we've verified. Unvisited cells are still entered, but
        // one at a time, scanning first.
        int straight=0, tx=posX+DX[(int)next], ty=posY+DY[(int)next];
        while(!isAtGoal(tx,ty)&&tx>=0&&tx<MAZE_SIZE&&ty>=0&&ty<MAZE_SIZE&&straight<1
              && Maze::isVisited((uint8_t)tx,(uint8_t)ty)){
            if(floodfill::suggestBestDirection(tx,ty,next,true)!=next) break;
            straight++; tx+=DX[(int)next]; ty+=DY[(int)next];
        }

        int rs=relTurnSteps(next);
        if(rs==1) turnRight(); else if(rs==2) turnAround(); else if(rs==3) turnLeft();
        if(state==STOPPED) return;

        int cells=1+straight;
        Serial.printf("[SPRINT] %d cell(s)\n",cells);
        int trav=driveForward(g_cellMM*cells, g_sprintPWM);
        if(trav>0){
            // Advance by the distance ACTUALLY covered, not what was asked.
            // If a merge was cut short (unexpected wall, encoder undercount)
            // trav<cells and position stays in sync with the real robot.
            posX=constrain(posX+DX[(int)facing]*trav,0,MAZE_SIZE-1);
            posY=constrain(posY+DY[(int)facing]*trav,0,MAZE_SIZE-1);
            stepCount++;
            printPos("[SPRINT] ");
        }
    }
    if(state==FINAL_RUN){
        Motors::stopMotors();
        Serial.printf("[DONE] Goal! steps=%d\n",stepCount);
        dashLog = String("[DONE] Goal in ") + String(stepCount) + " steps";
        ledBlink(10,80); state=DONE;
    }
}

// ── Execute dashboard action ──────────────────────────────────────
static void runPendingAction(){
    if(pendingAction==DA_NONE) return;
    DashAction a=pendingAction; pendingAction=DA_NONE;

    if(a==DA_CALIBRATE){
        if((state==WAIT_CAL||state==WAIT_TRAIN||state==STOPPED) && doCalibration())
            state=WAIT_TRAIN;
        return;
    }
    if(!Sensors::isReady()){ dashLog="Init sensors first"; return; }

    switch(a){
        case DA_DRIVE:
            Serial.println(F("[DASH] Drive cell"));
            driveForward(g_cellMM,g_explorePWM); break;
        case DA_TURN_R:
            Serial.println(F("[DASH] Turn R"));
            turnRight(); break;
        case DA_TURN_L:
            Serial.println(F("[DASH] Turn L"));
            turnLeft(); break;
        case DA_TURN_180:
            Serial.println(F("[DASH] U-turn"));
            turnAround(); break;
        case DA_CAL_GYRO: calGyro(); break;
        case DA_CAL_TRIM: calTrim(); break;
        case DA_CAL_WALL: calWall(); break;
        default: break;
    }
}

// ================================================================
//  SETUP
// ================================================================
void setup(){
    Serial.begin(115200); delay(200);
    pinMode(Pins::LED,OUTPUT); pinMode(Pins::BUTTON,INPUT_PULLUP);
    digitalWrite(Pins::LED,LOW);
    Serial.println(F("============================"));
    Serial.println(F("  TECHNOXIAN MAZE SOLVER"));
    Serial.printf("  %dx%d | goal (%d,%d)-(%d,%d)\n",
        MAZE_SIZE, MAZE_SIZE,
        Config::GOAL_LO, Config::GOAL_LO, Config::GOAL_HI, Config::GOAL_HI);
    Serial.println(F("============================"));
    Serial.println(F("Press D4 to CALIBRATE."));
    Motors::initMotors();
    Encoders::initEncoders();

    // Start WiFi AP immediately so dashboard is reachable from power-on
    loadParams();
    WiFi.mode(WIFI_AP);
    WiFi.softAP("MazeSolver","maze1234");
    dashServer.begin();
    dashReady = true;
    Serial.printf("[DASH] AP ready  http://%s\n", WiFi.softAPIP().toString().c_str());
    Serial.println(F("Connect phone to 'MazeSolver' wifi → 192.168.4.1"));
}

// ================================================================
//  LOOP
// ================================================================
void loop(){
    if(dashReady) handleDash();
    if(pendingAction!=DA_NONE &&
       (state==WAIT_CAL||state==WAIT_TRAIN||state==STOPPED||state==WAIT_RUN)) runPendingAction();

    // Heartbeat LED
    static uint32_t lt=0;
    if(state!=WAIT_TRAIN && state!=WAIT_RUN){
        int ms=(state==WAIT_CAL)?600:(state==TRAINING||state==FINAL_RUN)?80:200;
        if(millis()-lt>ms){digitalWrite(Pins::LED,!digitalRead(Pins::LED));lt=millis();}
    }

    // ── WAIT_CAL ──────────────────────────────────────────────
    if(state==WAIT_CAL){
        if(buttonPressed() && doCalibration()) state=WAIT_TRAIN;
        return;
    }

    // ── WAIT_TRAIN ────────────────────────────────────────────
    if(state==WAIT_TRAIN){
        digitalWrite(Pins::LED,HIGH);
        if(buttonPressed()){
            Serial.println(F("\n[TRAIN] Starting..."));
            posX=0;posY=0;facing=robot::NORTH;stepCount=0;foundGoal=false;
            Maze::init();floodfill::runFloodFill();
            Maze::markVisited(0,0);printPos("[START] ");
            state=TRAINING;
        }
        return;
    }

    // ── TRAINING ──────────────────────────────────────────────
    if(state==TRAINING){
        if(!foundGoal){
            if(isAtGoal(posX,posY)){
                Motors::stopMotors();
                Serial.printf("[TRAIN] Goal! (%d,%d) step=%d\n",posX,posY,stepCount);
                dashLog=String("[TRAIN] Goal reached (") + posX + "," + posY + ")";
                ledBlink(5,150); foundGoal=true;
                floodfill::runFloodFillHome();
                Serial.println(F("[TRAIN] Returning home...")); return;
            }
            navStep(false);
        } else {
            if(isAtHome(posX,posY)){
                Motors::stopMotors();
                Serial.printf("[TRAIN] Home! steps=%d\n",stepCount);
                Serial.println(F("[TRAIN] Done. Press D4 for FINAL RUN."));
                dashLog=String("[TRAIN] Done. Press D4 for final run.");
                ledBlink(5,100); foundGoal=false; state=WAIT_RUN; return;
            }
            navStep(true);
        }
        return;
    }

    // ── STOPPED ───────────────────────────────────────────────
    if(state==STOPPED){
        static uint32_t st=0;
        if(millis()-st>200){digitalWrite(Pins::LED,!digitalRead(Pins::LED));st=millis();}
        if(buttonPressed()){Serial.println(F("[STOP] Retry training."));state=WAIT_TRAIN;}
        return;
    }

    // ── WAIT_RUN ──────────────────────────────────────────────
    if(state==WAIT_RUN){
        digitalWrite(Pins::LED,HIGH);
        if(buttonPressed()){
            Serial.println(F("\n[SPRINT] 3... 2... 1..."));
            delay(1000); state=FINAL_RUN; speedRun();
        }
        return;
    }

    // ── DONE ──────────────────────────────────────────────────
    if(state==DONE){
        static uint32_t t=0;
        if(millis()-t>100){digitalWrite(Pins::LED,!digitalRead(Pins::LED));t=millis();}
    }
}
