#include "floodfill.h"
#include "maze.h"
#include "robot.h"
#include "config.h"
#include <cstdint>

// ================================================================
//  floodfill.cpp  —  BFS flood-fill, size set by Config::MAZE_N
//
//  Goal: centre 2×2 cells (GOAL_LO..GOAL_HI on both axes)
//  Start: (0,0)
//
//  runFloodFill()     → BFS from goal outward  (EXPLORE / SPEED_RUN)
//  runFloodFillHome() → BFS from (0,0) outward (RETURN_HOME)
//  suggestBestDirection() → lowest-dist reachable neighbour,
//    tie-break: prefer unvisited, then straight ahead
// ================================================================

namespace floodfill {

    static const int SIZE = Config::MAZE_N;

    // BFS distance grid: -1 = not yet reached.
    // int16_t: a serpentine 16×16 path can exceed 127, so int8_t
    // would overflow (fine for 8×8, latent bug at 16×16).
    static int16_t dist[SIZE][SIZE];

    // Offsets per direction (N=0, E=1, S=2, W=3)
    static const int8_t DX[4] = { 0,  1,  0, -1 };
    static const int8_t DY[4] = { 1,  0, -1,  0 };

    // ── Fixed-size ring-buffer queue (no heap allocation) ────────
    // Cells packed as x*SIZE+y. 4×N² slots covers the worst-case
    // push count for BFS with relaxation; power of two for the mask.
    static const uint16_t QSIZE = SIZE * SIZE * 4;   // 256 (8×8) / 1024 (16×16)
    static const uint16_t QMASK = QSIZE - 1;
    static_assert((QSIZE & QMASK) == 0, "QSIZE must be a power of two");
    static uint16_t qbuf[QSIZE];
    static uint16_t qHead, qTail;
    static inline void qReset()          { qHead = qTail = 0; }
    static inline void qPush(int x,int y){ qbuf[qTail++ & QMASK] = (uint16_t)(x*SIZE+y); }
    static inline bool qEmpty()          { return qHead == qTail; }

    // ── Internal BFS helper ───────────────────────────────────────
    static void bfs() {
        while (!qEmpty()) {
            uint16_t c = qbuf[qHead++ & QMASK];
            int ax = c / SIZE, ay = c % SIZE;
            int16_t nv = dist[ax][ay] + 1;

            for (int d = 0; d < 4; d++) {
                robot::Direction dir = static_cast<robot::Direction>(d);
                if (Maze::hasWall(ax, ay, dir)) continue;

                int8_t nx = ax + DX[d];
                int8_t ny = ay + DY[d];
                if (nx < 0 || nx >= SIZE || ny < 0 || ny >= SIZE) continue;

                if (dist[nx][ny] == -1 || dist[nx][ny] > nv) {
                    dist[nx][ny] = nv;
                    qPush(nx, ny);
                }
            }
        }
    }

    // ── BFS from the 4 centre goal cells ─────────────────────────
    // Seeds: the centre 2×2 block — (3..4, 3..4) for 8×8,
    // (7..8, 7..8) for 16×16. Derived from Config::GOAL_LO/HI.
    void runFloodFill() {
        for (int y = 0; y < SIZE; y++)
            for (int x = 0; x < SIZE; x++)
                dist[x][y] = -1;

        qReset();
        for (int gx = Config::GOAL_LO; gx <= Config::GOAL_HI; gx++) {
            for (int gy = Config::GOAL_LO; gy <= Config::GOAL_HI; gy++) {
                dist[gx][gy] = 0;
                qPush(gx, gy);
            }
        }
        bfs();
    }

    // ── BFS from start cell (0,0) ─────────────────────────────────
    void runFloodFillHome() {
        for (int y = 0; y < SIZE; y++)
            for (int x = 0; x < SIZE; x++)
                dist[x][y] = -1;

        dist[0][0] = 0;
        qReset();
        qPush(0, 0);
        bfs();
    }

    // ── Pick best next direction ───────────────────────────────────
    // Chooses the reachable, wall-free neighbour with lowest flood value.
    // Tie-breaking priority (explore):  unvisited > visited > straight
    // Tie-breaking priority (speedrun): visited   > unvisited > straight
    robot::Direction suggestBestDirection(int currentX, int currentY,
                                          robot::Direction heading,
                                          bool isSpeedRun) {
        int16_t          minDist      = 32767;
        robot::Direction best         = heading;
        bool             hasFoundValid = false;

        for (int d = 0; d < 4; d++) {
            robot::Direction dir = static_cast<robot::Direction>(d);
            if (Maze::hasWall(currentX, currentY, dir)) continue;

            int8_t nx = (int8_t)currentX + DX[d];
            int8_t ny = (int8_t)currentY + DY[d];
            if (nx < 0 || nx >= SIZE || ny < 0 || ny >= SIZE) continue;
            if (dist[nx][ny] < 0) continue;   // unreachable

            int16_t nd = dist[nx][ny];

            if (!hasFoundValid || nd < minDist) {
                minDist       = nd;
                best          = dir;
                hasFoundValid = true;
            } else if (nd == minDist) {
                bool newUnvis = !Maze::isVisited(nx, ny);
                int8_t bx    = (int8_t)currentX + DX[(int)best];
                int8_t by    = (int8_t)currentY + DY[(int)best];
                bool bestVis =  Maze::isVisited(bx, by);

                if (isSpeedRun) {
                    // Speed run: visited cells only — never steer blind at sprint PWM
                    if (!bestVis && !newUnvis) {
                        best = dir;   // best was unvisited, new is visited → take it
                    } else if (bestVis == !newUnvis && dir == heading) {
                        best = dir;   // equal visibility: prefer straight
                    }
                } else {
                    // Explore: prefer unvisited to maximise map coverage
                    if (bestVis && newUnvis) {
                        best = dir;   // best was visited, new is unvisited → take it
                    } else if (bestVis == !newUnvis && dir == heading) {
                        best = dir;   // equal: prefer straight
                    }
                }
            }
        }
        return best;
    }

    int getDistanceValue(int x, int y) {
        if (x < 0 || x >= SIZE || y < 0 || y >= SIZE) return -1;
        return dist[x][y];
    }

}
