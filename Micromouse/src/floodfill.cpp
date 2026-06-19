#include "floodfill.h"   // FIX: was "floodFill.h" (capital F) — wrong on Linux
#include "maze.h"
#include "robot.h"
#include <queue>
#include <utility>
#include <cstdint>

// ================================================================
//  floodfill.cpp  —  BFS flood-fill implementation
//
//  Fixes from original:
//   1. Namespace was "FloodFill" in .cpp but "floodfill" in .h — aligned
//   2. Include was "floodFill.h" (capital F) — fixed to "floodfill.h"
//   3. getDistance() renamed to getDistanceValue() to match header
//   4. Parameter types made int (matching header) from int8_t
// ================================================================

namespace floodfill {

    // Internal BFS distance grid; -1 = not yet reached
    static int8_t dist[16][16];

    // Neighbour offsets indexed by Direction enum (N=0,E=1,S=2,W=3)
    static const int8_t DX[4] = { 0,  1,  0, -1 };
    static const int8_t DY[4] = { 1,  0, -1,  0 };

    void runFloodFill() {
        // Reset all distances
        for (int y = 0; y < 16; y++)
            for (int x = 0; x < 16; x++)
                dist[x][y] = -1;

        // Seed the 4 centre goal cells with distance 0
        std::queue<std::pair<int8_t, int8_t>> q;
        for (int i = 0; i < 2; i++) {
            for (int j = 0; j < 2; j++) {
                dist[7 + i][7 + j] = 0;
                q.push({(int8_t)(7 + i), (int8_t)(7 + j)});
            }
        }

        // BFS outward
        while (!q.empty()) {
            auto cell  = q.front(); q.pop();
            int8_t ax  = cell.first;
            int8_t ay  = cell.second;
            int8_t nv  = dist[ax][ay] + 1;

            for (int d = 0; d < 4; d++) {
                robot::Direction dir = static_cast<robot::Direction>(d);
                if (Maze::hasWall(ax, ay, dir)) continue;

                int8_t nx = ax + DX[d];
                int8_t ny = ay + DY[d];
                if (nx < 0 || nx > 15 || ny < 0 || ny > 15) continue;

                if (dist[nx][ny] == -1 || dist[nx][ny] > nv) {
                    dist[nx][ny] = nv;
                    q.push({nx, ny});
                }
            }
        }
    }

    robot::Direction suggestBestDirection(int currentX, int currentY,
                                           robot::Direction heading) {
        int8_t           minDist = 127;
        robot::Direction best    = heading;   // default: keep going

        for (int d = 0; d < 4; d++) {
            robot::Direction dir = static_cast<robot::Direction>(d);
            if (Maze::hasWall(currentX, currentY, dir)) continue;

            int8_t nx = (int8_t)currentX + DX[d];
            int8_t ny = (int8_t)currentY + DY[d];
            if (nx < 0 || nx > 15 || ny < 0 || ny > 15) continue;
            if (dist[nx][ny] == -1) continue;

            int8_t nd = dist[nx][ny];

            if (nd < minDist) {
                minDist = nd;
                best    = dir;
            } else if (nd == minDist) {
                // Tie-break 1: unvisited cell wins over visited
                bool newUnvisited  = !Maze::isVisited(nx, ny);
                int8_t bx = (int8_t)currentX + DX[static_cast<int>(best)];
                int8_t by = (int8_t)currentY + DY[static_cast<int>(best)];
                bool bestVisited   =  Maze::isVisited(bx, by);

                if (bestVisited && newUnvisited) {
                    best = dir;
                }
                // Tie-break 2: straight ahead wins (keeps momentum)
                else if (bestVisited == !newUnvisited && dir == heading) {
                    best = dir;
                }
            }
        }
        return best;
    }

    // BFS from a single seed cell — used for RETURN_HOME phase
    void runFloodFillHome() {
        for (int y = 0; y < 16; y++)
            for (int x = 0; x < 16; x++)
                dist[x][y] = -1;

        dist[0][0] = 0;
        std::queue<std::pair<int8_t, int8_t>> q;
        q.push({0, 0});

        while (!q.empty()) {
            auto cell  = q.front(); q.pop();
            int8_t ax  = cell.first;
            int8_t ay  = cell.second;
            int8_t nv  = dist[ax][ay] + 1;

            for (int d = 0; d < 4; d++) {
                robot::Direction dir = static_cast<robot::Direction>(d);
                if (Maze::hasWall(ax, ay, dir)) continue;

                int8_t nx = ax + DX[d];
                int8_t ny = ay + DY[d];
                if (nx < 0 || nx > 15 || ny < 0 || ny > 15) continue;

                if (dist[nx][ny] == -1 || dist[nx][ny] > nv) {
                    dist[nx][ny] = nv;
                    q.push({nx, ny});
                }
            }
        }
    }

    int getDistanceValue(int x, int y) {
        if (x < 0 || x > 15 || y < 0 || y > 15) return -1;
        return dist[x][y];
    }

}
