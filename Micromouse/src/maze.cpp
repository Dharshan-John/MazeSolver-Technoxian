#include "maze.h"
#include "config.h"
#include <cstdint>
#include <cstring>
#include <Arduino.h>

// ================================================================
//  maze.cpp  —  wall map, size set by Config::MAZE_N (8 or 16)
//
//  Coordinate system:
//    (0,0) = start (bottom-left corner)
//    (MAZE_N-1, MAZE_N-1) = top-right corner
//    NORTH = +Y, EAST = +X
//
//  Wall storage:
//    walls[x][y] is a bitmask: bit d set = wall in direction d
//    Direction enum: NORTH=0, EAST=1, SOUTH=2, WEST=3
//
//  Always mirrors walls: adding NORTH wall at (x,y) also adds
//  SOUTH wall at (x, y+1), and so on.
// ================================================================

namespace Maze {

    static const uint8_t SIZE = Config::MAZE_N;

    static uint8_t walls[SIZE][SIZE];
    static bool    visitedCells[SIZE][SIZE];

    void init() {
        memset(walls,        0,     sizeof(walls));
        memset(visitedCells, false, sizeof(visitedCells));

        // Perimeter walls — always present
        for (uint8_t x = 0; x < SIZE; x++) {
            walls[x][0]        |= (1 << robot::SOUTH);  // bottom edge
            walls[x][SIZE - 1] |= (1 << robot::NORTH);  // top edge
        }
        for (uint8_t y = 0; y < SIZE; y++) {
            walls[0][y]        |= (1 << robot::WEST);   // left edge
            walls[SIZE - 1][y] |= (1 << robot::EAST);   // right edge
        }
    }

    void setWall(uint8_t x, uint8_t y, robot::Direction dir) {
        if (x >= SIZE || y >= SIZE) return;
        walls[x][y] |= (1 << dir);

        // Mirror to neighbour cell
        switch (dir) {
            case robot::NORTH:
                if (y + 1 < SIZE) walls[x][y + 1] |= (1 << robot::SOUTH);
                break;
            case robot::EAST:
                if (x + 1 < SIZE) walls[x + 1][y] |= (1 << robot::WEST);
                break;
            case robot::SOUTH:
                if (y > 0)        walls[x][y - 1] |= (1 << robot::NORTH);
                break;
            case robot::WEST:
                if (x > 0)        walls[x - 1][y] |= (1 << robot::EAST);
                break;
        }
    }

    bool hasWall(uint8_t x, uint8_t y, robot::Direction dir) {
        if (x >= SIZE || y >= SIZE) return true;   // treat OOB as wall
        return (walls[x][y] & (1 << dir)) != 0;
    }

    bool markVisited(uint8_t x, uint8_t y) {
        if (x >= SIZE || y >= SIZE) return false;
        bool already = visitedCells[x][y];
        visitedCells[x][y] = true;
        return already;
    }

    bool isVisited(uint8_t x, uint8_t y) {
        if (x >= SIZE || y >= SIZE) return false;
        return visitedCells[x][y];
    }
}
