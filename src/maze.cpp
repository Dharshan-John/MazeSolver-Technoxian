#include "maze.h"
#include <cstdint>
#include <cstring>   // memset

namespace Maze {

    static uint8_t walls[16][16];
    static bool visitedCells[16][16];

    void init() {
        // FIX: original code did walls[16][16]={0} which is an out-of-bounds
        // write (valid indices are 0-15). Use memset instead.
        memset(walls,        0,     sizeof(walls));
        memset(visitedCells, false, sizeof(visitedCells));

        // Known perimeter walls (always present in a standard micromouse maze)
        for (uint8_t x = 0; x < 16; x++) {
            walls[x][0]  |= (1 << robot::SOUTH);   // bottom edge
            walls[x][15] |= (1 << robot::NORTH);   // top edge
        }
        for (uint8_t y = 0; y < 16; y++) {
            walls[0][y]  |= (1 << robot::WEST);    // left edge
            walls[15][y] |= (1 << robot::EAST);    // right edge
        }

        // Start cell (0,0): east wall already known from the post between
        // start and the cell to the right (standard micromouse start rule)
        walls[0][0] |= (1 << robot::EAST);
    }

    // Set wall at (x,y) in direction dir AND mirror it on the neighbour cell
    void setWall(uint8_t x, uint8_t y, robot::Direction dir) {
        if (x > 15 || y > 15) return;
        walls[x][y] |= (1 << dir);

        switch (dir) {
            case robot::NORTH:
                if (y + 1 < 16) walls[x][y + 1] |= (1 << robot::SOUTH);
                break;
            case robot::EAST:
                if (x + 1 < 16) walls[x + 1][y] |= (1 << robot::WEST);
                break;
            case robot::SOUTH:
                if (y > 0)      walls[x][y - 1] |= (1 << robot::NORTH);
                break;
            case robot::WEST:
                if (x > 0)      walls[x - 1][y] |= (1 << robot::EAST);
                break;
        }
    }

    bool hasWall(uint8_t x, uint8_t y, robot::Direction dir) {
        if (x > 15 || y > 15) return true;  // treat OOB as wall
        return (walls[x][y] & (1 << dir)) != 0;
    }

    // Returns true if the cell was ALREADY visited (useful for flood-fill tie-breaking)
    bool markVisited(uint8_t x, uint8_t y) {
        if (x > 15 || y > 15) return false;
        bool already = visitedCells[x][y];
        visitedCells[x][y] = true;
        return already;
    }

    bool isVisited(uint8_t x, uint8_t y) {
        if (x > 15 || y > 15) return false;
        return visitedCells[x][y];
    }

    void clearWalls(uint8_t x, uint8_t y) {
        if (x > 15 || y > 15) return;
        
        // 1. Clear the mirrored walls in neighboring cells
        if(y+1 < 16) walls[x][y + 1] &= ~(1 << robot::SOUTH); // Clear NORTH wall of cell above
        if(x+1 < 16) walls[x + 1][y] &= ~(1 << robot::WEST);  // Clear EAST wall of cell to the right
        if(y > 0)    walls[x][y - 1] &= ~(1 << robot::NORTH); // Clear SOUTH wall of cell below
        if(x > 0)    walls[x - 1][y] &= ~(1 << robot::EAST);  // Clear WEST wall of cell to the left

        // 2. Clear the walls of the current cell
        walls[x][y] = 0;

        // 3.Restore the permanent perimeter walls if the cell is on the edge of the maze
        if (x == 0) walls[x][y] |= (1 << robot::WEST);    // left edge
        if (x == 15) walls[x][y] |= (1 << robot::EAST);  // right edge
        if (y == 0) walls[x][y] |= (1 << robot::SOUTH);   // bottom edge
        if (y == 15) walls[x][y] |= (1 << robot::NORTH);  // top edge

        // 4. Restore the standard starting post if we are at (0,0)
        if (x == 0 && y == 0) walls[x][y] |= (1 << robot::EAST);
    }
}
