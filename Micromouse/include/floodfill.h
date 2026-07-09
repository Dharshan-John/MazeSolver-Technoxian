#ifndef FLOODFILL_H
#define FLOODFILL_H
#include "robot.h"
#include <cstdint>

// ================================================================
//  floodfill.h  —  BFS flood-fill solver interface
// ================================================================

namespace floodfill {

    /**
     * @brief Full BFS from the 4 centre goal cells outward.
     * Resets all distances then propagates, respecting the current wall map.
     * Call this every time a new wall is discovered.
     */
    void runFloodFill();

    /**
     * @brief Return the direction of the reachable neighbour with the
     * lowest flood value. Tie-breaking:
     *   1. Prefer unvisited cells (explore new territory)
     *   2. Prefer continuing straight (keep momentum)
     *
     * @param currentX     Robot X coordinate (0-15)
     * @param currentY     Robot Y coordinate (0-15)
     * @param heading      Robot's current facing direction
     * @return Best Direction to move next
     */
    robot::Direction suggestBestDirection(int currentX, int currentY,
                                          robot::Direction heading,
                                          bool isSpeedRun = false);

    /**
     * @brief Same as runFloodFill() but seeds from the start cell (0,0).
     * Used during the RETURN_HOME phase so the robot navigates back
     * using the already-discovered wall map.
     */
    void runFloodFillHome();

    /**
     * @brief Return the BFS distance value of a cell (for Serial debug).
     * Returns -1 if unreachable or out of bounds.
     */
    int getDistanceValue(int x, int y);

}

#endif
