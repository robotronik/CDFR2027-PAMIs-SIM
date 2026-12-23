// The .cpp, not the header: the simulator also needs the grid and the objects
#include "path.cpp"

#include <cstring>

// Same layout as RawTable in brain.rs
struct Table {
    size_t lines;
    size_t columns;
    const Box* quarries;
    size_t quarryCount;
    float halfWidth;
    float halfLength;
    float robotRadius;
    uint8_t blocked;
};

extern "C" Table brainTable() {
    return {GRID_LINES,       GRID_COLUMNS,      QUARRIES,     std::size(QUARRIES),
            TABLE_HALF_WIDTH, TABLE_HALF_LENGTH, ROBOT_RADIUS, BLOCKED};
}

// createGrid, with these objects instead of the quarries. costs: lines * columns
extern "C" void brainGrid(const Box* objects, size_t count, uint8_t* costs) {
    Grid grid = {};
    for (const Box& border : BORDERS) {
        addObjectToGrid(grid, border);
    }
    for (size_t i = 0; i < count; i++) {
        addObjectToGrid(grid, objects[i]);
    }
    std::memcpy(costs, &grid, sizeof(grid));
}

// planPath on this grid. Writes up to maxPoints and returns how many. 0: no path
extern "C" size_t brainPlan(const uint8_t* costs, const Pose* pose, const Pose* goal, Pose* points, size_t maxPoints) {
    static Grid grid;
    std::memcpy(&grid, costs, sizeof(grid));
    std::vector<Pose> path = computePath(grid, *pose, *goal);
    size_t count = std::min(path.size(), maxPoints);
    std::copy_n(path.begin(), count, points);
    return count;
}
