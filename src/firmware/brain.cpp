// The BrainBoard's pathfinding, lidar and logic, for brain.rs. The structs have the same layout there

// The .cpp, not the header: the simulator also needs the grid and the objects
#include "path.cpp"

#include <cstring>
#include <memory>

#include "lidar/scan.hpp"
#include "logic/Attacker.hpp"
#include "logic/Defender.hpp"
#include "logic/identity.hpp"
#include "logic/match.hpp"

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
extern "C" void brainMakeGrid(const Box* objects, size_t count, uint8_t* costs) {
    Grid grid = {};
    for (const Box& border : BORDERS) {
        addObjectToGrid(grid, border);
    }
    for (size_t i = 0; i < count; i++) {
        addObjectToGrid(grid, objects[i]);
    }
    std::memcpy(costs, &grid, sizeof(grid));
}

// costs: from brainMakeGrid, or nullptr for what the robot knows of the table.
// Writes up to maxPoints and returns how many. 0: no path
extern "C" size_t brainPlanPath(const uint8_t* costs, const Pose* pose, const Pose* goal, Pose* points,
                                size_t maxPoints) {
    std::vector<Pose> path;
    if (costs == nullptr) {
        path = planPath(*pose, *goal);
    } else {
        static Grid grid;
        std::memcpy(&grid, costs, sizeof(grid));
        path = computePath(grid, *pose, *goal);
    }
    size_t count = std::min(path.size(), maxPoints);
    std::copy_n(path.begin(), count, points);
    return count;
}

extern "C" Point brainLidarToTable(float degrees, float distance, const Pose* pose) {
    return toTable({degrees, distance, false}, *pose);
}

// Writes up to maxObjects and returns how many
extern "C" size_t brainFindObjects(const Point* rotation, size_t count, const Point* lidar, Square* objects,
                                   size_t maxObjects) {
    std::vector<Square> found = findObjects({rotation, rotation + count}, *lidar);
    size_t foundCount = std::min(found.size(), maxObjects);
    std::copy_n(found.begin(), foundCount, objects);
    return foundCount;
}

// seen: the objects around
extern "C" bool brainMustStop(const Pose* pose, const Pose* target, const Square* seen, size_t seenCount) {
    return mustStop(*pose, *target, {seen, seen + seenCount}, STOP_DISTANCE_MM);
}

struct Player {
    int id;
    const char* role;
    Pose start;
};

extern "C" Player brainPlayer(size_t index) {
    const PamiConfig& config = PAMI_CONFIGS[index];
    return {config.id, roleName(config.role), config.start};
}

extern "C" const char* brainPhaseName(int64_t elapsedMs) {
    return phaseName(matchPhase(true, elapsedMs));
}

// A role and what LogicTask gives it
struct Logic {
    std::unique_ptr<Role> role;
    RobotState state;
};

static std::unique_ptr<Role> makeRole(RoleId id) {
    if (id == RoleId::Attacker) {
        return std::make_unique<Attacker>();
    }
    return std::make_unique<Defender>();
}

static Goal runRole(Logic& logic, Phase phase) {
    Goal goal = logic.role->run(phase, logic.state);
    for (int id = 0; id < SERVO_COUNT; id++) {
        if (goal.servos[id]) {
            logic.state.servos[id] = goal.servos[id];
        }
    }
    return goal;
}

// Before the start signal, the robot measures its pose from where it was turned on
extern "C" Logic* brainCreateLogic(size_t player) {
    Logic* logic = new Logic{makeRole(PAMI_CONFIGS[player].role), {Pose{}, {}}};
    runRole(*logic, Phase::Waiting);
    return logic;
}

extern "C" void brainDestroyLogic(Logic* logic) {
    delete logic;
}

// Writes the goal. False: the role wants to stay there
extern "C" bool brainRunRole(Logic* logic, int64_t elapsedMs, const Pose* pose, Pose* goal) {
    logic->state.pose = *pose;
    std::optional<Pose> wanted = runRole(*logic, matchPhase(true, elapsedMs)).pose;
    *goal = wanted.value_or(Pose{});
    return wanted.has_value();
}
