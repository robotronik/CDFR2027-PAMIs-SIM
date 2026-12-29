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
#include "mastLink/protocol.hpp"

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
            TABLE_HALF_WIDTH, TABLE_HALF_LENGTH, OWN_RADIUS, BLOCKED};
}

// fillGrid, but with the simulator's own objects: the perfect grid of free drive. costs: lines * columns
extern "C" void brainMakeGrid(const Box* objects, size_t count, uint8_t* costs) {
    Grid grid = createBorders();
    for (size_t i = 0; i < count; i++) {
        addObjectToGrid(grid, objects[i]);
    }
    std::memcpy(costs, &grid, sizeof(grid));
}

// What the mast last told this PAMI, in a table of its own. message: nullptr if it was never heard.
// The table is made for each call: MAX_AGE runs on the PC's clock, not on the simulated one
static void hearMast(const TableMessage* message, TableState& table) {
    if (message != nullptr) {
        publishTable(*message, table);
    }
}

// attacked: nullptr if there is none
static void ignoreAttacked(const Point* attacked, std::vector<Robot>& robots) {
    if (attacked != nullptr) {
        Pami pami;
        pami.attackedPami.set(*attacked);
        dropAttackedPami(robots, pami);
    }
}

// What pathfinding.cpp gives planPath
struct Known {
    std::vector<Stone> stones;
    std::vector<Robot> robots;
};

static Known knownObjects(const TableMessage* message, const Robot* opponents, size_t opponentCount,
                          const Point* attacked) {
    TableState table;
    hearMast(message, table);
    table.opponents.pamis.set({opponents, opponents + opponentCount});
    Known known;
    table.stones.get(&known.stones);
    known.robots = knownRobots(table);
    ignoreAttacked(attacked, known.robots);
    return known;
}

// The grid planPath plans on with what this PAMI knows, to draw it
extern "C" void brainKnownGrid(const TableMessage* message, const Robot* opponents, size_t opponentCount,
                               const Point* attacked, uint8_t* costs) {
    Known known = knownObjects(message, opponents, opponentCount, attacked);
    Grid grid;
    fillGrid(grid, known.stones, known.robots);
    std::memcpy(costs, &grid, sizeof(grid));
}

static size_t writePoses(const std::vector<Pose>& path, Pose* points, size_t maxPoints) {
    size_t count = std::min(path.size(), maxPoints);
    std::copy_n(path.begin(), count, points);
    return count;
}

// With what this PAMI knows. Writes up to maxPoints and returns how many. 0: no path
extern "C" size_t brainPlanPath(const TableMessage* message, const Robot* opponents, size_t opponentCount,
                                const Point* attacked, const Pose* pose, const Pose* goal, Pose* points,
                                size_t maxPoints) {
    Known known = knownObjects(message, opponents, opponentCount, attacked);
    return writePoses(planPath(*pose, *goal, known.stones, known.robots), points, maxPoints);
}

// On a grid from brainMakeGrid instead
extern "C" size_t brainPlanPathOnGrid(const uint8_t* costs, const Pose* pose, const Pose* goal, Pose* points,
                                      size_t maxPoints) {
    static Grid grid;
    std::memcpy(&grid, costs, sizeof(grid));
    return writePoses(computePath(grid, *pose, *goal), points, maxPoints);
}

extern "C" Point brainLidarToTable(float degrees, float distance, const Pose* pose) {
    return toTable({degrees, distance, false}, *pose);
}

static size_t writeSquares(const std::vector<Robot>& found, Robot* objects, size_t maxObjects) {
    size_t count = std::min(found.size(), maxObjects);
    std::copy_n(found.begin(), count, objects);
    return count;
}

struct ObjectCounts {
    size_t obstacles;
    size_t opponents;
};

// Follows publishObjects of lidarTask.cpp, that can't be compiled here: keep them in step
extern "C" ObjectCounts brainPublishObjects(const Point* rotation, size_t count, const Point* lidar,
                                            const TableMessage* message, Robot* obstacles, Robot* opponents,
                                            size_t maxObjects) {
    TableState table;
    hearMast(message, table);
    std::vector<Point> points(rotation, rotation + count);

    std::vector<Stone> stones;
    table.stones.get(&stones);
    std::span<Point> left = dropStones(points, stones);
    size_t obstacleCount = writeSquares(findObjects(left, *lidar), obstacles, maxObjects);

    left = dropRobots(left, robotsFromMast(table));
    size_t opponentCount = writeSquares(findObjects(left, *lidar), opponents, maxObjects);
    return {obstacleCount, opponentCount};
}

// The constants of logicTask.cpp
static constexpr int LOGIC_PERIOD_MS = 20;
static constexpr int PARKED_CYCLES = 500 / LOGIC_PERIOD_MS;

// Follows findDanger of logicTask.cpp: keep them in step. target: nullptr for a move that is a stop.
// seen: the obstacles, nullptr without lidar data. True: the PAMI must not move
extern "C" bool brainEmergencyStop(const Pose* pose, const Pose* target, const Robot* seen, size_t seenCount,
                                   const Point* attacked, int* closeCycles) {
    if (target == nullptr) {
        *closeCycles = std::max(*closeCycles - 1, 0);
        return false;
    }
    if (seen == nullptr) {
        return true;
    }
    std::vector<Robot> obstacles(seen, seen + seenCount);
    ignoreAttacked(attacked, obstacles);
    if (!mustStop(*pose, *target, obstacles, STOP_DISTANCE_MM)) {
        *closeCycles = std::max(*closeCycles - 1, 0);
        return false;
    }
    *closeCycles = std::min(*closeCycles + 1, PARKED_CYCLES);
    bool isParked = *closeCycles == PARKED_CYCLES;
    return !isParked || isLaneBlocked(*pose, *target, obstacles, STOP_DISTANCE_MM);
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

// A role and what logicTask.cpp gives it
struct Logic {
    std::unique_ptr<Role> role;
    RobotState state;
};

struct RoleGoal {
    bool hasPose; // false: the role wants to stay there
    Pose pose;
    bool isDirect; // without the pathfinding
    bool isAttacking;
    Point attacked;
};

static std::unique_ptr<Role> makeRole(RoleId id) {
    if (id == RoleId::Attacker) {
        return std::make_unique<Attacker>();
    }
    return std::make_unique<Defender>();
}

// Blue. Before the start signal, the robot measures its pose from where it was turned on
extern "C" Logic* brainCreateLogic(size_t player) {
    const PamiConfig& config = PAMI_CONFIGS[player];
    Logic* logic = new Logic{makeRole(config.role), {}};
    logic->state.pose = Pose{};
    logic->state.start = teamPose(config.start, Team::Blue);
    logic->state.post = teamPose(config.post, Team::Blue);
    logic->role->run(Phase::Waiting, logic->state);
    return logic;
}

extern "C" void brainDestroyLogic(Logic* logic) {
    delete logic;
}

// Follows readState of logicTask.cpp: keep them in step. message: nullptr if the mast is silent
extern "C" RoleGoal brainRunRole(Logic* logic, int64_t elapsedMs, const Pose* pose, const TableMessage* message,
                                 const Robot* opponents, size_t opponentCount) {
    logic->state.pose = *pose;
    TableState table;
    hearMast(message, table);
    table.opponents.pamis.set({opponents, opponents + opponentCount});
    logic->state.robots = knownRobots(table);
    logic->state.opposingPamis = opposingPamis(table);
    Goal goal = logic->role->run(matchPhase(true, elapsedMs), logic->state);
    return {goal.pose.has_value(), goal.pose.value_or(Pose{}), goal.isDirect, goal.attackedPami.has_value(),
            goal.attackedPami.value_or(Point{})};
}
