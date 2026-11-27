#include "maze.h"
#include "config.h"
#include <string.h>

// STM32 HAL Flash definitions
extern "C" {
    #include "stm32f4xx_hal.h"
}

static_assert(MAZE_WIDTH >= 2 && MAZE_WIDTH <= 16, "MAZE_WIDTH harus antara 2 sampai 16");
static_assert(MAZE_HEIGHT >= 2 && MAZE_HEIGHT <= 16, "MAZE_HEIGHT harus antara 2 sampai 16");
static_assert(MAZE_GOAL_MIN_X <= MAZE_GOAL_MAX_X && MAZE_GOAL_MAX_X < MAZE_WIDTH, "MAZE_GOAL_X di luar batas labirin");
static_assert(MAZE_GOAL_MIN_Y <= MAZE_GOAL_MAX_Y && MAZE_GOAL_MAX_Y < MAZE_HEIGHT, "MAZE_GOAL_Y di luar batas labirin");

// Direction offsets: North, East, South, West
static const int8_t DX[4] = {0, 1, 0, -1};
static const int8_t DY[4] = {1, 0, -1, 0};

static constexpr uint16_t FLOOD_STEP_COST = 10;
static constexpr uint16_t FLOOD_UNVISITED_RETURN_PENALTY = 200;
static constexpr uint8_t  FLASH_WALL_MASK    = 0x0F; // Bit 0..3: Dinding N/E/S/W
static constexpr uint8_t  FLASH_VISITED_BIT  = 0x10; // Bit 4: Flag sel sudah pernah di-scan

static inline uint16_t calcTurnCost(Direction from, Direction to) {
    uint8_t diff = ((uint8_t)to + 4 - (uint8_t)from) & 3;
    if (diff == 0) return 0;
    if (diff == 2) return (uint16_t)(TURN_PENALTY_COST * 2);
    return (uint16_t)TURN_PENALTY_COST;
}

uint8_t Maze::walls[MAZE_WIDTH][MAZE_HEIGHT];
uint16_t Maze::dist[MAZE_WIDTH][MAZE_HEIGHT];
uint16_t Maze::stateCost[MAZE_WIDTH][MAZE_HEIGHT][4];
bool Maze::visited[MAZE_WIDTH][MAZE_HEIGHT];
uint8_t Maze::posX = 0;
uint8_t Maze::posY = 0;
Direction Maze::currentHeading = DIR_NORTH;
MazeTarget Maze::currentTarget = TARGET_GOAL;
bool Maze::mazeMapped = false;

void Maze::init() {
    currentTarget = TARGET_GOAL;
    resetPosition();
    // Try to load previously learned maze from Flash memory
    if (!loadFromFlash()) {
        resetWalls();
    }
    updateDistances(mazeMapped);
}

void Maze::resetPosition() {
    posX = 0;
    posY = 0;
    currentHeading = DIR_NORTH;
    currentTarget = TARGET_GOAL;
}

void Maze::setPosition(uint8_t x, uint8_t y, Direction heading) {
    if (x >= MAZE_WIDTH) x = MAZE_WIDTH - 1;
    if (y >= MAZE_HEIGHT) y = MAZE_HEIGHT - 1;
    posX = x;
    posY = y;
    currentHeading = (Direction)((uint8_t)heading & 3);
}

void Maze::setTarget(MazeTarget target) {
    currentTarget = target;
    updateDistances(false);
}

MazeTarget Maze::getTarget() {
    return currentTarget;
}

bool Maze::isExplorationComplete() {
    if (currentTarget != TARGET_EXPLORE) {
        return false;
    }
    // Jika tidak ada lagi sel belum dikunjungi (!visited) yang terjangkau dari posisi saat ini,
    // maka seluruh sel labirin yang dapat dijangkau telah selesai dipetakan 100%!
    for (uint8_t h = 0; h < 4; h++) {
        if (stateCost[posX][posY][h] < 0xFFFF) {
            return false;
        }
    }
    return true;
}

uint16_t Maze::getVisitedCount() {
    uint16_t count = 0;
    for (uint8_t x = 0; x < MAZE_WIDTH; x++) {
        for (uint8_t y = 0; y < MAZE_HEIGHT; y++) {
            if (visited[x][y]) count++;
        }
    }
    return count;
}

bool Maze::isAtTarget() {
    if (currentTarget == TARGET_START) {
        return isAtStart();
    }
    if (currentTarget == TARGET_EXPLORE) {
        return isExplorationComplete();
    }
    return isAtGoal();
}

void Maze::resetWalls() {
    for (uint8_t x = 0; x < MAZE_WIDTH; x++) {
        for (uint8_t y = 0; y < MAZE_HEIGHT; y++) {
            walls[x][y] = 0;
            visited[x][y] = false;
            // Outer perimeter walls
            if (y == MAZE_HEIGHT - 1) walls[x][y] |= (1 << DIR_NORTH);
            if (x == MAZE_WIDTH - 1)  walls[x][y] |= (1 << DIR_EAST);
            if (y == 0)               walls[x][y] |= (1 << DIR_SOUTH);
            if (x == 0)               walls[x][y] |= (1 << DIR_WEST);
        }
    }
    // Start cell (0, 0) East wall (standar labirin IEEE Micromouse: buka hanya ke Utara)
    setWall(0, 0, DIR_EAST);
    visited[0][0] = true;
    mazeMapped = false;
    updateDistances(false);
}

void Maze::setWall(uint8_t x, uint8_t y, Direction dir) {
    if (x >= MAZE_WIDTH || y >= MAZE_HEIGHT) return;
    walls[x][y] |= (1 << dir);

    // Complementary wall in neighbor
    int8_t nx = (int8_t)x + DX[dir];
    int8_t ny = (int8_t)y + DY[dir];
    if (nx >= 0 && nx < MAZE_WIDTH && ny >= 0 && ny < MAZE_HEIGHT) {
        Direction opp = (Direction)(((uint8_t)dir + 2) & 3);
        walls[nx][ny] |= (1 << opp);
    }
}

bool Maze::hasWall(uint8_t x, uint8_t y, Direction dir) {
    if (x >= MAZE_WIDTH || y >= MAZE_HEIGHT) return true;
    return (walls[x][y] & (1 << dir)) != 0;
}

uint8_t Maze::getX() { return posX; }
uint8_t Maze::getY() { return posY; }
Direction Maze::getHeading() { return currentHeading; }

bool Maze::isAtGoal() {
    return isGoalCell(posX, posY);
}

bool Maze::isGoalCell(uint8_t x, uint8_t y) {
    return (x >= MAZE_GOAL_MIN_X && x <= MAZE_GOAL_MAX_X) &&
           (y >= MAZE_GOAL_MIN_Y && y <= MAZE_GOAL_MAX_Y);
}

bool Maze::isAtStart() {
    return (posX == 0 && posY == 0);
}

bool Maze::isMapped() {
    return mazeMapped;
}

void Maze::updateWalls(bool frontWall, bool leftWall, bool rightWall) {
    visited[posX][posY] = true;
    Direction frontDir = currentHeading;
    Direction leftDir  = (Direction)(((uint8_t)currentHeading + 3) & 3);
    Direction rightDir = (Direction)(((uint8_t)currentHeading + 1) & 3);

    if (frontWall) setWall(posX, posY, frontDir);
    if (leftWall)  setWall(posX, posY, leftDir);
    if (rightWall) setWall(posX, posY, rightDir);

    if (isAtGoal()) {
        mazeMapped = true;
    }

    updateDistances(false);
}

// ==============================================================================
// STATE-SPACE TURN-AWARE FLOODFILL SOLVER
// Menghitung biaya optimal stateCost[x][y][heading] secara matematis (bebas loop)
// dengan penalti belokan (TURN_PENALTY_COST):
// - TARGET_GOAL    : menuju kotak Goal (optimis saat Scan, pesimis visitedOnly saat Fast Run)
// - TARGET_EXPLORE : menuju sel belum dikunjungi (!visited) terdekat di seluruh labirin
// - TARGET_START   : kembali ke (0,0) memprioritaskan sel yang sudah dikunjungi (visited)
// ==============================================================================
void Maze::updateDistances(bool visitedOnly) {
    struct StateNode {
        uint8_t x;
        uint8_t y;
        uint8_t h;
    };

    static constexpr uint16_t QUEUE_CAP = (MAZE_WIDTH * MAZE_HEIGHT * 4) + 1;
    StateNode queue[QUEUE_CAP];
    bool inQueue[MAZE_WIDTH][MAZE_HEIGHT][4];
    uint16_t head = 0;
    uint16_t tail = 0;

    for (uint8_t x = 0; x < MAZE_WIDTH; x++) {
        for (uint8_t y = 0; y < MAZE_HEIGHT; y++) {
            dist[x][y] = 0xFFFF;
            for (uint8_t h = 0; h < 4; h++) {
                stateCost[x][y][h] = 0xFFFF;
                inQueue[x][y][h] = false;
            }
        }
    }

    auto enqueueState = [&](uint8_t x, uint8_t y, uint8_t h) {
        if (!inQueue[x][y][h]) {
            inQueue[x][y][h] = true;
            queue[tail] = {x, y, h};
            tail++;
            if (tail >= QUEUE_CAP) tail = 0;
        }
    };

    if (currentTarget == TARGET_START) {
        if (!visitedOnly || visited[0][0]) {
            for (uint8_t h = 0; h < 4; h++) {
                stateCost[0][0][h] = 0;
                enqueueState(0, 0, h);
            }
        }
    } else if (currentTarget == TARGET_EXPLORE) {
        // Target adalah seluruh sel yang belum pernah di-scan (!visited)
        for (uint8_t x = 0; x < MAZE_WIDTH; x++) {
            for (uint8_t y = 0; y < MAZE_HEIGHT; y++) {
                if (!visited[x][y]) {
                    for (uint8_t h = 0; h < 4; h++) {
                        stateCost[x][y][h] = 0;
                        enqueueState(x, y, h);
                    }
                }
            }
        }
    } else {
        for (uint8_t gx = MAZE_GOAL_MIN_X; gx <= MAZE_GOAL_MAX_X; gx++) {
            for (uint8_t gy = MAZE_GOAL_MIN_Y; gy <= MAZE_GOAL_MAX_Y; gy++) {
                if (gx < MAZE_WIDTH && gy < MAZE_HEIGHT) {
                    // Pada mode Fast Run (visitedOnly), hanya tuju sel Goal yang benar-benar pernah dicapai
                    if (visitedOnly && !visited[gx][gy]) {
                        continue;
                    }
                    for (uint8_t h = 0; h < 4; h++) {
                        stateCost[gx][gy][h] = 0;
                        enqueueState(gx, gy, h);
                    }
                }
            }
        }
    }

    // Backward SPFA relaxation pada ruang state (x, y, heading)
    while (head != tail) {
        StateNode cur = queue[head];
        head++;
        if (head >= QUEUE_CAP) head = 0;
        inQueue[cur.x][cur.y][cur.h] = false;

        uint16_t curCost = stateCost[cur.x][cur.y][cur.h];

        // Sel pendahulu (px, py) yang melangkah ke arah cur.h untuk masuk ke (cur.x, cur.y)
        int8_t px = (int8_t)cur.x - DX[cur.h];
        int8_t py = (int8_t)cur.y - DY[cur.h];
        if (px < 0 || px >= MAZE_WIDTH || py < 0 || py >= MAZE_HEIGHT) {
            continue;
        }
        if (visitedOnly && (!visited[px][py] || !visited[cur.x][cur.y])) {
            continue;
        }
        if (hasWall((uint8_t)px, (uint8_t)py, (Direction)cur.h)) {
            continue;
        }

        uint16_t stepCost = FLOOD_STEP_COST;
        if (!visitedOnly && currentTarget == TARGET_START && !visited[cur.x][cur.y]) {
            stepCost += FLOOD_UNVISITED_RETURN_PENALTY;
        }

        for (uint8_t ph = 0; ph < 4; ph++) {
            uint32_t candidate = (uint32_t)curCost + stepCost + calcTurnCost((Direction)ph, (Direction)cur.h);
            if (candidate < stateCost[px][py][ph] && candidate < 0xFFFF) {
                stateCost[px][py][ph] = (uint16_t)candidate;
                enqueueState((uint8_t)px, (uint8_t)py, ph);
            }
        }
    }

    // Ringkas jarak minimum per sel (skala sel) untuk visualisasi printMaze()
    for (uint8_t x = 0; x < MAZE_WIDTH; x++) {
        for (uint8_t y = 0; y < MAZE_HEIGHT; y++) {
            uint16_t minC = 0xFFFF;
            for (uint8_t h = 0; h < 4; h++) {
                if (stateCost[x][y][h] < minC) {
                    minC = stateCost[x][y][h];
                }
            }
            dist[x][y] = (minC == 0xFFFF) ? 0xFFFF : (uint16_t)(minC / FLOOD_STEP_COST);
        }
    }
}

uint8_t Maze::getWallByte(uint8_t x, uint8_t y) {
    if (x >= MAZE_WIDTH || y >= MAZE_HEIGHT) return 0x0F;
    return walls[x][y];
}

bool Maze::hasWallAt(uint8_t x, uint8_t y, Direction dir) {
    return hasWall(x, y, dir);
}

bool Maze::isVisited(uint8_t x, uint8_t y) {
    if (x >= MAZE_WIDTH || y >= MAZE_HEIGHT) return false;
    return visited[x][y];
}

Action Maze::getNextAction() {
    if (isAtTarget()) {
        return ACTION_STOP_GOAL;
    }

    Direction bestDir = currentHeading;
    uint32_t bestCost = 0xFFFFFFFF;

    const Direction testDirs[4] = {
        currentHeading,
        (Direction)(((uint8_t)currentHeading + 1) & 3),
        (Direction)(((uint8_t)currentHeading + 3) & 3),
        (Direction)(((uint8_t)currentHeading + 2) & 3)
    };

    for (int i = 0; i < 4; i++) {
        Direction d = testDirs[i];
        if (!hasWall(posX, posY, d)) {
            int8_t nx = (int8_t)posX + DX[d];
            int8_t ny = (int8_t)posY + DY[d];
            if (nx >= 0 && nx < MAZE_WIDTH && ny >= 0 && ny < MAZE_HEIGHT) {
                uint16_t nextStateCost = stateCost[nx][ny][d];
                if (nextStateCost < 0xFFFF) {
                    uint16_t stepCost = FLOOD_STEP_COST;
                    if (currentTarget == TARGET_START && !visited[nx][ny]) {
                        stepCost += FLOOD_UNVISITED_RETURN_PENALTY;
                    }
                    uint32_t totalCost = (uint32_t)nextStateCost + stepCost + calcTurnCost(currentHeading, d);
                    if (totalCost < bestCost) {
                        bestCost = totalCost;
                        bestDir = d;
                    }
                }
            }
        }
    }

    if (bestCost == 0xFFFFFFFF) {
        if (currentTarget == TARGET_EXPLORE) {
            return ACTION_STOP_GOAL; // Semua sel yang terjangkau sudah selesai di-scan!
        }
        // Fallback jika target terisolasi: cari arah terbuka pertama yang valid
        bool foundOpen = false;
        for (int i = 0; i < 4; i++) {
            Direction d = testDirs[i];
            if (!hasWall(posX, posY, d)) {
                int8_t nx = (int8_t)posX + DX[d];
                int8_t ny = (int8_t)posY + DY[d];
                if (nx >= 0 && nx < MAZE_WIDTH && ny >= 0 && ny < MAZE_HEIGHT) {
                    bestDir = d;
                    foundOpen = true;
                    break;
                }
            }
        }
        if (!foundOpen) {
            return ACTION_STOP_GOAL;
        }
    }

    uint8_t rel = ((uint8_t)bestDir + 4 - (uint8_t)currentHeading) & 3;
    if (rel == 0) return ACTION_FORWARD;
    if (rel == 1) return ACTION_TURN_RIGHT;
    if (rel == 3) return ACTION_TURN_LEFT;
    return ACTION_TURN_AROUND;
}

void Maze::applyAction(Action action) {
    switch (action) {
        case ACTION_FORWARD: {
            int8_t nx = (int8_t)posX + DX[currentHeading];
            int8_t ny = (int8_t)posY + DY[currentHeading];
            if (nx >= 0 && nx < MAZE_WIDTH && ny >= 0 && ny < MAZE_HEIGHT) {
                posX = (uint8_t)nx;
                posY = (uint8_t)ny;
                visited[posX][posY] = true;
            }
            break;
        }
        case ACTION_TURN_LEFT:
            currentHeading = (Direction)(((uint8_t)currentHeading + 3) & 3);
            break;
        case ACTION_TURN_RIGHT:
            currentHeading = (Direction)(((uint8_t)currentHeading + 1) & 3);
            break;
        case ACTION_TURN_AROUND:
            currentHeading = (Direction)(((uint8_t)currentHeading + 2) & 3);
            break;
        case ACTION_STOP_GOAL:
            break;
    }
}

// ==============================================================================
// FAST PATH GENERATOR (ORTOGONAL & SLALOM MENGULAR KHUSUS SEL YANG SUDAH DI-SCAN)
// Menggunakan State-Space Floodfill mode PESIMIS (visitedOnly = true) agar Fast Run
// DIJAMIN 100% hanya melewati koridor yang dindingnya sudah terpetakan saat Scan,
// tidak pernah menerabas sel belum terjamah yang di belakangnya ada dinding fisik!
// ==============================================================================
static uint16_t extractOptimalVisitedCells(
    uint8_t* cellXOut,
    uint8_t* cellYOut,
    Direction* dirsOut,
    uint16_t maxCells,
    const uint16_t stateCost[MAZE_WIDTH][MAZE_HEIGHT][4],
    const bool visited[MAZE_WIDTH][MAZE_HEIGHT]
) {
    uint8_t simX = 0;
    uint8_t simY = 0;
    Direction simHeading = DIR_NORTH;
    uint16_t count = 0;
    cellXOut[count] = 0;
    cellYOut[count] = 0;
    count++;

    const uint16_t maxIters = (uint16_t)(MAZE_WIDTH * MAZE_HEIGHT * 2);
    uint16_t safetyCounter = 0;

    while (!Maze::isGoalCell(simX, simY)) {
        if (++safetyCounter > maxIters || count >= maxCells) {
            return 0;
        }

        Direction bestDir = simHeading;
        uint32_t bestCost = 0xFFFFFFFFUL;
        const Direction testDirs[4] = {
            simHeading,
            (Direction)(((uint8_t)simHeading + 1) & 3),
            (Direction)(((uint8_t)simHeading + 3) & 3),
            (Direction)(((uint8_t)simHeading + 2) & 3)
        };

        for (int i = 0; i < 4; i++) {
            Direction d = testDirs[i];
            if (!Maze::hasWallAt(simX, simY, d)) {
                int8_t nx = (int8_t)simX + DX[d];
                int8_t ny = (int8_t)simY + DY[d];
                if (nx >= 0 && nx < MAZE_WIDTH && ny >= 0 && ny < MAZE_HEIGHT && visited[nx][ny]) {
                    uint16_t nextStateCost = stateCost[nx][ny][d];
                    if (nextStateCost < 0xFFFF) {
                        uint32_t totalCost = (uint32_t)nextStateCost + FLOOD_STEP_COST + calcTurnCost(simHeading, d);
                        if (totalCost < bestCost) {
                            bestCost = totalCost;
                            bestDir = d;
                        }
                    }
                }
            }
        }

        if (bestCost == 0xFFFFFFFFUL) {
            return 0;
        }

        dirsOut[count - 1] = bestDir;
        simHeading = bestDir;
        int8_t nextX = (int8_t)simX + DX[simHeading];
        int8_t nextY = (int8_t)simY + DY[simHeading];
        if (nextX < 0 || nextX >= MAZE_WIDTH || nextY < 0 || nextY >= MAZE_HEIGHT) {
            return 0;
        }
        simX = (uint8_t)nextX;
        simY = (uint8_t)nextY;
        cellXOut[count] = simX;
        cellYOut[count] = simY;
        count++;
    }

    return count;
}

uint8_t Maze::generateFastestPath(PathStep* pathOut, uint8_t maxSteps) {
    if (pathOut == nullptr || maxSteps < 2) return 0;

    currentTarget = TARGET_GOAL;
    updateDistances(true);

    static constexpr uint16_t MAX_CELLS = (MAZE_WIDTH * MAZE_HEIGHT) + 2;
    uint8_t cellX[MAX_CELLS];
    uint8_t cellY[MAX_CELLS];
    Direction dirs[MAX_CELLS];

    uint16_t cellCount = extractOptimalVisitedCells(cellX, cellY, dirs, MAX_CELLS, stateCost, visited);
    if (cellCount < 2) return 0;

    uint16_t k = cellCount - 1;
    uint8_t outCount = 0;
    Direction curH = DIR_NORTH;
    uint8_t consecutiveFwd = 0;

    for (uint16_t i = 0; i < k; i++) {
        uint8_t rel = ((uint8_t)dirs[i] + 4 - (uint8_t)curH) & 3;
        if (rel == 0) {
            consecutiveFwd++;
        } else {
            if (consecutiveFwd > 0) {
                if (outCount + 3 >= maxSteps) return 0;
                pathOut[outCount] = {
                    CMD_SPRINT, consecutiveFwd, cellX[i], cellY[i], curH, false,
                    (float)consecutiveFwd * CELL_SIZE_MM, 0.0f
                };
                outCount++;
                consecutiveFwd = 0;
            } else if (outCount + 2 >= maxSteps) {
                return 0;
            }

            PathCommand turnCmd = (rel == 1) ? CMD_CURVE_RIGHT
                                : (rel == 3) ? CMD_CURVE_LEFT
                                             : CMD_PIVOT_180;
            curH = dirs[i];
            pathOut[outCount] = { turnCmd, 1, cellX[i], cellY[i], curH, true, 0.0f, 0.0f };
            outCount++;
            consecutiveFwd = 1;
        }
    }

    if (consecutiveFwd > 0) {
        if (outCount + 2 > maxSteps) return 0;
        pathOut[outCount] = {
            CMD_SPRINT, consecutiveFwd, cellX[k], cellY[k], curH, false,
            (float)consecutiveFwd * CELL_SIZE_MM, 0.0f
        };
        outCount++;
    }

    if (outCount + 1 > maxSteps) return 0;
    pathOut[outCount] = { CMD_FINISH, 0, cellX[k], cellY[k], curH, false, 0.0f, 0.0f };
    outCount++;
    return outCount;
}

// ==============================================================================
// SLALOM MENGULAR & 45° DIAGONAL FAST PATH COMPILER (C¹ CONTINUOUS)
// Porting 1:1 identik dengan RobotMaze.generateSlalomPath() pada Web Simulator:
// - Belokan tunggal (L/R)       -> Smooth 90° Slalom Arc (R = 90 mm)
// - Belokan ganda searah (LL/RR)-> Smooth 180° Hairpin U-Turn (R = 90 mm)
// - Tangga zig-zag (RL/LR/RLR..) -> 45° Enter -> Diagonal Sprint -> 45° Exit (R = 100 mm)
// ==============================================================================
uint8_t Maze::generateSlalomPath(PathStep* pathOut, uint8_t maxSteps) {
    if (pathOut == nullptr || maxSteps < 2) return 0;

    currentTarget = TARGET_GOAL;
    updateDistances(true);

    static constexpr uint16_t MAX_CELLS = (MAZE_WIDTH * MAZE_HEIGHT) + 2;
    uint8_t cellX[MAX_CELLS];
    uint8_t cellY[MAX_CELLS];
    Direction dirs[MAX_CELLS];
    char turns[MAX_CELLS];

    uint16_t cellCount = extractOptimalVisitedCells(cellX, cellY, dirs, MAX_CELLS, stateCost, visited);
    if (cellCount < 2) return 0;

    const uint16_t k = cellCount - 1;
    turns[0] = 'S';
    for (uint16_t i = 1; i < k; i++) {
        uint8_t rel = ((uint8_t)dirs[i] + 4 - (uint8_t)dirs[i - 1]) & 3;
        if (rel == 0)      turns[i] = 'S';
        else if (rel == 1) turns[i] = 'R';
        else if (rel == 3) turns[i] = 'L';
        else               turns[i] = 'U';
    }

    const float L = CELL_SIZE_MM;
    const float H = L * 0.5f;
    const float R90 = CURVE_TURN_RADIUS_MM;
    const float R45 = DIAG_CURVE_RADIUS_MM;
    const float dT45 = R45 * 0.41421356f; // R45 * tan(22.5 deg) = 41.421356 mm
    const float diagUnitMm = H * 1.41421356f; // 90 * sqrt(2) = 127.27922 mm

    uint8_t outCount = 0;

    auto emitStraight = [&](float distMm, uint8_t tx, uint8_t ty, Direction th) -> bool {
        if (distMm <= 0.5f) return true;
        if (outCount > 0 && pathOut[outCount - 1].cmd == CMD_SPRINT) {
            pathOut[outCount - 1].distanceMm += distMm;
            float cellsF = pathOut[outCount - 1].distanceMm / L;
            uint8_t c = (cellsF < 1.0f) ? 1 : (uint8_t)(cellsF + 0.5f);
            pathOut[outCount - 1].cellCount = c;
            pathOut[outCount - 1].targetX = tx;
            pathOut[outCount - 1].targetY = ty;
            pathOut[outCount - 1].targetHeading = th;
            return true;
        }
        if (outCount + 2 > maxSteps) return false;
        float cellsF = distMm / L;
        uint8_t c = (cellsF < 1.0f) ? 1 : (uint8_t)(cellsF + 0.5f);
        pathOut[outCount++] = { CMD_SPRINT, c, tx, ty, th, false, distMm, 0.0f };
        return true;
    };

    // Jika jalur awal dari Start (0,0) tidak menghadap Utara, lakukan pivot awal di tempat
    if (dirs[0] != DIR_NORTH) {
        if (outCount + 2 > maxSteps) return 0;
        uint8_t rel0 = ((uint8_t)dirs[0] + 4 - (uint8_t)DIR_NORTH) & 3;
        PathCommand pivotCmd = (rel0 == 1) ? CMD_CURVE_RIGHT
                             : (rel0 == 3) ? CMD_CURVE_LEFT
                                           : CMD_PIVOT_180;
        pathOut[outCount++] = { pivotCmd, 1, 0, 0, dirs[0], true, 0.0f, 0.0f };
    }

    float pendingStraightMm = H; // 90 mm dari pusat Start (0,0) ke tepi M_0
    uint16_t i = 1;
    while (i < k) {
        if (turns[i] == 'S') {
            pendingStraightMm += L;
            i++;
            continue;
        }

        uint16_t j = i;
        while (j + 1 < k && (turns[j + 1] == 'R' || turns[j + 1] == 'L')) {
            j++;
        }
        uint16_t runLen = j - i + 1;

        bool isAlternating = (runLen >= 2);
        for (uint16_t t = i + 1; t <= j; t++) {
            if (turns[t] == turns[t - 1]) {
                isAlternating = false;
                break;
            }
        }

        if (isAlternating && pendingStraightMm > (dT45 + 1.0f)) {
            if (!emitStraight(pendingStraightMm - dT45, cellX[i], cellY[i], dirs[i - 1])) return 0;

            bool enterLeft = (turns[i] == 'L');
            bool exitLeft  = (turns[j] == 'L');

            if (outCount + 4 > maxSteps) return 0;
            pathOut[outCount++] = {
                enterLeft ? CMD_DIAG_ENTER_LEFT : CMD_DIAG_ENTER_RIGHT,
                1, cellX[i], cellY[i], dirs[i], false, 0.0f, R45
            };

            float diagDistMm = ((float)runLen * diagUnitMm) - (2.0f * dT45);
            if (diagDistMm > 0.5f) {
                uint8_t runCountByte = (runLen > 255) ? 255 : (uint8_t)runLen;
                pathOut[outCount++] = {
                    CMD_DIAG_SPRINT, runCountByte, cellX[j], cellY[j], dirs[j], false, diagDistMm, 0.0f
                };
            }

            pathOut[outCount++] = {
                exitLeft ? CMD_DIAG_EXIT_LEFT : CMD_DIAG_EXIT_RIGHT,
                1, cellX[j], cellY[j], dirs[j], false, 0.0f, R45
            };

            pendingStraightMm = -dT45;
            i = j + 1;
        } else {
            if (!emitStraight(pendingStraightMm, cellX[i], cellY[i], dirs[i - 1])) return 0;
            pendingStraightMm = 0.0f;

            uint16_t t = i;
            while (t <= j) {
                if (t + 1 <= j && turns[t] == turns[t + 1]) {
                    bool isLeft = (turns[t] == 'L');
                    if (outCount + 2 > maxSteps) return 0;
                    pathOut[outCount++] = {
                        isLeft ? CMD_UTURN_LEFT : CMD_UTURN_RIGHT,
                        2, cellX[t + 1], cellY[t + 1], dirs[t + 1], false, 0.0f, R90
                    };
                    t += 2;
                } else {
                    bool isLeft = (turns[t] == 'L');
                    if (outCount + 2 > maxSteps) return 0;
                    pathOut[outCount++] = {
                        isLeft ? CMD_CURVE_LEFT : CMD_CURVE_RIGHT,
                        1, cellX[t], cellY[t], dirs[t], false, 0.0f, R90
                    };
                    t += 1;
                }
            }
            i = j + 1;
        }
    }

    pendingStraightMm += H;
    if (!emitStraight(pendingStraightMm, cellX[k], cellY[k], dirs[k - 1])) return 0;

    if (outCount + 1 > maxSteps) return 0;
    pathOut[outCount++] = { CMD_FINISH, 0, cellX[k], cellY[k], dirs[k - 1], false, 0.0f, 0.0f };
    return outCount;
}

// ==============================================================================
// FLASH PERSISTENCE (MEMORI FLASH SECTOR 7 F411 / SECTOR 5 F401 + CHECKSUM)
// Menyimpan dinding (bit 0..3) sekaligus flag visited (bit 4) pada setiap sel.
// ==============================================================================
uint32_t Maze::computeChecksum(const uint8_t packed[MAZE_WIDTH][MAZE_HEIGHT]) {
    // FNV-1a 32-bit checksum atas magic + seluruh matriks sel terpaket (walls + visited)
    uint32_t hash = 2166136261UL;
    const uint32_t magic = FLASH_MAZE_MAGIC;
    for (uint8_t b = 0; b < 4; b++) {
        hash ^= (magic >> (b * 8)) & 0xFF;
        hash *= 16777619UL;
    }
    const uint8_t* rawBytes = &packed[0][0];
    for (size_t i = 0; i < MAZE_WIDTH * MAZE_HEIGHT; i++) {
        hash ^= rawBytes[i];
        hash *= 16777619UL;
    }
    return hash;
}

bool Maze::saveToFlash() {
    uint8_t packed[MAZE_WIDTH][MAZE_HEIGHT];
    for (uint8_t x = 0; x < MAZE_WIDTH; x++) {
        for (uint8_t y = 0; y < MAZE_HEIGHT; y++) {
            packed[x][y] = (walls[x][y] & FLASH_WALL_MASK) | (visited[x][y] ? FLASH_VISITED_BIT : 0);
        }
    }

    HAL_FLASH_Unlock();

    // Bersihkan seluruh flag error Flash sebelum operasi Erase/Program (wajib pada STM32F4)
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                           FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

    FLASH_EraseInitTypeDef EraseInitStruct = {};
    EraseInitStruct.TypeErase = FLASH_TYPEERASE_SECTORS;
    EraseInitStruct.Sector = FLASH_MAZE_SECTOR;
    EraseInitStruct.NbSectors = 1;
    EraseInitStruct.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    uint32_t PageError = 0;
    if (HAL_FLASHEx_Erase(&EraseInitStruct, &PageError) != HAL_OK) {
        HAL_FLASH_Lock();
        return false;
    }

    // 1. Tulis Magic Number (Format v2: 0xA55B + width + height)
    uint32_t addr = FLASH_MAZE_ADDR;
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, FLASH_MAZE_MAGIC) != HAL_OK) {
        HAL_FLASH_Lock();
        return false;
    }
    addr += 4;

    // 2. Tulis matriks walls+visited per 32-bit word secara aman (tanpa unaligned/OOB read)
    const uint8_t* rawBytes = &packed[0][0];
    const size_t totalBytes = sizeof(packed);
    for (size_t offset = 0; offset < totalBytes; offset += 4) {
        uint32_t word = 0xFFFFFFFFUL;
        size_t chunk = (totalBytes - offset >= 4) ? 4 : (totalBytes - offset);
        memcpy(&word, rawBytes + offset, chunk);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, word) != HAL_OK) {
            HAL_FLASH_Lock();
            return false;
        }
        addr += 4;
    }

    // 3. Tulis Checksum 32-bit untuk verifikasi integritas data saat booting
    uint32_t checksum = computeChecksum(packed);
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, checksum) != HAL_OK) {
        HAL_FLASH_Lock();
        return false;
    }

    HAL_FLASH_Lock();
    mazeMapped = true;
    return true;
}

bool Maze::loadFromFlash() {
    const uint32_t* flashPtr = reinterpret_cast<const uint32_t*>(FLASH_MAZE_ADDR);
    if (*flashPtr != FLASH_MAZE_MAGIC) {
        return false; // Tidak ada peta valid di Flash (atau format lama tanpa flag visited)
    }

    const uint8_t* dataPtr = reinterpret_cast<const uint8_t*>(flashPtr + 1);
    const size_t totalBytes = MAZE_WIDTH * MAZE_HEIGHT;
    const size_t paddedWords = (totalBytes + 3) / 4;
    const uint32_t storedChecksum = *(flashPtr + 1 + paddedWords);

    // Salin ke buffer sementara dan verifikasi checksum sebelum menimpa peta aktif
    uint8_t packed[MAZE_WIDTH][MAZE_HEIGHT];
    memcpy(packed, dataPtr, totalBytes);

    if (computeChecksum(packed) != storedChecksum) {
        return false; // Data Flash rusak / tidak valid
    }

    for (uint8_t x = 0; x < MAZE_WIDTH; x++) {
        for (uint8_t y = 0; y < MAZE_HEIGHT; y++) {
            walls[x][y]   = packed[x][y] & FLASH_WALL_MASK;
            visited[x][y] = (packed[x][y] & FLASH_VISITED_BIT) != 0;
        }
    }
    mazeMapped = true;
    return true;
}

void Maze::printMaze() {
    DBG_PRINT(F("\n--- MICROMOUSE "));
    DBG_PRINT(MAZE_WIDTH);
    DBG_PRINT(F("x"));
    DBG_PRINT(MAZE_HEIGHT);
    DBG_PRINTLN(F(" FLOODFILL MAP ---"));
    for (int8_t y = MAZE_HEIGHT - 1; y >= 0; y--) {
        // North walls
        for (uint8_t x = 0; x < MAZE_WIDTH; x++) {
            DBG_PRINT(hasWall(x, y, DIR_NORTH) ? "+---" : "+   ");
        }
        DBG_PRINTLN("+");

        // West/East walls and distances
        for (uint8_t x = 0; x < MAZE_WIDTH; x++) {
            DBG_PRINT(hasWall(x, y, DIR_WEST) ? "|" : " ");
            if (x == posX && y == posY) {
                DBG_PRINT(" * ");
            } else if (dist[x][y] == 0xFFFF) {
                DBG_PRINT("---");
            } else {
                if (dist[x][y] < 10) DBG_PRINT("  ");
                else if (dist[x][y] < 100) DBG_PRINT(" ");
                DBG_PRINT(dist[x][y]);
            }
        }
        DBG_PRINTLN("|");
    }
    for (uint8_t x = 0; x < MAZE_WIDTH; x++) DBG_PRINT("+---");
    DBG_PRINTLN("+");
}
