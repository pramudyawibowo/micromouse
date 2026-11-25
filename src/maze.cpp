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
    updateDistances();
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
    updateDistances();
}

MazeTarget Maze::getTarget() {
    return currentTarget;
}

bool Maze::isAtTarget() {
    if (currentTarget == TARGET_START) {
        return isAtStart();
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
    updateDistances();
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

    updateDistances();
}

// ==============================================================================
// STATE-SPACE TURN-AWARE FLOODFILL SOLVER
// Menghitung biaya optimal stateCost[x][y][heading] secara matematis (bebas loop)
// dengan penalti belokan (TURN_PENALTY_COST) dan prioritas sel visited saat pulang.
// ==============================================================================
void Maze::updateDistances() {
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
        for (uint8_t h = 0; h < 4; h++) {
            stateCost[0][0][h] = 0;
            enqueueState(0, 0, h);
        }
    } else {
        for (uint8_t gx = MAZE_GOAL_MIN_X; gx <= MAZE_GOAL_MAX_X; gx++) {
            for (uint8_t gy = MAZE_GOAL_MIN_Y; gy <= MAZE_GOAL_MAX_Y; gy++) {
                if (gx < MAZE_WIDTH && gy < MAZE_HEIGHT) {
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
        if (hasWall((uint8_t)px, (uint8_t)py, (Direction)cur.h)) {
            continue;
        }

        uint16_t stepCost = FLOOD_STEP_COST;
        if (currentTarget == TARGET_START && !visited[cur.x][cur.y]) {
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
// FAST PATH GENERATOR (JALUR TERCEPAT ORTOGONAL BERPRIORITAS KORIDOR LURUS)
// Menggunakan stateCost dari State-Space Floodfill sehingga bebas loop dan
// mengompresi koridor lurus panjang menjadi satu perintah CMD_SPRINT(N).
// ==============================================================================
uint8_t Maze::generateFastestPath(PathStep* pathOut, uint8_t maxSteps) {
    if (pathOut == nullptr || maxSteps < 2) return 0;

    currentTarget = TARGET_GOAL;
    updateDistances();

    static constexpr uint8_t MAX_RAW_STEPS = 128;
    PathStep rawPath[MAX_RAW_STEPS];
    uint8_t simX = 0;
    uint8_t simY = 0;
    Direction simHeading = DIR_NORTH;
    uint8_t rawStepCount = 0;
    uint8_t consecutiveFwd = 0;

    const uint8_t stepLimit = (maxSteps < MAX_RAW_STEPS) ? maxSteps : MAX_RAW_STEPS;
    uint16_t safetyCounter = 0;
    const uint16_t maxIters = (uint16_t)(MAZE_WIDTH * MAZE_HEIGHT * 2);

    while (!isGoalCell(simX, simY)) {
        if (++safetyCounter > maxIters) {
            return 0; // Safety abort jika tidak konvergen
        }

        Direction bestDir = simHeading;
        uint32_t bestCost = 0xFFFFFFFF;

        const Direction testDirs[4] = {
            simHeading,
            (Direction)(((uint8_t)simHeading + 1) & 3),
            (Direction)(((uint8_t)simHeading + 3) & 3),
            (Direction)(((uint8_t)simHeading + 2) & 3)
        };

        for (int i = 0; i < 4; i++) {
            Direction d = testDirs[i];
            if (!hasWall(simX, simY, d)) {
                int8_t nx = (int8_t)simX + DX[d];
                int8_t ny = (int8_t)simY + DY[d];
                if (nx >= 0 && nx < MAZE_WIDTH && ny >= 0 && ny < MAZE_HEIGHT) {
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

        // Goal tidak dapat dicapai dari posisi saat ini
        if (bestCost == 0xFFFFFFFF) {
            return 0;
        }

        uint8_t rel = ((uint8_t)bestDir + 4 - (uint8_t)simHeading) & 3;
        if (rel == 0) {
            consecutiveFwd++;
        } else {
            // Pastikan ruang buffer cukup untuk flush sprint + belokan + sprint akhir + finish
            if (consecutiveFwd > 0) {
                if (rawStepCount + 3 >= stepLimit) return 0;
                rawPath[rawStepCount].cmd = CMD_SPRINT;
                rawPath[rawStepCount].cellCount = consecutiveFwd;
                rawStepCount++;
                consecutiveFwd = 0;
            } else if (rawStepCount + 2 >= stepLimit) {
                return 0;
            }

            if (rel == 1) {
                rawPath[rawStepCount].cmd = CMD_CURVE_RIGHT;
            } else if (rel == 3) {
                rawPath[rawStepCount].cmd = CMD_CURVE_LEFT;
            } else {
                rawPath[rawStepCount].cmd = CMD_PIVOT_180;
            }
            rawPath[rawStepCount].cellCount = 1;
            rawStepCount++;
            simHeading = bestDir;
            consecutiveFwd = 1; // Langsung melangkah 1 sel setelah berbelok
        }

        int8_t nextX = (int8_t)simX + DX[simHeading];
        int8_t nextY = (int8_t)simY + DY[simHeading];
        if (nextX < 0 || nextX >= MAZE_WIDTH || nextY < 0 || nextY >= MAZE_HEIGHT) {
            return 0;
        }
        simX = (uint8_t)nextX;
        simY = (uint8_t)nextY;
    }

    if (consecutiveFwd > 0) {
        if (rawStepCount + 2 > stepLimit) return 0;
        rawPath[rawStepCount].cmd = CMD_SPRINT;
        rawPath[rawStepCount].cellCount = consecutiveFwd;
        rawStepCount++;
    }

    if (rawStepCount + 1 > stepLimit) return 0;
    rawPath[rawStepCount].cmd = CMD_FINISH;
    rawPath[rawStepCount].cellCount = 0;
    rawStepCount++;

    for (uint8_t i = 0; i < rawStepCount; i++) {
        pathOut[i] = rawPath[i];
    }
    return rawStepCount;
}

// ==============================================================================
// FLASH PERSISTENCE (MEMORI FLASH SECTOR 7 F411 / SECTOR 5 F401 + CHECKSUM)
// ==============================================================================
uint32_t Maze::computeChecksum() {
    // FNV-1a 32-bit checksum atas magic + seluruh matriks dinding
    uint32_t hash = 2166136261UL;
    const uint32_t magic = FLASH_MAZE_MAGIC;
    for (uint8_t b = 0; b < 4; b++) {
        hash ^= (magic >> (b * 8)) & 0xFF;
        hash *= 16777619UL;
    }
    const uint8_t* rawBytes = &walls[0][0];
    for (size_t i = 0; i < sizeof(walls); i++) {
        hash ^= rawBytes[i];
        hash *= 16777619UL;
    }
    return hash;
}

bool Maze::saveToFlash() {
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

    // 1. Tulis Magic Number
    uint32_t addr = FLASH_MAZE_ADDR;
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, FLASH_MAZE_MAGIC) != HAL_OK) {
        HAL_FLASH_Lock();
        return false;
    }
    addr += 4;

    // 2. Tulis matriks dinding per 32-bit word secara aman (tanpa unaligned/OOB read)
    const uint8_t* rawBytes = &walls[0][0];
    const size_t totalBytes = sizeof(walls);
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
    uint32_t checksum = computeChecksum();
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
        return false; // Tidak ada peta valid di Flash
    }

    const uint8_t* dataPtr = reinterpret_cast<const uint8_t*>(flashPtr + 1);
    const size_t totalBytes = sizeof(walls);
    const size_t paddedWords = (totalBytes + 3) / 4;
    const uint32_t storedChecksum = *(flashPtr + 1 + paddedWords);

    // Salin ke buffer sementara dan verifikasi checksum sebelum menimpa peta aktif
    uint8_t tempWalls[MAZE_WIDTH][MAZE_HEIGHT];
    memcpy(tempWalls, dataPtr, totalBytes);

    uint32_t hash = 2166136261UL;
    const uint32_t magic = FLASH_MAZE_MAGIC;
    for (uint8_t b = 0; b < 4; b++) {
        hash ^= (magic >> (b * 8)) & 0xFF;
        hash *= 16777619UL;
    }
    const uint8_t* tempBytes = &tempWalls[0][0];
    for (size_t i = 0; i < totalBytes; i++) {
        hash ^= tempBytes[i];
        hash *= 16777619UL;
    }

    if (hash != storedChecksum) {
        return false; // Data Flash rusak / format lama tidak kompatibel
    }

    memcpy(walls, tempWalls, totalBytes);
    memset(visited, 1, sizeof(visited));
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
