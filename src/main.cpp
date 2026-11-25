#include <Arduino.h>
#include "config.h"
#include "buzzer.h"
#include "motors.h"
#include "encoders.h"
#include "sensors.h"
#include "imu.h"
#include "battery.h"
#include "ui.h"
#include "navigator.h"
#include "maze.h"
#include "display.h"

// Direction coordinate offsets: North, East, South, West
static const int8_t DIR_DX[4] = {0, 1, 0, -1};
static const int8_t DIR_DY[4] = {1, 0, -1, 0};

enum OperatingMode : uint8_t {
    MODE_IDLE = 0,
    MODE_TEST_DIAGNOSTICS = 1,
    MODE_WALL_FOLLOWER = 2,
    MODE_SCAN_MAZE = 3,
    MODE_FAST_RUN = 4,
    MODE_CALIBRATE = 5
};

static uint8_t selectedMenuMode = 1;
static uint8_t fastRunSpeedTier = SPEED_TIER_AGGRESSIVE; // Default: Tier 2 (Agresif Cepat)
static uint32_t lapStartTime = 0;
static bool running = false;
static uint32_t lastDiagPrint = 0;
static uint32_t lastDisplayUpdate = 0;

// Forward declarations
void printMenu();
void runDiagnostics();
void runWallFollower();
void runScanMazeStep();
void runFastRun();
void returnToStartCalmly();
void runCalibration();
void startSelectedMode();

static void abortRunWithAlert() {
    running = false;
    Navigator::emergencyStop();
    Buzzer::playAlert();
    if (Display::isConnected()) {
        Display::showMenu(selectedMenuMode, false, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
    }
}

static bool canCruiseThroughNextCell(Direction heading) {
    int8_t nx = (int8_t)Maze::getX() + DIR_DX[heading];
    int8_t ny = (int8_t)Maze::getY() + DIR_DY[heading];
    if (nx < 0 || nx >= MAZE_WIDTH || ny < 0 || ny >= MAZE_HEIGHT) {
        return false;
    }
    bool isTarget = (Maze::getTarget() == TARGET_START) ? (nx == 0 && ny == 0) : Maze::isGoalCell((uint8_t)nx, (uint8_t)ny);
    uint16_t frontThresh = Sensors::getFrontThreshold();
    uint16_t safeMargin = (frontThresh > 50) ? (frontThresh - 50) : frontThresh;
    return (!isTarget &&
            !Maze::hasWallAt((uint8_t)nx, (uint8_t)ny, heading) &&
            Sensors::getFiltered().frontCenter < safeMargin);
}

// Sensor-Based Reality & Corridor Guard:
// Sensor IR fisik selalu menjadi otoritas tertinggi agar robot tidak pernah menabrak dinding nyata.
static Action applySensorRealityGuard(Action next, bool front, bool left, bool right) {
    // 1. Kunci lorong lurus saat menjelajah menuju GOAL (kecuali jika Floodfill memilih putar balik)
    if (Maze::getTarget() == TARGET_GOAL && left && right && !front) {
        if (next != ACTION_FORWARD && next != ACTION_TURN_AROUND) {
            DBG_PRINTLN(F("[CORRIDOR GUARD] Di dalam lorong lurus (kiri/kanan dinding, depan buka) -> Lanjut MAJU!"));
            next = ACTION_FORWARD;
        }
    }

    // 2. Anti-tabrak dinding fisik kiri
    if (next == ACTION_TURN_LEFT && left) {
        DBG_PRINTLN(F("[SENSOR GUARD] Dinding fisik kiri terdeteksi! Batalkan belok kiri."));
        Maze::setWall(Maze::getX(), Maze::getY(), (Direction)(((uint8_t)Maze::getHeading() + 3) & 3));
        Maze::updateDistances();
        next = Maze::getNextAction();
        if (next == ACTION_TURN_LEFT) {
            next = (!front) ? ACTION_FORWARD : ((!right) ? ACTION_TURN_RIGHT : ACTION_TURN_AROUND);
        }
    }

    // 3. Anti-tabrak dinding fisik kanan
    if (next == ACTION_TURN_RIGHT && right) {
        DBG_PRINTLN(F("[SENSOR GUARD] Dinding fisik kanan terdeteksi! Batalkan belok kanan."));
        Maze::setWall(Maze::getX(), Maze::getY(), (Direction)(((uint8_t)Maze::getHeading() + 1) & 3));
        Maze::updateDistances();
        next = Maze::getNextAction();
        if (next == ACTION_TURN_RIGHT) {
            next = (!front) ? ACTION_FORWARD : ((!left) ? ACTION_TURN_LEFT : ACTION_TURN_AROUND);
        }
    }

    // 4. Anti-tabrak dinding fisik depan
    if (next == ACTION_FORWARD && front) {
        DBG_PRINTLN(F("[SENSOR GUARD] Dinding fisik depan terdeteksi! Cari arah belokan terbuka."));
        Maze::setWall(Maze::getX(), Maze::getY(), Maze::getHeading());
        Maze::updateDistances();
        next = Maze::getNextAction();
        if (next == ACTION_FORWARD) {
            next = (!left) ? ACTION_TURN_LEFT : ((!right) ? ACTION_TURN_RIGHT : ACTION_TURN_AROUND);
        }
    }

    return next;
}

void printMenu() {
    DBG_PRINTLN(F("\n=============================================="));
    DBG_PRINTLN(F("         MICROMOUSE v0.1 (STM32F411)          "));
    DBG_PRINTLN(F("=============================================="));
    DBG_PRINT(F("Battery Voltage: "));
    DBG_PRINT(Battery::getVoltage(), 2);
    DBG_PRINT(F("V ("));
    DBG_PRINT(Battery::getPercentage());
    DBG_PRINTLN(F("%)"));
    DBG_PRINT(F("Learned Maze Saved in Memory: "));
    DBG_PRINTLN(Maze::isMapped() ? F("YES [READY FOR FAST RUN]") : F("NO [SCAN REQUIRED]"));
    DBG_PRINTLN(F("Controls:"));
    DBG_PRINTLN(F("  [SW1] - Cycle Operating Mode (1-5)"));
    DBG_PRINTLN(F("  [SW2] - Speed Tier (Mode 4) / Sensor Calibration"));
    DBG_PRINTLN(F("  [SW3] - EMERGENCY BRAKE / Rem Darurat"));
    DBG_PRINTLN(F("  [SW4] - START / STOP Selected Mode"));
    DBG_PRINTLN(F("Serial Terminal Commands:"));
    DBG_PRINTLN(F("  '1' atau 'diag' : Buka Diagnostic sensor & battery"));
    DBG_PRINTLN(F("  '2' atau 'wall' : Mode Wall Follower"));
    DBG_PRINTLN(F("  '3' atau 'scan' : Mode Scan Maze"));
    DBG_PRINTLN(F("  '4' atau 'fast' : Mode Fast Run"));
    DBG_PRINTLN(F("  '5' atau 'cal'  : Mode Kalibrasi"));
    DBG_PRINTLN(F("  'motor' / 'test': Tes putar kedua motor maju 1.5 detik"));
    DBG_PRINTLN(F("  's' atau 'stop' : Hentikan robot"));
    DBG_PRINTLN(F("  'map'           : Tampilkan peta labirin ASCII"));
    DBG_PRINTLN(F("  'sim'           : Tes simulasi solver Floodfill"));
    DBG_PRINTLN(F("  'tier' / 'tier1..3': Ganti Fast Run Speed Tier"));
    DBG_PRINTLN(F("  'buzzer on/off' : Toggle suara buzzer"));
    DBG_PRINTLN(F("  'help' / 'menu' : Tampilkan menu ini"));
    DBG_PRINTLN(F("\nAvailable Modes:"));
    DBG_PRINTLN(F("  1: Hardware & Sensor Diagnostics (Live Stream)"));
    DBG_PRINTLN(F("  2: Basic Wall Follower"));
    DBG_PRINTLN(F("  3: Scan Maze (Floodfill Mapping -> Save to Flash)"));
    DBG_PRINTLN(F("  4: FAST RUN (Jalur Tercepat & Sprint Multi-Sel)"));
    DBG_PRINTLN(F("  5: In-Situ Sensor & Gyro Calibration"));
    DBG_PRINTLN(F("----------------------------------------------"));
    DBG_PRINT(F("Selected: Mode "));
    DBG_PRINT(selectedMenuMode);
    if (selectedMenuMode == MODE_FAST_RUN) {
        DBG_PRINT(F(" [TIER "));
        DBG_PRINT(fastRunSpeedTier);
        DBG_PRINT(F("]"));
    }
    DBG_PRINTLN();

    if (Display::isConnected()) {
        Display::showMenu(selectedMenuMode, running, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
    }
}

void setup() {
#if ENABLE_SERIAL_DEBUG
    Serial.begin(115200);

    // Tunggu koneksi Serial Monitor aktif (maksimal 2.5 detik agar tidak hang jika offline)
    uint32_t serialWaitStart = millis();
    while (!Serial && (millis() - serialWaitStart < 2500)) {
        delay(10);
    }
#else
    // Matikan USB CDC peripheral agar pin PA11 dan PA12 terlepas menjadi GPIO digital normal
    Serial.end();
#endif

    // Kunci ADC STM32 ke native 12-bit (0 - 4095) agar pembacaan Battery dan Sensor IR akurat
    analogReadResolution(12);

    // Initialize hardware modules
    UI::init();
    Buzzer::init();
    Battery::init();
    Motors::init();
    Encoders::init();
    Sensors::init();
    IMU::init();
    Display::init();
    Maze::init();

    // Otomatis pilih mode default cerdas:
    // Jika peta labirin sudah tersimpan di Flash -> Langsung MODE 4 (Fast Run)
    // Jika peta labirin belum ada -> Langsung MODE 3 (Scan Maze)
    if (Maze::isMapped()) {
        selectedMenuMode = MODE_FAST_RUN;
    } else {
        selectedMenuMode = MODE_SCAN_MAZE;
    }

    // Welcome sound & visual feedback
    if (Display::isConnected()) {
        Display::showSplash(Battery::getVoltage());
    }
    UI::blinkAll(2, 80);
    Buzzer::playStartup();

#if ENABLE_LEDS
    if (selectedMenuMode == MODE_SCAN_MAZE) {
        UI::setLed1(true);
        UI::setLed2(true);
    } else if (selectedMenuMode == MODE_FAST_RUN) {
        UI::setLed1(false);
        UI::setLed2(false);
    }
#endif

    if (Display::isConnected()) {
        delay(800);
        Display::showMenu(selectedMenuMode, running, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
    }

    printMenu();
}

void runDiagnostics() {
    Sensors::update();
    IMU::update();

    if (millis() - lastDiagPrint > 100) {
        lastDiagPrint = millis();
        IRSensorData ir = Sensors::getFiltered();

        DBG_PRINT(F("BAT: "));
        DBG_PRINT(Battery::getVoltage(), 2);
        DBG_PRINT(F("V | IR [L:"));
        DBG_PRINT(ir.left);
        DBG_PRINT(F(" FL:"));
        DBG_PRINT(ir.frontLeft);
        DBG_PRINT(F(" FC:"));
        DBG_PRINT(ir.frontCenter);
        DBG_PRINT(F(" FR:"));
        DBG_PRINT(ir.frontRight);
        DBG_PRINT(F(" R:"));
        DBG_PRINT(ir.right);
        DBG_PRINT(F("] | WALLS: ["));
        DBG_PRINT(Sensors::hasWallLeft() ? "L " : ". ");
        DBG_PRINT(Sensors::hasWallFront() ? "F " : ". ");
        DBG_PRINT(Sensors::hasWallRight() ? "R" : ".");
        DBG_PRINT(F("] | ENC: "));
        if (Encoders::isAvailable()) {
            DBG_PRINT(F("[L:"));
            DBG_PRINT(Encoders::getLeftTicks());
            DBG_PRINT(F(" R:"));
            DBG_PRINT(Encoders::getRightTicks());
            DBG_PRINT(F(" ("));
            DBG_PRINT(Encoders::getAverageDistanceMm(), 1);
            DBG_PRINT(F("mm)]"));
        } else {
            DBG_PRINT(F("[N20 NO-ENCODER]"));
        }
        DBG_PRINT(F(" | YAW: "));
        DBG_PRINT(IMU::getYaw(), 1);
        DBG_PRINTLN(F(" deg"));

#if ENABLE_LEDS
        UI::setLed1(Sensors::hasWallLeft());
        UI::setLed2(Sensors::hasWallRight());
#endif
        UI::setOnboardLed(Sensors::hasWallFront());

        if (Display::isConnected()) {
            Display::showDiagnostics(
                ir,
                Sensors::hasWallLeft(),
                Sensors::hasWallFront(),
                Sensors::hasWallRight(),
                IMU::getYaw(),
                Encoders::getAverageDistanceMm(),
                Battery::getVoltage()
            );
        }
    }
}

void runWallFollower() {
    Sensors::update();
    IMU::update();
    IRSensorData ir = Sensors::getFiltered();

    if (UI::checkEmergencyStop()) {
        abortRunWithAlert();
        return;
    }

    uint16_t frontThresh = Sensors::getFrontThreshold();
    // Hanya berhenti & belok jika dinding depan benar-benar terdeteksi fisik nyata
    if (Sensors::hasWallFront() && ir.frontCenter >= frontThresh) {
        Navigator::emergencyStop();
        Buzzer::beep(1500, 40);
        delay(40);

        Navigator::ensureFrontWallClearance();

        Sensors::flushFilter();
        bool ok = true;
        if (!Sensors::hasWallLeft()) {
            ok = Navigator::turn90(true, SCAN_SPEED_TURN);
        } else if (!Sensors::hasWallRight()) {
            ok = Navigator::turn90(false, SCAN_SPEED_TURN);
        } else {
            ok = Navigator::turn180(SCAN_SPEED_TURN);
        }
        if (!ok) {
            abortRunWithAlert();
            return;
        }
        delay(50);
    } else {
        uint16_t safeMargin = (frontThresh > 50) ? (frontThresh - 50) : frontThresh;
        bool stopAtEnd = (ir.frontCenter > safeMargin);
        if (!Navigator::moveForwardCell(SCAN_SPEED_FORWARD, stopAtEnd)) {
            abortRunWithAlert();
            return;
        }
        if (stopAtEnd) delay(40);
    }
}

// ==============================================================================
// MODE 3: SCAN MAZE (EKSPLORASI FLOODFILL HINGGA FINISH & SIMPAN DI MEMORY FLASH)
// ==============================================================================
void runScanMazeStep() {
    Sensors::update();
    IMU::update();

    if (UI::checkEmergencyStop()) {
        abortRunWithAlert();
        return;
    }

    // 1. FASE 1: Jika robot sedang menuju GOAL dan berhasil sampai di Finish
    if (Maze::getTarget() == TARGET_GOAL && Maze::isAtGoal()) {
        Navigator::emergencyStop();

        // Petakan dinding sel Finish terlebih dahulu sebelum disimpan ke Flash
        Sensors::flushFilter();
        Maze::updateWalls(Sensors::hasWallFront(), Sensors::hasWallLeft(), Sensors::hasWallRight());

        UI::blinkAll(3, 50);
        Buzzer::beep(2000, 80);
        delay(80);
        Buzzer::beep(2500, 150);

        uint32_t lapDuration = millis() - lapStartTime;
        DBG_PRINTLN(F("\n=============================================="));
        DBG_PRINTLN(F(">>> FINISH (GOAL) TERCAPAI! PETA DISIMPAN <<<"));
        DBG_PRINT(F("WAKTU SCAN MENUJU GOAL: "));
        DBG_PRINT((float)lapDuration / 1000.0f, 3);
        DBG_PRINTLN(F(" detik"));
        DBG_PRINTLN(F("Langsung memulai perjalanan kembali ke START (0,0)..."));
        DBG_PRINTLN(F("=============================================="));

        Maze::saveToFlash();
        Maze::printMaze();

        if (Display::isConnected()) {
            Display::showLapResult(lapDuration, fastRunSpeedTier, true);
            delay(800);
        }

        // Beralih target Floodfill ke Start (0,0)
        Maze::setTarget(TARGET_START);
        lapStartTime = millis();
        delay(200);
        return;
    }

    // 2. FASE 2: Jika robot sedang kembali ke START dan telah sampai di sel (0,0)
    if (Maze::getTarget() == TARGET_START && Maze::isAtStart()) {
        Navigator::emergencyStop();

        // Putar robot menghadap UTARA (DIR_NORTH) agar siap di kotak start
        Direction h = Maze::getHeading();
        bool orientOk = true;
        if (h == DIR_SOUTH) {
            orientOk = Navigator::turn180(RETURN_SPEED_TURN);
        } else if (h == DIR_WEST) {
            orientOk = Navigator::turn90(false, RETURN_SPEED_TURN); // Belok kanan menghadap Utara
        } else if (h == DIR_EAST) {
            orientOk = Navigator::turn90(true, RETURN_SPEED_TURN);  // Belok kiri menghadap Utara
        }
        if (!orientOk) {
            abortRunWithAlert();
            return;
        }
        Maze::setPosition(0, 0, DIR_NORTH);

        uint32_t lapDuration = millis() - lapStartTime;
        UI::blinkAll(6, 60);
        Buzzer::playVictory();

        DBG_PRINTLN(F("\n========================================================"));
        DBG_PRINTLN(F(">>> BERHASIL KEMBALI DI START (0,0) DENGAN AMAN! <<<"));
        DBG_PRINT(F("TOTAL WAKTU PULANG KE START: "));
        DBG_PRINT((float)lapDuration / 1000.0f, 3);
        DBG_PRINTLN(F(" detik"));
        DBG_PRINTLN(F("Orientasi telah disetel menghadap UTARA."));
        DBG_PRINTLN(F("Peta labirin lengkap telah disimpan ke Flash Memory."));
        DBG_PRINTLN(F("Sekarang robot SIAP MENJALANKAN MODE 4 (FAST RUN)!"));
        DBG_PRINTLN(F("========================================================"));

        Maze::saveToFlash();
        Maze::printMaze();

        if (Display::isConnected()) {
            Display::showLapResult(lapDuration, fastRunSpeedTier, false);
            delay(2000);
        }

        // Reset target kembali ke GOAL untuk siklus berikutnya
        Maze::setTarget(TARGET_GOAL);
        selectedMenuMode = MODE_FAST_RUN; // Otomatis siap MODE 4 (Fast Run) untuk start berikutnya!
        running = false;
        if (Display::isConnected()) {
            Display::showMenu(selectedMenuMode, false, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
        }
        return;
    }

    // 3. Baca sensor IR dan simpan dinding yang terdeteksi
    Sensors::update();
    IMU::update();
    bool front = Sensors::hasWallFront();
    bool left  = Sensors::hasWallLeft();
    bool right = Sensors::hasWallRight();
    Maze::updateWalls(front, left, right);

    // 4. Tentukan langkah optimal dari State-Space Floodfill + Sensor Guard
    Action next = Maze::getNextAction();
    next = applySensorRealityGuard(next, front, left, right);

    float fwdSpeed  = (Maze::getTarget() == TARGET_START) ? RETURN_SPEED_FORWARD : SCAN_SPEED_FORWARD;
    float turnSpeed = (Maze::getTarget() == TARGET_START) ? RETURN_SPEED_TURN : SCAN_SPEED_TURN;

    // Kurangi frekuensi display update agar tidak membebani I2C bus (tiap ~500ms saja)
    static uint32_t lastScanDisplayUpdate = 0;
    if (Display::isConnected() && (millis() - lastScanDisplayUpdate > 500)) {
        lastScanDisplayUpdate = millis();
        Display::showMazeStatus(Maze::getX(), Maze::getY(), Maze::getHeading(), next, false);
    }

    DBG_PRINT(F("Pos ("));
    DBG_PRINT(Maze::getX());
    DBG_PRINT(F(","));
    DBG_PRINT(Maze::getY());
    DBG_PRINT(F(") Dir: "));
    DBG_PRINT(Maze::getHeading());
    DBG_PRINT(Maze::getTarget() == TARGET_START ? F(" [RETURN->START] Action: ") : F(" [SCAN->GOAL] Action: "));

    switch (next) {
        case ACTION_FORWARD: {
            DBG_PRINTLN(F("FORWARD"));
            bool stopAtEnd = !(left && right && !front && canCruiseThroughNextCell(Maze::getHeading()));
            if (!Navigator::moveForwardCell(fwdSpeed, stopAtEnd)) {
                abortRunWithAlert();
                return;
            }
            Maze::applyAction(ACTION_FORWARD);
            break;
        }

        case ACTION_TURN_LEFT: {
            DBG_PRINTLN(F("TURN LEFT 90 -> FORWARD"));
            if (!Navigator::turn90(true, turnSpeed)) {
                abortRunWithAlert();
                return;
            }
            Maze::applyAction(ACTION_TURN_LEFT);
            Direction newH = Maze::getHeading();
            if (Sensors::hasWallFront()) {
                // Dinding tak terduga di depan setelah berbelok: catat ke peta, jangan maju!
                Maze::setWall(Maze::getX(), Maze::getY(), newH);
                Maze::updateDistances();
                break;
            }
            bool stopAtEnd = !canCruiseThroughNextCell(newH);
            if (!Navigator::moveForwardCell(fwdSpeed, stopAtEnd)) {
                abortRunWithAlert();
                return;
            }
            Maze::applyAction(ACTION_FORWARD);
            break;
        }

        case ACTION_TURN_RIGHT: {
            DBG_PRINTLN(F("TURN RIGHT 90 -> FORWARD"));
            if (!Navigator::turn90(false, turnSpeed)) {
                abortRunWithAlert();
                return;
            }
            Maze::applyAction(ACTION_TURN_RIGHT);
            Direction newH = Maze::getHeading();
            if (Sensors::hasWallFront()) {
                Maze::setWall(Maze::getX(), Maze::getY(), newH);
                Maze::updateDistances();
                break;
            }
            bool stopAtEnd = !canCruiseThroughNextCell(newH);
            if (!Navigator::moveForwardCell(fwdSpeed, stopAtEnd)) {
                abortRunWithAlert();
                return;
            }
            Maze::applyAction(ACTION_FORWARD);
            break;
        }

        case ACTION_TURN_AROUND: {
            DBG_PRINTLN(F("TURN 180 -> FORWARD"));
            if (!Navigator::turn180(turnSpeed)) {
                abortRunWithAlert();
                return;
            }
            Maze::applyAction(ACTION_TURN_AROUND);
            Direction newH = Maze::getHeading();
            if (Sensors::hasWallFront()) {
                Maze::setWall(Maze::getX(), Maze::getY(), newH);
                Maze::updateDistances();
                break;
            }
            bool stopAtEnd = !canCruiseThroughNextCell(newH);
            if (!Navigator::moveForwardCell(fwdSpeed, stopAtEnd)) {
                abortRunWithAlert();
                return;
            }
            Maze::applyAction(ACTION_FORWARD);
            break;
        }

        case ACTION_STOP_GOAL:
            Navigator::emergencyStop();
            running = false;
            break;
    }

    if (UI::checkEmergencyStop()) {
        abortRunWithAlert();
        return;
    }
}

// ==============================================================================
// MODE 4: FAST RUN (JALUR TERCEPAT: SPRINT MULTI-SEL & PIVOT 90° PRESISI)
// ==============================================================================
void runFastRun() {
    DBG_PRINTLN(F("\n=============================================="));
    DBG_PRINTLN(F(">>> STARTING FAST RUN (JALUR TERCEPAT) <<<"));
    DBG_PRINTLN(F("Menggunakan kompresi sprint lurus & pivot 90 presisi"));
    DBG_PRINT(F("Speed Tier Aktif: "));
    DBG_PRINT(fastRunSpeedTier);
    if (fastRunSpeedTier == SPEED_TIER_SAFE) DBG_PRINTLN(F(" [TIER 1: SAFE]"));
    else if (fastRunSpeedTier == SPEED_TIER_AGGRESSIVE) DBG_PRINTLN(F(" [TIER 2: AGGR]"));
    else if (fastRunSpeedTier == SPEED_TIER_INSANE) DBG_PRINTLN(F(" [TIER 3: INSANE]"));
    DBG_PRINTLN(F("=============================================="));

    if (!Maze::isMapped()) {
        DBG_PRINTLN(F("PERINGATAN: Peta labirin belum tersimpan di memori!"));
        DBG_PRINTLN(F("Silakan jalankan MODE 3 (Scan Maze) terlebih dahulu."));
        abortRunWithAlert();
        return;
    }

    // Set kecepatan dinamis sesuai Tier terpilih
    float sprintSpd     = TIER2_SPRINT_SPEED;
    float curveSpd      = TIER2_CURVE_SPEED;
    float diagSprintSpd = TIER2_DIAG_SPRINT_SPEED;
    float diagCurveSpd  = TIER2_DIAG_CURVE_SPEED;

    if (fastRunSpeedTier == SPEED_TIER_SAFE) {
        sprintSpd     = TIER1_SPRINT_SPEED;
        curveSpd      = TIER1_CURVE_SPEED;
        diagSprintSpd = TIER1_DIAG_SPRINT_SPEED;
        diagCurveSpd  = TIER1_DIAG_CURVE_SPEED;
    } else if (fastRunSpeedTier == SPEED_TIER_INSANE) {
        sprintSpd     = TIER3_SPRINT_SPEED;
        curveSpd      = TIER3_CURVE_SPEED;
        diagSprintSpd = TIER3_DIAG_SPRINT_SPEED;
        diagCurveSpd  = TIER3_DIAG_CURVE_SPEED;
    }

    Maze::setTarget(TARGET_GOAL);
    Maze::updateDistances();
    Maze::resetPosition();
    IMU::resetYaw();

    static constexpr uint8_t MAX_PATH_STEPS = 128;
    PathStep path[MAX_PATH_STEPS];
    uint8_t totalSteps = Maze::generateFastestPath(path, MAX_PATH_STEPS);

    if (totalSteps == 0) {
        DBG_PRINTLN(F("[ERROR] Jalur valid menuju Goal tidak ditemukan pada peta saat ini!"));
        abortRunWithAlert();
        return;
    }

    DBG_PRINT(F("Total Langkah Jalur Tercepat: "));
    DBG_PRINTLN(totalSteps);

    for (uint8_t s = 0; s < totalSteps; s++) {
        DBG_PRINT(F(" [Langkah "));
        DBG_PRINT(s + 1);
        DBG_PRINT(F("]: "));
        switch (path[s].cmd) {
            case CMD_SPRINT:
                DBG_PRINT(F("SPRINT "));
                DBG_PRINT(path[s].cellCount);
                DBG_PRINTLN(F(" sel"));
                break;
            case CMD_CURVE_LEFT:
                DBG_PRINTLN(F("PIVOT BELOK KIRI 90"));
                break;
            case CMD_CURVE_RIGHT:
                DBG_PRINTLN(F("PIVOT BELOK KANAN 90"));
                break;
            case CMD_PIVOT_180:
                DBG_PRINTLN(F("PIVOT 180"));
                break;
            case CMD_DIAG_ENTER_LEFT:
                DBG_PRINTLN(F("DIAG ENTER LEFT 45"));
                break;
            case CMD_DIAG_ENTER_RIGHT:
                DBG_PRINTLN(F("DIAG ENTER RIGHT 45"));
                break;
            case CMD_DIAG_SPRINT:
                DBG_PRINT(F("DIAG SPRINT "));
                DBG_PRINT(path[s].cellCount);
                DBG_PRINTLN(F(" step"));
                break;
            case CMD_DIAG_EXIT_LEFT:
                DBG_PRINTLN(F("DIAG EXIT LEFT 45"));
                break;
            case CMD_DIAG_EXIT_RIGHT:
                DBG_PRINTLN(F("DIAG EXIT RIGHT 45"));
                break;
            case CMD_FINISH:
                DBG_PRINTLN(F("FINISH / GOAL"));
                break;
        }
    }

    for (uint8_t i = 0; i < totalSteps; i++) {
        if (!running) break;

        if (Display::isConnected()) {
            Display::showFastRunStep(i, totalSteps, path[i].cmd, path[i].cellCount);
        }

        switch (path[i].cmd) {
            case CMD_SPRINT: {
                DBG_PRINT(F("Step "));
                DBG_PRINT(i + 1);
                DBG_PRINT(F(": SPRINT "));
                DBG_PRINT(path[i].cellCount);
                DBG_PRINTLN(F(" cells"));
                if (!Navigator::sprintDistance(path[i].cellCount * CELL_SIZE_MM, sprintSpd, true)) {
                    abortRunWithAlert();
                    return;
                }
                int16_t nx = (int16_t)Maze::getX() + ((int16_t)path[i].cellCount * DIR_DX[Maze::getHeading()]);
                int16_t ny = (int16_t)Maze::getY() + ((int16_t)path[i].cellCount * DIR_DY[Maze::getHeading()]);
                if (nx >= 0 && nx < MAZE_WIDTH && ny >= 0 && ny < MAZE_HEIGHT) {
                    Maze::setPosition((uint8_t)nx, (uint8_t)ny, Maze::getHeading());
                }
                break;
            }

            case CMD_CURVE_LEFT: {
                DBG_PRINT(F("Step "));
                DBG_PRINT(i + 1);
                DBG_PRINTLN(F(": BELOK PIVOT KIRI 90 DERAJAT"));
                if (!Navigator::turn90(true, curveSpd)) {
                    abortRunWithAlert();
                    return;
                }
                Direction newH = (Direction)(((uint8_t)Maze::getHeading() + 3) & 3);
                Maze::setPosition(Maze::getX(), Maze::getY(), newH);
                break;
            }

            case CMD_CURVE_RIGHT: {
                DBG_PRINT(F("Step "));
                DBG_PRINT(i + 1);
                DBG_PRINTLN(F(": BELOK PIVOT KANAN 90 DERAJAT"));
                if (!Navigator::turn90(false, curveSpd)) {
                    abortRunWithAlert();
                    return;
                }
                Direction newH = (Direction)(((uint8_t)Maze::getHeading() + 1) & 3);
                Maze::setPosition(Maze::getX(), Maze::getY(), newH);
                break;
            }

            case CMD_DIAG_ENTER_LEFT:
                DBG_PRINT(F("Step "));
                DBG_PRINT(i + 1);
                DBG_PRINTLN(F(": DIAG ENTER LEFT (Smooth 45 Curve Left)"));
                if (!Navigator::smoothCurveTurn45(true, diagCurveSpd)) {
                    abortRunWithAlert();
                    return;
                }
                break;

            case CMD_DIAG_ENTER_RIGHT:
                DBG_PRINT(F("Step "));
                DBG_PRINT(i + 1);
                DBG_PRINTLN(F(": DIAG ENTER RIGHT (Smooth 45 Curve Right)"));
                if (!Navigator::smoothCurveTurn45(false, diagCurveSpd)) {
                    abortRunWithAlert();
                    return;
                }
                break;

            case CMD_DIAG_SPRINT:
                DBG_PRINT(F("Step "));
                DBG_PRINT(i + 1);
                DBG_PRINT(F(": DIAG SPRINT "));
                DBG_PRINT(path[i].cellCount);
                DBG_PRINTLN(F(" diagonal steps (Post Balancing)"));
                if (!Navigator::sprintDiagonal(path[i].cellCount, diagSprintSpd)) {
                    abortRunWithAlert();
                    return;
                }
                break;

            case CMD_DIAG_EXIT_LEFT:
                DBG_PRINT(F("Step "));
                DBG_PRINT(i + 1);
                DBG_PRINTLN(F(": DIAG EXIT LEFT (Smooth 45 Curve Left)"));
                if (!Navigator::smoothCurveTurn45(true, diagCurveSpd)) {
                    abortRunWithAlert();
                    return;
                }
                break;

            case CMD_DIAG_EXIT_RIGHT:
                DBG_PRINT(F("Step "));
                DBG_PRINT(i + 1);
                DBG_PRINTLN(F(": DIAG EXIT RIGHT (Smooth 45 Curve Right)"));
                if (!Navigator::smoothCurveTurn45(false, diagCurveSpd)) {
                    abortRunWithAlert();
                    return;
                }
                break;

            case CMD_PIVOT_180: {
                DBG_PRINT(F("Step "));
                DBG_PRINT(i + 1);
                DBG_PRINTLN(F(": PIVOT 180"));
                if (!Navigator::turn180(curveSpd)) {
                    abortRunWithAlert();
                    return;
                }
                Direction newH = (Direction)(((uint8_t)Maze::getHeading() + 2) & 3);
                Maze::setPosition(Maze::getX(), Maze::getY(), newH);
                break;
            }

            case CMD_FINISH: {
                uint32_t lapDuration = millis() - lapStartTime;
                DBG_PRINTLN(F("\n>>> FINISH! GOAL TERCAPAI DENGAN WAKTU TERCEPAT! <<<"));
                DBG_PRINT(F("STOPWATCH LAP TIME: "));
                DBG_PRINT((float)lapDuration / 1000.0f, 3);
                DBG_PRINTLN(F(" detik"));

                Navigator::emergencyStop();
                Buzzer::playVictory();
                UI::blinkAll(4, 50);

                if (Display::isConnected()) {
                    Display::showLapResult(lapDuration, fastRunSpeedTier, true);
                    delay(800);
                }

                DBG_PRINTLN(F("Langsung kembali ke Start (0,0)..."));
                delay(300);

                returnToStartCalmly();
                running = false;
                if (Display::isConnected()) {
                    Display::showMenu(selectedMenuMode, false, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
                }
                return;
            }
        }
    }

    Navigator::emergencyStop();
    running = false;
    if (Display::isConnected()) {
        Display::showMenu(selectedMenuMode, false, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
    }
}

// ==============================================================================
// RETURN TO START CALMLY (KEMBALI KE KOTAK (0,0) DENGAN KECEPATAN RETURN_SPEED)
// ==============================================================================
void returnToStartCalmly() {
    DBG_PRINTLN(F("\n=============================================="));
    DBG_PRINTLN(F(">>> MEMULAI PERJALANAN KEMBALI KE START (0,0) <<<"));
    DBG_PRINT(F("Kecepatan Return: "));
    DBG_PRINT((int)RETURN_SPEED_FORWARD);
    DBG_PRINTLN(F(" PWM"));
    DBG_PRINTLN(F("=============================================="));

    Maze::setTarget(TARGET_START);

    while (running && !Maze::isAtStart()) {
        if (UI::checkEmergencyStop()) {
            abortRunWithAlert();
            return;
        }

        Sensors::update();
        IMU::update();

        // Update walls jika ada informasi baru
        bool front = Sensors::hasWallFront();
        bool left  = Sensors::hasWallLeft();
        bool right = Sensors::hasWallRight();
        Maze::updateWalls(front, left, right);

        Action next = Maze::getNextAction();
        if (next == ACTION_STOP_GOAL) break;
        next = applySensorRealityGuard(next, front, left, right);

        if (Display::isConnected()) {
            Display::showMazeStatus(Maze::getX(), Maze::getY(), Maze::getHeading(), next, false);
        }

        switch (next) {
            case ACTION_FORWARD: {
                bool stopAtEnd = !(left && right && !front && canCruiseThroughNextCell(Maze::getHeading()));
                if (!Navigator::moveForwardCell(RETURN_SPEED_FORWARD, stopAtEnd)) {
                    abortRunWithAlert();
                    return;
                }
                Maze::applyAction(ACTION_FORWARD);
                if (stopAtEnd) delay(30);
                break;
            }
            case ACTION_TURN_LEFT: {
                if (!Navigator::turn90(true, RETURN_SPEED_TURN)) {
                    abortRunWithAlert();
                    return;
                }
                Maze::applyAction(ACTION_TURN_LEFT);
                delay(30);
                if (Sensors::hasWallFront()) {
                    Maze::setWall(Maze::getX(), Maze::getY(), Maze::getHeading());
                    Maze::updateDistances();
                    break;
                }
                if (!Navigator::moveForwardCell(RETURN_SPEED_FORWARD, true)) {
                    abortRunWithAlert();
                    return;
                }
                Maze::applyAction(ACTION_FORWARD);
                delay(30);
                break;
            }
            case ACTION_TURN_RIGHT: {
                if (!Navigator::turn90(false, RETURN_SPEED_TURN)) {
                    abortRunWithAlert();
                    return;
                }
                Maze::applyAction(ACTION_TURN_RIGHT);
                delay(30);
                if (Sensors::hasWallFront()) {
                    Maze::setWall(Maze::getX(), Maze::getY(), Maze::getHeading());
                    Maze::updateDistances();
                    break;
                }
                if (!Navigator::moveForwardCell(RETURN_SPEED_FORWARD, true)) {
                    abortRunWithAlert();
                    return;
                }
                Maze::applyAction(ACTION_FORWARD);
                delay(30);
                break;
            }
            case ACTION_TURN_AROUND: {
                if (!Navigator::turn180(RETURN_SPEED_TURN)) {
                    abortRunWithAlert();
                    return;
                }
                Maze::applyAction(ACTION_TURN_AROUND);
                delay(30);
                if (Sensors::hasWallFront()) {
                    Maze::setWall(Maze::getX(), Maze::getY(), Maze::getHeading());
                    Maze::updateDistances();
                    break;
                }
                if (!Navigator::moveForwardCell(RETURN_SPEED_FORWARD, true)) {
                    abortRunWithAlert();
                    return;
                }
                Maze::applyAction(ACTION_FORWARD);
                delay(30);
                break;
            }
            default:
                break;
        }
    }

    // Jika dibatalkan atau belum tiba di (0,0), jangan orientasi / jangan simpan Flash
    if (!running || !Maze::isAtStart()) {
        Navigator::emergencyStop();
        return;
    }

    // Orientasikan robot menghadap UTARA saat tiba di kotak (0,0)
    Direction h = Maze::getHeading();
    bool orientOk = true;
    if (h == DIR_SOUTH) {
        orientOk = Navigator::turn180(RETURN_SPEED_TURN);
    } else if (h == DIR_WEST) {
        orientOk = Navigator::turn90(false, RETURN_SPEED_TURN);
    } else if (h == DIR_EAST) {
        orientOk = Navigator::turn90(true, RETURN_SPEED_TURN);
    }
    if (!orientOk) {
        abortRunWithAlert();
        return;
    }
    Maze::setPosition(0, 0, DIR_NORTH);

    Navigator::emergencyStop();
    Buzzer::beep(2400, 250);
    Maze::saveToFlash();
    Maze::setTarget(TARGET_GOAL);

    if (Display::isConnected()) {
        Display::showMazeStatus(0, 0, DIR_NORTH, ACTION_STOP_GOAL, true);
    }

    DBG_PRINTLN(F("\n========================================================"));
    DBG_PRINTLN(F(">>> ROBOT BERHASIL KEMBALI DI START (0,0) DENGAN AMAN! <<<"));
    DBG_PRINTLN(F("Orientasi: Menghadap UTARA. Siap untuk Start berikutnya!"));
    DBG_PRINTLN(F("========================================================"));
}

void runCalibration() {
    DBG_PRINTLN(F("\n>>> STARTING CALIBRATION <<<"));
    DBG_PRINTLN(F("Keep the micromouse stationary inside a standard maze cell..."));
    if (Display::isConnected()) {
        Display::showCalibration("Calibrating Gyro...", false);
    }
    Buzzer::beep(1000, 100);
    delay(1000);

    DBG_PRINTLN(F("Calibrating Gyro bias..."));
    IMU::calibrate();

    if (Display::isConnected()) {
        Display::showCalibration("Calibrating IR...", false);
    }
    DBG_PRINTLN(F("Calibrating IR Sensor thresholds..."));
    Sensors::calibrateThresholds();

    if (Display::isConnected()) {
        Display::showCalibration("CALIBRATION OK", true);
        delay(1200);
        Display::showMenu(selectedMenuMode, false, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
    }

    Buzzer::playConfirm();
    DBG_PRINTLN(F(">>> CALIBRATION COMPLETE! <<<"));
    running = false;
}

// ==============================================================================
// START SELECTED MODE (START DENGAN HITUNG MUNDUR & KALIBRASI GYRO OTOMATIS)
// Pengguna memilih mode SEBELUM robot ditaruh. Saat ditaruh di kotak Start,
// pengguna tinggal tekan SW4 (START). Sistem memberikan jeda ~2 detik hitung mundur
// (agar tangan sempat dilepas) lalu mengunci nol-bias Gyro MPU6050 di lantai sel.
// ==============================================================================
void startSelectedMode() {
    // 1. LiPo Low-Voltage Cutoff Protection (hanya blokir mode yang menggerakkan motor)
    bool needsMotors = (selectedMenuMode == MODE_WALL_FOLLOWER ||
                        selectedMenuMode == MODE_SCAN_MAZE ||
                        selectedMenuMode == MODE_FAST_RUN);
    if (needsMotors && Battery::isCritical()) {
        DBG_PRINT(F("\n[CRITICAL ERROR] TEGANGAN BATERAI DI BAWAH "));
        DBG_PRINT(BATTERY_CRITICAL_VOLTAGE, 2);
        DBG_PRINTLN(F("V!"));
        DBG_PRINTLN(F("Motor dikunci untuk melindungi sel LiPo dari over-discharge!"));
        if (Display::isConnected()) {
            Display::showCalibration("LOW BATT CRITICAL!", true);
        }
        for (int i = 0; i < 4; i++) {
            Buzzer::beep(800, 150);
            delay(100);
        }
        running = false;
        return;
    }

    if (Battery::getVoltage() < 0.8f) {
        DBG_PRINTLN(F("[INFO] Mode berjalan tanpa baterai (daya USB / bench test)."));
    }

    if (selectedMenuMode == MODE_FAST_RUN && !Maze::isMapped()) {
        DBG_PRINTLN(F("\nPERINGATAN: Peta labirin belum tersimpan di memori!"));
        DBG_PRINTLN(F("Silakan jalankan MODE 3 (Scan Maze) terlebih dahulu."));
        Buzzer::playAlert();
        running = false;
        return;
    }

    running = true;
    UI::resetEmergencyStop();
    Buzzer::playConfirm();
    DBG_PRINT(F("\n>>> STARTING MODE "));
    DBG_PRINTLN(selectedMenuMode);

    if (selectedMenuMode == MODE_SCAN_MAZE || selectedMenuMode == MODE_FAST_RUN) {
        Maze::resetPosition();
        if (selectedMenuMode == MODE_SCAN_MAZE) {
            Maze::resetWalls(); // Reset peta dinding agar scan baru dimulai dari peta bersih
        }

        DBG_PRINTLN(F("Robot ditaruh di sel Start (0,0). Lepaskan tangan Anda..."));
        if (Display::isConnected()) {
            Display::showCalibration("HAND CLEARANCE...", false);
        }

        // Detik 1: Beep peringatan tangan dilepaskan + Auto Ambient Light Calibration
        Buzzer::beep(1700, 60);
        if (UI::checkEmergencyStop()) {
            abortRunWithAlert();
            return;
        }
        if (Display::isConnected()) {
            Display::showCalibration("CALIB AMBIENT...", false);
        }
        Sensors::calibrateAmbient(60);
        delay(200);
        if (UI::checkEmergencyStop()) {
            abortRunWithAlert();
            return;
        }

        // Detik 2: Penguncian Nol-Bias Gyro MPU6050 di Lantai Sel Start (Diam Stabil)
        if (Display::isConnected()) {
            Display::showCalibration("LOCKING GYRO...", false);
        }
        Buzzer::beep(2000, 60);
        delay(200);
        if (UI::checkEmergencyStop()) {
            abortRunWithAlert();
            return;
        }
        IMU::calibrate();
        IMU::resetYaw();
        delay(150);
        if (UI::checkEmergencyStop()) {
            abortRunWithAlert();
            return;
        }

        // Pastikan Yaw MPU6050 terkunci di 0.00° dan reset status rem darurat sebelum berangkat
        IMU::resetYaw();
        UI::resetEmergencyStop();

        // GO! Catat lapStartTime untuk Stopwatch
        lapStartTime = millis();
        Buzzer::beep(2500, 180);
        UI::blinkAll(2, 40);
        DBG_PRINTLN(F(">>> GO! ROBOT BERANGKAT! <<<"));
    }
}

void handleSerialCommands() {
#if ENABLE_SERIAL_DEBUG
    if (!Serial.available()) return;
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toLowerCase();

    if (cmd == "help" || cmd == "menu") {
        printMenu();
    } else if (cmd == "tier" || cmd == "speed") {
        fastRunSpeedTier++;
        if (fastRunSpeedTier > SPEED_TIER_INSANE) fastRunSpeedTier = SPEED_TIER_SAFE;
        printMenu();
    } else if (cmd == "tier1" || cmd == "safe") {
        fastRunSpeedTier = SPEED_TIER_SAFE;
        printMenu();
    } else if (cmd == "tier2" || cmd == "aggr") {
        fastRunSpeedTier = SPEED_TIER_AGGRESSIVE;
        printMenu();
    } else if (cmd == "tier3" || cmd == "insane") {
        fastRunSpeedTier = SPEED_TIER_INSANE;
        printMenu();
    } else if (cmd == "diag" || cmd == "1") {
        selectedMenuMode = MODE_TEST_DIAGNOSTICS;
        startSelectedMode();
        if (Display::isConnected()) Display::showMenu(selectedMenuMode, running, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
    } else if (cmd == "wall" || cmd == "2") {
        selectedMenuMode = MODE_WALL_FOLLOWER;
        startSelectedMode();
        if (Display::isConnected()) Display::showMenu(selectedMenuMode, running, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
    } else if (cmd == "scan" || cmd == "3") {
        selectedMenuMode = MODE_SCAN_MAZE;
        startSelectedMode();
        if (Display::isConnected()) Display::showMenu(selectedMenuMode, running, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
    } else if (cmd == "fast" || cmd == "4") {
        selectedMenuMode = MODE_FAST_RUN;
        startSelectedMode();
        if (Display::isConnected()) Display::showMenu(selectedMenuMode, running, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
    } else if (cmd == "cal" || cmd == "5") {
        selectedMenuMode = MODE_CALIBRATE;
        startSelectedMode();
        if (Display::isConnected()) Display::showMenu(selectedMenuMode, running, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
    } else if (cmd == "stop" || cmd == "s") {
        abortRunWithAlert();
    } else if (cmd == "map") {
        Maze::printMaze();
    } else if (cmd == "buzzer on" || cmd == "buzzer 1") {
        Buzzer::setEnabled(true);
        DBG_PRINTLN(F("[BUZZER] DI-AKTIFKAN (ON)"));
    } else if (cmd == "buzzer off" || cmd == "buzzer 0") {
        Buzzer::setEnabled(false);
        DBG_PRINTLN(F("[BUZZER] DI-NONAKTIFKAN (OFF)"));
    } else if (cmd == "sim") {
        DBG_PRINTLN(F("\n--- SIMULASI FLOODFILL SOLVER ---"));
        Maze::resetPosition();
        Maze::setTarget(TARGET_GOAL);
        Maze::updateDistances();
        DBG_PRINT(F("Posisi Awal: ("));
        DBG_PRINT(Maze::getX());
        DBG_PRINT(F(","));
        DBG_PRINT(Maze::getY());
        DBG_PRINTLN(F(")"));
        Action nextAct = Maze::getNextAction();
        DBG_PRINT(F("Rekomendasi Action Pertama: "));
        switch (nextAct) {
            case ACTION_FORWARD: DBG_PRINTLN(F("MAJU (ACTION_FORWARD)")); break;
            case ACTION_TURN_LEFT: DBG_PRINTLN(F("BELOK KIRI (ACTION_TURN_LEFT)")); break;
            case ACTION_TURN_RIGHT: DBG_PRINTLN(F("BELOK KANAN (ACTION_TURN_RIGHT)")); break;
            case ACTION_TURN_AROUND: DBG_PRINTLN(F("PUTAR BALIK (ACTION_TURN_AROUND)")); break;
            case ACTION_STOP_GOAL: DBG_PRINTLN(F("STOP DI GOAL (ACTION_STOP_GOAL)")); break;
        }
        Maze::printMaze();
    } else if (cmd == "motor" || cmd == "test") {
        DBG_PRINTLN(F("\n--- TES MOTOR DRV8833 (MAJU 1.5 DETIK @ 160 PWM) ---"));
        Motors::enable();
        Motors::setSpeeds(160, 160);
        delay(1500);
        Motors::brake();
        delay(50);
        Motors::disable();
        DBG_PRINTLN(F(">>> Tes Motor Selesai! <<<"));
    }
#endif
}

void loop() {
    UI::update();
    handleSerialCommands();

    // Check low battery secara periodik (tiap 500ms) agar tidak menghambat loop utama
    // Buzzer peringatan hanya berbunyi saat IDLE agar tidak memblokir kendali motor saat berjalan!
    static uint32_t lastBatCheck = 0;
    static uint32_t lastLowBatWarn = 0;
    if (millis() - lastBatCheck >= 500) {
        lastBatCheck = millis();
        if (Battery::isLow()) {
#if ENABLE_LEDS
            UI::setLed2(true);
#endif
            if (!running && (millis() - lastLowBatWarn > 4000)) {
                lastLowBatWarn = millis();
                Buzzer::beep(600, 80);
            }
        }
    }

    // --- BUTTON CONTROLS (Sesuai Skematik EasyEDA, README, & OLED Display) ---
    // SW1: Cycle Menu Mode (1-5) - Dilakukan sebelum robot ditaruh
    if (UI::wasButtonClicked(BTN_SW1)) {
        selectedMenuMode++;
        if (selectedMenuMode > 5) selectedMenuMode = 1;
        DBG_PRINT(F("Selected Mode: "));
        DBG_PRINTLN(selectedMenuMode);

#if ENABLE_LEDS
        switch (selectedMenuMode) {
            case MODE_TEST_DIAGNOSTICS: // Mode 1: LED1 ON, LED2 OFF
                UI::setLed1(true);
                UI::setLed2(false);
                break;
            case MODE_WALL_FOLLOWER:    // Mode 2: LED1 OFF, LED2 ON
                UI::setLed1(false);
                UI::setLed2(true);
                break;
            case MODE_SCAN_MAZE:        // Mode 3: LED1 ON, LED2 ON (Keduanya Nyala)
                UI::setLed1(true);
                UI::setLed2(true);
                break;
            case MODE_FAST_RUN:         // Mode 4: LED1 OFF, LED2 OFF (Keduanya Mati)
                UI::setLed1(false);
                UI::setLed2(false);
                break;
            case MODE_CALIBRATE:        // Mode 5: Kedip 3x lalu OFF
                for (int k = 0; k < 3; k++) {
                    UI::setLed1(true);
                    UI::setLed2(true);
                    delay(80);
                    UI::setLed1(false);
                    UI::setLed2(false);
                    delay(80);
                }
                break;
        }
#endif

        // Audio feedback: Buzzer SELALU berbunyi bip N kali sesuai nomor mode terpilih!
        for (uint8_t b = 0; b < selectedMenuMode; b++) {
            Buzzer::beep(2000, 80);
            delay(50);
        }

        if (Display::isConnected()) {
            Display::showMenu(selectedMenuMode, running, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
        }
    }

    // SW4: START / STOP (Tombol Utama Start / Stop Jalan - PC14)
    if (UI::wasButtonClicked(BTN_SW4)) {
        if (!running) {
            startSelectedMode();
        } else {
            DBG_PRINTLN(F(">>> STOPPED BY SW4 <<<"));
            abortRunWithAlert();
            return;
        }

        if (Display::isConnected()) {
            Display::showMenu(selectedMenuMode, running, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
        }
    }

    // SW3: EMERGENCY BRAKE (Rem Darurat Utama - PC15)
    if (UI::wasButtonClicked(BTN_SW3)) {
        DBG_PRINTLN(F(">>> EMERGENCY BRAKE ACTIVATED (SW3) <<<"));
        abortRunWithAlert();
    }

    // SW2: Cycle Speed Tier (jika di Menu Mode 4) ATAU In-Situ Calibration shortcut (PB12)
    if (UI::wasButtonClicked(BTN_SW2)) {
        if (!running && selectedMenuMode == MODE_FAST_RUN) {
            fastRunSpeedTier++;
            if (fastRunSpeedTier > SPEED_TIER_INSANE) fastRunSpeedTier = SPEED_TIER_SAFE;
            DBG_PRINT(F("Fast Run Speed Tier diubah ke: TIER "));
            DBG_PRINTLN(fastRunSpeedTier);
            // Beep indicator sesuai tier (1 beep = Safe, 2 beeps = Aggr, 3 beeps = Insane)
            for (uint8_t t = 0; t < fastRunSpeedTier; t++) {
                Buzzer::beep(2400 + (t * 200), 50);
                delay(60);
            }
            if (Display::isConnected()) {
                Display::showMenu(selectedMenuMode, running, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
            }
        } else if (!running) {
            runCalibration();
        }
    }

    // --- EXECUTE ACTIVE MODE ---
    if (running) {
        switch (selectedMenuMode) {
            case MODE_TEST_DIAGNOSTICS:
                runDiagnostics();
                break;
            case MODE_WALL_FOLLOWER:
                runWallFollower();
                break;
            case MODE_SCAN_MAZE:
                runScanMazeStep();
                break;
            case MODE_FAST_RUN:
                runFastRun();
                break;
            case MODE_CALIBRATE:
                runCalibration();
                break;
        }
    } else {
        // Idle heartbeat, hot-plug check & display refresh
        static uint32_t lastHeartbeat = 0;
        static uint32_t lastOledProbe = 0;

        // Auto-detect jika OLED baru saja dicolokkan saat robot sudah menyala (setiap 2.5 detik)
        if (millis() - lastOledProbe > 2500) {
            lastOledProbe = millis();
            if (!Display::isConnected()) {
                if (Display::checkConnection()) {
                    Display::showMenu(selectedMenuMode, false, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
                }
            }
        }

        if (millis() - lastHeartbeat > 500) {
            lastHeartbeat = millis();
            UI::toggleOnboardLed();
            if (Display::isConnected() && (millis() - lastDisplayUpdate > 1000)) {
                lastDisplayUpdate = millis();
                Display::showMenu(selectedMenuMode, false, Battery::getVoltage(), Battery::getPercentage(), fastRunSpeedTier);
            }
        }
    }
}
