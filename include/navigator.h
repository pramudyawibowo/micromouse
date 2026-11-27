#pragma once

#include <Arduino.h>
#include "config.h"

class Navigator {
public:
    static void init();
    
    // Core discrete movement primitives (Scan Mode / Eksplorasi Labirin Presisi)
    static bool moveForwardCell(float targetSpeed = SCAN_SPEED_FORWARD, bool brakeAtEnd = true);
    static bool turn90(bool turnLeft, float turnSpeed = SCAN_SPEED_TURN);
    static bool turn180(float turnSpeed = SCAN_SPEED_TURN);
    static void alignFrontWall();
    static bool ensureFrontWallClearance();

    // High-Speed Fast Run & Smooth Scan Slalom Primitives (Busur 45° / 90° / 180° Kontinu)
    static bool smoothCurveArc(bool turnLeft, float angleDeg, float radiusMm = CURVE_TURN_RADIUS_MM,
                               float baseSpeed = FAST_RUN_CURVE_SPEED, bool brakeAtEnd = false);
    static bool smoothCurveTurn(bool turnLeft, float baseSpeed = FAST_RUN_CURVE_SPEED);
    static bool sprintDistance(float distanceMm, float cruiseSpeed = FAST_RUN_SPRINT_SPEED, bool brakeAtEnd = true);

    // Diagonal Fast Run Primitives (Gerakan Diagonal 45° & Mengular Fluid)
    static bool smoothCurveTurn45(bool turnLeft, float baseSpeed = FAST_RUN_DIAG_CURVE_SPEED);
    static bool sprintDiagonalDistance(float distanceMm, float cruiseSpeed = FAST_RUN_DIAG_SPRINT_SPEED, bool brakeAtEnd = false);
    static bool sprintDiagonal(float numDiagonalSteps, float cruiseSpeed = FAST_RUN_DIAG_SPRINT_SPEED);

    // Auto-Alignment (Meluruskan Badan Sejajar Dinding Tanpa IMU via Trigonometri Sensor IR)
    static bool autoAlignWithWalls(bool doBackTouch = true);

    // Low-level motion control
    static void driveStraight(float distanceMm, float targetSpeed = SCAN_SPEED_FORWARD);
    static void emergencyStop();
};
