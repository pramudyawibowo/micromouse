// ==============================================================================
// MICROMOUSE WEB SIMULATOR - FIRMWARE CONFIGURATION MIRROR (include/config.h)
// ==============================================================================

export const DIR = Object.freeze({
    NORTH: 0,
    EAST: 1,
    SOUTH: 2,
    WEST: 3,
});

export const DIR_NAMES = ['N', 'E', 'S', 'W'];
export const DIR_DX = [0, 1, 0, -1];
export const DIR_DY = [1, 0, -1, 0];

export const TARGET = Object.freeze({
    GOAL: 0,
    START: 1,
    EXPLORE: 2,
});

export const ACTION = Object.freeze({
    FORWARD: 0,
    TURN_LEFT: 1,
    TURN_RIGHT: 2,
    TURN_AROUND: 3,
    STOP_GOAL: 4,
});

export const ACTION_LABELS = [
    'MOVE FORWARD',
    'TURN LEFT',
    'TURN RIGHT',
    'TURN 180 (BACK)',
    'SOLVED / STOP',
];

export const PATH_CMD = Object.freeze({
    SPRINT: 0,
    CURVE_LEFT: 1,
    CURVE_RIGHT: 2,
    PIVOT_180: 3,
    DIAG_ENTER_LEFT: 4,
    DIAG_ENTER_RIGHT: 5,
    DIAG_SPRINT: 6,
    DIAG_EXIT_LEFT: 7,
    DIAG_EXIT_RIGHT: 8,
    FINISH: 9,
    UTURN_LEFT: 10,
    UTURN_RIGHT: 11,
});

export const MODE = Object.freeze({
    IDLE: 0,
    DIAGNOSTICS: 1,
    WALL_FOLLOWER: 2,
    SCAN_MAZE: 3,
    FAST_RUN: 4,
    CALIBRATE: 5,
});

export const SPEED_TIER = Object.freeze({
    SAFE: 1,
    AGGRESSIVE: 2,
    INSANE: 3,
});

export const ROBOT_SPEC = Object.freeze({
    pcbLengthMm: 119.38,
    pcbWidthMm: 114.10,
    totalLengthMm: 122.0,
    totalWidthMm: 104.0,
    axleToFrontMm: 78.6,
    wheelDiameterMm: 44.0,
    wheelBaseMm: 82.0,
    encoderTicksPerRev: 360.0,
    cellSizeMm: 180.0,
    wallThicknessMm: 12.0,
    cellDiagonalMm: 254.56,
    curveTurnRadiusMm: 90.0,
    scanSlalomRadiusMm: 45.0,
    diagCurveRadiusMm: 100.0,
    enableScanSlalom: false, // Sinkron 1:1 dengan ENABLE_SCAN_SLALOM di include/config.h
});

export const THRESHOLDS = Object.freeze({
    defaultFront: 650,
    defaultSide: 600,
    frontStopAdc: 700,
    frontTooCloseAdc: 950,
    frontTooFarAdc: 450,
    batteryCriticalV: 3.50,
    batteryLowV: 3.60,
    stallTimeoutMs: 1200,
    timePerCellNominalMs: 1350,
});

export const SPEEDS = Object.freeze({
    scanForward: 115,
    scanTurn: 120,
    returnForward: 115,
    returnTurn: 120,
    tiers: {
        [SPEED_TIER.SAFE]: {
            name: 'SAFE',
            short: 'SAFE',
            sprint: 180,
            turn: 160,
            mmPerSec: 230,
            curveMmPerSec: 195,
            diagMmPerSec: 245,
            degPerSec: 210,
        },
        [SPEED_TIER.AGGRESSIVE]: {
            name: 'AGGRESSIVE',
            short: 'AGGR',
            sprint: 220,
            turn: 170,
            mmPerSec: 335,
            curveMmPerSec: 265,
            diagMmPerSec: 350,
            degPerSec: 270,
        },
        [SPEED_TIER.INSANE]: {
            name: 'INSANE',
            short: 'INSANE',
            sprint: 250,
            turn: 195,
            mmPerSec: 460,
            curveMmPerSec: 345,
            diagMmPerSec: 480,
            degPerSec: 340,
        },
    },
    scanMmPerSec: 135,
    scanSlalomMmPerSec: 115,
    scanDegPerSec: 135,
    returnMmPerSec: 135,
    returnSlalomMmPerSec: 115,
    returnDegPerSec: 135,
});

export const FLOODFILL = Object.freeze({
    stepCost: 10,
    turnPenaltyCost: 15,
    unvisitedReturnPenalty: 200,
    maxCost: 0xffff,
});

export const GRID_PRESETS = Object.freeze({
    '4x4': { width: 4, height: 4, goalMinX: 1, goalMaxX: 2, goalMinY: 1, goalMaxY: 2, label: '4×4 Mini Test' },
    '6x6': { width: 6, height: 6, goalMinX: 2, goalMaxX: 3, goalMinY: 2, goalMaxY: 3, label: '6×6 Default (config.h)' },
    '8x8': { width: 8, height: 8, goalMinX: 3, goalMaxX: 4, goalMinY: 3, goalMaxY: 4, label: '8×8 Medium' },
    '16x16': { width: 16, height: 16, goalMinX: 7, goalMaxX: 8, goalMinY: 7, goalMaxY: 8, label: '16×16 IEEE Competition' },
});
