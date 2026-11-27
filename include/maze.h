#pragma once

#include <Arduino.h>
#include "config.h"

#ifndef MAZE_WIDTH
#define MAZE_WIDTH  16
#endif
#ifndef MAZE_HEIGHT
#define MAZE_HEIGHT 16
#endif

enum Direction : uint8_t {
    DIR_NORTH = 0,
    DIR_EAST  = 1,
    DIR_SOUTH = 2,
    DIR_WEST  = 3
};

enum MazeTarget : uint8_t {
    TARGET_GOAL    = 0, // Fase 1: Menuju kotak finish / goal sesuai koordinat di config.h
    TARGET_START   = 1, // Fase 3: Menuju kembali ke kotak start (0,0)
    TARGET_EXPLORE = 2  // Fase 2: Eksplorasi seluruh sel labirin yang belum dikunjungi agar Fast Run optimal
};

enum Action : uint8_t {
    ACTION_FORWARD = 0,
    ACTION_TURN_LEFT,
    ACTION_TURN_RIGHT,
    ACTION_TURN_AROUND,
    ACTION_STOP_GOAL
};

enum PathCommand : uint8_t {
    CMD_SPRINT = 0,          // Straight sprint (jarak eksak distanceMm)
    CMD_CURVE_LEFT = 1,      // Smooth 90° slalom arc left (atau pivot awal jika pivotOnly)
    CMD_CURVE_RIGHT = 2,     // Smooth 90° slalom arc right (atau pivot awal jika pivotOnly)
    CMD_PIVOT_180 = 3,       // Pivot 180° di tempat
    CMD_DIAG_ENTER_LEFT = 4, // 45° smooth curve left into diagonal line (R=100mm)
    CMD_DIAG_ENTER_RIGHT = 5,// 45° smooth curve right into diagonal line (R=100mm)
    CMD_DIAG_SPRINT = 6,     // Diagonal sprint sepanjang distanceMm (runLen langkah diagonal)
    CMD_DIAG_EXIT_LEFT = 7,  // 45° smooth curve left out of diagonal back to orthogonal (R=100mm)
    CMD_DIAG_EXIT_RIGHT = 8, // 45° smooth curve right out of diagonal back to orthogonal (R=100mm)
    CMD_FINISH = 9,          // Goal reached
    CMD_UTURN_LEFT = 10,     // Smooth 180° hairpin U-turn left (R=90mm)
    CMD_UTURN_RIGHT = 11     // Smooth 180° hairpin U-turn right (R=90mm)
};

struct PathStep {
    PathCommand cmd;
    uint8_t cellCount;       // Jumlah sel lurus / langkah diagonal (tampilan OLED & log)
    uint8_t targetX;         // Koordinat sel X setelah langkah selesai (sinkron untuk Return-to-Start)
    uint8_t targetY;         // Koordinat sel Y setelah langkah selesai
    Direction targetHeading; // Orientasi kardinal setelah langkah selesai
    bool pivotOnly;          // True jika rotasi di tempat (misal di Start atau mode ortogonal)
    float distanceMm;        // Jarak eksak (mm) untuk CMD_SPRINT / CMD_DIAG_SPRINT
    float radiusMm;          // Radius busur (mm) untuk slalom 90° / 180° / 45°
};

class Maze {
public:
    static void init();
    static void resetWalls();
    static void resetPosition();
    
    // Position & Orientation
    static uint8_t getX();
    static uint8_t getY();
    static Direction getHeading();
    static void setPosition(uint8_t x, uint8_t y, Direction heading);
    
    // Target Management (Goal -> Full Exploration -> Return-to-Start)
    static void setTarget(MazeTarget target);
    static MazeTarget getTarget();
    static bool isAtTarget();
    static bool isExplorationComplete();
    static uint16_t getVisitedCount();

    // Goal / Start check
    static bool isAtGoal();
    static bool isGoalCell(uint8_t x, uint8_t y);
    static bool isAtStart();
    static bool isMapped();

    // Wall sensing and updating
    static void updateWalls(bool frontWall, bool leftWall, bool rightWall);
    
    // State-Space Turn-Aware Floodfill solver
    // visitedOnly = false: optimis (Scan/Eksplorasi); true: pesimis (Fast Run hanya lewat sel terpetakan)
    static void updateDistances(bool visitedOnly = false);
    static Action getNextAction();
    static void applyAction(Action action);

    // Fast Run path extraction khusus melalui sel yang sudah di-scan (visitedOnly = true)
    static uint8_t generateFastestPath(PathStep* pathOut, uint8_t maxSteps = 250);
    // Slalom Mengular C¹-continuous compiler (90° Slalom, 180° Hairpin U-Turn, 45° Diagonal Snaking)
    static uint8_t generateSlalomPath(PathStep* pathOut, uint8_t maxSteps = 250);

    // Flash Persistence (with Magic + Visited flags + Checksum)
    static bool saveToFlash();
    static bool loadFromFlash();

    static void printMaze();
    static uint8_t getWallByte(uint8_t x, uint8_t y);
    static bool hasWallAt(uint8_t x, uint8_t y, Direction dir);
    static void setWall(uint8_t x, uint8_t y, Direction dir);
    static bool isVisited(uint8_t x, uint8_t y);

private:
    static uint8_t walls[MAZE_WIDTH][MAZE_HEIGHT];
    static uint16_t dist[MAZE_WIDTH][MAZE_HEIGHT];        // Jarak minimum (skala sel) untuk tampilan peta
    static uint16_t stateCost[MAZE_WIDTH][MAZE_HEIGHT][4];// Biaya optimal per state (x, y, heading)
    static bool visited[MAZE_WIDTH][MAZE_HEIGHT];
    static uint8_t posX;
    static uint8_t posY;
    static Direction currentHeading;
    static MazeTarget currentTarget;
    static bool mazeMapped;

    static bool hasWall(uint8_t x, uint8_t y, Direction dir);
    static uint32_t computeChecksum(const uint8_t packed[MAZE_WIDTH][MAZE_HEIGHT]);
};
