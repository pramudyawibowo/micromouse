// ==============================================================================
// MICROMOUSE MAZE ENGINE: TRUE MAZE + EXACT STM32 STATE-SPACE FLOODFILL PORT
// ==============================================================================

import {
    DIR,
    DIR_DX,
    DIR_DY,
    TARGET,
    ACTION,
    PATH_CMD,
    FLOODFILL,
    ROBOT_SPEC,
} from './config.js';

const FLASH_WALL_MASK = 0x0f;
const FLASH_VISITED_BIT = 0x10;

export function calcTurnCost(from, to) {
    const diff = ((to + 4 - from) & 3);
    if (diff === 0) return 0;
    if (diff === 2) return FLOODFILL.turnPenaltyCost * 2;
    return FLOODFILL.turnPenaltyCost;
}

export function createGrid2D(w, h, fillVal = 0) {
    const arr = new Array(w);
    for (let x = 0; x < w; x++) {
        arr[x] = new Array(h).fill(fillVal);
    }
    return arr;
}

// ==============================================================================
// PHYSICAL GROUND-TRUTH MAZE (ARENA)
// ==============================================================================
export class TrueMaze {
    constructor(spec) {
        this.configure(spec);
    }

    configure(spec) {
        this.width = spec.width;
        this.height = spec.height;
        this.goalMinX = spec.goalMinX;
        this.goalMaxX = spec.goalMaxX;
        this.goalMinY = spec.goalMinY;
        this.goalMaxY = spec.goalMaxY;
        this.clearInterior();
    }

    clearInterior() {
        this.walls = createGrid2D(this.width, this.height, 0);
        for (let x = 0; x < this.width; x++) {
            for (let y = 0; y < this.height; y++) {
                if (y === this.height - 1) this.walls[x][y] |= (1 << DIR.NORTH);
                if (x === this.width - 1) this.walls[x][y] |= (1 << DIR.EAST);
                if (y === 0) this.walls[x][y] |= (1 << DIR.SOUTH);
                if (x === 0) this.walls[x][y] |= (1 << DIR.WEST);
            }
        }
        // IEEE standard start cell: East wall present, open to North
        this.setWall(0, 0, DIR.EAST, true);
    }

    inBounds(x, y) {
        return x >= 0 && x < this.width && y >= 0 && y < this.height;
    }

    isGoalCell(x, y) {
        return x >= this.goalMinX && x <= this.goalMaxX && y >= this.goalMinY && y <= this.goalMaxY;
    }

    hasWall(x, y, dir) {
        if (!this.inBounds(x, y)) return true;
        return (this.walls[x][y] & (1 << dir)) !== 0;
    }

    setWall(x, y, dir, present = true) {
        if (!this.inBounds(x, y)) return;
        // Never remove outer perimeter walls
        if (!present) {
            if (dir === DIR.NORTH && y === this.height - 1) return;
            if (dir === DIR.EAST && x === this.width - 1) return;
            if (dir === DIR.SOUTH && y === 0) return;
            if (dir === DIR.WEST && x === 0) return;
        }
        if (present) {
            this.walls[x][y] |= (1 << dir);
        } else {
            this.walls[x][y] &= ~(1 << dir);
        }
        const nx = x + DIR_DX[dir];
        const ny = y + DIR_DY[dir];
        if (this.inBounds(nx, ny)) {
            const opp = (dir + 2) & 3;
            if (present) {
                this.walls[nx][ny] |= (1 << opp);
            } else {
                this.walls[nx][ny] &= ~(1 << opp);
            }
        }
    }

    toggleWall(x, y, dir) {
        if (!this.inBounds(x, y)) return;
        this.setWall(x, y, dir, !this.hasWall(x, y, dir));
    }

    getSignature() {
        let hash = 2166136261 >>> 0;
        for (let x = 0; x < this.width; x++) {
            for (let y = 0; y < this.height; y++) {
                hash ^= this.walls[x][y] & 0xff;
                hash = Math.imul(hash, 16777619) >>> 0;
            }
        }
        return `${this.width}x${this.height}:${hash.toString(16)}`;
    }

    // Generate a guaranteed-solvable competition-style Micromouse maze:
    // - Open 2x2 center goal with 1 entrance
    // - Standard start cell (0,0) open only to North
    // - Braided loops (~35% dead-ends opened) so Floodfill vs Fast Run shows interesting route choices!
    generateRandom(seed = null) {
        let s = seed ?? (Date.now() & 0x7fffffff);
        const rand = () => {
            s = (Math.imul(1664525, s) + 1013904223) >>> 0;
            return s / 0x100000000;
        };

        // Start with all walls closed
        this.walls = createGrid2D(this.width, this.height, 0x0f);
        const visited = createGrid2D(this.width, this.height, false);

        // Open internal walls of goal box and mark goal cells as visited during spanning tree
        for (let gx = this.goalMinX; gx <= this.goalMaxX; gx++) {
            for (let gy = this.goalMinY; gy <= this.goalMaxY; gy++) {
                visited[gx][gy] = true;
                if (gx < this.goalMaxX) this.setWall(gx, gy, DIR.EAST, false);
                if (gy < this.goalMaxY) this.setWall(gx, gy, DIR.NORTH, false);
            }
        }

        // Force start cell (0,0) -> (0,1) open and East wall closed
        visited[0][0] = true;
        this.setWall(0, 0, DIR.NORTH, false);

        const stack = [[0, 1]];
        visited[0][1] = true;

        while (stack.length > 0) {
            const [cx, cy] = stack[stack.length - 1];
            const dirs = [DIR.NORTH, DIR.EAST, DIR.SOUTH, DIR.WEST];
            for (let i = dirs.length - 1; i > 0; i--) {
                const j = Math.floor(rand() * (i + 1));
                [dirs[i], dirs[j]] = [dirs[j], dirs[i]];
            }

            let carved = false;
            for (const d of dirs) {
                const nx = cx + DIR_DX[d];
                const ny = cy + DIR_DY[d];
                if (this.inBounds(nx, ny) && !visited[nx][ny]) {
                    this.setWall(cx, cy, d, false);
                    visited[nx][ny] = true;
                    stack.push([nx, ny]);
                    carved = true;
                    break;
                }
            }
            if (!carved) stack.pop();
        }

        // Carve 1 clean entrance into the goal box
        const goalBorderEdges = [];
        for (let gx = this.goalMinX; gx <= this.goalMaxX; gx++) {
            for (let gy = this.goalMinY; gy <= this.goalMaxY; gy++) {
                for (let d = 0; d < 4; d++) {
                    const nx = gx + DIR_DX[d];
                    const ny = gy + DIR_DY[d];
                    if (this.inBounds(nx, ny) && !this.isGoalCell(nx, ny) && !(nx === 0 && ny === 0)) {
                        goalBorderEdges.push([gx, gy, d]);
                    }
                }
            }
        }
        if (goalBorderEdges.length > 0) {
            const [gx, gy, d] = goalBorderEdges[Math.floor(rand() * goalBorderEdges.length)];
            this.setWall(gx, gy, d, false);
        }

        // Braid: remove ~35% of dead-end walls (outside start & goal) to create multi-path choices
        for (let x = 0; x < this.width; x++) {
            for (let y = 0; y < this.height; y++) {
                if ((x === 0 && y === 0) || this.isGoalCell(x, y)) continue;
                let wallCount = 0;
                const removable = [];
                for (let d = 0; d < 4; d++) {
                    if (this.hasWall(x, y, d)) {
                        wallCount++;
                        const nx = x + DIR_DX[d];
                        const ny = y + DIR_DY[d];
                        if (this.inBounds(nx, ny) && !this.isGoalCell(nx, ny) && !(nx === 0 && ny === 0)) {
                            removable.push(d);
                        }
                    }
                }
                if (wallCount >= 3 && removable.length > 0 && rand() < 0.35) {
                    const d = removable[Math.floor(rand() * removable.length)];
                    this.setWall(x, y, d, false);
                }
            }
        }

        // Ensure standard start cell (0,0) rules
        this.setWall(0, 0, DIR.EAST, true);
        this.setWall(0, 0, DIR.NORTH, false);
    }

    loadPreset(presetId) {
        if (presetId === 'default_6x6' && this.width === 6 && this.height === 6) {
            this.clearInterior();
            const hWalls = [
                [0, 0, DIR.EAST],
                [0, 1, DIR.EAST],
                [0, 2, DIR.NORTH],
                [0, 4, DIR.EAST],
                [1, 0, DIR.NORTH],
                [1, 1, DIR.NORTH],
                [1, 2, DIR.EAST],
                [1, 3, DIR.NORTH],
                [1, 4, DIR.NORTH],
                [2, 0, DIR.EAST],
                [2, 1, DIR.NORTH],
                [2, 2, DIR.WEST],
                [2, 3, DIR.NORTH],
                [2, 4, DIR.EAST],
                [3, 1, DIR.NORTH],
                [3, 1, DIR.EAST],
                [3, 2, DIR.EAST],
                [3, 3, DIR.NORTH],
                [3, 4, DIR.NORTH],
                [4, 0, DIR.NORTH],
                [4, 2, DIR.NORTH],
                [4, 3, DIR.EAST],
                [4, 4, DIR.EAST],
                [5, 1, DIR.NORTH],
                [5, 3, DIR.NORTH],
            ];
            for (const [x, y, d] of hWalls) {
                this.setWall(x, y, d, true);
            }
            this.setWall(2, 2, DIR.NORTH, false);
            this.setWall(2, 2, DIR.EAST, false);
            this.setWall(3, 2, DIR.NORTH, false);
            this.setWall(2, 3, DIR.EAST, false);
            this.setWall(2, 3, DIR.WEST, false);
            this.setWall(3, 3, DIR.EAST, true);
            return;
        }

        if (presetId === 'spiral') {
            this.clearInterior();
            let minX = 0, maxX = this.width - 1;
            let minY = 0, maxY = this.height - 1;
            while (maxX - minX >= 2 && maxY - minY >= 2) {
                for (let y = minY; y < maxY; y++) {
                    this.setWall(minX, y, DIR.EAST, true);
                }
                for (let x = minX + 1; x < maxX; x++) {
                    this.setWall(x, maxY, DIR.SOUTH, true);
                }
                for (let y = maxY - 1; y > minY; y--) {
                    this.setWall(maxX, y, DIR.WEST, true);
                }
                for (let x = maxX - 1; x > minX + 1; x--) {
                    this.setWall(x, minY, DIR.NORTH, true);
                }
                minX++;
                maxX--;
                minY++;
                maxY--;
            }
            for (let gx = this.goalMinX; gx <= this.goalMaxX; gx++) {
                for (let gy = this.goalMinY; gy <= this.goalMaxY; gy++) {
                    if (gx < this.goalMaxX) this.setWall(gx, gy, DIR.EAST, false);
                    if (gy < this.goalMaxY) this.setWall(gx, gy, DIR.NORTH, false);
                }
            }
            return;
        }

        if (presetId === 'slalom_snake') {
            // Arena Slalom Mengular (Zig-Zag Diagonal Staircase + S-Curves + Side Loops)
            // Dirancang khusus agar robot melakukan Smooth Scan & Fast Run 45° Diagonal Slalom!
            this.walls = createGrid2D(this.width, this.height, 0x0f);
            for (let gx = this.goalMinX; gx <= this.goalMaxX; gx++) {
                for (let gy = this.goalMinY; gy <= this.goalMaxY; gy++) {
                    if (gx < this.goalMaxX) this.setWall(gx, gy, DIR.EAST, false);
                    if (gy < this.goalMaxY) this.setWall(gx, gy, DIR.NORTH, false);
                }
            }

            const W = this.width;
            const H = this.height;
            const carve = (x1, y1, x2, y2) => {
                if (!this.inBounds(x1, y1) || !this.inBounds(x2, y2)) return;
                if (x2 === x1 && y2 === y1 + 1) this.setWall(x1, y1, DIR.NORTH, false);
                else if (x2 === x1 && y2 === y1 - 1) this.setWall(x1, y1, DIR.SOUTH, false);
                else if (x2 === x1 + 1 && y2 === y1) this.setWall(x1, y1, DIR.EAST, false);
                else if (x2 === x1 - 1 && y2 === y1) this.setWall(x1, y1, DIR.WEST, false);
            };

            // 1. Jalur utama Slalom Mengular: Start (0,0) -> (0,1) -> tangga zig-zag E-N-E-N menuju Goal
            let cx = 0;
            let cy = 0;
            carve(0, 0, 0, 1);
            cy = 1;
            let moveEastNext = true;
            while (!this.isGoalCell(cx, cy)) {
                let nx = cx;
                let ny = cy;
                const needEast = cx < this.goalMinX;
                const needNorth = cy < this.goalMinY;
                if (needEast && needNorth) {
                    if (moveEastNext) nx++;
                    else ny++;
                    moveEastNext = !moveEastNext;
                } else if (needEast) {
                    nx++;
                } else if (needNorth) {
                    ny++;
                } else {
                    break;
                }
                carve(cx, cy, nx, ny);
                cx = nx;
                cy = ny;
            }

            // 2. Jalur alternatif memutar tepi luar (terhubung untuk 100% full-maze exploration)
            for (let y = 1; y < H - 1; y++) carve(0, y, 0, y + 1);
            for (let x = 0; x < W - 1; x++) carve(x, H - 1, x + 1, H - 1);
            for (let y = H - 1; y > 0; y--) carve(W - 1, y, W - 1, y - 1);
            for (let x = W - 1; x > 1; x--) carve(x, 0, x - 1, 0);
            carve(1, 0, 1, 1);

            // Hubungkan sisa sel interior yang masih terisolasi
            const reached = createGrid2D(W, H, false);
            const floodCheck = () => {
                for (let x = 0; x < W; x++) for (let y = 0; y < H; y++) reached[x][y] = false;
                const q = [[0, 0]];
                reached[0][0] = true;
                while (q.length > 0) {
                    const [ux, uy] = q.shift();
                    for (let d = 0; d < 4; d++) {
                        if (!this.hasWall(ux, uy, d)) {
                            const vx = ux + DIR_DX[d];
                            const vy = uy + DIR_DY[d];
                            if (this.inBounds(vx, vy) && !reached[vx][vy]) {
                                reached[vx][vy] = true;
                                q.push([vx, vy]);
                            }
                        }
                    }
                }
            };
            floodCheck();
            let changed = true;
            while (changed) {
                changed = false;
                for (let x = 0; x < W; x++) {
                    for (let y = 0; y < H; y++) {
                        if (reached[x][y]) continue;
                        for (const d of [DIR.NORTH, DIR.EAST, DIR.SOUTH, DIR.WEST]) {
                            const nx = x + DIR_DX[d];
                            const ny = y + DIR_DY[d];
                            if (this.inBounds(nx, ny) && reached[nx][ny] && !(nx === 0 && ny === 0) && !this.isGoalCell(nx, ny)) {
                                this.setWall(x, y, d, false);
                                changed = true;
                                break;
                            }
                        }
                        if (changed) {
                            floodCheck();
                            break;
                        }
                    }
                    if (changed) break;
                }
            }

            // Pastikan aturan standar sel Start (0,0)
            this.setWall(0, 0, DIR.EAST, true);
            this.setWall(0, 0, DIR.NORTH, false);
            return;
        }

        if (presetId === 'sprint_showcase') {
            this.generateRandom(424242 + this.width * 31);
            for (let y = 0; y < this.height - 1; y++) {
                this.setWall(0, y, DIR.NORTH, false);
            }
            for (let x = 0; x < this.goalMaxX; x++) {
                this.setWall(x, this.height - 1, DIR.EAST, false);
            }
            for (let y = this.height - 1; y > this.goalMaxY; y--) {
                this.setWall(this.goalMaxX, y, DIR.SOUTH, false);
            }
            return;
        }

        if (presetId === 'empty') {
            this.clearInterior();
            return;
        }

        this.generateRandom(133700 + this.width * 97 + this.height * 13);
    }
}

// ==============================================================================
// ROBOT INTERNAL MEMORY & STATE-SPACE FLOODFILL (EXACT PORT OF src/maze.cpp)
// ==============================================================================
export class RobotMaze {
    constructor(spec) {
        this.configure(spec);
    }

    configure(spec) {
        this.width = spec.width;
        this.height = spec.height;
        this.goalMinX = spec.goalMinX;
        this.goalMaxX = spec.goalMaxX;
        this.goalMinY = spec.goalMinY;
        this.goalMaxY = spec.goalMaxY;
        this.posX = 0;
        this.posY = 0;
        this.currentHeading = DIR.NORTH;
        this.currentTarget = TARGET.GOAL;
        this.mazeMapped = false;
        this.resetWalls();
    }

    // Format v2 (0xA55B): menyimpan walls (bit 0..3) + visited (bit 4) per sel
    get flashMagic() {
        return (0xa55b0000 | ((this.width & 0xff) << 8) | (this.height & 0xff)) >>> 0;
    }

    get flashKey() {
        return `stm32_micromouse_flash_v2_${this.width}x${this.height}`;
    }

    resetPosition() {
        this.posX = 0;
        this.posY = 0;
        this.currentHeading = DIR.NORTH;
        this.currentTarget = TARGET.GOAL;
    }

    setPosition(x, y, heading) {
        this.posX = Math.max(0, Math.min(this.width - 1, x));
        this.posY = Math.max(0, Math.min(this.height - 1, y));
        this.currentHeading = heading & 3;
    }

    setTarget(target) {
        this.currentTarget = target;
        this.updateDistances(false);
    }

    isGoalCell(x, y) {
        return x >= this.goalMinX && x <= this.goalMaxX && y >= this.goalMinY && y <= this.goalMaxY;
    }

    isAtGoal() {
        return this.isGoalCell(this.posX, this.posY);
    }

    isAtStart() {
        return this.posX === 0 && this.posY === 0;
    }

    isExplorationComplete() {
        if (this.currentTarget !== TARGET.EXPLORE) return false;
        for (let h = 0; h < 4; h++) {
            if (this.stateCost[this.posX][this.posY][h] < FLOODFILL.maxCost) {
                return false;
            }
        }
        return true;
    }

    getVisitedCount() {
        let count = 0;
        for (let x = 0; x < this.width; x++) {
            for (let y = 0; y < this.height; y++) {
                if (this.visited[x][y]) count++;
            }
        }
        return count;
    }

    isAtTarget() {
        if (this.currentTarget === TARGET.START) return this.isAtStart();
        if (this.currentTarget === TARGET.EXPLORE) return this.isExplorationComplete();
        return this.isAtGoal();
    }

    resetWalls() {
        this.walls = createGrid2D(this.width, this.height, 0);
        this.dist = createGrid2D(this.width, this.height, FLOODFILL.maxCost);
        this.visited = createGrid2D(this.width, this.height, false);
        this.stateCost = new Array(this.width);
        for (let x = 0; x < this.width; x++) {
            this.stateCost[x] = new Array(this.height);
            for (let y = 0; y < this.height; y++) {
                this.stateCost[x][y] = [FLOODFILL.maxCost, FLOODFILL.maxCost, FLOODFILL.maxCost, FLOODFILL.maxCost];
                if (y === this.height - 1) this.walls[x][y] |= (1 << DIR.NORTH);
                if (x === this.width - 1) this.walls[x][y] |= (1 << DIR.EAST);
                if (y === 0) this.walls[x][y] |= (1 << DIR.SOUTH);
                if (x === 0) this.walls[x][y] |= (1 << DIR.WEST);
            }
        }
        this.setWall(0, 0, DIR.EAST);
        this.visited[0][0] = true;
        this.mazeMapped = false;
        this.updateDistances(false);
    }

    setWall(x, y, dir) {
        if (x < 0 || x >= this.width || y < 0 || y >= this.height) return;
        this.walls[x][y] |= (1 << dir);
        const nx = x + DIR_DX[dir];
        const ny = y + DIR_DY[dir];
        if (nx >= 0 && nx < this.width && ny >= 0 && ny < this.height) {
            const opp = (dir + 2) & 3;
            this.walls[nx][ny] |= (1 << opp);
        }
    }

    hasWall(x, y, dir) {
        if (x < 0 || x >= this.width || y < 0 || y >= this.height) return true;
        return (this.walls[x][y] & (1 << dir)) !== 0;
    }

    updateWalls(frontWall, leftWall, rightWall) {
        this.visited[this.posX][this.posY] = true;
        const frontDir = this.currentHeading;
        const leftDir = (this.currentHeading + 3) & 3;
        const rightDir = (this.currentHeading + 1) & 3;
        if (frontWall) this.setWall(this.posX, this.posY, frontDir);
        if (leftWall) this.setWall(this.posX, this.posY, leftDir);
        if (rightWall) this.setWall(this.posX, this.posY, rightDir);
        if (this.isAtGoal()) {
            this.mazeMapped = true;
        }
        this.updateDistances(false);
    }

    // Exact State-Space Turn-Aware Floodfill (Backward SPFA from src/maze.cpp)
    // visitedOnly = false: optimis (Scan/Eksplorasi)
    // visitedOnly = true : pesimis (Fast Run — hanya lewat sel visited yang sudah di-scan!)
    updateDistances(visitedOnly = false) {
        const W = this.width;
        const H = this.height;
        const queueCap = W * H * 4 + 1;
        const queue = new Array(queueCap);
        const inQueue = new Array(W);

        for (let x = 0; x < W; x++) {
            inQueue[x] = new Array(H);
            for (let y = 0; y < H; y++) {
                this.dist[x][y] = FLOODFILL.maxCost;
                inQueue[x][y] = [false, false, false, false];
                for (let h = 0; h < 4; h++) {
                    this.stateCost[x][y][h] = FLOODFILL.maxCost;
                }
            }
        }

        let head = 0;
        let tail = 0;
        const enqueueState = (x, y, h) => {
            if (!inQueue[x][y][h]) {
                inQueue[x][y][h] = true;
                queue[tail] = { x, y, h };
                tail++;
                if (tail >= queueCap) tail = 0;
            }
        };

        if (this.currentTarget === TARGET.START) {
            if (!visitedOnly || this.visited[0][0]) {
                for (let h = 0; h < 4; h++) {
                    this.stateCost[0][0][h] = 0;
                    enqueueState(0, 0, h);
                }
            }
        } else if (this.currentTarget === TARGET.EXPLORE) {
            for (let x = 0; x < W; x++) {
                for (let y = 0; y < H; y++) {
                    if (!this.visited[x][y]) {
                        for (let h = 0; h < 4; h++) {
                            this.stateCost[x][y][h] = 0;
                            enqueueState(x, y, h);
                        }
                    }
                }
            }
        } else {
            for (let gx = this.goalMinX; gx <= this.goalMaxX; gx++) {
                for (let gy = this.goalMinY; gy <= this.goalMaxY; gy++) {
                    if (gx < W && gy < H) {
                        if (visitedOnly && !this.visited[gx][gy]) continue;
                        for (let h = 0; h < 4; h++) {
                            this.stateCost[gx][gy][h] = 0;
                            enqueueState(gx, gy, h);
                        }
                    }
                }
            }
        }

        while (head !== tail) {
            const cur = queue[head];
            head++;
            if (head >= queueCap) head = 0;
            inQueue[cur.x][cur.y][cur.h] = false;

            const curCost = this.stateCost[cur.x][cur.y][cur.h];
            const px = cur.x - DIR_DX[cur.h];
            const py = cur.y - DIR_DY[cur.h];
            if (px < 0 || px >= W || py < 0 || py >= H) continue;
            if (visitedOnly && (!this.visited[px][py] || !this.visited[cur.x][cur.y])) continue;
            if (this.hasWall(px, py, cur.h)) continue;

            let stepCost = FLOODFILL.stepCost;
            if (!visitedOnly && this.currentTarget === TARGET.START && !this.visited[cur.x][cur.y]) {
                stepCost += FLOODFILL.unvisitedReturnPenalty;
            }

            for (let ph = 0; ph < 4; ph++) {
                const candidate = curCost + stepCost + calcTurnCost(ph, cur.h);
                if (candidate < this.stateCost[px][py][ph] && candidate < FLOODFILL.maxCost) {
                    this.stateCost[px][py][ph] = candidate;
                    enqueueState(px, py, ph);
                }
            }
        }

        for (let x = 0; x < W; x++) {
            for (let y = 0; y < H; y++) {
                let minC = FLOODFILL.maxCost;
                for (let h = 0; h < 4; h++) {
                    if (this.stateCost[x][y][h] < minC) {
                        minC = this.stateCost[x][y][h];
                    }
                }
                this.dist[x][y] = minC === FLOODFILL.maxCost ? FLOODFILL.maxCost : Math.floor(minC / FLOODFILL.stepCost);
            }
        }
    }

    getNextAction() {
        if (this.isAtTarget()) return ACTION.STOP_GOAL;

        let bestDir = this.currentHeading;
        let bestCost = 0xffffffff;

        const testDirs = [
            this.currentHeading,
            (this.currentHeading + 1) & 3,
            (this.currentHeading + 3) & 3,
            (this.currentHeading + 2) & 3,
        ];

        for (const d of testDirs) {
            if (!this.hasWall(this.posX, this.posY, d)) {
                const nx = this.posX + DIR_DX[d];
                const ny = this.posY + DIR_DY[d];
                if (nx >= 0 && nx < this.width && ny >= 0 && ny < this.height) {
                    const nextStateCost = this.stateCost[nx][ny][d];
                    if (nextStateCost < FLOODFILL.maxCost) {
                        let stepCost = FLOODFILL.stepCost;
                        if (this.currentTarget === TARGET.START && !this.visited[nx][ny]) {
                            stepCost += FLOODFILL.unvisitedReturnPenalty;
                        }
                        const totalCost = nextStateCost + stepCost + calcTurnCost(this.currentHeading, d);
                        if (totalCost < bestCost) {
                            bestCost = totalCost;
                            bestDir = d;
                        }
                    }
                }
            }
        }

        if (bestCost === 0xffffffff) {
            if (this.currentTarget === TARGET.EXPLORE) return ACTION.STOP_GOAL;
            let foundOpen = false;
            for (const d of testDirs) {
                if (!this.hasWall(this.posX, this.posY, d)) {
                    const nx = this.posX + DIR_DX[d];
                    const ny = this.posY + DIR_DY[d];
                    if (nx >= 0 && nx < this.width && ny >= 0 && ny < this.height) {
                        bestDir = d;
                        foundOpen = true;
                        break;
                    }
                }
            }
            if (!foundOpen) return ACTION.STOP_GOAL;
        }

        const rel = (bestDir + 4 - this.currentHeading) & 3;
        if (rel === 0) return ACTION.FORWARD;
        if (rel === 1) return ACTION.TURN_RIGHT;
        if (rel === 3) return ACTION.TURN_LEFT;
        return ACTION.TURN_AROUND;
    }

    // Exact port of applySensorRealityGuard() from src/main.cpp
    applySensorRealityGuard(next, front, left, right, logFn = null) {
        if ((this.currentTarget === TARGET.GOAL || this.currentTarget === TARGET.EXPLORE) && left && right && !front) {
            if (next !== ACTION.FORWARD && next !== ACTION.TURN_AROUND) {
                if (logFn) logFn('[CORRIDOR GUARD] Lorong lurus (L/R dinding, F buka) -> MAJU');
                next = ACTION.FORWARD;
            }
        }
        if (next === ACTION.TURN_LEFT && left) {
            if (logFn) logFn('[SENSOR GUARD] Dinding kiri fisik terdeteksi! Batalkan belok kiri.');
            this.setWall(this.posX, this.posY, (this.currentHeading + 3) & 3);
            this.updateDistances(false);
            next = this.getNextAction();
            if (next === ACTION.TURN_LEFT) {
                next = !front ? ACTION.FORWARD : (!right ? ACTION.TURN_RIGHT : ACTION.TURN_AROUND);
            }
        }
        if (next === ACTION.TURN_RIGHT && right) {
            if (logFn) logFn('[SENSOR GUARD] Dinding kanan fisik terdeteksi! Batalkan belok kanan.');
            this.setWall(this.posX, this.posY, (this.currentHeading + 1) & 3);
            this.updateDistances(false);
            next = this.getNextAction();
            if (next === ACTION.TURN_RIGHT) {
                next = !front ? ACTION.FORWARD : (!left ? ACTION.TURN_LEFT : ACTION.TURN_AROUND);
            }
        }
        if (next === ACTION.FORWARD && front) {
            if (logFn) logFn('[SENSOR GUARD] Dinding depan fisik terdeteksi! Cari belokan terbuka.');
            this.setWall(this.posX, this.posY, this.currentHeading);
            this.updateDistances(false);
            next = this.getNextAction();
            if (next === ACTION.FORWARD) {
                next = !left ? ACTION.TURN_LEFT : (!right ? ACTION.TURN_RIGHT : ACTION.TURN_AROUND);
            }
        }
        return next;
    }

    applyAction(action) {
        switch (action) {
            case ACTION.FORWARD: {
                const nx = this.posX + DIR_DX[this.currentHeading];
                const ny = this.posY + DIR_DY[this.currentHeading];
                if (nx >= 0 && nx < this.width && ny >= 0 && ny < this.height) {
                    this.posX = nx;
                    this.posY = ny;
                    this.visited[this.posX][this.posY] = true;
                }
                break;
            }
            case ACTION.TURN_LEFT:
                this.currentHeading = (this.currentHeading + 3) & 3;
                break;
            case ACTION.TURN_RIGHT:
                this.currentHeading = (this.currentHeading + 1) & 3;
                break;
            case ACTION.TURN_AROUND:
                this.currentHeading = (this.currentHeading + 2) & 3;
                break;
            default:
                break;
        }
    }

    // Exact port of Maze::generateFastestPath() from src/maze.cpp (visitedOnly = true!)
    generateFastestPath(maxSteps = 512) {
        const prevTarget = this.currentTarget;
        this.currentTarget = TARGET.GOAL;
        this.updateDistances(true);

        const rawPath = [];
        const cellWaypoints = [{ x: 0, y: 0 }];
        let simX = 0;
        let simY = 0;
        let simHeading = DIR.NORTH;
        let consecutiveFwd = 0;

        const maxIters = this.width * this.height * 2;
        let safetyCounter = 0;

        while (!this.isGoalCell(simX, simY)) {
            if (++safetyCounter > maxIters) {
                this.currentTarget = prevTarget;
                return { steps: [], cells: [] };
            }

            let bestDir = simHeading;
            let bestCost = 0xffffffff;
            const testDirs = [
                simHeading,
                (simHeading + 1) & 3,
                (simHeading + 3) & 3,
                (simHeading + 2) & 3,
            ];

            for (const d of testDirs) {
                if (!this.hasWall(simX, simY, d)) {
                    const nx = simX + DIR_DX[d];
                    const ny = simY + DIR_DY[d];
                    if (nx >= 0 && nx < this.width && ny >= 0 && ny < this.height && this.visited[nx][ny]) {
                        const nextStateCost = this.stateCost[nx][ny][d];
                        if (nextStateCost < FLOODFILL.maxCost) {
                            const totalCost = nextStateCost + FLOODFILL.stepCost + calcTurnCost(simHeading, d);
                            if (totalCost < bestCost) {
                                bestCost = totalCost;
                                bestDir = d;
                            }
                        }
                    }
                }
            }

            if (bestCost === 0xffffffff) {
                this.currentTarget = prevTarget;
                return { steps: [], cells: [] };
            }

            const rel = (bestDir + 4 - simHeading) & 3;
            if (rel === 0) {
                consecutiveFwd++;
            } else {
                if (consecutiveFwd > 0) {
                    if (rawPath.length + 3 >= maxSteps) {
                        this.currentTarget = prevTarget;
                        return { steps: [], cells: [] };
                    }
                    rawPath.push({ cmd: PATH_CMD.SPRINT, cellCount: consecutiveFwd });
                    consecutiveFwd = 0;
                } else if (rawPath.length + 2 >= maxSteps) {
                    this.currentTarget = prevTarget;
                    return { steps: [], cells: [] };
                }

                if (rel === 1) rawPath.push({ cmd: PATH_CMD.CURVE_RIGHT, cellCount: 1 });
                else if (rel === 3) rawPath.push({ cmd: PATH_CMD.CURVE_LEFT, cellCount: 1 });
                else rawPath.push({ cmd: PATH_CMD.PIVOT_180, cellCount: 1 });

                simHeading = bestDir;
                consecutiveFwd = 1;
            }

            const nextX = simX + DIR_DX[simHeading];
            const nextY = simY + DIR_DY[simHeading];
            if (nextX < 0 || nextX >= this.width || nextY < 0 || nextY >= this.height) {
                this.currentTarget = prevTarget;
                return { steps: [], cells: [] };
            }
            simX = nextX;
            simY = nextY;
            cellWaypoints.push({ x: simX, y: simY });
        }

        if (consecutiveFwd > 0) {
            if (rawPath.length + 2 > maxSteps) {
                this.currentTarget = prevTarget;
                return { steps: [], cells: [] };
            }
            rawPath.push({ cmd: PATH_CMD.SPRINT, cellCount: consecutiveFwd });
        }

        rawPath.push({ cmd: PATH_CMD.FINISH, cellCount: 0 });
        this.currentTarget = prevTarget;
        return { steps: rawPath, cells: cellWaypoints };
    }

    // ==========================================================================
    // SLALOM MENGULAR & 45° DIAGONAL FAST PATH COMPILER (C¹ CONTINUOUS)
    // Mengonversi rute ortogonal visited-only menjadi kurva halus tanpa berhenti:
    // - Belokan tunggal (L/R)      -> Smooth 90° Slalom Arc (R = 90mm)
    // - Belokan ganda searah (LL/RR)-> Smooth 180° Hairpin U-Turn (R = 90mm)
    // - Tangga zig-zag (RL/LR/RLR..)-> 45° Enter -> Diagonal Sprint -> 45° Exit
    // ==========================================================================
    generateSlalomPath(maxSteps = 512) {
        const base = this.generateFastestPath(maxSteps);
        const cells = base.cells;
        if (!cells || cells.length < 2) {
            return { steps: [], cells: [], previewPoints: [] };
        }

        const L = ROBOT_SPEC.cellSizeMm;
        const H = L * 0.5;
        const R90 = ROBOT_SPEC.curveTurnRadiusMm; // 90 mm
        const R45 = ROBOT_SPEC.diagCurveRadiusMm; // 100 mm
        const dT45 = R45 * Math.tan(Math.PI / 8); // 41.421356 mm
        const k = cells.length - 1;

        const dirs = [];
        for (let i = 0; i < k; i++) {
            const dx = cells[i + 1].x - cells[i].x;
            const dy = cells[i + 1].y - cells[i].y;
            if (dy === 1) dirs.push(DIR.NORTH);
            else if (dx === 1) dirs.push(DIR.EAST);
            else if (dy === -1) dirs.push(DIR.SOUTH);
            else dirs.push(DIR.WEST);
        }

        const turns = new Array(k).fill('S');
        for (let i = 1; i < k; i++) {
            const rel = (dirs[i] + 4 - dirs[i - 1]) & 3;
            if (rel === 0) turns[i] = 'S';
            else if (rel === 1) turns[i] = 'R';
            else if (rel === 3) turns[i] = 'L';
            else turns[i] = 'U';
        }

        const steps = [];
        const emitStraight = (distMm) => {
            if (distMm <= 0.5) return;
            const prev = steps[steps.length - 1];
            if (prev && prev.cmd === PATH_CMD.SPRINT) {
                prev.distanceMm += distMm;
                prev.cellCount = Math.max(0.5, Math.round((prev.distanceMm / L) * 10) / 10);
            } else {
                steps.push({
                    cmd: PATH_CMD.SPRINT,
                    distanceMm: distMm,
                    cellCount: Math.max(0.5, Math.round((distMm / L) * 10) / 10),
                });
            }
        };

        if (dirs[0] !== DIR.NORTH) {
            const rel0 = (dirs[0] + 4 - DIR.NORTH) & 3;
            if (rel0 === 1) steps.push({ cmd: PATH_CMD.CURVE_RIGHT, pivotOnly: true, deltaDeg: 90, cellCount: 1 });
            else if (rel0 === 3) steps.push({ cmd: PATH_CMD.CURVE_LEFT, pivotOnly: true, deltaDeg: -90, cellCount: 1 });
            else if (rel0 === 2) steps.push({ cmd: PATH_CMD.PIVOT_180, pivotOnly: true, deltaDeg: 180, cellCount: 1 });
        }

        let pendingStraightMm = H; // 90 mm from Start (0,0) center to M_0
        let i = 1;
        while (i < k) {
            if (turns[i] === 'S') {
                pendingStraightMm += L;
                i++;
                continue;
            }

            let j = i;
            while (j + 1 < k && (turns[j + 1] === 'R' || turns[j + 1] === 'L')) {
                j++;
            }
            const runLen = j - i + 1;

            let isAlternating = runLen >= 2;
            for (let t = i + 1; t <= j; t++) {
                if (turns[t] === turns[t - 1]) {
                    isAlternating = false;
                    break;
                }
            }

            if (isAlternating && pendingStraightMm > dT45 + 1.0) {
                emitStraight(pendingStraightMm - dT45);
                const enterLeft = turns[i] === 'L';
                const exitLeft = turns[j] === 'L';
                steps.push({
                    cmd: enterLeft ? PATH_CMD.DIAG_ENTER_LEFT : PATH_CMD.DIAG_ENTER_RIGHT,
                    radiusMm: R45,
                    deltaDeg: enterLeft ? -45 : 45,
                    cellCount: 1,
                });

                const diagDistMm = runLen * (H * Math.SQRT2) - 2 * dT45;
                if (diagDistMm > 0.5) {
                    steps.push({
                        cmd: PATH_CMD.DIAG_SPRINT,
                        distanceMm: diagDistMm,
                        cellCount: runLen,
                    });
                }

                steps.push({
                    cmd: exitLeft ? PATH_CMD.DIAG_EXIT_LEFT : PATH_CMD.DIAG_EXIT_RIGHT,
                    radiusMm: R45,
                    deltaDeg: exitLeft ? -45 : 45,
                    cellCount: 1,
                });

                pendingStraightMm = -dT45;
                i = j + 1;
            } else {
                emitStraight(pendingStraightMm);
                pendingStraightMm = 0;

                let t = i;
                while (t <= j) {
                    if (t + 1 <= j && turns[t] === turns[t + 1]) {
                        const isLeft = turns[t] === 'L';
                        steps.push({
                            cmd: isLeft ? PATH_CMD.UTURN_LEFT : PATH_CMD.UTURN_RIGHT,
                            radiusMm: R90,
                            deltaDeg: isLeft ? -180 : 180,
                            cellCount: 2,
                        });
                        t += 2;
                    } else {
                        const isLeft = turns[t] === 'L';
                        steps.push({
                            cmd: isLeft ? PATH_CMD.CURVE_LEFT : PATH_CMD.CURVE_RIGHT,
                            radiusMm: R90,
                            deltaDeg: isLeft ? -90 : 90,
                            cellCount: 1,
                        });
                        t += 1;
                    }
                }
                i = j + 1;
            }
        }

        pendingStraightMm += H;
        emitStraight(pendingStraightMm);
        steps.push({ cmd: PATH_CMD.FINISH, cellCount: 0 });

        // Sample exact C¹-smooth geometric polyline (mm) for arena racing-line preview
        const previewPoints = [];
        let px = H;
        let py = H;
        let headingDeg = 0;
        previewPoints.push({ x: px, y: py });

        for (const st of steps) {
            if (st.pivotOnly) {
                headingDeg = (headingDeg + st.deltaDeg + 360) % 360;
                continue;
            }
            if (st.cmd === PATH_CMD.SPRINT || st.cmd === PATH_CMD.DIAG_SPRINT) {
                const rad = (headingDeg * Math.PI) / 180;
                const dx = Math.sin(rad);
                const dy = Math.cos(rad);
                const segs = Math.max(2, Math.ceil(st.distanceMm / 24));
                for (let n = 1; n <= segs; n++) {
                    const f = n / segs;
                    previewPoints.push({ x: px + dx * st.distanceMm * f, y: py + dy * st.distanceMm * f });
                }
                px += dx * st.distanceMm;
                py += dy * st.distanceMm;
            } else if (st.radiusMm && st.deltaDeg) {
                const rad0 = (headingDeg * Math.PI) / 180;
                const turnSign = st.deltaDeg > 0 ? 1 : -1;
                const cx = px + turnSign * st.radiusMm * Math.cos(rad0);
                const cy = py - turnSign * st.radiusMm * Math.sin(rad0);
                const phi0 = Math.atan2(py - cy, px - cx);
                const deltaRad = (st.deltaDeg * Math.PI) / 180;
                const segs = Math.max(6, Math.ceil(Math.abs(st.deltaDeg) / 7.5));
                for (let n = 1; n <= segs; n++) {
                    const u = n / segs;
                    const phi = phi0 - deltaRad * u;
                    previewPoints.push({
                        x: cx + st.radiusMm * Math.cos(phi),
                        y: cy + st.radiusMm * Math.sin(phi),
                    });
                }
                const phiEnd = phi0 - deltaRad;
                px = cx + st.radiusMm * Math.cos(phiEnd);
                py = cy + st.radiusMm * Math.sin(phiEnd);
                headingDeg = ((headingDeg + st.deltaDeg) % 360 + 360) % 360;
            }
        }

        return { steps, cells, previewPoints };
    }

    packCells() {
        const packed = createGrid2D(this.width, this.height, 0);
        for (let x = 0; x < this.width; x++) {
            for (let y = 0; y < this.height; y++) {
                packed[x][y] = (this.walls[x][y] & FLASH_WALL_MASK) | (this.visited[x][y] ? FLASH_VISITED_BIT : 0);
            }
        }
        return packed;
    }

    // FNV-1a 32-bit Checksum atas magic + packed (walls + visited) — identik src/maze.cpp
    computeChecksum(packedMatrix = null) {
        const packed = packedMatrix ?? this.packCells();
        let hash = 2166136261 >>> 0;
        const magic = this.flashMagic;
        for (let b = 0; b < 4; b++) {
            hash ^= (magic >>> (b * 8)) & 0xff;
            hash = Math.imul(hash, 16777619) >>> 0;
        }
        for (let x = 0; x < this.width; x++) {
            for (let y = 0; y < this.height; y++) {
                hash ^= packed[x][y] & 0xff;
                hash = Math.imul(hash, 16777619) >>> 0;
            }
        }
        return hash >>> 0;
    }

    saveToFlash(arenaSig = null) {
        const packed = this.packCells();
        const checksum = this.computeChecksum(packed);
        const payload = {
            magic: this.flashMagic,
            width: this.width,
            height: this.height,
            packed,
            checksum,
            arenaSig,
            savedAt: new Date().toISOString(),
        };
        try {
            localStorage.setItem(this.flashKey, JSON.stringify(payload));
        } catch {
            // Ignore storage quota errors in private browsing
        }
        this.mazeMapped = true;
        return { ok: true, magic: this.flashMagic, checksum };
    }

    loadFromFlash(expectedArenaSig = null) {
        try {
            const raw = localStorage.getItem(this.flashKey);
            if (!raw) return false;
            const payload = JSON.parse(raw);
            if (payload.magic !== this.flashMagic) return false;
            if (expectedArenaSig && payload.arenaSig && payload.arenaSig !== expectedArenaSig) return false;
            if (!Array.isArray(payload.packed) || payload.packed.length !== this.width) return false;
            const computed = this.computeChecksum(payload.packed);
            if (computed !== (payload.checksum >>> 0)) return false;

            for (let x = 0; x < this.width; x++) {
                for (let y = 0; y < this.height; y++) {
                    const byteVal = payload.packed[x][y] & 0xff;
                    this.walls[x][y] = byteVal & FLASH_WALL_MASK;
                    this.visited[x][y] = (byteVal & FLASH_VISITED_BIT) !== 0;
                }
            }
            this.mazeMapped = true;
            this.updateDistances(true);
            return true;
        } catch {
            return false;
        }
    }

    eraseFlash() {
        try {
            localStorage.removeItem(this.flashKey);
        } catch {
            // ignore
        }
        this.mazeMapped = false;
    }

    getFlashInfo() {
        try {
            const raw = localStorage.getItem(this.flashKey);
            if (!raw) return null;
            return JSON.parse(raw);
        } catch {
            return null;
        }
    }

    toAsciiMap() {
        const lines = [];
        lines.push(`--- MICROMOUSE ${this.width}x${this.height} FLOODFILL MAP ---`);
        for (let y = this.height - 1; y >= 0; y--) {
            let top = '';
            for (let x = 0; x < this.width; x++) {
                top += this.hasWall(x, y, DIR.NORTH) ? '+---' : '+   ';
            }
            lines.push(top + '+');

            let mid = '';
            for (let x = 0; x < this.width; x++) {
                mid += this.hasWall(x, y, DIR.WEST) ? '|' : ' ';
                if (x === this.posX && y === this.posY) {
                    mid += ' * ';
                } else if (this.dist[x][y] === FLOODFILL.maxCost) {
                    mid += '---';
                } else {
                    mid += String(this.dist[x][y]).padStart(3, ' ');
                }
            }
            lines.push(mid + '|');
        }
        lines.push('+---'.repeat(this.width) + '+');
        return lines.join('\n');
    }
}
