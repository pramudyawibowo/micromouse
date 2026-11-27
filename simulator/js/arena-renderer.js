// ==============================================================================
// INTERACTIVE HIGH-DPI 2D MICROMOUSE ARENA RENDERER
// ==============================================================================

import { DIR, FLOODFILL, ROBOT_SPEC } from './config.js';

export class ArenaRenderer {
    constructor(canvas) {
        this.canvas = canvas;
        this.ctx = canvas.getContext('2d');
        this.padding = 28;
        this.cellPx = 64;
        this.originX = 28;
        this.originY = 28;
        this.hoverEdge = null;
    }

    computeLayout(widthCells, heightCells) {
        const rect = this.canvas.parentElement.getBoundingClientRect();
        const dpr = Math.min(window.devicePixelRatio || 1, 2);
        const cssW = Math.max(320, Math.floor(rect.width));
        const cssH = Math.max(320, Math.floor(rect.height));

        if (this.canvas.width !== cssW * dpr || this.canvas.height !== cssH * dpr) {
            this.canvas.width = cssW * dpr;
            this.canvas.height = cssH * dpr;
        }
        this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

        const usableW = cssW - this.padding * 2;
        const usableH = cssH - this.padding * 2;
        this.cellPx = Math.floor(Math.min(usableW / widthCells, usableH / heightCells));
        const boardW = this.cellPx * widthCells;
        const boardH = this.cellPx * heightCells;
        this.originX = Math.floor((cssW - boardW) / 2);
        this.originY = Math.floor((cssH - boardH) / 2);
        this.cssW = cssW;
        this.cssH = cssH;
        this.boardW = boardW;
        this.boardH = boardH;
    }

    // Convert mm world coordinates (0..W*180, 0..H*180) to canvas CSS px
    mmToPx(xMm, yMm, heightCells) {
        const scale = this.cellPx / ROBOT_SPEC.cellSizeMm;
        return {
            x: this.originX + xMm * scale,
            y: this.originY + heightCells * this.cellPx - yMm * scale,
        };
    }

    cellTopLeftPx(cx, cy, heightCells) {
        return {
            x: this.originX + cx * this.cellPx,
            y: this.originY + (heightCells - 1 - cy) * this.cellPx,
        };
    }

    // Find nearest interior wall edge for click-to-toggle wall editing
    hitTestWallEdge(clientX, clientY, trueMaze) {
        const rect = this.canvas.getBoundingClientRect();
        const px = clientX - rect.left;
        const py = clientY - rect.top;

        const gx = (px - this.originX) / this.cellPx;
        const gyFromTop = (py - this.originY) / this.cellPx;
        const gy = trueMaze.height - gyFromTop;

        if (gx < -0.15 || gx > trueMaze.width + 0.15 || gy < -0.15 || gy > trueMaze.height + 0.15) {
            return null;
        }

        const cx = Math.max(0, Math.min(trueMaze.width - 1, Math.floor(gx)));
        const cy = Math.max(0, Math.min(trueMaze.height - 1, Math.floor(gy)));
        const fx = gx - cx;
        const fy = gy - cy;

        const threshold = 0.24;
        const candidates = [
            { dir: DIR.NORTH, d: Math.abs(1 - fy), interior: cy < trueMaze.height - 1 },
            { dir: DIR.SOUTH, d: Math.abs(fy), interior: cy > 0 },
            { dir: DIR.EAST, d: Math.abs(1 - fx), interior: cx < trueMaze.width - 1 },
            { dir: DIR.WEST, d: Math.abs(fx), interior: cx > 0 },
        ];
        candidates.sort((a, b) => a.d - b.d);
        const best = candidates[0];
        if (!best || !best.interior || best.d > threshold) return null;
        return { x: cx, y: cy, dir: best.dir };
    }

    render(state) {
        const {
            trueMaze,
            robotMaze,
            robot,
            sensors,
            trails,
            fastestPathCells,
            fastestPathPoints = null,
            options,
            leds,
            oledTheme = null,
        } = state;

        this.computeLayout(trueMaze.width, trueMaze.height);
        const ctx = this.ctx;
        const W = trueMaze.width;
        const H = trueMaze.height;
        const cellPx = this.cellPx;

        // Background
        ctx.fillStyle = '#090e17';
        ctx.fillRect(0, 0, this.cssW, this.cssH);

        // Arena board base (dark matte wooden/acrylic micromouse surface)
        ctx.fillStyle = '#0e1624';
        ctx.fillRect(this.originX, this.originY, this.boardW, this.boardH);

        // 1. Cell fills: Floodfill heatmap, visited cells, Start & Goal highlight
        let maxDist = 1;
        for (let x = 0; x < W; x++) {
            for (let y = 0; y < H; y++) {
                const d = robotMaze.dist[x][y];
                if (d < FLOODFILL.maxCost && d > maxDist) maxDist = d;
            }
        }

        for (let x = 0; x < W; x++) {
            for (let y = 0; y < H; y++) {
                const { x: px, y: py } = this.cellTopLeftPx(x, y, H);
                const isGoal = trueMaze.isGoalCell(x, y);
                const isStart = x === 0 && y === 0;
                const visited = robotMaze.visited[x][y];
                const d = robotMaze.dist[x][y];

                if (options.showHeatmap && d < FLOODFILL.maxCost) {
                    const ratio = Math.min(1, d / maxDist);
                    const hue = 155 + ratio * 95; // emerald near target -> deep indigo far
                    ctx.fillStyle = `hsla(${hue}, 70%, 38%, ${visited ? 0.24 : 0.13})`;
                    ctx.fillRect(px + 1, py + 1, cellPx - 2, cellPx - 2);
                } else if (visited) {
                    ctx.fillStyle = 'rgba(56, 189, 248, 0.08)';
                    ctx.fillRect(px + 1, py + 1, cellPx - 2, cellPx - 2);
                }

                if (isGoal) {
                    ctx.fillStyle = 'rgba(16, 185, 129, 0.20)';
                    ctx.fillRect(px + 1, py + 1, cellPx - 2, cellPx - 2);
                } else if (isStart) {
                    ctx.fillStyle = 'rgba(59, 130, 246, 0.20)';
                    ctx.fillRect(px + 1, py + 1, cellPx - 2, cellPx - 2);
                }

                // Subtle grid lines
                ctx.strokeStyle = 'rgba(148, 163, 184, 0.12)';
                ctx.lineWidth = 1;
                ctx.strokeRect(px + 0.5, py + 0.5, cellPx, cellPx);

                // Cell labels: Floodfill distance or Start/Goal badge
                if (options.showFloodNumbers && cellPx >= 24) {
                    ctx.textAlign = 'center';
                    ctx.textBaseline = 'middle';
                    const fontSize = Math.max(9, Math.min(13, Math.floor(cellPx * 0.24)));
                    ctx.font = `600 ${fontSize}px "JetBrains Mono", monospace`;
                    if (d < FLOODFILL.maxCost) {
                        ctx.fillStyle = isGoal ? '#34d399' : (visited ? 'rgba(226, 232, 240, 0.78)' : 'rgba(148, 163, 184, 0.48)');
                        ctx.fillText(String(d), px + cellPx / 2, py + cellPx / 2);
                    } else {
                        ctx.fillStyle = 'rgba(248, 113, 113, 0.45)';
                        ctx.fillText('∞', px + cellPx / 2, py + cellPx / 2);
                    }
                }

                // Start/Goal micro-labels
                if (cellPx >= 36 && (isStart || isGoal)) {
                    ctx.textAlign = 'left';
                    ctx.textBaseline = 'top';
                    ctx.font = `700 ${Math.max(8, Math.floor(cellPx * 0.15))}px "JetBrains Mono", monospace`;
                    ctx.fillStyle = isGoal ? 'rgba(52, 211, 153, 0.85)' : 'rgba(96, 165, 250, 0.9)';
                    ctx.fillText(isStart ? 'S' : 'G', px + 5, py + 4);
                }
            }
        }

        // Coordinate axis markers
        ctx.fillStyle = 'rgba(148, 163, 184, 0.6)';
        ctx.font = '600 10px "JetBrains Mono", monospace';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        for (let x = 0; x < W; x++) {
            ctx.fillText(String(x), this.originX + (x + 0.5) * cellPx, this.originY + this.boardH + 13);
        }
        for (let y = 0; y < H; y++) {
            ctx.fillText(String(y), this.originX - 13, this.originY + (H - 0.5 - y) * cellPx);
        }

        // 2. Optimal Fastest Path overlay (Slalom Mengular smooth curve or orthogonal fallback)
        if (options.showOptimalPath && robotMaze.mazeMapped) {
            if (fastestPathPoints && fastestPathPoints.length > 1) {
                ctx.save();
                ctx.beginPath();
                for (let i = 0; i < fastestPathPoints.length; i++) {
                    const pt = fastestPathPoints[i];
                    const p = this.mmToPx(pt.x, pt.y, H);
                    if (i === 0) ctx.moveTo(p.x, p.y);
                    else ctx.lineTo(p.x, p.y);
                }
                ctx.strokeStyle = 'rgba(52, 211, 153, 0.78)';
                ctx.lineWidth = Math.max(2.6, cellPx * 0.085);
                ctx.lineJoin = 'round';
                ctx.lineCap = 'round';
                ctx.setLineDash([9, 5]);
                ctx.stroke();
                ctx.restore();
            } else if (fastestPathCells && fastestPathCells.length > 1) {
                ctx.save();
                ctx.beginPath();
                for (let i = 0; i < fastestPathCells.length; i++) {
                    const c = fastestPathCells[i];
                    const p = this.mmToPx((c.x + 0.5) * ROBOT_SPEC.cellSizeMm, (c.y + 0.5) * ROBOT_SPEC.cellSizeMm, H);
                    if (i === 0) ctx.moveTo(p.x, p.y);
                    else ctx.lineTo(p.x, p.y);
                }
                ctx.strokeStyle = 'rgba(52, 211, 153, 0.72)';
                ctx.lineWidth = Math.max(2.5, cellPx * 0.08);
                ctx.lineJoin = 'round';
                ctx.lineCap = 'round';
                ctx.setLineDash([8, 6]);
                ctx.stroke();
                ctx.restore();
            }
        }

        // 3. Robot movement trails (Scan / Return / Fast)
        if (options.showTrails) {
            this.drawTrail(trails.scan, 'rgba(56, 189, 248, 0.55)', 2.2, H);
            this.drawTrail(trails.explore, 'rgba(167, 139, 250, 0.60)', 2.2, H);
            this.drawTrail(trails.returnTrip, 'rgba(251, 191, 36, 0.65)', 2.2, H);
            this.drawTrail(trails.fastRun, 'rgba(16, 185, 129, 0.92)', 3.2, H);
        }

        // 4. Walls: True physical walls (subtle ghost when fog-of-war is on, solid crimson-white when visible)
        const wallWidth = Math.max(2.5, Math.round(cellPx * (ROBOT_SPEC.wallThicknessMm / ROBOT_SPEC.cellSizeMm)));
        const drawWallGrid = (mazeObj, color, width, glow = false) => {
            ctx.save();
            ctx.strokeStyle = color;
            ctx.lineWidth = width;
            ctx.lineCap = 'square';
            if (glow) {
                ctx.shadowColor = 'rgba(249, 115, 22, 0.55)';
                ctx.shadowBlur = 6;
            }
            ctx.beginPath();
            for (let x = 0; x < W; x++) {
                for (let y = 0; y < H; y++) {
                    const { x: px, y: py } = this.cellTopLeftPx(x, y, H);
                    if (mazeObj.hasWall(x, y, DIR.NORTH)) {
                        ctx.moveTo(px, py);
                        ctx.lineTo(px + cellPx, py);
                    }
                    if (mazeObj.hasWall(x, y, DIR.WEST)) {
                        ctx.moveTo(px, py);
                        ctx.lineTo(px, py + cellPx);
                    }
                    if (x === W - 1 && mazeObj.hasWall(x, y, DIR.EAST)) {
                        ctx.moveTo(px + cellPx, py);
                        ctx.lineTo(px + cellPx, py + cellPx);
                    }
                    if (y === 0 && mazeObj.hasWall(x, y, DIR.SOUTH)) {
                        ctx.moveTo(px, py + cellPx);
                        ctx.lineTo(px + cellPx, py + cellPx);
                    }
                }
            }
            ctx.stroke();
            ctx.restore();
        };

        if (options.showTrueWalls) {
            // Physical walls (slightly muted when robot hasn't discovered them yet)
            drawWallGrid(trueMaze, options.fogOfWar ? 'rgba(148, 163, 184, 0.18)' : 'rgba(226, 232, 240, 0.34)', wallWidth);
        }
        // Robot's discovered / mapped walls (bright Micromouse red-orange top cap!)
        drawWallGrid(robotMaze, '#f97316', wallWidth, true);

        // Corner posts (wooden pegs)
        const postSize = Math.max(3, wallWidth + 1);
        ctx.fillStyle = '#cbd5e1';
        for (let x = 0; x <= W; x++) {
            for (let y = 0; y <= H; y++) {
                const px = this.originX + x * cellPx;
                const py = this.originY + y * cellPx;
                ctx.fillRect(px - postSize / 2, py - postSize / 2, postSize, postSize);
            }
        }

        // Wall hover indicator when Edit Mode is active
        if (options.editMode && this.hoverEdge) {
            const { x, y, dir } = this.hoverEdge;
            const { x: px, y: py } = this.cellTopLeftPx(x, y, H);
            ctx.save();
            ctx.strokeStyle = '#38bdf8';
            ctx.lineWidth = wallWidth + 3;
            ctx.lineCap = 'round';
            ctx.beginPath();
            if (dir === DIR.NORTH) { ctx.moveTo(px, py); ctx.lineTo(px + cellPx, py); }
            else if (dir === DIR.SOUTH) { ctx.moveTo(px, py + cellPx); ctx.lineTo(px + cellPx, py + cellPx); }
            else if (dir === DIR.EAST) { ctx.moveTo(px + cellPx, py); ctx.lineTo(px + cellPx, py + cellPx); }
            else if (dir === DIR.WEST) { ctx.moveTo(px, py); ctx.lineTo(px, py + cellPx); }
            ctx.stroke();
            ctx.restore();
        }

        // 5. IR Sensor Rays (5x TCRT5000)
        if (options.showSensorRays && sensors && sensors.rays) {
            for (const ray of sensors.rays) {
                const p0 = this.mmToPx(ray.ox, ray.oy, H);
                const p1 = this.mmToPx(ray.hitX, ray.hitY, H);
                ctx.save();
                ctx.beginPath();
                ctx.moveTo(p0.x, p0.y);
                ctx.lineTo(p1.x, p1.y);
                ctx.strokeStyle = ray.detected
                    ? 'rgba(244, 63, 94, 0.85)'
                    : 'rgba(56, 189, 248, 0.35)';
                ctx.lineWidth = ray.detected ? 2 : 1.25;
                ctx.stroke();

                // Hit point dot
                ctx.beginPath();
                ctx.arc(p1.x, p1.y, ray.detected ? 3.5 : 2.2, 0, Math.PI * 2);
                ctx.fillStyle = ray.detected ? '#fb7185' : '#38bdf8';
                ctx.fill();
                ctx.restore();
            }
        }

        // 6. Detailed STM32 Black Pill Micromouse Robot Sprite
        this.drawRobot(robot, leds, H, oledTheme);
    }

    drawTrail(points, color, width, heightCells) {
        if (!points || points.length < 2) return;
        const ctx = this.ctx;
        ctx.save();
        ctx.beginPath();
        for (let i = 0; i < points.length; i++) {
            const p = this.mmToPx(points[i].x, points[i].y, heightCells);
            if (i === 0) ctx.moveTo(p.x, p.y);
            else ctx.lineTo(p.x, p.y);
        }
        ctx.strokeStyle = color;
        ctx.lineWidth = width;
        ctx.lineCap = 'round';
        ctx.lineJoin = 'round';
        ctx.stroke();
        ctx.restore();
    }

    drawRobot(robot, leds, heightCells, oledTheme = null) {
        const ctx = this.ctx;
        const scale = this.cellPx / ROBOT_SPEC.cellSizeMm;
        const center = this.mmToPx(robot.xMm, robot.yMm, heightCells);
        const wPx = ROBOT_SPEC.totalWidthMm * scale;
        const lPx = ROBOT_SPEC.totalLengthMm * scale;

        ctx.save();
        ctx.translate(center.x, center.y);
        // headingDeg: 0 = North (-Y on canvas), 90 = East (+X on canvas)
        ctx.rotate((robot.headingDeg * Math.PI) / 180);

        // Drop shadow
        ctx.fillStyle = 'rgba(0, 0, 0, 0.45)';
        ctx.beginPath();
        ctx.roundRect(-wPx * 0.48 + 2, -lPx * 0.56 + 3, wPx * 0.96, lPx * 1.0, Math.max(4, wPx * 0.18));
        ctx.fill();

        // Left & Right Tires (44mm wheels)
        const wheelW = Math.max(4, wPx * 0.14);
        const wheelH = Math.max(9, ROBOT_SPEC.wheelDiameterMm * scale * 0.85);
        ctx.fillStyle = '#0f172a';
        ctx.strokeStyle = '#64748b';
        ctx.lineWidth = 1;
        ctx.fillRect(-wPx * 0.52, -wheelH * 0.5, wheelW, wheelH);
        ctx.strokeRect(-wPx * 0.52, -wheelH * 0.5, wheelW, wheelH);
        ctx.fillRect(wPx * 0.52 - wheelW, -wheelH * 0.5, wheelW, wheelH);
        ctx.strokeRect(wPx * 0.52 - wheelW, -wheelH * 0.5, wheelW, wheelH);

        // Dark green/teal Micromouse PCB chassis with rounded nose
        const pcbW = wPx * 0.80;
        const pcbFront = -lPx * 0.56;
        const pcbBack = lPx * 0.42;
        ctx.fillStyle = '#113b3a';
        ctx.strokeStyle = '#2dd4bf';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.roundRect(-pcbW / 2, pcbFront, pcbW, pcbBack - pcbFront, [wPx * 0.34, wPx * 0.34, 4, 4]);
        ctx.fill();
        ctx.stroke();

        // STM32 Black Pill module in center
        ctx.fillStyle = '#090d16';
        ctx.strokeStyle = '#334155';
        ctx.lineWidth = 1;
        ctx.fillRect(-pcbW * 0.25, -lPx * 0.22, pcbW * 0.50, lPx * 0.46);
        ctx.strokeRect(-pcbW * 0.25, -lPx * 0.22, pcbW * 0.50, lPx * 0.46);

        // Mounted 0.96" SSD1306 OLED screen on top of robot chassis
        const oledW = pcbW * 0.44;
        const oledH = lPx * 0.22;
        const oledX = -oledW * 0.5;
        const oledY = -lPx * 0.17;
        ctx.fillStyle = '#02060c';
        ctx.strokeStyle = '#3b82f6';
        ctx.lineWidth = 0.9;
        ctx.fillRect(oledX, oledY, oledW, oledH);
        ctx.strokeRect(oledX, oledY, oledW, oledH);
        if (oledTheme) {
            ctx.fillStyle = oledTheme.topColor;
            ctx.fillRect(oledX + 1.5, oledY + 1.5, Math.max(2, oledW - 3), Math.max(1.5, oledH * 0.24));
            ctx.fillStyle = oledTheme.mainColor;
            ctx.fillRect(oledX + 1.5, oledY + 1.5 + oledH * 0.34, Math.max(2, (oledW - 3) * 0.78), Math.max(1.5, oledH * 0.16));
            ctx.fillRect(oledX + 1.5, oledY + 1.5 + oledH * 0.60, Math.max(2, (oledW - 3) * 0.58), Math.max(1.5, oledH * 0.16));
        }

        // Front nose direction chevron
        ctx.fillStyle = '#38bdf8';
        ctx.beginPath();
        ctx.moveTo(0, pcbFront + 3);
        ctx.lineTo(-pcbW * 0.16, pcbFront + lPx * 0.16);
        ctx.lineTo(pcbW * 0.16, pcbFront + lPx * 0.16);
        ctx.closePath();
        ctx.fill();

        // LED1 (PA11 - Left) & LED2 (PB3 - Right) glow indicators
        const ledR = Math.max(2, wPx * 0.065);
        // LED1
        ctx.beginPath();
        ctx.arc(-pcbW * 0.28, lPx * 0.28, ledR, 0, Math.PI * 2);
        ctx.fillStyle = leds.led1 ? '#22c55e' : '#1e293b';
        ctx.fill();
        // LED2
        ctx.beginPath();
        ctx.arc(pcbW * 0.28, lPx * 0.28, ledR, 0, Math.PI * 2);
        ctx.fillStyle = leds.led2 ? '#f59e0b' : '#1e293b';
        ctx.fill();
        // Onboard PC13 LED
        ctx.beginPath();
        ctx.arc(0, lPx * 0.08, ledR * 0.85, 0, Math.PI * 2);
        ctx.fillStyle = leds.board ? '#38bdf8' : '#1e293b';
        ctx.fill();

        ctx.restore();
    }
}
