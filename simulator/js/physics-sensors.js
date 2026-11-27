// ==============================================================================
// MICROMOUSE 2D RAYCASTING IR SENSORS, CONTINUOUS KINEMATICS & WEB AUDIO BUZZER
// ==============================================================================

import {
    DIR,
    ROBOT_SPEC,
    THRESHOLDS,
} from './config.js';

// Coordinate convention in mm:
// - Origin (0, 0) is bottom-left corner of cell (0,0)
// - Cell (cx, cy) center is ((cx + 0.5) * 180, (cy + 0.5) * 180)
// - Angle (deg): 0 = NORTH (+Y), 90 = EAST (+X), 180 = SOUTH (-Y), 270 = WEST (-X)

export function dirToHeadingDeg(dir) {
    return (dir & 3) * 90;
}

export function normalizeAngleDeg(deg) {
    let a = deg % 360;
    if (a < 0) a += 360;
    return a;
}

export function wrapSignedDeg(deg) {
    let a = ((deg + 180) % 360 + 360) % 360 - 180;
    return a;
}

export function headingToUnitVec(headingDeg) {
    const rad = (headingDeg * Math.PI) / 180;
    return { dx: Math.sin(rad), dy: Math.cos(rad) };
}

// ==============================================================================
// 5x TCRT5000 IR SENSOR ARRAY (2D RAYCASTER -> 12-BIT INVERTED ADC + EMA)
// ==============================================================================
// Sensor mounts relative to robot axle center (local +X right, local +Y forward)
const SENSOR_MOUNTS = [
    { key: 'left',        label: 'L',  lx: -45, ly:  22, relAngleDeg: -90 },
    { key: 'frontLeft',   label: 'FL', lx: -34, ly:  54, relAngleDeg: -45 },
    { key: 'frontCenter', label: 'FC', lx:   0, ly:  64, relAngleDeg:   0 },
    { key: 'frontRight',  label: 'FR', lx:  34, ly:  54, relAngleDeg:  45 },
    { key: 'right',       label: 'R',  lx:  45, ly:  22, relAngleDeg:  90 },
];

export class SensorArray {
    constructor() {
        this.frontThreshold = THRESHOLDS.defaultFront;
        this.sideThreshold = THRESHOLDS.defaultSide;
        this.ambientLightAdc = 140; // Normal indoor ambient IR
        this.noiseEnabled = true;
        this.emaAlpha = 0.4;
        this.raw = { left: 0, frontLeft: 0, frontCenter: 0, frontRight: 0, right: 0 };
        this.filtered = { left: 0, frontLeft: 0, frontCenter: 0, frontRight: 0, right: 0 };
        this.rays = [];
        this.initialized = false;
    }

    // Cast a single ray in mm against TrueMaze grid walls (including wall thickness)
    castRay(trueMaze, ox, oy, dirX, dirY, maxRangeMm = 260) {
        const cell = ROBOT_SPEC.cellSizeMm;
        const halfWall = ROBOT_SPEC.wallThicknessMm * 0.5;
        const maxX = trueMaze.width * cell;
        const maxY = trueMaze.height * cell;

        // Collect candidate wall segments in nearby cells (fast & exact)
        const baseCx = Math.floor(ox / cell);
        const baseCy = Math.floor(oy / cell);
        let bestDist = maxRangeMm;
        let hitWall = false;

        const testSegment = (x1, y1, x2, y2) => {
            const rx = dirX;
            const ry = dirY;
            const sx = x2 - x1;
            const sy = y2 - y1;
            const denom = rx * sy - ry * sx;
            if (Math.abs(denom) < 1e-6) return;
            const qpx = x1 - ox;
            const qpy = y1 - oy;
            const t = (qpx * sy - qpy * sx) / denom;
            const u = (qpx * ry - qpy * rx) / denom;
            if (t >= 0 && t < bestDist && u >= 0 && u <= 1) {
                bestDist = t;
                hitWall = true;
            }
        };

        const minCx = Math.max(0, baseCx - 2);
        const maxCx = Math.min(trueMaze.width - 1, baseCx + 2);
        const minCy = Math.max(0, baseCy - 2);
        const maxCy = Math.min(trueMaze.height - 1, baseCy + 2);

        for (let cx = minCx; cx <= maxCx; cx++) {
            for (let cy = minCy; cy <= maxCy; cy++) {
                const x0 = cx * cell;
                const y0 = cy * cell;
                const x1 = x0 + cell;
                const y1 = y0 + cell;

                if (trueMaze.hasWall(cx, cy, DIR.NORTH)) {
                    testSegment(x0, y1 - halfWall, x1, y1 - halfWall);
                    testSegment(x0, y1 + halfWall, x1, y1 + halfWall);
                }
                if (trueMaze.hasWall(cx, cy, DIR.SOUTH)) {
                    testSegment(x0, y0 + halfWall, x1, y0 + halfWall);
                    testSegment(x0, y0 - halfWall, x1, y0 - halfWall);
                }
                if (trueMaze.hasWall(cx, cy, DIR.EAST)) {
                    testSegment(x1 - halfWall, y0, x1 - halfWall, y1);
                    testSegment(x1 + halfWall, y0, x1 + halfWall, y1);
                }
                if (trueMaze.hasWall(cx, cy, DIR.WEST)) {
                    testSegment(x0 + halfWall, y0, x0 + halfWall, y1);
                    testSegment(x0 - halfWall, y0, x0 - halfWall, y1);
                }
            }
        }

        // Also clamp to outer arena boundary
        if (Math.abs(dirX) > 1e-6) {
            const t0 = (0 - ox) / dirX;
            const t1 = (maxX - ox) / dirX;
            if (t0 >= 0 && t0 < bestDist) { bestDist = t0; hitWall = true; }
            if (t1 >= 0 && t1 < bestDist) { bestDist = t1; hitWall = true; }
        }
        if (Math.abs(dirY) > 1e-6) {
            const t0 = (0 - oy) / dirY;
            const t1 = (maxY - oy) / dirY;
            if (t0 >= 0 && t0 < bestDist) { bestDist = t0; hitWall = true; }
            if (t1 >= 0 && t1 < bestDist) { bestDist = t1; hitWall = true; }
        }

        return {
            distMm: bestDist,
            hitX: ox + dirX * bestDist,
            hitY: oy + dirY * bestDist,
            hitWall,
        };
    }

    // Realistic TCRT5000 inverted ADC curve (high ADC = close wall, low ADC = open)
    // Calibrated to match config.h:
    // - At center of 180mm cell with side wall (~39mm from side sensor): ~1650 ADC (>600 side threshold)
    // - At center of 180mm cell with front wall (~20mm from FC sensor): ~2400 ADC (>650 front threshold)
    // - At ~65-70mm from front wall: ~700-750 ADC (WALL_FRONT_STOP_ADC)
    // - Open corridor (>140mm): ambientLightAdc + small tail (<320 ADC)
    distanceToAdc(distMm) {
        const effective = Math.max(4, distMm);
        // Inverse-square-ish IR reflectance curve
        const reflected = 3900 / (1 + Math.pow(effective / 34, 2.25));
        const noise = this.noiseEnabled ? (Math.random() - 0.5) * 26 : 0;
        return Math.round(Math.max(0, Math.min(4095, this.ambientLightAdc + reflected + noise)));
    }

    update(trueMaze, robotXMm, robotYMm, headingDeg, snapEma = false) {
        const rad = (headingDeg * Math.PI) / 180;
        const sinH = Math.sin(rad);
        const cosH = Math.cos(rad);
        // Local +Y is forward (sinH, cosH); local +X is right (cosH, -sinH)
        const rays = [];

        for (const m of SENSOR_MOUNTS) {
            const ox = robotXMm + m.lx * cosH + m.ly * sinH;
            const oy = robotYMm - m.lx * sinH + m.ly * cosH;
            const rayAngle = headingDeg + m.relAngleDeg;
            const { dx, dy } = headingToUnitVec(rayAngle);
            const hit = this.castRay(trueMaze, ox, oy, dx, dy, 250);
            const adc = this.distanceToAdc(hit.distMm);

            this.raw[m.key] = adc;
            if (!this.initialized || snapEma) {
                this.filtered[m.key] = adc;
            } else {
                this.filtered[m.key] = Math.round(
                    this.emaAlpha * adc + (1 - this.emaAlpha) * this.filtered[m.key]
                );
            }

            const thresh = m.key === 'frontCenter' ? this.frontThreshold : this.sideThreshold;
            rays.push({
                key: m.key,
                label: m.label,
                ox,
                oy,
                hitX: hit.hitX,
                hitY: hit.hitY,
                distMm: hit.distMm,
                adc: this.filtered[m.key],
                detected: this.filtered[m.key] > thresh,
            });
        }

        this.rays = rays;
        this.initialized = true;
    }

    flushFilter(trueMaze, robotXMm, robotYMm, headingDeg) {
        this.update(trueMaze, robotXMm, robotYMm, headingDeg, true);
    }

    // Mirrors Sensors::hasWallFront / Left / Right (pure FC > frontThreshold, L/R > sideThreshold)
    hasWallFront() {
        return this.filtered.frontCenter > this.frontThreshold;
    }

    hasWallLeft() {
        return this.filtered.left > this.sideThreshold;
    }

    hasWallRight() {
        return this.filtered.right > this.sideThreshold;
    }

    // Mirrors fixed Sensors::calibrateThresholds() in src/sensors.cpp
    calibrateThresholds(trueMaze, robotXMm, robotYMm, headingDeg) {
        this.flushFilter(trueMaze, robotXMm, robotYMm, headingDeg);
        const avgFC = this.raw.frontCenter;
        const avgSide = Math.round((this.raw.left + this.raw.right) / 2);

        const adaptiveFront = avgFC < THRESHOLDS.defaultFront ? avgFC + 200 : THRESHOLDS.defaultFront;
        this.frontThreshold = Math.max(THRESHOLDS.defaultFront, Math.min(1800, adaptiveFront));

        const adaptiveSide = avgSide < THRESHOLDS.defaultSide ? avgSide + 180 : THRESHOLDS.defaultSide;
        this.sideThreshold = Math.max(THRESHOLDS.defaultSide, Math.min(1500, adaptiveSide));

        return {
            frontThreshold: this.frontThreshold,
            sideThreshold: this.sideThreshold,
        };
    }
}

// ==============================================================================
// WEB AUDIO BUZZER SYNTHESIZER (MIRRORS src/buzzer.cpp MELODIES)
// ==============================================================================
export class BuzzerSynth {
    constructor() {
        this.enabled = true;
        this.ctx = null;
    }

    ensureContext() {
        if (!this.enabled) return null;
        if (!this.ctx) {
            const AudioCtx = window.AudioContext || window.webkitAudioContext;
            if (!AudioCtx) return null;
            this.ctx = new AudioCtx();
        }
        if (this.ctx.state === 'suspended') {
            this.ctx.resume().catch(() => {});
        }
        return this.ctx;
    }

    playTone(freqHz, durationMs, delayMs = 0, volume = 0.06) {
        if (!this.enabled || freqHz <= 0) return;
        const ctx = this.ensureContext();
        if (!ctx) return;
        const start = ctx.currentTime + delayMs / 1000;
        const stop = start + durationMs / 1000;
        const osc = ctx.createOscillator();
        const gain = ctx.createGain();
        osc.type = 'square';
        osc.frequency.setValueAtTime(freqHz, start);
        gain.gain.setValueAtTime(volume, start);
        gain.gain.exponentialRampToValueAtTime(0.0001, stop);
        osc.connect(gain);
        gain.connect(ctx.destination);
        osc.start(start);
        osc.stop(stop + 0.01);
    }

    playClick() {
        this.playTone(2200, 28, 0, 0.05);
    }

    playStartup() {
        this.playTone(1047, 70, 0);
        this.playTone(1319, 70, 80);
        this.playTone(1568, 120, 160);
    }

    playGoal() {
        this.playTone(2000, 80, 0);
        this.playTone(2500, 160, 100);
    }

    playVictory() {
        const notes = [1047, 1319, 1568, 2093, 1568, 2093];
        const durs = [90, 90, 90, 180, 90, 260];
        let offset = 0;
        for (let i = 0; i < notes.length; i++) {
            this.playTone(notes[i], durs[i], offset, 0.055);
            offset += durs[i] + 25;
        }
    }

    playAlert() {
        this.playTone(600, 110, 0, 0.07);
        this.playTone(420, 150, 140, 0.07);
    }
}

// ==============================================================================
// BATTERY MONITOR (1S LiPo 3.30V - 4.20V)
// ==============================================================================
export class BatteryModel {
    constructor() {
        this.voltage = 4.12; // Freshly charged 1S LiPo
        this.drainEnabled = true;
    }

    getPercentage() {
        const pct = Math.round(((this.voltage - 3.3) / (4.2 - 3.3)) * 100);
        return Math.max(0, Math.min(100, pct));
    }

    isCritical() {
        return this.voltage < THRESHOLDS.batteryCriticalV;
    }

    isLow() {
        return this.voltage < THRESHOLDS.batteryLowV;
    }

    stepDrain(dtSec, activeMotorPwm = 0) {
        if (!this.drainEnabled) return;
        const rate = activeMotorPwm > 0 ? 0.0018 * (activeMotorPwm / 200) : 0.0001;
        this.voltage = Math.max(3.25, this.voltage - rate * dtSec);
    }
}
