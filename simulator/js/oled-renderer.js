// ==============================================================================
// SSD1306 128x64 MONOCHROME / DUAL-COLOR OLED EMULATOR (MIRRORS src/display.cpp)
// Pixel-accurate 128x64 1-bit framebuffer + authentic 5x7 dot-matrix bitmap font
// ==============================================================================

import { DIR, DIR_NAMES, PATH_CMD, ROBOT_SPEC, SPEED_TIER, TARGET } from './config.js';

export const OLED_WIDTH = 128;
export const OLED_HEIGHT = 64;

export const OLED_THEMES = {
    dual: {
        name: 'Dual Yellow/Blue',
        topColor: '#fde047',
        topGlow: 'rgba(253, 224, 71, 0.32)',
        mainColor: '#38e8ff',
        mainGlow: 'rgba(56, 232, 255, 0.30)',
        offColor: '#071019',
        bgColor: '#03070d',
        splitRow: 16,
    },
    cyan: {
        name: 'Icy Cyan',
        topColor: '#56f0ff',
        topGlow: 'rgba(86, 240, 255, 0.32)',
        mainColor: '#56f0ff',
        mainGlow: 'rgba(86, 240, 255, 0.32)',
        offColor: '#07121b',
        bgColor: '#03080e',
        splitRow: 0,
    },
    white: {
        name: 'Pure White',
        topColor: '#f1f5f9',
        topGlow: 'rgba(241, 245, 249, 0.28)',
        mainColor: '#f1f5f9',
        mainGlow: 'rgba(241, 245, 249, 0.28)',
        offColor: '#0d1117',
        bgColor: '#04060a',
        splitRow: 0,
    },
    green: {
        name: 'Matrix Green',
        topColor: '#4ade80',
        topGlow: 'rgba(74, 222, 128, 0.30)',
        mainColor: '#4ade80',
        mainGlow: 'rgba(74, 222, 128, 0.30)',
        offColor: '#06140d',
        bgColor: '#020905',
        splitRow: 0,
    },
};

// Classic Adafruit GFX 5x7 column-major bitmap font (ASCII 0x20..0x7E)
// Each character has 5 bytes (columns left->right); bit 0 = top row, bit 6 = bottom row
const FONT_5X7 = {
    32: [0x00, 0x00, 0x00, 0x00, 0x00], // ' '
    33: [0x00, 0x00, 0x5f, 0x00, 0x00], // '!'
    34: [0x00, 0x07, 0x00, 0x07, 0x00], // '"'
    35: [0x14, 0x7f, 0x14, 0x7f, 0x14], // '#'
    36: [0x24, 0x2a, 0x7f, 0x2a, 0x12], // '$'
    37: [0x23, 0x13, 0x08, 0x64, 0x62], // '%'
    38: [0x36, 0x49, 0x55, 0x22, 0x50], // '&'
    39: [0x00, 0x05, 0x03, 0x00, 0x00], // '''
    40: [0x00, 0x1c, 0x22, 0x41, 0x00], // '('
    41: [0x00, 0x41, 0x22, 0x1c, 0x00], // ')'
    42: [0x14, 0x08, 0x3e, 0x08, 0x14], // '*'
    43: [0x08, 0x08, 0x3e, 0x08, 0x08], // '+'
    44: [0x00, 0x50, 0x30, 0x00, 0x00], // ','
    45: [0x08, 0x08, 0x08, 0x08, 0x08], // '-'
    46: [0x00, 0x60, 0x60, 0x00, 0x00], // '.'
    47: [0x20, 0x10, 0x08, 0x04, 0x02], // '/'
    48: [0x3e, 0x51, 0x49, 0x45, 0x3e], // '0'
    49: [0x00, 0x42, 0x7f, 0x40, 0x00], // '1'
    50: [0x42, 0x61, 0x51, 0x49, 0x46], // '2'
    51: [0x21, 0x41, 0x45, 0x4b, 0x31], // '3'
    52: [0x18, 0x14, 0x12, 0x7f, 0x10], // '4'
    53: [0x27, 0x45, 0x45, 0x45, 0x39], // '5'
    54: [0x3c, 0x4a, 0x49, 0x49, 0x30], // '6'
    55: [0x01, 0x71, 0x09, 0x05, 0x03], // '7'
    56: [0x36, 0x49, 0x49, 0x49, 0x36], // '8'
    57: [0x06, 0x49, 0x49, 0x29, 0x1e], // '9'
    58: [0x00, 0x36, 0x36, 0x00, 0x00], // ':'
    59: [0x00, 0x56, 0x36, 0x00, 0x00], // ';'
    60: [0x08, 0x14, 0x22, 0x41, 0x00], // '<'
    61: [0x14, 0x14, 0x14, 0x14, 0x14], // '='
    62: [0x00, 0x41, 0x22, 0x14, 0x08], // '>'
    63: [0x02, 0x01, 0x51, 0x09, 0x06], // '?'
    64: [0x32, 0x49, 0x79, 0x41, 0x3e], // '@'
    65: [0x7e, 0x11, 0x11, 0x11, 0x7e], // 'A'
    66: [0x7f, 0x49, 0x49, 0x49, 0x36], // 'B'
    67: [0x3e, 0x41, 0x41, 0x41, 0x22], // 'C'
    68: [0x7f, 0x41, 0x41, 0x22, 0x1c], // 'D'
    69: [0x7f, 0x49, 0x49, 0x49, 0x41], // 'E'
    70: [0x7f, 0x09, 0x09, 0x09, 0x01], // 'F'
    71: [0x3e, 0x41, 0x49, 0x49, 0x7a], // 'G'
    72: [0x7f, 0x08, 0x08, 0x08, 0x7f], // 'H'
    73: [0x00, 0x41, 0x7f, 0x41, 0x00], // 'I'
    74: [0x20, 0x40, 0x41, 0x3f, 0x01], // 'J'
    75: [0x7f, 0x08, 0x14, 0x22, 0x41], // 'K'
    76: [0x7f, 0x40, 0x40, 0x40, 0x40], // 'L'
    77: [0x7f, 0x02, 0x0c, 0x02, 0x7f], // 'M'
    78: [0x7f, 0x04, 0x08, 0x10, 0x7f], // 'N'
    79: [0x3e, 0x41, 0x41, 0x41, 0x3e], // 'O'
    80: [0x7f, 0x09, 0x09, 0x09, 0x06], // 'P'
    81: [0x3e, 0x41, 0x51, 0x21, 0x5e], // 'Q'
    82: [0x7f, 0x09, 0x19, 0x29, 0x46], // 'R'
    83: [0x46, 0x49, 0x49, 0x49, 0x31], // 'S'
    84: [0x01, 0x01, 0x7f, 0x01, 0x01], // 'T'
    85: [0x3f, 0x40, 0x40, 0x40, 0x3f], // 'U'
    86: [0x1f, 0x20, 0x40, 0x20, 0x1f], // 'V'
    87: [0x3f, 0x40, 0x38, 0x40, 0x3f], // 'W'
    88: [0x63, 0x14, 0x08, 0x14, 0x63], // 'X'
    89: [0x07, 0x08, 0x70, 0x08, 0x07], // 'Y'
    90: [0x61, 0x51, 0x49, 0x45, 0x43], // 'Z'
    91: [0x00, 0x7f, 0x41, 0x41, 0x00], // '['
    92: [0x02, 0x04, 0x08, 0x10, 0x20], // '\'
    93: [0x00, 0x41, 0x41, 0x7f, 0x00], // ']'
    94: [0x04, 0x02, 0x01, 0x02, 0x04], // '^'
    95: [0x40, 0x40, 0x40, 0x40, 0x40], // '_'
    96: [0x00, 0x01, 0x02, 0x04, 0x00], // '`'
    97: [0x20, 0x54, 0x54, 0x54, 0x78], // 'a'
    98: [0x7f, 0x48, 0x44, 0x44, 0x38], // 'b'
    99: [0x38, 0x44, 0x44, 0x44, 0x20], // 'c'
    100: [0x38, 0x44, 0x44, 0x48, 0x7f], // 'd'
    101: [0x38, 0x54, 0x54, 0x54, 0x18], // 'e'
    102: [0x08, 0x7e, 0x09, 0x01, 0x02], // 'f'
    103: [0x0c, 0x52, 0x52, 0x52, 0x3e], // 'g'
    104: [0x7f, 0x08, 0x04, 0x04, 0x78], // 'h'
    105: [0x00, 0x44, 0x7d, 0x40, 0x00], // 'i'
    106: [0x20, 0x40, 0x44, 0x3d, 0x00], // 'j'
    107: [0x7f, 0x10, 0x28, 0x44, 0x00], // 'k'
    108: [0x00, 0x41, 0x7f, 0x40, 0x00], // 'l'
    109: [0x7c, 0x04, 0x18, 0x04, 0x78], // 'm'
    110: [0x7c, 0x08, 0x04, 0x04, 0x78], // 'n'
    111: [0x38, 0x44, 0x44, 0x44, 0x38], // 'o'
    112: [0x7c, 0x14, 0x14, 0x14, 0x08], // 'p'
    113: [0x08, 0x14, 0x14, 0x18, 0x7c], // 'q'
    114: [0x7c, 0x08, 0x04, 0x04, 0x08], // 'r'
    115: [0x48, 0x54, 0x54, 0x54, 0x20], // 's'
    116: [0x04, 0x3f, 0x44, 0x40, 0x20], // 't'
    117: [0x3c, 0x40, 0x40, 0x20, 0x7c], // 'u'
    118: [0x1c, 0x20, 0x40, 0x20, 0x1c], // 'v'
    119: [0x3c, 0x40, 0x30, 0x40, 0x3c], // 'w'
    120: [0x44, 0x28, 0x10, 0x28, 0x44], // 'x'
    121: [0x0c, 0x50, 0x50, 0x50, 0x3c], // 'y'
    122: [0x44, 0x64, 0x54, 0x4c, 0x44], // 'z'
    123: [0x00, 0x08, 0x36, 0x41, 0x00], // '{'
    124: [0x00, 0x00, 0x7f, 0x00, 0x00], // '|'
    125: [0x00, 0x41, 0x36, 0x08, 0x00], // '}'
    126: [0x10, 0x08, 0x08, 0x10, 0x08], // '~'
};

export class OledEmulator {
    constructor(primaryCanvas, options = {}) {
        this.fb = new Uint8Array(OLED_WIDTH * OLED_HEIGHT);
        this.targets = [];
        this.themeKey = options.theme || 'dual';
        this.connected = true;
        this.i2cAddress = 0x3c;
        this.viewOverride = 'auto'; // 'auto' | 'map' | 'diag'

        if (primaryCanvas) {
            this.addTargetCanvas(primaryCanvas, options.scale || 3);
        }
    }

    addTargetCanvas(canvas, scale = 3) {
        if (!canvas) return;
        const ctx = canvas.getContext('2d');
        canvas.width = OLED_WIDTH * scale;
        canvas.height = OLED_HEIGHT * scale;
        this.targets.push({ canvas, ctx, scale });
        this.flush();
    }

    setTheme(themeKey) {
        if (!OLED_THEMES[themeKey]) return;
        this.themeKey = themeKey;
        this.flush();
    }

    getTheme() {
        return OLED_THEMES[this.themeKey] || OLED_THEMES.dual;
    }

    setConnected(isConnected) {
        this.connected = Boolean(isConnected);
        this.flush();
    }

    setViewOverride(mode) {
        this.viewOverride = mode;
    }

    clear() {
        this.fb.fill(0);
    }

    setPixel(x, y, on = true) {
        const ix = Math.floor(x);
        const iy = Math.floor(y);
        if (ix < 0 || ix >= OLED_WIDTH || iy < 0 || iy >= OLED_HEIGHT) return;
        this.fb[iy * OLED_WIDTH + ix] = on ? 1 : 0;
    }

    hLine(x, y, w, on = true) {
        const ix = Math.floor(x);
        const iy = Math.floor(y);
        const iw = Math.floor(w);
        for (let dx = 0; dx < iw; dx++) {
            this.setPixel(ix + dx, iy, on);
        }
    }

    vLine(x, y, h, on = true) {
        const ix = Math.floor(x);
        const iy = Math.floor(y);
        const ih = Math.floor(h);
        for (let dy = 0; dy < ih; dy++) {
            this.setPixel(ix, iy + dy, on);
        }
    }

    rect(x, y, w, h, filled = false, on = true) {
        const ix = Math.floor(x);
        const iy = Math.floor(y);
        const iw = Math.floor(w);
        const ih = Math.floor(h);
        if (iw <= 0 || ih <= 0) return;
        if (filled) {
            for (let dy = 0; dy < ih; dy++) {
                for (let dx = 0; dx < iw; dx++) {
                    this.setPixel(ix + dx, iy + dy, on);
                }
            }
        } else {
            this.hLine(ix, iy, iw, on);
            this.hLine(ix, iy + ih - 1, iw, on);
            this.vLine(ix, iy, ih, on);
            this.vLine(ix + iw - 1, iy, ih, on);
        }
    }

    drawChar(charCode, x, y, size = 1) {
        const glyph = FONT_5X7[charCode] || FONT_5X7[63];
        for (let col = 0; col < 5; col++) {
            const bits = glyph[col];
            for (let row = 0; row < 7; row++) {
                if ((bits >> row) & 1) {
                    if (size === 1) {
                        this.setPixel(x + col, y + row, true);
                    } else {
                        for (let sy = 0; sy < size; sy++) {
                            for (let sx = 0; sx < size; sx++) {
                                this.setPixel(x + col * size + sx, y + row * size + sy, true);
                            }
                        }
                    }
                }
            }
        }
    }

    text(str, x, y, size = 1) {
        const s = String(str);
        const stepX = 6 * size;
        let cx = Math.floor(x);
        const cy = Math.floor(y);
        for (let i = 0; i < s.length; i++) {
            const code = s.charCodeAt(i);
            if (code >= 32 && code <= 126) {
                this.drawChar(code, cx, cy, size);
            }
            cx += stepX;
            if (cx >= OLED_WIDTH) break;
        }
    }

    flush() {
        const theme = this.getTheme();
        for (const target of this.targets) {
            const { ctx, canvas, scale } = target;
            const w = canvas.width;
            const h = canvas.height;

            // Deep OLED glass substrate
            ctx.fillStyle = theme.bgColor;
            ctx.fillRect(0, 0, w, h);

            if (!this.connected) {
                // Unpowered dark OLED glass reflection
                const grad = ctx.createLinearGradient(0, 0, w, h);
                grad.addColorStop(0, 'rgba(255,255,255,0.03)');
                grad.addColorStop(0.45, 'rgba(255,255,255,0.0)');
                grad.addColorStop(1, 'rgba(0,0,0,0.2)');
                ctx.fillStyle = grad;
                ctx.fillRect(0, 0, w, h);
                continue;
            }

            // Fast OLED pixel matrix substrate (draws grid lines in O(W+H) instead of O(W*H))
            const pixDraw = scale >= 3 ? scale - 0.55 : scale - 0.35;
            const gap = scale - pixDraw;
            ctx.fillStyle = theme.offColor;
            ctx.fillRect(0, 0, w, h);
            ctx.fillStyle = theme.bgColor;
            for (let x = 1; x < OLED_WIDTH; x++) {
                ctx.fillRect(x * scale - gap, 0, gap, h);
            }
            for (let y = 1; y < OLED_HEIGHT; y++) {
                ctx.fillRect(0, y * scale - gap, w, gap);
            }

            // Physical 1px dark separator band between yellow & blue zones on Dual SSD1306
            if (theme.splitRow > 0) {
                ctx.fillStyle = '#010306';
                ctx.fillRect(0, theme.splitRow * scale - 1, w, 1.5);
            }

            // Pass 1: Soft phosphor bloom behind lit pixels
            for (let y = 0; y < OLED_HEIGHT; y++) {
                const isTop = theme.splitRow > 0 && y < theme.splitRow;
                ctx.fillStyle = isTop ? theme.topGlow : theme.mainGlow;
                const py = y * scale;
                const rowOff = y * OLED_WIDTH;
                for (let x = 0; x < OLED_WIDTH; x++) {
                    if (this.fb[rowOff + x]) {
                        ctx.fillRect(x * scale - 0.6, py - 0.6, scale + 0.8, scale + 0.8);
                    }
                }
            }

            // Pass 2: Crisp glowing OLED pixels
            for (let y = 0; y < OLED_HEIGHT; y++) {
                const isTop = theme.splitRow > 0 && y < theme.splitRow;
                ctx.fillStyle = isTop ? theme.topColor : theme.mainColor;
                const py = y * scale;
                const rowOff = y * OLED_WIDTH;
                for (let x = 0; x < OLED_WIDTH; x++) {
                    if (this.fb[rowOff + x]) {
                        ctx.fillRect(x * scale, py, pixDraw, pixDraw);
                    }
                }
            }
        }
    }

    // ==========================================================================
    // FIRMWARE SCREENS (1:1 MIRROR OF src/display.cpp)
    // ==========================================================================
    showSplash(batV) {
        this.clear();
        this.text('STM32F411CEU6', 25, 4, 1);
        this.text('MICROMOUSE', 4, 21, 2);
        this.text('v0.1 F411', 37, 41, 1);
        this.hLine(0, 52, 128);
        this.text(`BAT: ${batV.toFixed(2)}V`, 31, 55, 1);
        this.flush();
    }

    showMenu(mode, isRunning, batV, batPct, speedTier) {
        this.clear();
        this.text(`MODE:${mode} [${batV.toFixed(1)}V ${batPct}%]`, 0, 2, 1);
        this.hLine(0, 12, 128);

        switch (mode) {
            case 1:
                this.text('>> DIAGNOSTICS <<', 0, 17, 1);
                this.text('Live Sensor & Motor', 0, 28, 1);
                this.text('Telemetry stream', 0, 38, 1);
                break;
            case 2:
                this.text('>> WALL FOLLOWER <<', 0, 17, 1);
                this.text('Reactive left/right', 0, 28, 1);
                this.text('corridor navigation', 0, 38, 1);
                break;
            case 3:
                this.text('>> SCAN & SAVE <<', 0, 17, 1);
                this.text('3-Phase Floodfill', 0, 28, 1);
                this.text('Explore & Save Flash', 0, 38, 1);
                break;
            case 4:
                this.text('>> FAST RUN <<', 0, 17, 1);
                if (speedTier === SPEED_TIER.SAFE) {
                    this.text('Tier 1: SAFE', 0, 28, 1);
                    this.text('180 PWM sprint', 0, 38, 1);
                } else if (speedTier === SPEED_TIER.INSANE) {
                    this.text('Tier 3: INSANE', 0, 28, 1);
                    this.text('250 PWM max attack', 0, 38, 1);
                } else {
                    this.text('Tier 2: AGGRESSIVE', 0, 28, 1);
                    this.text('220 PWM sprint', 0, 38, 1);
                }
                break;
            case 5:
                this.text('>> CALIBRATION <<', 0, 17, 1);
                this.text('Measure IR ambient', 0, 28, 1);
                this.text('& Gyro Z zero-bias', 0, 38, 1);
                break;
            default:
                this.text('>> IDLE <<', 0, 17, 1);
                break;
        }

        this.hLine(0, 50, 128);
        if (isRunning) {
            this.text('* RUNNING * [SW3:EMG]', 0, 54, 1);
        } else if (mode === 4) {
            this.text('SW4:GO | SW2:TIER', 0, 54, 1);
        } else {
            this.text('READY [SW4 to START]', 0, 54, 1);
        }
        this.flush();
    }

    showDiagnostics(ir, wallL, wallF, wallR, yaw, distMm, batV) {
        this.clear();
        this.text(`DIAG:${batV.toFixed(2)}V|${Math.round(yaw)}deg`, 0, 1, 1);
        const wStr = `[${wallL ? 'L' : '.'} ${wallF ? 'F' : '.'} ${wallR ? 'R' : '.'}]`;
        this.text(`WALL:${wStr} D:${Math.round(distMm)}`, 0, 10, 1);
        this.hLine(0, 20, 128);

        const vals = [ir.left, ir.frontLeft, ir.frontCenter, ir.frontRight, ir.right];
        const xPos = [10, 34, 58, 82, 106];
        const labels = ['L', 'FL', 'FC', 'FR', 'R'];
        for (let i = 0; i < 5; i++) {
            const clamped = Math.max(0, Math.min(4000, vals[i]));
            const barH = Math.round((clamped / 4000) * 30);
            this.rect(xPos[i], 23, 12, 31, false);
            if (barH > 0) {
                this.rect(xPos[i] + 1, 53 - barH, 10, barH, true);
            }
            this.text(labels[i], xPos[i] + (labels[i].length === 1 ? 3 : 0), 56, 1);
        }
        this.flush();
    }

    showWallFollower(wallL, wallF, wallR, actionLabel, yaw, distMm) {
        this.clear();
        this.text('MODE 2: WALL FOLLOW', 0, 2, 1);
        this.hLine(0, 12, 128);
        const wStr = `[${wallL ? 'L' : '.'} ${wallF ? 'F' : '.'} ${wallR ? 'R' : '.'}]`;
        this.text(wStr, 4, 18, 2);
        this.text(`Act: ${actionLabel}`, 0, 38, 1);
        this.hLine(0, 50, 128);
        this.text(`Y:${Math.round(yaw)}d D:${Math.round(distMm)}mm`, 0, 54, 1);
        this.flush();
    }

    showMazeStatus(x, y, dir, actionLabel, target, isAtGoal, visitedCount = null, totalCells = null) {
        this.clear();
        if (target === TARGET.START) {
            this.text(isAtGoal ? 'RETURN: AT START!' : 'RETURN: TO START', 0, 2, 1);
        } else if (target === TARGET.EXPLORE) {
            this.text(isAtGoal ? 'EXPLORE: 100% DONE!' : 'EXPLORE: FULL MAZE', 0, 2, 1);
        } else {
            this.text(isAtGoal ? 'SCAN: GOAL REACH!' : 'SCAN: TO GOAL', 0, 2, 1);
        }
        this.hLine(0, 12, 128);
        this.text(`(${x},${y}) ${DIR_NAMES[dir & 3]}`, 0, 18, 2);
        this.text(`Act: ${actionLabel}`, 0, 39, 1);
        this.hLine(0, 50, 128);
        if (visitedCount !== null && totalCells !== null) {
            const pct = Math.round((visitedCount / totalCells) * 100);
            this.text(`MAP:${visitedCount}/${totalCells} (${pct}%)`, 0, 54, 1);
        } else {
            this.text('SW3: Emergency Brake', 0, 54, 1);
        }
        this.flush();
    }

    showFastRunStep(stepIdx, totalSteps, cmd, count) {
        this.clear();
        this.text(`FAST RUN [${stepIdx + 1}/${totalSteps}]`, 0, 2, 1);
        this.hLine(0, 12, 128);

        let big = 'FINISH!';
        let sub = 'Goal Reached!';
        switch (cmd) {
            case PATH_CMD.SPRINT:
                big = `SPRINT ${count}x`;
                sub = `Dist: ${Math.round(count * ROBOT_SPEC.cellSizeMm)} mm`;
                break;
            case PATH_CMD.CURVE_LEFT:
                big = 'SLALOM <';
                sub = 'Smooth Arc 90 Left';
                break;
            case PATH_CMD.CURVE_RIGHT:
                big = 'SLALOM >';
                sub = 'Smooth Arc 90 Right';
                break;
            case PATH_CMD.UTURN_LEFT:
                big = 'UTURN 180<';
                sub = 'Smooth 180 Left Arc';
                break;
            case PATH_CMD.UTURN_RIGHT:
                big = 'UTURN 180>';
                sub = 'Smooth 180 Right Arc';
                break;
            case PATH_CMD.DIAG_ENTER_LEFT:
                big = 'DIAG ENT<';
                sub = 'Curve 45L -> Snake';
                break;
            case PATH_CMD.DIAG_ENTER_RIGHT:
                big = 'DIAG ENT>';
                sub = 'Curve 45R -> Snake';
                break;
            case PATH_CMD.DIAG_SPRINT:
                big = `DIAG ${count}x`;
                sub = `Snake: ${Math.round(count * 127.28)} mm`;
                break;
            case PATH_CMD.DIAG_EXIT_LEFT:
                big = 'DIAG EXT<';
                sub = 'Snake -> Curve 45L';
                break;
            case PATH_CMD.DIAG_EXIT_RIGHT:
                big = 'DIAG EXT>';
                sub = 'Snake -> Curve 45R';
                break;
            case PATH_CMD.PIVOT_180:
                big = 'PIVOT 180';
                sub = 'Turn Around';
                break;
            case PATH_CMD.FINISH:
                big = 'FINISH!';
                sub = 'Goal Reached!';
                break;
            default:
                break;
        }
        this.text(big, 0, 18, 2);
        this.text(sub, 0, 39, 1);
        this.hLine(0, 50, 128);
        this.text('SW3: Emergency Brake', 0, 54, 1);
        this.flush();
    }

    showCalibration(stepName, isDone) {
        this.clear();
        this.text('>> CALIBRATION <<', 12, 2, 1);
        this.hLine(0, 12, 128);
        this.text(stepName, 0, 24, 1);
        this.text(isDone ? 'STATUS: SUCCESS!' : 'Please keep still...', 0, 44, 1);
        this.flush();
    }

    drawMiniMap(robotMaze, startX, startY, boxSize = 62) {
        const maxDim = Math.max(robotMaze.width, robotMaze.height);
        const cellPx = Math.max(3, Math.floor(boxSize / maxDim));
        const mazeW = robotMaze.width * cellPx;
        const mazeH = robotMaze.height * cellPx;

        this.rect(startX, startY, mazeW, mazeH, false);

        const gx = startX + robotMaze.goalMinX * cellPx;
        const gy = startY + (robotMaze.height - 1 - robotMaze.goalMaxY) * cellPx;
        const gw = (robotMaze.goalMaxX - robotMaze.goalMinX + 1) * cellPx;
        const gh = (robotMaze.goalMaxY - robotMaze.goalMinY + 1) * cellPx;
        this.rect(gx, gy, gw, gh, false);

        for (let x = 0; x < robotMaze.width; x++) {
            for (let y = 0; y < robotMaze.height; y++) {
                const w = robotMaze.walls[x][y];
                if (!w) continue;
                const px = startX + x * cellPx;
                const py = startY + (robotMaze.height - 1 - y) * cellPx;
                if (w & (1 << DIR.NORTH)) this.hLine(px, py, cellPx);
                if (w & (1 << DIR.EAST)) this.vLine(px + cellPx - 1, py, cellPx);
                if (w & (1 << DIR.SOUTH)) this.hLine(px, py + cellPx - 1, cellPx);
                if (w & (1 << DIR.WEST)) this.vLine(px, py, cellPx);
            }
        }

        const dot = cellPx >= 8 ? Math.floor(cellPx / 2) : 2;
        const rx = startX + robotMaze.posX * cellPx + Math.floor((cellPx - dot) / 2);
        const ry = startY + (robotMaze.height - 1 - robotMaze.posY) * cellPx + Math.floor((cellPx - dot) / 2);
        this.rect(rx, ry, dot, dot, true);
    }

    showLiveMiniMap(robotMaze, phaseLabel, lapTimeMs, batV) {
        this.clear();
        this.text(phaseLabel.slice(0, 10), 0, 2, 1);
        this.hLine(0, 12, 61);
        this.text(`(${robotMaze.posX},${robotMaze.posY}) ${DIR_NAMES[robotMaze.currentHeading & 3]}`, 0, 18, 1);
        const vis = robotMaze.getVisitedCount();
        const tot = robotMaze.width * robotMaze.height;
        this.text(`MAP:${vis}/${tot}`, 0, 29, 1);
        this.text(`T:${(lapTimeMs / 1000).toFixed(1)}s`, 0, 40, 1);
        this.text(`${batV.toFixed(2)}V`, 0, 52, 1);
        this.drawMiniMap(robotMaze, 64, 1, 62);
        this.flush();
    }

    showLapResult(lapTimeMs, speedTier, isGoal, robotMaze) {
        this.clear();
        this.text(isGoal ? 'FINISH!' : 'START (0,0)', 0, 2, 1);
        this.hLine(0, 12, 61);
        this.text('TIME:', 0, 17, 1);
        this.text(`${(lapTimeMs / 1000).toFixed(2)}s`, 0, 28, 1);
        const tierLabel = speedTier === SPEED_TIER.SAFE ? 'SAFE' : (speedTier === SPEED_TIER.INSANE ? 'INSANE' : 'AGGR');
        this.text(`T:${tierLabel}`, 0, 40, 1);
        this.text('SW4:MENU', 0, 53, 1);
        this.drawMiniMap(robotMaze, 64, 1, 62);
        this.flush();
    }
}
