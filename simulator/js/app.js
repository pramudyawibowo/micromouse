// ==============================================================================
// MICROMOUSE WEB SIMULATOR - MAIN APPLICATION CONTROLLER
// Mirrors src/main.cpp, src/navigator.cpp, src/ui.cpp & src/display.cpp
// ==============================================================================

import {
    ACTION,
    ACTION_LABELS,
    DIR,
    DIR_DX,
    DIR_DY,
    DIR_NAMES,
    GRID_PRESETS,
    MODE,
    PATH_CMD,
    ROBOT_SPEC,
    SPEED_TIER,
    SPEEDS,
    TARGET,
    THRESHOLDS,
} from './config.js';
import { RobotMaze, TrueMaze } from './maze-engine.js';
import {
    BatteryModel,
    BuzzerSynth,
    dirToHeadingDeg,
    headingToUnitVec,
    normalizeAngleDeg,
    SensorArray,
    wrapSignedDeg,
} from './physics-sensors.js';
import { OledEmulator } from './oled-renderer.js';
import { ArenaRenderer } from './arena-renderer.js';

class MicromouseSimulatorApp {
    constructor() {
        // Core models
        this.gridKey = '6x6';
        this.presetId = 'default_6x6';
        this.trueMaze = new TrueMaze(GRID_PRESETS[this.gridKey]);
        this.trueMaze.loadPreset(this.presetId);
        this.robotMaze = new RobotMaze(GRID_PRESETS[this.gridKey]);
        this.sensors = new SensorArray();
        this.battery = new BatteryModel();
        this.buzzer = new BuzzerSynth();

        // Renderers
        this.oled = new OledEmulator(document.getElementById('oled-canvas'), { theme: 'dual', scale: 3 });
        this.oled.addTargetCanvas(document.getElementById('oled-hud-canvas'), 2);
        this.lastOledLiveTs = 0;
        this.arena = new ArenaRenderer(document.getElementById('arena-canvas'));

        // Firmware state (mirrors src/main.cpp)
        this.selectedMode = MODE.SCAN_MAZE;
        this.fastRunTier = SPEED_TIER.AGGRESSIVE;
        this.running = false;
        this.paused = false;
        this.stepOnceRequested = false;
        this.simSpeed = 1.0;

        // LED states
        this.leds = { led1: true, led2: true, board: false };

        // Continuous robot physical state (mm, deg)
        this.robot = {
            xMm: ROBOT_SPEC.cellSizeMm * 0.5,
            yMm: ROBOT_SPEC.cellSizeMm * 0.5,
            headingDeg: 0,
            yawDeg: 0,
            distMm: 0,
            pwmL: 0,
            pwmR: 0,
            velMmPerSec: 0,
        };

        // Active motion task queue
        this.motionQueue = [];
        this.activeMotion = null;
        this.simTimeMs = 0;
        this.lapStartSimMs = 0;
        this.lastLapResult = null;
        this.phase = 'IDLE'; // IDLE, COUNTDOWN, DIAG, WALL, SCAN, RETURN, FAST, CAL, MOTOR_TEST

        // Fast Run execution state
        this.fastPath = [];
        this.fastPathCells = [];
        this.fastPathPoints = [];
        this.fastStepIndex = -1;
        this.atCellBoundary = false;
        this.returningFromFastRun = false;

        // Visual trails
        this.trails = {
            scan: [],
            explore: [],
            returnTrip: [],
            fastRun: [],
        };

        // Manual keyboard state for Diagnostics mode
        this.keysDown = new Set();

        // Display / Rendering options
        this.options = {
            showTrueWalls: true,
            fogOfWar: true,
            showHeatmap: true,
            showFloodNumbers: true,
            showSensorRays: true,
            showOptimalPath: true,
            showTrails: true,
            slalomMode: true,
            editMode: false,
        };

        // Try boot load from Virtual Flash (mirrors setup() in src/main.cpp)
        if (this.robotMaze.loadFromFlash(this.trueMaze.getSignature())) {
            this.selectedMode = MODE.FAST_RUN;
            this.leds.led1 = false;
            this.leds.led2 = false;
            this.refreshFastestPathPreview();
        } else {
            this.selectedMode = MODE.SCAN_MAZE;
            this.leds.led1 = true;
            this.leds.led2 = true;
        }

        this.bindUI();
        this.resetRobotToStart(false);
        this.sensors.flushFilter(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg);

        // Show splash briefly then menu
        this.oled.showSplash(this.battery.voltage);
        this.logSerial('==============================================', 'accent');
        this.logSerial('  STM32F411CEU6 MICROMOUSE WEB SIMULATOR v0.1', 'accent');
        this.logSerial('==============================================', 'accent');
        this.logSerial(`Grid: ${this.trueMaze.width}x${this.trueMaze.height} | Goal: (${this.trueMaze.goalMinX},${this.trueMaze.goalMinY})..(${this.trueMaze.goalMaxX},${this.trueMaze.goalMaxY})`);
        this.logSerial(`Virtual Flash: ${this.robotMaze.mazeMapped ? 'LOADED [READY FOR FAST RUN]' : 'EMPTY [SCAN REQUIRED]'}`);
        this.logSerial('Ketik "help" di Serial Monitor atau tekan SW4 (START) untuk memulai.', 'muted');

        setTimeout(() => {
            if (!this.running) this.renderOledMenu();
        }, 700);

        this.updateUIControls();
        this.lastFrameTs = performance.now();
        requestAnimationFrame((ts) => this.frameLoop(ts));
    }

    // ==========================================================================
    // SERIAL MONITOR LOGGING
    // ==========================================================================
    logSerial(msg, tone = 'normal') {
        const out = document.getElementById('serial-output');
        if (!out) return;
        const line = document.createElement('div');
        line.className = `serial-line tone-${tone}`;
        const tSec = (this.simTimeMs / 1000).toFixed(2).padStart(6, ' ');
        line.textContent = `[${tSec}s] ${msg}`;
        out.appendChild(line);
        while (out.childNodes.length > 260) {
            out.removeChild(out.firstChild);
        }
        out.scrollTop = out.scrollHeight;
    }

    // ==========================================================================
    // UI BINDINGS
    // ==========================================================================
    bindUI() {
        const $ = (id) => document.getElementById(id);

        // Hardware push buttons SW1 - SW4
        $('btn-sw1').addEventListener('click', () => this.pressSW1());
        $('btn-sw2').addEventListener('click', () => this.pressSW2());
        $('btn-sw3').addEventListener('click', () => this.pressSW3());
        $('btn-sw4').addEventListener('click', () => this.pressSW4());

        // Simulation playback controls
        $('btn-pause').addEventListener('click', () => {
            this.paused = !this.paused;
            $('btn-pause').textContent = this.paused ? 'Resume' : 'Pause';
            $('btn-pause').classList.toggle('is-active', this.paused);
        });

        $('btn-step').addEventListener('click', () => {
            if (!this.running) {
                this.pressSW4();
            }
            this.paused = true;
            $('btn-pause').textContent = 'Resume';
            $('btn-pause').classList.add('is-active');
            this.stepOnceRequested = true;
        });

        $('btn-reset-robot').addEventListener('click', () => {
            this.stopRun(false);
            this.resetRobotToStart(false);
            this.logSerial('Robot diposisikan ulang ke Start (0,0) menghadap UTARA.', 'muted');
        });

        $('btn-reset-memory').addEventListener('click', () => {
            this.stopRun(false);
            this.robotMaze.resetWalls();
            this.robotMaze.eraseFlash();
            this.clearFastPathPreview();
            this.resetRobotToStart(true);
            this.selectedMode = MODE.SCAN_MAZE;
            this.updateModeLeds();
            this.renderOledMenu();
            this.renderFastPathPills();
            this.updateUIControls();
            this.logSerial('Memori RAM & Virtual Flash dihapus. Siap Mode 3 (Scan Maze).', 'warn');
        });

        // Grid size & maze presets
        $('sel-grid').addEventListener('change', (e) => {
            this.changeGridSize(e.target.value);
        });

        $('sel-preset').addEventListener('change', (e) => {
            this.presetId = e.target.value;
            this.loadArenaPreset(this.presetId);
        });

        $('btn-random-maze').addEventListener('click', () => {
            this.stopRun(false);
            this.trueMaze.generateRandom();
            this.robotMaze.resetWalls();
            this.clearFastPathPreview();
            this.resetRobotToStart(true);
            this.selectedMode = MODE.SCAN_MAZE;
            this.updateModeLeds();
            this.renderOledMenu();
            this.renderFastPathPills();
            this.updateUIControls();
            this.logSerial(`Labirin acak baru (${this.trueMaze.width}x${this.trueMaze.height}) dibuat!`, 'accent');
        });

        $('btn-clear-walls').addEventListener('click', () => {
            this.stopRun(false);
            this.trueMaze.clearInterior();
            this.robotMaze.resetWalls();
            this.clearFastPathPreview();
            this.resetRobotToStart(true);
            this.renderFastPathPills();
            this.updateUIControls();
            this.logSerial('Dinding interior dikosongkan. Aktifkan "Edit Dinding" untuk menggambar labirin.', 'muted');
        });

        // Edit walls toggle
        $('chk-edit-mode').addEventListener('change', (e) => {
            this.options.editMode = e.target.checked;
            $('arena-canvas').style.cursor = this.options.editMode ? 'pointer' : 'default';
            $('edit-hint').classList.toggle('visible', this.options.editMode);
        });

        // Visual overlay checkboxes
        const bindCheck = (id, key) => {
            $(id).addEventListener('change', (e) => {
                this.options[key] = e.target.checked;
            });
        };
        bindCheck('chk-fog', 'fogOfWar');
        bindCheck('chk-heatmap', 'showHeatmap');
        bindCheck('chk-flood-num', 'showFloodNumbers');
        bindCheck('chk-rays', 'showSensorRays');
        bindCheck('chk-opt-path', 'showOptimalPath');
        bindCheck('chk-trails', 'showTrails');

        // Floating OLED HUD toggle & close button
        const setOledHudVisible = (visible) => {
            const hud = $('oled-hud');
            const chk = $('chk-oled-hud');
            if (hud) hud.classList.toggle('is-hidden', !visible);
            if (chk) chk.checked = visible;
        };
        $('chk-oled-hud').addEventListener('change', (e) => {
            setOledHudVisible(e.target.checked);
        });
        $('btn-oled-hud-close').addEventListener('click', () => {
            setOledHudVisible(false);
        });

        // Smooth Scan & Slalom Mengular mode toggle
        $('chk-slalom').addEventListener('change', (e) => {
            this.options.slalomMode = e.target.checked;
            this.refreshFastestPathPreview();
            this.logSerial(
                this.options.slalomMode
                    ? '[MOTION] Mode Smooth Scan + Slalom Mengular (45°/90° Arc) AKTIF.'
                    : '[MOTION] Mode Klasik Ortogonal (Sel-per-Sel + Pivot 90°) AKTIF.',
                'accent'
            );
        });

        // OLED Color Theme selector (Dual Yellow/Blue, Cyan, White, Green)
        document.querySelectorAll('[data-oled-theme]').forEach((btn) => {
            btn.addEventListener('click', () => {
                this.setOledTheme(btn.dataset.oledTheme);
            });
        });

        // OLED Screen View selector (Auto firmware mirror, Live Mini-Map, Live IR Diagnostics)
        document.querySelectorAll('[data-oled-view]').forEach((btn) => {
            btn.addEventListener('click', () => {
                this.setOledView(btn.dataset.oledView);
            });
        });

        // OLED I2C Power / Hot-Plug simulation (mirrors Display::checkConnection())
        $('btn-oled-power').addEventListener('click', () => {
            this.setOledPower(!this.oled.connected);
        });

        // Speed slider
        $('rng-speed').addEventListener('input', (e) => {
            this.simSpeed = parseFloat(e.target.value);
            $('lbl-speed').textContent = `${this.simSpeed.toFixed(1)}×`;
        });

        // Battery slider (lets user test 3.50V critical cutoff & 3.60V warning!)
        $('rng-battery').addEventListener('input', (e) => {
            this.battery.voltage = parseFloat(e.target.value);
            this.updateBatteryUI();
            if (!this.running) this.renderOledMenu();
        });

        // Ambient IR light slider (lets user test Ambient Light Rejection!)
        $('rng-ambient').addEventListener('input', (e) => {
            this.sensors.ambientLightAdc = parseInt(e.target.value, 10);
            $('lbl-ambient').textContent = `${this.sensors.ambientLightAdc} ADC`;
            this.sensors.update(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg, true);
        });

        // Buzzer mute toggle
        $('chk-buzzer').addEventListener('change', (e) => {
            this.buzzer.enabled = e.target.checked;
        });

        // Flash quick buttons
        $('btn-flash-save').addEventListener('click', () => {
            const res = this.robotMaze.saveToFlash(this.trueMaze.getSignature());
            this.refreshFastestPathPreview();
            this.updateUIControls();
            this.logSerial(
                `[FLASH] Saved! Magic=0x${res.magic.toString(16).toUpperCase()} CRC=0x${res.checksum.toString(16).toUpperCase().padStart(8, '0')}`,
                'success'
            );
        });

        $('btn-flash-load').addEventListener('click', () => {
            if (this.robotMaze.loadFromFlash(this.trueMaze.getSignature())) {
                this.refreshFastestPathPreview();
                this.selectedMode = MODE.FAST_RUN;
                this.updateModeLeds();
                this.renderOledMenu();
                this.updateUIControls();
                this.logSerial('[FLASH] Peta valid dimuat dari Virtual Flash (Checksum OK).', 'success');
            } else {
                this.logSerial('[FLASH] Tidak ada peta valid di Virtual Flash untuk ukuran grid ini.', 'warn');
            }
        });

        // Canvas hover & click for interactive wall editing
        const canvas = $('arena-canvas');
        canvas.addEventListener('mousemove', (e) => {
            if (!this.options.editMode) {
                this.arena.hoverEdge = null;
                return;
            }
            this.arena.hoverEdge = this.arena.hitTestWallEdge(e.clientX, e.clientY, this.trueMaze);
        });
        canvas.addEventListener('mouseleave', () => {
            this.arena.hoverEdge = null;
        });
        canvas.addEventListener('click', (e) => {
            if (!this.options.editMode) return;
            const edge = this.arena.hitTestWallEdge(e.clientX, e.clientY, this.trueMaze);
            if (!edge) return;
            this.trueMaze.toggleWall(edge.x, edge.y, edge.dir);
            this.buzzer.playClick();
            this.sensors.flushFilter(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg);
            this.logSerial(`Edit dinding (${edge.x},${edge.y}) arah ${DIR_NAMES[edge.dir]} -> ${this.trueMaze.hasWall(edge.x, edge.y, edge.dir) ? 'PASANG' : 'HAPUS'}`, 'muted');
        });

        // Serial CLI input
        $('serial-form').addEventListener('submit', (e) => {
            e.preventDefault();
            const inp = $('serial-input');
            const cmd = inp.value.trim();
            if (!cmd) return;
            inp.value = '';
            this.handleSerialCommand(cmd);
        });

        $('btn-serial-clear').addEventListener('click', () => {
            $('serial-output').innerHTML = '';
        });

        // Keyboard shortcuts: WASD/Arrows in Diagnostics mode, Space = Pause, 1-5 = quick mode
        window.addEventListener('keydown', (e) => {
            if (document.activeElement && document.activeElement.tagName === 'INPUT') return;
            this.keysDown.add(e.key.toLowerCase());
            if (e.code === 'Space') {
                e.preventDefault();
                $('btn-pause').click();
            } else if (e.key === 'Escape') {
                this.pressSW3();
            }
        });
        window.addEventListener('keyup', (e) => {
            this.keysDown.delete(e.key.toLowerCase());
        });
    }

    // ==========================================================================
    // GRID & PRESET MANAGEMENT
    // ==========================================================================
    changeGridSize(key) {
        if (!GRID_PRESETS[key]) return;
        this.stopRun(false);
        this.gridKey = key;
        const spec = GRID_PRESETS[key];
        this.trueMaze.configure(spec);
        this.robotMaze.configure(spec);

        // Pick sensible default preset for the new size
        const presetSel = document.getElementById('sel-preset');
        if (key === '6x6') {
            this.presetId = 'default_6x6';
        } else {
            this.presetId = 'competition';
        }
        presetSel.value = this.presetId;
        this.trueMaze.loadPreset(this.presetId);

        if (this.robotMaze.loadFromFlash(this.trueMaze.getSignature())) {
            this.selectedMode = MODE.FAST_RUN;
            this.refreshFastestPathPreview();
        } else {
            this.selectedMode = MODE.SCAN_MAZE;
            this.clearFastPathPreview();
        }

        this.resetRobotToStart(true);
        this.updateModeLeds();
        this.renderOledMenu();
        this.renderFastPathPills();
        this.updateUIControls();
        this.logSerial(`Ukuran arena diubah ke ${spec.label}.`, 'accent');
    }

    loadArenaPreset(presetId) {
        this.stopRun(false);
        this.trueMaze.loadPreset(presetId);
        this.robotMaze.resetWalls();
        this.clearFastPathPreview();
        this.resetRobotToStart(true);
        this.selectedMode = MODE.SCAN_MAZE;
        this.updateModeLeds();
        this.renderOledMenu();
        this.renderFastPathPills();
        this.updateUIControls();
        this.logSerial(`Preset arena "${presetId}" dimuat. Jalankan Mode 3 untuk memetakan.`, 'accent');
    }

    resetRobotToStart(clearTrails = false) {
        this.robotMaze.resetPosition();
        this.robot.xMm = ROBOT_SPEC.cellSizeMm * 0.5;
        this.robot.yMm = ROBOT_SPEC.cellSizeMm * 0.5;
        this.robot.headingDeg = 0;
        this.robot.yawDeg = 0;
        this.robot.distMm = 0;
        this.robot.pwmL = 0;
        this.robot.pwmR = 0;
        this.robot.velMmPerSec = 0;
        this.motionQueue = [];
        this.activeMotion = null;
        this.fastStepIndex = -1;
        this.atCellBoundary = false;
        if (clearTrails) {
            this.trails.scan = [];
            this.trails.explore = [];
            this.trails.returnTrip = [];
            this.trails.fastRun = [];
        }
        this.sensors.flushFilter(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg);
    }

    // ==========================================================================
    // HARDWARE BUTTONS SW1 - SW4 (MIRRORS src/main.cpp)
    // ==========================================================================
    pressSW1() {
        if (this.running) return;
        this.buzzer.playClick();
        this.selectedMode++;
        if (this.selectedMode > 5) this.selectedMode = 1;
        this.updateModeLeds();
        this.renderOledMenu();
        this.updateUIControls();
        this.logSerial(`[SW1] Pilih Mode ${this.selectedMode}`, 'muted');
    }

    pressSW2() {
        if (this.running) return;
        this.buzzer.playClick();
        if (this.selectedMode === MODE.FAST_RUN) {
            this.fastRunTier++;
            if (this.fastRunTier > SPEED_TIER.INSANE) this.fastRunTier = SPEED_TIER.SAFE;
            const tierInfo = SPEEDS.tiers[this.fastRunTier];
            this.logSerial(`[SW2] Fast Run Speed Tier -> TIER ${this.fastRunTier} (${tierInfo.name} ${tierInfo.sprint} PWM)`, 'accent');
            this.renderOledMenu();
            this.updateUIControls();
        } else {
            // Quick ambient sensor threshold calibration
            const res = this.sensors.calibrateThresholds(
                this.trueMaze,
                this.robot.xMm,
                this.robot.yMm,
                this.robot.headingDeg
            );
            this.logSerial(`[SW2] Kalibrasi Cepat IR -> Front: ${res.frontThreshold} ADC | Side: ${res.sideThreshold} ADC`, 'success');
            this.updateUIControls();
        }
    }

    pressSW3() {
        // EMERGENCY BRAKE
        if (this.running) {
            this.abortRunWithAlert('EMERGENCY BRAKE (SW3) ditekan!');
        } else {
            this.buzzer.playAlert();
            this.logSerial('[SW3] Emergency Brake aktif (robot sudah berhenti).', 'warn');
        }
    }

    pressSW4() {
        this.buzzer.playClick();
        if (this.running) {
            this.stopRun(true);
            this.logSerial('[SW4] Mode dihentikan oleh pengguna.', 'warn');
            return;
        }
        this.startSelectedMode();
    }

    updateModeLeds() {
        if (this.selectedMode === MODE.SCAN_MAZE) {
            this.leds.led1 = true;
            this.leds.led2 = true;
        } else if (this.selectedMode === MODE.FAST_RUN) {
            this.leds.led1 = false;
            this.leds.led2 = false;
        } else {
            this.leds.led1 = (this.selectedMode & 1) !== 0;
            this.leds.led2 = (this.selectedMode & 2) !== 0;
        }
        this.leds.board = false;
    }

    renderOledMenu() {
        if (this.oled.viewOverride !== 'auto') {
            this.refreshOledOverride(true);
            return;
        }
        this.oled.showMenu(
            this.selectedMode,
            this.running,
            this.battery.voltage,
            this.battery.getPercentage(),
            this.fastRunTier
        );
    }

    setOledTheme(themeKey) {
        this.oled.setTheme(themeKey);
        document.querySelectorAll('[data-oled-theme]').forEach((b) => {
            b.classList.toggle('is-active', b.dataset.oledTheme === this.oled.themeKey);
        });
    }

    setOledView(viewKey) {
        if (!['auto', 'map', 'diag'].includes(viewKey)) return;
        this.oled.setViewOverride(viewKey);
        document.querySelectorAll('[data-oled-view]').forEach((b) => {
            b.classList.toggle('is-active', b.dataset.oledView === viewKey);
        });
        if (viewKey === 'auto') {
            if (!this.running) {
                this.renderOledMenu();
            } else if (this.phase === 'SCAN' || this.phase === 'EXPLORE' || this.phase === 'RETURN') {
                this.oled.showMazeStatus(
                    this.robotMaze.posX,
                    this.robotMaze.posY,
                    this.robotMaze.currentHeading,
                    'RUNNING',
                    this.robotMaze.currentTarget,
                    false,
                    this.robotMaze.getVisitedCount(),
                    this.robotMaze.width * this.robotMaze.height
                );
            }
        } else {
            this.refreshOledOverride(true);
        }
    }

    setOledPower(isOn) {
        this.oled.setConnected(isOn);
        const btn = document.getElementById('btn-oled-power');
        const cap = document.getElementById('oled-i2c-caption');
        const dot = document.getElementById('oled-hud-dot');
        if (btn) {
            btn.classList.toggle('is-on', isOn);
            btn.textContent = isOn ? 'I2C ON' : 'I2C OFF';
        }
        if (cap) {
            cap.textContent = isOn
                ? '0.96" SSD1306 · 128×64 · I2C1 0x3C [OK]'
                : '0.96" SSD1306 · 128×64 · I2C1 0x3C [NO ACK]';
        }
        if (dot) dot.classList.toggle('on', isOn);
        this.logSerial(
            isOn ? '[OLED] SSD1306 0x3C terhubung (I2C ACK OK).' : '[OLED] SSD1306 0x3C terputus (simulasi hot-unplug).',
            isOn ? 'success' : 'warn'
        );
    }

    refreshOledOverride(force = false, nowTs = performance.now()) {
        if (this.oled.viewOverride === 'auto') return;
        if (!force && nowTs - this.lastOledLiveTs < 66) return; // ~15 FPS live OLED refresh
        this.lastOledLiveTs = nowTs;

        if (this.oled.viewOverride === 'map') {
            const lapMs = this.running
                ? this.simTimeMs - this.lapStartSimMs
                : (this.lastLapResult ? this.lastLapResult.lapMs : 0);
            const labelMap = {
                IDLE: `MODE ${this.selectedMode}`,
                DIAG: 'DIAG MAP',
                WALL: 'WALL FLW',
                SCAN: 'SCAN GOAL',
                EXPLORE: 'EXPLORE',
                RETURN: 'TO START',
                FAST: 'FAST RUN',
                CAL: 'CALIB',
                MOTOR_TEST: 'MOTOR TST',
            };
            this.oled.showLiveMiniMap(
                this.robotMaze,
                labelMap[this.phase] || 'LIVE MAP',
                lapMs,
                this.battery.voltage
            );
        } else if (this.oled.viewOverride === 'diag') {
            this.oled.showDiagnostics(
                this.sensors.filtered,
                this.sensors.hasWallLeft(),
                this.sensors.hasWallFront(),
                this.sensors.hasWallRight(),
                this.robot.yawDeg,
                this.robot.distMm,
                this.battery.voltage
            );
        }
    }

    // ==========================================================================
    // MODE STARTUP & STOP (MIRRORS startSelectedMode() in src/main.cpp)
    // ==========================================================================
    startSelectedMode() {
        const isMotorMode =
            this.selectedMode === MODE.WALL_FOLLOWER ||
            this.selectedMode === MODE.SCAN_MAZE ||
            this.selectedMode === MODE.FAST_RUN;

        if (isMotorMode && this.battery.isCritical()) {
            this.buzzer.playAlert();
            this.logSerial(
                `[CRITICAL] Baterai terlalu rendah (${this.battery.voltage.toFixed(2)}V < ${THRESHOLDS.batteryCriticalV.toFixed(2)}V)! Motor diblokir.`,
                'error'
            );
            return;
        }

        if (this.selectedMode === MODE.FAST_RUN && !this.robotMaze.mazeMapped) {
            this.buzzer.playAlert();
            this.logSerial('[PERINGATAN] Peta belum tersimpan! Jalankan MODE 3 (Scan Maze) dulu.', 'warn');
            return;
        }

        this.paused = false;
        const pauseBtn = document.getElementById('btn-pause');
        pauseBtn.textContent = 'Pause';
        pauseBtn.classList.remove('is-active');

        this.running = true;
        this.returningFromFastRun = false;
        this.motionQueue = [];
        this.activeMotion = null;
        this.lapStartSimMs = this.simTimeMs;

        if (this.selectedMode === MODE.DIAGNOSTICS) {
            this.phase = 'DIAG';
            this.logSerial('>>> MODE 1: DIAGNOSTICS AKTIF (Gunakan W/A/S/D atau Panah untuk uji gerak) <<<', 'accent');
        } else if (this.selectedMode === MODE.WALL_FOLLOWER) {
            this.phase = 'WALL';
            this.resetRobotToStart(false);
            this.trails.scan = [{ x: this.robot.xMm, y: this.robot.yMm }];
            this.logSerial('>>> MODE 2: WALL FOLLOWER (Aturan Tangan Kiri) <<<', 'accent');
        } else if (this.selectedMode === MODE.SCAN_MAZE) {
            this.phase = 'SCAN';
            this.robotMaze.resetWalls();
            this.resetRobotToStart(true);
            this.robotMaze.setTarget(TARGET.GOAL);
            this.trails.scan = [{ x: this.robot.xMm, y: this.robot.yMm }];
            this.clearFastPathPreview();
            this.renderFastPathPills();
            this.logSerial('>>> MODE 3: SCAN MAZE (State-Space Turn-Aware Floodfill -> GOAL) <<<', 'accent');
        } else if (this.selectedMode === MODE.FAST_RUN) {
            this.startFastRun();
        } else if (this.selectedMode === MODE.CALIBRATE) {
            this.startCalibration();
        }

        this.updateUIControls();
    }

    stopRun(playTone = false) {
        this.running = false;
        this.returningFromFastRun = false;
        this.phase = 'IDLE';
        this.motionQueue = [];
        this.activeMotion = null;
        this.robot.pwmL = 0;
        this.robot.pwmR = 0;
        this.robot.velMmPerSec = 0;
        this.updateModeLeds();
        this.renderOledMenu();
        this.updateUIControls();
        if (playTone) this.buzzer.playClick();
    }

    abortRunWithAlert(reason = 'Run dibatalkan!') {
        this.stopRun(false);
        this.buzzer.playAlert();
        this.logSerial(`[ABORT] ${reason}`, 'error');
    }

    // ==========================================================================
    // MODE 5: CALIBRATION
    // ==========================================================================
    startCalibration() {
        this.phase = 'CAL';
        this.logSerial('>>> MODE 5: IN-SITU IR & GYRO Z CALIBRATION <<<', 'accent');
        this.oled.showCalibration('1/2 IR Ambient...', false);
        this.motionQueue.push({
            type: 'WAIT',
            durationSec: 0.7,
            onDone: () => {
                const res = this.sensors.calibrateThresholds(
                    this.trueMaze,
                    this.robot.xMm,
                    this.robot.yMm,
                    this.robot.headingDeg
                );
                this.logSerial(`IR Thresholds -> Front: ${res.frontThreshold} ADC | Side: ${res.sideThreshold} ADC`, 'success');
                this.oled.showCalibration('2/2 Gyro Z Zero...', false);
            },
        });
        this.motionQueue.push({
            type: 'WAIT',
            durationSec: 0.7,
            onDone: () => {
                this.robot.yawDeg = 0;
                this.oled.showCalibration('Calib Complete!', true);
                this.buzzer.playGoal();
                this.logSerial('Kalibrasi IMU Gyro Z selesai (Zero-bias dikunci).', 'success');
            },
        });
        this.motionQueue.push({
            type: 'WAIT',
            durationSec: 0.6,
            onDone: () => {
                this.stopRun(false);
            },
        });
    }

    // ==========================================================================
    // MODE 4: FAST RUN (SLALOM MENGULAR 45°/90°/180° ATAU ORTOGONAL KLASIK)
    // ==========================================================================
    clearFastPathPreview() {
        this.fastPath = [];
        this.fastPathCells = [];
        this.fastPathPoints = [];
        this.fastStepIndex = -1;
    }

    refreshFastestPathPreview() {
        if (!this.robotMaze.mazeMapped) {
            this.clearFastPathPreview();
            this.renderFastPathPills();
            return;
        }
        if (this.options.slalomMode) {
            const { steps, cells, previewPoints } = this.robotMaze.generateSlalomPath(512);
            this.fastPath = steps;
            this.fastPathCells = cells;
            this.fastPathPoints = previewPoints;
        } else {
            const { steps, cells } = this.robotMaze.generateFastestPath(512);
            this.fastPath = steps;
            this.fastPathCells = cells;
            this.fastPathPoints = [];
        }
        this.renderFastPathPills();
    }

    startFastRun() {
        this.resetRobotToStart(false);
        this.trails.fastRun = [{ x: this.robot.xMm, y: this.robot.yMm }];
        this.robotMaze.setTarget(TARGET.GOAL);

        const useSlalom = this.options.slalomMode;
        const plan = useSlalom
            ? this.robotMaze.generateSlalomPath(512)
            : this.robotMaze.generateFastestPath(512);
        const { steps, cells } = plan;
        if (steps.length === 0) {
            this.abortRunWithAlert('Jalur valid menuju Goal tidak ditemukan pada peta saat ini!');
            return;
        }

        this.fastPath = steps;
        this.fastPathCells = cells;
        this.fastPathPoints = plan.previewPoints || [];
        this.fastStepIndex = -1;
        this.phase = 'FAST';
        this.lapStartSimMs = this.simTimeMs;

        const tierInfo = SPEEDS.tiers[this.fastRunTier];
        this.logSerial(
            `>>> MODE 4: FAST RUN [${useSlalom ? 'SLALOM MENGULAR' : 'ORTOGONAL'} · TIER ${this.fastRunTier}: ${tierInfo.name} ${tierInfo.sprint} PWM] <<<`,
            'success'
        );
        this.logSerial(`Total Perintah Jalur Tercepat: ${steps.length} langkah`, 'accent');

        const finishTask = (idx) => ({
            type: 'WAIT',
            durationSec: 0.12,
            onStart: () => {
                this.fastStepIndex = idx;
                if (this.oled.viewOverride === 'auto') this.oled.showFastRunStep(idx, steps.length, PATH_CMD.FINISH, 0);
                this.renderFastPathPills();
            },
            onDone: () => {
                const lapMs = Math.round(this.simTimeMs - this.lapStartSimMs);
                this.lastLapResult = { lapMs, tier: this.fastRunTier, isGoal: true };
                this.buzzer.playVictory();
                if (this.oled.viewOverride === 'auto') this.oled.showLapResult(lapMs, this.fastRunTier, true, this.robotMaze);
                this.logSerial(`>>> FAST RUN FINISH! Waktu Tempuh: ${(lapMs / 1000).toFixed(3)} detik [TIER ${this.fastRunTier}] <<<`, 'success');
                this.logSerial(`Kembali ke START (0,0) dengan kecepatan standar (${SPEEDS.returnForward} PWM)...`, 'accent');

                // Sinkronkan pose eksak di pusat sel Goal yang dicapai sebelum kembali ke Start
                const L = ROBOT_SPEC.cellSizeMm;
                const H = L * 0.5;
                const gx = Math.max(0, Math.min(this.robotMaze.width - 1, Math.floor(this.robot.xMm / L)));
                const gy = Math.max(0, Math.min(this.robotMaze.height - 1, Math.floor(this.robot.yMm / L)));
                const normDeg = ((Math.round(this.robot.headingDeg / 90) * 90) % 360 + 360) % 360;
                const cardinalDir = Math.round(normDeg / 90) & 3;
                this.robot.xMm = gx * L + H;
                this.robot.yMm = gy * L + H;
                this.robot.headingDeg = normDeg;
                this.robot.pwmL = 0;
                this.robot.pwmR = 0;
                this.robotMaze.setPosition(gx, gy, cardinalDir);

                // Jeda singkat menampilkan hasil Lap Time di OLED, lalu langsung meluncur pulang ke Start
                this.motionQueue.push({
                    type: 'WAIT',
                    durationSec: 0.55,
                    onDone: () => {
                        this.returningFromFastRun = true;
                        this.atCellBoundary = false;
                        this.robotMaze.setTarget(TARGET.START);
                        this.phase = 'RETURN';
                        this.trails.returnTrip = [{ x: this.robot.xMm, y: this.robot.yMm }];
                        this.lapStartSimMs = this.simTimeMs;
                        this.updateUIControls();
                    },
                });
            },
        });

        if (useSlalom) {
            steps.forEach((step, idx) => {
                const isLastMove = idx + 1 < steps.length && steps[idx + 1].cmd === PATH_CMD.FINISH;
                if (step.cmd === PATH_CMD.SPRINT) {
                    this.motionQueue.push({
                        type: 'MOVE_MM',
                        distanceMm: step.distanceMm,
                        mmPerSec: tierInfo.mmPerSec,
                        pwm: tierInfo.sprint,
                        trailKey: 'fastRun',
                        rampUp: idx === 0,
                        brakeAtEnd: isLastMove,
                        syncPoseCell: true,
                        onStart: () => {
                            this.fastStepIndex = idx;
                            if (this.oled.viewOverride === 'auto') this.oled.showFastRunStep(idx, steps.length, step.cmd, step.cellCount);
                            this.renderFastPathPills();
                            this.logSerial(`  [${idx + 1}/${steps.length}] SPRINT ${Math.round(step.distanceMm)} mm`);
                        },
                    });
                } else if (step.cmd === PATH_CMD.DIAG_SPRINT) {
                    this.motionQueue.push({
                        type: 'MOVE_MM',
                        distanceMm: step.distanceMm,
                        mmPerSec: tierInfo.diagMmPerSec,
                        pwm: tierInfo.sprint,
                        trailKey: 'fastRun',
                        rampUp: false,
                        brakeAtEnd: false,
                        syncPoseCell: true,
                        onStart: () => {
                            this.fastStepIndex = idx;
                            if (this.oled.viewOverride === 'auto') this.oled.showFastRunStep(idx, steps.length, step.cmd, step.cellCount);
                            this.renderFastPathPills();
                            this.logSerial(`  [${idx + 1}/${steps.length}] DIAG SLALOM ${step.cellCount}× (${Math.round(step.distanceMm)} mm @ 45°)`);
                        },
                    });
                } else if (step.pivotOnly) {
                    this.motionQueue.push({
                        type: 'TURN',
                        deltaDeg: step.deltaDeg,
                        degPerSec: tierInfo.degPerSec,
                        pwm: tierInfo.turn,
                        onStart: () => {
                            this.fastStepIndex = idx;
                            if (this.oled.viewOverride === 'auto') this.oled.showFastRunStep(idx, steps.length, step.cmd, 1);
                            this.renderFastPathPills();
                        },
                    });
                } else if (
                    step.cmd === PATH_CMD.CURVE_LEFT ||
                    step.cmd === PATH_CMD.CURVE_RIGHT ||
                    step.cmd === PATH_CMD.UTURN_LEFT ||
                    step.cmd === PATH_CMD.UTURN_RIGHT ||
                    step.cmd === PATH_CMD.DIAG_ENTER_LEFT ||
                    step.cmd === PATH_CMD.DIAG_ENTER_RIGHT ||
                    step.cmd === PATH_CMD.DIAG_EXIT_LEFT ||
                    step.cmd === PATH_CMD.DIAG_EXIT_RIGHT
                ) {
                    const isDiagArc = Math.abs(step.deltaDeg) === 45;
                    const arcSpeed = isDiagArc ? Math.round((tierInfo.curveMmPerSec + tierInfo.diagMmPerSec) * 0.5) : tierInfo.curveMmPerSec;
                    this.motionQueue.push({
                        type: 'ARC',
                        radiusMm: step.radiusMm,
                        deltaDeg: step.deltaDeg,
                        mmPerSec: arcSpeed,
                        pwm: tierInfo.turn,
                        trailKey: 'fastRun',
                        syncPoseCell: true,
                        onStart: () => {
                            this.fastStepIndex = idx;
                            if (this.oled.viewOverride === 'auto') this.oled.showFastRunStep(idx, steps.length, step.cmd, step.cellCount);
                            this.renderFastPathPills();
                            const tag = isDiagArc
                                ? `SLALOM 45° ${step.deltaDeg < 0 ? 'KIRI' : 'KANAN'}`
                                : (Math.abs(step.deltaDeg) === 180
                                    ? `U-TURN 180° ${step.deltaDeg < 0 ? 'KIRI' : 'KANAN'}`
                                    : `SLALOM 90° ${step.deltaDeg < 0 ? 'KIRI' : 'KANAN'}`);
                            this.logSerial(`  [${idx + 1}/${steps.length}] ${tag} (R=${step.radiusMm}mm)`);
                        },
                    });
                } else if (step.cmd === PATH_CMD.FINISH) {
                    this.motionQueue.push(finishTask(idx));
                }
            });
        } else {
            steps.forEach((step, idx) => {
                if (step.cmd === PATH_CMD.SPRINT) {
                    this.motionQueue.push({
                        type: 'MOVE',
                        cells: step.cellCount,
                        mmPerSec: tierInfo.mmPerSec,
                        pwm: tierInfo.sprint,
                        trailKey: 'fastRun',
                        onStart: () => {
                            this.fastStepIndex = idx;
                            if (this.oled.viewOverride === 'auto') this.oled.showFastRunStep(idx, steps.length, step.cmd, step.cellCount);
                            this.renderFastPathPills();
                            this.logSerial(`  [${idx + 1}/${steps.length}] SPRINT ${step.cellCount} sel (${step.cellCount * 180} mm)`);
                        },
                        onCellEnter: () => {
                            this.robotMaze.applyAction(ACTION.FORWARD);
                        },
                    });
                } else if (step.cmd === PATH_CMD.CURVE_LEFT || step.cmd === PATH_CMD.CURVE_RIGHT) {
                    const isLeft = step.cmd === PATH_CMD.CURVE_LEFT;
                    this.motionQueue.push({
                        type: 'TURN',
                        deltaDeg: isLeft ? -90 : 90,
                        degPerSec: tierInfo.degPerSec,
                        pwm: tierInfo.turn,
                        onStart: () => {
                            this.fastStepIndex = idx;
                            if (this.oled.viewOverride === 'auto') this.oled.showFastRunStep(idx, steps.length, step.cmd, 1);
                            this.renderFastPathPills();
                            this.logSerial(`  [${idx + 1}/${steps.length}] PIVOT ${isLeft ? 'KIRI' : 'KANAN'} 90°`);
                        },
                        onDone: () => {
                            this.robotMaze.applyAction(isLeft ? ACTION.TURN_LEFT : ACTION.TURN_RIGHT);
                        },
                    });
                } else if (step.cmd === PATH_CMD.PIVOT_180) {
                    this.motionQueue.push({
                        type: 'TURN',
                        deltaDeg: 180,
                        degPerSec: tierInfo.degPerSec,
                        pwm: tierInfo.turn,
                        onStart: () => {
                            this.fastStepIndex = idx;
                            if (this.oled.viewOverride === 'auto') this.oled.showFastRunStep(idx, steps.length, step.cmd, 1);
                            this.renderFastPathPills();
                            this.logSerial(`  [${idx + 1}/${steps.length}] PIVOT 180°`);
                        },
                        onDone: () => {
                            this.robotMaze.applyAction(ACTION.TURN_AROUND);
                        },
                    });
                } else if (step.cmd === PATH_CMD.FINISH) {
                    this.motionQueue.push(finishTask(idx));
                }
            });
        }

        this.renderFastPathPills();
    }

    // ==========================================================================
    // AUTONOMOUS STEP DECIDERS (SMOOTH CONTINUOUS SLALOM & CLASSIC FALLBACK)
    // ==========================================================================
    decideNextWallFollowerStep() {
        if (this.options.slalomMode) {
            this.decideNextWallFollowerSmooth();
            return;
        }
        this.sensors.flushFilter(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg);
        const front = this.sensors.hasWallFront();
        const left = this.sensors.hasWallLeft();
        const right = this.sensors.hasWallRight();

        this.leds.led1 = left;
        this.leds.led2 = right;
        this.leds.board = front;

        let actLabel = 'MOVE FWD';
        if (front) {
            if (!left) {
                actLabel = 'TURN LEFT';
                this.queueTurn(-90, SPEEDS.scanDegPerSec, SPEEDS.scanTurn, ACTION.TURN_LEFT);
            } else if (!right) {
                actLabel = 'TURN RIGHT';
                this.queueTurn(90, SPEEDS.scanDegPerSec, SPEEDS.scanTurn, ACTION.TURN_RIGHT);
            } else {
                actLabel = 'TURN 180';
                this.queueTurn(180, SPEEDS.scanDegPerSec, SPEEDS.scanTurn, ACTION.TURN_AROUND);
            }
        } else {
            this.queueMoveOneCell(SPEEDS.scanMmPerSec, SPEEDS.scanForward, 'scan');
        }
        if (this.oled.viewOverride === 'auto') {
            this.oled.showWallFollower(left, front, right, actLabel, this.robot.yawDeg, this.robot.distMm);
        }
    }

    decideNextWallFollowerSmooth() {
        const H = ROBOT_SPEC.cellSizeMm * 0.5;
        const R = ROBOT_SPEC.scanSlalomRadiusMm;
        const fwdMmS = SPEEDS.scanMmPerSec;
        const slalomMmS = SPEEDS.scanSlalomMmPerSec;

        if (!this.atCellBoundary) {
            this.sensors.flushFilter(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg);
            const front = this.sensors.hasWallFront();
            const left = this.sensors.hasWallLeft();
            const right = this.sensors.hasWallRight();
            this.leds.led1 = left;
            this.leds.led2 = right;
            this.leds.board = front;

            if (!front) {
                this.motionQueue.push({
                    type: 'MOVE_MM',
                    distanceMm: H,
                    mmPerSec: fwdMmS,
                    pwm: SPEEDS.scanForward,
                    trailKey: 'scan',
                    rampUp: true,
                    brakeAtEnd: false,
                    onDone: () => {
                        this.robotMaze.applyAction(ACTION.FORWARD);
                        this.atCellBoundary = true;
                    },
                });
            } else {
                const delta = !left ? -90 : (!right ? 90 : 180);
                const act = !left ? ACTION.TURN_LEFT : (!right ? ACTION.TURN_RIGHT : ACTION.TURN_AROUND);
                this.queueTurn(delta, SPEEDS.scanDegPerSec, SPEEDS.scanTurn, act);
            }
            return;
        }

        this.motionQueue.push({
            type: 'MOVE_MM',
            distanceMm: R,
            mmPerSec: fwdMmS,
            pwm: SPEEDS.scanForward,
            trailKey: 'scan',
            rampUp: false,
            brakeAtEnd: false,
            onDone: () => {
                this.sensors.flushFilter(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg);
                const front = this.sensors.hasWallFront();
                const left = this.sensors.hasWallLeft();
                const right = this.sensors.hasWallRight();
                this.leds.led1 = left;
                this.leds.led2 = right;
                this.leds.board = front;

                let actLabel = 'CRUISE FWD';
                if (!left) {
                    if (ROBOT_SPEC.enableScanSlalom) {
                        actLabel = 'SLALOM LEFT';
                        this.queueSmoothScanArc(-90, R, slalomMmS, fwdMmS, SPEEDS.scanTurn, SPEEDS.scanForward, 'scan', ACTION.TURN_LEFT);
                    } else {
                        actLabel = 'PIVOT LEFT';
                        this.queueSmoothPivotTurn(-90, R, fwdMmS, SPEEDS.scanDegPerSec, SPEEDS.scanForward, SPEEDS.scanTurn, 'scan', ACTION.TURN_LEFT);
                    }
                } else if (!front) {
                    actLabel = 'CRUISE FWD';
                    this.motionQueue.push({
                        type: 'MOVE_MM',
                        distanceMm: ROBOT_SPEC.cellSizeMm - R,
                        mmPerSec: fwdMmS,
                        pwm: SPEEDS.scanForward,
                        trailKey: 'scan',
                        rampUp: false,
                        brakeAtEnd: false,
                        onDone: () => {
                            this.robotMaze.applyAction(ACTION.FORWARD);
                            this.atCellBoundary = true;
                        },
                    });
                } else if (!right) {
                    if (ROBOT_SPEC.enableScanSlalom) {
                        actLabel = 'SLALOM RIGHT';
                        this.queueSmoothScanArc(90, R, slalomMmS, fwdMmS, SPEEDS.scanTurn, SPEEDS.scanForward, 'scan', ACTION.TURN_RIGHT);
                    } else {
                        actLabel = 'PIVOT RIGHT';
                        this.queueSmoothPivotTurn(90, R, fwdMmS, SPEEDS.scanDegPerSec, SPEEDS.scanForward, SPEEDS.scanTurn, 'scan', ACTION.TURN_RIGHT);
                    }
                } else {
                    actLabel = 'DEAD-END 180';
                    this.queueSmoothDeadEnd180(R, fwdMmS, SPEEDS.scanDegPerSec, SPEEDS.scanForward, SPEEDS.scanTurn, 'scan');
                }
                if (this.oled.viewOverride === 'auto') {
                    this.oled.showWallFollower(left, front, right, actLabel, this.robot.yawDeg, this.robot.distMm);
                }
            },
        });
    }

    queueSmoothScanArc(deltaDeg, radiusMm, arcMmPerSec, exitMmPerSec, turnPwm, fwdPwm, trailKey, turnAction) {
        this.motionQueue.push({
            type: 'ARC',
            radiusMm,
            deltaDeg,
            mmPerSec: arcMmPerSec,
            pwm: turnPwm,
            trailKey,
            onDone: () => {
                this.robotMaze.applyAction(turnAction);
            },
        });
        this.motionQueue.push({
            type: 'MOVE_MM',
            distanceMm: radiusMm,
            mmPerSec: exitMmPerSec,
            pwm: fwdPwm,
            trailKey,
            rampUp: false,
            brakeAtEnd: false,
            onDone: () => {
                this.robotMaze.applyAction(ACTION.FORWARD);
                this.atCellBoundary = true;
            },
        });
    }

    queueSmoothPivotTurn(deltaDeg, leadMm, fwdMmS, turnDegS, fwdPwm, turnPwm, trailKey, turnAction) {
        const H = ROBOT_SPEC.cellSizeMm * 0.5;
        this.motionQueue.push({
            type: 'MOVE_MM',
            distanceMm: H - leadMm,
            mmPerSec: fwdMmS,
            pwm: fwdPwm,
            trailKey,
            rampUp: false,
            brakeAtEnd: true,
        });
        this.motionQueue.push({
            type: 'TURN',
            deltaDeg,
            degPerSec: turnDegS,
            pwm: turnPwm,
            onDone: () => {
                this.robotMaze.applyAction(turnAction);
                this.sensors.flushFilter(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg);
                if (this.sensors.hasWallFront()) {
                    this.robotMaze.setWall(this.robotMaze.posX, this.robotMaze.posY, this.robotMaze.currentHeading);
                    this.robotMaze.updateDistances();
                    this.atCellBoundary = false;
                } else {
                    this.motionQueue.push({
                        type: 'MOVE_MM',
                        distanceMm: H,
                        mmPerSec: fwdMmS,
                        pwm: fwdPwm,
                        trailKey,
                        rampUp: true,
                        brakeAtEnd: false,
                        onDone: () => {
                            this.robotMaze.applyAction(ACTION.FORWARD);
                            this.atCellBoundary = true;
                        },
                    });
                }
            },
        });
    }

    queueSmoothDeadEnd180(leadMm, fwdMmS, turnDegS, fwdPwm, turnPwm, trailKey) {
        const H = ROBOT_SPEC.cellSizeMm * 0.5;
        this.motionQueue.push({
            type: 'MOVE_MM',
            distanceMm: H - leadMm,
            mmPerSec: fwdMmS,
            pwm: fwdPwm,
            trailKey,
            rampUp: false,
            brakeAtEnd: true,
        });
        this.motionQueue.push({
            type: 'TURN',
            deltaDeg: 180,
            degPerSec: turnDegS,
            pwm: turnPwm,
            onDone: () => {
                this.robotMaze.applyAction(ACTION.TURN_AROUND);
                this.sensors.flushFilter(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg);
                if (this.sensors.hasWallFront()) {
                    this.robotMaze.setWall(this.robotMaze.posX, this.robotMaze.posY, this.robotMaze.currentHeading);
                    this.robotMaze.updateDistances();
                    this.atCellBoundary = false;
                } else {
                    this.motionQueue.push({
                        type: 'MOVE_MM',
                        distanceMm: H,
                        mmPerSec: fwdMmS,
                        pwm: fwdPwm,
                        trailKey,
                        rampUp: true,
                        brakeAtEnd: false,
                        onDone: () => {
                            this.robotMaze.applyAction(ACTION.FORWARD);
                            this.atCellBoundary = true;
                        },
                    });
                }
            },
        });
    }

    decideNextScanStep() {
        if (this.options.slalomMode) {
            this.decideNextScanStepSmooth();
            return;
        }
        this.decideNextScanStepDiscrete();
    }

    // ==========================================================================
    // CONTINUOUS SMOOTH SCAN / EXPLORE / RETURN (ZERO CELL-BY-CELL STOPPING!)
    // ==========================================================================
    decideNextScanStepSmooth() {
        const H = ROBOT_SPEC.cellSizeMm * 0.5;
        const R = ROBOT_SPEC.scanSlalomRadiusMm;
        const isReturn = this.robotMaze.currentTarget === TARGET.START;
        const isExplore = this.robotMaze.currentTarget === TARGET.EXPLORE;
        const fwdMmS = isReturn ? SPEEDS.returnMmPerSec : SPEEDS.scanMmPerSec;
        const turnDegS = isReturn ? SPEEDS.returnDegPerSec : SPEEDS.scanDegPerSec;
        const fwdPwm = isReturn ? SPEEDS.returnForward : SPEEDS.scanForward;
        const turnPwm = isReturn ? SPEEDS.returnTurn : SPEEDS.scanTurn;
        const trailKey = isReturn ? 'returnTrip' : (isExplore ? 'explore' : 'scan');

        if (!this.atCellBoundary) {
            this.sensors.flushFilter(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg);
            const front = this.sensors.hasWallFront();
            const left = this.sensors.hasWallLeft();
            const right = this.sensors.hasWallRight();
            this.leds.led1 = left;
            this.leds.led2 = right;
            this.leds.board = front;
            this.robotMaze.updateWalls(front, left, right);

            let next = this.robotMaze.getNextAction();
            next = this.robotMaze.applySensorRealityGuard(next, front, left, right, (m) => this.logSerial(m, 'warn'));

            if (next === ACTION.FORWARD) {
                this.motionQueue.push({
                    type: 'MOVE_MM',
                    distanceMm: H,
                    mmPerSec: fwdMmS,
                    pwm: fwdPwm,
                    trailKey,
                    rampUp: true,
                    brakeAtEnd: false,
                    onDone: () => {
                        this.robotMaze.applyAction(ACTION.FORWARD);
                        this.atCellBoundary = true;
                    },
                });
            } else if (next === ACTION.TURN_LEFT || next === ACTION.TURN_RIGHT || next === ACTION.TURN_AROUND) {
                const delta = next === ACTION.TURN_LEFT ? -90 : (next === ACTION.TURN_RIGHT ? 90 : 180);
                this.motionQueue.push({
                    type: 'TURN',
                    deltaDeg: delta,
                    degPerSec: turnDegS,
                    pwm: turnPwm,
                    onDone: () => {
                        this.robotMaze.applyAction(next);
                        this.sensors.flushFilter(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg);
                        if (this.sensors.hasWallFront()) {
                            this.robotMaze.setWall(this.robotMaze.posX, this.robotMaze.posY, this.robotMaze.currentHeading);
                            this.robotMaze.updateDistances();
                        } else {
                            this.motionQueue.push({
                                type: 'MOVE_MM',
                                distanceMm: H,
                                mmPerSec: fwdMmS,
                                pwm: fwdPwm,
                                trailKey,
                                rampUp: true,
                                brakeAtEnd: false,
                                onDone: () => {
                                    this.robotMaze.applyAction(ACTION.FORWARD);
                                    this.atCellBoundary = true;
                                },
                            });
                        }
                    },
                });
            } else {
                this.abortRunWithAlert('Target terisolasi / tidak dapat dijangkau!');
            }
            return;
        }

        // Masuk sel dari tepi B_in: meluncur 45mm tanpa berhenti -> scan IR on-the-fly -> langsung slalom keluar!
        this.motionQueue.push({
            type: 'MOVE_MM',
            distanceMm: R,
            mmPerSec: fwdMmS,
            pwm: fwdPwm,
            trailKey,
            rampUp: false,
            brakeAtEnd: false,
            onDone: () => {
                this.sensors.flushFilter(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg);
                const front = this.sensors.hasWallFront();
                const left = this.sensors.hasWallLeft();
                const right = this.sensors.hasWallRight();

                this.leds.led1 = left;
                this.leds.led2 = right;
                this.leds.board = front;

                this.robotMaze.updateWalls(front, left, right);

                // FASE 1 -> FASE 2 (atau langsung FASE 3) tanpa berhenti!
                if (this.robotMaze.currentTarget === TARGET.GOAL && this.robotMaze.isAtGoal()) {
                    const lapMs = Math.round(this.simTimeMs - this.lapStartSimMs);
                    const flashRes = this.robotMaze.saveToFlash(this.trueMaze.getSignature());
                    this.refreshFastestPathPreview();
                    this.buzzer.playGoal();
                    this.logSerial(`>>> FASE 1 GOAL TERCAPAI! Waktu: ${(lapMs / 1000).toFixed(3)}s | Flash CRC=0x${flashRes.checksum.toString(16).toUpperCase().padStart(8, '0')} <<<`, 'success');

                    this.robotMaze.setTarget(TARGET.EXPLORE);
                    if (this.robotMaze.isExplorationComplete()) {
                        this.logSerial('Seluruh sel sudah terpetakan 100%! Langsung FASE 3: Return-to-Start (0,0)...', 'accent');
                        this.robotMaze.setTarget(TARGET.START);
                        this.phase = 'RETURN';
                        this.trails.returnTrip = [{ x: this.robot.xMm, y: this.robot.yMm }];
                    } else {
                        this.logSerial('Beralih mulus ke FASE 2: Eksplorasi seluruh labirin (tanpa berhenti)...', 'accent');
                        this.phase = 'EXPLORE';
                        this.trails.explore = [{ x: this.robot.xMm, y: this.robot.yMm }];
                    }
                    this.lapStartSimMs = this.simTimeMs;
                    this.updateUIControls();
                }

                // FASE 2 -> FASE 3 tanpa berhenti!
                if (this.robotMaze.currentTarget === TARGET.EXPLORE && this.robotMaze.isExplorationComplete()) {
                    const exploreMs = Math.round(this.simTimeMs - this.lapStartSimMs);
                    const visitedN = this.robotMaze.getVisitedCount();
                    const totalN = this.robotMaze.width * this.robotMaze.height;
                    const flashRes = this.robotMaze.saveToFlash(this.trueMaze.getSignature());
                    this.refreshFastestPathPreview();
                    this.buzzer.playGoal();
                    this.logSerial(`>>> FASE 2 EKSPLORASI PENUH SELESAI! (${visitedN}/${totalN} sel | ${(exploreMs / 1000).toFixed(3)}s | CRC=0x${flashRes.checksum.toString(16).toUpperCase().padStart(8, '0')}) <<<`, 'success');
                    this.logSerial('Beralih mulus ke FASE 3: Kembali ke START (0,0)...', 'accent');

                    this.robotMaze.setTarget(TARGET.START);
                    this.phase = 'RETURN';
                    this.lapStartSimMs = this.simTimeMs;
                    this.trails.returnTrip = [{ x: this.robot.xMm, y: this.robot.yMm }];
                    this.updateUIControls();
                }

                // FASE 3 SELESAI: Tiba di START (0,0) -> deselerasi halus ke tengah sel (90,90)
                if (this.robotMaze.currentTarget === TARGET.START && this.robotMaze.isAtStart()) {
                    this.motionQueue.push({
                        type: 'MOVE_MM',
                        distanceMm: H - R,
                        mmPerSec: SPEEDS.returnMmPerSec,
                        pwm: SPEEDS.returnForward,
                        trailKey: 'returnTrip',
                        rampUp: false,
                        brakeAtEnd: true,
                        onDone: () => {
                            this.atCellBoundary = false;
                            const h = this.robotMaze.currentHeading;
                            let orientDelta = 0;
                            if (h === DIR.SOUTH) orientDelta = 180;
                            else if (h === DIR.WEST) orientDelta = 90;
                            else if (h === DIR.EAST) orientDelta = -90;

                            if (orientDelta !== 0) {
                                this.motionQueue.push({
                                    type: 'TURN',
                                    deltaDeg: orientDelta,
                                    degPerSec: SPEEDS.returnDegPerSec,
                                    pwm: SPEEDS.returnTurn,
                                    onDone: () => {
                                        this.robotMaze.setPosition(0, 0, DIR.NORTH);
                                    },
                                });
                            }
                            this.motionQueue.push({
                                type: 'WAIT',
                                durationSec: 0.15,
                                onDone: () => {
                                    this.robotMaze.setPosition(0, 0, DIR.NORTH);
                                    this.robot.xMm = H;
                                    this.robot.yMm = H;
                                    this.robot.headingDeg = 0;
                                    const lapMs = Math.round(this.simTimeMs - this.lapStartSimMs);
                                    const fromFast = this.returningFromFastRun;
                                    this.returningFromFastRun = false;
                                    const flashRes = this.robotMaze.saveToFlash(this.trueMaze.getSignature());
                                    this.robotMaze.setTarget(TARGET.GOAL);
                                    this.refreshFastestPathPreview();
                                    this.buzzer.playVictory();
                                    if (fromFast) {
                                        if (this.oled.viewOverride === 'auto' && this.lastLapResult) {
                                            this.oled.showLapResult(this.lastLapResult.lapMs, this.fastRunTier, true, this.robotMaze);
                                        }
                                        this.logSerial(`>>> KEMBALI DI START (0,0) DENGAN AMAN! Waktu Pulang: ${(lapMs / 1000).toFixed(3)}s (${SPEEDS.returnForward} PWM) <<<`, 'success');
                                        this.logSerial('Orientasi menghadap UTARA. Siap untuk Fast Run berikutnya!', 'accent');
                                    } else {
                                        if (this.oled.viewOverride === 'auto') this.oled.showLapResult(lapMs, this.fastRunTier, false, this.robotMaze);
                                        this.logSerial(`>>> KEMBALI DI START (0,0)! Waktu Pulang: ${(lapMs / 1000).toFixed(3)}s <<<`, 'success');
                                        this.logSerial(`Peta 100% tersimpan di Virtual Flash (CRC=0x${flashRes.checksum.toString(16).toUpperCase().padStart(8, '0')}). Auto-pilih MODE 4 (FAST RUN SLALOM)!`, 'accent');
                                    }
                                    this.selectedMode = MODE.FAST_RUN;
                                    this.running = false;
                                    this.phase = 'IDLE';
                                    this.updateModeLeds();
                                    this.updateUIControls();
                                },
                            });
                        },
                    });
                    return;
                }

                const curReturn = this.robotMaze.currentTarget === TARGET.START;
                const curExplore = this.robotMaze.currentTarget === TARGET.EXPLORE;
                const curFwdMmS = curReturn ? SPEEDS.returnMmPerSec : SPEEDS.scanMmPerSec;
                const curSlalomMmS = curReturn ? SPEEDS.returnSlalomMmPerSec : SPEEDS.scanSlalomMmPerSec;
                const curTurnDegS = curReturn ? SPEEDS.returnDegPerSec : SPEEDS.scanDegPerSec;
                const curFwdPwm = curReturn ? SPEEDS.returnForward : SPEEDS.scanForward;
                const curTurnPwm = curReturn ? SPEEDS.returnTurn : SPEEDS.scanTurn;
                const curTrailKey = curReturn ? 'returnTrip' : (curExplore ? 'explore' : 'scan');
                const phaseTag = curReturn ? 'RETURN' : (curExplore ? 'EXPLORE' : 'SCAN');

                let next = this.robotMaze.getNextAction();
                next = this.robotMaze.applySensorRealityGuard(next, front, left, right, (m) => this.logSerial(m, 'warn'));

                if (this.oled.viewOverride === 'auto') {
                    this.oled.showMazeStatus(
                        this.robotMaze.posX,
                        this.robotMaze.posY,
                        this.robotMaze.currentHeading,
                        ACTION_LABELS[next],
                        this.robotMaze.currentTarget,
                        false,
                        this.robotMaze.getVisitedCount(),
                        this.robotMaze.width * this.robotMaze.height
                    );
                }

                this.logSerial(
                    `Pos (${this.robotMaze.posX},${this.robotMaze.posY}) ${DIR_NAMES[this.robotMaze.currentHeading]} [${phaseTag}] -> ${ACTION_LABELS[next]}`,
                    'muted'
                );

                if (next === ACTION.FORWARD) {
                    this.motionQueue.push({
                        type: 'MOVE_MM',
                        distanceMm: ROBOT_SPEC.cellSizeMm - R,
                        mmPerSec: curFwdMmS,
                        pwm: curFwdPwm,
                        trailKey: curTrailKey,
                        rampUp: false,
                        brakeAtEnd: false,
                        onDone: () => {
                            this.robotMaze.applyAction(ACTION.FORWARD);
                            this.atCellBoundary = true;
                        },
                    });
                } else if (next === ACTION.TURN_LEFT || next === ACTION.TURN_RIGHT) {
                    const delta = next === ACTION.TURN_LEFT ? -90 : 90;
                    if (ROBOT_SPEC.enableScanSlalom) {
                        this.queueSmoothScanArc(delta, R, curSlalomMmS, curFwdMmS, curTurnPwm, curFwdPwm, curTrailKey, next);
                    } else {
                        this.queueSmoothPivotTurn(delta, R, curFwdMmS, curTurnDegS, curFwdPwm, curTurnPwm, curTrailKey, next);
                    }
                } else if (next === ACTION.TURN_AROUND) {
                    this.queueSmoothDeadEnd180(R, curFwdMmS, curTurnDegS, curFwdPwm, curTurnPwm, curTrailKey);
                } else {
                    this.abortRunWithAlert('Target terisolasi / tidak dapat dijangkau!');
                }
            },
        });
    }

    decideNextScanStepDiscrete() {
        this.sensors.flushFilter(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg);
        const front = this.sensors.hasWallFront();
        const left = this.sensors.hasWallLeft();
        const right = this.sensors.hasWallRight();

        this.leds.led1 = left;
        this.leds.led2 = right;
        this.leds.board = front;

        if (this.robotMaze.currentTarget === TARGET.GOAL && this.robotMaze.isAtGoal()) {
            this.robotMaze.updateWalls(front, left, right);
            const lapMs = Math.round(this.simTimeMs - this.lapStartSimMs);
            const flashRes = this.robotMaze.saveToFlash(this.trueMaze.getSignature());
            this.refreshFastestPathPreview();
            this.buzzer.playGoal();
            if (this.oled.viewOverride === 'auto') this.oled.showLapResult(lapMs, this.fastRunTier, true, this.robotMaze);
            this.logSerial(`>>> FASE 1 GOAL TERCAPAI! Waktu: ${(lapMs / 1000).toFixed(3)}s | Flash CRC=0x${flashRes.checksum.toString(16).toUpperCase().padStart(8, '0')} <<<`, 'success');

            this.robotMaze.setTarget(TARGET.EXPLORE);
            if (this.robotMaze.isExplorationComplete()) {
                this.robotMaze.setTarget(TARGET.START);
                this.phase = 'RETURN';
                this.trails.returnTrip = [{ x: this.robot.xMm, y: this.robot.yMm }];
            } else {
                this.phase = 'EXPLORE';
                this.trails.explore = [{ x: this.robot.xMm, y: this.robot.yMm }];
            }
            this.lapStartSimMs = this.simTimeMs;
            this.updateUIControls();
            this.motionQueue.push({ type: 'WAIT', durationSec: 0.3 });
            return;
        }

        if (this.robotMaze.currentTarget === TARGET.START && this.robotMaze.isAtStart()) {
            const h = this.robotMaze.currentHeading;
            let orientDelta = 0;
            if (h === DIR.SOUTH) orientDelta = 180;
            else if (h === DIR.WEST) orientDelta = 90;
            else if (h === DIR.EAST) orientDelta = -90;

            if (orientDelta !== 0) {
                this.motionQueue.push({
                    type: 'TURN',
                    deltaDeg: orientDelta,
                    degPerSec: SPEEDS.returnDegPerSec,
                    pwm: SPEEDS.returnTurn,
                    onDone: () => {
                        this.robotMaze.setPosition(0, 0, DIR.NORTH);
                    },
                });
            }

            this.motionQueue.push({
                type: 'WAIT',
                durationSec: 0.2,
                onDone: () => {
                    this.robotMaze.setPosition(0, 0, DIR.NORTH);
                    const lapMs = Math.round(this.simTimeMs - this.lapStartSimMs);
                    const fromFast = this.returningFromFastRun;
                    this.returningFromFastRun = false;
                    const flashRes = this.robotMaze.saveToFlash(this.trueMaze.getSignature());
                    this.robotMaze.setTarget(TARGET.GOAL);
                    this.refreshFastestPathPreview();
                    this.buzzer.playVictory();
                    if (fromFast) {
                        if (this.oled.viewOverride === 'auto' && this.lastLapResult) {
                            this.oled.showLapResult(this.lastLapResult.lapMs, this.fastRunTier, true, this.robotMaze);
                        }
                        this.logSerial(`>>> KEMBALI DI START (0,0) DENGAN AMAN! Waktu Pulang: ${(lapMs / 1000).toFixed(3)}s (${SPEEDS.returnForward} PWM) <<<`, 'success');
                    } else {
                        if (this.oled.viewOverride === 'auto') this.oled.showLapResult(lapMs, this.fastRunTier, false, this.robotMaze);
                        this.logSerial(`>>> KEMBALI DI START (0,0)! Waktu Pulang: ${(lapMs / 1000).toFixed(3)}s | CRC=0x${flashRes.checksum.toString(16).toUpperCase().padStart(8, '0')} <<<`, 'success');
                    }
                    this.selectedMode = MODE.FAST_RUN;
                    this.running = false;
                    this.phase = 'IDLE';
                    this.updateModeLeds();
                    this.updateUIControls();
                },
            });
            return;
        }

        this.robotMaze.updateWalls(front, left, right);

        if (this.robotMaze.currentTarget === TARGET.EXPLORE && this.robotMaze.isExplorationComplete()) {
            const flashRes = this.robotMaze.saveToFlash(this.trueMaze.getSignature());
            this.refreshFastestPathPreview();
            this.buzzer.playGoal();
            this.logSerial(`>>> FASE 2 EKSPLORASI PENUH SELESAI! CRC=0x${flashRes.checksum.toString(16).toUpperCase().padStart(8, '0')} <<<`, 'success');
            this.robotMaze.setTarget(TARGET.START);
            this.phase = 'RETURN';
            this.lapStartSimMs = this.simTimeMs;
            this.trails.returnTrip = [{ x: this.robot.xMm, y: this.robot.yMm }];
            this.updateUIControls();
            this.motionQueue.push({ type: 'WAIT', durationSec: 0.3 });
            return;
        }

        let next = this.robotMaze.getNextAction();
        next = this.robotMaze.applySensorRealityGuard(next, front, left, right, (m) => this.logSerial(m, 'warn'));

        const isReturn = this.robotMaze.currentTarget === TARGET.START;
        const isExplore = this.robotMaze.currentTarget === TARGET.EXPLORE;
        const fwdMmS = isReturn ? SPEEDS.returnMmPerSec : SPEEDS.scanMmPerSec;
        const turnDegS = isReturn ? SPEEDS.returnDegPerSec : SPEEDS.scanDegPerSec;
        const fwdPwm = isReturn ? SPEEDS.returnForward : SPEEDS.scanForward;
        const turnPwm = isReturn ? SPEEDS.returnTurn : SPEEDS.scanTurn;
        const trailKey = isReturn ? 'returnTrip' : (isExplore ? 'explore' : 'scan');

        if (this.oled.viewOverride === 'auto') {
            this.oled.showMazeStatus(
                this.robotMaze.posX,
                this.robotMaze.posY,
                this.robotMaze.currentHeading,
                ACTION_LABELS[next],
                this.robotMaze.currentTarget,
                false,
                this.robotMaze.getVisitedCount(),
                this.robotMaze.width * this.robotMaze.height
            );
        }

        if (next === ACTION.FORWARD) {
            this.queueMoveOneCell(fwdMmS, fwdPwm, trailKey);
        } else if (next === ACTION.TURN_LEFT || next === ACTION.TURN_RIGHT || next === ACTION.TURN_AROUND) {
            const delta = next === ACTION.TURN_LEFT ? -90 : (next === ACTION.TURN_RIGHT ? 90 : 180);
            this.motionQueue.push({
                type: 'TURN',
                deltaDeg: delta,
                degPerSec: turnDegS,
                pwm: turnPwm,
                onDone: () => {
                    this.robotMaze.applyAction(next);
                    this.sensors.flushFilter(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg);
                    if (this.sensors.hasWallFront()) {
                        this.robotMaze.setWall(this.robotMaze.posX, this.robotMaze.posY, this.robotMaze.currentHeading);
                        this.robotMaze.updateDistances();
                    } else {
                        this.queueMoveOneCell(fwdMmS, fwdPwm, trailKey);
                    }
                },
            });
        } else {
            this.abortRunWithAlert('Target terisolasi / tidak dapat dijangkau!');
        }
    }

    queueTurn(deltaDeg, degPerSec, pwm, action) {
        this.motionQueue.push({
            type: 'TURN',
            deltaDeg,
            degPerSec,
            pwm,
            onDone: () => {
                this.robotMaze.applyAction(action);
            },
        });
    }

    queueMoveOneCell(mmPerSec, pwm, trailKey) {
        this.motionQueue.push({
            type: 'MOVE',
            cells: 1,
            mmPerSec,
            pwm,
            trailKey,
            onCellEnter: () => {
                this.robotMaze.applyAction(ACTION.FORWARD);
            },
        });
    }

    recordTrailPoint(trailKey) {
        if (!trailKey || !this.trails[trailKey]) return;
        const tr = this.trails[trailKey];
        const last = tr[tr.length - 1];
        if (!last || Math.hypot(this.robot.xMm - last.x, this.robot.yMm - last.y) >= 6) {
            tr.push({ x: this.robot.xMm, y: this.robot.yMm });
        }
    }

    syncRobotMazeCellFromPose() {
        const cx = Math.max(0, Math.min(this.robotMaze.width - 1, Math.floor(this.robot.xMm / ROBOT_SPEC.cellSizeMm)));
        const cy = Math.max(0, Math.min(this.robotMaze.height - 1, Math.floor(this.robot.yMm / ROBOT_SPEC.cellSizeMm)));
        const approxDir = Math.round(normalizeAngleDeg(this.robot.headingDeg) / 90) & 3;
        this.robotMaze.setPosition(cx, cy, approxDir);
    }

    // ==========================================================================
    // CONTINUOUS PHYSICS & ZERO-STUTTER ANALYTIC MOTION EXECUTOR
    // ==========================================================================
    stepSimulation(dtSec) {
        this.simTimeMs += dtSec * 1000;

        if (this.running && this.phase === 'DIAG') {
            this.stepDiagnosticsManual(dtSec);
            return;
        }

        if (this.phase === 'MOTOR_TEST') {
            this.stepActiveMotion(dtSec);
            return;
        }

        if (!this.running) {
            this.battery.stepDrain(dtSec, 0);
            this.sensors.update(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg, false);
            return;
        }

        let remainingDt = dtSec;
        let guard = 0;
        while (remainingDt > 1e-6 && this.running && guard++ < 8) {
            if (!this.activeMotion) {
                if (this.motionQueue.length === 0) {
                    if (this.phase === 'WALL') {
                        this.decideNextWallFollowerStep();
                    } else if (this.phase === 'SCAN' || this.phase === 'EXPLORE' || this.phase === 'RETURN') {
                        this.decideNextScanStep();
                    } else if (this.phase === 'FAST' || this.phase === 'CAL') {
                        break;
                    }
                }
                if (this.motionQueue.length > 0) {
                    this.startMotionTask(this.motionQueue.shift());
                } else {
                    break;
                }
            }

            if (this.activeMotion) {
                remainingDt = this.stepActiveMotion(remainingDt);
                if (this.stepOnceRequested && !this.activeMotion) {
                    this.stepOnceRequested = false;
                    break;
                }
            } else {
                break;
            }
        }
    }

    startMotionTask(task) {
        this.activeMotion = task;
        task.elapsedSec = 0;
        if (task.onStart) task.onStart();

        if (task.type === 'MOVE') {
            task.startX = this.robot.xMm;
            task.startY = this.robot.yMm;
            task.totalDistMm = task.cells * ROBOT_SPEC.cellSizeMm;
            task.movedMm = 0;
            task.cellsCrossed = 0;
            const cardinalHeading = dirToHeadingDeg(this.robotMaze.currentHeading);
            this.robot.headingDeg = cardinalHeading;
        } else if (task.type === 'MOVE_MM') {
            task.startX = this.robot.xMm;
            task.startY = this.robot.yMm;
            task.startHeading = this.robot.headingDeg;
            task.totalDistMm = Math.max(0, task.distanceMm);
            task.movedMm = 0;
        } else if (task.type === 'ARC') {
            task.startHeading = this.robot.headingDeg;
            const rad0 = (task.startHeading * Math.PI) / 180;
            const turnSign = task.deltaDeg > 0 ? 1 : -1;
            task.cx = this.robot.xMm + turnSign * task.radiusMm * Math.cos(rad0);
            task.cy = this.robot.yMm - turnSign * task.radiusMm * Math.sin(rad0);
            task.phi0 = Math.atan2(this.robot.yMm - task.cy, this.robot.xMm - task.cx);
            task.deltaRad = (task.deltaDeg * Math.PI) / 180;
            task.arcLenMm = Math.abs(task.deltaRad) * task.radiusMm;
            task.movedMm = 0;
            task.prevHeading = task.startHeading;
        } else if (task.type === 'TURN') {
            task.startHeading = this.robot.headingDeg;
            task.turnedDeg = 0;
        }
    }

    stepActiveMotion(dtSec) {
        const m = this.activeMotion;
        if (!m) return 0;

        if (m.type === 'WAIT') {
            this.robot.pwmL = 0;
            this.robot.pwmR = 0;
            this.robot.velMmPerSec = 0;
            this.battery.stepDrain(dtSec, 0);
            m.elapsedSec += dtSec;
            this.sensors.update(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg, false);
            if (m.elapsedSec >= m.durationSec) {
                const leftover = Math.max(0, m.elapsedSec - m.durationSec);
                this.activeMotion = null;
                if (m.onDone) m.onDone();
                return leftover;
            }
            return 0;
        }

        if (m.type === 'MOVE_MM') {
            if (m.totalDistMm <= 1e-4) {
                this.activeMotion = null;
                if (m.onDone) m.onDone();
                return dtSec;
            }
            const { dx, dy } = headingToUnitVec(m.startHeading);
            const rem = m.totalDistMm - m.movedMm;
            let speed = m.mmPerSec;
            if (m.rampUp && m.movedMm < 24) speed *= Math.max(0.55, m.movedMm / 24);
            if (m.brakeAtEnd && rem < 28) speed *= Math.max(0.50, rem / 28);

            const maxStep = speed * dtSec;
            const stepMm = Math.min(rem, maxStep);
            const usedDt = speed > 1e-6 ? stepMm / speed : dtSec;
            const leftoverDt = Math.max(0, dtSec - usedDt);

            m.movedMm += stepMm;
            this.robot.xMm = m.startX + dx * m.movedMm;
            this.robot.yMm = m.startY + dy * m.movedMm;
            this.robot.distMm += stepMm;
            this.robot.velMmPerSec = speed;
            this.robot.pwmL = m.pwm;
            this.robot.pwmR = m.pwm;
            this.battery.stepDrain(usedDt, m.pwm);
            this.recordTrailPoint(m.trailKey);
            if (m.syncPoseCell) this.syncRobotMazeCellFromPose();
            this.sensors.update(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg, false);

            if (m.movedMm >= m.totalDistMm - 1e-4) {
                this.robot.xMm = m.startX + dx * m.totalDistMm;
                this.robot.yMm = m.startY + dy * m.totalDistMm;
                if (m.brakeAtEnd) {
                    this.robot.pwmL = 0;
                    this.robot.pwmR = 0;
                    this.robot.velMmPerSec = 0;
                }
                this.recordTrailPoint(m.trailKey);
                this.activeMotion = null;
                if (m.onDone) m.onDone();
                return leftoverDt;
            }
            return 0;
        }

        if (m.type === 'ARC') {
            const rem = m.arcLenMm - m.movedMm;
            const speed = m.mmPerSec;
            const maxStep = speed * dtSec;
            const stepMm = Math.min(rem, maxStep);
            const usedDt = speed > 1e-6 ? stepMm / speed : dtSec;
            const leftoverDt = Math.max(0, dtSec - usedDt);

            m.movedMm += stepMm;
            const u = Math.min(1, m.movedMm / m.arcLenMm);
            const phi = m.phi0 - m.deltaRad * u;

            this.robot.xMm = m.cx + m.radiusMm * Math.cos(phi);
            this.robot.yMm = m.cy + m.radiusMm * Math.sin(phi);
            const newHeading = normalizeAngleDeg(m.startHeading + m.deltaDeg * u);
            const dYaw = wrapSignedDeg(newHeading - m.prevHeading);
            m.prevHeading = newHeading;
            this.robot.headingDeg = newHeading;
            this.robot.yawDeg = wrapSignedDeg(this.robot.yawDeg + dYaw);
            this.robot.distMm += stepMm;
            this.robot.velMmPerSec = speed;

            const halfW = ROBOT_SPEC.wheelBaseMm * 0.5;
            const innerRatio = Math.max(0.2, (m.radiusMm - halfW) / (m.radiusMm + halfW));
            if (m.deltaDeg < 0) {
                this.robot.pwmL = Math.round(m.pwm * innerRatio);
                this.robot.pwmR = m.pwm;
            } else {
                this.robot.pwmL = m.pwm;
                this.robot.pwmR = Math.round(m.pwm * innerRatio);
            }
            this.battery.stepDrain(usedDt, m.pwm);
            this.recordTrailPoint(m.trailKey);
            if (m.syncPoseCell) this.syncRobotMazeCellFromPose();
            this.sensors.update(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg, false);

            if (m.movedMm >= m.arcLenMm - 1e-4) {
                const phiEnd = m.phi0 - m.deltaRad;
                this.robot.xMm = m.cx + m.radiusMm * Math.cos(phiEnd);
                this.robot.yMm = m.cy + m.radiusMm * Math.sin(phiEnd);
                this.robot.headingDeg = normalizeAngleDeg(m.startHeading + m.deltaDeg);
                this.recordTrailPoint(m.trailKey);
                this.activeMotion = null;
                if (m.onDone) m.onDone();
                return leftoverDt;
            }
            return 0;
        }

        if (m.type === 'MOVE') {
            const { dx, dy } = headingToUnitVec(this.robot.headingDeg);
            const rem = m.totalDistMm - m.movedMm;
            let speed = m.mmPerSec;
            if (m.movedMm < 28) speed *= Math.max(0.55, m.movedMm / 28);
            if (rem < 35) speed *= Math.max(0.55, rem / 35);

            const stepMm = Math.min(rem, speed * dtSec);
            const nextX = this.robot.xMm + dx * stepMm;
            const nextY = this.robot.yMm + dy * stepMm;

            const probe = this.sensors.castRay(this.trueMaze, this.robot.xMm, this.robot.yMm, dx, dy, 100);
            if (probe.distMm < ROBOT_SPEC.totalLengthMm * 0.45 && rem > 12) {
                this.abortRunWithAlert('Pengaman tabrakan depan aktif (WALL_FRONT_TOO_CLOSE_ADC)! Peta tidak sinkron dengan dinding fisik.');
                return 0;
            }

            this.robot.xMm = nextX;
            this.robot.yMm = nextY;
            this.robot.distMm += stepMm;
            this.robot.velMmPerSec = speed;
            this.robot.pwmL = m.pwm;
            this.robot.pwmR = m.pwm;
            this.battery.stepDrain(dtSec, m.pwm);

            m.movedMm += stepMm;
            this.recordTrailPoint(m.trailKey);

            const expectedCells = Math.floor((m.movedMm + 0.5) / ROBOT_SPEC.cellSizeMm);
            while (m.cellsCrossed < expectedCells && m.cellsCrossed < m.cells) {
                m.cellsCrossed++;
                if (m.onCellEnter) m.onCellEnter();
            }

            this.sensors.update(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg, false);

            if (m.movedMm >= m.totalDistMm - 0.1) {
                this.robot.xMm = (this.robotMaze.posX + 0.5) * ROBOT_SPEC.cellSizeMm;
                this.robot.yMm = (this.robotMaze.posY + 0.5) * ROBOT_SPEC.cellSizeMm;
                this.robot.pwmL = 0;
                this.robot.pwmR = 0;
                this.robot.velMmPerSec = 0;
                this.sensors.flushFilter(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg);
                this.activeMotion = null;
                if (m.onDone) m.onDone();
                return 0;
            }
            return 0;
        }

        if (m.type === 'TURN') {
            const sign = Math.sign(m.deltaDeg);
            const targetAbs = Math.abs(m.deltaDeg);
            const rem = targetAbs - Math.abs(m.turnedDeg);
            let rate = m.degPerSec;
            if (rem < 22) rate *= Math.max(0.45, rem / 22);

            const stepDeg = Math.min(rem, rate * dtSec) * sign;
            m.turnedDeg += stepDeg;
            this.robot.headingDeg = normalizeAngleDeg(m.startHeading + m.turnedDeg);
            this.robot.yawDeg = wrapSignedDeg(this.robot.yawDeg + stepDeg);
            this.robot.pwmL = sign > 0 ? m.pwm : -m.pwm;
            this.robot.pwmR = sign > 0 ? -m.pwm : m.pwm;
            this.robot.velMmPerSec = 0;
            this.battery.stepDrain(dtSec, m.pwm);
            this.sensors.update(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg, false);

            if (Math.abs(m.turnedDeg) >= targetAbs - 0.05) {
                this.robot.headingDeg = normalizeAngleDeg(m.startHeading + m.deltaDeg);
                this.robot.pwmL = 0;
                this.robot.pwmR = 0;
                this.sensors.flushFilter(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg);
                this.activeMotion = null;
                if (m.onDone) m.onDone();
                return 0;
            }
            return 0;
        }
        return 0;
    }

    stepDiagnosticsManual(dtSec) {
        let lin = 0;
        let rot = 0;
        if (this.keysDown.has('w') || this.keysDown.has('arrowup')) lin += 1;
        if (this.keysDown.has('s') || this.keysDown.has('arrowdown')) lin -= 1;
        if (this.keysDown.has('a') || this.keysDown.has('arrowleft')) rot -= 1;
        if (this.keysDown.has('d') || this.keysDown.has('arrowright')) rot += 1;

        if (rot !== 0) {
            const delta = rot * 165 * dtSec;
            this.robot.headingDeg = normalizeAngleDeg(this.robot.headingDeg + delta);
            this.robot.yawDeg = wrapSignedDeg(this.robot.yawDeg + delta);
        }
        if (lin !== 0) {
            const { dx, dy } = headingToUnitVec(this.robot.headingDeg);
            const dist = lin * 190 * dtSec;
            const probeDir = lin > 0 ? 1 : -1;
            const probe = this.sensors.castRay(this.trueMaze, this.robot.xMm, this.robot.yMm, dx * probeDir, dy * probeDir, 80);
            if (probe.distMm > 52) {
                this.robot.xMm = Math.max(45, Math.min(this.trueMaze.width * 180 - 45, this.robot.xMm + dx * dist));
                this.robot.yMm = Math.max(45, Math.min(this.trueMaze.height * 180 - 45, this.robot.yMm + dy * dist));
                this.robot.distMm += Math.abs(dist);
            }
        }

        this.robot.pwmL = lin * 175 + rot * 150;
        this.robot.pwmR = lin * 175 - rot * 150;
        this.robot.velMmPerSec = Math.abs(lin * 190);
        this.battery.stepDrain(dtSec, Math.max(Math.abs(this.robot.pwmL), Math.abs(this.robot.pwmR)));
        this.sensors.update(this.trueMaze, this.robot.xMm, this.robot.yMm, this.robot.headingDeg, false);

        this.leds.led1 = this.sensors.hasWallLeft();
        this.leds.led2 = this.sensors.hasWallRight();
        this.leds.board = this.sensors.hasWallFront();

        this.oled.showDiagnostics(
            this.sensors.filtered,
            this.leds.led1,
            this.leds.board,
            this.leds.led2,
            this.robot.yawDeg,
            this.robot.distMm,
            this.battery.voltage
        );
    }

    // ==========================================================================
    // SERIAL CLI INTERPRETER (EXACT COMMANDS FROM src/main.cpp)
    // ==========================================================================
    handleSerialCommand(rawCmd) {
        const cmd = rawCmd.toLowerCase();
        this.logSerial(`> ${rawCmd}`, 'cmd');

        if (cmd === 'help' || cmd === 'menu') {
            this.logSerial('Perintah Serial CLI (identik src/main.cpp):', 'accent');
            this.logSerial('  1/diag, 2/wall, 3/scan, 4/fast, 5/cal');
            this.logSerial('  motor/test | s/stop | map | sim | tier1..tier3 | buzzer on/off | oled <dual|cyan|white|green|map|diag|auto|on|off>');
        } else if (cmd === '1' || cmd === 'diag') {
            this.stopRun(false);
            this.selectedMode = MODE.DIAGNOSTICS;
            this.startSelectedMode();
        } else if (cmd === '2' || cmd === 'wall') {
            this.stopRun(false);
            this.selectedMode = MODE.WALL_FOLLOWER;
            this.startSelectedMode();
        } else if (cmd === '3' || cmd === 'scan') {
            this.stopRun(false);
            this.selectedMode = MODE.SCAN_MAZE;
            this.startSelectedMode();
        } else if (cmd === '4' || cmd === 'fast') {
            this.stopRun(false);
            this.selectedMode = MODE.FAST_RUN;
            this.startSelectedMode();
        } else if (cmd === '5' || cmd === 'cal') {
            this.stopRun(false);
            this.selectedMode = MODE.CALIBRATE;
            this.startSelectedMode();
        } else if (cmd === 's' || cmd === 'stop') {
            this.stopRun(true);
            this.logSerial('Robot dihentikan.', 'warn');
        } else if (cmd === 'map') {
            for (const line of this.robotMaze.toAsciiMap().split('\n')) {
                this.logSerial(line, 'mono');
            }
        } else if (cmd === 'sim') {
            // Virtual instant Floodfill simulation on trueMaze copy
            const testMaze = new RobotMaze(GRID_PRESETS[this.gridKey]);
            for (let x = 0; x < this.trueMaze.width; x++) {
                for (let y = 0; y < this.trueMaze.height; y++) {
                    testMaze.walls[x][y] = this.trueMaze.walls[x][y];
                    testMaze.visited[x][y] = true;
                }
            }
            const { steps, cells } = testMaze.generateFastestPath(512);
            if (steps.length === 0) {
                this.logSerial('[SIM] Goal tidak terjangkau pada labirin saat ini!', 'error');
            } else {
                const summary = steps
                    .filter((s) => s.cmd !== PATH_CMD.FINISH)
                    .map((s) => {
                        if (s.cmd === PATH_CMD.SPRINT) return `F${s.cellCount}`;
                        if (s.cmd === PATH_CMD.CURVE_LEFT) return 'L';
                        if (s.cmd === PATH_CMD.CURVE_RIGHT) return 'R';
                        return 'U';
                    })
                    .join(' → ');
                this.logSerial(`[SIM] State-Space Floodfill optimal (${cells.length - 1} sel, ${steps.length} cmd):`, 'success');
                this.logSerial(`      ${summary}`, 'accent');
            }
        } else if (cmd === 'motor' || cmd === 'test') {
            this.stopRun(false);
            this.phase = 'MOTOR_TEST';
            this.logSerial('[MOTOR TEST] Uji maju kedua motor 175 PWM (1 sel)...', 'accent');
            this.startMotionTask({
                type: 'MOVE',
                cells: 1,
                mmPerSec: 175,
                pwm: 175,
                onDone: () => {
                    this.phase = 'IDLE';
                    this.logSerial('[MOTOR TEST] Selesai.', 'success');
                },
            });
        } else if (cmd === 'tier' || cmd === 'tier1' || cmd === 'tier2' || cmd === 'tier3') {
            if (cmd === 'tier1') this.fastRunTier = SPEED_TIER.SAFE;
            else if (cmd === 'tier2') this.fastRunTier = SPEED_TIER.AGGRESSIVE;
            else if (cmd === 'tier3') this.fastRunTier = SPEED_TIER.INSANE;
            else this.fastRunTier = (this.fastRunTier % 3) + 1;
            const info = SPEEDS.tiers[this.fastRunTier];
            this.logSerial(`Fast Run Speed Tier -> TIER ${this.fastRunTier} (${info.name} ${info.sprint} PWM)`, 'accent');
            if (!this.running) this.renderOledMenu();
            this.updateUIControls();
        } else if (cmd === 'buzzer on' || cmd === 'buzzer off') {
            this.buzzer.enabled = cmd === 'buzzer on';
            document.getElementById('chk-buzzer').checked = this.buzzer.enabled;
            this.logSerial(`Buzzer -> ${this.buzzer.enabled ? 'ON' : 'OFF'}`, 'muted');
        } else if (cmd.startsWith('oled ')) {
            const arg = cmd.slice(5).trim();
            if (['dual', 'cyan', 'white', 'green'].includes(arg)) {
                this.setOledTheme(arg);
                this.logSerial(`[OLED] Tema layar -> ${arg.toUpperCase()}`, 'accent');
            } else if (['auto', 'map', 'diag'].includes(arg)) {
                this.setOledView(arg);
                this.logSerial(`[OLED] Mode tampilan -> ${arg.toUpperCase()}`, 'accent');
            } else if (arg === 'on' || arg === 'off') {
                this.setOledPower(arg === 'on');
            } else {
                this.logSerial('Gunakan: oled <dual|cyan|white|green|auto|map|diag|on|off>', 'warn');
            }
        } else {
            this.logSerial(`Perintah tidak dikenali: "${rawCmd}". Ketik "help".`, 'warn');
        }
    }

    // ==========================================================================
    // LIVE UI TELEMETRY UPDATES
    // ==========================================================================
    renderFastPathPills() {
        const box = document.getElementById('fast-path-queue');
        if (!box) return;
        if (!this.fastPath || this.fastPath.length === 0) {
            box.innerHTML = '<span class="pill pill-empty">Belum ada jalur tersimpan — jalankan Mode 3 (Scan) terlebih dahulu</span>';
            return;
        }
        box.innerHTML = '';
        this.fastPath.forEach((step, idx) => {
            const el = document.createElement('span');
            let text = 'FINISH';
            let cls = 'pill-finish';
            if (step.cmd === PATH_CMD.SPRINT) { text = `SPRINT ${step.cellCount}×`; cls = 'pill-sprint'; }
            else if (step.cmd === PATH_CMD.CURVE_LEFT) { text = this.options.slalomMode ? '↺ SLALOM 90°' : '↺ L90°'; cls = 'pill-turn'; }
            else if (step.cmd === PATH_CMD.CURVE_RIGHT) { text = this.options.slalomMode ? '↻ SLALOM 90°' : '↻ R90°'; cls = 'pill-turn'; }
            else if (step.cmd === PATH_CMD.UTURN_LEFT) { text = '↺ U-TURN 180°'; cls = 'pill-turn'; }
            else if (step.cmd === PATH_CMD.UTURN_RIGHT) { text = '↻ U-TURN 180°'; cls = 'pill-turn'; }
            else if (step.cmd === PATH_CMD.DIAG_ENTER_LEFT) { text = '↖ DIAG 45°'; cls = 'pill-diag'; }
            else if (step.cmd === PATH_CMD.DIAG_ENTER_RIGHT) { text = '↗ DIAG 45°'; cls = 'pill-diag'; }
            else if (step.cmd === PATH_CMD.DIAG_SPRINT) { text = `〰 SNAKE ${step.cellCount}×`; cls = 'pill-diag'; }
            else if (step.cmd === PATH_CMD.DIAG_EXIT_LEFT) { text = '↖ EXIT 45°'; cls = 'pill-diag'; }
            else if (step.cmd === PATH_CMD.DIAG_EXIT_RIGHT) { text = '↗ EXIT 45°'; cls = 'pill-diag'; }
            else if (step.cmd === PATH_CMD.PIVOT_180) { text = '⟲ 180°'; cls = 'pill-turn'; }

            el.className = `pill ${cls}${idx === this.fastStepIndex ? ' is-current' : ''}${idx < this.fastStepIndex ? ' is-done' : ''}`;
            el.textContent = text;
            box.appendChild(el);
        });
    }

    updateBatteryUI() {
        const v = this.battery.voltage;
        const pct = this.battery.getPercentage();
        const badge = document.getElementById('lbl-battery');
        badge.textContent = `${v.toFixed(2)}V (${pct}%)`;
        badge.classList.toggle('is-crit', this.battery.isCritical());
        badge.classList.toggle('is-low', !this.battery.isCritical() && this.battery.isLow());
        document.getElementById('rng-battery').value = v.toFixed(2);
    }

    updateUIControls() {
        const modeNames = [
            'IDLE',
            '1: DIAGNOSTICS',
            '2: WALL FOLLOWER',
            '3: SCAN & SAVE',
            '4: FAST RUN',
            '5: CALIBRATION',
        ];
        document.getElementById('badge-mode').textContent = modeNames[this.selectedMode] || 'IDLE';
        document.getElementById('badge-status').textContent = this.running ? `RUNNING (${this.phase})` : 'STANDBY';
        document.getElementById('badge-status').classList.toggle('is-running', this.running);

        const tierInfo = SPEEDS.tiers[this.fastRunTier];
        document.getElementById('badge-tier').textContent = `TIER ${this.fastRunTier}: ${tierInfo.short} (${tierInfo.sprint} PWM)`;

        // Virtual Flash status
        const flashInfo = this.robotMaze.getFlashInfo();
        const flashEl = document.getElementById('flash-status');
        if (this.robotMaze.mazeMapped && flashInfo) {
            flashEl.textContent = `SAVED | 0x${flashInfo.magic.toString(16).toUpperCase()} | CRC 0x${(flashInfo.checksum >>> 0).toString(16).toUpperCase().padStart(8, '0')}`;
            flashEl.className = 'flash-chip is-saved';
        } else if (this.robotMaze.mazeMapped) {
            flashEl.textContent = 'MAPPED IN RAM';
            flashEl.className = 'flash-chip is-saved';
        } else {
            flashEl.textContent = 'EMPTY (SCAN REQUIRED)';
            flashEl.className = 'flash-chip';
        }

        // Threshold readouts
        document.getElementById('lbl-thresh-f').textContent = `${this.sensors.frontThreshold} ADC`;
        document.getElementById('lbl-thresh-s').textContent = `${this.sensors.sideThreshold} ADC`;

        // SW4 label
        const sw4 = document.getElementById('btn-sw4');
        sw4.querySelector('.sw-sub').textContent = this.running ? 'STOP' : 'START';
        sw4.classList.toggle('is-running', this.running);

        this.updateBatteryUI();
    }

    updateLiveTelemetry() {
        // Sensor bars
        const ir = this.sensors.filtered;
        const map = [
            ['bar-l', 'val-l', ir.left, this.sensors.sideThreshold],
            ['bar-fl', 'val-fl', ir.frontLeft, this.sensors.sideThreshold],
            ['bar-fc', 'val-fc', ir.frontCenter, this.sensors.frontThreshold],
            ['bar-fr', 'val-fr', ir.frontRight, this.sensors.sideThreshold],
            ['bar-r', 'val-r', ir.right, this.sensors.sideThreshold],
        ];
        for (const [barId, valId, adc, thresh] of map) {
            const bar = document.getElementById(barId);
            const val = document.getElementById(valId);
            const pct = Math.min(100, (adc / 4095) * 100);
            bar.style.width = `${pct.toFixed(1)}%`;
            bar.classList.toggle('is-hit', adc > thresh);
            val.textContent = String(adc).padStart(4, ' ');
        }

        // Pose & motor telemetry
        document.getElementById('tel-pos').textContent = `(${this.robotMaze.posX}, ${this.robotMaze.posY}) ${DIR_NAMES[this.robotMaze.currentHeading]}`;
        document.getElementById('tel-yaw').textContent = `${this.robot.yawDeg.toFixed(1)}°`;
        document.getElementById('tel-pwm').textContent = `L:${Math.round(this.robot.pwmL)} / R:${Math.round(this.robot.pwmR)}`;
        document.getElementById('tel-dist').textContent = `${Math.round(this.robot.distMm)} mm`;
        document.getElementById('tel-lap').textContent = this.running
            ? `${((this.simTimeMs - this.lapStartSimMs) / 1000).toFixed(2)} s`
            : (this.lastLapResult ? `${(this.lastLapResult.lapMs / 1000).toFixed(2)} s` : '0.00 s');

        // Visited coverage
        let visitedCount = 0;
        const totalCells = this.robotMaze.width * this.robotMaze.height;
        for (let x = 0; x < this.robotMaze.width; x++) {
            for (let y = 0; y < this.robotMaze.height; y++) {
                if (this.robotMaze.visited[x][y]) visitedCount++;
            }
        }
        document.getElementById('tel-cov').textContent = `${visitedCount}/${totalCells} (${Math.round((visitedCount / totalCells) * 100)}%)`;

        // Hardware LEDs
        document.getElementById('led-1').classList.toggle('on', this.leds.led1);
        document.getElementById('led-2').classList.toggle('on', this.leds.led2);
        document.getElementById('led-pc13').classList.toggle('on', this.leds.board);

        this.updateBatteryUI();
    }

    // ==========================================================================
    // MAIN RENDER & PHYSICS LOOP
    // ==========================================================================
    frameLoop(nowTs) {
        const rawDt = Math.min(0.05, Math.max(0.001, (nowTs - this.lastFrameTs) / 1000));
        this.lastFrameTs = nowTs;

        if (!this.paused || this.stepOnceRequested) {
            const totalDt = rawDt * this.simSpeed;
            // Fixed-step sub-stepping so high speed multipliers remain accurate
            const subSteps = Math.max(1, Math.ceil(totalDt / 0.016));
            const subDt = totalDt / subSteps;
            for (let i = 0; i < subSteps; i++) {
                this.stepSimulation(subDt);
                if (this.paused && !this.stepOnceRequested) break;
            }
        }

        // Render 2D Arena
        this.arena.render({
            trueMaze: this.trueMaze,
            robotMaze: this.robotMaze,
            robot: this.robot,
            sensors: this.sensors,
            trails: this.trails,
            fastestPathCells: this.fastPathCells,
            fastestPathPoints: this.fastPathPoints,
            options: this.options,
            leds: this.leds,
            oledTheme: this.oled.connected ? this.oled.getTheme() : null,
        });

        this.refreshOledOverride(false, nowTs);
        this.updateLiveTelemetry();
        requestAnimationFrame((ts) => this.frameLoop(ts));
    }
}

window.addEventListener('DOMContentLoaded', () => {
    window.micromouseSim = new MicromouseSimulatorApp();
});
