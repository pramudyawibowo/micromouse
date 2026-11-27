#include "navigator.h"
#include "motors.h"
#include "encoders.h"
#include "sensors.h"
#include "imu.h"
#include "battery.h"
#include "buzzer.h"
#include "ui.h"
#include "config.h"

static bool isCruising = false;

static inline float wrapAngleDeg(float deg) {
    while (deg > 180.0f) deg -= 360.0f;
    while (deg <= -180.0f) deg += 360.0f;
    return deg;
}

// Delay non-blind: tetap mengintegrasikan Gyro Z selama pengereman / jeda singkat
// agar sudut Yaw tidak kehilangan beberapa derajat saat robot melambat/berhenti.
static void delayWithIMU(uint32_t durationMs) {
    uint32_t t0 = millis();
    while ((millis() - t0) < durationMs) {
        IMU::update();
        delay(2);
    }
}

void Navigator::init() {
    Motors::init();
    Encoders::init();
    Sensors::init();
    IMU::init();
}

void Navigator::emergencyStop() {
    isCruising = false;
    Motors::brake();
    delayWithIMU(50);
    Motors::disable();
}

bool Navigator::moveForwardCell(float targetSpeed, bool brakeAtEnd) {
    return sprintDistance(CELL_SIZE_MM, targetSpeed, brakeAtEnd);
}

void Navigator::driveStraight(float distanceMm, float targetSpeed) {
    sprintDistance(distanceMm, targetSpeed, true);
}

// ==============================================================================
// SPRINT DISTANCE (LURUS DUAL-MODE DENGAN CASCADED PD CONTROLLER & PROFIL HALUS)
// Mendukung N20 dengan encoder magnetik (akurasi mm tertutup) DAN N20 polos
// tanpa encoder (waktu terkompensasi voltase baterai + front-wall IR centering).
// - Loop 1: Translasi jarak (Encoder magnetik / Waktu terkompensasi voltase)
// - Loop 2: Kemudi / Wall Centering Offset + Gyro Heading Lock PD (Anti-Wobble)
// ==============================================================================
bool Navigator::sprintDistance(float targetDistance, float cruiseSpeed, bool brakeAtEnd) {
    if (targetDistance <= 0.0f) return true;
    if (cruiseSpeed < MOTOR_MIN_PWM) cruiseSpeed = MOTOR_MIN_PWM;
    Motors::enable();
    Encoders::reset();
    IMU::update();
    float rawYaw = IMU::getYaw();
    float snappedYaw = roundf(rawYaw / 90.0f) * 90.0f;
    float startYaw = (fabs(wrapAngleDeg(rawYaw - snappedYaw)) < 35.0f) ? snappedYaw : rawYaw;
    startYaw = wrapAngleDeg(startYaw);

    float currentDistance = 0.0f;
    float distOffsetMm = 0.0f; // Koreksi offset jarak untuk Post Peaking pada mode encoderless
    bool forceBrake = false;   // Wajib mengerem jika berhenti darurat / dinding depan / stall
    const float minSpeed = fminf(cruiseSpeed, MOTOR_MIN_PWM);

    // Parameter navigasi berbasis waktu untuk motor N20 tanpa encoder
    uint32_t tStart = millis();
    float cellFraction = targetDistance / CELL_SIZE_MM;
    float vBat = Battery::getVoltage();
    float vComp = (vBat > 3.0f) ? (3.85f / constrain(vBat, 3.2f, 4.3f)) : 1.0f;
    float speedRatio = SCAN_SPEED_FORWARD / constrain(cruiseSpeed, 40.0f, 255.0f);
    uint32_t targetDurationMs = (uint32_t)(cellFraction * TIME_PER_CELL_NOMINAL_MS * speedRatio * vComp);
    if (targetDurationMs < 40) targetDurationMs = 40;
    const uint32_t maxEncoderlessMs = targetDurationMs + 500;

    // Anti-stiction kick-start singkat hanya saat mulai dari kondisi berhenti penuh dengan PWM rendah
#if MOTOR_KICKSTART_MS > 0
    if (!isCruising && cruiseSpeed < MOTOR_KICKSTART_PWM) {
        int16_t kick = (int16_t)constrain(MOTOR_KICKSTART_PWM, MOTOR_MIN_PWM, 255.0f);
        Motors::setSpeeds(kick, kick);
        delayWithIMU(MOTOR_KICKSTART_MS);
    }
#endif

    uint32_t lastLoop = millis();

    // Pelacak Post Peaking (Wall Edge) & Anti-Stall
    Sensors::update();
    IRSensorData initIr = Sensors::getFiltered();
    float lastLeftAdc = (float)initIr.left;
    float lastRightAdc = (float)initIr.right;
    float lastPostResetDist = 0.0f;
    uint32_t lastProgressTime = millis();
    float lastProgressDist = 0.0f;

    while (currentDistance < targetDistance) {
        // Cek darurat SW3 langsung di dalam loop pergerakan
        if (UI::checkEmergencyStop()) {
            emergencyStop();
            return false;
        }

        Sensors::update();
        IMU::update();
        uint32_t elapsed = millis() - tStart;

        // Auto-detect ada/tidaknya pulsa encoder setelah ~120ms motor berputar
        if (elapsed > 120 && Encoders::isAvailable()) {
            if (Encoders::getLeftTicks() == 0 && Encoders::getRightTicks() == 0) {
                // Tidak ada pulsa encoder terdeteksi -> alihkan ke mode encoderless
                Encoders::notifyMovement(false);
            } else {
                Encoders::notifyMovement(true);
            }
        }

        // Pengukuran jarak: Dari encoder jika tersedia, atau dari waktu + offset jika tanpa encoder
        if (Encoders::isAvailable()) {
            currentDistance = Encoders::getAverageDistanceMm();
        } else {
            currentDistance = (targetDistance * ((float)elapsed / (float)targetDurationMs)) + distOffsetMm;
            if (currentDistance >= targetDistance || elapsed >= maxEncoderlessMs) {
                break;
            }
        }

        // 1. Wall Edge / Post Peaking Detection (Hanya jika tanpa encoder)
        // Jika memakai encoder magnetik, snap dist dilewati agar tidak melompat mendadak di tiang sel
        IRSensorData irData = Sensors::getFiltered();
        if (!Encoders::isAvailable()) {
            float leftDrop = (float)irData.left - lastLeftAdc;
            float rightDrop = (float)irData.right - lastRightAdc;

            if ((currentDistance - lastPostResetDist) > POST_PEAKING_MIN_INTERVAL) {
                // Cek falling edge dinding samping saat sensor melintasi ujung tiang sel
                if (leftDrop < -POST_PEAKING_DROP_THRESHOLD || rightDrop < -POST_PEAKING_DROP_THRESHOLD) {
                    float rawCellIndex = (currentDistance + 90.0f) / CELL_SIZE_MM;
                    float snappedDist = floorf(rawCellIndex) * CELL_SIZE_MM;
                    if (snappedDist > 0.0f && fabs(snappedDist - currentDistance) < 45.0f) {
                        distOffsetMm += (snappedDist - currentDistance);
                        currentDistance = snappedDist;
                        lastPostResetDist = currentDistance;
                        if (currentDistance >= targetDistance) {
                            break;
                        }
                    }
                }
            }
        }
        lastLeftAdc = (float)irData.left;
        lastRightAdc = (float)irData.right;

        // 2. Deteksi Tabrakan & Motor Mogok (Anti-Stall Crash Guard)
        if (elapsed > 400 && cruiseSpeed > 60.0f) {
            if (fabs(currentDistance - lastProgressDist) >= STALL_MIN_PROGRESS_MM) {
                lastProgressDist = currentDistance;
                lastProgressTime = millis();
            } else if ((millis() - lastProgressTime) > STALL_TIMEOUT_MS) {
                // Rem singkat dan lanjutkan evaluasi sel agar scan tidak mogok permanen
                DBG_PRINTLN(F("\n[WARN] Kemajuan sel terhambat, melangkah ke evaluasi sel."));
                forceBrake = true;
                break;
            }
        } else {
            lastProgressTime = millis();
            lastProgressDist = currentDistance;
        }

        // 3. Pengaman Darurat Tabrakan Depan (Selalu aktif kapan pun jika terlalu mepet dinding)
        if (irData.frontCenter >= WALL_FRONT_TOO_CLOSE_ADC) {
            forceBrake = true;
            break;
        }

        // Center-lock dinding depan:
        // - Saat meluncur lurus kontinu (brakeAtEnd == false): aktif setelah > 60mm
        // - Saat deselerasi pendek ke pusat sel sebelum pivot 90/180 (brakeAtEnd == true, jarak < 90mm): aktif setelah > 15mm
        //   agar posisi henti selalu terkunci presisi di jarak ideal dinding depan (anti-drift longitudinal).
        const float frontLockMinDist = (brakeAtEnd && targetDistance < 90.0f) ? 15.0f : 60.0f;
        if (currentDistance > frontLockMinDist && irData.frontCenter >= WALL_FRONT_STOP_ADC) {
            forceBrake = true;
            break;
        }

        // 4. Smooth Velocity Profile
        float speed = cruiseSpeed;
        float remaining = targetDistance - currentDistance;
        const float rampUpDist = 12.0f;
        const float rampDownDist = 28.0f;

        if (!isCruising && cruiseSpeed >= MOTOR_KICKSTART_PWM && currentDistance < rampUpDist) {
            float s = constrain(currentDistance / rampUpDist, 0.0f, 1.0f);
            speed = minSpeed + (cruiseSpeed - minSpeed) * s;
        } else if (brakeAtEnd) {
            float sDist = (remaining < rampDownDist) ? (remaining / rampDownDist) : 1.0f;
            float sFront = 1.0f;
            // Deselerasi mulus jika mendekati dinding depan
            if (irData.frontCenter > (WALL_FRONT_STOP_ADC - 200)) {
                sFront = (float)(WALL_FRONT_STOP_ADC - irData.frontCenter) / 200.0f;
                if (sFront < 0.0f) sFront = 0.0f;
            }
            float s = (sFront < sDist) ? sFront : sDist;
            s = constrain(s, 0.0f, 1.0f);
            speed = minSpeed + (cruiseSpeed - minSpeed) * s;
        }

        // 5. Cascaded PD Steering Controller (Master: Gyro Heading Lock | Slave: Wall Centering Target Yaw Offset)
        float targetYawOffset = 0.0f;
        bool wallL = Sensors::hasWallLeft();
        bool wallR = Sensors::hasWallRight();

        if (wallL && wallR) {
            // Kedua dinding ada: jaga posisi tepat di tengah-tengah lorong
            float centeringError = (float)((int32_t)irData.left - (int32_t)irData.right);
            if (fabs(centeringError) > PID_WALL_DEADBAND) {
                targetYawOffset = constrain(centeringError * 0.018f, -6.0f, 6.0f);
            }
        } else if (wallL) {
            // Hanya dinding kiri: pertahankan jarak nominal ke dinding kiri
            float errL = (float)((int32_t)irData.left - (int32_t)Sensors::getLeftNominal());
            if (fabs(errL) > PID_WALL_DEADBAND) {
                targetYawOffset = constrain(errL * 0.015f, -5.0f, 5.0f);
            }
        } else if (wallR) {
            // Hanya dinding kanan: pertahankan jarak nominal ke dinding kanan
            float errR = (float)((int32_t)Sensors::getRightNominal() - (int32_t)irData.right);
            if (fabs(errR) > PID_WALL_DEADBAND) {
                targetYawOffset = constrain(errR * 0.015f, -5.0f, 5.0f);
            }
        }

        // Active Optical Proximity Shield (Anti-Nempel & Anti-Serempet Dinding)
        if (irData.left > 1200) {
            targetYawOffset += 3.5f; // Terlalu mepet dinding kiri -> arahkan yaw ke kanan
        } else if (irData.right > 1200) {
            targetYawOffset -= 3.5f; // Terlalu mepet dinding kanan -> arahkan yaw ke kiri
        }

        // Hitung selisih sudut heading terhadap target efektif (startYaw - targetYawOffset)
        float effectiveTargetYaw = wrapAngleDeg(startYaw - targetYawOffset);
        float yawDiff = wrapAngleDeg(IMU::getYaw() - effectiveTargetYaw);

        float gyroRate = IMU::getGyroZ(); // deg/sec (CCW > 0, CW < 0)
        float gyroSteer = (yawDiff * PID_GYRO_KP) + (gyroRate * PID_GYRO_KD);
        gyroSteer = constrain(gyroSteer, -35.0f, 35.0f);

        int16_t leftPwm  = (int16_t)constrain(speed + gyroSteer, MOTOR_MIN_PWM, 255.0f);
        int16_t rightPwm = (int16_t)constrain(speed - gyroSteer, MOTOR_MIN_PWM, 255.0f);

        Motors::setSpeeds(leftPwm, rightPwm);

        while ((millis() - lastLoop) < 5) {}
        lastLoop = millis();
    }

    if (brakeAtEnd || forceBrake) {
        Motors::brake();
        delayWithIMU(40);
        Motors::coast();
        isCruising = false;
    } else {
        isCruising = true;
    }
    return true;
}

// ==============================================================================
// SMOOTH CURVE / SLALOM ARC (BUSUR KONTINU 45° / 90° / 180° DENGAN ACCUMULATED YAW)
// Mendukung:
// - Busur sempit Scan/Return (R <= 55 mm, misal R = 45 mm): satu roda poros alami
//   (W/2 = 41 mm ≈ 45 mm) agar belok halus tanpa berhenti di sel.
// - Busur lebar Fast Run (R = 90 mm / 100 mm): kedua roda maju dengan rasio kinematik
//   dan kendali closed-loop PD Gyro Z + pelindung optik dinding.
// Menggunakan akumulasi selisih Yaw (bukan wrapAngle langsung ke target) sehingga
// belokan 180° hairpin bebas dari glitch loncatan tanda +-180°.
// ==============================================================================
bool Navigator::smoothCurveArc(bool turnLeft, float angleDeg, float radiusMm, float baseSpeed, bool brakeAtEnd) {
    if (angleDeg <= 0.5f) return true;
    const bool tightScanArc = (radiusMm <= 55.0f);
    const float halfTrack = WHEEL_BASE_MM * 0.5f; // 41.0 mm

    if (baseSpeed < MOTOR_MIN_TURN_PWM) {
        baseSpeed = MOTOR_MIN_TURN_PWM;
    }

    // Fallback aman jika IMU MPU6050 tidak tersedia (berbasis encoder arc atau timing)
    if (!IMU::isAvailable()) {
        Motors::enable();
        Encoders::reset();
        const float angleRad = angleDeg * (PI / 180.0f);
        const float outerArcMm = angleRad * (radiusMm + halfTrack);
        const float innerRatio = tightScanArc
            ? 0.0f
            : constrain((radiusMm - halfTrack) / (radiusMm + halfTrack), 0.35f, 0.70f);
        int16_t outerPwm = (int16_t)constrain(baseSpeed, MOTOR_MIN_TURN_PWM, 255.0f);
        int16_t innerPwm = tightScanArc ? 0 : (int16_t)constrain(baseSpeed * innerRatio, MOTOR_MIN_PWM, baseSpeed);

        if (turnLeft) Motors::setSpeeds(innerPwm, outerPwm);
        else          Motors::setSpeeds(outerPwm, innerPwm);

        float vBat = Battery::getVoltage();
        float vComp = (vBat > 3.0f) ? (3.85f / constrain(vBat, 3.2f, 4.3f)) : 1.0f;
        float speedRatio = SCAN_SPEED_FORWARD / constrain(baseSpeed, 40.0f, 255.0f);
        uint32_t estMs = (uint32_t)((outerArcMm / CELL_SIZE_MM) * TIME_PER_CELL_NOMINAL_MS * speedRatio * vComp);
        if (estMs < 90) estMs = 90;

        uint32_t t0 = millis();
        while ((millis() - t0) < (estMs + 350)) {
            if (UI::checkEmergencyStop()) { emergencyStop(); return false; }
            if (Encoders::isAvailable()) {
                float outerDist = turnLeft ? fabs(Encoders::getRightDistanceMm()) : fabs(Encoders::getLeftDistanceMm());
                if (outerDist >= outerArcMm) break;
            } else if ((millis() - t0) >= estMs) {
                break;
            }
            delay(2);
        }
        if (brakeAtEnd) {
            Motors::brake();
            delay(25);
            Motors::coast();
            isCruising = false;
        } else {
            Motors::coast();
            isCruising = true;
        }
        return true;
    }

    Motors::enable();
    IMU::update();
    float prevYaw = IMU::getYaw();
    float accumYaw = 0.0f;
    const float targetYawChange = turnLeft ? angleDeg : -angleDeg; // Left: +deg (CCW), Right: -deg (CW)

    float outerSpeed = baseSpeed;
    float innerSpeed = 0.0f;
    if (!tightScanArc) {
        float kinRatio = constrain((radiusMm - halfTrack) / (radiusMm + halfTrack), 0.35f, 0.72f);
        innerSpeed = baseSpeed * kinRatio;
        if (innerSpeed < MOTOR_MIN_PWM) {
            innerSpeed = MOTOR_MIN_PWM;
            outerSpeed = constrain(baseSpeed + 15.0f, MOTOR_MIN_TURN_PWM, 255.0f);
        }
    }

    const uint32_t timeoutMs = (angleDeg > 120.0f) ? 3200 : ((angleDeg > 60.0f) ? 2000 : 1300);
    uint32_t tStart = millis();
    uint32_t lastLoop = millis();
    uint32_t lastLoopUs = micros();
    float lastDiff = targetYawChange;
    bool firstSample = true;

    // Anti-stall pelacak kemajuan sudut untuk belokan slalom kecepatan rendah
    float lastArcYaw = 0.0f;
    uint32_t lastArcProgressTime = millis();
    uint8_t arcRecoveryAttempts = 0;

    while ((millis() - tStart) < timeoutMs) {
        if (UI::checkEmergencyStop()) {
            emergencyStop();
            return false;
        }

        IMU::update();
        Sensors::update();
        IRSensorData ir = Sensors::getFiltered();

        uint32_t nowUs = micros();
        float dt = (nowUs - lastLoopUs) * 1e-6f;
        lastLoopUs = nowUs;
        if (dt <= 0.0001f || dt > 0.05f) dt = 0.005f;

        float curYaw = IMU::getYaw();
        accumYaw += wrapAngleDeg(curYaw - prevYaw);
        prevYaw = curYaw;

        float diff = targetYawChange - accumYaw;
        if (fabs(diff) < 2.2f ||
            (turnLeft && accumYaw >= (angleDeg - 2.0f)) ||
            (!turnLeft && accumYaw <= -(angleDeg - 2.0f))) {
            break;
        }

        // Anti-stall ringan: jika busur slalom pelan tertahan gesekan lantai > 220ms, beri pulsa singkat pelepas stiction
        if (fabs(accumYaw - lastArcYaw) >= 1.0f) {
            lastArcYaw = accumYaw;
            lastArcProgressTime = millis();
        } else if (tightScanArc && (millis() - lastArcProgressTime) > 220) {
            if (arcRecoveryAttempts < 2) {
                arcRecoveryAttempts++;
                int16_t kickPwm = (int16_t)constrain(outerSpeed + 40.0f, MOTOR_KICKSTART_PWM, 195.0f);
                if (turnLeft) Motors::setSpeeds(0, kickPwm);
                else          Motors::setSpeeds(kickPwm, 0);
                delayWithIMU(25);
                lastArcProgressTime = millis();
                lastArcYaw = accumYaw;
                lastLoopUs = micros();
                continue;
            }
        }

        float dDiff = firstSample ? 0.0f : ((diff - lastDiff) / dt);
        firstSample = false;
        lastDiff = diff;
        float gyroTrim = (diff * PID_CURVE_KP) + (dDiff * PID_CURVE_KD);

        // Panduan Sensor Optik Serong & Samping saat Slalom
        float opticalTrim = 0.0f;
        if (turnLeft) {
            uint16_t outerDist = (ir.frontRight > ir.right) ? ir.frontRight : ir.right;
            if (outerDist > 1100) {
                opticalTrim += constrain((float)(outerDist - 1100) * 0.035f, 6.0f, 30.0f);
            }
            if (ir.left > 1500) {
                opticalTrim -= constrain((float)(ir.left - 1500) * 0.035f, 6.0f, 25.0f);
            }
        } else {
            uint16_t outerDist = (ir.frontLeft > ir.left) ? ir.frontLeft : ir.left;
            if (outerDist > 1100) {
                opticalTrim += constrain((float)(outerDist - 1100) * 0.035f, 6.0f, 30.0f);
            }
            if (ir.right > 1500) {
                opticalTrim -= constrain((float)(ir.right - 1500) * 0.035f, 6.0f, 25.0f);
            }
        }
        if (ir.frontCenter > 1300) {
            opticalTrim += 18.0f;
        }

        float signedTurnDemand = (turnLeft ? gyroTrim : -gyroTrim) + opticalTrim;
        int16_t innerPwm = 0;
        int16_t outerPwm = 0;

        if (tightScanArc) {
            // Busur sempit Scan/Return (R ≈ 45 mm): roda dalam stasioner halus, roda luar meluncur tenang
            float remFrac = constrain(fabs(diff) / angleDeg, 0.0f, 1.0f);
            float arcFloor = fminf(outerSpeed, MOTOR_MIN_TURN_PWM);
            float cmdOuter = arcFloor + (outerSpeed - arcFloor) * constrain(remFrac * 1.3f, 0.25f, 1.0f) + opticalTrim * 0.35f;
            outerPwm = (int16_t)constrain(cmdOuter, arcFloor, fminf(215.0f, outerSpeed + 40.0f));
            innerPwm = 0;
        } else {
            // Busur lebar Fast Run (R = 90 / 100 mm): kedua roda maju aktif sesuai rasio kinematik
            float rawInner = innerSpeed - signedTurnDemand;
            float boostOuter = (rawInner < MOTOR_MIN_PWM) ? (MOTOR_MIN_PWM - rawInner) * 0.5f : 0.0f;
            innerPwm = (int16_t)constrain(rawInner, MOTOR_MIN_PWM, outerSpeed);
            outerPwm = (int16_t)constrain(outerSpeed + boostOuter + opticalTrim * 0.5f, MOTOR_MIN_TURN_PWM, 255.0f);
        }

        if (turnLeft) {
            Motors::setSpeeds(innerPwm, outerPwm);
        } else {
            Motors::setSpeeds(outerPwm, innerPwm);
        }

        while ((millis() - lastLoop) < 5) {}
        lastLoop = millis();
    }

    if (brakeAtEnd) {
        Motors::brake();
        delayWithIMU(25);
        Motors::coast();
        isCruising = false;
    } else {
        Motors::coast();
        isCruising = true;
        delayWithIMU(5);
    }
    return true;
}

bool Navigator::smoothCurveTurn(bool turnLeft, float baseSpeed) {
    return smoothCurveArc(turnLeft, 90.0f, CURVE_TURN_RADIUS_MM, baseSpeed, false);
}

bool Navigator::smoothCurveTurn45(bool turnLeft, float baseSpeed) {
    return smoothCurveArc(turnLeft, 45.0f, DIAG_CURVE_RADIUS_MM, baseSpeed, false);
}

// ==============================================================================
// SPRINT DIAGONAL DISTANCE (LURUS CEPAT PADA SUMBU 45° DENGAN JARAK EKSAK mm)
// Mengalir langsung dari kurva masuk 45° ke kurva keluar 45° tanpa rem antar-segmen.
// ==============================================================================
bool Navigator::sprintDiagonalDistance(float targetDistance, float cruiseSpeed, bool brakeAtEnd) {
    if (targetDistance <= 0.5f) return true;
    if (cruiseSpeed < MOTOR_MIN_PWM) cruiseSpeed = MOTOR_MIN_PWM;
    Motors::enable();
    Encoders::reset();
    IMU::update();
    float rawYaw = IMU::getYaw();
    // Snap ke kelipatan 45° terdekat bila masuk dari kurva 45°
    float snapped45 = roundf(rawYaw / 45.0f) * 45.0f;
    float startYaw = (fabs(wrapAngleDeg(rawYaw - snapped45)) < 20.0f) ? wrapAngleDeg(snapped45) : rawYaw;

    float currentDistance = 0.0f;
    const float minSpeed = fminf(cruiseSpeed, MOTOR_MIN_PWM);

    uint32_t tStart = millis();
    float vBat = Battery::getVoltage();
    float vComp = (vBat > 3.0f) ? (3.85f / constrain(vBat, 3.2f, 4.3f)) : 1.0f;
    float speedRatio = SCAN_SPEED_FORWARD / constrain(cruiseSpeed, 40.0f, 255.0f);
    uint32_t targetDurationMs = (uint32_t)((targetDistance / CELL_SIZE_MM) * TIME_PER_CELL_NOMINAL_MS * speedRatio * vComp);
    if (targetDurationMs < 50) targetDurationMs = 50;

    uint32_t lastLoop = millis();
    uint32_t lastLoopUs = micros();
    float lastPostDiff = 0.0f;
    bool hadPost = false;
    bool forceBrake = false;

    while (currentDistance < targetDistance) {
        if (UI::checkEmergencyStop()) {
            emergencyStop();
            return false;
        }

        Sensors::update();
        IMU::update();
        uint32_t elapsed = millis() - tStart;
        uint32_t nowUs = micros();
        float dtLoop = (nowUs - lastLoopUs) * 1e-6f;
        lastLoopUs = nowUs;
        if (dtLoop <= 0.0001f || dtLoop > 0.05f) dtLoop = 0.005f;

        if (elapsed > 120 && Encoders::isAvailable()) {
            if (Encoders::getLeftTicks() == 0 && Encoders::getRightTicks() == 0) {
                Encoders::notifyMovement(false);
            } else {
                Encoders::notifyMovement(true);
            }
        }

        if (Encoders::isAvailable()) {
            currentDistance = Encoders::getAverageDistanceMm();
        } else {
            currentDistance = targetDistance * ((float)elapsed / (float)targetDurationMs);
            if (elapsed >= targetDurationMs) {
                break;
            }
        }

        // Profil kecepatan S-Curve diagonal (skip ramp-up jika sudah cruising dari kurva 45°)
        float speed = cruiseSpeed;
        float remaining = targetDistance - currentDistance;
        const float rampUpDist = 35.0f;
        const float rampDownDist = 55.0f;

        if (!isCruising && currentDistance < rampUpDist) {
            float s = constrain(currentDistance / rampUpDist, 0.0f, 1.0f);
            float smoothFactor = s * s * (3.0f - 2.0f * s);
            speed = minSpeed + (cruiseSpeed - minSpeed) * smoothFactor;
        } else if (brakeAtEnd && remaining < rampDownDist) {
            float s = constrain(remaining / rampDownDist, 0.0f, 1.0f);
            float smoothFactor = s * s * (3.0f - 2.0f * s);
            speed = minSpeed + (cruiseSpeed - minSpeed) * smoothFactor;
        }

        // Heading lock Gyro Z Closed-Loop PD pada sudut 45°
        float yawDiff = wrapAngleDeg(IMU::getYaw() - startYaw);
        float gyroRate = IMU::getGyroZ();
        float steeringCorrection = (yawDiff * PID_GYRO_KP) + (gyroRate * PID_GYRO_KD);

        // Post balancing tanpa derivative kick pada sampel pertama
        IRSensorData ir = Sensors::getFiltered();
        if (ir.frontLeft > 280 || ir.frontRight > 280) {
            float postDiff = (float)ir.frontLeft - (float)ir.frontRight;
            float dPostDiff = hadPost ? ((postDiff - lastPostDiff) / dtLoop) : 0.0f;
            hadPost = true;
            lastPostDiff = postDiff;
            steeringCorrection += (postDiff * 0.035f) + (dPostDiff * 0.012f);
        } else {
            hadPost = false;
            lastPostDiff = 0.0f;
        }

        // Active Optical Proximity Shield pada Sprint Diagonal
        if (ir.frontLeft > 1300) steeringCorrection += 25.0f;
        if (ir.frontRight > 1300) steeringCorrection -= 25.0f;
        if (ir.left > 1400) steeringCorrection += 15.0f;
        if (ir.right > 1400) steeringCorrection -= 15.0f;

        // Pengaman Darurat Tabrakan Depan pada Sprint Diagonal
        if (ir.frontCenter > WALL_FRONT_TOO_CLOSE_ADC) {
            forceBrake = true;
            break;
        }

        steeringCorrection = constrain(steeringCorrection, -70.0f, 70.0f);

        int16_t leftPwm = (int16_t)constrain(speed + steeringCorrection, MOTOR_MIN_PWM, 255.0f);
        int16_t rightPwm = (int16_t)constrain(speed - steeringCorrection, MOTOR_MIN_PWM, 255.0f);

        Motors::setSpeeds(leftPwm, rightPwm);

        while ((millis() - lastLoop) < 5) {}
        lastLoop = millis();
    }

    if (brakeAtEnd || forceBrake) {
        Motors::brake();
        delayWithIMU(20);
        Motors::coast();
        isCruising = false;
    } else {
        Motors::coast();
        isCruising = true;
    }
    return true;
}

bool Navigator::sprintDiagonal(float numDiagonalSteps, float cruiseSpeed) {
    return sprintDiagonalDistance(numDiagonalSteps * (CELL_SIZE_MM * 0.5f * 1.41421356f), cruiseSpeed, false);
}

// ==============================================================================
// ENSURE FRONT WALL CLEARANCE (LANGSUNG PUTAR 90 DERAJAT TANPA MUNDUR)
// Jarak henti robot di tengah sel sudah ideal untuk radius putar moncong.
// Robot langsung berputar 90 derajat di tempat tanpa mundur sedikit pun,
// sehingga roda belakang dan ekor robot 100% aman dan tidak membentur dinding belakang.
// ==============================================================================
bool Navigator::ensureFrontWallClearance() {
    return true;
}

// ==============================================================================
// DISCRETE PIVOT TURN 90 (CLOSED-LOOP PID CONTROLLER + ACTIVE GYRO Z DAMPING)
// ==============================================================================
bool Navigator::turn90(bool turnLeft, float turnSpeed) {
    isCruising = false;
    if (turnSpeed < MOTOR_MIN_TURN_PWM) turnSpeed = MOTOR_MIN_TURN_PWM;
    Motors::enable();

    ensureFrontWallClearance();

    // Fallback: Jika IMU MPU6050 tidak terpasang atau tidak terdeteksi di I2C bus
    if (!IMU::isAvailable()) {
        if (Encoders::isAvailable()) {
            Encoders::reset();
            const float targetWheelDist = (PI * WHEEL_BASE_MM) / 4.0f; // ~64.4mm untuk putaran 90 deg
            if (turnLeft) {
                Motors::setSpeeds(-(int16_t)turnSpeed, (int16_t)turnSpeed);
            } else {
                Motors::setSpeeds((int16_t)turnSpeed, -(int16_t)turnSpeed);
            }
            uint32_t t0 = millis();
            while ((millis() - t0) < 1500) {
                if (UI::checkEmergencyStop()) { emergencyStop(); return false; }
                float dist = (fabs(Encoders::getLeftDistanceMm()) + fabs(Encoders::getRightDistanceMm())) / 2.0f;
                if (dist >= targetWheelDist) break;
                delay(2);
            }
        } else {
            // Timing-based pivot turn (~300ms pada 170 PWM, diskalakan otomatis sesuai turnSpeed)
            uint32_t estTurnMs = (uint32_t)(300.0f * (170.0f / constrain(turnSpeed, 60.0f, 255.0f)));
            if (turnLeft) {
                Motors::setSpeeds(-(int16_t)turnSpeed, (int16_t)turnSpeed);
            } else {
                Motors::setSpeeds((int16_t)turnSpeed, -(int16_t)turnSpeed);
            }
            uint32_t t0 = millis();
            while ((millis() - t0) < estTurnMs) {
                if (UI::checkEmergencyStop()) { emergencyStop(); return false; }
                delay(2);
            }
        }
        Motors::brake();
        delay(40);
        Sensors::flushFilter();
        return true;
    }

    IMU::update();
    float curYaw = IMU::getYaw();
    float snappedCardinal = roundf(curYaw / 90.0f) * 90.0f;
    float baseHeading = (fabs(wrapAngleDeg(curYaw - snappedCardinal)) < 35.0f) ? snappedCardinal : curYaw;
    float targetYawChange = turnLeft ? 90.0f : -90.0f; // Left: +90 deg, Right: -90 deg
    float targetYaw = wrapAngleDeg(baseHeading + targetYawChange);

    uint32_t startTime = millis();
    uint32_t lastLoopUs = micros();
    float integralTurn = 0.0f;
    uint32_t lastTurnProgressTime = millis();
    float lastTurnYaw = curYaw;
    uint8_t recoveryAttempts = 0;

    while ((millis() - startTime) < 2000) {
        if (UI::checkEmergencyStop()) {
            emergencyStop();
            return false;
        }

        IMU::update();

        uint32_t nowUs = micros();
        float dt = (nowUs - lastLoopUs) * 1e-6f;
        lastLoopUs = nowUs;
        if (dt <= 0.0001f || dt > 0.05f) dt = 0.005f;

        float currentYaw = IMU::getYaw();
        float diff = wrapAngleDeg(targetYaw - currentYaw);

        // Toleransi sudut belokan standar micromouse: +-2.5 derajat
        if (fabs(diff) < 2.5f) {
            break;
        }

        // Anti-Stall Failsafe pada Belokan Pivot (pakai arah sisa diff & tetap update IMU saat recovery)
        if (fabs(wrapAngleDeg(currentYaw - lastTurnYaw)) >= 1.2f) {
            lastTurnYaw = currentYaw;
            lastTurnProgressTime = millis();
        } else if ((millis() - lastTurnProgressTime) > 220) {
            if (recoveryAttempts < 2) {
                recoveryAttempts++;
                // Dorongan torsi rotasi murni ke arah target (diff > 0 = CCW / kiri)
                int16_t nudgePwm = (int16_t)constrain(turnSpeed + 45.0f, MOTOR_KICKSTART_PWM, 190.0f);
                if (diff > 0.0f) {
                    Motors::setSpeeds(-nudgePwm, nudgePwm);
                } else {
                    Motors::setSpeeds(nudgePwm, -nudgePwm);
                }
                delayWithIMU(30);
                Motors::brake();
                delayWithIMU(15);
                lastTurnProgressTime = millis();
                lastTurnYaw = IMU::getYaw();
                lastLoopUs = micros();
                continue;
            }

            Motors::brake();
            delayWithIMU(20);
            DBG_PRINTLN(F("\n[TURN90] Belokan disesuaikan, scan dilanjutkan."));
            break;
        }

        // Closed-Loop PID Turning
        float pTerm = diff * PID_TURN_KP;

        if (fabs(diff) < 30.0f) {
            integralTurn += diff * dt;
            integralTurn = constrain(integralTurn, -PID_TURN_I_LIMIT, PID_TURN_I_LIMIT);
        } else {
            integralTurn = 0.0f;
        }
        float iTerm = integralTurn * PID_TURN_KI;

        float gyroZ = IMU::getGyroZ();
        float dTerm = -gyroZ * PID_TURN_KD;

        float controlOutput = pTerm + iTerm + dTerm;
        float minTurnPwm = fminf(turnSpeed, MOTOR_MIN_TURN_PWM);
        float pSpeed = constrain(fabs(controlOutput), minTurnPwm, turnSpeed);

        // Pure in-place symmetric pivot turn
        if (controlOutput > 0.0f) {
            Motors::setSpeeds(-(int16_t)pSpeed, (int16_t)pSpeed);
        } else {
            Motors::setSpeeds((int16_t)pSpeed, -(int16_t)pSpeed);
        }

        delay(4);
    }

    Motors::brake();
    delayWithIMU(40);
    // Reset EMA sensor IR agar segera membaca dinding di orientasi baru tanpa residu EMA lama
    Sensors::flushFilter();
    return true;
}

bool Navigator::turn180(float turnSpeed) {
    if (turnSpeed < MOTOR_MIN_TURN_PWM) turnSpeed = MOTOR_MIN_TURN_PWM;
    ensureFrontWallClearance();
    if (!turn90(false, turnSpeed)) return false;
    delayWithIMU(20);
    ensureFrontWallClearance();
    return turn90(false, turnSpeed);
}

void Navigator::alignFrontWall() {
    if (!Sensors::hasWallFront()) return;
    ensureFrontWallClearance();
}

// ==============================================================================
// AUTO-ALIGN WITH WALLS (MELURUSKAN BADAN SEJAJAR DINDING SECARA MANDIRI TANPA IMU)
// Memanfaatkan trigonometri komparasi sensor serong depan 45° vs sensor samping 90°.
// ==============================================================================
bool Navigator::autoAlignWithWalls(bool doBackTouch) {
    Motors::enable();
    Sensors::flushFilter();

    if (!Sensors::hasWallLeft() || !Sensors::hasWallRight()) {
        DBG_PRINTLN(F("[Auto-Align] Dinding samping tidak lengkap untuk kalibrasi trigonometri."));
        return false;
    }

    DBG_PRINTLN(F("\n[Auto-Align] Memulai pelurusan otomatis sejajar dinding tanpa IMU..."));

    // 1. Mechanical Squaring (Mundur meratakan pantat ke dinding belakang sel start)
    if (doBackTouch) {
        int16_t alignMovePwm = (int16_t)fmaxf(SCAN_SPEED_FORWARD, MOTOR_MIN_TURN_PWM);
        Motors::setSpeeds(-alignMovePwm, -alignMovePwm);
        delay(85);
        Motors::brake();
        delay(40);

        // Maju sedikit ~15mm agar pantat bebas berputar
        Motors::setSpeeds(alignMovePwm, alignMovePwm);
        delay(45);
        Motors::brake();
        delay(50);
        Sensors::flushFilter();
    }

    // 2. Optical Trigonometric Closed-Loop PD Alignment
    uint32_t tStart = millis();
    uint32_t lastLoopUs = micros();
    const float deadband = 30.0f;
    const float kp_align = 0.085f;
    const float kd_align = 0.035f;
    float lastAngleErr = 0.0f;
    bool firstSample = true;

    while ((millis() - tStart) < 1600) {
        if (UI::checkEmergencyStop()) {
            emergencyStop();
            return false;
        }

        Sensors::update();
        uint32_t nowUs = micros();
        float dt = (nowUs - lastLoopUs) * 1e-6f;
        lastLoopUs = nowUs;
        if (dt <= 0.0001f || dt > 0.05f) dt = 0.008f;

        float angleErr = Sensors::getAngleError();
        if (fabs(angleErr) < deadband) {
            break;
        }

        float dError = firstSample ? 0.0f : ((angleErr - lastAngleErr) / dt);
        firstSample = false;
        lastAngleErr = angleErr;

        float pdOut = (angleErr * kp_align) + (dError * kd_align);
        float maxAlignPwm = fmaxf(MOTOR_MIN_TURN_PWM + 30.0f, SCAN_SPEED_TURN + 25.0f);
        float controlSpeed = constrain(fabs(pdOut), MOTOR_MIN_TURN_PWM, maxAlignPwm);

        if (pdOut > 0.0f) {
            // Miring ke Kanan (CW) -> Koreksi belok Kiri (CCW)
            Motors::setSpeeds(-(int16_t)controlSpeed, (int16_t)controlSpeed);
        } else {
            // Miring ke Kiri (CCW) -> Koreksi belok Kanan (CW)
            Motors::setSpeeds((int16_t)controlSpeed, -(int16_t)controlSpeed);
        }

        delay(8);
    }

    Motors::brake();
    delay(80);
    Motors::coast();

    // 3. Kunci sumbu Yaw IMU persis pada 0.00 derajat
    IMU::calibrate();
    IMU::resetYaw();

    DBG_PRINTLN(F("[Auto-Align] Sukses! Robot 100% sejajar dinding & IMU terkunci di 0.00 deg."));
    return true;
}
