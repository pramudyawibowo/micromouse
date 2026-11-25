#include "sensors.h"
#include "config.h"

IRSensorData Sensors::rawData = {0, 0, 0, 0, 0};
IRSensorData Sensors::filteredData = {0, 0, 0, 0, 0};
uint16_t Sensors::frontThreshold = DEFAULT_WALL_FRONT_THRESHOLD;
uint16_t Sensors::sideThreshold = DEFAULT_WALL_SIDE_THRESHOLD;
uint16_t Sensors::leftNominal = 850;
uint16_t Sensors::rightNominal = 850;

void Sensors::init() {
    pinMode(PIN_IR_LEFT, INPUT_ANALOG);
    pinMode(PIN_IR_FRONT_L, INPUT_ANALOG);
    pinMode(PIN_IR_FRONT_C, INPUT_ANALOG);
    pinMode(PIN_IR_FRONT_R, INPUT_ANALOG);
    pinMode(PIN_IR_RIGHT, INPUT_ANALOG);

    // Initial warm-up read
    flushFilter();
}

uint16_t Sensors::readAnalogSmooth(uint8_t pin, uint8_t samples) {
    if (samples == 0) samples = 1;
    uint32_t sum = 0;
    for (uint8_t i = 0; i < samples; i++) {
        sum += analogRead(pin);
        delayMicroseconds(30);
    }
    // Inversi: TCRT5000 pada PCB ini memberi ADC rendah saat dinding dekat.
    // Dibalik agar konvensi seluruh kode konsisten: nilai TINGGI = dinding DEKAT.
    uint16_t avg = (uint16_t)(sum / samples);
    return (avg >= 4095) ? 0 : (4095 - avg);
}

void Sensors::flushFilter() {
    rawData.left        = readAnalogSmooth(PIN_IR_LEFT);
    rawData.frontLeft   = readAnalogSmooth(PIN_IR_FRONT_L);
    rawData.frontCenter = readAnalogSmooth(PIN_IR_FRONT_C);
    rawData.frontRight  = readAnalogSmooth(PIN_IR_FRONT_R);
    rawData.right       = readAnalogSmooth(PIN_IR_RIGHT);
    filteredData        = rawData;
}

void Sensors::update() {
    rawData.left        = readAnalogSmooth(PIN_IR_LEFT);
    rawData.frontLeft   = readAnalogSmooth(PIN_IR_FRONT_L);
    rawData.frontCenter = readAnalogSmooth(PIN_IR_FRONT_C);
    rawData.frontRight  = readAnalogSmooth(PIN_IR_FRONT_R);
    rawData.right       = readAnalogSmooth(PIN_IR_RIGHT);

    // Exponential Moving Average filter (alpha = 0.4)
    filteredData.left        = (uint16_t)(filteredData.left * 0.6f + rawData.left * 0.4f);
    filteredData.frontLeft   = (uint16_t)(filteredData.frontLeft * 0.6f + rawData.frontLeft * 0.4f);
    filteredData.frontCenter = (uint16_t)(filteredData.frontCenter * 0.6f + rawData.frontCenter * 0.4f);
    filteredData.frontRight  = (uint16_t)(filteredData.frontRight * 0.6f + rawData.frontRight * 0.4f);
    filteredData.right       = (uint16_t)(filteredData.right * 0.6f + rawData.right * 0.4f);
}

IRSensorData Sensors::getRaw() {
    return rawData;
}

IRSensorData Sensors::getFiltered() {
    return filteredData;
}

bool Sensors::hasWallFront() {
    // Dinding depan terdeteksi jika sensor tengah benar-benar membaca pantulan dinding fisik nyata.
    // Ambang frontThreshold (>=650 ADC) berada aman di atas cahaya ambient/lantai (150-450 ADC).
    // Sensor serong depan (frontLeft/frontRight) TIDAK dipakai untuk deteksi dinding depan karena
    // sensor serong tersebut selalu membaca pantulan dinding samping saat di dalam lorong.
    return (filteredData.frontCenter > frontThreshold);
}

bool Sensors::hasWallLeft() {
    return (filteredData.left > sideThreshold);
}

bool Sensors::hasWallRight() {
    return (filteredData.right > sideThreshold);
}

float Sensors::getCenteringError() {
    bool leftWall = hasWallLeft();
    bool rightWall = hasWallRight();

    if (leftWall && rightWall) {
        // Both walls present: center directly between them
        return (float)((int32_t)filteredData.left - (int32_t)filteredData.right);
    } else if (leftWall) {
        // Only left wall: maintain distance to left wall
        return (float)((int32_t)filteredData.left - (int32_t)leftNominal) * 1.5f;
    } else if (rightWall) {
        // Only right wall: maintain distance to right wall
        return (float)((int32_t)rightNominal - (int32_t)filteredData.right) * 1.5f;
    }
    // No side walls
    return 0.0f;
}

// Trigonometric Optical Angle Error:
// Mengukur kemiringan sudut robot (theta) terhadap lorong dinding secara mandiri TANPA IMU.
// Sifat trigonometri:
// (d_FL - d_FR) - (d_L - d_R) = 2 * (L_front - L_side) * sin(theta)
// Pergeseran posisi lateral (x) tereliminasi 100%, menyisakan murni nilai rotasi theta!
// Error > 0: Robot miring ke KANAN (CW) -> perlu putar ke KIRI (CCW)
// Error < 0: Robot miring ke KIRI (CCW) -> perlu putar ke KANAN (CW)
float Sensors::getAngleError() {
    if (!hasWallLeft() || !hasWallRight()) {
        return 0.0f; // Butuh kedua dinding samping agar komparasi trigonometri valid
    }

    // Selisih sensor serong depan (L_front ~ +20mm dari pusat)
    float diffFront = (float)filteredData.frontRight - (float)filteredData.frontLeft;

    // Selisih sensor samping 90 derajat (L_side ~ -58mm di dekat as roda)
    float diffSide = (float)filteredData.right - (float)filteredData.left;

    // Nilai murni kemiringan sudut
    return (diffFront - diffSide);
}

void Sensors::calibrateThresholds() {
    // Kumpulkan 50 sampel di sel saat ini (misal sel Start (0,0))
    flushFilter();
    uint32_t sumL = 0, sumR = 0, sumFC = 0;
    for (int i = 0; i < 50; i++) {
        update();
        sumL += filteredData.left;
        sumR += filteredData.right;
        sumFC += filteredData.frontCenter;
        delay(20);
    }
    uint16_t avgL = (uint16_t)(sumL / 50);
    uint16_t avgR = (uint16_t)(sumR / 50);
    uint16_t avgFC = (uint16_t)(sumFC / 50);

    // Update nominal samping hanya jika benar-benar ada dinding fisik di sisi tersebut
    if (avgL > DEFAULT_WALL_SIDE_THRESHOLD) leftNominal = avgL;
    if (avgR > DEFAULT_WALL_SIDE_THRESHOLD) rightNominal = avgR;

    // Threshold samping: jangan pernah turun di bawah DEFAULT_WALL_SIDE_THRESHOLD agar kebal cahaya ruangan
    if (avgL > DEFAULT_WALL_SIDE_THRESHOLD && avgR > DEFAULT_WALL_SIDE_THRESHOLD) {
        uint16_t calcSide = (uint16_t)(((uint32_t)avgL + avgR) / 4);
        sideThreshold = constrain(calcSide, (uint16_t)DEFAULT_WALL_SIDE_THRESHOLD, (uint16_t)1200);
    } else {
        sideThreshold = DEFAULT_WALL_SIDE_THRESHOLD;
    }

    // Threshold depan:
    // - Jika di depan terbuka (umumnya di sel Start (0,0)), avgFC adalah cahaya ambient -> adaptasi naik jika ruangan sangat terang
    // - Jika ada dinding fisik di depan saat kalibrasi, ambil setengahnya namun tetap >= DEFAULT_WALL_FRONT_THRESHOLD
    if (avgFC <= DEFAULT_WALL_FRONT_THRESHOLD) {
        uint16_t adapted = (uint16_t)(avgFC + 200);
        frontThreshold = constrain(adapted, (uint16_t)DEFAULT_WALL_FRONT_THRESHOLD, (uint16_t)1000);
    } else {
        uint16_t calcFront = avgFC / 2;
        frontThreshold = constrain(calcFront, (uint16_t)DEFAULT_WALL_FRONT_THRESHOLD, (uint16_t)1200);
    }
}

void Sensors::setThresholds(uint16_t frontThresh, uint16_t sideThresh) {
    frontThreshold = frontThresh;
    sideThreshold = sideThresh;
}

void Sensors::calibrateAmbient(uint16_t sampleCount) {
    if (sampleCount < 10) sampleCount = 10;
    flushFilter();
    uint32_t sumL = 0, sumR = 0, sumFC = 0;
    for (uint16_t i = 0; i < sampleCount; i++) {
        update();
        sumL += filteredData.left;
        sumR += filteredData.right;
        sumFC += filteredData.frontCenter;
        delay(6);
    }
    uint16_t avgL = (uint16_t)(sumL / sampleCount);
    uint16_t avgR = (uint16_t)(sumR / sampleCount);
    uint16_t avgFC = (uint16_t)(sumFC / sampleCount);

    // Hanya update nominal jika robot memang berada di samping dinding (ADC > sideThreshold)
    if (avgL > DEFAULT_WALL_SIDE_THRESHOLD) leftNominal = avgL;
    if (avgR > DEFAULT_WALL_SIDE_THRESHOLD) rightNominal = avgR;

    sideThreshold = DEFAULT_WALL_SIDE_THRESHOLD;
    // Adaptasi ke atas jika cahaya ambient di sel Start lebih tinggi dari normal,
    // namun tidak pernah diturunkan di bawah DEFAULT_WALL_FRONT_THRESHOLD (650 ADC)
    if (avgFC <= DEFAULT_WALL_FRONT_THRESHOLD) {
        uint16_t adapted = (uint16_t)(avgFC + 200);
        frontThreshold = constrain(adapted, (uint16_t)DEFAULT_WALL_FRONT_THRESHOLD, (uint16_t)1000);
    } else {
        frontThreshold = DEFAULT_WALL_FRONT_THRESHOLD;
    }
}

uint16_t Sensors::getSideThreshold() { return sideThreshold; }
uint16_t Sensors::getFrontThreshold() { return frontThreshold; }
uint16_t Sensors::getLeftNominal() { return leftNominal; }
uint16_t Sensors::getRightNominal() { return rightNominal; }
