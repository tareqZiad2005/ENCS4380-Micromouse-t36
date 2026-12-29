#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include "robot_config.h"
#include "ToF.h"
#if MM_RADIOS_ENABLED
#include <BluetoothSerial.h>
#if !defined(CONFIG_IDF_TARGET_ESP32)
#error "BluetoothSerial requires the original ESP32 (ESP32-WROOM-32). Select ESP32 Dev Module, not ESP32-C3."
#endif
BluetoothSerial SerialBT;
#endif
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "mm_internal.h"

static uint32_t g_t0 = 0;
static bool g_motorReady = false;
static bool g_encoderReady = false;
static bool g_gyroReady = false;
static bool g_tofReady = false;
static bool g_halInitialized = false;
static ThreeToF g_tofSensors;
static uint8_t g_mpuAddress = MPU6050_ADDRESS;
static float g_gyroBiasRawZ = 0.0f;
static float g_gyroTurnDeltaNativeDeg = 0.0f;
static float g_gyroLastRateDps = 0.0f;
static uint32_t g_gyroLastSampleUs = 0;
static uint32_t g_gyroTurnSamples = 0;
static uint32_t g_gyroTurnReadErrors = 0;
#if MM_RADIOS_ENABLED
static bool g_bluetoothReady = false;
#endif

static volatile uint32_t g_leftEncoderTicks = 0;
static volatile uint32_t g_rightEncoderTicks = 0;
static portMUX_TYPE g_encoderMux = portMUX_INITIALIZER_UNLOCKED;

static constexpr float PI_F = 3.14159265358979323846f;

static bool initGyro();
static bool initToFSensors();
static bool readMpuGyroZRaw(int16_t &rawZ);
static void resetTurnGyroAccumulator();
static void sampleTurnGyro();
static void sampleGyroDuringBrakeSettle();
static bool calibrationAbortRequested();

static void IRAM_ATTR leftEncoderISR()
{
    portENTER_CRITICAL_ISR(&g_encoderMux);
    ++g_leftEncoderTicks;
    portEXIT_CRITICAL_ISR(&g_encoderMux);
}

static void IRAM_ATTR rightEncoderISR()
{
    portENTER_CRITICAL_ISR(&g_encoderMux);
    ++g_rightEncoderTicks;
    portEXIT_CRITICAL_ISR(&g_encoderMux);
}

static void readEncoderCounts(uint32_t &left, uint32_t &right)
{
    portENTER_CRITICAL(&g_encoderMux);
    left = g_leftEncoderTicks;
    right = g_rightEncoderTicks;
    portEXIT_CRITICAL(&g_encoderMux);
}

static void resetEncoderCounts()
{
    portENTER_CRITICAL(&g_encoderMux);
    g_leftEncoderTicks = 0;
    g_rightEncoderTicks = 0;
    portEXIT_CRITICAL(&g_encoderMux);
}

static void coastLeft()
{
    ledcWrite(PIN_MOTOR_L_IN1, 0);
    ledcWrite(PIN_MOTOR_L_IN2, 0);
}

static void coastRight()
{
    ledcWrite(PIN_MOTOR_R_IN1, 0);
    ledcWrite(PIN_MOTOR_R_IN2, 0);
}

static void coastMotors()
{
    if (!g_motorReady) return;
    coastLeft();
    coastRight();
}

static void brakeLeft()
{
    if (!g_motorReady) return;

    ledcWrite(PIN_MOTOR_L_IN1, 255);
    ledcWrite(PIN_MOTOR_L_IN2, 255);
}

static void brakeRight()
{
    if (!g_motorReady) return;
    ledcWrite(PIN_MOTOR_R_IN1, 255);
    ledcWrite(PIN_MOTOR_R_IN2, 255);
}

static void brakeMotors()
{
    if (!g_motorReady) return;
    brakeLeft();
    brakeRight();
}

static void setLeftMotor(int command)
{
    if (!g_motorReady) return;
    if (command > 255) command = 255;
    if (command < -255) command = -255;

    coastLeft();
    if (command > 0) {
        ledcWrite(PIN_MOTOR_L_IN1, (uint32_t)command);
    } else if (command < 0) {
        ledcWrite(PIN_MOTOR_L_IN2, (uint32_t)(-command));
    }
}

static void setRightMotor(int command)
{
    if (!g_motorReady) return;
    if (command > 255) command = 255;
    if (command < -255) command = -255;

    coastRight();
    if (command > 0) {
        ledcWrite(PIN_MOTOR_R_IN1, (uint32_t)command);
    } else if (command < 0) {
        ledcWrite(PIN_MOTOR_R_IN2, (uint32_t)(-command));
    }
}

static bool initMotors()
{
    pinMode(PIN_MOTOR_L_IN1, OUTPUT);
    pinMode(PIN_MOTOR_L_IN2, OUTPUT);
    pinMode(PIN_MOTOR_R_IN1, OUTPUT);
    pinMode(PIN_MOTOR_R_IN2, OUTPUT);

    digitalWrite(PIN_MOTOR_L_IN1, LOW);
    digitalWrite(PIN_MOTOR_L_IN2, LOW);
    digitalWrite(PIN_MOTOR_R_IN1, LOW);
    digitalWrite(PIN_MOTOR_R_IN2, LOW);

    const bool l1 = ledcAttach(PIN_MOTOR_L_IN1, MOTOR_PWM_FREQUENCY, MOTOR_PWM_RESOLUTION);
    const bool l2 = ledcAttach(PIN_MOTOR_L_IN2, MOTOR_PWM_FREQUENCY, MOTOR_PWM_RESOLUTION);
    const bool r1 = ledcAttach(PIN_MOTOR_R_IN1, MOTOR_PWM_FREQUENCY, MOTOR_PWM_RESOLUTION);
    const bool r2 = ledcAttach(PIN_MOTOR_R_IN2, MOTOR_PWM_FREQUENCY, MOTOR_PWM_RESOLUTION);

    g_motorReady = l1 && l2 && r1 && r2;
    if (g_motorReady) coastMotors();
    return g_motorReady;
}

static bool initEncoders()
{
    pinMode(PIN_ENC_L_A, INPUT_PULLUP);
    pinMode(PIN_ENC_L_B, INPUT_PULLUP);
    pinMode(PIN_ENC_R_A, INPUT_PULLUP);
    pinMode(PIN_ENC_R_B, INPUT_PULLUP);

    resetEncoderCounts();
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), leftEncoderISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), rightEncoderISR, CHANGE);
    g_encoderReady = true;
    return g_encoderReady;
}

static bool initToFSensors()
{
    g_tofReady = g_tofSensors.begin();
    return g_tofReady;
}

extern "C" void mm__write_line(const char *line)
{
    if (line == nullptr) return;
    Serial.println(line);
#if MM_RADIOS_ENABLED
    if (g_bluetoothReady && SerialBT.hasClient()) {
        SerialBT.println(line);
    }
#endif
}

extern "C" void mm_begin(const char *team_id)
{
    if (g_halInitialized) {
        mm_log("mm_begin: HAL already initialized; keeping current hardware state");
        return;
    }

    Serial.begin(115200);
    delay(250);

#if MM_RADIOS_ENABLED
    WiFi.mode(WIFI_OFF);
    g_bluetoothReady = static_cast<bool>(SerialBT.begin(BLUETOOTH_DEVICE_NAME));
    if (g_bluetoothReady) {
        Serial.printf("Bluetooth ready: %s\n", BLUETOOTH_DEVICE_NAME);
    } else {
        Serial.println("ERROR: BluetoothSerial could not start.");
    }
#else
    WiFi.mode(WIFI_OFF);
    btStop();
#endif

    const bool motorsOK = initMotors();
    const bool encodersOK = initEncoders();
    const bool tofOK = initToFSensors();
    const bool gyroOK = initGyro();

    mm_maze_t maze = mm_maze();
    g_t0 = millis();
    mm__common_begin(team_id, "esp32", maze);

    mm_log("T36 ESP32 HAL: motors=%s, encoders=%s, ToF sensors=%s, MPU6050 gyro=%s",
           motorsOK ? "READY" : "FAILED",
           encodersOK ? "READY" : "FAILED",
           tofOK ? "READY" : "FAILED",
           gyroOK ? "READY" : "NOT READY");
    if (!tofOK) {
        mm_log("ToF initialization failed at sensor index %d (0=left, 1=front, 2=right)",
               g_tofSensors.failedIndex);
    }
    if (gyroOK) {
        mm_log("MPU6050: address=0x%02X; Z bias=%.2f raw; scale=%.1f LSB/(deg/s); GYRO_CW_SIGN=%d",
               (unsigned int)g_mpuAddress,
               (double)g_gyroBiasRawZ,
               (double)MPU6050_GYRO_LSB_PER_DPS,
               GYRO_CW_SIGN);
    } else {
        mm_log("MPU6050: gyro diagnostics unavailable; encoder turns can still run");
    }
    mm_log("Turn calibration: TRACK_WIDTH_MM=%.2f mm (selected working value)",
           (double)TRACK_WIDTH_MM);
    mm_log("Encoder scales: left %.5f ticks/mm, right %.5f ticks/mm",
           (double)TICKS_PER_MM_LEFT, (double)TICKS_PER_MM_RIGHT);
    mm_log("Turn PWM: fast=%d, slow=%d, slowdown remaining=%.1f mm",
           TURN_FAST_PWM, TURN_SLOW_PWM, (double)TURN_SLOW_REMAINING_MM);
    mm_log("Forward PWM: fast=%d, slow=%d, cell=%.1f mm",
           FORWARD_FAST_PWM, FORWARD_SLOW_PWM, (double)CELL_MM);
    mm_log("ToF thresholds (provisional): left<=%.0f mm corrected, front<=%.0f mm, right<=%.0f mm corrected",
           (double)WALL_LEFT_MM, (double)WALL_FRONT_MM, (double)WALL_RIGHT_MM);
    g_halInitialized = true;
}

extern "C" void mm_bluetooth_stop(void)
{
#if MM_RADIOS_ENABLED
    if (g_bluetoothReady) {
        SerialBT.end();
        g_bluetoothReady = false;
    }
    btStop();
#endif
    WiFi.mode(WIFI_OFF);
}

extern "C" mm_maze_t mm_maze(void)
{
    mm_maze_t m;
    m.width = MAZE_WIDTH;
    m.height = MAZE_HEIGHT;
    m.goal_x0 = GOAL_X0;
    m.goal_y0 = GOAL_Y0;
    m.goal_x1 = GOAL_X1;
    m.goal_y1 = GOAL_Y1;
    return m;
}

extern "C" uint32_t mm_millis(void)
{
    return millis() - g_t0;
}

extern "C" uint8_t mm_sense(void)
{
    if (!g_tofReady) {
        mm_log("mm_sense: ToF subsystem is not ready; treating all directions as blocked");
        return MM_SEE_LEFT | MM_SEE_FRONT | MM_SEE_RIGHT;
    }

    uint32_t lastSequence[3] = {
        g_tofSensors.r[0].seq, g_tofSensors.r[1].seq, g_tofSensors.r[2].seq
    };
    uint32_t sums[3] = {0, 0, 0};
    uint8_t samples[3] = {0, 0, 0};
    uint8_t wallVotes[3] = {0, 0, 0};
    const uint32_t startedAt = millis();

    while ((uint32_t)(millis() - startedAt) < TOF_SENSE_TIMEOUT_MS) {
        const uint32_t now = millis();
        g_tofSensors.poll(now);

        for (int i = 0; i < 3; ++i) {
            const wc::Range &range = g_tofSensors.r[i];
            if (range.seq != lastSequence[i]) {
                lastSequence[i] = range.seq;

                if (range.fresh(now) && range.mm > 0 && samples[i] < TOF_SENSE_AVERAGE_COUNT) {
                    sums[i] += range.mm;
                    bool sampleHasWall = false;
                    if (range.mm < 2000U) {
                        if (i == 0) {
                            sampleHasWall = ((float)range.mm - TOF_LEFT_BIAS_MM) <= WALL_LEFT_MM;
                        } else if (i == 1) {
                            sampleHasWall = range.mm <= WALL_FRONT_MM;
                        } else {
                            sampleHasWall = ((float)range.mm - TOF_RIGHT_BIAS_MM) <= WALL_RIGHT_MM;
                        }
                    }
                    if (sampleHasWall) ++wallVotes[i];
                    ++samples[i];
                }
            }
        }

        if (samples[0] >= TOF_SENSE_AVERAGE_COUNT &&
            samples[1] >= TOF_SENSE_AVERAGE_COUNT &&
            samples[2] >= TOF_SENSE_AVERAGE_COUNT) {
            break;
        }
        delay(1);
    }

    uint8_t result = 0;
    float average[3] = {0.0f, 0.0f, 0.0f};
    bool valid[3] = {false, false, false};
    for (int i = 0; i < 3; ++i) {
        if (samples[i] >= TOF_SENSE_AVERAGE_COUNT) {
            average[i] = (float)sums[i] / (float)samples[i];
            valid[i] = true;
        }
    }

    bool leftWall = !valid[0];
    bool frontWall = !valid[1];
    bool rightWall = !valid[2];

    if (valid[0]) leftWall = wallVotes[0] >= 2;
    if (valid[1]) frontWall = wallVotes[1] >= 2;
    if (valid[2]) rightWall = wallVotes[2] >= 2;

    if (leftWall) result |= MM_SEE_LEFT;
    if (frontWall) result |= MM_SEE_FRONT;
    if (rightWall) result |= MM_SEE_RIGHT;

    mm_log("mm_sense: raw_avg L=%.1f F=%.1f R=%.1f mm; samples=%u/%u/%u; walls L=%d F=%d R=%d",
           (double)average[0], (double)average[1], (double)average[2],
           samples[0], samples[1], samples[2],
           leftWall ? 1 : 0, frontWall ? 1 : 0, rightWall ? 1 : 0);
    return result;
}

static mm_status_t forwardOneCell()
{
    const uint32_t targetLeft = (uint32_t)lroundf(CELL_MM * TICKS_PER_MM_LEFT);
    const uint32_t targetRight = (uint32_t)lroundf(CELL_MM * TICKS_PER_MM_RIGHT);
    if (targetLeft == 0 || targetRight == 0) {
        mm_log("mm_forward: invalid encoder target; check CELL_MM and ticks/mm calibration");
        brakeMotors();
        return MM_FAULT;
    }

    brakeMotors();
    delay(80);
    uint32_t startLeft = 0, startRight = 0;
    readEncoderCounts(startLeft, startRight);

    uint32_t previousLeft = startLeft;
    uint32_t previousRight = startRight;
    uint32_t lastControlAt = millis();
    uint32_t lastLeftProgressAt = lastControlAt;
    uint32_t lastRightProgressAt = lastControlAt;
    uint32_t lastLeftCount = startLeft;
    uint32_t lastRightCount = startRight;
    const uint32_t startedAt = lastControlAt;

    float leftSpeed = 0.0f;
    float rightSpeed = 0.0f;
    float wheelIntegral = 0.0f;
    bool speedFilterReady = false;
    bool leftDone = false;
    bool rightDone = false;
    int appliedLeft = 0;
    int appliedRight = 0;

    setLeftMotor(FORWARD_FAST_PWM);
    setRightMotor(FORWARD_FAST_PWM);
    appliedLeft = FORWARD_FAST_PWM;
    appliedRight = FORWARD_FAST_PWM;

    while (!leftDone || !rightDone) {
        const uint32_t now = millis();
        uint32_t currentLeft = 0, currentRight = 0;
        readEncoderCounts(currentLeft, currentRight);

        const uint32_t leftTicks = currentLeft - startLeft;
        const uint32_t rightTicks = currentRight - startRight;

        if (currentLeft != lastLeftCount) {
            lastLeftCount = currentLeft;
            lastLeftProgressAt = now;
        }
        if (currentRight != lastRightCount) {
            lastRightCount = currentRight;
            lastRightProgressAt = now;
        }

        if ((uint32_t)(now - startedAt) > FORWARD_TIMEOUT_PER_CELL_MS) {
            mm_log("mm_forward: FAULT - timeout; L=%lu/%lu R=%lu/%lu ticks",
                   (unsigned long)leftTicks, (unsigned long)targetLeft,
                   (unsigned long)rightTicks, (unsigned long)targetRight);
            brakeMotors();
            return MM_FAULT;
        }
        if (!leftDone && (uint32_t)(now - lastLeftProgressAt) > FORWARD_STALL_TIMEOUT_MS) {
            mm_log("mm_forward: FAULT - left encoder stalled at %lu/%lu ticks",
                   (unsigned long)leftTicks, (unsigned long)targetLeft);
            brakeMotors();
            return MM_FAULT;
        }
        if (!rightDone && (uint32_t)(now - lastRightProgressAt) > FORWARD_STALL_TIMEOUT_MS) {
            mm_log("mm_forward: FAULT - right encoder stalled at %lu/%lu ticks",
                   (unsigned long)rightTicks, (unsigned long)targetRight);
            brakeMotors();
            return MM_FAULT;
        }

        if (!leftDone && leftTicks >= targetLeft) {
            brakeLeft();
            leftDone = true;
            appliedLeft = 0;
        }
        if (!rightDone && rightTicks >= targetRight) {
            brakeRight();
            rightDone = true;
            appliedRight = 0;
        }

        if (!leftDone || !rightDone) {
            const uint32_t elapsedMs = (uint32_t)(now - lastControlAt);
            if (elapsedMs >= FORWARD_CONTROL_INTERVAL_MS) {
                const float dt = (float)elapsedMs * 0.001f;
                const uint32_t deltaLeft = currentLeft - previousLeft;
                const uint32_t deltaRight = currentRight - previousRight;
                previousLeft = currentLeft;
                previousRight = currentRight;
                lastControlAt = now;

                const float measuredLeft = ((float)deltaLeft / TICKS_PER_MM_LEFT) / dt;
                const float measuredRight = ((float)deltaRight / TICKS_PER_MM_RIGHT) / dt;
                if (!speedFilterReady) {
                    leftSpeed = measuredLeft;
                    rightSpeed = measuredRight;
                    speedFilterReady = true;
                } else {
                    leftSpeed = 0.35f * measuredLeft + 0.65f * leftSpeed;
                    rightSpeed = 0.35f * measuredRight + 0.65f * rightSpeed;
                }

                const float speedError = leftSpeed - rightSpeed;
                const float integralLimit = (FORWARD_WHEEL_KI > 0.0001f)
                    ? (FORWARD_MAX_PI_CORRECTION_PWM / FORWARD_WHEEL_KI) : 0.0f;
                if (FORWARD_WHEEL_KI > 0.0001f) {
                    wheelIntegral += speedError * dt;
                    if (wheelIntegral > integralLimit) wheelIntegral = integralLimit;
                    if (wheelIntegral < -integralLimit) wheelIntegral = -integralLimit;
                } else {
                    wheelIntegral = 0.0f;
                }
                float correction = FORWARD_WHEEL_KP * speedError +
                                   FORWARD_WHEEL_KI * wheelIntegral;
                if (correction > FORWARD_MAX_PI_CORRECTION_PWM)
                    correction = FORWARD_MAX_PI_CORRECTION_PWM;
                if (correction < -FORWARD_MAX_PI_CORRECTION_PWM)
                    correction = -FORWARD_MAX_PI_CORRECTION_PWM;

                const float leftRemainingMm = (float)(targetLeft - (leftTicks > targetLeft ? targetLeft : leftTicks)) /
                                               TICKS_PER_MM_LEFT;
                const float rightRemainingTicks =
                    (float)(targetRight - (rightTicks > targetRight ? targetRight : rightTicks));
                const float rightRemainingMm = rightRemainingTicks / TICKS_PER_MM_RIGHT;
                const int leftBase = (leftRemainingMm <= FORWARD_SLOW_REMAINING_MM)
                    ? FORWARD_SLOW_PWM : FORWARD_FAST_PWM;
                const int rightBase = (rightRemainingMm <= FORWARD_SLOW_REMAINING_MM)
                    ? FORWARD_SLOW_PWM : FORWARD_FAST_PWM;

                if (!leftDone) {
                    int command = (int)lroundf((float)leftBase - correction);
                    if (command < FORWARD_MIN_PWM) command = FORWARD_MIN_PWM;
                    if (command > 255) command = 255;
                    if (command != appliedLeft) {
                        setLeftMotor(command);
                        appliedLeft = command;
                    }
                }
                if (!rightDone) {
                    int command = (int)lroundf((float)rightBase + correction);
                    if (command < FORWARD_MIN_PWM) command = FORWARD_MIN_PWM;
                    if (command > 255) command = 255;
                    if (command != appliedRight) {
                        setRightMotor(command);
                        appliedRight = command;
                    }
                }
            }
        }
        delay(2);
    }

    brakeMotors();
    delay(FORWARD_BRAKE_SETTLE_MS);
    uint32_t finalLeft = 0, finalRight = 0;
    readEncoderCounts(finalLeft, finalRight);
    const float leftMm = (float)(finalLeft - startLeft) / TICKS_PER_MM_LEFT;
    const float rightMm = (float)(finalRight - startRight) / TICKS_PER_MM_RIGHT;
    mm_log("mm_forward: cell complete; L=%.1f mm, R=%.1f mm, target=%.1f mm",
           (double)leftMm, (double)rightMm, (double)CELL_MM);
    return MM_OK;
}

extern "C" mm_status_t mm_forward(int cells)
{
    if (!g_motorReady || !g_encoderReady) {
        mm_log("mm_forward: FAULT - motor or encoder initialization failed");
        brakeMotors();
        return MM_FAULT;
    }
    if (cells <= 0) {
        mm_log("mm_forward: FAULT - cells must be greater than zero");
        brakeMotors();
        return MM_FAULT;
    }
    if (!(CELL_MM > 0.0f) || !(TICKS_PER_MM_LEFT > 0.0f) ||
        !(TICKS_PER_MM_RIGHT > 0.0f)) {
        mm_log("mm_forward: FAULT - invalid cell or encoder calibration constants");
        brakeMotors();
        return MM_FAULT;
    }

    for (int cell = 0; cell < cells; ++cell) {

        const uint8_t walls = mm_sense();
        if (walls & MM_SEE_FRONT) {
            mm_log("mm_forward: BLOCKED before cell %d/%d; front wall detected", cell + 1, cells);
            brakeMotors();
            return (cell == 0) ? MM_BLOCKED : MM_FAULT;
        }

        const mm_status_t status = forwardOneCell();
        if (status != MM_OK) return MM_FAULT;
    }
    return MM_OK;
}

extern "C" mm_status_t mm_turn(int quarter_turns)
{
    if (!g_motorReady || !g_encoderReady) {
        mm_log("mm_turn: FAULT - motor or encoder initialization failed");
        brakeMotors();
        return MM_FAULT;
    }

    int turnUnits = 0;
    bool clockwise = true;

    if (quarter_turns == 1) {
        turnUnits = 1;
        clockwise = true;
    } else if (quarter_turns == -1) {
        turnUnits = 1;
        clockwise = false;
    } else if (quarter_turns == 2) {
        turnUnits = 2;
        clockwise = true;
    } else {
        mm_log("mm_turn: FAULT - argument must be +1, -1, or 2");
        brakeMotors();
        return MM_FAULT;
    }

    if (!(TRACK_WIDTH_MM > 0.0f) ||
        !(TICKS_PER_MM_LEFT > 0.0f) ||
        !(TICKS_PER_MM_RIGHT > 0.0f)) {
        mm_log("mm_turn: FAULT - set TRACK_WIDTH_MM and both TICKS_PER_MM values");
        brakeMotors();
        return MM_FAULT;
    }

    const float angleDeg = 90.0f * (float)turnUnits;
    const float wheelTravelMm = PI_F * TRACK_WIDTH_MM * angleDeg / 360.0f;
    const uint32_t targetLeftTicks = (uint32_t)lroundf(wheelTravelMm * TICKS_PER_MM_LEFT);
    const uint32_t targetRightTicks = (uint32_t)lroundf(wheelTravelMm * TICKS_PER_MM_RIGHT);

    if (targetLeftTicks == 0 || targetRightTicks == 0) {
        mm_log("mm_turn: FAULT - calculated encoder target is zero");
        brakeMotors();
        return MM_FAULT;
    }

    brakeMotors();
    delay(100);
    uint32_t settledLeft = 0, settledRight = 0;
    readEncoderCounts(settledLeft, settledRight);
    coastMotors();
    delay(40);

    uint32_t startLeft = 0, startRight = 0;
    readEncoderCounts(startLeft, startRight);

    const int leftDirection = clockwise ? 1 : -1;
    const int rightDirection = -leftDirection;

    resetTurnGyroAccumulator();

    bool leftDone = false;
    bool rightDone = false;
    int appliedLeftPWM = 0;
    int appliedRightPWM = 0;

    uint32_t lastLeftProgressAt = millis();
    uint32_t lastRightProgressAt = millis();
    uint32_t lastLeftCount = startLeft;
    uint32_t lastRightCount = startRight;
    const uint32_t startedAt = millis();
    const uint32_t timeoutMs = TURN_TIMEOUT_PER_90_MS * (uint32_t)turnUnits;

    mm_log("mm_turn: %s %d deg; wheel target=%.2f mm; encoder targets L=%lu R=%lu",
           clockwise ? "CW" : "CCW", (int)angleDeg,
           (double)wheelTravelMm,
           (unsigned long)targetLeftTicks,
           (unsigned long)targetRightTicks);

    setLeftMotor(leftDirection * TURN_FAST_PWM);
    setRightMotor(rightDirection * TURN_FAST_PWM);
    appliedLeftPWM = leftDirection * TURN_FAST_PWM;
    appliedRightPWM = rightDirection * TURN_FAST_PWM;

    while (!leftDone || !rightDone) {
        sampleTurnGyro();
        const uint32_t now = millis();
        uint32_t currentLeft = 0, currentRight = 0;
        readEncoderCounts(currentLeft, currentRight);

        const uint32_t leftTicks = currentLeft - startLeft;
        const uint32_t rightTicks = currentRight - startRight;

        if (currentLeft != lastLeftCount) {
            lastLeftCount = currentLeft;
            lastLeftProgressAt = now;
        }
        if (currentRight != lastRightCount) {
            lastRightCount = currentRight;
            lastRightProgressAt = now;
        }

        if ((uint32_t)(now - startedAt) > timeoutMs) {
            mm_log("mm_turn: FAULT - overall timeout; L=%lu/%lu R=%lu/%lu ticks",
                   (unsigned long)leftTicks, (unsigned long)targetLeftTicks,
                   (unsigned long)rightTicks, (unsigned long)targetRightTicks);
            brakeMotors();
            sampleGyroDuringBrakeSettle();
            mm_log("mm_turn: gyro at abort: native_delta=%+.2f deg, abs=%.2f deg, samples=%lu, errors=%lu",
                   (double)g_gyroTurnDeltaNativeDeg,
                   (double)fabsf(g_gyroTurnDeltaNativeDeg),
                   (unsigned long)g_gyroTurnSamples,
                   (unsigned long)g_gyroTurnReadErrors);
            return MM_FAULT;
        }

        if (!leftDone && (uint32_t)(now - lastLeftProgressAt) > TURN_STALL_TIMEOUT_MS) {
            mm_log("mm_turn: FAULT - LEFT encoder stalled at %lu/%lu ticks",
                   (unsigned long)leftTicks, (unsigned long)targetLeftTicks);
            brakeMotors();
            sampleGyroDuringBrakeSettle();
            mm_log("mm_turn: gyro at abort: native_delta=%+.2f deg, abs=%.2f deg, samples=%lu, errors=%lu",
                   (double)g_gyroTurnDeltaNativeDeg,
                   (double)fabsf(g_gyroTurnDeltaNativeDeg),
                   (unsigned long)g_gyroTurnSamples,
                   (unsigned long)g_gyroTurnReadErrors);
            return MM_FAULT;
        }
        if (!rightDone && (uint32_t)(now - lastRightProgressAt) > TURN_STALL_TIMEOUT_MS) {
            mm_log("mm_turn: FAULT - RIGHT encoder stalled at %lu/%lu ticks",
                   (unsigned long)rightTicks, (unsigned long)targetRightTicks);
            brakeMotors();
            sampleGyroDuringBrakeSettle();
            mm_log("mm_turn: gyro at abort: native_delta=%+.2f deg, abs=%.2f deg, samples=%lu, errors=%lu",
                   (double)g_gyroTurnDeltaNativeDeg,
                   (double)fabsf(g_gyroTurnDeltaNativeDeg),
                   (unsigned long)g_gyroTurnSamples,
                   (unsigned long)g_gyroTurnReadErrors);
            return MM_FAULT;
        }

        if (!leftDone) {
            if (leftTicks >= targetLeftTicks) {
                brakeLeft();
                leftDone = true;
                appliedLeftPWM = 0;
                mm_log("mm_turn: left wheel reached target (%lu ticks)",
                       (unsigned long)leftTicks);
            } else {
                const float remainingMm = (float)(targetLeftTicks - leftTicks) / TICKS_PER_MM_LEFT;
                const int pwm = (remainingMm <= TURN_SLOW_REMAINING_MM)
                              ? TURN_SLOW_PWM : TURN_FAST_PWM;
                const int command = leftDirection * pwm;
                if (command != appliedLeftPWM) {
                    setLeftMotor(command);
                    appliedLeftPWM = command;
                }
            }
        }

        if (!rightDone) {
            if (rightTicks >= targetRightTicks) {
                brakeRight();
                rightDone = true;
                appliedRightPWM = 0;
                mm_log("mm_turn: right wheel reached target (%lu ticks)",
                       (unsigned long)rightTicks);
            } else {
                const float remainingMm = (float)(targetRightTicks - rightTicks) / TICKS_PER_MM_RIGHT;
                const int pwm = (remainingMm <= TURN_SLOW_REMAINING_MM)
                              ? TURN_SLOW_PWM : TURN_FAST_PWM;
                const int command = rightDirection * pwm;
                if (command != appliedRightPWM) {
                    setRightMotor(command);
                    appliedRightPWM = command;
                }
            }
        }

        delay(2);
    }

    brakeMotors();
    sampleGyroDuringBrakeSettle();

    uint32_t finalLeft = 0, finalRight = 0;
    readEncoderCounts(finalLeft, finalRight);
    const uint32_t actualLeftTicks = finalLeft - startLeft;
    const uint32_t actualRightTicks = finalRight - startRight;
    const float actualLeftMm = (float)actualLeftTicks / TICKS_PER_MM_LEFT;
    const float actualRightMm = (float)actualRightTicks / TICKS_PER_MM_RIGHT;

    mm_log("mm_turn: DONE %s %d deg; target wheel travel=%.2f mm; actual L=%.2f mm (%lu ticks), R=%.2f mm (%lu ticks)",
           clockwise ? "CW" : "CCW", (int)angleDeg, (double)wheelTravelMm,
           (double)actualLeftMm, (unsigned long)actualLeftTicks,
           (double)actualRightMm, (unsigned long)actualRightTicks);

    if (g_gyroReady && g_gyroTurnSamples > 0) {
        const float nativeDelta = g_gyroTurnDeltaNativeDeg;
        const float measuredAngle = fabsf(nativeDelta);
        const float angularOvershoot = measuredAngle - angleDeg;
        const float cwPositiveDelta = nativeDelta * GYRO_CW_SIGN;
        const bool directionMatches = clockwise ? (cwPositiveDelta > 0.0f)
                                                : (cwPositiveDelta < 0.0f);
        mm_log("TURN GYRO: target_angle=%.2f deg; actual_angle=%.2f deg; angular_overshoot=%+.2f deg",
               (double)angleDeg, (double)measuredAngle, (double)angularOvershoot);
        mm_log("TURN GYRO DEBUG: native_delta=%+.2f deg; "
               "CW-positive_delta=%+.2f deg; expected_direction=%s; "
               "samples=%lu; read_errors=%lu; last_rate=%+.2f deg/s",
               (double)nativeDelta,
               (double)cwPositiveDelta,
               directionMatches
                   ? "YES"
                   : (measuredAngle < GYRO_MIN_VALID_TURN_DEG
                          ? "NO_GYRO_MOTION"
                          : "OPPOSITE_SIGN_CHECK_GYRO_CW_SIGN"),
               (unsigned long)g_gyroTurnSamples,
               (unsigned long)g_gyroTurnReadErrors,
               (double)g_gyroLastRateDps);
    } else {
        mm_log("TURN GYRO: UNAVAILABLE (MPU6050 not initialized or no valid samples)");
    }

    return MM_OK;
}

static bool pollAbortStream(Stream &stream, char *buffer, size_t &length)
{
    while (stream.available() > 0) {
        char c = (char)stream.read();
        if (c == '\r') continue;
        if (c == '\n') {
            buffer[length] = '\0';
            for (size_t i = 0; i < length; ++i) {
                if (buffer[i] >= 'a' && buffer[i] <= 'z') buffer[i] -= ('a' - 'A');
            }
            const bool abortRequested =
                (strcmp(buffer, "STOP") == 0) || (strcmp(buffer, "ABORT") == 0);
            length = 0;
            buffer[0] = '\0';
            if (abortRequested) return true;
        } else if (length < 15) {
            buffer[length++] = c;
        } else {
            length = 0;
            buffer[0] = '\0';
        }
    }
    return false;
}

static bool calibrationAbortRequested()
{
    static char usbBuffer[16] = {0};
    static size_t usbLength = 0;
#if MM_RADIOS_ENABLED
    static char bluetoothBuffer[16] = {0};
    static size_t bluetoothLength = 0;
    if (pollAbortStream(SerialBT, bluetoothBuffer, bluetoothLength)) return true;
#endif
    if (pollAbortStream(Serial, usbBuffer, usbLength)) return true;
    return false;
}

static void calibrationBrakeAndSettle()
{
    brakeMotors();
    const uint32_t started = millis();
    while ((uint32_t)(millis() - started) < TRACK_CAL_BRAKE_SETTLE_MS) {
        sampleTurnGyro();
        delay(3);
    }
}

extern "C" mm_status_t mm_calibrate_track(int clockwise)
{
    if (!g_motorReady || !g_encoderReady || !g_gyroReady) {
        mm_log("CAL_TRACK: FAULT - requires motors, encoders, and MPU6050 gyro READY");
        brakeMotors();
        return MM_FAULT;
    }
    if (clockwise != 1 && clockwise != -1) {
        mm_log("CAL_TRACK: FAULT - direction must be +1 (CW) or -1 (CCW)");
        brakeMotors();
        return MM_FAULT;
    }
    if (!(TRACK_WIDTH_MM > 0.0f) || !(TICKS_PER_MM_LEFT > 0.0f) ||
        !(TICKS_PER_MM_RIGHT > 0.0f) || TRACK_CAL_SPINS <= 0) {
        mm_log("CAL_TRACK: FAULT - invalid track-width, encoder scale, or spin-count configuration");
        brakeMotors();
        return MM_FAULT;
    }

    const bool isClockwise = (clockwise > 0);
    const float targetAngleDeg = 360.0f * (float)TRACK_CAL_SPINS;
    const float targetWheelTravelMm = PI_F * TRACK_WIDTH_MM * (float)TRACK_CAL_SPINS;
    const uint32_t targetLeftTicks = (uint32_t)lroundf(targetWheelTravelMm * TICKS_PER_MM_LEFT);
    const uint32_t targetRightTicks = (uint32_t)lroundf(targetWheelTravelMm * TICKS_PER_MM_RIGHT);
    if (targetLeftTicks == 0 || targetRightTicks == 0) {
        mm_log("CAL_TRACK: FAULT - calculated encoder target is zero");
        brakeMotors();
        return MM_FAULT;
    }

    brakeMotors();
    mm_log("CAL_TRACK: keep the robot completely still; recalibrating gyro bias...");
    delay(300);
    int64_t biasSum = 0;
    uint16_t biasGood = 0;
    for (uint16_t i = 0; i < GYRO_CALIBRATION_SAMPLES; ++i) {
        int16_t rawZ = 0;
        if (readMpuGyroZRaw(rawZ)) {
            biasSum += rawZ;
            ++biasGood;
        }
        delay(3);
    }
    if (biasGood < (GYRO_CALIBRATION_SAMPLES * 8U) / 10U) {
        mm_log("CAL_TRACK: FAULT - gyro bias refresh failed (%u/%u samples)",
               (unsigned)biasGood, (unsigned)GYRO_CALIBRATION_SAMPLES);
        brakeMotors();
        return MM_FAULT;
    }
    g_gyroBiasRawZ = (float)biasSum / (float)biasGood;

    resetTurnGyroAccumulator();
    uint32_t startLeft = 0, startRight = 0;
    readEncoderCounts(startLeft, startRight);

    const int leftDirection = isClockwise ? 1 : -1;
    const int rightDirection = -leftDirection;
    bool leftDone = false;
    bool rightDone = false;
    int appliedLeftPWM = leftDirection * TURN_FAST_PWM;
    int appliedRightPWM = rightDirection * TURN_FAST_PWM;
    uint32_t lastLeftCount = startLeft;
    uint32_t lastRightCount = startRight;
    uint32_t lastLeftProgressAt = millis();
    uint32_t lastRightProgressAt = millis();
    const uint32_t startedAt = millis();
    uint32_t lastReportAt = startedAt;

    mm_log("CAL_TRACK START: direction=%s; spins=%d; target angle=%.1f deg",
           isClockwise ? "CW" : "CCW", TRACK_CAL_SPINS, (double)targetAngleDeg);
    mm_log("CAL_TRACK SETUP: initial TRACK_WIDTH_MM=%.2f; target wheel travel=%.2f mm each",
           (double)TRACK_WIDTH_MM, (double)targetWheelTravelMm);
    mm_log("CAL_TRACK TARGETS: left=%lu ticks; right=%lu ticks; fast PWM=%d; slow PWM=%d",
           (unsigned long)targetLeftTicks, (unsigned long)targetRightTicks,
           TURN_FAST_PWM, TURN_SLOW_PWM);
    mm_log("CAL_TRACK SAFETY: send STOP over Bluetooth/USB to abort; keep a hand on the battery switch");

    setLeftMotor(appliedLeftPWM);
    setRightMotor(appliedRightPWM);

    while (!leftDone || !rightDone) {
        sampleTurnGyro();
        const uint32_t now = millis();
        uint32_t currentLeft = 0, currentRight = 0;
        readEncoderCounts(currentLeft, currentRight);
        const uint32_t leftTicks = currentLeft - startLeft;
        const uint32_t rightTicks = currentRight - startRight;

        if (calibrationAbortRequested()) {
            mm_log("CAL_TRACK: STOP/ABORT received; actively braking both motors");
            calibrationBrakeAndSettle();
            const float partialAngle = fabsf(g_gyroTurnDeltaNativeDeg * GYRO_CW_SIGN);
            mm_log("CAL_TRACK ABORTED: partial gyro angle=%.2f deg; L=%lu/%lu ticks; R=%lu/%lu ticks",
                   (double)partialAngle,
                   (unsigned long)leftTicks, (unsigned long)targetLeftTicks,
                   (unsigned long)rightTicks, (unsigned long)targetRightTicks);
            return MM_FAULT;
        }

        if (currentLeft != lastLeftCount) {
            lastLeftCount = currentLeft;
            lastLeftProgressAt = now;
        }
        if (currentRight != lastRightCount) {
            lastRightCount = currentRight;
            lastRightProgressAt = now;
        }

        if ((uint32_t)(now - startedAt) > TRACK_CAL_TIMEOUT_MS) {
            mm_log("CAL_TRACK: FAULT - five-minute overall timeout; L=%lu/%lu R=%lu/%lu ticks",
                   (unsigned long)leftTicks, (unsigned long)targetLeftTicks,
                   (unsigned long)rightTicks, (unsigned long)targetRightTicks);
            calibrationBrakeAndSettle();
            return MM_FAULT;
        }
        if (!leftDone && (uint32_t)(now - lastLeftProgressAt) > TURN_STALL_TIMEOUT_MS) {
            mm_log("CAL_TRACK: FAULT - LEFT encoder stalled at %lu/%lu ticks",
                   (unsigned long)leftTicks, (unsigned long)targetLeftTicks);
            calibrationBrakeAndSettle();
            return MM_FAULT;
        }
        if (!rightDone && (uint32_t)(now - lastRightProgressAt) > TURN_STALL_TIMEOUT_MS) {
            mm_log("CAL_TRACK: FAULT - RIGHT encoder stalled at %lu/%lu ticks",
                   (unsigned long)rightTicks, (unsigned long)targetRightTicks);
            calibrationBrakeAndSettle();
            return MM_FAULT;
        }

        if (!leftDone) {
            if (leftTicks >= targetLeftTicks) {
                brakeLeft();
                leftDone = true;
                appliedLeftPWM = 0;
                mm_log("CAL_TRACK: left wheel reached target (%lu ticks)",
                       (unsigned long)leftTicks);
            } else {
                const float remainingMm = (float)(targetLeftTicks - leftTicks) / TICKS_PER_MM_LEFT;
                const int pwm = (remainingMm <= TURN_SLOW_REMAINING_MM) ? TURN_SLOW_PWM : TURN_FAST_PWM;
                const int command = leftDirection * pwm;
                if (command != appliedLeftPWM) {
                    setLeftMotor(command);
                    appliedLeftPWM = command;
                }
            }
        }
        if (!rightDone) {
            if (rightTicks >= targetRightTicks) {
                brakeRight();
                rightDone = true;
                appliedRightPWM = 0;
                mm_log("CAL_TRACK: right wheel reached target (%lu ticks)",
                       (unsigned long)rightTicks);
            } else {
                const float remainingMm = (float)(targetRightTicks - rightTicks) / TICKS_PER_MM_RIGHT;
                const int pwm = (remainingMm <= TURN_SLOW_REMAINING_MM) ? TURN_SLOW_PWM : TURN_FAST_PWM;
                const int command = rightDirection * pwm;
                if (command != appliedRightPWM) {
                    setRightMotor(command);
                    appliedRightPWM = command;
                }
            }
        }

        if ((uint32_t)(now - lastReportAt) >= TRACK_CAL_PROGRESS_INTERVAL_MS) {
            lastReportAt = now;
            const float leftPct = 100.0f * (float)leftTicks / (float)targetLeftTicks;
            const float rightPct = 100.0f * (float)rightTicks / (float)targetRightTicks;
            const float gyroAngle = g_gyroTurnDeltaNativeDeg * GYRO_CW_SIGN;
            mm_log("CAL_TRACK PROGRESS: L=%.1f%% R=%.1f%%; gyro CW-positive=%+.1f deg; elapsed=%lu s",
                   (double)leftPct, (double)rightPct, (double)gyroAngle,
                   (unsigned long)((now - startedAt) / 1000UL));
        }
        delay(2);
    }

    calibrationBrakeAndSettle();

    uint32_t finalLeft = 0, finalRight = 0;
    readEncoderCounts(finalLeft, finalRight);
    const uint32_t actualLeftTicks = finalLeft - startLeft;
    const uint32_t actualRightTicks = finalRight - startRight;
    const float actualLeftMm = (float)actualLeftTicks / TICKS_PER_MM_LEFT;
    const float actualRightMm = (float)actualRightTicks / TICKS_PER_MM_RIGHT;
    const float cwPositiveDelta = g_gyroTurnDeltaNativeDeg * GYRO_CW_SIGN;
    const float measuredAngleDeg = fabsf(cwPositiveDelta);
    const float angleErrorDeg = measuredAngleDeg - targetAngleDeg;
    const float measuredAngleRad = measuredAngleDeg * PI_F / 180.0f;
    const float avgWheelTravelMm = 0.5f * (actualLeftMm + actualRightMm);
    const float wheelMismatchPct = (avgWheelTravelMm > 0.0f)
        ? 100.0f * fabsf(actualLeftMm - actualRightMm) / avgWheelTravelMm : 999.0f;
    const bool directionMatches = isClockwise ? (cwPositiveDelta > 0.0f)
                                               : (cwPositiveDelta < 0.0f);
    const float gyroErrorFraction = (g_gyroTurnSamples + g_gyroTurnReadErrors > 0)
        ? (float)g_gyroTurnReadErrors / (float)(g_gyroTurnSamples + g_gyroTurnReadErrors) : 1.0f;

    mm_log("CAL_TRACK RESULT: direction=%s; spins=%d; target angle=%.2f deg; "
           "measured angle=%.2f deg; angle error=%+.2f deg",
           isClockwise ? "CW" : "CCW", TRACK_CAL_SPINS,
           (double)targetAngleDeg, (double)measuredAngleDeg, (double)angleErrorDeg);
    mm_log("CAL_TRACK ENCODERS: target wheel travel=%.2f mm; actual left=%.2f mm "
           "(%lu ticks); actual right=%.2f mm (%lu ticks)",
           (double)targetWheelTravelMm,
           (double)actualLeftMm, (unsigned long)actualLeftTicks,
           (double)actualRightMm, (unsigned long)actualRightTicks);
    mm_log("CAL_TRACK GYRO: native delta=%+.2f deg; CW-positive delta=%+.2f deg; "
           "samples=%lu; read_errors=%lu; direction=%s",
           (double)g_gyroTurnDeltaNativeDeg, (double)cwPositiveDelta,
           (unsigned long)g_gyroTurnSamples, (unsigned long)g_gyroTurnReadErrors,
           directionMatches ? "OK" : "WRONG - CHECK GYRO_CW_SIGN / TURN DIRECTION");
    mm_log("CAL_TRACK QUALITY: left/right wheel travel mismatch=%.2f%%; gyro read-error fraction=%.2f%%",
           (double)wheelMismatchPct, (double)(100.0f * gyroErrorFraction));

    const bool angleInRange = (measuredAngleDeg >= targetAngleDeg * TRACK_CAL_MIN_ANGLE_FRACTION) &&
                              (measuredAngleDeg <= targetAngleDeg * TRACK_CAL_MAX_ANGLE_FRACTION);
    const bool wheelCountsValid = (actualLeftTicks >= targetLeftTicks) &&
                                  (actualRightTicks >= targetRightTicks);
    const bool wheelBalanceValid = wheelMismatchPct <= TRACK_CAL_MAX_WHEEL_MISMATCH_PCT;
    const bool gyroQualityValid = (g_gyroTurnSamples > 100U) &&
                                  (gyroErrorFraction <= TRACK_CAL_MAX_GYRO_ERROR_FRACTION);

    if (!directionMatches || !angleInRange || !wheelCountsValid ||
        !wheelBalanceValid || !gyroQualityValid || measuredAngleRad <= 0.01f) {
        mm_log("CAL_TRACK INVALID: do NOT update TRACK_WIDTH_MM from this run.");
        mm_log("CAL_TRACK CHECKS: direction=%s angle_range=%s encoder_targets=%s wheel_balance=%s gyro_quality=%s",
               directionMatches ? "PASS" : "FAIL",
               angleInRange ? "PASS" : "FAIL",
               wheelCountsValid ? "PASS" : "FAIL",
               wheelBalanceValid ? "PASS" : "FAIL",
               gyroQualityValid ? "PASS" : "FAIL");
        return MM_FAULT;
    }

    const float effectiveTrackWidthMm = (actualLeftMm + actualRightMm) / measuredAngleRad;
    const float trackWidthChangeMm = effectiveTrackWidthMm - TRACK_WIDTH_MM;
    const float trackWidthChangePct = 100.0f * trackWidthChangeMm / TRACK_WIDTH_MM;

    mm_log("CAL_TRACK SUCCESS: effective TRACK_WIDTH_MM=%.3f mm",
           (double)effectiveTrackWidthMm);
    mm_log("CAL_TRACK COMPARISON: initial physical value=%.2f mm; calibrated value=%.3f mm; change=%+.2f mm (%+.2f%%)",
           (double)TRACK_WIDTH_MM, (double)effectiveTrackWidthMm,
           (double)trackWidthChangeMm, (double)trackWidthChangePct);
    mm_log("CAL_TRACK ACTION: update #define TRACK_WIDTH_MM %.3ff in robot_config.h; do not change it automatically.",
           (double)effectiveTrackWidthMm);
    return MM_OK;
}

static bool writeMpuRegister(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(g_mpuAddress);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

static bool readMpuGyroZRaw(int16_t &rawZ)
{
    Wire.beginTransmission(g_mpuAddress);
    Wire.write(0x47);
    if (Wire.endTransmission(false) != 0) return false;

    const uint8_t received = Wire.requestFrom((uint8_t)g_mpuAddress, (uint8_t)2);
    if (received != 2 || Wire.available() < 2) return false;

    const uint8_t highByte = (uint8_t)Wire.read();
    const uint8_t lowByte = (uint8_t)Wire.read();
    rawZ = (int16_t)(((uint16_t)highByte << 8) | lowByte);
    return true;
}

static bool probeMpuAddress(uint8_t address)
{
    Wire.beginTransmission(address);
    Wire.write(0x75);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(address, (uint8_t)1) != 1 || Wire.available() < 1) return false;
    const uint8_t identity = (uint8_t)Wire.read();
    return (identity == 0x68);
}

static bool initGyro()
{
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(I2C_FREQUENCY_HZ);
    delay(50);

    if (probeMpuAddress(MPU6050_ADDRESS)) {
        g_mpuAddress = MPU6050_ADDRESS;
    } else if (probeMpuAddress(MPU6050_ADDRESS_ALT)) {
        g_mpuAddress = MPU6050_ADDRESS_ALT;
    } else {
        g_gyroReady = false;
        return false;
    }

    if (!writeMpuRegister(0x6B, 0x00) ||
        !writeMpuRegister(0x1B, 0x10) ||
        !writeMpuRegister(0x1A, 0x03) ||
        !writeMpuRegister(0x19, 0x03)) {
        g_gyroReady = false;
        return false;
    }
    delay(100);

    const uint16_t calibrationSamples = GYRO_CALIBRATION_SAMPLES;
    int64_t sum = 0;
    uint16_t goodSamples = 0;
    for (uint16_t i = 0; i < calibrationSamples; ++i) {
        int16_t rawZ = 0;
        if (readMpuGyroZRaw(rawZ)) {
            sum += rawZ;
            ++goodSamples;
        }
        delay(3);
    }

    if (goodSamples < (calibrationSamples * 8U) / 10U) {
        g_gyroReady = false;
        return false;
    }

    g_gyroBiasRawZ = (float)sum / (float)goodSamples;
    g_gyroReady = true;
    g_gyroLastRateDps = 0.0f;
    return true;
}

static void resetTurnGyroAccumulator()
{
    g_gyroTurnDeltaNativeDeg = 0.0f;
    g_gyroTurnSamples = 0;
    g_gyroTurnReadErrors = 0;
    g_gyroLastRateDps = 0.0f;
    g_gyroLastSampleUs = micros();
}

static void sampleTurnGyro()
{
    if (!g_gyroReady) return;

    int16_t rawZ = 0;
    const uint32_t sampleUs = micros();
    if (!readMpuGyroZRaw(rawZ)) {
        ++g_gyroTurnReadErrors;
        g_gyroLastSampleUs = sampleUs;
        return;
    }

    const uint32_t elapsedUs = sampleUs - g_gyroLastSampleUs;
    g_gyroLastSampleUs = sampleUs;
    if (elapsedUs == 0 || elapsedUs > 100000UL) {
        ++g_gyroTurnReadErrors;
        return;
    }

    const float rateDps = ((float)rawZ - g_gyroBiasRawZ) / MPU6050_GYRO_LSB_PER_DPS;
    const float dtSeconds = (float)elapsedUs / 1000000.0f;
    g_gyroLastRateDps = rateDps;
    g_gyroTurnDeltaNativeDeg += rateDps * dtSeconds;
    ++g_gyroTurnSamples;
}

static void sampleGyroDuringBrakeSettle()
{
    const uint32_t settleStart = millis();
    while ((uint32_t)(millis() - settleStart) < TURN_BRAKE_SETTLE_MS) {
        sampleTurnGyro();
        delay(3);
    }
}

extern "C" void mm_gyro_test(void)
{
    if (!g_gyroReady) {
        mm_log("GYRO_TEST: MPU6050 not ready; check I2C wiring/address/power");
        return;
    }

    brakeMotors();
    resetTurnGyroAccumulator();
    mm_log("GYRO_TEST: rotate the robot CLOCKWISE by hand during the next %lu ms",
           (unsigned long)GYRO_MANUAL_TEST_MS);
    const uint32_t startedAt = millis();
    while ((uint32_t)(millis() - startedAt) < GYRO_MANUAL_TEST_MS) {
        sampleTurnGyro();
        delay(3);
    }

    const float nativeDelta = g_gyroTurnDeltaNativeDeg;
    const float clockwisePositiveDelta = nativeDelta * GYRO_CW_SIGN;
    mm_log("GYRO_TEST: native_delta=%+.2f deg; CW-positive_delta=%+.2f deg; "
           "abs=%.2f deg; samples=%lu; read_errors=%lu; last_rate=%+.2f deg/s",
           (double)nativeDelta,
           (double)clockwisePositiveDelta,
           (double)fabsf(nativeDelta),
           (unsigned long)g_gyroTurnSamples,
           (unsigned long)g_gyroTurnReadErrors,
           (double)g_gyroLastRateDps);
    mm_log("GYRO_TEST: if clockwise rotation produces a negative "
           "CW-positive_delta, change GYRO_CW_SIGN in robot_config.h");
}

extern "C" bool mm_reset_requested(void)
{
    return false;
}

extern "C" void mm_reset_done(void)
{
}

extern "C" void mm_mark(int x, int y, char color)     { (void)x; (void)y; (void)color; }
extern "C" void mm_label(int x, int y, const char *t) { (void)x; (void)y; (void)t; }
extern "C" void mm_show_wall(int x, int y, int dir)   { (void)x; (void)y; (void)dir; }
extern "C" void mm_clear_marks(void)                  { }
