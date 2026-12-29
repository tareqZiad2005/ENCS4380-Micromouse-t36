#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <Adafruit_VL53L0X.h>

#include "mouse_hal.h"
#include "mm_internal.h"
#include "robot_config.h"

/* -------------------- Sensor configuration -------------------- */

#define TOF_DEFAULT_ADDRESS 0x29
#define TOF_LEFT_ADDRESS    0x30
#define TOF_FRONT_ADDRESS   0x31
#define TOF_RIGHT_ADDRESS   0x32

static Adafruit_VL53L0X sensor_left;
static Adafruit_VL53L0X sensor_front;
static Adafruit_VL53L0X sensor_right;

static bool left_ready = false;
static bool front_ready = false;
static bool right_ready = false;

static uint32_t g_t0 = 0;

/* -------------------- Logging -------------------- */

extern "C" void mm__write_line(const char *line) {
    Serial.println(line);
}

/* -------------------- Sensor initialization -------------------- */

static void initialize_tof_sensors() {

    pinMode(PIN_TOF_LEFT_XSHUT, OUTPUT);
    pinMode(PIN_TOF_FRONT_XSHUT, OUTPUT);
    pinMode(PIN_TOF_RIGHT_XSHUT, OUTPUT);

    // Shut down all sensors first.
    digitalWrite(PIN_TOF_LEFT_XSHUT, LOW);
    digitalWrite(PIN_TOF_FRONT_XSHUT, LOW);
    digitalWrite(PIN_TOF_RIGHT_XSHUT, LOW);

    delay(20);

    // Start the left sensor.
    digitalWrite(PIN_TOF_LEFT_XSHUT, HIGH);
    delay(10);

    left_ready = sensor_left.begin(TOF_LEFT_ADDRESS, false, &Wire);

    Serial.println(left_ready
        ? "Left ToF initialized."
        : "ERROR: Left ToF initialization failed.");

    // Start the front sensor.
    digitalWrite(PIN_TOF_FRONT_XSHUT, HIGH);
    delay(10);

    front_ready = sensor_front.begin(TOF_FRONT_ADDRESS, false, &Wire);

    Serial.println(front_ready
        ? "Front ToF initialized."
        : "ERROR: Front ToF initialization failed.");

    // Start the right sensor.
    digitalWrite(PIN_TOF_RIGHT_XSHUT, HIGH);
    delay(10);

    right_ready = sensor_right.begin(TOF_RIGHT_ADDRESS, false, &Wire);

    Serial.println(right_ready
        ? "Right ToF initialized."
        : "ERROR: Right ToF initialization failed.");
}

/* -------------------- Sensor readings -------------------- */

static int read_distance(Adafruit_VL53L0X &sensor, bool ready) {

    if (!ready) {
        return -1;
    }

    VL53L0X_RangingMeasurementData_t measurement;

    sensor.rangingTest(&measurement, false);

    if (measurement.RangeStatus == 4) {
        return -1;  // Out of range.
    }

    return measurement.RangeMilliMeter;
}

/* -------------------- Motor initialization -------------------- */

static void initialize_motors() {

    pinMode(PIN_MOTOR_L_IN1, OUTPUT);
    pinMode(PIN_MOTOR_L_IN2, OUTPUT);
    pinMode(PIN_MOTOR_R_IN1, OUTPUT);
    pinMode(PIN_MOTOR_R_IN2, OUTPUT);
    pinMode(PIN_MOTOR_STBY, OUTPUT);

    // Keep both motors stopped.
    digitalWrite(PIN_MOTOR_L_IN1, LOW);
    digitalWrite(PIN_MOTOR_L_IN2, LOW);
    digitalWrite(PIN_MOTOR_R_IN1, LOW);
    digitalWrite(PIN_MOTOR_R_IN2, LOW);

    // Keep the driver disabled.
    digitalWrite(PIN_MOTOR_STBY, LOW);

    Serial.println("Motor driver initialized in disabled state.");
}

/* -------------------- HAL initialization -------------------- */

extern "C" void mm_begin(const char *team_id) {

    Serial.begin(115200);
    delay(300);

#if !MM_RADIOS_ENABLED
    WiFi.mode(WIFI_OFF);
    btStop();
#endif

    Serial.println();
    Serial.println("=== MICROMOUSE ESP32 HAL ===");

    pinMode(PIN_BUTTON_START, INPUT);
    pinMode(PIN_LED, OUTPUT);

    digitalWrite(PIN_LED, LOW);

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);

    Serial.println("I2C initialized.");

    initialize_tof_sensors();
    initialize_motors();

    g_t0 = millis();

    mm_maze_t m = mm_maze();

    mm__common_begin(team_id, "esp32", m);

    Serial.println("HAL initialization complete.");
}

/* -------------------- Maze configuration -------------------- */

extern "C" mm_maze_t mm_maze(void) {

    mm_maze_t m;

    m.width = MAZE_WIDTH;
    m.height = MAZE_HEIGHT;

    m.goal_x0 = GOAL_X0;
    m.goal_y0 = GOAL_Y0;

    m.goal_x1 = GOAL_X1;
    m.goal_y1 = GOAL_Y1;

    return m;
}

/* -------------------- Time -------------------- */

extern "C" uint32_t mm_millis(void) {
    return millis() - g_t0;
}

/* -------------------- Wall sensing -------------------- */

extern "C" uint8_t mm_sense(void) {

    int left_mm = read_distance(sensor_left, left_ready);
    int front_mm = read_distance(sensor_front, front_ready);
    int right_mm = read_distance(sensor_right, right_ready);

    Serial.print("Distance L/F/R: ");
    Serial.print(left_mm);
    Serial.print(" / ");
    Serial.print(front_mm);
    Serial.print(" / ");
    Serial.println(right_mm);

    uint8_t result = 0;

    if (left_mm >= 0 && left_mm < WALL_LEFT_MM) {
        result |= MM_SEE_LEFT;
    }

    if (front_mm >= 0 && front_mm < WALL_FRONT_MM) {
        result |= MM_SEE_FRONT;
    }

    if (right_mm >= 0 && right_mm < WALL_RIGHT_MM) {
        result |= MM_SEE_RIGHT;
    }

    return result;
}

/* -------------------- Movement -------------------- */

extern "C" mm_status_t mm_forward(int cells) {
    (void)cells;

    // Not implemented until encoder feedback and motor control
    // have been tested and calibrated.
    return MM_FAULT;
}

extern "C" mm_status_t mm_turn(int quarter_turns) {
    (void)quarter_turns;

    // Not implemented until motion calibration.
    return MM_FAULT;
}

/* -------------------- Buttons -------------------- */

extern "C" bool mm_reset_requested(void) {
    return false;
}

extern "C" void mm_reset_done(void) {
}

/* -------------------- Visualization -------------------- */

extern "C" void mm_mark(int x, int y, char color) {
    (void)x;
    (void)y;
    (void)color;
}

extern "C" void mm_label(int x, int y, const char *t) {
    (void)x;
    (void)y;
    (void)t;
}

extern "C" void mm_show_wall(int x, int y, int dir) {
    (void)x;
    (void)y;
    (void)dir;
}

extern "C" void mm_clear_marks(void) {
}