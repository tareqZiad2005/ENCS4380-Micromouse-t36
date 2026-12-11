#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* Team and maze */
#define TEAM_ID "T36"
#define MAZE_WIDTH 8
#define MAZE_HEIGHT 8
#define GOAL_X0 3
#define GOAL_Y0 3
#define GOAL_X1 4
#define GOAL_Y1 4

/* Disable wireless radios */
#define MM_RADIOS_ENABLED 0

/* I2C */
#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 22

/* VL53L0X shutdown pins */
#define PIN_TOF_FRONT_XSHUT 16
#define PIN_TOF_LEFT_XSHUT  17
#define PIN_TOF_RIGHT_XSHUT 4

/* Start and reset buttons */
#define PIN_BUTTON_START 39
#define PIN_BUTTON_RESET -1

/* Indicators */
#define PIN_LED 18
#define PIN_BUZZER 19

/* Battery measurement disabled until its voltage-divider wiring is confirmed */
#define PIN_BATTERY_ADC -1

/* DRV8833 motor driver */
#define PIN_MOTOR_L_IN1 25
#define PIN_MOTOR_L_IN2 26
#define PIN_MOTOR_R_IN1 27
#define PIN_MOTOR_R_IN2 14
#define PIN_MOTOR_STBY 13

/* Wheel encoders */
#define PIN_ENC_L_A 34
#define PIN_ENC_L_B 35
#define PIN_ENC_R_A 23
#define PIN_ENC_R_B 33

/* Motion calibration — not configured yet */
#define CELL_MM 180.0f
#define TICKS_PER_MM_LEFT 0.0f
#define TICKS_PER_MM_RIGHT 0.0f
#define TRACK_WIDTH_MM 0.0f

/* ToF wall thresholds — calibrate against the actual maze */
#define WALL_LEFT_MM 100
#define WALL_FRONT_MM 100
#define WALL_RIGHT_MM 100

#endif