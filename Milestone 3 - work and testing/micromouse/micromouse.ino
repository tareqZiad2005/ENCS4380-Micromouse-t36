
#include <Arduino.h>
#include "mouse_hal.h"
#include "robot_config.h"

static uint32_t last_report = 0;

// Stop both motors and disable the driver.
void stopMotors() {
    digitalWrite(PIN_MOTOR_L_IN1, LOW);
    digitalWrite(PIN_MOTOR_L_IN2, LOW);
    digitalWrite(PIN_MOTOR_R_IN1, LOW);
    digitalWrite(PIN_MOTOR_R_IN2, LOW);

    digitalWrite(PIN_MOTOR_STBY, LOW);
}

// Run both motors in one electrical direction.
void bothMotorsForward() {
    digitalWrite(PIN_MOTOR_STBY, HIGH);

    digitalWrite(PIN_MOTOR_L_IN1, HIGH);
    digitalWrite(PIN_MOTOR_L_IN2, LOW);

    digitalWrite(PIN_MOTOR_R_IN1, HIGH);
    digitalWrite(PIN_MOTOR_R_IN2, LOW);
}

// Run both motors in the opposite electrical direction.
void bothMotorsReverse() {
    digitalWrite(PIN_MOTOR_STBY, HIGH);

    digitalWrite(PIN_MOTOR_L_IN1, LOW);
    digitalWrite(PIN_MOTOR_L_IN2, HIGH);

    digitalWrite(PIN_MOTOR_R_IN1, LOW);
    digitalWrite(PIN_MOTOR_R_IN2, HIGH);
}

void setup() {
    mm_begin(TEAM_ID);

    pinMode(PIN_BUTTON_START, INPUT);
    pinMode(PIN_LED, OUTPUT);

    stopMotors();

    Serial.println();
    Serial.println("=== MICROMOUSE M3.6 COMBINED TEST ===");
    Serial.println("Commands:");
    Serial.println("F = Both motors forward");
    Serial.println("B = Both motors reverse");
    Serial.println("S = Stop motors");
    Serial.println("Waiting for readings...");
}

void loop() {

    // Handle serial motor commands.
    if (Serial.available()) {
        char command = Serial.read();

        switch (command) {
            case 'F':
            case 'f':
                bothMotorsForward();
                Serial.println("Both motors commanded forward.");
                break;

            case 'B':
            case 'b':
                bothMotorsReverse();
                Serial.println("Both motors commanded reverse.");
                break;

            case 'S':
            case 's':
                stopMotors();
                Serial.println("Motors stopped.");
                break;
        }
    }

    // Report sensors and button state every 100 ms.
    if (millis() - last_report >= 100) {
        last_report = millis();

        mm_sense();

        Serial.print("Start button: ");
        Serial.println(
            digitalRead(PIN_BUTTON_START) == LOW
                ? "PRESSED"
                : "RELEASED"
        );

        // Battery ADC is not configured yet.
        #if PIN_BATTERY_ADC >= 0
            Serial.print("Battery ADC raw: ");
            Serial.println(analogRead(PIN_BATTERY_ADC));
        #else
            Serial.println("Battery measurement: NOT CONFIGURED");
        #endif

        Serial.println("----------------------------");
    }
}
