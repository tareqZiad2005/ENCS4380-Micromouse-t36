#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>

#include "WallControl.h"
#include "robot_config.h"

class ThreeToF {
private:
    const int xshutPins[3] = {
        PIN_TOF_LEFT_XSHUT,
        PIN_TOF_FRONT_XSHUT,
        PIN_TOF_RIGHT_XSHUT
    };

    const uint8_t addresses[3] = {
        TOF_LEFT_ADDRESS,
        TOF_FRONT_ADDRESS,
        TOF_RIGHT_ADDRESS
    };

    VL53L0X devices[3];
    uint32_t lastPoll = 0;
    uint8_t nextIndex = 0;

    bool readBytes(uint8_t address, uint8_t reg, uint8_t *data, size_t length)
    {
        Wire.beginTransmission(address);
        Wire.write(reg);

        if (Wire.endTransmission(false) != 0) {
            return false;
        }

        if (Wire.requestFrom(address, (uint8_t)length) != (uint8_t)length) {
            while (Wire.available()) {
                Wire.read();
            }
            return false;
        }

        for (size_t i = 0; i < length; ++i) {
            data[i] = (uint8_t)Wire.read();
        }

        return true;
    }

    bool clearInterrupt(uint8_t address)
    {
        Wire.beginTransmission(address);
        Wire.write((uint8_t)0x0B);
        Wire.write((uint8_t)1);
        return Wire.endTransmission() == 0;
    }

public:
    wc::Range r[3];
    bool ready = false;
    int failedIndex = -1;

    bool begin()
    {
        for (int i = 0; i < 3; ++i) {
            digitalWrite(xshutPins[i], LOW);
            pinMode(xshutPins[i], OUTPUT);
        }

        delay(15);

        if (!Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQUENCY_HZ)) {
            return false;
        }

        Wire.setTimeOut(8);

        for (int i = 0; i < 3; ++i) {
            failedIndex = i;
            pinMode(xshutPins[i], INPUT);
            delay(20);

            devices[i].setTimeout(50);
            if (!devices[i].init()) {
                return false;
            }

            devices[i].setAddress(addresses[i]);

            Wire.beginTransmission(addresses[i]);
            if (Wire.endTransmission() != 0) {
                return false;
            }

            if (!devices[i].setMeasurementTimingBudget(33000)) {
                return false;
            }

            devices[i].startContinuous();
            delay(12);
        }

        failedIndex = -1;
        ready = true;
        return true;
    }

    void poll(uint32_t now)
    {
        if (!ready || (uint32_t)(now - lastPoll) < 5) {
            return;
        }

        lastPoll = now;
        const int i = nextIndex;
        nextIndex = (nextIndex + 1) % 3;

        uint8_t status = 0;
        uint8_t range[2] = {0, 0};

        if (!readBytes(addresses[i], 0x13, &status, 1)) {
            r[i].received = false;
            return;
        }

        if ((status & 7) == 0) {
            return;
        }

        if (!readBytes(addresses[i], 0x1E, range, 2) ||
            !clearInterrupt(addresses[i])) {
            r[i].received = false;
            return;
        }

        r[i].mm = (uint16_t(range[0]) << 8) | range[1];
        r[i].stamp = millis();
        ++r[i].seq;
        r[i].received = true;
    }
};
