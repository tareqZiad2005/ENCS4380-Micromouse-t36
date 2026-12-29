#pragma once

#include <stdint.h>
#include <math.h>

namespace wc {

inline float clamp(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}

inline float minf(float a, float b)
{
    return a < b ? a : b;
}

inline float maxf(float a, float b)
{
    return a > b ? a : b;
}

struct Range {
    uint16_t mm = 0;
    uint32_t stamp = 0;
    uint32_t seq = 0;
    bool received = false;

    bool fresh(uint32_t now) const
    {
        return received && (uint32_t)(now - stamp) <= 150;
    }

    bool usable() const
    {
        return mm > 0 && mm < 2000;
    }
};

struct WallTracker {
    float centerL = 0;
    float centerR = 0;
    float enterGap = 25;
    float exitGap = 35;

    bool calibrated = false;
    bool left = false;
    bool right = false;
    bool healthy = false;
    bool active = false;

    uint32_t lastL = 0;
    uint32_t lastR = 0;
    uint32_t lastPair = 0;
    uint8_t pairs = 0;

    float raw = 0;
    float filtered = 0;
    float rate = 0;

    bool setCenter(float leftCenter, float rightCenter)
    {
        if (!isfinite(leftCenter) || !isfinite(rightCenter) ||
            leftCenter < 15 || rightCenter < 15 ||
            leftCenter > 150 || rightCenter > 150) {
            return false;
        }

        centerL = leftCenter;
        centerR = rightCenter;
        calibrated = true;
        reset();
        return true;
    }

    void reset()
    {
        left = false;
        right = false;
        healthy = false;
        active = false;
        lastL = 0;
        lastR = 0;
        lastPair = 0;
        pairs = 0;
        raw = 0;
        filtered = 0;
        rate = 0;
    }

    void update(const Range &leftRange, const Range &rightRange, uint32_t now)
    {
        healthy = leftRange.fresh(now) && rightRange.fresh(now) &&
                  leftRange.mm != 0 && rightRange.mm != 0;

        left = calibrated && leftRange.fresh(now) && leftRange.usable() &&
               leftRange.mm <= centerL + (left ? exitGap : enterGap);
        right = calibrated && rightRange.fresh(now) && rightRange.usable() &&
                rightRange.mm <= centerR + (right ? exitGap : enterGap);

        if (!healthy || !left || !right) {
            active = false;
            pairs = 0;
            raw = 0;
            filtered = 0;
            rate = 0;
            lastPair = 0;
            lastL = leftRange.seq;
            lastR = rightRange.seq;
            return;
        }

        if (leftRange.seq == lastL || rightRange.seq == lastR) {
            return;
        }

        lastL = leftRange.seq;
        lastR = rightRange.seq;
        raw = (float(rightRange.mm) - float(leftRange.mm)) - (centerR - centerL);

        if (pairs == 0) {
            filtered = raw;
            rate = 0;
        } else {
            const float dt = (uint32_t)(now - lastPair) * 0.001f;
            const float previousFiltered = filtered;
            filtered = 0.35f * raw + 0.65f * filtered;

            if (dt >= 0.005f && dt <= 0.2f) {
                rate = 0.30f * clamp((filtered - previousFiltered) / dt, -150, 150)
                     + 0.70f * rate;
            } else {
                rate = 0;
            }
        }

        lastPair = now;
        if (pairs < 3) {
            ++pairs;
        }
        active = pairs >= 3;
    }

    float targetDiff(float wallKp, float wallKd, float limit) const
    {
        return active
            ? clamp(wallKp * filtered + wallKd * rate, -limit, limit)
            : 0;
    }

    const char *scene() const
    {
        if (!healthy) return "SENSOR_FAULT";
        if (left && right) return "BOTH";
        if (left) return "RIGHT_OPEN";
        if (right) return "LEFT_OPEN";
        return "BOTH_OPEN";
    }
};

struct BalanceOut {
    float error;
    float correction;
    int l;
    int r;
};

struct WheelPI {
    float integral = 0;

    void reset()
    {
        integral = 0;
    }

    BalanceOut step(float left, float right, float desiredDiff, float base,
                    float kp, float ki, float dt, float limit,
                    int minPWM, int maxPWM)
    {
        base = clamp(base, minPWM, maxPWM);
        const float error = (left - right) - desiredDiff;
        const float room = minf(limit, minf(base - minPWM, maxPWM - base));

        if (ki > 0 && dt > 0 && dt <= 0.2f) {
            const float candidate = clamp(integral + error * dt, -limit / ki, limit / ki);
            const float trial = kp * error + ki * candidate;

            if (fabsf(trial) <= room ||
                (trial > room && error < 0) ||
                (trial < -room && error > 0)) {
                integral = candidate;
            }
        } else if (ki <= 0) {
            integral = 0;
        }

        const float correction = clamp(kp * error + ki * integral, -room, room);
        return {
            error,
            correction,
            (int)lroundf(base - correction),
            (int)lroundf(base + correction)
        };
    }
};

struct SpeedPI {
    float integ = 0;

    void reset()
    {
        integ = 0;
    }

    float step(float target, float actual, float dt)
    {
        const float feedForward = 140.5f + 0.12f * target;
        const float error = target - actual;
        const float nextIntegral = clamp(integ + error * dt, -120, 120);
        const float trial = feedForward + 0.045f * error + 0.08f * nextIntegral;

        if ((trial >= 145 && trial <= 192) ||
            (trial > 192 && error < 0) ||
            (trial < 145 && error > 0)) {
            integ = nextIntegral;
        }

        return clamp(feedForward + 0.045f * error + 0.08f * integ, 145, 192);
    }
};

inline float plannedSpeed(float elapsed, float remaining, float lead, float cruise)
{
    if (remaining <= lead) {
        return 0;
    }

    const float accelerating = 80 + 250 * elapsed;
    const float decelerating = maxf(75, sqrtf(2 * 300 * maxf(0, remaining - lead)));
    return minf(cruise, minf(accelerating, decelerating));
}

inline bool targetInTolerance(float actual, float target, bool settled, bool targetStop)
{
    return settled && targetStop && fabsf(actual - target) <= 10.0f;
}

}
