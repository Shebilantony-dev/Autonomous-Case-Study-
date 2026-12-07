#pragma once
#include <Arduino.h>
#include <math.h>

// CAS Box safety supervisor. Motor-command rates are not measured vehicle acceleration.
class ObstacleSafety {
public:
    static constexpr float MAX_COMMAND = 0.30f;
    // PROVISIONAL: do not use near slopes, drops or moving people until braking is validated.
    // Team B4 fix 30 (2026-11-28, team decision): slow from 100 cm, stop at 30 cm (was 180 / 100).
    // frontDistanceCm is the LiDAR front sector (from the LiDAR) or the confirmed front ultrasonic.
    static constexpr float SLOW_CM = 100.0f;
    static constexpr float STOP_CM = 30.0f;
    static constexpr float ACCEL_RATE = 0.20f;  // command units/s
    static constexpr float DECEL_RATE = 0.30f;  // command units/s, ordinary slowing only

    enum class State { CLEAR, SLOWING, STOPPED, SENSOR_UNKNOWN, EMERGENCY };

    void update(float requestedLeft, float requestedRight,
                float frontDistanceCm, bool frontValid, bool emergency,
                float dtSeconds, float& outLeft, float& outRight) {
        if (emergency) {
            stop(State::EMERGENCY);
        } else if (!frontValid || !isfinite(frontDistanceCm)) {
            stop(State::SENSOR_UNKNOWN);
        } else if (frontDistanceCm <= STOP_CM) {
            stop(State::STOPPED);
        } else if (!isfinite(requestedLeft) || !isfinite(requestedRight)) {
            stop(State::EMERGENCY);
        } else {
            float scale = 1.0f;
            if (frontDistanceCm < SLOW_CM) {
                scale = (frontDistanceCm - STOP_CM) / (SLOW_CM - STOP_CM);
                state = State::SLOWING;
            } else {
                state = State::CLEAR;
            }
            scale = constrain(scale, 0.0f, 1.0f);
            const float safeMagnitude = MAX_COMMAND * scale;
            const float targetLeft = constrain(requestedLeft, -MAX_COMMAND, MAX_COMMAND);
            const float targetRight = constrain(requestedRight, -MAX_COMMAND, MAX_COMMAND);

            // dt is capped to avoid a large jump after a blocked loop.
            const float dt = constrain(dtSeconds, 0.0f, 0.1f);
            currentLeft = ramp(currentLeft, targetLeft, ACCEL_RATE * dt, DECEL_RATE * dt);
            currentRight = ramp(currentRight, targetRight, ACCEL_RATE * dt, DECEL_RATE * dt);

            // A safety distance limit takes priority over smooth deceleration.
            // This can cause an immediate reduction; never hold an unsafe command
            // just to preserve a smooth ramp.
            currentLeft = constrain(currentLeft, -safeMagnitude, safeMagnitude);
            currentRight = constrain(currentRight, -safeMagnitude, safeMagnitude);
        }
        outLeft = currentLeft;
        outRight = currentRight;
    }

    // Non-ramping autonomous safety TARGET for use ahead of MotorRamp.
    // Existing update() is retained for compatibility with prior software tests.
    void limitTarget(float requestedLeft, float requestedRight,
                     float frontDistanceCm, bool frontValid, bool emergency,
                     float& outLeft, float& outRight) {
        _commandLimit = 0.0f;
        outLeft = outRight = 0.0f;
        if (emergency || !isfinite(requestedLeft) || !isfinite(requestedRight)) {
            state = State::EMERGENCY;
            return;
        }
        if (!frontValid || !isfinite(frontDistanceCm)) {
            state = State::SENSOR_UNKNOWN;
            return;
        }
        if (frontDistanceCm <= STOP_CM) {
            state = State::STOPPED;
            return;
        }
        float scale = 1.0f;
        if (frontDistanceCm < SLOW_CM) {
            scale = constrain((frontDistanceCm - STOP_CM) / (SLOW_CM - STOP_CM),
                              0.0f, 1.0f);
            state = State::SLOWING;
        } else {
            state = State::CLEAR;
        }
       _commandLimit = MAX_COMMAND * scale;
outLeft  = constrain(requestedLeft, -_commandLimit, _commandLimit);
outRight = constrain(requestedRight, -_commandLimit, _commandLimit);
}

    float commandMagnitudeLimit() const { return _commandLimit; }
    
    State getState() const { return state; }
    void reset() { stop(State::STOPPED); _commandLimit = 0.0f; }

private:
    float _commandLimit = 0.0f;
    float currentLeft = 0.0f;
    float currentRight = 0.0f;
    State state = State::STOPPED;

    void stop(State reason) {
        currentLeft = 0.0f;
        currentRight = 0.0f;
        state = reason;
    }

    // No direction reversal until the command crosses zero.
    static float ramp(float current, float target, float upStep, float downStep) {
        if (current * target < 0.0f) target = 0.0f;
        const bool slowing = fabsf(target) < fabsf(current);
        const float limit = slowing ? downStep : upStep;
        const float delta = constrain(target - current, -limit, limit);
        return constrain(current + delta, -MAX_COMMAND, MAX_COMMAND);
    }
};
