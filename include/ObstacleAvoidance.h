#pragma once
#include <Arduino.h>
#include <stdint.h>
#include <math.h>

// Supervises the existing automatic test, not a replacement for its navigator.
// Team B4 change 2026-11-13: after a stop the rover resumes once the front has been clear for
// kResumeClearMs (see update()). Turning around an obstacle is still not done here.
// The candidate direction is advisory until footprint and route calibration.
class ObstacleAvoidance {
public:
  enum class State : uint8_t {
    CRUISE,
    DECELERATE,
    STOP,
    ASSESS,
    TURN_PENDING,
    TURNING,
    TURN_COMPLETE,
    HOLD
};
  enum class Side : int8_t { NONE = 0, LEFT = -1, RIGHT = 1 };

  // PROVISIONAL values for software testing ONLY, not validated for driving.
  // Team B4 fix 30 (2026-11-28, team decision): 180 / 100 -> 100 / 30, same as ObstacleSafety.
  // After a stop the front must be clear beyond kSlowCm (now 1 m) for kResumeClearMs.
  static constexpr uint16_t kSlowCm = 100;
  static constexpr uint16_t kStopCm = 30;
  static constexpr uint16_t kCandidateClearCm = 150;
  static constexpr uint8_t kMinValidBins = 8;
  static constexpr uint32_t kStableStopMs = 500;
  // Team B4 (2026-11-13): "stop, wait, continue". After any obstacle stop, the front must read
  // clear (beyond kSlowCm) without a break for this long, then normal driving resumes and
  // MotorRamp brings the speed back up smoothly. PROVISIONAL: 2 s is a choice, not a measurement.
  static constexpr uint32_t kResumeClearMs = 2000;

  void reset() { _state = State::CRUISE; _side = Side::NONE; _entered = 0; _clearSinceMs = 0; }
  State state() const { return _state; }
  Side candidate() const { return _side; }
  // Calculate heading error across the 0/360-degree boundary.
// Positive angle = LEFT, negative angle = RIGHT.
static float headingErrorDeg(float targetDeg, float currentDeg) {
    float error = targetDeg - currentDeg;

    while (error > 180.0f) error -= 360.0f;
    while (error < -180.0f) error += 360.0f;

    return error;
}

// Calculate the target heading for an avoidance turn.
static float calculateTurnTarget(float currentYawDeg,
                                 Side direction,
                                 float turnAngleDeg) {
    if (!isfinite(currentYawDeg) || !isfinite(turnAngleDeg) ||
        turnAngleDeg <= 0.0f || turnAngleDeg > 90.0f ||
        direction == Side::NONE) {
        return NAN;
    }
    

    const float signedAngle =
        direction == Side::LEFT ? turnAngleDeg : -turnAngleDeg;

    float target = currentYawDeg + signedAngle;

    while (target >= 360.0f) target -= 360.0f;
    while (target < 0.0f) target += 360.0f;

    return target;
}
// Generate bounded turning commands using IMU heading feedback.
// Returns false when the IMU or target is invalid.
static bool calculateTurnCommands(
    float targetYawDeg,
    float currentYawDeg,
    Side direction,
    float& left,
    float& right
) {
    left = 0.0f;
    right = 0.0f;

    if (!isfinite(targetYawDeg) || !isfinite(currentYawDeg) ||
        direction == Side::NONE) {
        return false;
    }

    const float error = headingErrorDeg(targetYawDeg, currentYawDeg);

    // Stop within the target-heading tolerance.
    if (fabsf(error) <= 3.0f) {
        return true;
    }

    // Do not command a turn in the opposite direction.
    if ((direction == Side::LEFT && error < 0.0f) ||
        (direction == Side::RIGHT && error > 0.0f)) {
        return false;
    }

    // Provisional turning commands; physical calibration required.
    const float command = constrain(
        0.003f * fabsf(error),
        0.08f,
        0.15f
    );

    if (direction == Side::LEFT) {
        left = -command;
        right = command;
    } else {
        left = command;
        right = -command;
    }

    return true;
}
// IMU-guided avoidance turn.
// Called after obstacle detection and clearance assessment.
// turnAuthorized must remain false until turn clearance is validated.
void updateTurn(float currentYawDeg,
                bool imuValid,
                bool turnAuthorized,
                uint32_t nowMs,
                float& left,
                float& right) {

    left = 0.0f;
    right = 0.0f;

    if (_state != State::TURN_PENDING &&
        _state != State::TURNING) {
        return;
    }

    // Never turn with invalid IMU data or without safety authorization.
    if (!imuValid || !isfinite(currentYawDeg) ||
        !turnAuthorized || _side == Side::NONE) {
        enter(State::HOLD, nowMs);
        return;
    }

    if (_state == State::TURN_PENDING) {
        _targetYawDeg = calculateTurnTarget(
            currentYawDeg, _side, 45.0f
        );

        if (!isfinite(_targetYawDeg)) {
            enter(State::HOLD, nowMs);
            return;
        }
          _lastProgressYawDeg = currentYawDeg;
          _lastProgressMs = nowMs;
        enter(State::TURNING, nowMs);
    }

    // Stop if the manoeuvre takes too long.
    if (nowMs - _entered > 10000UL) {
        enter(State::HOLD, nowMs);
        return;
    }
    
 // Monitor turning progress every 1.5 seconds.
 // A stall or movement in the wrong direction causes HOLD.
 if (nowMs - _lastProgressMs >= 1500UL) {
     const float yawChange = headingErrorDeg(
         currentYawDeg, _lastProgressYawDeg
     );

     const float directedProgress =
         _side == Side::LEFT ? yawChange : -yawChange;

     if (!isfinite(yawChange) || directedProgress < 2.0f) {
         left = right = 0.0f;
         enter(State::HOLD, nowMs);
         return;
     }

     _lastProgressYawDeg = currentYawDeg;
     _lastProgressMs = nowMs;
 }


    const float error = headingErrorDeg(
        _targetYawDeg, currentYawDeg
    );

    // Target reached: stop and wait for route recovery.
    if (fabsf(error) <= 3.0f) {
        enter(State::TURN_COMPLETE, nowMs);
        return;
    }

    if (!calculateTurnCommands(
            _targetYawDeg,
            currentYawDeg,
            _side,
            left,
            right)) {
        left = right = 0.0f;
        enter(State::HOLD, nowMs);
    }
}
  uint16_t leftCm() const { return _leftCm; }
  uint16_t rightCm() const { return _rightCm; }
  const char* stateText() const {
    switch (_state) {
      case State::CRUISE: return "CRUISE";
      case State::DECELERATE: return "DECELERATE";
      case State::STOP: return "STOP";
      case State::ASSESS: return "ASSESS";
      case State::TURN_PENDING: return "TURN_PENDING";
      case State::TURNING: return "TURNING";
      case State::TURN_COMPLETE: return "TURN_COMPLETE";
      default: return "HOLD";
    }
  }

  // Call after ObstacleSafety::update, before rover.setDrive.
  // Only overrides movement when the forward path is already at/inside STOP.
  // Does not attempt an uncalibrated turn or guess a route rejoin.
  template<class S>
  void update(const S& sensors, float frontCm, bool frontValid,
              bool autoActive, uint32_t nowMs, float& left, float& right) {
    if (!autoActive) { reset(); return; }
    if (!frontValid || !isfinite(frontCm)) {
      _clearSinceMs = 0;
      _side = Side::NONE;
      enter(State::HOLD, nowMs);
      left = right = 0.0f;
      return;
    }
    if (frontCm > kSlowCm) {
      if (_state == State::CRUISE || _state == State::DECELERATE) {
        enter(State::CRUISE, nowMs);
        _clearSinceMs = 0;
        return;
      }
      // Team B4: a stopped state is no longer a dead end. Resume once the front has stayed
      // clear for kResumeClearMs; until then keep the motors at zero.
      if (_clearSinceMs == 0) _clearSinceMs = nowMs ? nowMs : 1;
      if (nowMs - _clearSinceMs >= kResumeClearMs) {
        _side = Side::NONE;
        _clearSinceMs = 0;
        enter(State::CRUISE, nowMs);
        return;                      // this pass: the navigator's command goes through
      }
      left = right = 0.0f;
      return;
    }
    _clearSinceMs = 0;               // anything inside kSlowCm restarts the wait
    if (frontCm > kStopCm &&
        (_state == State::CRUISE || _state == State::DECELERATE)) {
      enter(State::DECELERATE, nowMs);
      return;  // ObstacleSafety has already adjusted both commands.
    }
    if (_state == State::CRUISE || _state == State::DECELERATE)
      enter(State::STOP, nowMs);
    left = right = 0.0f; // never drive through a latched obstacle
    if (_state == State::STOP && nowMs - _entered >= kStableStopMs)
      enter(State::ASSESS, nowMs);
    if (_state == State::ASSESS) {
      _leftCm = sideMinimum(sensors, -75, -25);
      _rightCm = sideMinimum(sensors, 25, 75);
      const bool leftCandidate = _leftCm >= kCandidateClearCm;
      const bool rightCandidate = _rightCm >= kCandidateClearCm;
      if (!leftCandidate && !rightCandidate) {
        _side = Side::NONE;
        enter(State::HOLD, nowMs);
      } else {
        _side = leftCandidate && (!rightCandidate || _leftCm >= _rightCm)
                    ? Side::LEFT : Side::RIGHT;
        enter(State::TURN_PENDING, nowMs);
      }
    }
    // TURN_PENDING deliberately commands zero: a side range alone is not
    // enough to validate a swept turn or to rejoin the original route.
  }

 // Conservative full-scan LiDAR clearance check.
 // requiredClearanceCm must come from the measured rover footprint
 // plus a validated safety margin.
 template<class S>
 static bool rotationClearanceOk(const S& sensors,
                                uint16_t requiredClearanceCm) {
     if (!sensors.lidarOk() || requiredClearanceCm == 0) {
         return false;
     }

     // Inspect all 90 sectors: 360 degrees at 4 degrees per sector.
     for (uint8_t i = 0; i < 90; ++i) {
         const uint16_t distanceCm = sensors.lidarCm(i);

         // Missing returns are UNKNOWN, never assumed clear.
         if (distanceCm == 0 ||
             distanceCm < requiredClearanceCm) {
             return false;
         }
     }

     return true;
 }

private:
  State _state = State::CRUISE;
  uint32_t _clearSinceMs = 0;      // Team B4: start of the current clear stretch, 0 = none
  Side _side = Side::NONE;
  uint32_t _entered = 0;
  float _targetYawDeg = NAN;
  float _lastProgressYawDeg = NAN;
uint32_t _lastProgressMs = 0;
  uint16_t _leftCm = 0, _rightCm = 0;

  void enter(State next, uint32_t nowMs) {
    if (_state != next) { _state = next; _entered = nowMs; }
  }

  template<class S>
  static uint16_t sideMinimum(const S& s, int firstDeg, int lastDeg) {
    if (!s.lidarOk()) return 0;
    uint8_t valid = 0;
    uint16_t nearest = UINT16_MAX;
    for (int a = firstDeg; a <= lastDeg; a += 4) {
      const uint16_t mm = s.lidarBinMm(S::lidarBin(a));
      if (mm < 200 || mm >= 12000) continue; // missing return != clear
      ++valid;
      if (mm < nearest) nearest = mm;
    }
    if (valid < kMinValidBins) return 0; // insufficient coverage
    return nearest / 10;
  }
};
