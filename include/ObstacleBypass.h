#pragma once
#include <Arduino.h>
#include <math.h>

// =============================================================================================
// ObstacleBypass - drive AROUND something that stays in the path (Team B4, 2026-11-20)
// =============================================================================================
// Current behaviour (v10, 2026-11-28; the dated notes below are the change history):
//   WAIT   something in the rover's corridor within kDecideMm (v10: 30 cm from the rover's
//          front, as FrontFollower.h) stops it softly (normal S-curve ramp).
//          It goes away within kWaitMs (3 s): the navigator drives on, no bypass.
//          v9: after kSettleMs the gap is watched. It grows by kMovingMm (another rover driving
//          away): no bypass, stand until the gap is kRestartMm, then drive on (FrontFollower.h
//          sets the speed). It shrinks by kMovingMm (coming closer): stand, start the 3 s again.
//          Only something that stands still for the 3 s is driven around.
//   CHECK  stand kCheckMs, find the obstacle (LiDAR cluster) and the free gap on each side.
//          A side needs rover width + margin + 0.2 m (0.9 m with the placeholder width) and must
//          be allowed on this stretch. Both free: RIGHT (v8, kPreferRight - this rover turns
//          right badly, and the right way round needs only one right turn); a tight side loses.
//   SWING  reverse curve, nose towards that side, at most kReverseBudgetMm (50 cm, LiDAR-measured)
//   OUT    forward at route +-45 deg until the rover's side is kPassGapMm clear of the obstacle
//          (measured on the tracked obstacle), the planned shift is reached or a wall is within
//          kWallLimitMm (40 cm) -> PASS
//   PASS   straight on the route heading until the obstacle is beside the rover (or no longer
//          seen) -> BACK
//   BACK   45 deg the other way until about halfway back / 45 deg reached -> ALIGN
//   ALIGN  straighten to the route heading -> navigator takes over in the same leg
//   BLOCKED  no side free: stand, look again every kRecheckMs (3 s)
// No turning on the spot: both sides always have the same sign.
// While the bypass drives it owns the wheels and checks its own path (a box of rover width
// ahead, kSweepMm). The navigators are paused, not reset. From the side choice on, the obstacle
// is tracked with the LiDAR, and the rover's position relative to it is MEASURED; the wheel
// estimate (no encoders) is only used when the obstacle is no longer seen.
//
// 2026-11-21 (campus test: the rover reversed a little and then just stood):
//   - 0.15 reverse / 0.20 forward did not move this rover (run Z1-R3: 0.17/0.09 did not move
//     it), so the dead-reckoned "reversed 0.5 m" was reached while it stood -> reverse 0.25,
//     forward 0.22, and the reverse now ends on the MEASURED distance to the obstacle (LiDAR).
//   - the obstacle is the cluster of points around the nearest return in the path; before, every
//     return within 1.2 m of the route line counted, so a wall or pillar became part of the
//     "obstacle" and that side was never free.
//   - too close to turn during the S-curve out: back up 0.4 m on the current heading and keep
//     turning (twice), instead of standing 8 s and giving up.
//   - a side that failed is not chosen again at once; the other side is tried. Both failed:
//     wait, and try again after 12 s.
// 2026-11-21 (second test: reverse, forward, reverse, forward, stop): driving forward, this rover
//   turns so little that it ran straight back at the obstacle. Now it turns while BACKING UP: a
//   reverse curve (SWING, both sides backwards, outer 0.35 / inner 0.05) swings the nose 30 deg
//   towards the free side and gains room at the same time; then it drives out straight on that
//   heading. Too close again: another reverse curve (twice). Still both sides same sign: no
//   turning on the spot. If both sides fit, the RIGHT side is preferred (this rover's right
//   drive is stronger, its reverse curve to the right turned ~3x faster in runs Z1-R1).
// 2026-11-21 (team decision, third version): at most 50 cm of reversing per obstacle, and the
//   sequence  detect -> slow down -> stop -> compare left/right clearance -> short curve by an
//   extended angle (45 deg) -> pass -> rejoin the route:
//     WAIT   stopped at 1 m (main.cpp slows down from 1.8 m), 3 s
//     CHECK  stand, compare the free space left and right of the obstacle (LiDAR), pick the
//            wider side (about equal: right, the rover's stronger side)
//     SWING  short reverse curve towards that side, at most the 50 cm budget: turns the nose
//            and gains a little room (this rover hardly turns while driving forward)
//     OUT    short forward curve to route +-45 deg, then straight on until a free lane
//     PASS / BACK / ALIGN  past the obstacle, curve back 45 deg to the route line, straighten
//   No more straight reverse first and no "reverse more for room". Too close while curving:
//   another reverse curve only while the 50 cm budget lasts, else wait.
// 2026-11-21 (fourth version, campus log 19:39): the side WAS chosen ("Bypass LEFT: shift 0.3 m"),
//   but the forward curve met the obstacle inside the 70 cm own-path box within seconds ("own
//   path blocked"), and the 50 cm reverse was used up. Reason: stopped at 1 m, this rover's curve
//   (radius ~2.5-3 m, it turns only ~3 deg/s) needs ~1.7-1.9 m to move half a metre sideways.
//   Now: the bypass already STOPS the rover at kDecideMm (1.8 m) when something stays in the path
//   (soft ramp, as the professor requires), so the curve has that room; the reverse budget is
//   MEASURED with the LiDAR (the wheel estimate used it up after ~20 cm); the side is the one with
//   more clearance (no fixed preference). The 1 m safety stop in main.cpp is unchanged.
// 2026-11-22 (fifth version, campus test 21 Nov: passed the person on the B-wall side, then kept
//   driving at an angle into the wall - OUT only ended on a completely free lane, and the wall
//   was always in it). Agreed with the team (diagram bypass_new_logic.png):
//     OUT  ends as soon as ONE is true: the lane past the obstacle is free (LiDAR, only up to
//          just past the obstacle), the planned shift is reached (estimate), or the wall on that
//          side is closer than kWallLimitMm (40 cm) to the rover's side -> drive straight (PASS)
//     PASS ends as soon as the obstacle is BESIDE the rover (no part of it ahead of the rover's
//          front any more, LiDAR) -> curve back by the same 45 degrees (BACK)
//     BACK ends when the estimate says the route line is reached -> straighten (ALIGN) -> done;
//          the navigator's wall following does the fine correction.
// 2026-11-23: unused code removed (old straight-reverse state, unused constants and members).
//   No change in behaviour: same simulation results as v5.
// 2026-11-23 (v6, two weak points found in the v5 simulation):
//   - "obstacle beside / ahead" windows follow the estimated real sideways shift, and PASS
//     curves back 45 deg also when the obstacle is no longer seen (before: straightened and
//     stayed ~1 m beside the route in open space)
//   - a retry reverse curve backs up 20 cm (measured) before it ends; it turns the nose to at
//     most 60 deg, then backs up straight (before: with the nose already at 45 deg it ended at
//     once without moving, 3x in the same instant)
// 2026-11-23 (v7): the obstacle is TRACKED with the LiDAR from the side choice on (trackUpdate).
//   The wheel estimate ran far ahead of this rover while curving (inner side 0.09 does not move
//   it), so it straightened before it had moved out and stood in front of the obstacle (wall
//   cases, weakest turning model). Now measured: sideways position (re-anchors the estimate),
//   gap to the obstacle (OUT ends, BACK straightens if < 6 cm), obstacle ahead / beside / behind,
//   forward progress. kPhaseMaxMs 25 -> 45 s.
// 2026-11-23 (v8, campus test 23 Nov + logs Z1-R1..R4): the logic ran, but the rover never turned
//   RIGHT: at 0.35 / 0.09 (left / right) its heading stayed constant for up to 37 s, so after going
//   out left it could neither straighten nor curve back and drove on diagonally. Fixes:
//   - heading(): a right turn takes the right (inner) side down to 0 (0.35 / 0.00 at the limit);
//     the logs show 0.40 / 0.00-0.04 does turn it right (~2.5-3 deg/s)
//   - reverse curve nose-left: right side 0 instead of -0.05
//   - both sides free: RIGHT (unless that way is > 0.5 m longer); going right needs only the final
//     straightening as a right turn
// 2026-11-28 (v9, several rovers on the same route): a rover driving ahead was treated like a
//   fixed obstacle: stop at 1.8 m, and after 3 s a bypass around something that moves (the
//   tracking and PASS assume it stands still). Now WAIT tells driving away / coming closer /
//   standing apart (see WAIT above); FrontFollower.h slows the rover before it gets this close.
// All values marked PLACEHOLDER are not measured; PROVISIONAL = chosen, not tested.
// 2026-11-28 (v10, team decision): no slowing or stopping before 1 m; stop at 30 cm from the
//   rover's front for rovers AND people (FrontFollower.h slows from 1 m). kDecideMm 1800 -> 450
//   (300 + 150 mm LiDAR-to-front, PLACEHOLDER), kRestartMm 2300 -> 650 (500 + 150).
//   CONSEQUENCE: the 2026-11-21 notes above show this rover needs ~1.7-1.9 m to curve half a
//   metre sideways. From 30 cm the bypass starts with the reverse curve (50 cm budget) and will
//   often end in BLOCKED (stand, look again every 3 s). Known and accepted for now.
// v9/v10: compiled only (host syntax check + host test with a fake LiDAR), not run on the rover.
// Status: COMPILED ONLY (host simulation on an invented layout). Not run on the rover yet.
// v7: simulated with three turning models; not run on the rover.
class ObstacleBypass {
public:
  // SWING (2026-11-21) is last so that owns() (state >= REVERSE) stays true for it.
  // REVERSE is not entered any more (2026-11-23) but stays: owns() relies on this order.
  enum class State : uint8_t { IDLE, WAIT, REVERSE, CHECK, OUT, PASS, BACK, ALIGN, BLOCKED, SWING };
  enum : uint8_t { SIDE_NONE = 0, SIDE_LEFT = 1, SIDE_RIGHT = 2, SIDE_BOTH = 3 };

  // ---- timing / behaviour (PROVISIONAL) --------------------------------------------------------
  static constexpr uint32_t kWaitMs        = 3000;  // blocked this long -> act (team decision)
  // 2026-11-28 (v10): 1800 -> 450 = FrontFollower kStopMm 300 + kNoseMm 150 (LiDAR centre to the
  // rover's front, PLACEHOLDER). Distances here are from the LiDAR.
  static constexpr uint16_t kDecideMm      = 450;   // 2026-11-21 PROVISIONAL: stop here to go around
  static constexpr float    kOnRouteDeg    = 20.0f; // 2026-11-21 PROVISIONAL: heading near the route
  static constexpr float    kWallWidthMm   = 1500.0f; // 2026-11-21 PROVISIONAL: wider = a wall
  static constexpr uint32_t kCheckMs       = 800;   // stand still before measuring
  static constexpr uint32_t kRecheckMs     = 3000;  // BLOCKED: look again
  static constexpr uint32_t kPhaseMaxMs    = 45000; // one phase longer than this -> BLOCKED
                                                    // (2026-11-23: 25 -> 45 s, the measured
                                                    // progress showed how slow this rover is)
  static constexpr uint32_t kPathPauseMaxMs = 8000; // own path blocked this long -> BLOCKED
  // 2026-11-28 (v9): moving or standing? Judged on the stopped rover during WAIT.
  static constexpr uint32_t kSettleMs   = 1000;    // PROVISIONAL: rover still rolling out of the ramp
  static constexpr float    kMovingMm   = 150.0f;  // PROVISIONAL: gap change that counts as moving
  static constexpr float    kRestartMm  = 650.0f;  // PROVISIONAL: driving away: drive on at this gap
                                                   // (v10: 2300 -> 650 = FrontFollower 500 + 150)
  // ---- motion (PROVISIONAL) ------------------------------------------------------------------
  static constexpr float kForwardCmd  = 0.22f;   // 2026-11-21: 0.20 -> 0.22, outer side 0.35
  static constexpr float kReverseCmd  = 0.25f;   // 2026-11-21: 0.15 did not move the rover
  static constexpr float kShiftAngleDeg = 45.0f;   // 2026-11-21: 30 -> 45 (team: extended angle)
  static constexpr float kBackAngleDeg = 45.0f;    // 2026-11-22: team: back by the same 45 degrees
  static constexpr float kRejoinLatMm = 150.0f;    // 2026-11-22: only a tiny shift: just straighten
  static constexpr float kWallLimitMm = 400.0f;    // 2026-11-22: team: rover side to wall, moving out
  static constexpr float kReverseBudgetMm = 500.0f; // 2026-11-21: team: at most 50 cm back per obstacle
  // 2026-11-21 (campus test: the S-curve did not turn enough): gain 0.05 -> 0.06; the clamp
  // stays 0.15 so the outer side never exceeds the 0.35 turn limit (0.20 + 0.15)
  // 2026-11-21: clamp 0.15 -> 0.13 with the forward 0.22 (outer side still 0.35)
  static constexpr float kHeadingGain = 0.06f, kHeadingClamp = 0.13f, kHeadingDeadDeg = 1.0f;
  static constexpr float kAlignDoneDeg = 5.0f;
  // ---- geometry (PLACEHOLDER: measure the rover WITH the CAS box) ------------------------------
  static constexpr float kHalfWidthMm  = 150.0f;  // PLACEHOLDER half the widest part
  static constexpr float kMarginMm     = 200.0f;  // PROVISIONAL free space each side of the rover
  static constexpr float kClusterGapMm = 300.0f;  // PROVISIONAL: points closer = same object
  // SWING: reverse curve towards the chosen side (2026-11-21, PROVISIONAL)
  static constexpr float kSwingOuterCmd = 0.35f;   // = turn limit
  static constexpr float kSwingInnerCmd = 0.05f;
  // 2026-11-23 (v8, campus logs Z1-R1..R4): this rover's LEFT drive is much weaker than its right.
  //   forward 0.09 / 0.35 (left / right): turns LEFT ~3.8 deg/s
  //   forward 0.35 / 0.09: does NOT turn right at all (R1: 37 s, R3: 25 s, R4: 14 s, heading held)
  //   forward 0.40 / 0.00-0.04: turns right ~2.5-3 deg/s
  //   reverse -0.35 / -0.05 (nose left): 0-4 deg in 5-8 s
  // So for a right turn the right (inner) side must go down to 0, and the right side is preferred
  // for the bypass: its turns are the reverse curve nose-right and forward LEFT turns (strong side).
  static constexpr bool  kWeakLeft      = true;    // MEASURED 2026-11-23 (logs above)
  static constexpr bool  kPreferRight   = true;    // 2026-11-23: both sides free -> RIGHT (see plan)
  static constexpr float kSwingInnerLeftCmd = 0.0f; // nose-left reverse curve: right side stopped
  static constexpr float kSwingMaxMm    = 1500.0f; // dead-reckoned backwards travel limit (the
                                                   // estimate runs ahead of this slow rover)
  static constexpr uint32_t kSwingMaxMs = 15000;
  // 2026-11-23: a reverse curve as a RETRY (something right in front during the curve out) backs
  // up at least this far (measured), and may turn the nose up to kRetryExtraDeg past 45 deg
  static constexpr float kRetryBackMm   = 200.0f;  // PROVISIONAL
  static constexpr float kRetryExtraDeg = 15.0f;   // PROVISIONAL
  // 2026-11-23 (v7): the obstacle is TRACKED with the LiDAR after the side is chosen (see
  // trackUpdate): position relative to the obstacle is measured, not estimated from wheel commands
  static constexpr float    kTrackGateMm   = 250.0f; // PROVISIONAL: max shift of the obstacle per pass
  static constexpr uint8_t  kTrackLostPasses = 5;    // not seen this many passes -> gone
  static constexpr float    kPassGapMm     = 140.0f; // PROVISIONAL: rover side -> obstacle edge, to pass
  static constexpr float    kBackMinGapMm  = 60.0f;  // PROVISIONAL: closer while curving back -> straighten
  static constexpr uint32_t kSwingNoRotMs = 6000;  // < 3 deg in this time: go on anyway
                                                   // (includes slowing down + reversing)
  static constexpr float kRearClearMm  = 450.0f;  // PROVISIONAL stop reversing if closer behind
  static constexpr float kMaxShiftMm   = 2000.0f; // never shift further sideways than this
  static constexpr float kPassExtraMm  = 900.0f;  // PROVISIONAL: obstacle depth + rover length
  static constexpr float kPassMaxMm    = 5000.0f; // long obstacle: go back to the line anyway
  static constexpr float kSweepMm      = 700.0f;  // own path check, ahead of the rover
  static constexpr float kMPerSecPerCmd = 1.03f;  // PLACEHOLDER, same as the navigators

  void reset() {
    _state = State::IDLE;
    _leaderMoving = false;
    _gap0Set = false;
    _since = 0;
    _waitLogged = false;
    _finished = false;
    _waitHold = false;
  }

  // wheels belong to the bypass (2026-11-21: also while it holds the rover stopped in WAIT)
  bool owns() const { return _state >= State::REVERSE || (_state == State::WAIT && _waitHold); }
  State state() const { return _state; }

  // Once after a bypass ended (or the obstacle left during it): ms the navigator was paused.
  bool takeFinished(uint32_t& pausedMs) {
    if (!_finished) return false;
    _finished = false;
    pausedMs = _pausedMs;
    return true;
  }
  // Text of the last event for the System Log (nullptr = none). Cleared by reading.
  const char* takeEvent() { const char* e = _event; _event = nullptr; return e; }

  // One pass. navFollowing: a navigator drives a straight / wall-following stretch (not a
  // curve, not alignment). routeYaw: its route heading. sides: allowed bypass sides here.
  // Returns true when the bypass owns the wheels (l/r set, everything else must not drive).
  template <class S>
  bool update(const S& s, float yaw, bool imuOk, float routeYaw, bool navFollowing, uint8_t sides,
              uint32_t now, float& l, float& r) {
    l = r = 0.0f;
    _yaw = yaw;
    if (!imuOk || !isfinite(yaw) || !s.lidarOk()) {
      if (owns()) toBlocked(now, "IMU/LiDAR not valid");
      return owns();
    }

    switch (_state) {
      case State::IDLE:
        // 2026-11-21: only while the rover points along the route (within kOnRouteDeg). Coming
        // back at an angle after a bypass, the 1.8 m corridor would otherwise "see" the wall.
        if (navFollowing && frontBlocked(s) && isfinite(routeYaw) &&
            fabsf(wrapDeg(yaw - routeYaw)) <= kOnRouteDeg) {
          _state = State::WAIT; _since = now; _waitLogged = false;
          // 2026-11-21: where going around is allowed, stop HERE (1.8 m) instead of at 1 m, so
          // the curve has room. Navigator paused, target 0, the ramp stops the rover softly.
          _waitHold = (sides != SIDE_NONE);
          _startMs = now;
          _leaderMoving = false;   // 2026-11-28 (v9)
          _gap0Set = false;
          if (_waitHold) _event = "Obstacle in the path at 30 cm: stopping";
          return _waitHold;   // l = r = 0
        }
        return false;

      case State::WAIT: {
        const bool blocked = frontBlocked(s);
        // v9: it left the kDecideMm corridor but is still in the rover's lane within kRestartMm
        // (a rover driving away, not a person stepping aside): stand until kRestartMm
        if (_waitHold && navFollowing && !blocked && !_leaderMoving) {
          const float g = frontGapMm(s);
          if (g < kRestartMm) {
            _leaderMoving = true;
            _gap0 = g; _gap0Set = true; _stillSinceMs = now;
            _event = "Obstacle driving away: following it, no bypass";
          }
        }
        if (!navFollowing || (!blocked && !_leaderMoving)) {
          _leaderMoving = false;
          if (_waitHold) {             // it went away: hand back, the navigator drives on
            _waitHold = false;
            finish(now, "Obstacle gone: driving on");
          } else {
            _state = State::IDLE;
          }
          return false;
        }
        if (_waitHold) {
          // 2026-11-28 (v9): driving away, coming closer or standing still? Measured on the
          // stopped rover (after kSettleMs), on the nearest thing in the corridor ahead.
          if (now - _since < kSettleMs) return true;
          const float g = frontGapMm(s);
          if (!_gap0Set) {
            _gap0 = g; _gap0Set = true; _stillSinceMs = now;
          } else if (g > _gap0 + kMovingMm) {            // driving away (another rover)
            if (!_leaderMoving) _event = "Obstacle driving away: following it, no bypass";
            _leaderMoving = true;
            _gap0 = g; _stillSinceMs = now;
          } else if (g < _gap0 - kMovingMm) {            // coming closer while this rover stands
            _event = "Obstacle coming closer: standing, no bypass";
            _leaderMoving = false;
            _gap0 = g; _stillSinceMs = now;
          }
          if (_leaderMoving) {
            if (g >= kRestartMm) {
              _waitHold = false;
              _leaderMoving = false;
              finish(now, "Rover ahead far enough: driving on");
              return false;
            }
            if (now - _stillSinceMs < kWaitMs) return true;   // stand, it may drive on
            // it stopped again (no change for kWaitMs): from here on it counts as standing
            _leaderMoving = false;
            if (!blocked) {                                   // beyond kDecideMm: drive closer first
              _waitHold = false;
              finish(now, "Obstacle stopped a little further ahead: driving closer");
              return false;
            }
          }
          if (now - _stillSinceMs < kWaitMs - kSettleMs) return true;   // not still long enough
        } else if (now - _since < kWaitMs) {
          return false;
        }
        if (sides == SIDE_NONE) {   // narrow / near steps: only waiting is allowed here
          if (!_waitLogged) { _waitLogged = true; _event = "Obstacle 3 s: no bypass on this stretch, waiting"; }
          return false;
        }
        _waitHold = false;
        // start: remember the route, zero the dead reckoning
        _route = routeYaw;
        _sides = sides;
        _fwd = _lat = 0.0f;
        _failed = 0;
        _blockedChecks = 0;
        _revBudget = kReverseBudgetMm;
        _event = "Obstacle blocked 3 s: comparing left / right clearance";
        enter(State::CHECK, now);      // 2026-11-21: no straight reverse first
        break;
      }

      default:
        break;
    }

    // ---- the bypass owns the wheels from here on
    // 2026-11-23 (v7): follow the obstacle with the LiDAR and correct the sideways estimate with
    // the MEASURED position (this rover moves far less than its wheel commands suggest when one
    // side gets a small command, so the estimate alone straightened it before it had moved out)
    if (_state == State::SWING || _state == State::OUT || _state == State::PASS ||
        _state == State::BACK || _state == State::ALIGN) {
      trackUpdate(s);
      if (_trk) _lat = _latStart + (_edge0 - edgeNow());
    }
    switch (_state) {
      case State::CHECK:
        if (now - _since < kCheckMs) break;          // stand, let the ramp stop the rover
        plan(s, now);
        break;

      case State::SWING: {   // 2026-11-21: reverse curve, nose towards the chosen side
        // 2026-11-23: as a retry the nose is often already at 45 deg, so the old end condition
        // ("45 deg reached") ended it at once without moving (3 log lines in the same instant).
        // A retry now ends only after backing up kRetryBackMm (measured); it turns the nose on to
        // at most 45 + kRetryExtraDeg and backs up straight once that is reached.
        const float lim = _swingRetry ? kShiftAngleDeg + kRetryExtraDeg : kShiftAngleDeg;
        const float want = wrapDeg(_route + _dir * lim);
        const float err = wrapDeg(want - yaw);       // + = still has to turn LEFT
        const bool rearBlocked = sectorMinMm(s, 150, 210) < kRearClearMm;
        bool stuck = false;
        if (now - _swingWinMs >= kSwingNoRotMs) {
          stuck = fabsf(wrapDeg(yaw - _swingWinYaw)) < 3.0f;
          _swingWinMs = now;
          _swingWinYaw = yaw;
        }
        // 2026-11-21: backwards travel MEASURED: the obstacle's distance from the LiDAR grows by
        // the reverse (turning about the rover centre hardly changes it). The wheel estimate
        // (2x) and the time only as limits.
        const float nowDist = sectorMinMm(s, -60, 60);
        const float measured = (_swingDist0 < 9e8f && nowDist < 9e8f) ? nowDist - _swingDist0 : 0.0f;
        const float est = _swingFwd0 - _fwd;            // dead-reckoned mm backwards
        const float used = fmaxf(measured, 0.5f * est);
        const bool farBack = used >= _revBudget || est > kSwingMaxMm;
        const bool atAngle = err * _dir <= 5.0f;
        const bool done = _swingRetry ? used >= fminf(kRetryBackMm, _revBudget) : atAngle;
        if (done || rearBlocked || farBack || stuck || now - _since > kSwingMaxMs) {
          _revBudget = fmaxf(0.0f, _revBudget - fmaxf(0.0f, used));
          snprintf(_evBuf, sizeof _evBuf, "Bypass: turned %+.0f deg backing up%s, curving out %s",
                   wrapDeg(yaw - _swingStartYaw),
                   done ? "" : rearBlocked ? " (close behind)" : stuck ? " (not turning)"
                                           : farBack ? " (50 cm used)" : " (time)",
                   _dir > 0 ? "LEFT" : "RIGHT");
          _event = _evBuf;
          enter(State::OUT, now);
          break;
        }
        if (_swingRetry && atAngle) { heading(yaw, want, -kReverseCmd, l, r); break; }  // straight back
        if (_dir > 0) { l = -kSwingOuterCmd; r = -(kWeakLeft ? kSwingInnerLeftCmd : kSwingInnerCmd); }   // nose swings LEFT
        else          { l = -kSwingInnerCmd; r = -kSwingOuterCmd; }   // nose swings RIGHT
        break;
      }

      case State::OUT:
      case State::PASS:
      case State::BACK:
      case State::ALIGN: {
        float want = _route;
        if (_state == State::OUT) want = wrapDeg(_route + _dir * kShiftAngleDeg);
        if (_state == State::BACK) want = wrapDeg(_route - _dir * kBackAngleDeg);
        // own path check in the direction of travel
        if (pathBlocked(s)) {
          // 2026-11-21: something else ahead (wall, pillar) but the obstacle is already passed:
          // curve back to the route now instead of waiting in front of it
          if (_state == State::PASS && !obstacleAhead()) {
            _event = "Bypass: obstacle passed, curving back to the route";
            enter(State::BACK, now);
            break;
          }
          // past the obstacle, curving back / straightening, and something ELSE is ahead: the
          // bypass is done; the navigator and the normal obstacle stop take over from here
          if ((_state == State::BACK || _state == State::ALIGN) && obstacleBehind()) {
            finish(now, "Bypass done (something else ahead): back to the navigator");
            return false;
          }
          // on the way out something else ahead (pillar, wall) after some progress: straighten
          // up to the route heading and pass, instead of driving further out into it
          if (_state == State::OUT && progressMm() > 300.0f && _revBudget < 100.0f) {
            _event = "Bypass: something ahead on the way out, straightening to pass";
            enter(State::PASS, now);
            break;
          }
          // 2026-11-21: too close to turn away in the S-curve out: another reverse curve (up to 3
          // times, while the 50 cm reverse budget lasts), then wait and count the side as failed.
          if (_state != State::ALIGN && _outRetries < 3 && _revBudget >= 100.0f) {
            ++_outRetries;
            _laneExtra += 150.0f;        // and shift a bit further out before passing
            _event = "Bypass: too close, another reverse curve";
            startSwing(s, now, true);
            break;
          }
          if (!_pathPauseMs) { _pathPauseMs = now ? now : 1; _event = "Bypass: own path blocked, waiting"; }
          if (now - _pathPauseMs > kPathPauseMaxMs) { failSide(); toBlocked(now, "own path blocked"); break; }
          break;                                     // stand (target 0)
        }
        _pathPauseMs = 0;
        if (now - _since > kPhaseMaxMs) {
          if (_state == State::OUT) failSide();
          toBlocked(now, "phase took too long");
          break;
        }

        // OUT: straighten as soon as ONE of these is true (see the header)
        // 2026-11-23 (v7): the rover's side is kPassGapMm clear of the obstacle's edge, MEASURED
        // on the tracked obstacle (was: a lane whose length came from the wheel estimate - too
        // short on this rover, so it straightened before it had moved out)
        if (_state == State::OUT) {
          const char* why = nullptr;
          if (!_trk) why = "obstacle no longer seen";
          else if (gapNow() >= kPassGapMm + _laneExtra) { if (++_laneOk >= 2) why = "clear of the obstacle"; }
          else _laneOk = 0;
          if (!why && _dir * (_lat - _latStart) >= 1.3f * (_shiftAbs + _laneExtra))
            why = "planned shift reached";   // measured while tracked, else estimate
          if (!why && wallTooClose(s)) why = "wall 40 cm";
          if (why) {
            snprintf(_evBuf, sizeof _evBuf, "Bypass: straight on (%s)", why);
            _event = _evBuf;
            enter(State::PASS, now);
            break;
          }

          if (fabsf(_lat - (_latTarget - _dir * _shiftAbs)) > kMaxShiftMm) {
            failSide();
            toBlocked(now, "no free lane within the maximum shift");
            break;
          }
        }
        // 2026-11-22: the obstacle is BESIDE the rover (nothing of it ahead of the rover's front
        // any more): curve back by the same 45 degrees at once
        else if (_state == State::PASS && now - _since > 500 && !obstacleAhead()) {
          if (_trk) {
            _event = "Bypass: obstacle beside, curving back 45 deg";
            enter(fabsf(_lat) <= kRejoinLatMm ? State::ALIGN : State::BACK, now);
          } else {
            // 2026-11-23: not ahead and not beside (it went away): curve back 45 deg as well.
            // Straightening here left the rover ~1 m beside the route in open space, where no
            // wall following brings it back. BACK ends on the IMU (45 deg) or halfway (estimate),
            // and still stops for a wall within 40 cm or anything in its own path.
            _event = "Bypass: obstacle no longer seen, curving back 45 deg";
            enter(fabsf(_lat) <= kRejoinLatMm ? State::ALIGN : State::BACK, now);
          }
        }
        else if (_state == State::PASS && !_trk && progressMm() >= kPassMaxMm)
          enter(fabsf(_lat) <= kRejoinLatMm ? State::ALIGN : State::BACK, now);
        // 2026-11-22: straighten a bit EARLY (50 % of the shift left, estimate) - the estimate
        // can be far off on this rover, and stopping short is safer than crossing over towards
        // a wall; the navigator's wall following does the rest. Also at once if a wall on the
        // side it is moving back to comes within 40 cm.
        // (+ 2026-11-22: as soon as the 45-degree curve back is complete: straightening from 45
        //  degrees takes this slow-turning rover another ~0.5 m sideways by itself)
        // 2026-11-23 (v7): curving back, the obstacle still alongside and the rover's side closer
        // than kBackMinGapMm to it (measured): straighten now
        else if (_state == State::BACK && _trk && _tx1 > -200.0f && gapNow() < kBackMinGapMm) {
          _event = "Bypass: close to the obstacle, straightening";
          enter(State::ALIGN, now);
        }
        else if (_state == State::BACK && (_dir * _lat <= 0.50f * fabsf(_latTarget) ||
                                            fabsf(wrapDeg(yaw - want)) <= 10.0f ||
                                            wallTooClose(s, -_dir, true))) {
          _event = "Bypass: back near the route line, straightening";
          enter(State::ALIGN, now);
        }
        else if (_state == State::ALIGN && fabsf(wrapDeg(yaw - _route)) <= kAlignDoneDeg) {
          finish(now, "Bypass done: back on the route");
          return false;
        }
        heading(yaw, want, kForwardCmd, l, r);
        break;
      }

      case State::BLOCKED:
        if (now - _since < kRecheckMs) break;
        // 2026-11-21: sides that failed are tried again after 4 looks (~12 s)
        if (++_blockedChecks % 4 == 0) _failed = 0;
        // 2026-11-21: also the rover's own corridor straight ahead (robot frame): the route-line
        // check alone relies on the dead-reckoned sideways position, which is rough
        if (!pathAheadOccupied(s) && !corridorAheadOccupied(s) && !pathBlocked(s)) {   // gone
          if (fabsf(_lat) > 150.0f) {
            _dir = _lat > 0 ? +1 : -1;
            _latTarget = _lat;
            _event = "Path free again: S-curve back to the route";
            enter(State::BACK, now);
          } else {
            finish(now, "Path free again: back to the route");
            return false;
          }
          break;
        }
        plan(s, now);                  // a side may be free now (else stays BLOCKED)
        break;

      default:
        break;
    }
    return owns();
  }

  // Applied (ramped) wheel commands: dead reckoning relative to the route line.
  void noteAppliedDrive(float l, float r, uint32_t now) {
    if (_lastMs && owns() && isfinite(_yaw) && isfinite(_route)) {
      const float dt = constrain((now - _lastMs) * 0.001f, 0.0f, 0.1f);
      const float v = 0.5f * (l + r) * kMPerSecPerCmd * 1000.0f;   // mm/s, signed
      const float a = wrapDeg(_yaw - _route) * 0.01745329252f;
      _fwd += v * dt * cosf(a);
      _lat += v * dt * sinf(a);                                    // + = left of the route line
    }
    _lastMs = now;
  }

  const char* stateText() const {
    switch (_state) {
      case State::IDLE: return "-";
      case State::WAIT: return "obstacle: waiting";
      case State::CHECK: return "bypass: measuring sides";
      case State::OUT: return _dir > 0 ? "bypass: S-curve out LEFT" : "bypass: S-curve out RIGHT";
      case State::PASS: return "bypass: passing";
      case State::BACK: return "bypass: S-curve back";
      case State::ALIGN: return "bypass: straightening";
      case State::BLOCKED: return "obstacle: both sides blocked";
      case State::SWING: return _dir > 0 ? "bypass: reverse curve, nose LEFT" : "bypass: reverse curve, nose RIGHT";
      default: break;
    }
    return "?";
  }
  // Max 20 characters, for the box display.
  const char* oledText() const {
    switch (_state) {
      case State::WAIT: return "Obstacle: waiting";
      case State::CHECK: return "Bypass: measuring";
      case State::OUT: return _dir > 0 ? "Bypass: out LEFT" : "Bypass: out RIGHT";
      case State::PASS: return "Bypass: passing";
      case State::BACK: return "Bypass: back";
      case State::ALIGN: return "Bypass: straighten";
      case State::BLOCKED: return "Obstacle: blocked";
      case State::SWING: return "Bypass: turning back";
      default: return "";
    }
  }

  static float wrapDeg(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
  }

private:
  void enter(State st, uint32_t now) { _state = st; _since = now ? now : 1; _pathPauseMs = 0; _laneOk = 0; }
  void toBlocked(uint32_t now, const char* why) {
    snprintf(_evBuf, sizeof _evBuf, "Obstacle: no way around (%s) - waiting", why);
    _event = _evBuf;
    enter(State::BLOCKED, now);
  }
  void finish(uint32_t now, const char* why) {
    _event = why;
    _pausedMs = now - _startMs;
    _finished = true;
    _state = State::IDLE;
  }

  template <class S> static void xy(const S& s, int a, float& x, float& y, uint16_t& mm) {
    mm = s.lidarBinMm(S::lidarBin(a));
    x = mm * cosf(a * 0.01745329252f);
    y = -mm * sinf(a * 0.01745329252f);   // + = left
  }
  // 2026-11-21: something in the path within kDecideMm: a corridor of rover width + margin
  // (at 1.8 m the old +-12 deg sector would be 0.75 m wide and react to things beside the path)
  template <class S> static bool frontBlocked(const S& s) {
    // 2026-11-28 (v10): +-30 -> +-60 deg: at 45 cm the corridor edges are ~50 deg to the side
    for (int a = -60; a <= 60; ++a) {
      const uint16_t mm = s.lidarBinMm(S::lidarBin(a));
      if (mm < 200 || mm > kDecideMm) continue;
      const float y = mm * sinf(a * 0.01745329252f);
      if (fabsf(y) <= kHalfWidthMm + kMarginMm) return true;
    }
    return false;
  }
  // 2026-11-28 (v9): distance along the rover's axis to the nearest thing in the frontBlocked
  // corridor (out to kRestartMm + 0.5 m), 1e9 = nothing
  template <class S> static float frontGapMm(const S& s) {
    float g = 1e9f;
    for (int a = -60; a <= 60; ++a) {
      const uint16_t mm = s.lidarBinMm(S::lidarBin(a));
      if (mm < 200 || mm > kRestartMm + 500.0f) continue;
      const float x = mm * cosf(a * 0.01745329252f), y = mm * sinf(a * 0.01745329252f);
      if (fabsf(y) <= kHalfWidthMm + kMarginMm && x < g) g = x;
    }
    return g;
  }
  template <class S> static float sectorMinMm(const S& s, int a0, int a1) {
    float m = 1e9f;
    for (int a = a0; a <= a1; ++a) {
      const uint16_t mm = s.lidarBinMm(S::lidarBin(a > 180 ? a - 360 : a));
      if (mm >= 200 && mm < m) m = mm;
    }
    return m;
  }
  // A box of rover width + 100 mm ahead of the rover (robot frame), forward or backward.
  template <class S> bool pathBlocked(const S& s) const {
    for (int a = -90; a <= 90; ++a) {
      float x, y; uint16_t mm;
      xy(s, a, x, y, mm);
      if (mm < 200) continue;
      if (x > 150.0f && x < kSweepMm && fabsf(y) < kHalfWidthMm + 100.0f) return true;
    }
    return false;
  }
  // Something in the rover's corridor on the ROUTE line ahead (BLOCKED re-check).
  template <class S> bool pathAheadOccupied(const S& s) const {
    const float c = cosf(wrapDeg(_route - _yaw) * 0.01745329252f), sn = sinf(wrapDeg(_route - _yaw) * 0.01745329252f);
    for (int a = -90; a <= 90; ++a) {
      float x, y; uint16_t mm;
      xy(s, a, x, y, mm);
      if (mm < 200) continue;
      const float rx = x * c + y * sn, ry = -x * sn + y * c;     // route frame
      if (rx > 150.0f && rx < 2000.0f && fabsf(ry + _lat) < kHalfWidthMm + kMarginMm) return true;
    }
    return false;
  }
  // 2026-11-21: something straight ahead of the rover itself (robot frame, 0.15-2 m)
  template <class S> bool corridorAheadOccupied(const S& s) const {
    for (int a = -60; a <= 60; ++a) {
      float x, y; uint16_t mm;
      xy(s, a, x, y, mm);
      if (mm < 200) continue;
      if (x > 150.0f && x < 2000.0f && fabsf(y) < kHalfWidthMm + kMarginMm) return true;
    }
    return false;
  }
  // 2026-11-22: something within kWallLimitMm of the rover's side, on the side it moves out to
  // (route frame, from just behind to 0.7 m ahead)
  // aheadOnly: only from 0.3 m ahead (used on the way BACK, where the obstacle itself is beside
  // the rover on that side and must not count)
  template <class S> bool wallTooClose(const S& s, int side = 0, bool aheadOnly = false) const {
    if (!side) side = _dir;   // + = left
    const float rxMin = aheadOnly ? 300.0f : -250.0f, rxMax = aheadOnly ? 900.0f : 700.0f;
    const float a0 = wrapDeg(_route - _yaw) * 0.01745329252f;
    const float c = cosf(a0), sn = sinf(a0);
    for (int a = -150; a <= 150; ++a) {
      float x, y; uint16_t mm;
      xy(s, a, x, y, mm);
      if (mm < 200) continue;
      const float rx = x * c + y * sn, ry = -x * sn + y * c;   // route frame, + = left
      if (rx < rxMin || rx > rxMax || ry * side <= 0.0f) continue;
      if (fabsf(ry) < kHalfWidthMm + kWallLimitMm) return true;
    }
    return false;
  }
  // ---- 2026-11-23 (v7): the tracked obstacle -------------------------------------------------
  // A box around the obstacle in the ROUTE frame, relative to the rover (x along the route, y + =
  // left). Each pass it is re-measured from the LiDAR returns within kTrackGateMm of the old box
  // (the rover moves a few cm per pass; the rotation comes from the IMU). The box may not creep
  // along a wall: at most 0.3 m wider than when the side was chosen (kept on the passed edge) and
  // at most 1.5 m deep.
  template <class S> void trackInit(const S& s, float xMin, float xMax, float yMin, float yMax) {
    const float a0 = wrapDeg(_route - _yaw) * 0.01745329252f;
    const float c = cosf(a0), sn = sinf(a0);
    float x0 = 1e9f, x1 = -1e9f, y0 = 1e9f, y1 = -1e9f;
    int n = 0;
    for (int a = -179; a <= 180; ++a) {
      float x, y; uint16_t mm;
      xy(s, a, x, y, mm);
      if (mm < 200 || x < xMin - 30.0f || x > xMax + 30.0f || y < yMin - 30.0f || y > yMax + 30.0f) continue;
      const float rx = x * c + y * sn, ry = -x * sn + y * c;
      x0 = fminf(x0, rx); x1 = fmaxf(x1, rx); y0 = fminf(y0, ry); y1 = fmaxf(y1, ry); ++n;
    }
    _trk = n >= 2;
    _trkMiss = 0;
    if (!_trk) return;
    _tx0 = x0; _tx1 = x1; _ty0 = y0; _ty1 = y1;
    _tw0 = y1 - y0;
    _tx0Plan = x0;
    _edge0 = edgeNow();
  }
  template <class S> void trackUpdate(const S& s) {
    if (!_trk) return;
    const float a0 = wrapDeg(_route - _yaw) * 0.01745329252f;
    const float c = cosf(a0), sn = sinf(a0);
    float x0 = 1e9f, x1 = -1e9f, y0 = 1e9f, y1 = -1e9f;
    int n = 0;
    for (int a = -179; a <= 180; ++a) {
      float x, y; uint16_t mm;
      xy(s, a, x, y, mm);
      if (mm < 200 || mm > 4000) continue;
      const float rx = x * c + y * sn, ry = -x * sn + y * c;
      if (rx < _tx0 - kTrackGateMm || rx > _tx1 + kTrackGateMm ||
          ry < _ty0 - kTrackGateMm || ry > _ty1 + kTrackGateMm) continue;
      x0 = fminf(x0, rx); x1 = fmaxf(x1, rx); y0 = fminf(y0, ry); y1 = fmaxf(y1, ry); ++n;
    }
    if (n < 2) { if (++_trkMiss >= kTrackLostPasses) _trk = false; return; }
    _trkMiss = 0;
    const float wMax = _tw0 + 300.0f;
    if (y1 - y0 > wMax) { if (_dir > 0) y0 = y1 - wMax; else y1 = y0 + wMax; }
    if (x1 - x0 > 1500.0f) x1 = x0 + 1500.0f;
    _tx0 = x0; _tx1 = x1; _ty0 = y0; _ty1 = y1;
  }
  // the obstacle's edge on the side the rover passes (route frame, relative to the rover)
  float edgeNow() const { return _dir > 0 ? _ty1 : _ty0; }
  // sideways gap: rover side -> obstacle edge (measured; negative = overlapping lanes)
  float gapNow() const { return -_dir * edgeNow() - kHalfWidthMm; }
  // some part of the obstacle still ahead of the rover's front (lost = not ahead)
  bool obstacleAhead() const { return _trk && _tx1 > 200.0f; }
  // the whole obstacle behind the rover's centre (lost = behind)
  bool obstacleBehind() const { return !_trk || _tx1 < -150.0f; }
  // forward progress since the side was chosen: measured on the obstacle while tracked
  float progressMm() const { return _trk ? _tx0Plan - _tx0 : _fwd - _fwdAtPlan; }

  template <class S> void startSwing(const S& s, uint32_t now, bool retry = false) {
    _swingRetry = retry;
    _swingWinMs = now;
    _swingWinYaw = _yaw;
    _swingStartYaw = _yaw;
    _swingFwd0 = _fwd;
    _swingDist0 = sectorMinMm(s, -60, 60);   // 2026-11-21: measured reverse (see SWING)
    enter(State::SWING, now);
  }
  void failSide() { _failed |= (_dir > 0) ? SIDE_LEFT : SIDE_RIGHT; }

  // The obstacle: nearest return in the route corridor ahead (within 2.5 m), grown to both sides
  // over neighbouring LiDAR returns closer than kClusterGapMm to the previous one (up to 3
  // missing bins). Returns the number of points; extents in the robot frame.
  template <class S> int obstacleCluster(const S& s, float hwm, float& xMin, float& xMax,
                                         float& yMin, float& yMax) const {
    int seed = 1000;
    float best = 1e9f;
    for (int a = -45; a <= 45; ++a) {
      float x, y; uint16_t mm;
      xy(s, a, x, y, mm);
      if (mm < 200 || x < 200.0f || x > 2500.0f || fabsf(y + _lat) > hwm + 150.0f) continue;
      if (x < best) { best = x; seed = a; }
    }
    if (seed == 1000) return 0;
    int n = 0;
    float sx, sy; uint16_t smm;
    xy(s, seed, sx, sy, smm);
    xMin = xMax = sx; yMin = sy; yMax = sy; n = 1;
    for (int dirA = -1; dirA <= 1; dirA += 2) {
      float px = sx, py = sy;
      int miss = 0;
      for (int a = seed + dirA; a >= -150 && a <= 150; a += dirA) {
        float x, y; uint16_t mm;
        xy(s, a, x, y, mm);
        if (mm >= 200 && hypotf(x - px, y - py) <= kClusterGapMm) {
          xMin = fminf(xMin, x); xMax = fmaxf(xMax, x); yMin = fminf(yMin, y); yMax = fmaxf(yMax, y);
          px = x; py = y; ++n; miss = 0;
        } else if (++miss > 3) {
          break;
        }
      }
    }
    return n;
  }

  // Measure the obstacle and both sides (rover heading ~ route heading after reversing).
  template <class S> void plan(const S& s, uint32_t now) {
    const float hwm = kHalfWidthMm + kMarginMm;
    // 2026-11-21: the obstacle is the CLUSTER around the nearest return in the path (route
    // corridor, within 2.5 m) - not every return within 1.2 m of the route line, which merged a
    // nearby wall or pillar into the obstacle and closed that side.
    float xMin = 1e9f, xMax = -1e9f, yMin = 1e9f, yMax = -1e9f;
    const int n = obstacleCluster(s, hwm, xMin, xMax, yMin, yMax);
    // 2026-11-21: wider than kWallWidthMm across the path: a wall / building (or a whole group
    // of people), nothing to drive around. Hand back; the normal 1 m stop holds the rover there
    // if it really is in the way.
    if (n >= 2 && yMax - yMin > kWallWidthMm) {
      finish(now, "Obstacle wider than 1.5 m (wall?): back to the navigator");
      return;
    }
    if (n < 2) {   // nothing in front any more
      if (fabsf(_lat) > 150.0f) { _dir = _lat > 0 ? +1 : -1; _latTarget = _lat; enter(State::BACK, now); }
      else finish(now, "Obstacle gone: back to the route");
      return;
    }
    // free gap beyond the obstacle edge, per side (things within 1.5 m before/after it)
    float gapL = 1e9f, gapR = 1e9f;
    for (int a = -170; a <= 170; ++a) {
      float x, y; uint16_t mm;
      xy(s, a, x, y, mm);
      if (mm < 200 || x < -300.0f || x > xMin + kPassExtraMm + 1500.0f) continue;
      if (y > yMax + 1.0f) gapL = fminf(gapL, y - yMax);
      if (y < yMin - 1.0f) gapR = fminf(gapR, yMin - y);
    }
    const float need = 2.0f * hwm;
    // 2026-11-22: a side counts only with 0.2 m to spare: this rover curves wide, and squeezing
    // through a gap that is only just wide enough ended with it wedged at the facade (narrow E
    // colonnade in the simulation). Both sides too narrow: wait for the obstacle to go.
    const float needSide = need + 200.0f;
    const uint8_t allowed = _sides & (uint8_t)~_failed;   // 2026-11-21: not a side that just failed
    const bool okL = (allowed & SIDE_LEFT) && gapL >= needSide && (yMax + hwm) <= kMaxShiftMm;
    const bool okR = (allowed & SIDE_RIGHT) && gapR >= needSide && (-yMin + hwm) <= kMaxShiftMm;
    if (!okL && !okR) {
      if (_state != State::BLOCKED) {
        snprintf(_evBuf, sizeof _evBuf, "Obstacle: no way around (gap L %.1f / R %.1f m%s) - waiting",
                 fminf(gapL, 9999.0f) / 1000.0f, fminf(gapR, 9999.0f) / 1000.0f,
                 _failed ? ", tried" : "");
        _event = _evBuf;
        enter(State::BLOCKED, now);
      } else {
        _since = now;    // look again later
      }
      return;
    }
    // 2026-11-21: the wider side; about equal (within 0.2 m): RIGHT, this rover's stronger side
    // 2026-11-21: only one side has room -> that side. Both have room -> the SHORTER way
    // around (the side where the obstacle ends sooner), unless that side is tight; the wider gap
    // only breaks a tie. (Wider-gap-first sent the rover round the far side of a board.)
    // A side whose gap is only just wide enough ("tight", < need + 0.4 m) loses against a roomy
    // one: this rover curves wide and would end up at the wall / pillar on a tight side.
    int dir = okL ? +1 : -1;
    if (okL && okR) {
      const bool tightL = gapL < need + 400.0f, tightR = gapR < need + 400.0f;
      const float wayL = yMax + hwm, wayR = -yMin + hwm;      // sideways shift needed
      if (tightL != tightR) dir = tightL ? -1 : +1;
      // 2026-11-23 (v8): RIGHT unless the right way round is clearly longer (> 0.5 m more shift):
      // going round on the left needs right turns, which this rover can hardly make (kWeakLeft)
      else if (kPreferRight && wayR <= wayL + 500.0f) dir = -1;
      else if (fabsf(wayL - wayR) > 150.0f) dir = (wayL < wayR) ? +1 : -1;
      else dir = (gapL >= gapR) ? +1 : -1;
    }
    const float shift = dir > 0 ? yMax + hwm : yMin - hwm;   // robot frame, sideways
    _outRetries = 0;
    _laneExtra = 0.0f;
    _dir = dir;
    _latTarget = _lat + shift;
    _latStart = _lat;
    _shiftAbs = fabsf(shift);
    _fwdAtPlan = _fwd;
    trackInit(s, xMin, xMax, yMin, yMax);   // 2026-11-23 (v7)
    snprintf(_evBuf, sizeof _evBuf, "Bypass %s: shift %.1f m (gap L %.1f / R %.1f m)",
             dir > 0 ? "LEFT" : "RIGHT", fabsf(shift) / 1000.0f,
             fminf(gapL, 9999.0f) / 1000.0f, fminf(gapR, 9999.0f) / 1000.0f);
    _event = _evBuf;
    // 2026-11-21: short reverse curve first while the 50 cm budget lasts, else curve out forward
    if (_revBudget >= 100.0f && sectorMinMm(s, 150, 210) >= kRearClearMm) startSwing(s, now);
    else enter(State::OUT, now);
  }

  // Heading hold, forward (cmd > 0) or straight back (cmd < 0). Both sides keep cmd's sign.
  void heading(float yaw, float want, float cmd, float& l, float& r) {
    const float err = wrapDeg(yaw - want);            // + = rover left of the wanted heading
    const float raw = fabsf(err) <= kHeadingDeadDeg ? 0.0f : kHeadingGain * err;
    _corr += 0.35f * (raw - _corr);
    const float lim = fminf(kHeadingClamp, fabsf(cmd) - 0.02f);
    const float c = constrain(_corr, -lim, lim);
    l = cmd + c;
    r = cmd - c;
    // 2026-11-23 (v8): forward RIGHT turn on this rover: 0.35 / 0.09 does not turn it (kWeakLeft),
    // so the right (inner) side goes down towards 0 as the correction grows (0.35 / 0.00 at the
    // limit); the outer side stays within the 0.35 turn limit
    if (kWeakLeft && cmd > 0.0f && c > 0.0f && lim > 0.0f) {
      l = fminf(cmd + c, kSwingOuterCmd);
      r = fmaxf(0.0f, cmd * (1.0f - c / lim));
    }
  }

  State _state = State::IDLE;
  uint32_t _since = 0, _startMs = 0, _pausedMs = 0, _lastMs = 0, _pathPauseMs = 0;
  bool _waitLogged = false, _finished = false;
  float _yaw = NAN, _route = NAN, _corr = 0.0f;
  float _fwd = 0, _lat = 0;
  uint8_t _outRetries = 0, _failed = 0, _blockedChecks = 0;
  float _laneExtra = 0.0f;
  uint32_t _swingWinMs = 0;
  float _revBudget = 0.0f;   // 2026-11-21: mm of reversing left for this obstacle
  bool _swingRetry = false;  // 2026-11-23: the reverse curve is a retry (see SWING)
  float _latStart = 0.0f;    // 2026-11-21: sideways position when the side was chosen
  float _swingDist0 = 1e9f;  // 2026-11-21: obstacle distance when the reverse curve started
  bool _waitHold = false;    // 2026-11-21: WAIT holds the rover stopped (bypass allowed here)
  bool _leaderMoving = false;  // 2026-11-28 (v9): the thing ahead drives away
  bool _gap0Set = false;
  float _gap0 = 0.0f;          // 2026-11-28 (v9): gap when it last counted as "not moving"
  uint32_t _stillSinceMs = 0;
  float _swingWinYaw = 0, _swingStartYaw = 0, _swingFwd0 = 0;   // 2026-11-21
  float _latTarget = 0, _fwdAtPlan = 0, _shiftAbs = 0;
  // 2026-11-23 (v7): tracked obstacle (route frame, relative to the rover)
  bool _trk = false;
  uint8_t _trkMiss = 0;
  float _tx0 = 0, _tx1 = 0, _ty0 = 0, _ty1 = 0, _tw0 = 0, _tx0Plan = 0, _edge0 = 0;
  int _dir = 1;
  uint8_t _laneOk = 0;
  uint8_t _sides = SIDE_BOTH;
  const char* _event = nullptr;
  char _evBuf[80] = "";
};
