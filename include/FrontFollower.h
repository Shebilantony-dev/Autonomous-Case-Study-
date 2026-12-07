#pragma once
#include <Arduino.h>
#include <math.h>
#include "ObstacleBypass.h"   // one rover width for both modules (kHalfWidthMm, PLACEHOLDER)

// =============================================================================================
// FrontFollower - slow down for a rover / person ahead, stop smoothly at 30 cm (Team B4)
// =============================================================================================
// 2026-11-28 v1: adaptive-cruise idea (slow from 3 m, crawl below 2 m).
// 2026-11-28 v2 (team decision): no slowing before 1 m. Distances from the rover's FRONT:
//
//   gap >= 1.0 m        normal speed (the navigator's command, unchanged)
//   1.0 m .. 0.3 m      speed lowered in step with the gap, down to kFloorCmd (0.22, the lowest
//                       command that still moves this rover - kSlowFloorCmd in main.cpp)
//   <= 0.3 m            STOP: target 0, MotorRamp brings the rover down on its NORMAL S-curve
//                       (no cut). Drives on when the gap is kRestartMm again.
// 2026-12-03 (v2b): the 0.3 m is now where the rover STANDS. The stop starts kRollMm earlier
//   (0.5 m), because the rover rolls on ~17-24 cm from the crawl (tests 3-5: stop at 30 cm, stood
//   at ~15-20 cm). Speed now falls to the crawl at 0.5 m instead of 0.3 m. kNoseMm 150 -> 70
//   (measured), kRestartMm 500 -> 700 (keeps 0.2 m between stop and restart).
//
// The same for other rovers and for people. The gap is measured with the LiDAR in the rover's
// own corridor (rover width + kMarginMm each side), so something a little to the side of the
// centre line is seen too (the old +-12 deg front sector is only +-10 cm wide at 0.5 m).
//
// Walls are not handled here: a LiDAR cluster wider than kWallWidthMm (1.5 m) is a facade; the
// navigator's own triggers and ObstacleSafety (also 1.0 m / 30 cm since fix 30) handle those.
// LIMIT: a rover standing right against a wall can merge with it and is then not seen here;
// ObstacleSafety still slows and stops for it.
//
// Used only while a navigator drives a straight / wall-following stretch (the same condition as
// the bypass). Curves: ObstacleSafety. Forward commands only.
//
// ESTIMATE, not measured: from the 0.22 crawl the normal S-curve takes ~1.1 s and the rover rolls
// ~10 cm (speed per command is a PLACEHOLDER), so it should end up roughly 20 cm away.
// All values PROVISIONAL unless marked. Status: compiled only (host syntax check + host test of
// the speed law with a fake LiDAR). Not run on the rover.
class FrontFollower {
public:
  // LiDAR centre -> rover front. 2026-12-03: 150 PLACEHOLDER -> ObstacleBypass::kNoseMm (70, measured)
  static constexpr float    kNoseMm       = ObstacleBypass::kNoseMm;
  static constexpr float    kSlowMm       = 1000.0f; // team: start slowing at 1 m from the front
  static constexpr float    kStopMm       = 300.0f;  // team: rover STANDS 30 cm from it (front)
  static constexpr float    kRollMm       = ObstacleBypass::kStopRollMm;   // 200, measured roll-on
  static constexpr float    kStopAtMm     = kStopMm + kRollMm;  // 2026-12-03: start the stop here
  static constexpr float    kRestartMm    = 700.0f;  // PROVISIONAL: drive on again (was 500)
  static constexpr float    kFloorCmd     = 0.22f;   // = kSlowFloorCmd (main.cpp), runs Z1-R3
  static constexpr float    kWallWidthMm  = ObstacleBypass::kWallWidthMm;   // 1.5 m
  static constexpr float    kClusterGapMm = ObstacleBypass::kClusterGapMm;  // 0.3 m
  static constexpr float    kCorridorMm   = ObstacleBypass::kHalfWidthMm + ObstacleBypass::kMarginMm;
  static constexpr float    kRangeMm      = kSlowMm + kNoseMm + 400.0f;      // LiDAR range used

  enum class State : uint8_t { OFF, FREE, SLOWING, STOP };

  void reset() { _state = State::OFF; _gap = 1e9f; }

  // Once per loop pass. active: autonomous run, a navigator follows a straight / wall stretch.
  template <class S> void update(const S& s, bool active, uint32_t now) {
    (void)now;
    if (!active || !s.lidarOk()) {
      if (_state != State::OFF) reset();
      return;
    }
    const float g = gapFrontMm(s);   // from the rover's front, 1e9 = nothing followed
    _gap = g;

    State st;
    if (_state == State::STOP && g < kRestartMm) st = State::STOP;       // hysteresis
    else if (g <= kStopAtMm) st = State::STOP;
    else if (g < kSlowMm) st = State::SLOWING;
    else st = State::FREE;

    if (st != _state) {
      const State was = _state;
      _state = st;
      _evBuf[0] = 0;
      if (st == State::STOP)
        snprintf(_evBuf, sizeof _evBuf, "Follow: %.0f cm ahead, stopping smoothly", g / 10.0f);
      else if (was == State::STOP)
        snprintf(_evBuf, sizeof _evBuf, "Follow: gap %.0f cm, driving on", g / 10.0f);
      else if (st == State::SLOWING)
        snprintf(_evBuf, sizeof _evBuf, "Follow: something %.2f m ahead, slowing", g / 1000.0f);
      else if (st == State::FREE && was == State::SLOWING)
        snprintf(_evBuf, sizeof _evBuf, "Follow: path ahead clear, normal speed");
      if (_evBuf[0]) _event = _evBuf;
    }
  }

  // Applied to the navigator's command. STOP: target 0 (MotorRamp NORMAL S-curve does the rest).
  // SLOWING: both sides scaled by the same factor, so the heading-hold difference keeps its shape.
  void limit(float& l, float& r) const {
    if (_state == State::STOP) { l = r = 0.0f; return; }
    if (_state != State::SLOWING) return;
    if (l < 0.0f || r < 0.0f) return;                       // forward only
    const float m = fmaxf(l, r);
    if (m <= kFloorCmd) return;
    const float k = constrain((_gap - kStopAtMm) / (kSlowMm - kStopAtMm), 0.0f, 1.0f);
    const float cap = kFloorCmd + (m - kFloorCmd) * k;
    if (m > cap) { l *= cap / m; r *= cap / m; }
  }

  State state() const { return _state; }
  float gapMm() const { return _gap; }          // from the rover's front, 1e9 = nothing followed
  const char* takeEvent() { const char* e = _event; _event = nullptr; return e; }
  const char* stateText() const {
    switch (_state) {
      case State::FREE: return "free";
      case State::SLOWING: return "slowing";
      case State::STOP: return "stop";
      default: return "off";
    }
  }

private:
  // Gap from the rover's front to the nearest thing in its corridor ahead, or 1e9 if there is
  // nothing, or if it is a wall (cluster wider than kWallWidthMm).
  template <class S> static float gapFrontMm(const S& s) {
    int seed = 1000;
    float best = 1e9f, sx = 0.0f, sy = 0.0f;
    for (int a = -60; a <= 60; ++a) {
      float x, y; uint16_t mm;
      xy(s, a, x, y, mm);
      if (mm < 200 || mm > kRangeMm || x < kNoseMm || fabsf(y) > kCorridorMm) continue;   // v2b: 150 -> kNoseMm
      if (x < best) { best = x; seed = a; sx = x; sy = y; }
    }
    if (seed == 1000) return 1e9f;
    float yMin = sy, yMax = sy;      // grow the cluster to both sides
    for (int dirA = -1; dirA <= 1; dirA += 2) {
      float px = sx, py = sy;
      int miss = 0;
      for (int a = seed + dirA; a >= -150 && a <= 150; a += dirA) {
        float x, y; uint16_t mm;
        xy(s, a, x, y, mm);
        if (mm >= 200 && hypotf(x - px, y - py) <= kClusterGapMm) {
          yMin = fminf(yMin, y); yMax = fmaxf(yMax, y);
          px = x; py = y; miss = 0;
          if (yMax - yMin > kWallWidthMm) return 1e9f;   // a facade: not handled here
        } else if (++miss > 3) {
          break;
        }
      }
    }
    return fmaxf(0.0f, best - kNoseMm);
  }
  template <class S> static void xy(const S& s, int a, float& x, float& y, uint16_t& mm) {
    mm = s.lidarBinMm(S::lidarBin(a));
    x = mm * cosf(a * 0.01745329252f);
    y = -mm * sinf(a * 0.01745329252f);   // + = left (same as ObstacleBypass)
  }

  State _state = State::OFF;
  float _gap = 1e9f;
  const char* _event = nullptr;
  char _evBuf[80] = "";
};
