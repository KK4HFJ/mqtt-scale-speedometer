// speedo_core.h: the timing logic of the scale speedometer, with no hardware in it,
// so it can be tested on a PC (test/speedo_test.cpp) as well as run on the ESP32.
//
// Two sensors, A and B, a known distance apart. Whichever is covered first starts the
// clock and the other one stops it, so trains are timed in BOTH directions (the 2016
// sketch only timed A then B). After a reading, both sensors must stay clear for
// clearMs before the next train can start, so the gaps between cars of the same train
// don't start a new timing. A timing that never finishes (the train stopped or backed
// out) is dropped after timeoutMs.
#pragma once
#include <stdint.h>

struct SpeedoReading {
  bool valid;
  char dir[3];          // "AB" or "BA"
  uint32_t us;          // time between the two sensors, microseconds
  float scaleMph;
  float scaleKmh;
};

class SpeedoCore {
 public:
  enum State { IDLE, TIMING_AB, TIMING_BA, WAIT_CLEAR };

  // distanceIn: sensor spacing in inches. scale: 87 for HO, 160 for N, 48 for O, 64 for S...
  SpeedoCore(float distanceIn, float scale, uint32_t timeoutMs = 30000, uint32_t clearMs = 2000)
      : distanceIn_(distanceIn), scale_(scale), timeoutUs_(timeoutMs * 1000UL),
        clearUs_(clearMs * 1000UL) {}

  void setDistance(float in) { distanceIn_ = in; }
  void setScale(float s) { scale_ = s; }
  State state() const { return state_; }
  bool timedOut() { bool t = timedOut_; timedOut_ = false; return t; }

  // Call as often as possible with each sensor's state (true = covered) and the time in
  // microseconds. Returns a valid reading once per train.
  SpeedoReading update(bool a, bool b, uint32_t nowUs) {
    SpeedoReading r = {false, "", 0, 0, 0};
    switch (state_) {
      case IDLE:
        if (a && !b) { start_ = nowUs; state_ = TIMING_AB; }
        else if (b && !a) { start_ = nowUs; state_ = TIMING_BA; }
        else if (a && b) { lastBusy_ = nowUs; state_ = WAIT_CLEAR; }   // can't tell: skip this train
        break;
      case TIMING_AB:
      case TIMING_BA: {
        bool stop = (state_ == TIMING_AB) ? b : a;
        uint32_t dt = nowUs - start_;
        if (stop) {
          r = compute(dt, state_ == TIMING_AB ? "AB" : "BA");
          lastBusy_ = nowUs;
          state_ = WAIT_CLEAR;
        } else if (dt > timeoutUs_) {
          timedOut_ = true;
          lastBusy_ = nowUs;
          state_ = WAIT_CLEAR;
        }
        break;
      }
      case WAIT_CLEAR:
        if (a || b) lastBusy_ = nowUs;
        else if (nowUs - lastBusy_ >= clearUs_) state_ = IDLE;
        break;
    }
    return r;
  }

  // real inches per second -> scale miles per hour
  static float scaleMph(float distanceIn, float seconds, float scale) {
    if (seconds <= 0) return 0;
    return (distanceIn / seconds) * 3600.0f / 63360.0f * scale;
  }

 private:
  SpeedoReading compute(uint32_t dt, const char *dir) {
    SpeedoReading r;
    r.valid = dt > 0;
    r.dir[0] = dir[0]; r.dir[1] = dir[1]; r.dir[2] = 0;
    r.us = dt;
    r.scaleMph = scaleMph(distanceIn_, dt / 1e6f, scale_);
    r.scaleKmh = r.scaleMph * 1.609344f;
    return r;
  }

  float distanceIn_, scale_;
  uint32_t timeoutUs_, clearUs_;
  State state_ = IDLE;
  uint32_t start_ = 0, lastBusy_ = 0;
  bool timedOut_ = false;
};
