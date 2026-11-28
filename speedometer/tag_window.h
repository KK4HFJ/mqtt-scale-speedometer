// tag_window.h: which RFID tags belong to the train that was just timed. No hardware in
// it, so it's tested on a PC (test/speedo_test.cpp) as well as run on the ESP32.
//
// The reader keeps a short list of the tags it has seen and when. When a reading is ready
// (after the whole train has cleared the sensors), every distinct tag seen since a little
// before the timing started belongs to that train: the lead loco, and any others in a
// lash-up, in the order they passed. A loco parked on the reader is reported once, not
// every time the reader sees it again.
#pragma once
#include <stdint.h>
#include <string.h>

struct TagSeen { char uid[15]; uint32_t ms; };      // up to 7-byte UID as hex

class RecentTags {
 public:
  static const int N = 12;

  // Record a tag. Returns true when it's news (a different tag, or the same one after
  // a gap of repeatMs), which is when it's worth publishing as a "tag" event.
  bool add(const char *uid, uint32_t nowMs, uint32_t repeatMs = 3000) {
    for (int i = 0; i < N; i++) {
      if (used_[i] && !strcmp(t_[i].uid, uid)) {
        bool news = nowMs - t_[i].ms >= repeatMs;
        t_[i].ms = nowMs;          // seen again: refresh, keep its place in the order
        if (news) order_[i] = ++seq_;
        return news;
      }
    }
    int slot = 0;                  // new tag: a free slot, or the oldest one
    for (int i = 0; i < N; i++) {
      if (!used_[i]) { slot = i; break; }
      if (order_[i] < order_[slot]) slot = i;
    }
    strncpy(t_[slot].uid, uid, sizeof t_[slot].uid - 1);
    t_[slot].uid[sizeof t_[slot].uid - 1] = 0;
    t_[slot].ms = nowMs;
    used_[slot] = true;
    order_[slot] = ++seq_;
    return true;
  }

  // The distinct tags last seen at or after sinceMs, in the order they arrived.
  int since(uint32_t sinceMs, uint32_t nowMs, const char *out[], int max) const {
    int n = 0;
    uint32_t after = 0;
    while (n < max) {              // pick the next one in arrival order (N is small)
      int best = -1;
      for (int i = 0; i < N; i++) {
        if (!used_[i] || order_[i] <= after) continue;
        if (nowMs - t_[i].ms > nowMs - sinceMs) continue;   // older than the window (wrap-safe)
        if (best < 0 || order_[i] < order_[best]) best = i;
      }
      if (best < 0) break;
      out[n++] = t_[best].uid;
      after = order_[best];
    }
    return n;
  }

 private:
  TagSeen t_[N] = {};
  bool used_[N] = {};
  uint32_t order_[N] = {};
  uint32_t seq_ = 0;
};
