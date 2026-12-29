/*
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
*/

#ifndef BOARD_DRIVERS_RACE_OPEN_H
#define BOARD_DRIVERS_RACE_OPEN_H

// Part of the race slot driver (board/drivers/race.h).

#include "board/drivers/race_declarations.h"
#include "board/drivers/race_timing.h"

// Whether the bus is open behind the receiver's beacon. RACE_READ_BURST (race_bus_hold.h) rests on the receiver's own
// frames: queued behind the beacon, all below the sender's ID, they keep the sender's frame off the bus past the read.
// PX2G, PX2H, PX2D, PW8G, SH32, PWK1 and PYFB do (six frames, to 1.65 ms after 0xFD's start). SHBT, PW67, PXFG, PXM7 and
// PYKB do not: the radar's frame comes straight behind 0xFD, and a read there is one on a free bus. It was answered as
// the burst's three times on a tester's SHBT-188K2-F, got no hold, and cruise ended.
//
// A frame from the sender's ID up cannot get the bus while the burst is pending. So a cycle is open when the first such
// frame starts within RACE_OPEN_US of the beacon's start. The receiver's own (the echo) says nothing: a PYFB's 0x21F
// ends its burst. Received frames only, so none of ours.
//
// A cycle whose hold ended at the beacon counts apart. The sender's frame, kept back, is certain to be pending then: on
// an open bus it comes straight behind the beacon (a PW67: within RACE_OPEN_US in 721 of 906 such cycles), on a closed one
// behind the burst (two PX2G: 1607 us at the earliest in 16,324), and a gap in the burst shows every time instead of
// when something happens to be waiting. No other closed car has such a sample, and the SH32's burst has gaps, so
// RACE_OPEN_NEED is not enough here: these go up one and down one, to RACE_OPEN_HELD. A race with a hold in every cycle
// from its first has no other cycles, and lost 71 to 100 % of its reads for want of these. A hold on across the beacon (a
// timed one, the measurement's) hides what is behind it: those cycles do not count.
//
// Panda clock, receive time less the frame's length, the radar's frame unheld (RCT1, 691 segments, 14 cars, 2026-12-26):
// of 12,821 that start within 1.9 ms of 0xFD on closed cars none is before 1583 us, but for four of the SH32's (753 to
// 1005); on open ones they start from 134 us on, 62 to 87 % of them by RACE_OPEN_US. PWK1 and PYFB have no such sample: by
// the logs' order and frame lengths none in 126,984 cycles, 996 of them the PYFB's. The panda's interrupt for the beacon may run late, by over
// 1.7 ms one time in a thousand, and what follows then looks that much sooner: 6 in 40 on a PX2G by the stamps alone. So
// the beacon counts from where its schedule had it if that is sooner. SH32's few (2 in 100 cycles at most) are why it
// takes RACE_OPEN_NEED.
// An open car is found out in 100 cycles at the median and in 242 at p95 on the slowest (order and lengths alone). Until
// then the driver goes on as if the bus were closed. Found out, it stays so until the mode is set again: an open car may
// go hundreds of cycles without one (549 on a PW67).
#define RACE_OPEN_US 1300
#define RACE_OPEN_WINDOW 100U  // cycles counted,
#define RACE_OPEN_NEED 5U      // and the open ones among them that settle it
#define RACE_OPEN_WORDS 4U
#define RACE_OPEN_HELD 8U      // open ones more than closed ones that settle it, of those whose hold ended at the beacon
static bool race_open = false;           // the bus is open
static bool race_open_wait = false;      // the beacon was seen, no hold near it or one that ended there, and no frame from the sender's ID up since
static uint32_t race_open_from = 0U;     // where the beacon started
static uint32_t race_open_bits[RACE_OPEN_WORDS];  // the last RACE_OPEN_WINDOW cycles counted, 1: open
static uint32_t race_open_at = 0U;
static uint32_t race_open_n = 0U;
static bool race_open_held = false;      // a hold ended at this cycle's beacon
static uint32_t race_open_held_n = 0U;

static void race_open_reset(void) {
  race_open = false;
  race_open_wait = false;
  race_open_from = 0U;
  (void)memset(race_open_bits, 0, sizeof(race_open_bits));
  race_open_at = 0U;
  race_open_n = 0U;
  race_open_held = false;
  race_open_held_n = 0U;
}

static void race_open_count(bool open) {
  if (race_open_held) {
    if (open) {
      race_open_held_n += 1U;
    } else if (race_open_held_n > 0U) {
      race_open_held_n -= 1U;
    } else {
      // none to take back
    }
  } else {
    uint32_t word = race_open_at / 32U;
    uint32_t bit = 1UL << (race_open_at % 32U);
    if ((race_open_bits[word] & bit) != 0U) {
      race_open_n -= 1U;
    }
    race_open_bits[word] &= ~bit;
    if (open) {
      race_open_bits[word] |= bit;
      race_open_n += 1U;
    }
    race_open_at = (race_open_at + 1U) % RACE_OPEN_WINDOW;
  }
  race_open = race_open || (race_open_n >= RACE_OPEN_NEED) || (race_open_held_n >= RACE_OPEN_HELD);
  race_telemetry.bus_open = (uint8_t)(race_open_n | (race_open ? RACE_BUS_OPEN : 0U));
}

// The beacon (start: its start; due: where its schedule had it), before its schedule takes this one in. held: a hold is on,
// to_beacon: which ends here.
static void race_open_beacon(uint32_t start, uint32_t due, bool held, bool to_beacon) {
  if (race_open_wait) {
    race_open_count(false);  // no such frame in a whole cycle
  }
  race_open_wait = race_track_locked(&race_beacon) && (!held || to_beacon);
  race_open_held = held;
  race_open_from = (race_diff(due, start) < 0) ? due : start;
}

// Any other frame received on the slot's bus (now: its end). Whether it is the one that settled it.
static bool race_open_frame(const RaceSlot *slot, const CANPacket_t *rx, uint8_t bus_number, uint32_t now) {
  bool was = race_open;
  if (race_open_wait && (bus_number == slot->bus) && (rx->extended == 0U) && (rx->addr >= slot->addr) &&
      (rx->addr != slot->echo_addr)) {
    race_open_wait = false;
    race_open_count(race_diff(now - race_frame_us(rx, bus_number), race_open_from) < RACE_OPEN_US);
  }
  return race_open && !was;
}

#endif  // BOARD_DRIVERS_RACE_OPEN_H
