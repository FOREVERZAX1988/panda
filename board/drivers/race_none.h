/*
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
*/

#ifndef BOARD_DRIVERS_RACE_NONE_H
#define BOARD_DRIVERS_RACE_NONE_H

// The comma three's panda (STM32F4, bxCAN) has no race slot driver: race.h needs the FDCAN's dedicated transmit
// buffers. openpilot does not ask for the race or the shadow slot there (long_mode.py). If a mode offers one anyway,
// openpilot's frame for it is dropped, never sent: on its own schedule it would fight the stock sender's.

#include "board/drivers/drivers.h"

static bool race_hold(const RaceSlot *slot, const CANPacket_t *to_push, uint8_t bus_number) {
  return (slot != NULL) && (to_push->extended == 0U) && (to_push->addr == slot->addr) && (bus_number == slot->bus);
}

static bool shadow_hold(const ShadowSlot *slot, const CANPacket_t *to_push, uint8_t bus_number) {
  return (slot != NULL) && (to_push->extended == 0U) && (to_push->addr == slot->addr) && (bus_number == slot->bus);
}

static void race_reset(void) {}

// no telemetry: openpilot reads an empty answer as a firmware without the race
static uint32_t race_comms(uint8_t request, uint16_t param1, uint16_t param2, uint8_t *resp) {
  UNUSED(request);
  UNUSED(param1);
  UNUSED(param2);
  UNUSED(resp);
  return 0U;
}

#endif  // BOARD_DRIVERS_RACE_NONE_H
