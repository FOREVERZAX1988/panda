"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Holds that wait for a missed frame (RaceSlot hold_every, board/drivers/race_bus_hold.h; opendbc MAZDA_PARAM_RACE_FEW_HOLDS) on
the PW67's read and frames. Its radar ended cruise under a hold every cycle. The PCM here reads once a period, so a read of the
radar's frame is lost and leaves it on openpilot's last command: the worst the car could be. The cars' own logs show hardly one.
"""
import collections
import types
import unittest

from opendbc.car.mazda import carstate
from opendbc.car.mazda.values import CarControllerParams, MazdaSafetyFlags
from panda.tests import test_race
from panda.tests.test_race import CRZ_EVENTS, PERIOD, RADAR, RADAR_RACE, Bus, configure, lib, ramp, tel
from panda.tests.test_race_pcms import FIXTURES, Sweep, load

FEW = RADAR_RACE | MazdaSafetyFlags.RACE_FEW_HOLDS.value
EVERY_N = 6            # opendbc MAZDA_RACE_HOLD_EVERY
TIMED = 1
READS = (6226, 16288 - PERIOD)   # where PW67 reads after 0xFD, the second taken from the next one
SECOND = 50            # cycles
STEADY = 4096 + 205    # 0.2 m/s2
START = 200            # cycles the radar runs before the race: the panda has learned both schedules
LOST_LEAD = 350        # the radar's frame starting this far ahead of the read ends 114 us ahead of it: lost, unheld
TOL = 84               # what the echo cannot show (opendbc MAZDA_RACE_ECHO_TOL)


def brake(jerk, start=START + 100, to=-3.5):
  """0.2 m/s2, then braking at jerk m/s3 from the cycle start."""
  return lambda n: 4096 + round(1024 * max(to, 0.2 - max(0, n - start) * 0.02 * jerk))


def wave(jerk):
  """Between -0.5 and -2.5 m/s2 at jerk m/s3."""
  return lambda n: 4096 + round(1024 * (abs(((n * 0.02 * jerk) % 4.0) - 2.0) - 2.5))


class EchoBus(Bus):
  """Bus, keeping the echoes each cycle put on it."""
  def rx(self, addr, dat, t):
    if addr == CRZ_EVENTS:
      self.echoed.append(dat[3] * 0.0315 - 4)
    super().rx(addr, dat, t)

  def cycle(self, n, **kw):
    self.echoed = []
    return super().cycle(n, **kw)


class Carstate:
  """openpilot's rule for a lost race (opendbc carstate.update_race) on what the bus carried."""
  def __init__(self, few=True):
    P = CarControllerParams
    frames = round((P.RACE_FEW_HOLDS_ECHO_WINDOW_T if few else P.RACE_ECHO_WINDOW_T) / 0.01) + 1
    self.cs = types.SimpleNamespace(race_accels=collections.deque(maxlen=frames), radar_accels=collections.deque(maxlen=frames),
                                    race_radar_taken=collections.deque(maxlen=carstate.RACE_RADAR_TAKEN_WINDOW_FRAMES),
                                    race_echo_stale=False, race_stale_frames=0, race_settled_frames=0)
    self.lost = set()

  def cycle(self, ours, echoes, radar):
    for frames, echo in ((ours, []), ([], echoes)):   # 20 ms: our frame in one half, the echo in the other
      vl = {"CRZ_INFO": {"ACCEL_CMD": radar, "ACC_ACTIVE": 1, "STOPPING": 0, "STOPPING_2": 0}, "CRZ_EVENTS": {"CRUISE_INHIBIT": 0}}
      vl_all = {"CRZ_INFO": {"ACCEL_CMD": [radar]}, "CRZ_EVENTS": {"ACCEL_CMD_ECHO": echo}}
      self.cs.race_frames_this_update = frames
      if carstate.CarState.update_race(self.cs, types.SimpleNamespace(vl=vl, vl_all=vl_all)):
        self.lost.add(self.cs.race_lost_cause)


class TestFewHolds(unittest.TestCase):
  def drive(self, command, cycles=700, read=READS[0], lead=LOST_LEAD, drift=0.0, param=FEW, car=None, radar=None):
    """The radar's frame starting lead us ahead of the read and drift us later each cycle, raced from START on. ran: holds
    so far, per cycle. short: how much less brake than openpilot's last frame the PCM has, 1/1024 m/s2. radar(echoes): the
    radar's own request for car, which is openpilot's rule for a lost race."""
    configure(param)
    lib.race_cal_seed(read % PERIOD, TIMED, 200)
    bus = EchoBus(self, radar_phase=RADAR, beacon_phase=RADAR + lead - read, radar_per=PERIOD + drift, read_us=read, keep_us=2600)
    self.ran, self.short = [], []
    for n in range(cycles):
      racing = n >= START
      self.assertEqual(racing, bus.cycle(n, op_accel_raw=command(n) if racing else None))   # ours after each radar frame, held or not
      self.ran.append(tel.holds)
      self.short.append(bus.taken - bus.ours_raw if racing else 0)
      if car is not None:
        car.cycle([(bus.ours_raw - 4096) / 1024] if racing else [], bus.echoed, radar(bus.echoed))
    return bus

  def most_in_a_second(self):
    return max(b - a for a, b in zip(self.ran, self.ran[SECOND:], strict=False))

  def held(self):
    return [n for n in range(1, len(self.ran)) if self.ran[n] > self.ran[n - 1]]

  def test_a_steady_command_is_held_for_once_at_most(self):
    # the race's first command, where the read is lost from its first frame; after that the PCM has it
    for read in READS:
      for lead in (0, 250, LOST_LEAD, 600, 1500, 3000):
        with self.subTest(read=read, lead=lead):
          bus = self.drive(lambda n: STEADY, read=read, lead=lead)
          self.assertLessEqual(tel.holds, 1)
          self.assertLessEqual(max([0] + self.held()), START + 12)
          self.assertLessEqual(abs(bus.taken - STEADY), TOL)
          self.assertGreater(tel.hold_spared, 300)

  def test_without_the_flag_every_cycle_is_held(self):
    self.drive(lambda n: STEADY, param=RADAR_RACE)
    self.assertGreater(self.most_in_a_second(), 45)
    self.assertEqual((0, 0), (tel.hold_spared, tel.echo_behind))

  def test_a_moving_command_is_held_for_one_cycle_in_six(self):
    for read in READS:
      for name, command in (("ramp", ramp), ("wave 1", wave(1)), ("wave 3", wave(3)), ("wave 10", wave(10))):
        with self.subTest(read=read, command=name):
          self.drive(command, cycles=900, read=read)
          self.assertGreater(tel.holds, 30)
          self.assertGreaterEqual(min(b - a for a, b in zip(self.held(), self.held()[1:], strict=False)), EVERY_N)
          self.assertLessEqual(self.most_in_a_second(), SECOND // EVERY_N + 1)
          self.assertEqual(0, tel.read_moves)

  def test_a_brake_gets_through_where_every_read_is_lost(self):
    # what the few holds cost, at worst: the PCM up to 6 frames behind (0.12 s), and a slow command as far as the echo
    # needs to show it (0.08 m/s2 and 5 frames)
    for read in READS:
      for jerk in (0.5, 1.0, 2.0, 3.0, 5.0, 10.0):
        with self.subTest(read=read, jerk=jerk):
          self.drive(brake(jerk), cycles=900, read=read)
          self.assertLessEqual(max(self.short[START + 100:]), TOL + 6 * 20.48 * jerk)
          self.assertLessEqual(self.short[-1], TOL)

  def test_the_echo_never_reads_as_a_lost_race(self):
    # the radar asking for just what the PCM's echo shows, so that an echo too old to be ours counts as the radar's
    lag = test_race.ECHO_LAG
    try:
      for test_race.ECHO_LAG in (2, 3, 4):
        for read in READS:
          for name, command in [(f"brake {j}", brake(j)) for j in (1, 3, 5)] + [(f"wave {j}", wave(j)) for j in (1, 3, 5)]:
            for radar in (lambda e: e[0] if e else 1.0, lambda e: 1.9):
              with self.subTest(lag=test_race.ECHO_LAG, read=read, command=name):
                car = Carstate()
                self.drive(command, read=read, car=car, radar=radar)
                self.assertEqual(set(), car.lost)
      # which the window every other PCM has does not cover
      car = Carstate(few=False)
      self.drive(wave(3), car=car, radar=lambda e: e[0] if e else 1.0)
      self.assertEqual({"radarTaken"}, car.lost)
    finally:
      test_race.ECHO_LAG = lag

  def test_the_radar_drifting_across_the_read(self):
    # held for only while the read is lost: about 450 us of the 6 ms here
    for read in READS:
      for drift in (1.1, -1.1):
        with self.subTest(read=read, drift=drift):
          bus = self.drive(ramp, cycles=5500, read=read, lead=LOST_LEAD + (3000 if drift > 0 else -3000), drift=drift)
          self.assertGreater(tel.holds, 20)
          self.assertLessEqual(tel.holds, 200)
          self.assertLessEqual(self.most_in_a_second(), SECOND // EVERY_N + 1)
          self.assertLessEqual(max(self.short[START + 10:]), TOL + 9 * 8)
          self.assertGreater(len(bus.stale), 100)

  def test_the_wrong_read_is_still_found(self):
    # stored 10 ms off, as PW67 may read by how it powered up: no hold is due where the reads are lost, and the race moves it
    # as it does without the flag (here with the radar's frame ahead of the slot's own place for the read, 242 us before it)
    bus = self.drive_wrong()
    self.assertEqual(1, tel.read_moves)
    self.assertLess(abs(tel.read_phase - READS[0]), 300)
    self.assertLessEqual(self.most_in_a_second(), SECOND // EVERY_N + 1)
    self.assertLessEqual(max(abs(s) for s in self.short[-200:]), TOL + 9 * 8)
    self.assertGreater(len(bus.stale), 100)

  def drive_wrong(self):
    seed = lib.race_cal_seed
    try:
      lib.race_cal_seed = lambda phase, kind, half: seed((phase + PERIOD // 2) % PERIOD, kind, half)
      return self.drive(ramp, cycles=1200, lead=600)
    finally:
      lib.race_cal_seed = seed

  def test_the_pw67_cars_own_bus(self):
    # its frames, trains and jitter as recorded (tests/race_pcms), the radar's frame drifting across the whole period: no more
    # than one hold in six, and each lost read made up for
    fx = load(next(p for p in FIXTURES if "pw67" in p))
    sweep = Sweep(fx)
    lost = 0
    for start, end in sweep.edges():
      configure(FEW)
      lib.race_cal_seed(READS[0], TIMED, 200)
      bus = sweep.bus(self, start, READS[0])
      ran, short = [], []
      for n in range(round(abs(end - start) / abs(sweep.drift))):
        self.assertEqual(1, bus.cycle(n, op_accel_raw=ramp(n)))
        ran.append(tel.holds)
        short.append(abs(bus.taken - bus.ours_raw))
      with self.subTest(start=start):
        self.assertLessEqual(max(b - a for a, b in zip(ran, ran[SECOND:], strict=False)), SECOND // EVERY_N + 1)
        self.assertLessEqual(max(short[START:]), TOL + 9 * 8)
        self.assertEqual((0, 300), (tel.read_moves, tel.read_over))
      lost += len(bus.stale)
    self.assertGreater(lost, 100)


if __name__ == "__main__":
  unittest.main()
