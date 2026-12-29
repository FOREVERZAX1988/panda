"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Whether the bus is open behind the receiver's beacon (board/drivers/race_open.h) on the Mazda slot, through libpanda and the
Car of test_race_cal.py. Behind some PCMs' 0xFD their own frames keep every ID from the radar's up off the bus for 1.65 ms
(PX2G, PX2H, PX2D, PW8G, SH32); behind others' (SHBT, PW67, PXFG, PXM7, PYKB) the radar's frame gets in at once, and a read
there is one on a free bus: held for by the clock, like any other.
"""
import random
import unittest

from panda.tests.test_race import ENGINE, PERIOD, RADAR, RADAR_US, lib, tel, timer
from panda.tests.test_race_cal import DONE, ECHO, FAILED, MEASURED, READ_BURST, READ_EVERY, READ_NONE, READ_TIMED, SEED, Car, configure

OPEN_US = 240    # 0xFD alone: the radar's frame starts behind it
CLOSED_US = 1640  # 0xFD and the PCM's frames that always follow it on a PX2G
SLOT_READ = 984   # the slot's read behind 0xFD (19016 us before it)
# Other senders' frames above the radar's ID, at the rates a SHBT car's bus has them (0x21E, 0x228 and 0x25E at 50 Hz, 0x240 and
# 0x241 at 83, some 40 at 10): each on its own clock, so some come up behind 0xFD
_rng = random.Random(2)
OTHERS = tuple((addr, RADAR + _rng.randrange(per), per + _rng.randint(-2, 2)) for addr, per in
               ((0x21E, PERIOD), (0x228, PERIOD), (0x25E, PERIOD), (0x240, 12000), (0x241, 12000), *((0x400 + i, 100000) for i in range(40))))


def is_open():
  return bool(tel.bus_open & 0x80)


def open_cycles():
  return tel.bus_open & 0x7F


class OpenCar(Car):
  """beacon_heard(n): how late the panda's interrupt for the n-th 0xFD runs. burst_of(n): that cycle's burst.
  echo_after: when CRZ_EVENTS ends, after the tick."""

  def __init__(self, *args, beacon_heard=lambda n: 0, burst_of=None, echo_after=None, burst_us=OPEN_US, others=OTHERS, **kw):
    super().__init__(*args, burst_us=burst_us, others=others, **kw)
    self.beacon_heard, self.burst_of, self.beacons = beacon_heard, burst_of, 0
    if echo_after is not None:
      self.echo_due = self.tick + echo_after

  def rx(self, addr, dat):
    if addr == ENGINE:
      timer.value = int(self.now + self.beacon_heard(self.beacons)) & 0xFFFFFFFF
      if self.burst_of is not None:
        self.burst_us = self.burst_of(self.beacons)
      self.beacons += 1
    super().rx(addr, dat)
    timer.value = int(self.now) & 0xFFFFFFFF

  def radar_to(self, before_read):
    """The radar's frame moved to end this long before the read."""
    at = self.read_due - self.radar_due - RADAR_US - before_read
    self.radar_due += (at + PERIOD // 2) % PERIOD - PERIOD // 2


class TestRaceOpen(unittest.TestCase):
  def setUp(self):
    configure()

  def measure(self, car, cycles=3000):
    for _ in range(cycles // 10):
      car.run(10)
      if tel.cal_state in (DONE, FAILED):
        break
    self.assertEqual(0, car.meets)

  def race(self, car, cycles=812, before_read=None):
    """Driving, the radar's frame moved there first: the reads that found it."""
    car.drive()
    if before_read is not None:
      car.radar_to(before_read)
      car.run(120)   # the panda's schedules lock again
    car.run(60)
    car.stale = 0
    car.run(cycles)
    return car.stale

  def crossing(self, car, drift=8, after=3000, before=3500):
    """The radar's frame crossing the read, from 3 ms after it to 3.5 ms before: the reads that found it."""
    car.drive()
    car.radar_to(-after)
    car.radar_per = PERIOD - drift
    car.run(120)
    car.stale = 0
    car.run((after + before) // drift)
    return car.stale

  # ---- finding out

  def test_an_open_bus_is_found_out(self):
    car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=1745)
    car.run(250)
    self.assertTrue(is_open())

  def test_a_bus_the_pcms_burst_closes_never_counts_one(self):
    for ahead in range(-2000, PERIOD - 2000, 1100):
      with self.subTest(ahead=ahead):
        configure()
        car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR + ahead, read=SLOT_READ, burst_us=CLOSED_US, radar_per=PERIOD + 1)
        self.measure(car)
        self.assertEqual(READ_BURST, tel.read)
        self.race(car, 600)
        self.assertEqual(0, tel.bus_open)

  def test_the_pcms_own_frame_says_nothing(self):
    # PYFB-188K2-J: its CRZ_EVENTS is the last of its burst, 1.4 to 1.7 ms after 0xFD on the car, and above the radar's ID.
    # Put earlier here than it can be, it still counts for nothing
    for ends in (1900, 1100, 700):
      with self.subTest(ends=ends):
        configure()
        car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=SLOT_READ, burst_us=CLOSED_US, echo_after=ends)
        car.run(600)
        self.assertEqual(0, tel.bus_open)

  def test_a_late_interrupt_is_no_open_bus(self):
    # the panda hears of 0xFD up to 1.5 ms late one time in ten (on the cars one in a thousand is over 1.7 ms after its place),
    # and of the frames behind the burst on time: between the two stamps there is less than the burst
    rng = random.Random(1)
    car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR - 1000, read=SLOT_READ, burst_us=CLOSED_US,
                  beacon_heard=lambda n: rng.randint(300, 1400) if rng.random() < 0.1 else rng.randint(0, 20))
    car.run(2500)
    self.assertEqual(0, tel.bus_open)

  def test_a_few_open_cycles_are_not_enough(self):
    # SH32-188K2-B: a frame straight behind 0xFD in up to 2 cycles of 100 counted, with a burst behind it in all others
    car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR - 100, read=SLOT_READ, burst_of=lambda n: CLOSED_US if n % 25 else OPEN_US)
    most = 0
    for n in range(1200):
      car.run(1)
      most = max(most, open_cycles())
      self.assertFalse(is_open(), n)
    self.assertEqual(4, most)

  def test_a_race_held_to_0xfd_from_its_first_cycle_finds_it_out(self):
    # Cruise on with the panda's first frames, the radar's frame ahead of 0xFD and held to it in every cycle: no other
    # cycle to count. Not counting those, the bus was never found open and 1415 to 1998 of 2000 reads found the radar's frame.
    # Behind 0xFD the radar's frame, kept back, comes at once.
    for read in (700, SLOT_READ):
      for ahead in (100, 1300, 2600):
        for seeded in (False, True):
          with self.subTest(read=read, ahead=ahead, seeded=seeded):
            configure()
            car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR + ahead, read=read)
            if seeded:
              lib.race_cal_seed(0, READ_BURST, 0)
            car.drive()
            car.run(60)
            self.assertTrue(is_open())
            car.stale = 0
            car.run(800)
            self.assertLessEqual(car.stale, 25)   # without a seed, those that move the read off the burst (race_read.h)
            self.assertEqual((READ_TIMED, SLOT_READ), (tel.read, tel.read_phase))
            stale = car.stale
            car.run(800)
            self.assertEqual(stale, car.stale)

  def test_a_burst_behind_a_hold_counts_none(self):
    # the same on a PX2G, the panda now and then late to hear of 0xFD: 0xFD waits for the hold frame on the bus, the burst for 0xFD
    for ahead in (100, 700, 1300, 2000, 2600):
      with self.subTest(ahead=ahead):
        configure()
        rng = random.Random(ahead)
        car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR + ahead, read=SLOT_READ, burst_us=CLOSED_US,
                      beacon_heard=lambda n, rng=rng: rng.randint(300, 1400) if rng.random() < 0.1 else rng.randint(0, 20))
        car.drive()
        car.run(1500)
        self.assertGreater(tel.holds, 1400)
        self.assertEqual(0, tel.bus_open)

  def test_a_gap_in_the_burst_behind_a_hold_settles_nothing(self):
    # an SH32's burst lets a frame through early in 3 of 100 cycles at most, with something waiting in about half of them.
    # Held to 0xFD the radar's frame waits in every one: 6 in 100, more than RACE_OPEN_NEED, spread or in a row.
    for name, gap in (("spread", lambda n: n % 16 == 7), ("in a row", lambda n: n % 100 < 6)):
      with self.subTest(name):
        configure()
        car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR + 1300, read=SLOT_READ, burst_us=CLOSED_US,
                      burst_of=lambda n, gap=gap: 760 if gap(n) else CLOSED_US)
        car.drive()
        car.run(2000)
        self.assertGreater(tel.holds, 1900)
        self.assertEqual(0, tel.bus_open)

  def test_a_hold_on_across_0xfd_does_not_count(self):
    # timed to a read just behind it: what comes when the hold lets go says when it did, not when the bus was free
    car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR + 1000, read=100, others=())
    lib.race_cal_seed(100, READ_TIMED, 48)
    car.unasked(60)
    n = open_cycles()
    self.race(car, 600)
    self.assertGreater(tel.holds, 500)
    self.assertLessEqual(open_cycles(), n)
    self.assertFalse(is_open())

  def test_ours_do_not_count(self):
    # nothing on the bus behind 0xFD but our own frame: ours, right behind the radar's frame that ends as 0xFD comes
    car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR + 60, read=9000, others=())
    lib.race_cal_seed(9000, READ_TIMED, 100)
    car.unasked()
    self.race(car, 600)
    self.assertEqual(0, tel.holds)
    self.assertGreater(len([1 for end, _ in car.ours_end if (end - car.tick) % PERIOD < 1200]), 500)
    self.assertEqual(0, tel.bus_open)

  def test_a_dry_run_keeps_what_was_found_and_a_mode_change_forgets_it(self):
    # PW67-188K2-E: up to 583 cycles (12 s) in a row with no frame behind 0xFD
    car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=1745, others=())
    car.run(600)
    self.assertEqual(0, tel.bus_open)
    car.others = [{"addr": 0x21E, "due": car.tick + 100, "per": PERIOD}]
    car.run(10)
    self.assertTrue(is_open())
    car.others = []
    car.run(600)
    self.assertEqual(0x80, tel.bus_open)
    configure()
    self.assertEqual(0, tel.bus_open)

  # ---- what an open bus does to the answers

  def lost(self, read, gap, burst=OPEN_US, start=None):
    """Measured at a stop with the radar's frame starting `start` after 0xFD, then driven with it ending `gap` before the read."""
    configure()
    ends = RADAR + RADAR_US
    car = OpenCar(self, radar_phase=RADAR, beacon_phase=(ends + gap - read) if start is None else RADAR - start, read=read, burst_us=burst)
    self.measure(car)
    self.assertEqual(DONE, tel.cal_state)
    return self.race(car, 600, before_read=None if start is None else gap)

  def test_a_real_burst_protects_the_read(self):
    self.assertEqual(0, self.lost(SLOT_READ, 150, burst=CLOSED_US))
    self.assertEqual(READ_BURST, tel.read)

  def test_a_read_behind_0xfd_on_an_open_bus_is_held_for(self):
    # a tester's SHBT-188K2-F, three stops of one drive: 1568 + 1292, 1753 + 378 and 1571 + 3333 after 0xFD, each the burst's, no
    # hold, 22 of 114 echoes stale and cruise ended
    for read, start in ((1745, None), (1600, 3000), (SLOT_READ, None)):
      with self.subTest(read=read):
        self.assertLessEqual(self.lost(read, 150, start=start), 1)
        self.assertEqual(READ_TIMED, tel.read)
        self.assertGreater(tel.holds, 500)

  def test_nothing_answers_burst_wherever_the_radars_frame_is(self):
    # and with up to four of the PCM's frames behind 0xFD
    for read, burst in ((SLOT_READ, OPEN_US), (1745, OPEN_US), (1745, 1100), (2600, 700), (3500, 1100)):
      for ahead in range(0, PERIOD, 1300):
        with self.subTest(read=read, burst=burst, ahead=ahead):
          configure()
          car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR + ahead, read=read, burst_us=burst)
          self.measure(car)
          self.assertTrue(is_open())
          self.assertNotEqual(1 + READ_BURST, tel.cal_answer)
          if tel.cal_state == DONE:
            self.assertIn(tel.read, (READ_TIMED, READ_NONE))
            if tel.read_phase != 5984:   # not one of the slot's other reads, guessed (race_cal.h)
              self.assertLessEqual(self.crossing(car), 2)

  E9 = ((1568, 1292), (1753, 378), (1571, 3333))   # lo and width

  def test_the_testers_three_answers_hold_for_its_read(self):
    # Handed over as openpilot does (race_read.py: half the width, in 8 us, up to 2040), the read anywhere in the bounds, the
    # radar's frame crossing it fast and, ahead of their middle, as slowly as on the cars. 0x21E is due ahead of the read,
    # where a hold that did not know how wide the bounds are waited for it: 1571 + 3333 and a read at 1601 lost 445, 411 of
    # them in a row.
    # Bounds this wide are held for 600 us past their middle and no further: a read behind that loses races until a stop
    # bounds it closer (up to 25 in a slow crossing in the middle of what is left, 141 at its end).
    for (lo, width), keep in zip(self.E9, (900, 900, 1700), strict=True):
      middle = lo + width // 2
      for read in sorted({lo + 30, (lo + middle) // 2, middle, min(lo + width, middle + 580)}):
        slow = [(1, {"after": 1200, "before": 1600})] if read < middle else []
        for drift, how in [(8, {}), *slow]:
          with self.subTest(lo=lo, width=width, read=read, drift=drift):
            configure()
            others = ((0x21E, RADAR - 3000 + keep, PERIOD), *(o for o in OTHERS if o[0] != 0x21E))
            car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR - 3000, read=read, others=others)
            lib.race_cal_seed(middle, READ_TIMED, min(width // 16, 0xFF) * 8)
            car.unasked()
            self.assertLessEqual(self.crossing(car, drift, **how), 2)

  def test_a_tight_answer_replaces_a_wide_one(self):
    # the first stop's bounds are wide (the radar's frame 3 ms after 0xFD, the read at 1.6), the next stop's are not
    car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR - 3000, read=1600)
    self.measure(car)
    self.assertEqual((READ_TIMED, MEASURED), (tel.read, tel.cal_source))
    self.assertGreater(tel.cal_width, 600)
    car.drift(7000)
    self.measure(car)
    self.assertLess(tel.cal_width, 200)
    self.assertLess(abs(tel.read_phase - 1600), 120)
    # and a wide one does not take its place
    phase = tel.read_phase
    car.drift(-7000)
    self.measure(car)
    self.assertGreater(tel.cal_width, 600)
    self.assertEqual((READ_TIMED, MEASURED, phase, 0), (tel.read, tel.cal_source, tel.read_phase, tel.cal_pending))

  def test_a_burst_answer_becomes_a_timed_one_when_the_bus_is_found_open(self):
    # nothing comes behind 0xFD until the drive is under way: the stop's answer is the burst's
    for read, start in ((SLOT_READ, 2000), (1745, 2500), (2200, 2500), (3000, 2500)):
      with self.subTest(read=read):
        configure()
        car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR - start, read=read, others=())
        self.measure(car)
        self.assertEqual((DONE, MEASURED, READ_BURST, 0), (tel.cal_state, tel.cal_source, tel.read, tel.bus_open))
        lo, width = tel.cal_lo, tel.cal_width
        car.drive()
        car.run(30)
        car.others = [{"addr": a, "due": p + car.tick - RADAR, "per": per} for a, p, per in OTHERS]
        for _ in range(600):
          car.run(1)
          if is_open():
            break
        self.assertEqual((MEASURED, READ_TIMED, (lo + width // 2) % PERIOD), (tel.cal_source, tel.read, tel.read_phase))
        self.assertLessEqual(self.crossing(car), 2)
        # the next stop's answer is one more of that read, not another
        car.drive(False)
        car.radar_per = PERIOD
        self.measure(car)
        self.assertEqual((DONE, READ_TIMED, 0), (tel.cal_state, tel.read, tel.cal_pending))

  def test_a_burst_handed_over_is_the_slots_read_until_measured(self):
    # openpilot hands over the last drive's burst: no place of its own. Before the bus is found open and after
    for first in (True, False):
      with self.subTest(seeded_first=first):
        configure()
        car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=2500)
        if first:
          lib.race_cal_seed(0, READ_BURST, 0)
          self.assertEqual((SEED, READ_BURST, 0), (tel.cal_source, tel.read, tel.read_phase))
        car.unasked(250)
        self.assertTrue(is_open())
        if not first:
          lib.race_cal_seed(0, READ_BURST, 0)
        self.assertEqual((SEED, READ_TIMED, SLOT_READ), (tel.cal_source, tel.read, tel.read_phase))
        self.measure(car)  # on none of the slot's reads, and nothing agreed with it: taken all the same
        self.assertEqual((DONE, MEASURED, READ_TIMED, 0), (tel.cal_state, tel.cal_source, tel.read, tel.cal_pending))
        self.assertLess(abs(tel.read_phase - 2500), 200)

  def test_a_race_lost_places_the_slots_read_behind_0xfd_by_the_clock(self):
    # the read the lost race points to is the one behind 0xFD (race_read.h)
    car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR + RADAR_US + 300 - SLOT_READ, read=SLOT_READ)
    lib.race_cal_seed(0, READ_EVERY, 0)
    car.unasked(250)
    self.assertTrue(is_open())
    car.drive()
    car.run(100)
    self.assertEqual((READ_TIMED, ECHO, SLOT_READ, 1), (tel.read, tel.cal_source, tel.read_phase, tel.read_moves))
    car.stale = 0
    car.run(600)
    self.assertEqual((0, 1), (car.stale, tel.read_moves))

  def test_0xfd_is_kept_back_by_one_hold_frame_at_most(self):
    # it beats the hold frames: it waits for the one on the bus, as it does under the burst's hold
    for read in (SLOT_READ, 1745, 3200):
      with self.subTest(read=read):
        configure()
        car = OpenCar(self, radar_phase=RADAR, beacon_phase=RADAR + 9000, read=read)
        self.measure(car)
        car.drive()
        car.radar_to(300)
        late, was = [], car.start
        def start(car=car, was=was, late=late):
          due = car.tick - car.beacon_per
          fd = "fd" in car.pending
          started = was()
          if fd and started and "fd" not in car.pending:
            late.append(car.now - due)
          return started
        car.start = start
        car.run(600)
        self.assertGreater(tel.holds, 400)
        self.assertLessEqual(max(late), 298)


if __name__ == "__main__":
  unittest.main()
