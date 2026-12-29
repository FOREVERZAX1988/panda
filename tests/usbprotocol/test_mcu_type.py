#!/usr/bin/env python3
import unittest

from panda import Panda, PandaDFU, McuType

# Old bootstubs return this magic instead of the 1-byte HW type endpoint.
NO_HW_TYPE_ENDPOINT = b'\xff\x00\xc1\x3e\xde\xad\xd0\x0d'


class FakeHandle:
  def __init__(self, hw_type, bcd):
    self.hw_type = hw_type
    self.bcd = bcd

  def controlRead(self, *args):
    return self.hw_type

  def get_bcd_device(self):
    return self.bcd


class TestMcuType(unittest.TestCase):
  def _panda(self, hw_type, bcd=0x2300, bootstub=True):
    p = Panda.__new__(Panda)
    p._handle_open = False
    p._handle = FakeHandle(hw_type, bcd)
    p.bootstub = bootstub
    p._bcd_hw_type = None
    p._assume_f4_mcu = False
    return p

  def test_type_endpoint(self):
    for bootstub in (False, True):
      for hw_type in Panda.SUPPORTED_DEVICES:
        p = self._panda(hw_type, bootstub=bootstub)
        assert p.get_type() == hw_type
        assert p.get_mcu_type() == (McuType.F4 if hw_type in Panda.F4_DEVICES else McuType.H7)

  def test_old_f4_bootstubs(self):
    # case A: oldest bootstubs, assume F4 MCU (all H7 pandas are case B at worst)
    no_type = self._panda(NO_HW_TYPE_ENDPOINT)
    no_type._assume_f4_mcu = True
    assert no_type.get_mcu_type() == McuType.F4

    # case B: slightly newer bootstubs encode the HW type in bcdDevice
    only_bcd = self._panda(NO_HW_TYPE_ENDPOINT, bcd=0x0600)
    only_bcd._bcd_hw_type = bytes([0x0600 >> 8])
    assert only_bcd.get_type() == Panda.HW_TYPE_DOS
    assert only_bcd.get_mcu_type() == McuType.F4

  def test_dfu_serial(self):
    p = self._panda(Panda.HW_TYPE_DOS)
    p._serial = "0123456789abcdef01234567"
    assert p.get_dfu_serial() == PandaDFU.st_serial_to_dfu_serial(p._serial, McuType.F4)


if __name__ == "__main__":
  unittest.main()
