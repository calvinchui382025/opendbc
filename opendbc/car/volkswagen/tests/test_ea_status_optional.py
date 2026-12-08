import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.values import CAR, DBC, NetworkLocation, VolkswagenFlags


class TestOptionalEaStatus(unittest.TestCase):
  @staticmethod
  def params(platform, camera_messages=(), gateway=False):
    fingerprint = {bus: {} for bus in range(4)}
    fingerprint[2].update({address: 8 for address in camera_messages})
    if gateway:
      fingerprint[1][0x13D] = 32
    return CarInterface.get_params(platform, fingerprint, [], False, False, False)

  def test_optional_only_for_rs3_camera_with_neither_message(self):
    cases = [
      (CAR.AUDI_A3_MK4, (), False, True, False),
      (CAR.AUDI_A3_MK4, (0x1A4, 0x1F0), False, False, True),
      (CAR.AUDI_A3_MK4, (0x1A4,), False, False, False),
      (CAR.AUDI_A3_MK4, (0x1F0,), False, False, False),
      (CAR.CUPRA_BORN_MK1, (), False, False, False),
      (CAR.AUDI_A3_MK4, (), True, False, False),
    ]
    for platform, messages, gateway, optional, stock in cases:
      with self.subTest(platform=platform, messages=messages, gateway=gateway):
        cp = self.params(platform, messages, gateway)
        self.assertEqual(cp.networkLocation, NetworkLocation.gateway if gateway else NetworkLocation.fwdCamera)
        self.assertEqual(bool(cp.flags & VolkswagenFlags.EA_STATUS_OPTIONAL), optional)
        self.assertEqual(bool(cp.flags & VolkswagenFlags.STOCK_EA_PRESENT), stock)

  def test_optional_until_seen_then_liveness_is_required(self):
    platform = CAR.AUDI_A3_MK4
    fingerprint = {bus: {} for bus in range(4)}
    cp = self.params(platform)
    cp_sp = CarInterface.get_params_sp(cp, platform, fingerprint, [], False, False, False)
    cp_ic = CarInterface.get_params_ic(cp, platform, fingerprint, [], False, False, False)
    ci = CarInterface(cp, cp_sp, cp_ic)
    camera = ci.can_parsers[Bus.cam]
    self.assertIn(0x1A4, camera.message_states)
    ci.update([])
    ea = camera.message_states[0x1A4]
    self.assertEqual(ea.first_seen_nanos, 0)
    self.assertTrue(ea.ignore_alive)

    # Other camera messages remain subject to their normal liveness checks.
    ldw = camera.message_states[0x397]
    self.assertFalse(ldw.ignore_alive)
    packer = CANPacker(DBC[platform][Bus.pt])
    ldw_frame = packer.make_can_msg('LDW_02', camera.bus, {})
    camera.update([(1_000_000_000, [ldw_frame])])
    camera.update([(2_000_000_000, [])])
    self.assertTrue(ea.ignore_alive)
    self.assertTrue(camera.bus_timeout)
    camera.update([(12_000_000_000, [])])
    self.assertFalse(ldw.valid(12_000_000_000, camera.bus_timeout))
    frame = packer.make_can_msg('EA_01', camera.bus, {})
    ci.update([(13_000_000_000, [frame])])
    self.assertEqual(ea.first_seen_nanos, 13_000_000_000)
    self.assertTrue(ea.timestamps)
    self.assertFalse(ea.ignore_alive)
    self.assertTrue(ea.valid(13_000_000_000, False))

    # Keep another camera message alive while EA expires; it must not become optional again.
    ldw_frame = packer.make_can_msg('LDW_02', camera.bus, {})
    later = 24_000_000_000
    ci.update([(later, [ldw_frame])])
    self.assertFalse(ea.ignore_alive)
    self.assertFalse(ea.valid(later, False))
    self.assertTrue(ldw.valid(later, False))
    for _ in range(5):
      self.assertFalse(camera.can_valid)

    # An empty camera bus still times out even in the optional configuration.
    camera.update([(later + 1_000_000_000, [])])
    self.assertTrue(camera.bus_timeout)


if __name__ == '__main__':
  unittest.main()
