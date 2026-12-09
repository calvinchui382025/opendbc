import unittest
from collections import deque
from types import SimpleNamespace
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.volkswagen.carstate import CarState
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.values import CAR, DBC


class TestHcaStatusWatchdog(unittest.TestCase):
  def setUp(self):
    self.state = CarState.__new__(CarState)
    self.state.frame = 0
    self.state.eps_init_complete = True
    self.state.CCP = SimpleNamespace(HCA_STATUS_WATCHDOG_WINDOW_FRAMES=500, HCA_STATUS_WATCHDOG_MAX_FLUCTUATION_FRAMES=10)
    self.state.hca_status_last = None
    self.state.hca_status_fluctuation_frames = deque()
    self.state.hca_status_fluct_counter = 0

  def step(self, status, standstill=False):
    result = self.state.update_hca_status_watchdog(status, standstill=standstill)
    self.state.frame += 1
    return result

  def test_stop_clears_history_and_resume_requires_fresh_transitions(self):
    self.assertFalse(self.step('READY'))
    for i in range(10):
      self.assertEqual(self.step('ACTIVE' if i % 2 == 0 else 'READY'), i == 9)
    for i in range(20):
      self.assertFalse(self.step('ACTIVE' if i % 2 == 0 else 'READY', standstill=True))
    self.assertIsNone(self.state.hca_status_last)
    self.assertEqual(self.state.hca_status_fluct_counter, 0)
    self.assertFalse(self.state.hca_status_fluctuation_frames)
    self.assertFalse(self.step('ACTIVE'))
    for i in range(10):
      self.assertEqual(self.step('READY' if i % 2 == 0 else 'ACTIVE'), i == 9)

  def test_fault_mapping_is_independent_of_watchdog_reset(self):
    self.step('FAULT', standstill=True)
    for status, expected in [('FAULT', (False, True, False)), ('DISABLED', (False, True, False)),
                             ('REJECTED', (True, False, False)), ('PREEMPTED', (True, False, False))]:
      with self.subTest(status=status):
        self.assertEqual(self.state.update_hca_state(status, drive_mode=True, hca_watchdog_fail=False), expected)

  def test_moving_history_expires_at_existing_window(self):
    self.step('READY')
    self.step('ACTIVE')
    self.assertEqual(self.state.hca_status_fluct_counter, 1)
    self.state.frame = 501
    self.assertFalse(self.step('ACTIVE'))
    self.assertEqual(self.state.hca_status_fluct_counter, 0)

  def test_update_passes_wheel_speed_standstill(self):
    fingerprint = {bus: {} for bus in range(4)}
    platform = CAR.AUDI_A3_MK4
    cp = CarInterface.get_params(platform, fingerprint, [], False, False, False)
    cp_sp = CarInterface.get_params_sp(cp, platform, fingerprint, [], False, False, False)
    cp_ic = CarInterface.get_params_ic(cp, platform, fingerprint, [], False, False, False)
    ci = CarInterface(cp, cp_sp, cp_ic)
    with patch.object(ci.CS, 'update_hca_status_watchdog', wraps=ci.CS.update_hca_status_watchdog) as watchdog:
      stopped, _, _ = ci.update([])
      self.assertTrue(stopped.standstill)
      self.assertTrue(watchdog.call_args.kwargs['standstill'])
      wheels = ci.can_parsers[Bus.pt].vl['ESC_51']
      for signal in ('VL_Radgeschw', 'VR_Radgeschw', 'HL_Radgeschw', 'HR_Radgeschw'):
        wheels[signal] = 1.0
      moving, _, _ = ci.update([])
      self.assertFalse(moving.standstill)
      self.assertFalse(watchdog.call_args.kwargs['standstill'])

  def test_rs3_rack_telemetry_uses_last_received_qfk_sample(self):
    platform = CAR.AUDI_A3_MK4
    fingerprint = {bus: {} for bus in range(4)}
    cp = CarInterface.get_params(platform, fingerprint, [], False, False, False)
    ci = CarInterface(cp, CarInterface.get_params_sp(cp, platform, fingerprint, [], False, False, False),
                      CarInterface.get_params_ic(cp, platform, fingerprint, [], False, False, False))
    packer = CANPacker(DBC[platform][Bus.pt])
    _, _, initial = ci.update([])
    self.assertEqual((initial.steeringRackStatus, initial.steeringRackStatusMonoTime), ("", 0))
    for raw, name in enumerate(("DISABLED", "INITIALIZING", "READY", "FAULT", "ACTIVE", "PREEMPTED", "FAULT", "REJECTED")):
      timestamp = 1_000_000_000 + raw * 10_000_000
      frame = packer.make_can_msg("QFK_01", ci.can_parsers[Bus.pt].bus, {"LatCon_HCA_Status": raw})
      _, _, rack = ci.update([(timestamp, [frame])])
      self.assertEqual((rack.steeringRackStatus, rack.steeringRackStatusMonoTime), (name, timestamp))
      _, _, cached = ci.update([(timestamp + 1, [])])
      self.assertEqual((cached.steeringRackStatus, cached.steeringRackStatusMonoTime), (name, timestamp))
