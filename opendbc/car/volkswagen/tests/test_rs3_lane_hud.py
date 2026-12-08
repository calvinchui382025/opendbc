import unittest
from itertools import product

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, structs
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.values import CAR, DBC


class TestRS3LaneHud(unittest.TestCase):
  def make_interface(self, platform=CAR.AUDI_A3_MK4):
    fingerprint = {bus: {} for bus in range(4)}
    cp = CarInterface.get_params(platform, fingerprint, [], False, False, False)
    cp_sp = CarInterface.get_params_sp(cp, platform, fingerprint, [], False, False, False)
    cp_ic = CarInterface.get_params_ic(cp, platform, fingerprint, [], False, False, False)
    ci = CarInterface(cp, cp_sp, cp_ic)
    ci.update([])  # Register the state signals before feeding CAN frames.
    return ci, CANPacker(DBC[platform][Bus.pt]), CANParser(DBC[platform][Bus.pt], [('LDW_02', 0)], ci.CC.CAN.pt)

  def step(self, ci, packer, parser, cc, main, cancel=False, pressed=False):
    # Feed the actual state parser; no direct mutation of the switch state.
    gra = packer.make_can_msg('GRA_ACC_01', ci.CC.CAN.pt, {'GRA_Hauptschalter': main, 'GRA_Abbrechen': cancel})
    now = (ci.CC.frame + 1) * 10_000_000
    ci.update([(now, [gra])])
    ci.CS.out.steeringPressed = pressed
    self.assertEqual(ci.CS.gra_stock_values['GRA_Hauptschalter'], main)
    _, sends = ci.apply(cc.as_reader(), structs.CarControlSP(), structs.CarControlIC(), now)
    hud = [msg for msg in sends if msg[0] == 0x397 and msg[2] == ci.CC.CAN.pt]
    self.assertEqual(len(hud), 1)
    parser.update([(now, hud)])
    return dict(parser.vl['LDW_02']), [msg for msg in sends if msg[0] == 0x303 and msg[2] == ci.CC.CAN.pt]

  def test_matrix_and_hca_independence(self):
    for lat, main, enabled, pressed in product((False, True), repeat=4):
      with self.subTest(lat=lat, main=main, enabled=enabled, pressed=pressed):
        ci, packer, parser = self.make_interface()
        cc = structs.CarControl(latActive=lat, enabled=enabled)
        cc.hudControl.leftLaneVisible = cc.hudControl.rightLaneVisible = True
        cc.actuators.curvature = 0.002
        hud, hca = self.step(ci, packer, parser, cc, main, pressed=pressed)
        active = lat and main
        self.assertEqual(hud['LDW_Lernmodus_links'], 2 if active else 0)
        self.assertEqual(hud['LDW_Lernmodus_rechts'], 2 if active else 0)
        self.assertEqual(hud['LDW_Status_LED_gruen'], int(active and not pressed))
        self.assertEqual(hud['LDW_Status_LED_gelb'], int(active and pressed))
        other, other_packer, other_parser = self.make_interface()
        _, other_hca = self.step(other, other_packer, other_parser, cc, not main, pressed=pressed)
        self.assertEqual(hca, other_hca)
        self.assertEqual(cc.latActive, lat)

  def test_switch_transition_and_cancel(self):
    ci, packer, parser = self.make_interface()
    cc = structs.CarControl(latActive=True)
    cc.hudControl.leftLaneVisible = cc.hudControl.rightLaneVisible = True
    # Each update is at an LDW transmission boundary.
    for main, cancel, lat, expected in [(1, 1, 1, 1), (0, 0, 1, 0), (1, 0, 0, 0)]:
      cc.latActive = bool(lat)
      hud, _ = self.step(ci, packer, parser, cc, main, cancel)
      self.assertEqual(hud['LDW_Status_LED_gruen'], expected)
      self.assertEqual(hud['LDW_Lernmodus_links'], 2 if expected else 0)
      ci.CC.frame += ci.CC.CCP.LDW_STEP - 1

  def test_warnings_stock_fields_and_other_platform(self):
    ci, packer, parser = self.make_interface()
    cc = structs.CarControl(latActive=True)
    cc.hudControl.leftLaneVisible = cc.hudControl.rightLaneVisible = True
    cc.hudControl.leftLaneDepart = True
    cc.hudControl.visualAlert = structs.CarControl.HUDControl.VisualAlert.steerRequired
    stock = {'LDW_SW_Warnung_links': 1, 'LDW_SW_Warnung_rechts': 1, 'LDW_Seite_DLCTLC': 1, 'LDW_DLC': 0.5, 'LDW_TLC': 1.0}
    ldw = packer.make_can_msg('LDW_02', ci.CC.CAN.cam, stock)
    ci.update([(1, [ldw])])
    hud, _ = self.step(ci, packer, parser, cc, 0)
    self.assertEqual((hud['LDW_Lernmodus_links'], hud['LDW_Lernmodus_rechts']), (3, 0))
    self.assertEqual((hud['LDW_Texte'], hud['LDW_Gong']), (8, 1))
    for signal in stock:
      self.assertEqual(hud[signal], ci.CS.ldw_stock_values[signal])
    cc.hudControl.leftLaneDepart = False
    cc.hudControl.rightLaneDepart = True
    ci.CC.frame += ci.CC.CCP.LDW_STEP - 1
    hud, _ = self.step(ci, packer, parser, cc, 0)
    self.assertEqual((hud['LDW_Lernmodus_links'], hud['LDW_Lernmodus_rechts']), (0, 3))
    other, other_packer, other_parser = self.make_interface(CAR.CUPRA_BORN_MK1)
    cc.latActive = False
    cc.hudControl.leftLaneDepart = cc.hudControl.rightLaneDepart = False
    other_hud, _ = self.step(other, other_packer, other_parser, cc, 0)
    self.assertEqual((other_hud['LDW_Lernmodus_links'], other_hud['LDW_Lernmodus_rechts']), (2, 2))


if __name__ == '__main__':
  unittest.main()
