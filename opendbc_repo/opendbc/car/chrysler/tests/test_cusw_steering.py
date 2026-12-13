import unittest

from opendbc.can import CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.chrysler.interface import CarInterface
from opendbc.car.chrysler.values import CAR, DBC, ChryslerFlags
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.libsafety.libsafety_py import make_CANPacket


def params(firmware=b"68319154AK"):
  fw = structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.eps, fwVersion=firmware)
  return CarInterface.get_params(CAR.JEEP_CHEROKEE_5TH_GEN, gen_empty_fingerprint(), [fw], False, False, False)


class TestCuswSteering(unittest.TestCase):
  def test_high_eps_firmware_keeps_cusw_min_steer_speed(self):
    for firmware in (b"68319154AK", b"68410000AA"):
      with self.subTest(firmware=firmware):
        cp = params(firmware)
        self.assertFalse(cp.dashcamOnly)
        self.assertEqual(cp.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.chryslerCusw)
        self.assertFalse(cp.flags & ChryslerFlags.HIGHER_MIN_STEERING_SPEED)
        self.assertAlmostEqual(cp.minSteerSpeed, 18.5)

  def test_disengage_ramp_down_and_cooldown_match_safety(self):
    native = libsafety_py.libsafety
    self.assertEqual(native.set_safety_hooks(30, 0), 0)
    native.init_tests()

    ci = CarInterface(params())
    ci.update([])
    ci.CS.out.vEgo = 22.0
    ci.CS.out.cruiseState.enabled = True
    ci.CS.out.brakePressed = False

    parser = CANParser(DBC[CAR.JEEP_CHEROKEE_5TH_GEN][Bus.pt], [("LKAS_COMMAND", 0)], 0)
    command = structs.CarControl(enabled=True, latActive=True)
    command.actuators.torque = 1.0

    # Arm and build up torque while engaged
    native.set_controls_allowed(True)
    for frame in range(201, 215):
      ci.CC.frame = frame
      ci.CS.out.steeringTorqueEps = ci.CC.apply_torque_last
      native.set_torque_meas(ci.CC.apply_torque_last, ci.CC.apply_torque_last)
      native.set_timer(frame * 10_000)
      actuators, sends = ci.CC.update(command.as_reader(), ci.CS, frame * 10_000_000)
      for addr, data, bus in sends:
        if addr == 0x1F6:
          self.assertTrue(native.safety_tx_hook(make_CANPacket(addr, bus, data)), (frame, actuators.torqueOutputCan))
    peak_torque = ci.CC.apply_torque_last
    self.assertGreater(peak_torque, 20)

    # Brake press immediately starts ramp-down on CAN even before CC.latActive clears
    ci.CS.out.brakePressed = True
    native.set_controls_allowed(False)
    for offset in range(1, 3):
      frame = 215 + offset - 1
      ci.CC.frame = frame
      ci.CS.out.steeringTorqueEps = ci.CC.apply_torque_last
      native.set_torque_meas(ci.CC.apply_torque_last, ci.CC.apply_torque_last)
      native.set_timer(frame * 10_000)
      actuators, sends = ci.CC.update(command.as_reader(), ci.CS, frame * 10_000_000)
      parser.update((frame * 10_000_000, sends))
      self.assertEqual(actuators.torqueOutputCan, peak_torque - 4 * offset)
      self.assertEqual(parser.vl["LKAS_COMMAND"]["LKAS_CONTROL_BIT"], 1)
      for addr, data, bus in sends:
        if addr == 0x1F6:
          self.assertTrue(native.safety_tx_hook(make_CANPacket(addr, bus, data)), (frame, actuators.torqueOutputCan))

    # Mid-ramp re-engage resumes cleanly from ramped torque
    ci.CS.out.brakePressed = False
    native.set_controls_allowed(True)
    mid_torque = ci.CC.apply_torque_last
    ci.CC.frame = 217
    ci.CS.out.steeringTorqueEps = mid_torque
    native.set_torque_meas(mid_torque, mid_torque)
    native.set_timer(217 * 10_000)
    actuators, sends = ci.CC.update(command.as_reader(), ci.CS, 217 * 10_000_000)
    self.assertEqual(actuators.torqueOutputCan, mid_torque + 4)
    for addr, data, bus in sends:
      if addr == 0x1F6:
        self.assertTrue(native.safety_tx_hook(make_CANPacket(addr, bus, data)))

    # Dropping below minSteerSpeed - 2.0 ramps to zero keeping LKAS_CONTROL_BIT=1,
    # then records falling edge when LKAS_CONTROL_BIT actually drops to 0.
    ci.CS.out.vEgo = 16.0
    ci.CS.out.cruiseState.enabled = False
    command.latActive = False
    native.set_controls_allowed(False)
    frame = 218
    falling_edge_frame = None
    while True:
      ci.CC.frame = frame
      ci.CS.out.steeringTorqueEps = ci.CC.apply_torque_last
      native.set_torque_meas(ci.CC.apply_torque_last, ci.CC.apply_torque_last)
      native.set_timer(frame * 10_000)
      actuators, sends = ci.CC.update(command.as_reader(), ci.CS, frame * 10_000_000)
      parser.update((frame * 10_000_000, sends))
      for addr, data, bus in sends:
        if addr == 0x1F6:
          self.assertTrue(native.safety_tx_hook(make_CANPacket(addr, bus, data)))
      if actuators.torqueOutputCan == 0:
        self.assertEqual(parser.vl["LKAS_COMMAND"]["LKAS_CONTROL_BIT"], 0)
        falling_edge_frame = frame
        break
      self.assertEqual(parser.vl["LKAS_COMMAND"]["LKAS_CONTROL_BIT"], 1)
      frame += 1

    self.assertEqual(ci.CC.last_lkas_falling_edge, falling_edge_frame)

    # Cooldown enforces > 200 frames from the actual CAN falling edge
    ci.CS.out.vEgo = 22.0
    ci.CS.out.cruiseState.enabled = True
    command.latActive = True
    ci.CC.frame = falling_edge_frame + 200
    ci.CC.update(command.as_reader(), ci.CS, ci.CC.frame * 10_000_000)
    self.assertFalse(ci.CC.lkas_control_bit_prev)

    ci.CC.frame = falling_edge_frame + 201
    ci.CC.update(command.as_reader(), ci.CS, ci.CC.frame * 10_000_000)
    self.assertTrue(ci.CC.lkas_control_bit_prev)

  def test_redneck_cruise_buttons_preserved_and_pass_safety(self):
    native = libsafety_py.libsafety
    self.assertEqual(native.set_safety_hooks(30, 0), 0)
    native.init_tests()

    ci = CarInterface(params())
    ci.update([])
    ci.CS.out.cruiseState.enabled = True
    ci.CS.out.gasPressed = False
    ci.CS.button_counter = 5
    ci.CS.redneck_send_button = 1
    command = structs.CarControl(enabled=True, latActive=False)
    ci.CC.frame = 10

    _, sends = ci.CC.update(command.as_reader(), ci.CS, 100_000_000)
    button_msgs = [(addr, data, bus) for addr, data, bus in sends if addr == 0x2FA]
    self.assertEqual(len(button_msgs), 1)

    addr, data, bus = button_msgs[0]
    native.set_controls_allowed(False)
    self.assertFalse(native.safety_tx_hook(make_CANPacket(addr, bus, data)))
    native.set_controls_allowed(True)
    self.assertTrue(native.safety_tx_hook(make_CANPacket(addr, bus, data)))
