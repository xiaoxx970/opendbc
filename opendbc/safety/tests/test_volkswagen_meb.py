#!/usr/bin/env python3
import numpy as np
import unittest

from opendbc.car.structs import CarParams
from opendbc.car.volkswagen.values import VolkswagenSafetyFlags
import opendbc.safety.tests.common as common

MAX_ACCEL = 2.0
MIN_ACCEL = -3.5

# ACC_18.ACC_Anforderung_HMS
HMS_KEINE_ANFORDERUNG = 0
HMS_HALTEN = 1
HMS_ANFAHREN = 4
HMS_LOESEN_UEBER_RAMPE = 5

# ACC_18.ACC_Status_ACC
ACC_AKTIV_REGELT = 3
ACC_OVERRIDE = 4

# MEB message IDs
MSG_LH_EPS_03  = 0x9F
MSG_AWV_03     = 0xDB
MSG_ESC_51     = 0xFC
MSG_Motor_51   = 0x10B
MSG_GRA_ACC_01 = 0x12B
MSG_QFK_01     = 0x13D
MSG_ACC_18     = 0x14D
MSG_KLR_01     = 0x25D
MSG_TA_01      = 0x26B
MSG_ACC_19     = 0x300
MSG_HCA_03     = 0x303
MSG_LDW_02     = 0x397
MSG_MOTOR_14   = 0x3BE
# sunnypilot: EA messages for AEB mitigation, MSG_MEB_ACC_01 alias for ACC_19
MSG_EA_01      = 0x1A4
MSG_EA_02      = 0x1F0
# predictive street data, sent towards the ADAS side for the cluster lane display
MSG_PSD_04     = 0x462
MSG_PSD_05     = 0x463
MSG_PSD_06     = 0x464
MSG_MEB_ACC_01 = MSG_ACC_19
MSG_MEB_AWV_01 = 0x16A954AD
MSG_STRUKTUREN_01 = 0x24F
MSG_DIAGNOSTIC = 0x700


class TestVolkswagenMebSafetyBase(common.CarSafetyTest, common.CurvatureSteeringSafetyTest):
  STANDSTILL_THRESHOLD = 0
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_HCA_03, MSG_LDW_02, MSG_EA_02), 2: (MSG_KLR_01,)}

  MAX_CURVATURE = 29105
  MAX_CURVATURE_TEST = 0.195
  CURVATURE_TO_CAN = 149253.7313
  MAX_POWER = 125
  MAX_POWER_TEST = 50
  SEND_RATE = 0.02
  LATERAL_FREQUENCY = 50  # Hz

  cnt_curvature_cmd = 0

  def _set_prev_desired_power(self, power: int):
    # init with local tx sequence
    prev_allowed = self.safety.get_controls_allowed()
    self.safety.set_controls_allowed(True)
    self._tx(self._curvature_cmd_msg(0, steer_req=True, power=power))
    self.safety.set_controls_allowed(prev_allowed)

  # The camera's HCA_03 and LDW_02 reach the car only while openpilot is not sending its own (stock Lane Assist)
  STOCK_LANE_ASSIST_HANDOVER_US = {MSG_HCA_03: 50000, MSG_LDW_02: 250000}

  def _stock_lane_assist_op_msg(self, addr, steer_req=False):
    if addr == MSG_HCA_03:
      return self._curvature_cmd_msg(0, steer_req=steer_req, power=50 if steer_req else 0, increment_timer=False)
    return self.packer.make_can_msg_safety("LDW_02", 0, {})

  def test_stock_lane_assist_forwarded_while_openpilot_silent(self):
    for addr, handover_us in self.STOCK_LANE_ASSIST_HANDOVER_US.items():
      self.safety.init_tests()
      self.safety.set_timer(1000)
      self.assertEqual(0, self.safety.safety_fwd_hook(2, addr))

      self.assertTrue(self._tx(self._stock_lane_assist_op_msg(addr)))
      self.assertEqual(-1, self.safety.safety_fwd_hook(2, addr))
      self.safety.set_timer(1000 + handover_us - 1)
      self.assertEqual(-1, self.safety.safety_fwd_hook(2, addr))
      self.safety.set_timer(1000 + handover_us)
      self.assertEqual(0, self.safety.safety_fwd_hook(2, addr))

      # only the camera side is switched
      self.assertEqual(2, self.safety.safety_fwd_hook(0, addr))

  def test_stock_lane_assist_handover_across_timer_wrap(self):
    for addr, handover_us in self.STOCK_LANE_ASSIST_HANDOVER_US.items():
      self.safety.init_tests()
      self.safety.set_timer(2**32 - 1000)
      self.assertTrue(self._tx(self._stock_lane_assist_op_msg(addr)))
      self.safety.set_timer(handover_us - 1001)
      self.assertEqual(-1, self.safety.safety_fwd_hook(2, addr))
      self.safety.set_timer(handover_us - 1000)
      self.assertEqual(0, self.safety.safety_fwd_hook(2, addr))

  def test_stock_lane_assist_not_blocked_by_rejected_steering(self):
    # a steering request panda refuses never reaches the car, so it must not silence the camera either
    self.safety.set_controls_allowed(False)
    self.safety.set_timer(1000)
    self.assertFalse(self._tx(self._stock_lane_assist_op_msg(MSG_HCA_03, steer_req=True)))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, MSG_HCA_03))

  def test_power_limit(self):
    max_power_can = self.MAX_POWER
    max_power = self.MAX_POWER_TEST
    self._set_prev_desired_power(max_power_can)
    self.safety.set_controls_allowed(True)

    self.assertTrue(self._tx(self._curvature_cmd_msg(0, steer_req=True, power=max_power)))
    self.assertTrue(self.safety.get_controls_allowed())

    self.assertFalse(self._tx(self._curvature_cmd_msg(0, steer_req=True, power=max_power + 1)))

    self.safety.set_controls_allowed(True)

    self.assertTrue(self._tx(self._curvature_cmd_msg(0, steer_req=True, power=max_power - 1)))
    self.assertTrue(self.safety.get_controls_allowed())

    self.assertFalse(self._tx(self._curvature_cmd_msg(0, steer_req=False, power=max_power)))

    self.safety.set_controls_allowed(True)

    self.assertTrue(self._tx(self._curvature_cmd_msg(0, steer_req=True, power=max_power)))
    self.assertTrue(self.safety.get_controls_allowed())

    self.assertFalse(self._tx(self._curvature_cmd_msg(0, steer_req=False, power=-max_power)))

  def test_power_without_control(self):
    max_power_can = self.MAX_POWER
    max_power = self.MAX_POWER_TEST
    self._set_prev_desired_power(max_power_can)
    self.safety.set_controls_allowed(False)

    self.assertFalse(self._tx(self._curvature_cmd_msg(0, steer_req=False, power=max_power)))
    self.assertTrue(self._tx(self._curvature_cmd_msg(0, steer_req=False, power=0)))

    self._set_prev_desired_power(max_power - 1)
    self.assertFalse(self._tx(self._curvature_cmd_msg(0, steer_req=False, power=max_power)))

    # When controls are not allowed, steer_req=True is gated only by the power check:
    # steady or rising power is disallowed, but a strictly decreasing power (steering
    # wind-down at disengagement) is permitted so the EPS torque authority ramps to zero
    self._set_prev_desired_power(max_power - 1)
    self.assertFalse(self._tx(self._curvature_cmd_msg(0, steer_req=True, power=max_power)))      # rising power
    self.assertFalse(self._tx(self._curvature_cmd_msg(0, steer_req=True, power=max_power)))      # steady power
    self.assertTrue(self._tx(self._curvature_cmd_msg(0, steer_req=True, power=max_power - 1)))   # decreasing power

  def _speed_msg(self, speed: float):
    spd_kph = speed * 3.6
    values = {f"{s}_Radgeschw": spd_kph for s in ("VL", "VR", "HL", "HR")}
    return self.packer.make_can_msg_safety("ESC_51", 0, values)

  def _speed_msg_2(self, speed: float):
    values = {"ESP_v_Signal": speed * 3.6}
    return self.packer.make_can_msg_safety("ESP_21", 0, values)

  def _motor_14_msg(self, brake):
    values = {"MO_Fahrer_bremst": brake}
    return self.packer.make_can_msg_safety("Motor_14", 0, values)

  def _user_brake_msg(self, brake):
    return self._motor_14_msg(brake)

  def _user_gas_msg(self, gas):
    values = {"Accel_Pedal_Pressure": 1 if gas else 0, "TSK_Status": 3}
    return self.packer.make_can_msg_safety("Motor_51", 0, values)

  def _curvature_meas_msg(self, curvature):
    values = {"Curvature": abs(curvature), "Curvature_VZ": curvature > 0}
    return self.packer.make_can_msg_safety("QFK_01", 0, values)

  def _curvature_cmd_msg(self, curvature, steer_req=1, power=50, increment_timer=True):
    if increment_timer:
      self.safety.set_timer(self.cnt_curvature_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_curvature_cmd += 1
    values = {
      "Curvature": abs(curvature),
      "Curvature_VZ": curvature > 0,
      "RequestStatus": 4 if steer_req else 0,
      "Power": power,
    }
    return self.packer.make_can_msg_safety("HCA_03", 0, values)

  def _accel_msg(self, accel, hold_type=0, acc_status=0, acc_anfahren=0, acc_anhalten=0):
    values = {"ACC_Sollbeschleunigung_02": accel, "ACC_Anforderung_HMS": hold_type,
              "ACC_Status_ACC": acc_status, "ACC_Anfahren": acc_anfahren,
              "ACC_Anhalten": acc_anhalten}
    return self.packer.make_can_msg_safety("ACC_18", 0, values)

  def _aeb_msg(self, active, counter=0):
    values = {"AEB_Active": active, "COUNTER": counter}
    return self.packer.make_can_msg_safety("AWV_03", 2, values)

  def _tsk_status_msg(self, enable, main_switch=True):
    if main_switch:
      tsk_status = 3 if enable else 2
    else:
      tsk_status = 0
    values = {"TSK_Status": tsk_status}
    return self.packer.make_can_msg_safety("Motor_51", 0, values)

  def _pcm_status_msg(self, enable):
    return self._tsk_status_msg(enable)

  def _torque_driver_msg(self, torque):
    values = {"EPS_Lenkmoment": abs(torque), "EPS_VZ_Lenkmoment": torque < 0}
    return self.packer.make_can_msg_safety("LH_EPS_03", 0, values)

  def _button_msg(self, cancel=0, resume=0, _set=0, main=0, main_momentary=1, bus=2, travel_assist=0):
    values = {"GRA_Abbrechen": cancel, "GRA_Tip_Setzen": _set, "GRA_Tip_Wiederaufnahme": resume,
              "GRA_Hauptschalter": main, "GRA_Typ_Hauptschalter": main_momentary, "GRA_TravelAssist": travel_assist}
    return self.packer.make_can_msg_safety("GRA_ACC_01", bus, values)

  def test_curvature_measurements(self):
    self._rx(self._curvature_meas_msg(0.15))
    self._rx(self._curvature_meas_msg(-0.1))
    self._rx(self._curvature_meas_msg(0))
    self._rx(self._curvature_meas_msg(0))
    self._rx(self._curvature_meas_msg(0))
    self._rx(self._curvature_meas_msg(0))

    self.assertEqual(int(-0.1 * self.CURVATURE_TO_CAN), self.safety.get_curvature_meas_min())
    self.assertEqual(int(0.15 * self.CURVATURE_TO_CAN), self.safety.get_curvature_meas_max())

    self._rx(self._curvature_meas_msg(0))
    self.assertEqual(0, self.safety.get_curvature_meas_max())
    self.assertEqual(int(-0.1 * self.CURVATURE_TO_CAN), self.safety.get_curvature_meas_min())

    self._rx(self._curvature_meas_msg(0))
    self.assertEqual(0, self.safety.get_curvature_meas_max())
    self.assertEqual(0, self.safety.get_curvature_meas_min())

  def test_torque_driver_measurements(self):
    for t in (0, 100, -100, 250, -250):
      self._rx(self._torque_driver_msg(t))
      self.assertGreaterEqual(self.safety.get_torque_driver_max(), t)
      self.assertLessEqual(self.safety.get_torque_driver_min(), t)

  def test_rx_hook(self):
    # Verify checksum and counter enforcement for every checked MEB message.
    for name in ("LH_EPS_03", "Motor_14", "GRA_ACC_01", "QFK_01", "ESP_21", "Motor_51", "ESC_51"):
      with self.subTest(msg=name):
        # an expected counter sequence is always accepted, and clears the wrong counter count
        for _ in range(common.MAX_WRONG_COUNTERS + 1):
          self.assertTrue(self._rx(self.packer.make_can_msg_safety(name, 0, {})))

        # mess with the checksum to make it fail, it's the first byte of every MEB message
        msg = self.packer.make_can_msg_safety(name, 0, {})
        msg[0].data[0] ^= 0xFF
        self.assertFalse(self._rx(msg))

        # a stuck counter fails as well, its checksum is still correct
        msg[0].data[0] ^= 0xFF
        for i in range(common.MAX_WRONG_COUNTERS):
          should_rx = i < common.MAX_WRONG_COUNTERS - 1
          self.assertEqual(should_rx, self._rx(msg))

  def test_main_switch_off_disables_controls(self):
    for tsk_status in range(8):
      self.safety.set_controls_allowed(True)
      self._rx(self.packer.make_can_msg_safety("Motor_51", 0, {"TSK_Status": tsk_status}))
      self.assertEqual(tsk_status in (2, 3, 4, 5), self.safety.get_acc_main_on())
      long_control = bool(self.SAFETY_PARAM & VolkswagenSafetyFlags.LONG_CONTROL)
      self.assertEqual(tsk_status in (3, 4, 5) or (tsk_status == 2 and long_control), self.safety.get_controls_allowed())

  def test_momentary_main_button_rising_edge(self):
    # a momentary main switch cancels ACC in the car, so it must drop controls here too
    self._rx(self._button_msg(main=0, main_momentary=1, bus=0))
    self.safety.set_controls_allowed(True)
    self._rx(self._button_msg(main=1, main_momentary=1, bus=0))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_momentary_main_button_held(self):
    # only the rising edge cancels, a held button must not keep clearing controls
    self._rx(self._button_msg(main=1, main_momentary=1, bus=0))
    self.safety.set_controls_allowed(True)
    self._rx(self._button_msg(main=1, main_momentary=1, bus=0))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_latching_main_switch_not_a_cancel(self):
    # where the main switch latches it reports ACC main state, not a cancel press
    self._rx(self._button_msg(main=0, main_momentary=0, bus=0))
    self.safety.set_controls_allowed(True)
    self._rx(self._button_msg(main=1, main_momentary=0, bus=0))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_rx_hook_speed_mismatch(self):
    for speed in np.arange(0, 40, 0.5):
      for speed_delta in np.arange(-5, 5, 0.1):
        speed_2 = round(max(speed + speed_delta, 0), 1)
        self._rx(self._speed_msg(speed))
        self._rx(self._speed_msg_2(speed_2))
        self.safety.set_controls_allowed(True)
        self._tx(self._curvature_cmd_msg(0, steer_req=True))

        within_delta = common.speeds_within_delta(speed, speed_2)
        self.assertEqual(self.safety.get_controls_allowed(), within_delta)

  def test_curvature_violation(self):
    # MEB and MQB Evo reset the reference to measured curvature on violations.
    meas = self.MAX_CURVATURE_TEST / 4
    self.safety.set_controls_allowed(True)
    self._reset_curvature_measurement(meas)
    self._set_prev_desired_curvature(0)

    # cause a violation by sending a command far from prev=0
    self.assertFalse(self._tx(self._curvature_cmd_msg(self.MAX_CURVATURE_TEST, steer_req=True, power=50)))

    self.assertEqual(self.safety.get_curvature_meas_min(), self.safety.get_desired_curvature_last())

  def test_curvature_cmd_when_not_steering(self):
    # Tests that only a zero curvature is allowed while the steer
    # actuation bit is 0, regardless of controls allowed or meas
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)

      for steer_req in (True, False):
        for curvature_meas in np.arange(-self.MAX_CURVATURE_TEST, self.MAX_CURVATURE_TEST, self.MAX_CURVATURE_TEST / 5):
          self._reset_curvature_measurement(curvature_meas)

          for curvature_cmd in np.arange(-self.MAX_CURVATURE_TEST, self.MAX_CURVATURE_TEST, self.MAX_CURVATURE_TEST / 5):
            self._set_prev_desired_curvature(curvature_cmd)

            # controls_allowed is checked if actuation bit is 1, else the curvature must be zero (inactive)
            should_tx = controls_allowed if steer_req else round(curvature_cmd * self.CURVATURE_TO_CAN) == 0
            self.assertEqual(should_tx, self._tx(self._curvature_cmd_msg(curvature_cmd, steer_req=steer_req, power=50 if steer_req else 0)))


class TestVolkswagenMebStockSafety(TestVolkswagenMebSafetyBase):
  DBC = "vw_meb_generated"
  SAFETY_MODEL = CarParams.SafetyModel.volkswagenMeb

  TX_MSGS = [[MSG_HCA_03, 0], [MSG_LDW_02, 0], [MSG_GRA_ACC_01, 0], [MSG_GRA_ACC_01, 2],
             [MSG_EA_01, 0], [MSG_EA_02, 0], [MSG_KLR_01, 0], [MSG_KLR_01, 2]]
  FWD_BLACKLISTED_ADDRS = {0: [MSG_KLR_01], 2: [MSG_EA_02]}

  def test_spam_cancel_safety_check(self):
    self.safety.set_controls_allowed(0)
    self.assertTrue(self._tx(self._button_msg(cancel=1)))
    self.assertFalse(self._tx(self._button_msg(resume=1)))
    self.assertFalse(self._tx(self._button_msg(_set=1)))
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._tx(self._button_msg(resume=1)))


class TestVolkswagenMebGen2StockSafety(TestVolkswagenMebStockSafety):
  DBC = "vw_meb_2024_generated"
  SAFETY_PARAM = VolkswagenSafetyFlags.ALT_CRC_VARIANT_1


# sunnypilot: MQBevo shares the MEB safety hooks (alias)
class TestVolkswagenMqbEvoStockSafety(TestVolkswagenMebStockSafety):
  DBC = "vw_mqbevo_generated"
  SAFETY_MODEL = CarParams.SafetyModel.volkswagenMqbEvo


class TestVolkswagenMqbEvoGen2StockSafety(TestVolkswagenMqbEvoStockSafety):
  DBC = "vw_mqbevo_2024_generated"
  SAFETY_PARAM = VolkswagenSafetyFlags.ALT_CRC_VARIANT_1


class TestVolkswagenMebLongSafety(TestVolkswagenMebSafetyBase):
  DBC = "vw_meb_generated"
  SAFETY_MODEL = CarParams.SafetyModel.volkswagenMeb
  SAFETY_PARAM = VolkswagenSafetyFlags.LONG_CONTROL

  TX_MSGS = [[MSG_HCA_03, 0], [MSG_LDW_02, 0],
             [MSG_MEB_ACC_01, 0], [MSG_ACC_18, 0], [MSG_TA_01, 0],
             [MSG_EA_01, 0], [MSG_EA_02, 0], [MSG_KLR_01, 0], [MSG_KLR_01, 2],
             [MSG_PSD_04, 2], [MSG_PSD_05, 2], [MSG_PSD_06, 2], [MSG_GRA_ACC_01, 2]]
  FWD_BLACKLISTED_ADDRS = {0: [MSG_KLR_01],
                           2: [MSG_EA_02, MSG_MEB_ACC_01, MSG_ACC_18, MSG_TA_01]}
  RELAY_MALFUNCTION_ADDRS = {0: (MSG_HCA_03, MSG_LDW_02, MSG_EA_02, MSG_TA_01, MSG_MEB_ACC_01, MSG_ACC_18),
                             2: (MSG_KLR_01,)}

  ACCEL_OVERRIDE = 0
  INACTIVE_ACCEL = 3.01

  def _ignore_frequency_check_msgs(self):
    return [self._aeb_msg(False)]

  def test_radar_1hz_rx_check(self):
    checked_messages = ("LH_EPS_03", "Motor_14", "GRA_ACC_01", "QFK_01", "ESP_21", "Motor_51", "ESC_51")
    for name in checked_messages:
      self.assertTrue(self._rx(self.packer.make_can_msg_safety(name, 0, {})))
    self.assertTrue(self._rx(self._aeb_msg(False)))

    # AWV_03 is a 1 Hz safety message: it must not fail the generic 10 Hz minimum.
    self.safety.set_timer(1_000_000)
    self.safety.set_controls_allowed(True)
    self.safety.safety_tick()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.safety_config_valid())

    # The frequency exception must not disable the timeout for missing AWV_03.
    self.safety.set_timer(11_000_001)
    for name in checked_messages:
      self.assertTrue(self._rx(self.packer.make_can_msg_safety(name, 0, {})))
    self.safety.set_controls_allowed(True)
    self.safety.safety_tick()
    self.assertFalse(self.safety.get_controls_allowed())

  # stock cruise controls are entirely bypassed under openpilot longitudinal control
  def test_disable_control_allowed_from_cruise(self):
    pass

  def test_enable_control_allowed_from_cruise(self):
    pass

  def test_cruise_engaged_prev(self):
    pass

  def test_set_and_resume_buttons(self):
    for button in ["_set", "resume", "travel_assist"]:
      # ACC main switch must be on, engage on rising edge like the radar's own ACC
      self.safety.set_controls_allowed(0)
      self._rx(self._tsk_status_msg(False, main_switch=False))
      self._rx(self._button_msg(bus=0))
      self._rx(self._button_msg(**{button: 1}, bus=0))
      self.assertFalse(self.safety.get_controls_allowed(), f"controls allowed on {button} with main switch off")
      self._rx(self._tsk_status_msg(False, main_switch=True))
      self._rx(self._button_msg(bus=0))
      self.assertFalse(self.safety.get_controls_allowed(), f"controls allowed on {button} falling edge")
      self._rx(self._button_msg(**{button: 1}, bus=0))
      self.assertTrue(self.safety.get_controls_allowed(), f"controls not allowed on {button} rising edge")

      # a key held through a cancel does not engage again
      self._rx(self._button_msg(**{button: 1}, cancel=1, bus=0))
      self.assertFalse(self.safety.get_controls_allowed())
      self._rx(self._button_msg(**{button: 1}, bus=0))
      self._rx(self._button_msg(bus=0))
      self.assertFalse(self.safety.get_controls_allowed(), f"controls allowed on held {button}")

  def test_radar_cancel_only(self):
    # the buttons only go to the radar to cancel its own ACC, never to set or resume it
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.assertTrue(self._tx(self._button_msg(cancel=1)))
      self.assertFalse(self._tx(self._button_msg(resume=1)))
      self.assertFalse(self._tx(self._button_msg(_set=1)))

  def test_reengage_resets_heartbeat_mismatches(self):
    # openpilot refuses RESUME, then engages with SET right before the heartbeat check would time out the RESUME
    self.safety.safety_heartbeat(False)
    self._rx(self._tsk_status_msg(False, main_switch=True))
    for button in ("resume", "set"):
      self._rx(self._button_msg(_set=(button == "set"), resume=(button == "resume"), bus=0))
      self._rx(self._button_msg(bus=0))
      self.safety.safety_heartbeat_check()
      self.safety.safety_heartbeat_check()
      self.assertTrue(self.safety.get_controls_allowed())

  def test_cancel_button(self):
    # Disable on rising edge of cancel button
    self._rx(self._tsk_status_msg(False, main_switch=True))
    self.safety.set_controls_allowed(1)
    self._rx(self._button_msg(cancel=True, bus=0))
    self.assertFalse(self.safety.get_controls_allowed(), "controls allowed after cancel")

  def test_main_switch(self):
    # Disable as soon as main switch turns off
    self._rx(self._tsk_status_msg(False, main_switch=True))
    self.safety.set_controls_allowed(1)
    self._rx(self._tsk_status_msg(False, main_switch=False))
    self.assertFalse(self.safety.get_controls_allowed(), "controls allowed after ACC main switch off")

  def test_accel_safety_check(self):
    for controls_allowed in [True, False]:
      for accel in np.concatenate((np.arange(MIN_ACCEL - 2, MAX_ACCEL + 2, 0.03), [0, self.INACTIVE_ACCEL])):
        accel = round(accel, 2)
        is_inactive_accel = accel == self.INACTIVE_ACCEL
        send = (controls_allowed and MIN_ACCEL <= accel <= MAX_ACCEL) or is_inactive_accel
        self.safety.set_controls_allowed(controls_allowed)
        self.assertEqual(send, self._tx(self._accel_msg(accel)), (controls_allowed, accel))

  def test_accel_override(self):
    for gas_pressed in (False, True):
      self.safety.set_controls_allowed(True)
      self.safety.set_gas_pressed_prev(gas_pressed)
      self.assertTrue(self._tx(self._accel_msg(self.ACCEL_OVERRIDE)))
      self.assertEqual(not gas_pressed, self._tx(self._accel_msg(MAX_ACCEL)))

      self.safety.set_controls_allowed(False)
      self.assertFalse(self._tx(self._accel_msg(self.ACCEL_OVERRIDE)))
      self.assertTrue(self._tx(self._accel_msg(self.INACTIVE_ACCEL)))

  def test_stock_aeb_blocks_longitudinal(self):
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._rx(self._aeb_msg(False, counter=0)))
    self.assertTrue(self._tx(self._accel_msg(MAX_ACCEL)))

    self.assertTrue(self._rx(self._aeb_msg(True, counter=1)))
    self.assertTrue(self.safety.safety_a.state.volkswagen_stock_aeb)
    self.assertTrue(self.safety.safety_b.state.volkswagen_stock_aeb)
    self.assertFalse(self._tx(self._accel_msg(MAX_ACCEL)))
    self.assertFalse(self._tx(self._accel_msg(self.ACCEL_OVERRIDE)))
    self.assertTrue(self._tx(self._accel_msg(self.INACTIVE_ACCEL)))

  def test_camera_harness_keeps_radar_replacements_scoped(self):
    replacements = ((MSG_AWV_03, 48), (MSG_MEB_AWV_01, 8), (MSG_STRUKTUREN_01, 64))
    for address, length in replacements:
      self.assertFalse(self._tx(common.make_msg(0, address, length)))
    self.assertTrue(self.safety.get_rx_check_ignore_frequency(MSG_AWV_03, 2))

    self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM | VolkswagenSafetyFlags.DISABLE_RADAR)
    self.assertFalse(self.safety.get_rx_check_ignore_frequency(MSG_AWV_03, 2))
    for address, length in replacements:
      self.assertTrue(self._tx(common.make_msg(0, address, length)))
      self.assertFalse(self._tx(common.make_msg(2, address, length)))
    self.assertTrue(self._tx(common.make_msg(0, MSG_DIAGNOSTIC, dat=bytes.fromhex("02 3E 80 00 00 00 00 00"))))
    self.assertFalse(self._tx(common.make_msg(0, MSG_DIAGNOSTIC)))

  def test_hold_type_safety_check(self):
    for controls_allowed in (True, False):
      for hold_type in range(8):
        self.safety.set_controls_allowed(controls_allowed)
        send = (hold_type in (HMS_KEINE_ANFORDERUNG, HMS_LOESEN_UEBER_RAMPE) or
                (controls_allowed and hold_type in (HMS_HALTEN, HMS_ANFAHREN)))
        self.assertEqual(send, self._tx(self._accel_msg(self.INACTIVE_ACCEL, hold_type=hold_type)))

  def test_drive_off_and_hold_request_safety_check(self):
    for controls_allowed in (True, False):
      for acc_anfahren in (0, 1):
        for acc_anhalten in (0, 1):
          self.safety.set_controls_allowed(controls_allowed)
          send = controls_allowed or not (acc_anfahren or acc_anhalten)
          self.assertEqual(send, self._tx(self._accel_msg(self.INACTIVE_ACCEL, acc_anfahren=acc_anfahren,
                                                          acc_anhalten=acc_anhalten)))

  def test_acc_status_safety_check(self):
    for controls_allowed in (True, False):
      for acc_status in range(8):
        self.safety.set_controls_allowed(controls_allowed)
        send = controls_allowed or acc_status not in (ACC_AKTIV_REGELT, ACC_OVERRIDE)
        self.assertEqual(send, self._tx(self._accel_msg(self.INACTIVE_ACCEL, acc_status=acc_status)))


class TestVolkswagenMebGen2LongSafety(TestVolkswagenMebLongSafety):
  DBC = "vw_meb_2024_generated"
  SAFETY_PARAM = VolkswagenSafetyFlags.LONG_CONTROL | VolkswagenSafetyFlags.ALT_CRC_VARIANT_1


# sunnypilot: MQBevo Long variant
class TestVolkswagenMqbEvoLongSafety(TestVolkswagenMebLongSafety):
  DBC = "vw_mqbevo_generated"
  SAFETY_MODEL = CarParams.SafetyModel.volkswagenMqbEvo


class TestVolkswagenMqbEvoGen2LongSafety(TestVolkswagenMqbEvoLongSafety):
  DBC = "vw_mqbevo_2024_generated"
  SAFETY_PARAM = VolkswagenSafetyFlags.LONG_CONTROL | VolkswagenSafetyFlags.ALT_CRC_VARIANT_1


class TestVolkswagenMebIgnition(common.CanIgnitionSafetyTest):
  DBC = "vw_meb_generated"
  IGNITION_VALUES = range(2)
  IGNITION_ON_VALUES = {1}  # ZAS_Kl_15
  IGNITION_COUNTER_MOD = 16

  def _ignition_msg(self, value, counter=None, bus=0):
    return self.packer.make_can_msg_safety("Klemmen_Status_01", bus, {"Klemmen_Status_01_BZ": counter, "ZAS_Kl_15": value})


if __name__ == "__main__":
  unittest.main()
