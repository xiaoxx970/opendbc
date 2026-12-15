from types import SimpleNamespace
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.volkswagen import mebcan
from opendbc.car.volkswagen.values import CAR, DBC, CarControllerParams, VolkswagenFlags


LongCtrlState = structs.CarControl.Actuators.LongControlState


class TestMebLongStateMachine(unittest.TestCase):
  PLATFORMS = (
    CAR.VOLKSWAGEN_ID3_MK1,
    CAR.VOLKSWAGEN_ID3_MK2,
    CAR.VOLKSWAGEN_GOLF_MK8,
    CAR.AUDI_A3_MK4,
  )

  @staticmethod
  def make_state_machine(platform):
    CP = SimpleNamespace(carFingerprint=platform, flags=platform.config.flags)
    return mebcan.SunnypilotMebLongStateMachine(CP, CarControllerParams(CP))

  def test_driver_torque_max_matches_three_nm(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        CP = SimpleNamespace(carFingerprint=platform, flags=platform.config.flags)
        self.assertEqual(CarControllerParams(CP).STEER_DRIVER_MAX, 300)

  @staticmethod
  def make_car_state(v_ego=10.0, available=True, acc_faulted=False, stock_aeb=False,
                     gas_pressed=False, brake_pressed=False, esp_hold=False, esp_standstill=False, standstill=None,
                     engine_on=True):
    out = SimpleNamespace(
      vEgo=v_ego,
      standstill=(v_ego == 0.0) if standstill is None else standstill,
      cruiseState=SimpleNamespace(available=available),
      accFaulted=acc_faulted,
      stockAeb=stock_aeb,
      gasPressed=gas_pressed,
      brakePressed=brake_pressed,
    )
    return SimpleNamespace(out=out, esp_hold_confirmation=esp_hold, esp_standstill=esp_standstill, engine_on=engine_on)

  @staticmethod
  def make_car_control(enabled=True, long_active=True, override=False, long_state=LongCtrlState.pid):
    return SimpleNamespace(
      enabled=enabled,
      longActive=long_active,
      cruiseControl=SimpleNamespace(override=override),
      actuators=SimpleNamespace(longControlState=long_state),
    )

  def test_disengage_clears_actionable_bits(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state(v_ego=0.3)
        CC = self.make_car_control(long_state=LongCtrlState.stopping)

        accel, status, hold_type, braking_to_stop, leaving_standstill, held = state.update(CS, CC, -1.0)
        self.assertEqual(status, mebcan.ACC_CTRL_ACTIVE)
        self.assertEqual(hold_type, mebcan.ACC_HMS_HOLD)
        self.assertTrue(braking_to_stop)
        self.assertFalse(leaving_standstill)
        self.assertFalse(held)

        # controlsd can expose the previous stopping state for one transition
        # frame. No actionable bit may survive once longActive is false.
        CC.enabled = False
        CC.longActive = False
        accel, status, hold_type, braking_to_stop, leaving_standstill, held = state.update(CS, CC, -1.0)
        self.assertEqual(accel, state.CCP.ACCEL_INACTIVE)
        self.assertEqual(status, mebcan.ACC_CTRL_ENABLED)
        self.assertEqual(hold_type, mebcan.ACC_HMS_RAMP_RELEASE)
        self.assertFalse(braking_to_stop)
        self.assertFalse(leaving_standstill)
        self.assertFalse(held)
        self.assertFalse(state.acc_enabled)

  def test_hold_release_ramps_until_five_kph(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state(v_ego=0.0, esp_standstill=True)
        CC = self.make_car_control(long_state=LongCtrlState.stopping)
        state.update(CS, CC, -1.0)

        CS.esp_hold_confirmation = True
        accel, _, hold_type, _, _, held = state.update(CS, CC, -1.0)
        self.assertEqual(accel, state.CCP.ACCEL_INACTIVE)
        self.assertEqual(hold_type, mebcan.ACC_HMS_HOLD)
        self.assertTrue(held)

        CC.actuators.longControlState = LongCtrlState.pid
        accel, _, hold_type, _, leaving_standstill, held = state.update(CS, CC, 0.2)
        self.assertEqual(accel, 0.2)
        self.assertEqual(hold_type, mebcan.ACC_HMS_RELEASE)
        self.assertTrue(leaving_standstill)
        self.assertFalse(held)

        CS.esp_hold_confirmation = False
        # HMS leaves hold after ANFAHREN, while ESC still reports standstill.
        _, _, hold_type, _, leaving_standstill, _ = state.update(CS, CC, 0.2)
        self.assertEqual(hold_type, mebcan.ACC_HMS_RELEASE)
        self.assertTrue(leaving_standstill)

        # End ANFAHREN as soon as ESC reports motion, even below the old 0.5 m/s latch.
        CS.esp_standstill = False
        CS.out.vEgo = 0.2
        accel, _, hold_type, braking_to_stop, leaving_standstill, _ = state.update(CS, CC, 0.2)
        self.assertEqual(accel, 0.2)
        self.assertEqual(hold_type, mebcan.ACC_HMS_RAMP_RELEASE)
        self.assertFalse(braking_to_stop)
        self.assertFalse(leaving_standstill)

        CS.out.vEgo = 1.0  # 3.6 km/h, below upstream's ramp release speed
        _, _, hold_type, braking_to_stop, leaving_standstill, _ = state.update(CS, CC, 0.2)
        self.assertEqual(hold_type, mebcan.ACC_HMS_RAMP_RELEASE)
        self.assertFalse(braking_to_stop)
        self.assertFalse(leaving_standstill)

        CS.out.vEgo = 1.5  # 5.4 km/h
        _, _, hold_type, _, _, _ = state.update(CS, CC, 0.2)
        self.assertEqual(hold_type, mebcan.ACC_HMS_NO_REQUEST)

  def test_no_drive_off_without_hold_confirmation(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state(v_ego=0.0, esp_standstill=True)
        CC = self.make_car_control(long_state=LongCtrlState.pid)

        accel, _, hold_type, _, leaving_standstill, _ = state.update(CS, CC, 0.2)
        self.assertEqual(accel, 0.2)
        self.assertEqual(hold_type, mebcan.ACC_HMS_NO_REQUEST)
        self.assertFalse(leaving_standstill)

  def test_enabled_without_long_active_preserves_acc_session(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state()
        CC = self.make_car_control(enabled=True, long_active=False, override=True)
        accel, status, hold_type, braking_to_stop, leaving_standstill, _ = state.update(CS, CC, 0.0)

        self.assertEqual(accel, 0.0)
        self.assertEqual(status, mebcan.ACC_CTRL_OVERRIDE)
        self.assertEqual(hold_type, mebcan.ACC_HMS_NO_REQUEST)
        self.assertFalse(braking_to_stop)
        self.assertFalse(leaving_standstill)
        self.assertTrue(state.acc_enabled)

  def test_gas_override_release_does_not_enter_standby(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state()
        CC = self.make_car_control()

        accel, status, *_ = state.update(CS, CC, 0.4)
        self.assertEqual(accel, 0.4)
        self.assertEqual(status, mebcan.ACC_CTRL_ACTIVE)

        CS.out.gasPressed = True
        CC.longActive = False
        CC.cruiseControl.override = True
        accel, status, *_ = state.update(CS, CC, 0.0)
        self.assertEqual(accel, 0.0)
        self.assertEqual(status, mebcan.ACC_CTRL_OVERRIDE)

        # controlsd can clear the override before longActive resumes. CC.enabled
        # remains the stable ACC-session signal across this transition frame.
        CS.out.gasPressed = False
        CC.cruiseControl.override = False
        accel, status, *_ = state.update(CS, CC, 0.0)
        self.assertEqual(accel, 0.0)
        self.assertEqual(status, mebcan.ACC_CTRL_ACTIVE)
        self.assertNotEqual(accel, state.CCP.ACCEL_INACTIVE)
        self.assertTrue(state.acc_enabled)

        CC.longActive = True
        accel, status, *_ = state.update(CS, CC, 0.3)
        self.assertEqual(accel, 0.3)
        self.assertEqual(status, mebcan.ACC_CTRL_ACTIVE)

  def test_gas_override_from_hold_ramps_before_no_request(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state(v_ego=0.0, esp_hold=True, esp_standstill=True)
        CC = self.make_car_control(long_state=LongCtrlState.stopping)
        state.update(CS, CC, -1.0)

        CS.out.gasPressed = True
        CC.longActive = False
        CC.cruiseControl.override = True
        for _ in range(state.RAMP_FRAMES):
          accel, status, hold_type, braking_to_stop, leaving_standstill, _ = state.update(CS, CC, 0.0)
          self.assertEqual(accel, 0.0)
          self.assertEqual(status, mebcan.ACC_CTRL_OVERRIDE)
          self.assertEqual(hold_type, mebcan.ACC_HMS_RAMP_RELEASE)
          self.assertFalse(braking_to_stop)
          self.assertFalse(leaving_standstill)

        _, _, hold_type, _, _, _ = state.update(CS, CC, 0.0)
        self.assertEqual(hold_type, mebcan.ACC_HMS_NO_REQUEST)

  def test_upstream_override_and_stock_aeb(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state(gas_pressed=True)
        CC = self.make_car_control(enabled=True, long_active=False, override=True)
        accel, status, _, braking_to_stop, leaving_standstill, _ = state.update(CS, CC, 0.0)
        self.assertEqual(accel, 0.0)
        self.assertEqual(status, mebcan.ACC_CTRL_OVERRIDE)
        self.assertFalse(braking_to_stop)
        self.assertFalse(leaving_standstill)
        self.assertTrue(state.acc_enabled)

        state = self.make_state_machine(platform)
        CS = self.make_car_state(stock_aeb=True)
        CC = self.make_car_control(enabled=True, long_active=True)
        accel, status, _, braking_to_stop, leaving_standstill, _ = state.update(CS, CC, 0.5)
        self.assertEqual(accel, state.CCP.ACCEL_INACTIVE)
        self.assertEqual(status, mebcan.ACC_CTRL_ENABLED)
        self.assertFalse(braking_to_stop)
        self.assertFalse(leaving_standstill)
        self.assertFalse(state.acc_enabled)

  def test_acc_fault_uses_upstream_error_state(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state(acc_faulted=True)
        CC = self.make_car_control()

        _, status, hold_type, _, _, _ = state.update(CS, CC, 0.0)
        self.assertEqual(status, mebcan.ACC_CTRL_ERROR)
        self.assertEqual(hold_type, mebcan.ACC_HMS_NO_REQUEST)
        self.assertTrue(state.acc_enabled)

  def test_stock_aeb_from_hold_ramps_and_disables_long(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state(v_ego=0.0, esp_hold=True, esp_standstill=True)
        CC = self.make_car_control(long_state=LongCtrlState.stopping)
        state.update(CS, CC, -1.0)

        CS.out.stockAeb = True
        accel, status, hold_type, braking_to_stop, leaving_standstill, _ = state.update(CS, CC, 0.4)
        self.assertEqual(accel, state.CCP.ACCEL_INACTIVE)
        self.assertEqual(status, mebcan.ACC_CTRL_ENABLED)
        self.assertEqual(hold_type, mebcan.ACC_HMS_RAMP_RELEASE)
        self.assertFalse(braking_to_stop)
        self.assertFalse(leaving_standstill)
        self.assertFalse(state.acc_enabled)

  def test_hold_confirmation_is_trusted_as_a_full_stop(self):
    # The state machine reads CS.esp_hold_confirmation as "stopped and held". On MQB Evo the raw
    # ESP_21.ESP_Haltebestaetigung goes high while still rolling (seen at 0.69 to 2.86 km/h), so carstate
    # gates it on wheel speed before it gets here. This locks in what the state machine may assume:
    # while the gated confirmation is false the car is treated as moving, however slow it is going.
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state(v_ego=0.35, standstill=False, esp_hold=False)
        CC = self.make_car_control(long_state=LongCtrlState.stopping)
        accel, _, hold_type, braking_to_stop, leaving_standstill, held = state.update(CS, CC, -1.0)

        self.assertEqual(hold_type, mebcan.ACC_HMS_HOLD)
        self.assertEqual(accel, -1.0)  # still braking, not the inactive full stop accel
        self.assertTrue(braking_to_stop)
        self.assertFalse(held)
        self.assertFalse(leaving_standstill)

        # a resume while still rolling must not launch
        CC.actuators.longControlState = LongCtrlState.pid
        _, _, _, _, leaving_standstill, _ = state.update(CS, CC, 0.2)
        self.assertFalse(leaving_standstill)

        # once carstate reports the gated confirmation the full stop path is allowed
        CC.actuators.longControlState = LongCtrlState.stopping
        CS.out.vEgo = 0.0
        CS.out.standstill = True
        CS.esp_hold_confirmation = True
        accel, _, hold_type, braking_to_stop, _, held = state.update(CS, CC, -1.0)
        self.assertEqual(hold_type, mebcan.ACC_HMS_HOLD)
        self.assertEqual(accel, state.CCP.ACCEL_INACTIVE)
        self.assertFalse(braking_to_stop)
        self.assertTrue(held)

  def test_start_stop_info_requests_engine_restart(self):
    # 0 = auto stop allowed, 1 = auto stop prohibited, 2 = engine start mandatory
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        mqb_evo = bool(platform.config.flags & VolkswagenFlags.MQB_EVO)

        # driving
        CS = self.make_car_state(v_ego=10.0)
        CC = self.make_car_control()
        state.update(CS, CC, 0.5)
        self.assertEqual(state.start_stop_info, 1)

        # held at a stop, the engine may auto stop
        CS = self.make_car_state(v_ego=0.0, esp_hold=True)
        CC = self.make_car_control(long_state=LongCtrlState.stopping)
        state.update(CS, CC, -1.0)
        self.assertEqual(state.start_stop_info, 0 if mqb_evo else 1)

        # pulling away, request a restart
        CC.actuators.longControlState = LongCtrlState.pid
        _, _, _, _, leaving_standstill, _ = state.update(CS, CC, 0.2)
        self.assertTrue(leaving_standstill)
        self.assertEqual(state.start_stop_info, 2 if mqb_evo else 1)

        # disengaged
        state = self.make_state_machine(platform)
        CS = self.make_car_state(v_ego=10.0)
        CC = self.make_car_control(enabled=False, long_active=False)
        state.update(CS, CC, 0.0)
        self.assertEqual(state.start_stop_info, 0)

  def test_forwards_radar_engine_start_request(self):
    # The radar asks for an engine start when the lead pulls away, also while openpilot is disengaged.
    # The carcontroller passes the radar's ACC_18 only for MQB Evo at a standstill.
    def start_stop_info(platform, state, CS, acc_stock_values):
      CP = SimpleNamespace(carFingerprint=platform, flags=platform.config.flags)
      accel, status, hold_type, braking_to_stop, leaving_standstill, held = state.update(CS, CC, -1.0)
      _, data, _ = mebcan.create_acc_accel_control(
        CANPacker(DBC[platform][Bus.pt]), 0, CP, 2, state.acc_enabled,
        4.0, 4.0, 0.0, 0.0, accel, status, hold_type, braking_to_stop, leaving_standstill, held,
        CS.out.vEgo * 3.6, False, state.start_stop_info, (False, False), acc_stock_values,
      )[0]
      return (data[2] >> 6) & 0x3

    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        for enabled in (False, True):
          state = self.make_state_machine(platform)
          CC = self.make_car_control(enabled=enabled, long_active=enabled, long_state=LongCtrlState.stopping)
          CS = self.make_car_state(v_ego=0.0, esp_hold=True, engine_on=False)
          own = start_stop_info(platform, state, CS, None)
          self.assertEqual(own, state.start_stop_info)

          self.assertEqual(start_stop_info(platform, state, CS, {"ACC_StartStopp_Info": 2}), 2)
          for radar in (0, 1):
            self.assertEqual(start_stop_info(platform, state, CS, {"ACC_StartStopp_Info": radar}), own)
          # nothing passed while moving, or with the radar disabled
          self.assertEqual(start_stop_info(platform, state, CS, {}), own)

  def test_override_holds_until_the_engine_restarts(self):
    # Overriding at a stop with the engine auto stopped must not ramp the hold away before the engine
    # is running again, otherwise the car rolls while waiting for it.
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        mqb_evo = bool(platform.config.flags & VolkswagenFlags.MQB_EVO)
        state = self.make_state_machine(platform)
        CS = self.make_car_state(v_ego=0.0, esp_hold=True)
        CC = self.make_car_control(long_state=LongCtrlState.stopping)
        state.update(CS, CC, -1.0)

        # driver presses the gas while the engine is auto stopped
        CS = self.make_car_state(v_ego=0.0, esp_hold=True, gas_pressed=True, engine_on=False)
        CC = self.make_car_control(enabled=True, long_active=False, override=True)
        _, _, hold_type, _, _, _ = state.update(CS, CC, 0.5)
        self.assertEqual(state.hold_for_engine_start, mqb_evo)
        if mqb_evo:
          self.assertEqual(hold_type, mebcan.ACC_HMS_HOLD)
          self.assertEqual(state.start_stop_info, 2)
        else:
          self.assertEqual(hold_type, mebcan.ACC_HMS_RAMP_RELEASE)

        # engine running, the hold may ramp away
        CS.engine_on = True
        _, _, hold_type, _, _, _ = state.update(CS, CC, 0.5)
        self.assertFalse(state.hold_for_engine_start)
        self.assertEqual(hold_type, mebcan.ACC_HMS_RAMP_RELEASE)

  def launch_accel(self, platform=CAR.VOLKSWAGEN_GOLF_MK8, lead_distance=0.0, planned=0.05, long_state=LongCtrlState.pid, **cs_kwargs):
    state = self.make_state_machine(platform)
    cs_kwargs = {"v_ego": 0.0, "esp_hold": True, "esp_standstill": True, **cs_kwargs}
    return state.update(self.make_car_state(**cs_kwargs), self.make_car_control(long_state=long_state), planned, lead_distance)

  def test_launch_accel_floor_without_a_close_lead(self):
    for lead_distance in (0.0, 10.0, 14.9):
      with self.subTest(lead_distance=lead_distance):
        accel, _, hold_type, _, leaving_standstill, _ = self.launch_accel(lead_distance=lead_distance)
        self.assertTrue(leaving_standstill)
        self.assertEqual(hold_type, 4)  # ANFAHREN
        self.assertEqual(accel, 0.85)

  def test_launch_accel_floor_held_until_the_wheels_turn(self):
    state = self.make_state_machine(CAR.VOLKSWAGEN_GOLF_MK8)
    CC = self.make_car_control()
    self.assertEqual(state.update(self.make_car_state(v_ego=0.0, esp_hold=True, esp_standstill=True), CC, 0.05, 0.0)[0], 0.85)
    # the ESP has released, the wheels have not turned yet
    self.assertEqual(state.update(self.make_car_state(v_ego=0.0, esp_hold=False, esp_standstill=True), CC, 0.1, 0.0)[0], 0.85)
    # the wheels turn: back to the plan
    accel, _, _, _, leaving_standstill, _ = state.update(self.make_car_state(v_ego=0.05, esp_hold=False, esp_standstill=False), CC, 0.2, 0.0)
    self.assertFalse(leaving_standstill)
    self.assertEqual(accel, 0.2)

  def test_launch_accel_floor_ends_above_max_speed(self):
    accel = self.launch_accel(v_ego=0.3, standstill=True, esp_hold=False)[0]
    self.assertEqual(accel, 0.05)

  def test_launch_accel_floor_keeps_a_higher_plan(self):
    self.assertEqual(self.launch_accel(planned=1.2)[0], 1.2)

  def test_launch_accel_unchanged_with_a_close_lead(self):
    for lead_distance in (0.5, 5.1, 9.99, None):
      with self.subTest(lead_distance=lead_distance):
        accel, _, _, _, leaving_standstill, _ = self.launch_accel(lead_distance=lead_distance)
        self.assertTrue(leaving_standstill)
        self.assertEqual(accel, 0.05)

  def test_launch_accel_floor_not_while_stopping_or_on_pedals(self):
    self.assertEqual(self.launch_accel(long_state=LongCtrlState.stopping, planned=-0.5, esp_hold=False)[0], -0.5)
    self.assertEqual(self.launch_accel(gas_pressed=True)[0], 0.05)
    self.assertEqual(self.launch_accel(brake_pressed=True, esp_hold=False)[0], 0.05)

  def test_launch_accel_floor_is_mqb_evo_only(self):
    self.assertEqual(self.launch_accel(platform=CAR.VOLKSWAGEN_ID3_MK1)[0], 0.05)

  def test_aeb_inactive_field_split_preserves_wire_value(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        CP = SimpleNamespace(carFingerprint=platform, flags=platform.config.flags)
        _, data, _ = mebcan.create_aeb_control(CANPacker(DBC[platform][Bus.pt]), 0, CP)

        # AWV_Unavailable is bit 17 and remains clear in the replacement.
        self.assertEqual((int.from_bytes(data, "little") >> 17) & 1, 0)
        # The adjacent explicit SET_ME_63 field preserves the old combined
        # seven-bit inactive wire value of 126.
        self.assertEqual((int.from_bytes(data, "little") >> 17) & 0x7F, 126)

  def test_disengage_message_matches_safety_contract(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        CP = SimpleNamespace(carFingerprint=platform, flags=platform.config.flags)
        state = mebcan.SunnypilotMebLongStateMachine(CP, CarControllerParams(CP))
        CS = self.make_car_state(v_ego=0.3)
        CC = self.make_car_control(long_state=LongCtrlState.stopping)
        state.update(CS, CC, -1.0)

        CC.enabled = False
        CC.longActive = False
        accel, status, hold_type, braking_to_stop, leaving_standstill, held = state.update(CS, CC, -1.0)
        messages = mebcan.create_acc_accel_control(
          CANPacker(DBC[platform][Bus.pt]), 0, CP, 2, state.acc_enabled,
          4.0, 4.0, 0.0, 0.0, accel, status, hold_type,
          braking_to_stop, leaving_standstill, held, CS.out.vEgo * 3.6, False,
        )

        address, data, bus = messages[0]
        self.assertEqual((address, len(data), bus), (0x14D, 32, 0))
        self.assertEqual((data[7] >> 4) & 0x7, mebcan.ACC_CTRL_ENABLED)
        self.assertEqual(data[7] & 0x3, 0)  # ACC_Anfahren / ACC_Anhalten
        self.assertEqual((data[9] >> 5) & 0x7, mebcan.ACC_HMS_RAMP_RELEASE)


if __name__ == "__main__":
  unittest.main()


class TestMqbEvoStopDistance(unittest.TestCase):
  def test_rolls_out_what_the_speed_carries(self):
    # 0.9 km/h: what is left at 0.3 m/s^2, about 0.1 m, not a fixed 0.5 m the ESP would roll on idle creep
    self.assertAlmostEqual(mebcan.mqb_evo_stop_distance(0.9), (0.25 ** 2) / (2 * mebcan.MQB_EVO_STOP_DECEL), places=3)
    self.assertAlmostEqual(mebcan.mqb_evo_stop_distance(2.0), (2.0 / 3.6) ** 2 / (2 * mebcan.MQB_EVO_STOP_DECEL), places=6)

  def test_limits(self):
    # 0 brakes hard on MQB Evo; the stock radar's 1.06 m at most
    for speed in (0., -1., 0.3):
      self.assertEqual(mebcan.mqb_evo_stop_distance(speed), mebcan.MQB_EVO_STOP_DISTANCE_MIN)
    self.assertEqual(mebcan.mqb_evo_stop_distance(20.), mebcan.MQB_EVO_STOP_DISTANCE_MAX)
    speeds = [i * 0.1 for i in range(100)]
    distances = [mebcan.mqb_evo_stop_distance(v) for v in speeds]
    self.assertEqual(distances, sorted(distances))

  def test_sent_while_braking_to_stop_only(self):
    class Recorder:
      def __init__(self):
        self.sent = {}

      def make_can_msg(self, name, bus, values):
        self.sent[name] = dict(values)
        return name, b"", bus

    for platform, expected in ((CAR.VOLKSWAGEN_GOLF_MK8, mebcan.mqb_evo_stop_distance(0.9)), (CAR.VOLKSWAGEN_ID3_MK1, 0.)):
      CP = SimpleNamespace(carFingerprint=platform, flags=platform.config.flags)
      for braking_to_stop, want in ((True, expected), (False, 20.46)):
        with self.subTest(platform=platform, braking_to_stop=braking_to_stop):
          packer = Recorder()
          mebcan.create_acc_accel_control(packer, 0, CP, 0, True, 4.0, 4.0, 0., 0., -0.5, mebcan.ACC_CTRL_ACTIVE,
                                          mebcan.ACC_HMS_HOLD if braking_to_stop else mebcan.ACC_HMS_NO_REQUEST,
                                          braking_to_stop, False, False, 0.9, False)
          self.assertAlmostEqual(packer.sent['ACC_18']['ACC_Anhalteweg'], want, places=6)
