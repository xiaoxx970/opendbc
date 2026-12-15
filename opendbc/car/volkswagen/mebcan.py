from types import SimpleNamespace

from opendbc.can import CANDefine
from opendbc.car import Bus, structs
from opendbc.car.volkswagen.mebutils import map_speed_to_acc_tempolimit
from opendbc.car.volkswagen.values import DBC, VolkswagenFlags
from opendbc.car.volkswagen.speed_limit_manager import PSD_TYPE_CURV_SPEED
from opendbc.car.volkswagen.vision_car_types import vision_car_types
from opendbc.car.common.conversions import Conversions as CV

LongCtrlState = structs.CarControl.Actuators.LongControlState

ACCEL_INACTIVE = 3.01

ACC_CTRL_ERROR    = 6
ACC_CTRL_OVERRIDE = 4
ACC_CTRL_ACTIVE   = 3
ACC_CTRL_ENABLED  = 2
ACC_CTRL_DISABLED = 0

ACC_HMS_RAMP_RELEASE = 5
ACC_HMS_RELEASE      = 4
ACC_HMS_HOLD         = 1
ACC_HMS_NO_REQUEST   = 0

ACC_HUD_ERROR    = 6
ACC_HUD_OVERRIDE = 4
ACC_HUD_ACTIVE   = 3
ACC_HUD_ENABLED  = 2
ACC_HUD_DISABLED = 0


def create_steering_control(packer, bus, apply_curvature, lkas_enabled, power=0, high_send_rate=None):
  values = {
    "Curvature": abs(apply_curvature), # in rad/m
    "Curvature_VZ": 1 if apply_curvature > 0 and lkas_enabled else 0,
    "Power": power if lkas_enabled else 0,
    "RequestStatus": 4 if lkas_enabled else 2,
    "HighSendRate": lkas_enabled if high_send_rate is None else high_send_rate,
  }
  return packer.make_can_msg("HCA_03", bus, values)


def create_eps_update(packer, bus, eps_stock_values, ea_simulated_torque):
  values = {s: eps_stock_values[s] for s in [
    "COUNTER",                     # Sync counter value to EPS output
    "EPS_Lenkungstyp",             # EPS rack type
    "EPS_Berechneter_LW",          # Absolute raw steering angle
    "EPS_VZ_BLW",                  # Raw steering angle sign
    "EPS_HCA_Status",              # EPS HCA control status
  ]}

  values.update({
    # Absolute driver torque input and sign, with EA inactivity mitigation
    "EPS_Lenkmoment": abs(ea_simulated_torque),
    "EPS_VZ_Lenkmoment": 1 if ea_simulated_torque < 0 else 0,
  })

  return packer.make_can_msg("LH_EPS_03", bus, values)


def create_blinker_control(packer, bus, ea_hud_stock_values, ea_control_stock_values, left_blinker, right_blinker, hide_error):
  values = {s: ea_hud_stock_values[s] for s in [
    "EA_Texte",
    "ACF_Lampe_Hands_Off",
    "EA_Infotainment_Anf",
    "EA_Tueren_Anf",
    "EA_Innenraumlicht_Anf",
    "zFAS_Warnblinken",
    "STP_Primaeranz",
    "EA_Bremslichtblinken",
    "EA_Blinken",
    "EA_Unknown",
  ]}

  if ea_hud_stock_values["EA_Blinken"] == 0:
    values.update({
      "EA_Blinken": 1 if left_blinker else (2 if right_blinker else ea_hud_stock_values["EA_Blinken"]),
    })

  # hide error when EA function is disabled by error state
  # this is relevant for radar disable (EA error probably because of missing ethernet communication from radar)
  if hide_error and ea_control_stock_values["EA_Funktionsstatus"] in (0, 1, 7, 8): # init, off, rev err, irrev error
    values.update({
      "EA_Texte": 0,
      "EA_Unknown": 1, # in error state: 3
    })

  return packer.make_can_msg("EA_02", bus, values)


# LDW_Lernmodus_links/rechts (2 bit), verified on a Golf 8 cluster: 0 and 1 draw no line,
# 2 a grey line, 3 a white (active) line. Each side is independent.
LDW_LINE_NONE = 1
LDW_LINE_PASSIVE = 2
LDW_LINE_ACTIVE = 3


def get_lane_line_display(visible, depart, active_style):
  if not (visible or depart):
    return LDW_LINE_NONE
  # a line being crossed is always drawn, highlighted even while openpilot is not steering
  return LDW_LINE_ACTIVE if active_style or depart else LDW_LINE_PASSIVE


def create_lka_hud_control(packer, bus, CP, ldw_stock_values, lat_active, steering_pressed, hud_alert, hud_control, sound_alert):
  active_style = lat_active and not (CP.flags & VolkswagenFlags.CLUSTER_NO_TA_LANES) # travel assist style lanes when op is active
  
  values = {}
  if len(ldw_stock_values):
    values = {s: ldw_stock_values[s] for s in [
      "LDW_SW_Warnung_links",   # Blind spot in warning mode on left side due to lane departure
      "LDW_SW_Warnung_rechts",  # Blind spot in warning mode on right side due to lane departure
      "LDW_Seite_DLCTLC",       # Direction of most likely lane departure (left or right)
      "LDW_DLC",                # Lane departure, distance to line crossing
      "LDW_TLC",                # Lane departure, time to line crossing
    ]}

  values.update({
    "LDW_Gong": sound_alert,
    "LDW_Status_LED_gelb": 1 if lat_active and steering_pressed else 0,
    "LDW_Status_LED_gruen": 1 if lat_active and not steering_pressed else 0,
    "LDW_Lernmodus_links": get_lane_line_display(hud_control.leftLaneVisible, hud_control.leftLaneDepart, active_style),
    "LDW_Lernmodus_rechts": get_lane_line_display(hud_control.rightLaneVisible, hud_control.rightLaneDepart, active_style),
    "LDW_Texte": hud_alert,
  })

  return packer.make_can_msg("LDW_02", bus, values)


def create_acc_buttons_control(packer, bus, gra_stock_values, cancel=False, resume=False, up=False, down=False):
  values = {s: gra_stock_values[s] for s in [
    "GRA_Hauptschalter",           # ACC button, on/off
    "GRA_Typ_Hauptschalter",       # ACC main button type
    "GRA_Codierung",               # ACC button configuration/coding
    "GRA_Tip_Stufe_2",             # unknown related to stalk type
    "GRA_ButtonTypeInfo",          # unknown related to stalk type
  ]}

  values.update({
    "COUNTER": (gra_stock_values["COUNTER"] + 1) % 16,
    "GRA_Abbrechen": cancel,
    "GRA_Tip_Wiederaufnahme": resume or up,
    "GRA_Tip_Setzen": down,
  })

  return packer.make_can_msg("GRA_ACC_01", bus, values)


def create_capacitive_wheel_touch(packer, bus, lat_active, klr_stock_values):
  values = {s: klr_stock_values[s] for s in [
    "COUNTER",
    "KLR_Touchintensitaet_1",
    "KLR_Touchintensitaet_2",
    "KLR_Touchintensitaet_3",
    "KLR_Touchauswertung",
  ]}

  if lat_active:
    values.update({
      "COUNTER": (klr_stock_values["COUNTER"] + 1) % 16,
      "KLR_Touchintensitaet_1": 80,
      "KLR_Touchintensitaet_2": 200,
      "KLR_Touchintensitaet_3": 10,
      "KLR_Touchauswertung": 10,
    })
  return packer.make_can_msg("KLR_01", bus, values)


class MebLongStateMachine:
  HOLD_RELEASE_SPEED = 5 * CV.KPH_TO_MS

  def __init__(self, CP, CCP):
    self.CCP = CCP
    self.RAMP_FRAMES = 10 // CCP.ACC_CONTROL_STEP  # 100 ms

    self.disengage_ramp_counter = 0  # always ramp when disengaging

    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.acc_status_vals = {v: k for k, v in can_define.dv['ACC_18']['ACC_Status_ACC'].items()}
    self.acc_hold_type_vals = {v: k for k, v in can_define.dv['ACC_18']['ACC_Anforderung_HMS'].items()}

    self.prev_acc_hold_type = self.acc_hold_type_vals['KEINE_ANFORDERUNG']  # no request
    self.acc_status = self.acc_status_vals['ACC_OFF_HAUPTSCHALTER_AUS']  # last acc status, read by HUD msg

  def _get_acc_status(self, CS, CC) -> int:
    # stateless
    # NOTE: stock TSK and camera goes to 5 on disengage independently which we don't model, but hasn't been shown to fault without it
    if CS.out.accFaulted:
      return self.acc_status_vals['REVERSIBLER_FEHLER_IM_ACC_SYSTEM']
    elif CC.enabled:
      return self.acc_status_vals['ACC_OVERRIDE' if CC.cruiseControl.override else 'ACC_AKTIV_REGELT']
    elif CS.out.cruiseState.available:
      return self.acc_status_vals['ACC_STANDBY']
    else:
      return self.acc_status_vals['ACC_OFF_HAUPTSCHALTER_AUS']  # disabled

  def _get_hold_type(self, CS, CC) -> int:
    # warning: car is reacting to hold mechanic even with long control off
    # HALTEN -> KEINE_ANFORDERUNG causes the car to fault into park, so both branches below put a ramp in
    # between: disengaging always ramps, and while engaged a release ramps until 5 kph
    # NOTE: ANFAHREN faults TSK if the hold manager isn't holding
    # TODO: camera can send 7 on disengage at a stop which we don't fully understand yet
    stopping = CC.actuators.longControlState == LongCtrlState.stopping
    # HMS_Status leaves holding as soon as we send anfahren, so keep driving off until we leave standstill
    driving_off = self.prev_acc_hold_type == self.acc_hold_type_vals['ANFAHREN'] and CS.esp_standstill
    starting = CC.actuators.longControlState == LongCtrlState.pid and (CS.esp_hold_confirmation or driving_off)
    long_active = CC.longActive and not CS.out.accFaulted  # catches it one frame earlier, not sure if needed

    if not long_active:
      # Stock goes to RAMP for as long as TSK_Status is 5 usually, 100ms seems fine to mimic that behavior.
      # Stock stays active for gas press, but we go inactive
      if self.disengage_ramp_counter > 0:
        acc_hold_type = self.acc_hold_type_vals['LOESEN_UEBER_RAMPE']  # ramp
        self.disengage_ramp_counter -= 1
      else:
        acc_hold_type = self.acc_hold_type_vals['KEINE_ANFORDERUNG']  # no request

    else:
      was_engaged = self.disengage_ramp_counter == self.RAMP_FRAMES
      self.disengage_ramp_counter = self.RAMP_FRAMES  # prep ramp if we disengage

      if stopping:
        acc_hold_type = self.acc_hold_type_vals['HALTEN']  # stopping/stopped, allowed at any time
      elif starting:
        acc_hold_type = self.acc_hold_type_vals['ANFAHREN']  # resume after reaching full stop
      else:
        # After aborting a stop or finishing starting, we need to send RAMP until we hit 5 kph or go long inactive,
        # only if we didn't just re-engage
        releasing = was_engaged and self.prev_acc_hold_type in (self.acc_hold_type_vals['HALTEN'],
                                                                self.acc_hold_type_vals['ANFAHREN'],
                                                                self.acc_hold_type_vals['LOESEN_UEBER_RAMPE'])

        if releasing and CS.out.vEgo < self.HOLD_RELEASE_SPEED:
          acc_hold_type = self.acc_hold_type_vals['LOESEN_UEBER_RAMPE']  # ramp
        else:
          acc_hold_type = self.acc_hold_type_vals['KEINE_ANFORDERUNG']  # no request

    return acc_hold_type

  def update(self, CS, CC, accel) -> tuple[float, int, int, bool, bool]:
    acc_status = self._get_acc_status(CS, CC)
    acc_hold_type = self._get_hold_type(CS, CC)

    # transition to inactive accel and jerks as soon as we enter ESP standstill
    requesting_hold = acc_hold_type == self.acc_hold_type_vals['HALTEN']
    held = requesting_hold and CS.esp_hold_confirmation
    if not CC.enabled or held:
      accel = self.CCP.ACCEL_INACTIVE

    # hold requested but the car hasn't reached standstill yet
    braking_to_stop = requesting_hold and not CS.esp_hold_confirmation

    # driving off from a hold
    leaving_standstill = acc_hold_type == self.acc_hold_type_vals['ANFAHREN']

    self.prev_acc_hold_type = acc_hold_type
    self.acc_status = acc_status
    return accel, acc_status, acc_hold_type, braking_to_stop, leaving_standstill


class SunnypilotMebLongStateMachine(MebLongStateMachine):
  """Fork policy layered around the upstream MEB transition state machine."""

  # MQB Evo pull-away with nothing to follow. The model's launch can ramp from ~0.05 m/s^2, and after the ESP drops its
  # hold the wheels may stay still for over a second. The radar's own ACC, which stays engaged alongside openpilot and
  # keeps asking to hold with no lead to go after, shut down 1.08 s after the release on 2026-11-09 (ACC_Status_ACC
  # 3 -> 5, then 7 until ignition off), with its red cluster warning. With a lead in front the radar asks to pull away
  # as well (ACC_Anfahren), so close-lead launches are left exactly as planned.
  # 0.85 is infiniteCable2's b4b32c3e STARTING_ACCEL, "minimum acceleration needed for a reliable brake release".
  LAUNCH_ACCEL_FLOOR = 0.85  # m/s^2
  LAUNCH_ACCEL_MIN_LEAD_DISTANCE = 10.0  # m, closer leads keep the planned accel
  LAUNCH_ACCEL_MAX_SPEED = 0.3  # m/s, the wheels are turning by then

  def __init__(self, CP, CCP):
    super().__init__(CP, CCP)
    self.CP = CP
    self.mqb_evo = bool(CP.flags & VolkswagenFlags.MQB_EVO)  # tested every frame, see VolkswagenFlagBits
    self.acc_enabled = False
    self.hold_for_engine_start = False
    self.start_stop_info = 0

  def reset(self):
    self.disengage_ramp_counter = 0
    self.prev_acc_hold_type = self.acc_hold_type_vals['KEINE_ANFORDERUNG']
    self.acc_status = self.acc_status_vals['ACC_OFF_HAUPTSCHALTER_AUS']
    self.acc_enabled = False
    self.hold_for_engine_start = False
    self.start_stop_info = 0

  def _get_hold_type(self, CS, CC) -> int:
    # Overriding at a stop with the engine auto stopped would ramp the hold away before the engine is
    # ready, letting the car roll. Stay in HALTEN until it is running again.
    if self.hold_for_engine_start:
      self.disengage_ramp_counter = self.RAMP_FRAMES  # keep the ramp primed, HALTEN -> KEINE_ANFORDERUNG faults into park
      return self.acc_hold_type_vals['HALTEN']
    return super()._get_hold_type(CS, CC)

  def _launch_accel_floor_active(self, CS, lead_distance, leaving_standstill) -> bool:
    # lead_distance: 0 means no lead (see get_lead_distance), None means the caller has no lead information
    no_close_lead = lead_distance is not None and (lead_distance == 0 or lead_distance >= self.LAUNCH_ACCEL_MIN_LEAD_DISTANCE)
    return self.mqb_evo and no_close_lead and leaving_standstill and CS.out.vEgo < self.LAUNCH_ACCEL_MAX_SPEED and \
           not CS.out.gasPressed and not CS.out.brakePressed

  def update(self, CS, CC, accel, lead_distance=None) -> tuple[float, int, int, bool, bool, bool]:
    # Keep the upstream state machine unchanged except while stock AEB is active.
    self.acc_enabled = CC.enabled and not CS.out.stockAeb
    effective_cc = CC if not CS.out.stockAeb else SimpleNamespace(
      enabled=False, longActive=False, cruiseControl=CC.cruiseControl, actuators=CC.actuators,
    )

    # MQB Evo only: the engine can auto stop while held, and it has to be running before the car moves.
    # CS.esp_hold_confirmation is gated on physical standstill in carstate, so this cannot fire mid crawl.
    driver_override = self.acc_enabled and CS.out.gasPressed and not CS.out.brakePressed
    self.hold_for_engine_start = self.mqb_evo and driver_override and \
                                 CS.esp_hold_confirmation and not CS.engine_on

    accel, acc_status, acc_hold_type, braking_to_stop, leaving_standstill = super().update(
      CS, effective_cc, accel,
    )
    held = acc_hold_type == self.acc_hold_type_vals['HALTEN'] and CS.esp_hold_confirmation

    if self._launch_accel_floor_active(CS, lead_distance, leaving_standstill):
      accel = max(accel, self.LAUNCH_ACCEL_FLOOR)

    # ACC_18.ACC_StartStopp_Info: 2 = engine start mandatory, 1 = auto stop prohibited, 0 = auto stop
    # allowed. Upstream sends the bare acc_enabled bool, so it can never reach 2 and openpilot cannot
    # ask for a restart once the engine has auto stopped, leaving the car unable to pull away. held is
    # gated on physical standstill via carstate, so an auto stop is only permitted once stopped.
    # Engines are MQB Evo only, MEB is electric and keeps the stock bool.
    if not self.mqb_evo:
      self.start_stop_info = int(self.acc_enabled)
    elif not self.acc_enabled:
      self.start_stop_info = 0
    elif leaving_standstill or self.hold_for_engine_start:
      self.start_stop_info = 2
    elif held:
      self.start_stop_info = 0
    else:
      self.start_stop_info = 1

    return accel, acc_status, acc_hold_type, braking_to_stop, leaving_standstill, held


# MQB Evo: the stopping distance sent with ACC_Anhalten, as far as the car rolls at MQB_EVO_STOP_DECEL from its speed. The ESP
# stops the car over the distance it is given: a fixed 0.5 m handed over at 0.9 km/h (0.25 m/s, 0.1 m left at the planner's
# -0.3 m/s^2) made it let go of the brake and roll the rest on idle creep, a +0.45 m/s^2 push at 1 km/h behind a stopped lead
# (2026-12-15 route 2e5). 0 brakes hard on MQB Evo, so never below MQB_EVO_STOP_DISTANCE_MIN; never above the stock radar's
# 1.06 m.
MQB_EVO_STOP_DECEL = 0.3  # m/s^2
MQB_EVO_STOP_DISTANCE_MIN = 0.1  # m
MQB_EVO_STOP_DISTANCE_MAX = 1.06  # m


def mqb_evo_stop_distance(speed_kph: float) -> float:
  v = max(speed_kph, 0.) * CV.KPH_TO_MS
  return min(max(v ** 2 / (2 * MQB_EVO_STOP_DECEL), MQB_EVO_STOP_DISTANCE_MIN), MQB_EVO_STOP_DISTANCE_MAX)


def create_acc_accel_control(packer, bus, CP, acc_type, acc_enabled, upper_jerk, lower_jerk, upper_control_limit, lower_control_limit,
                             accel, acc_control, acc_hold_type, braking_to_stop, leaving_standstill, held, speed,
                             travel_assist_available, start_stop_info=None, travel_assist_notify=(False, False),
                             acc_stock_values=None):
  # active longitudinal control disables one pedal driving (regen mode) while using overriding mechnism
  # error mitigation when stopping or stopped: (newer gen cars can be very sensitive)
  # - send 0 m stopping distance for cars in kind of parameterized stopping mode (stopping accel -0.2 seen for those cars)
  # -> this mode is seen for different cars with same firmware radars so could be a coded operational mode
  # - jerk and control limits values set to 0 when fully stopped
  # - set accel to 0 / no stop accel for full stop (seems to be compatible with old (non 0 stop accel) and new gen, because HMS state holds the car anyways)
  # - action bits are emitted only from the state machine's effective hold state
  # "ACC_StartStopp_Info": 2 = engine start mandatory (start request), 1 = auto stop prohibited, 0 = auto stop allowed.
  commands = []

  # ACC_Anhalteweg: when stopping: MEB: values <> 0 the car can execute a hard brake probably if target is too close, MQBEvo: value 0 results in hard brake
  terminal_rollout = mqb_evo_stop_distance(speed) if CP.flags & VolkswagenFlags.MQB_EVO else 0

  full_stop_no_start = held and not leaving_standstill

  values = {
    "ACC_Typ":                    acc_type,
    "ACC_Status_ACC":             acc_control,
    "ACC_StartStopp_Info":        (2 if (acc_enabled and leaving_standstill and (CP.flags & VolkswagenFlags.MQB_EVO)) else (1 if acc_enabled else 0))
                                  if start_stop_info is None else start_stop_info,
    "ACC_Sollbeschleunigung_02":  accel,
    "ACC_zul_Regelabw_unten":     lower_control_limit if acc_control in (ACC_CTRL_ACTIVE, ACC_CTRL_OVERRIDE) and not full_stop_no_start else 0,
    "ACC_zul_Regelabw_oben":      upper_control_limit if acc_control in (ACC_CTRL_ACTIVE, ACC_CTRL_OVERRIDE) and not full_stop_no_start else 0,
    "ACC_neg_Sollbeschl_Grad_02": lower_jerk if acc_control in (ACC_CTRL_ACTIVE, ACC_CTRL_OVERRIDE) and not full_stop_no_start else 0,
    "ACC_pos_Sollbeschl_Grad_02": upper_jerk if acc_control in (ACC_CTRL_ACTIVE, ACC_CTRL_OVERRIDE) and not full_stop_no_start else 0,
    "ACC_Anfahren":               leaving_standstill,
    "ACC_Anhalten":               braking_to_stop,
    "ACC_Anhalteweg":             terminal_rollout if braking_to_stop else 20.46,
    "ACC_Anforderung_HMS":        acc_hold_type,
    "ACC_AKTIV_regelt":           1 if acc_control == ACC_CTRL_ACTIVE else 0,
    "Speed":                      speed,
    "SET_ME_0XFE":                0xFE,
    "SET_ME_0X1":                 0x1,
    "SET_ME_0X9":                 0x9,
  }

  if CP.flags & VolkswagenFlags.MEB_GEN2:
    values.update({
      "SET_ME_0x2FE": 0x2FE, # unclear if neccessary
    })

  # Like stock, restart an auto stopped engine when the radar asks for it as the lead pulls away, engaged or not
  if acc_stock_values and acc_stock_values["ACC_StartStopp_Info"] == 2:
    values["ACC_StartStopp_Info"] = 2

  commands.append(packer.make_can_msg("ACC_18", bus, values))

  if travel_assist_available:
    # satisfy car to prevent errors when pressing Travel Assist Button
    # travel_assist_notify: the stock camera's key press flag and enable request after a Travel Assist press, which
    # (inferred from stock drives) make the cluster show "Travel Assist on"
    pressed, enable_request = travel_assist_notify
    values_ta = {
       "Travel_Assist_Press_Ack":   int(pressed),
       "Travel_Assist_Status":    4 if acc_enabled else 2,
       "Travel_Assist_Request":   4 if enable_request else 0,
       "Travel_Assist_Available": 1,
    }

    commands.append(packer.make_can_msg("TA_01", bus, values_ta))

  return commands


# ACC_Events curve icons, verified on a Golf 8 cluster: 6 = S-bend, 7 = right curve, 8 = left curve
ACC_EVENT_CURVE_S_BEND = 6
ACC_EVENT_CURVE_BY_DIRECTION = {-1: 8, 1: 7, 2: ACC_EVENT_CURVE_S_BEND}  # hudCurveDirection -> event
ACC_EVENTS_CURVE = (6, 7, 8)  # all three show ACC_Event_Wunschgeschw as the curve speed
# road prompts openpilot can source itself, verified on a Golf 8 cluster: 9 crossing, 10 roundabout, 12 traffic jam, 14 downhill,
# 15 uphill ahead; 4 speed limit ahead (a speed camera, with its limit in ACC_Tempolimit) as for map limits while engaged
ACC_EVENT_SPEED_LIMIT_AHEAD = 4
ACC_EVENTS_ROAD = (ACC_EVENT_SPEED_LIMIT_AHEAD, 9, 10, 12, 14, 15)
SIDE_LEAD_DEDUP_DISTANCE = 5.  # m


def get_acc_hud_event(acc_hud_control, esp_hold, speed_limit_predicative, speed_limit_predicative_type, speed_limit,
                      curve_speed=False, speed_limit_ahead=False, curve_direction=0, road_event=0, road_event_always=False,
                      speed_limit_offer=0):
  """speed_limit_offer: Speed Limit Assist asks to set a limit, 5 one in force, 4 one ahead, 0 none."""
  acc_event = 0
  hud_on = acc_hud_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE)
  # road prompts set to always show: in ACC standby and with the main switch off too, never with an ACC fault
  road_on = hud_on or (road_event_always and acc_hud_control in (ACC_HUD_ENABLED, ACC_HUD_DISABLED))

  if esp_hold and acc_hud_control == ACC_HUD_ACTIVE:
    acc_event = 3 # acc ready message at standstill
  elif hud_on and curve_speed:
    # acc limited by curve (openpilot vision curve control), icon follows the direction of the turn
    acc_event = ACC_EVENT_CURVE_BY_DIRECTION.get(curve_direction, ACC_EVENT_CURVE_S_BEND)
  elif hud_on and speed_limit_predicative:
    if speed_limit_predicative_type == PSD_TYPE_CURV_SPEED:
      acc_event = 6 # acc limited by curve (predicative, car map data)
    else:
      acc_event = 4 # acc limited by speed limit by nav (predicative, car map data)
  elif hud_on and speed_limit_offer in (4, 5):
    acc_event = speed_limit_offer # Speed Limit Assist asks to set this limit: shown with its number for as long as it asks
  elif hud_on and speed_limit_ahead:
    acc_event = 4 # upcoming speed limit from openpilot map data
  elif hud_on and speed_limit:
    acc_event = 5 # acc limited by speed limit (camera or map, recently detected)
  elif road_on and road_event in ACC_EVENTS_ROAD:
    acc_event = road_event # road ahead (roadeventd: model slope, offline map, Baidu traffic), display only

  return acc_event
  

def get_desired_gap(distance_bars, desired_gap, current_gap_signal):
  # mapping desired gap to correct signal of corresponding distance bar
  gap = 0
  
  if distance_bars == current_gap_signal:
    gap = desired_gap 

  return gap


# ACC_19 "Heartbeat" as sent by the stock MQBevo radar: a fixed 8 message pattern of two values (never 0)
ACC_HUD_HEARTBEAT_PATTERN = (420, 261, 261, 420, 261, 420, 420, 261)


# The radar's info texts in ACC_19 byte 28, shown with display prio 1 for about 2 s, e.g. 0x14 "ACC not started" for
# SET, RES or Travel Assist while ACC is off, 0x05 cannot engage at a stop, 0x0f cannot engage while braking. Its ACC
# fault text 0x02 is left out: openpilot keeps regulating after a radar fault.
RADAR_HUD_INFO_FAULT = 0x02


def get_radar_hud_info(acc_control, radar_hud) -> int:
  # The radar computes them behind openpilot too; pass them on while openpilot is not engaged either
  if radar_hud is None or acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE):
    return 0
  info = int(radar_hud.get("ACC_Texte_Info", 0))
  return 0 if info == RADAR_HUD_INFO_FAULT else info


def get_acc_hud_display_prio(acc_control, fcw_alert, engage_prio=False, info_text=0):
  # stock MQBevo radar: 0 = highest (warning), 1 = override, an info text and the first 3 s after engaging,
  # 2 = active, 3 = off or standby (no prio)
  if fcw_alert and acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE):
    return 0
  if acc_control == ACC_HUD_ACTIVE and not engage_prio:
    return 2
  if acc_control in (ACC_HUD_ENABLED, ACC_HUD_DISABLED) and not info_text:
    return 3
  return 1


# The radar's driver warnings in its own ACC_19. openpilot replaces that message on the gateway harness, so its HUD passes
# them on: either side raises a warning on the cluster, and while the radar warns its warning signals replace openpilot's,
# as that is what the cluster shows on a stock car. 2026-10-25 FCW (route 0000021a seg 11): optical 1, acoustic 3,
# red ego car, text 4 and both object fields 2, 0.1 s before openpilot's own warning (text 11).
RADAR_HUD_WARNING_TEXTS = (4, 30, 41, 42, 43)  # ACC_Texte_Zusatzanz_02: ABSTAND, ACHTUNG, AW_Warnung_1-3
RADAR_HUD_WARNING_SIGNALS = ("ACC_Optischer_Fahrerhinweis", "ACC_Akustischer_Fahrerhinweis", "ACC_Warnhinweis", "ACC_EGO_Fahrzeug",
                             "ACC_Texte_Zusatzanz_02", "ACC_Texte_Primaeranz_02", "ACC_Display_Prio", "ACC_rel_Objekt_Zusatzanz",
                             "ACC_Relevantes_Objekt_02")


def radar_hud_warning(radar_hud) -> bool:
  # Its override text (3), ACC off text (1) and the chime it gives when it sees ACC switch off (acoustic 1) are not warnings
  return bool(radar_hud["ACC_Optischer_Fahrerhinweis"] or radar_hud["ACC_Warnhinweis"] or radar_hud["ACC_EGO_Fahrzeug"] == 2 or
              radar_hud["ACC_Display_Prio"] == 0 or radar_hud["ACC_rel_Objekt_Zusatzanz"] == 2 or
              radar_hud["ACC_Relevantes_Objekt_02"] == 2 or radar_hud["ACC_Texte_Zusatzanz_02"] in RADAR_HUD_WARNING_TEXTS)


def merge_radar_hud_warning(values, radar_hud):
  if radar_hud is not None and radar_hud_warning(radar_hud):
    values.update({sig: int(radar_hud[sig]) for sig in RADAR_HUD_WARNING_SIGNALS})


def create_acc_hud_control(packer, bus, acc_control, set_speed, lead_visible, distance_bars, show_distance_bars, esp_hold, distance, desired_gap, fcw_alert, acc_event, speed_limit,
                           mqb_evo=False, hud_counter=0, neighbour_lead_distance=(0., 0.), radar_hud=None, engage_prio=False):
  # Side lane cars are drawn like the lead car, in every ACC state. A side car at the lead's distance
  # is the lead itself cutting in before the radar re-assigns its lane: draw it only once.
  lead_left, lead_right = (d if not (lead_visible and abs(d - distance) < SIDE_LEAD_DEDUP_DISTANCE) else 0.
                           for d in neighbour_lead_distance)
  lead_type, left_type, right_type = vision_car_types.get()

  acc_19_sigs = packer.dbc.name_to_msg["ACC_19"].sigs
  info_text = get_radar_hud_info(acc_control, radar_hud) if mqb_evo and "ACC_Texte_Info" in acc_19_sigs else 0

  values = {
    "ACC_Status_ACC":                acc_control,
    "ACC_Tempolimit":                map_speed_to_acc_tempolimit(speed_limit) if acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) or
                                     acc_event == ACC_EVENT_SPEED_LIMIT_AHEAD else 0, # display speed limits (message type defined by ACC_Events)
    "ACC_Wunschgeschw_02":           set_speed if set_speed < 250 else 327.36,
    "ACC_Gesetzte_Zeitluecke":       distance_bars, # 5 distance bars available (3 are used by OP)
    "ACC_Display_Prio":              get_acc_hud_display_prio(acc_control, fcw_alert, engage_prio, info_text) if mqb_evo else (0 if fcw_alert and acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else 1), # probably keeping warning in front
    "ACC_Optischer_Fahrerhinweis":   1 if fcw_alert and acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else 0, # enables optical warning
    "ACC_Akustischer_Fahrerhinweis": 3 if fcw_alert and acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else 0, # enables sound warning
    "ACC_Texte_Zusatzanz_02":        11 if fcw_alert and acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else 0, # type of warning: Break!
    "ACC_Abstandsindex_02":          0 if mqb_evo else 569, # MQBevo stock radar sends 0; seems to be default for MEB but is not static in every case
    "ACC_EGO_Fahrzeug":              2 if fcw_alert and acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else (1 if acc_control == ACC_HUD_ACTIVE else 0), # red car warn symbol for fcw
    "Lead_Type_Detected":            1 if lead_visible else 0, # object should be displayed
    "Lead_Type":                     lead_type if lead_visible else 0, # car unless yolo_leadd says otherwise
    "Lead_Distance":                 distance if lead_visible else 0, # hud distance of object
    "ACC_Enabled":                   1 if acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else 0,
    "ACC_Standby_Override":          1 if acc_control != ACC_HUD_ACTIVE else 0,
    "Street_Color":                  1 if acc_control in (ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else 0, # light grey (1) or dark (0) street
    "Lead_Brightness":               3 if acc_control == ACC_HUD_ACTIVE else 0, # object shows in colour
    "ACC_Events":                    acc_event, # e.g. pACC Events
    "ACC_Event_Wunschgeschw":        speed_limit * CV.MS_TO_KPH if acc_event in ACC_EVENTS_CURVE else 327.36, # curve event speed only; 327.36 (raw 1023) = None, same as stock radar. any other value makes the cluster assume pACC is present
    "Zeitluecke_1":                  get_desired_gap(distance_bars, desired_gap, 1), # desired distance to lead object for distance bar 1
    "Zeitluecke_2":                  get_desired_gap(distance_bars, desired_gap, 2), # desired distance to lead object for distance bar 2
    "Zeitluecke_3":                  get_desired_gap(distance_bars, desired_gap, 3), # desired distance to lead object for distance bar 3
    "Zeitluecke_4":                  get_desired_gap(distance_bars, desired_gap, 4), # desired distance to lead object for distance bar 4
    "Zeitluecke_5":                  get_desired_gap(distance_bars, desired_gap, 5), # desired distance to lead object for distance bar 5
    "Zeitluecke_Farbe":              0 if mqb_evo else (1 if acc_control in (ACC_HUD_ENABLED, ACC_HUD_ACTIVE, ACC_HUD_OVERRIDE) else 0), # yellow (1) or white (0) time gap, MQBevo stock radar always sends 0
    "ACC_Anzeige_Zeitluecke":        show_distance_bars if acc_control != ACC_HUD_DISABLED else 0, # show distance bar selection
    "SET_ME_0X1":                    0x1,    # unknown
    "Heartbeat":                     ACC_HUD_HEARTBEAT_PATTERN[hud_counter % len(ACC_HUD_HEARTBEAT_PATTERN)] if mqb_evo else 0, # stock radar never sends 0 here
    "SET_ME_0X6A":                   0x6A,   # unknown
    "SET_ME_0XFFFF":                 0xFFFF, # unknown
    "SET_ME_0X7FFF":                 0x7FFF, # unknown
  }

  if info_text:
    values["ACC_Texte_Info"] = info_text

  # side cars exist only in DBCs that define them (not the first MEB generation, which would log
  # an unknown signal for every frame)
  if "Lead_Distance_Left" in acc_19_sigs:
    values["Lead_Distance_Right"] = lead_right  # nearest radar object in the right lane, 0 = none
    values["Lead_Distance_Left"] = lead_left    # nearest radar object in the left lane, 0 = none
  if "Lead_Type_Left" in acc_19_sigs:
    values["Lead_Type_Left"] = left_type
    values["Lead_Type_Right"] = right_type

  merge_radar_hud_warning(values, radar_hud)

  return packer.make_can_msg("ACC_19", bus, values)


def create_aeb_control(packer, bus, CP):
  # default inactive values basically present for every plattform (MEB Gen 1/2, MQBevo Gen 1)

  values = {
    "AWV_Unavailable":    0,
    "SET_ME_63":          63,
    "SET_ME_30":          30,
    "Timer_SET_ME_254":   254,
    "Speed_SET_ME_254":   254,
    "Accel_SET_ME_1023":  1023,
    "Timer_2_SET_ME_255": 255,
    "Timer_3_SET_ME_126": 126,
    "SET_ME_15":          15,
    "SET_ME_2":           2,
  }

  if CP.flags & VolkswagenFlags.MQB_EVO:
    values.update({
      "SET_ME_1": 1,
    })
  
  return packer.make_can_msg("AWV_03", bus, values)


def create_aeb_hud(packer, bus, disabled):
  values = {
    "AWV_Enabled":  not disabled, # displays aeb disabled
    "AWV_Init":     1, # displays not initialized white icon
    "SET_ME_1":     1,
    "SET_ME_511":   511,
  }
  
  return packer.make_can_msg("MEB_AWV_01", bus, values)


def create_radar_objects(packer, bus):
  # create empty dummy signal
  values = {}
  return packer.make_can_msg("Strukturen_01", bus, values)
