from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.volkswagen.values import CanBus, DBC, VolkswagenFlags

# radar object drel is not end of radar facing side but probably the longitudinal center of object
# dbc drel offset of -3.6m is measured for a point mass type object (person)
# drel uncertainty statically subtracts something in beetwen the first half to end of a typical car length
DREL_FRONT_EDGE_MARGIN = 1.5 # in m

RADAR_ADDR = 0x24F
NO_OBJECT_ID = 0
DISTANCE_STATUS_VALID = 0
LANE_TYPES = {
  "Same_Lane": structs.RadarData.RadarPoint.LaneAssignment.same,
  "Left_Lane": structs.RadarData.RadarPoint.LaneAssignment.left,
  "Right_Lane": structs.RadarData.RadarPoint.LaneAssignment.right,
}
SIGNAL_SETS = tuple(
  (
    lane,
    f"{prefix}_ObjectID",
    f"{prefix}_Long_Distance",
    f"{prefix}_Lat_Distance",
    f"{prefix}_Rel_Velo",
  )
  for lane in LANE_TYPES
  for idx in (1, 2)
  for prefix in (f"{lane}_0{idx}",)
)


def get_radar_can_parser(CP):
  if not (CP.flags & (VolkswagenFlags.MEB | VolkswagenFlags.MQB_EVO)):
    return None

  if CP.flags & VolkswagenFlags.DISABLE_RADAR:
    return None

  if CP.flags & VolkswagenFlags.MQB_EVO_GEN2: # generation specific
    return None

  messages = [("Strukturen_01", 25)]
  # On the gateway harness, the radar and camera are on the same side of the relay.
  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, CanBus(CP).ext)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)

    if not CP.radarUnavailable:
      self.rcp = get_radar_can_parser(CP)
    self.trigger_msg = RADAR_ADDR

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()

    if not rcp.can_valid:
      ret.errors.canError = True
      return ret

    get = rcp.vl["Strukturen_01"].__getitem__

    # Report unavailability on the first invalid frame. Do not use its tracks.
    if get("Distance_Status") != DISTANCE_STATUS_VALID:
      self.pts.clear()
      ret.errors.radarUnavailableTemporary = True
      return ret

    active_objects: dict[int, tuple[float, float, float, str]] = {}
    for lane, obj_id_sig, long_sig, lat_sig, vel_sig in SIGNAL_SETS:
      obj_id = get(obj_id_sig)
      if obj_id == NO_OBJECT_ID:
        continue

      if obj_id in active_objects:
        ret.errors.canError = True
        return ret

      active_objects[obj_id] = (
        get(long_sig),  # dRel
        get(lat_sig),   # yRel
        get(vel_sig),   # vRel
        lane,
      )

    for obj_id, (d_rel, y_rel, v_rel, lane) in active_objects.items():
      if obj_id not in self.pts:
        pt = structs.RadarData.RadarPoint()
        pt.trackId = self.track_id
        self.track_id += 1
        self.pts[obj_id] = pt
      else:
        pt = self.pts[obj_id]

      pt.dRel = d_rel - DREL_FRONT_EDGE_MARGIN
      pt.yRel = y_rel
      pt.vRel = v_rel
      # the radar moves an object between lane slots as it changes lanes, so refresh this every frame
      pt.laneAssignment = LANE_TYPES[lane]

    inactive_ids = self.pts.keys() - active_objects.keys()
    for obj_id in inactive_ids:
      self.pts.pop(obj_id, None)

    ret.points = list(self.pts.values())
    return ret
