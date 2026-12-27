"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from abc import abstractmethod, ABC

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.sunnypilot.mapd.live_map_data.kr_speedcam import KrSpeedCamLookup
from openpilot.sunnypilot.navd.helpers import coordinate_from_param

MAX_SPEED_LIMIT = V_CRUISE_UNSET * CV.KPH_TO_MS


class BaseMapData(ABC):
  def __init__(self):
    self.params = Params()

    self.sm = messaging.SubMaster(['gpsLocationSP', 'carState', 'carControl'])
    self.pm = messaging.PubMaster(['liveMapDataSP'])

    self.localizer_valid = False
    self.last_bearing = None
    self.last_position = coordinate_from_param("LastGPSPositionFused", self.params)
    try:
      self.kr_cam = KrSpeedCamLookup()
    except Exception:
      self.kr_cam = None

  @abstractmethod
  def update_location(self) -> None:
    pass

  @abstractmethod
  def get_current_speed_limit(self) -> float:
    pass

  @abstractmethod
  def get_next_speed_limit_and_distance(self) -> tuple[float, float]:
    pass

  @abstractmethod
  def get_current_road_name(self) -> str:
    pass

  def publish(self) -> None:
    speed_limit = self.get_current_speed_limit()
    next_speed_limit, next_speed_limit_distance = self.get_next_speed_limit_and_distance()
    road_name = self.get_current_road_name()

    gps = self.sm['gpsLocationSP']
    if getattr(self, 'kr_cam', None) is not None:
      try:
        cs = self.sm['carState'] if self.sm.valid.get('carState', False) else None
        cc = self.sm['carControl'] if self.sm.valid.get('carControl', False) else None
        v_kph = float(cs.vEgo) * CV.MS_TO_KPH if cs is not None else (float(gps.speed) * CV.MS_TO_KPH if gps.gpsOK else None)
        osm_lim_kph = float(speed_limit) * CV.MS_TO_KPH if speed_limit > 0 else 0.0
        cam = self.kr_cam.lookup(gps.latitude, gps.longitude, gps.bearingDeg, v_kph=v_kph, osm_limit_kph=osm_lim_kph, osm_road_name=road_name) if gps.gpsOK else None
        if cam is not None and (next_speed_limit <= 0 or cam['next_speed_limit_ms'] < next_speed_limit):
          next_speed_limit = cam['next_speed_limit_ms']
          next_speed_limit_distance = cam['next_distance_m']
          if not road_name and cam.get('road_name'):
            road_name = cam['road_name']
        cruise_on = bool(cc.longActive) if cc is not None else (bool(cs.cruiseState.enabled) if cs is not None else None)
        self.kr_cam.update_overspeed_state(cam, v_kph, cruise_on)
      except Exception:
        pass

    mapd_sp_send = messaging.new_message('liveMapDataSP')
    mapd_sp_send.valid = gps.gpsOK
    live_map_data = mapd_sp_send.liveMapDataSP

    live_map_data.speedLimitValid = bool(MAX_SPEED_LIMIT > speed_limit > 0)
    live_map_data.speedLimit = speed_limit
    live_map_data.speedLimitAheadValid = bool(MAX_SPEED_LIMIT > next_speed_limit > 0)
    live_map_data.speedLimitAhead = next_speed_limit
    live_map_data.speedLimitAheadDistance = next_speed_limit_distance
    live_map_data.roadName = road_name

    self.pm.send('liveMapDataSP', mapd_sp_send)

  def tick(self) -> None:
    self.sm.update(0)
    self.update_location()
    self.publish()
