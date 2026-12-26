"""Offline Korean national speed-camera lookup for sunnypilot liveMapDataSP."""
from __future__ import annotations

import math
import sqlite3
from pathlib import Path
from typing import Any

from openpilot.common.constants import CV

DB_PATH = Path("/data/sunnypilot-collector/kr_speedcams.sqlite3")
MAX_LOOKAHEAD_M = 600.0
MIN_LOOKAHEAD_M = 15.0
MAX_BEARING_DIFF_DEG = 28.0
MAX_LATERAL_M = 25.0
EARTH_R_M = 6371000.0


def _haversine_bearing(lat1: float, lon1: float, lat2: float, lon2: float) -> tuple[float, float]:
  p1 = math.radians(lat1)
  p2 = math.radians(lat2)
  dp = math.radians(lat2 - lat1)
  dl = math.radians(lon2 - lon1)

  a = math.sin(dp * 0.5) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl * 0.5) ** 2
  dist_m = 2.0 * EARTH_R_M * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))

  y = math.sin(dl) * math.cos(p2)
  x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
  brg = (math.degrees(math.atan2(y, x)) + 360.0) % 360.0
  return dist_m, brg


def _signed_angle_diff(target_deg: float, ego_deg: float) -> float:
  return (target_deg - ego_deg + 540.0) % 360.0 - 180.0


class KrSpeedCamLookup:
  def __init__(self, db_path: Path = DB_PATH) -> None:
    self._db_path = db_path
    self._conn: sqlite3.Connection | None = None

  def _get_conn(self) -> sqlite3.Connection | None:
    if self._conn is not None:
      return self._conn
    if not self._db_path.exists():
      return None
    try:
      self._conn = sqlite3.connect(f"file:{self._db_path}?mode=ro", uri=True, check_same_thread=False)
      return self._conn
    except Exception:
      self._conn = None
      return None

  def lookup(self, lat: float, lon: float, bearing_deg: float) -> dict[str, Any] | None:
    conn = self._get_conn()
    if conn is None:
      return None
    if not (32.0 <= lat <= 39.5 and 124.0 <= lon <= 132.0):
      return None

    dlat = MAX_LOOKAHEAD_M / 111320.0
    dlon = MAX_LOOKAHEAD_M / (111320.0 * max(0.2, math.cos(math.radians(lat))))

    try:
      rows = conn.execute(
        "SELECT lat, lon, limit_kph, cam_type, road_name FROM cams WHERE lat BETWEEN ? AND ? AND lon BETWEEN ? AND ?",
        (lat - dlat, lat + dlat, lon - dlon, lon + dlon),
      ).fetchall()
    except Exception:
      return None

    best: dict[str, Any] | None = None
    best_score = 1e9

    for clat, clon, limit_kph, cam_type, road_name in rows:
      dist_m, cam_brg = _haversine_bearing(lat, lon, clat, clon)
      if dist_m < MIN_LOOKAHEAD_M or dist_m > MAX_LOOKAHEAD_M:
        continue
      ang = _signed_angle_diff(cam_brg, bearing_deg)
      if abs(ang) > MAX_BEARING_DIFF_DEG:
        continue
      lateral_m = abs(dist_m * math.sin(math.radians(ang)))
      if lateral_m > MAX_LATERAL_M:
        continue

      # Prefer cameras on the right/ego side in Korea (RHT) and closer ahead
      right_penalty = 0.0 if ang >= -4.0 else 8.0
      score = dist_m + lateral_m * 1.5 + right_penalty
      if score < best_score:
        best_score = score
        best = {
          "next_speed_limit_ms": float(limit_kph) * CV.KPH_TO_MS,
          "next_distance_m": round(dist_m, 1),
          "limit_kph": int(limit_kph),
          "cam_type": str(cam_type),
          "road_name": str(road_name or ""),
        }

    return best
