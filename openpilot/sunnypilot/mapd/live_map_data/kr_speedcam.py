"""Offline Korean national speed-camera lookup with section-enforcement & HA config sync."""
from __future__ import annotations

import json
import math
import os
import re
import sqlite3
import threading
import time
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Any

from openpilot.common.constants import CV

DB_PATH = Path("/data/sunnypilot-collector/kr_speedcams.sqlite3")
COLLECTOR_CFG_PATH = Path("/data/sunnypilot-collector/config.json")
LOCAL_CFG_PATH = Path("/data/sunnypilot-collector/speedcam_config.json")
OVERSPEED_SHM_PATH = Path("/dev/shm/kr_overspeed_active")
TARGET_SHM_PATH = Path("/dev/shm/kr_speedcam_target.json")

MAX_LOOKAHEAD_M = 600.0
MIN_LOOKAHEAD_M = 15.0
PASS_THRESHOLD_M = 50.0
MAX_BEARING_DIFF_DEG = 28.0
MAX_LATERAL_M = 25.0
EARTH_R_M = 6371000.0

DEFAULT_CFG: dict[str, Any] = {
  "enabled": True,
  "fixed_speed": True,
  "signal_speed": True,
  "section_speed": True,
  "school_zone": True,
  "other_cam": True,
  "offset_kph": 0,
  "overspeed_alert": True,
  "overspeed_margin_kph": 5,
  "mute_manual_drive": False,
  "confirm_before_decel": False,
  "show_hud_target": True,
}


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


def _norm_road(name: str) -> str:
  s = re.sub(r"\([^)]*\)", "", str(name or ""))
  return re.sub(r"[\s\-_·]+", "", s).strip().lower()


def _road_match(osm_road: str, cam_road: str) -> bool:
  a = _norm_road(osm_road)
  b = _norm_road(cam_road)
  if not a or not b:
    return True
  if a == b or a in b or b in a:
    return True
  for suf in ("고속국도", "고속도로", "선"):
    if a.endswith(suf) and len(a) > len(suf) + 1:
      a = a[: -len(suf)]
    if b.endswith(suf) and len(b) > len(suf) + 1:
      b = b[: -len(suf)]
  return bool(a and b and (a == b or a in b or b in a))


class KrSpeedCamLookup:
  def __init__(self, db_path: Path = DB_PATH) -> None:
    self._db_path = db_path
    self._conn: sqlite3.Connection | None = None
    self._lock = threading.Lock()
    self._cfg: dict[str, Any] = dict(DEFAULT_CFG)
    self._load_local_cfg()
    self._active_section: dict[str, Any] | None = None
    self._held_cam: dict[str, Any] | None = None
    self._last_pos: tuple[float, float] | None = None
    self._overspeed_active = False
    self._last_shm_ts = 0.0
    self._last_target_shm_ts = 0.0
    self._last_synced_rev = 0
    self._load_local_cfg()

    t = threading.Thread(target=self._cfg_sync_loop, name="kr_speedcam_cfg_sync", daemon=True)
    t.start()

  def _load_local_cfg(self) -> None:
    try:
      if LOCAL_CFG_PATH.exists():
        raw = json.loads(LOCAL_CFG_PATH.read_text(encoding="utf-8"))
        if isinstance(raw, dict):
          with self._lock:
            for k in DEFAULT_CFG:
              if k in raw:
                self._cfg[k] = int(raw[k]) if k in ("offset_kph", "overspeed_margin_kph") else bool(raw[k])
            if "rev" in raw:
              self._last_synced_rev = int(raw["rev"] or 0)
    except Exception:
      pass

  def _cfg_sync_loop(self) -> None:
    while True:
      try:
        if COLLECTOR_CFG_PATH.exists():
          cc = json.loads(COLLECTOR_CFG_PATH.read_text(encoding="utf-8"))
          token = str(cc.get("terminal_token") or cc.get("token") or "")
          endpoints = list(cc.get("endpoints") or [])
          for k in ("wifi_url", "lte_url"):
            if cc.get(k):
              endpoints.append(str(cc[k]))
          if token and endpoints:
            seen_bases: set[str] = set()
            for ep in endpoints:
              parsed = urllib.parse.urlparse(str(ep))
              if not parsed.scheme or not parsed.netloc:
                continue
              url = f"{parsed.scheme}://{parsed.netloc}/api/sunnypilot_arteon/speedcam_config"
              if self._last_synced_rev > 0:
                url = f"{url}?ack_rev={self._last_synced_rev}"
              if url in seen_bases:
                continue
              seen_bases.add(url)
              req = urllib.request.Request(url, headers={"Authorization": f"Bearer {token}"})
              try:
                with urllib.request.urlopen(req, timeout=4.0) as resp:
                  if resp.status == 200:
                    data = json.loads(resp.read().decode("utf-8"))
                    if isinstance(data, dict):
                      with self._lock:
                        for k in DEFAULT_CFG:
                          if k in data:
                            self._cfg[k] = int(data[k]) if k in ("offset_kph", "overspeed_margin_kph") else bool(data[k])
                        out = dict(self._cfg)
                        new_rev = int(data.get("rev") or 0)
                        if new_rev > 0:
                          out["rev"] = new_rev
                      LOCAL_CFG_PATH.write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
                      if new_rev > self._last_synced_rev:
                        self._last_synced_rev = new_rev
                        ack_url = f"{parsed.scheme}://{parsed.netloc}/api/sunnypilot_arteon/speedcam_config?ack_rev={new_rev}"
                        try:
                          urllib.request.urlopen(urllib.request.Request(ack_url, headers={"Authorization": f"Bearer {token}"}), timeout=3.0).read()
                        except Exception:
                          pass
                      break
              except Exception:
                continue
      except Exception:
        pass
      time.sleep(3.0)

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

  @staticmethod
  def _allow_cam(cfg: dict[str, Any], limit_kph: int, cam_type: str, sec_pos: int) -> bool:
    if sec_pos > 0 and not cfg.get("section_speed", True):
      return False
    if limit_kph <= 30 and not cfg.get("school_zone", True):
      return False
    ct = cam_type.strip()
    if ct in ("1", "01"):
      return bool(cfg.get("fixed_speed", True))
    if ct in ("2", "02", "01+02", "1+2"):
      return bool(cfg.get("signal_speed", True))
    if sec_pos > 0:
      return True
    return bool(cfg.get("other_cam", True))

  def update_overspeed_state(self, res: dict[str, Any] | None, v_ego_kph: float | None, cruise_enabled: bool | None) -> None:
    with self._lock:
      cfg = dict(self._cfg)
    active = False
    oa = bool(cfg.get("overspeed_alert", True))
    mm = bool(cfg.get("mute_manual_drive", False))
    mode_ok = (
      (oa and mm and cruise_enabled is True)
      or (oa and not mm)
      or ((not oa) and mm and cruise_enabled is False)
    )
    if res is not None and v_ego_kph is not None and cfg.get("enabled", True) and mode_ok:
      raw_kph = float(res.get("raw_limit_kph") or res.get("limit_kph") or 0)
      margin = float(cfg.get("overspeed_margin_kph", 5))
      active = (raw_kph > 0) and (v_ego_kph > (raw_kph + margin))
    self._overspeed_active = active
    now = time.monotonic()
    try:
      if active:
        if (now - self._last_shm_ts) >= 0.25 or not OVERSPEED_SHM_PATH.exists():
          OVERSPEED_SHM_PATH.write_text("1", encoding="ascii")
          os.utime(OVERSPEED_SHM_PATH, None)
          self._last_shm_ts = now
      else:
        if OVERSPEED_SHM_PATH.exists():
          OVERSPEED_SHM_PATH.unlink(missing_ok=True)
        self._last_shm_ts = 0.0
    except Exception:
      pass
    try:
      target_ms = float(res.get("next_speed_limit_ms") or 0.0) if (res is not None and cfg.get("enabled", True)) else 0.0
      if target_ms > 0.0:
        if (now - self._last_target_shm_ts) >= 0.25 or not TARGET_SHM_PATH.exists():
          sig = f"{res.get('cam_type')}:{res.get('raw_limit_kph')}:{res.get('section_pos')}:{res.get('road_name')}"
          TARGET_SHM_PATH.write_text(
            json.dumps({
              "target_ms": target_ms,
              "limit_kph": int(res.get("limit_kph") or 0),
              "confirm_before_decel": bool(cfg.get("confirm_before_decel", False)),
              "sig": sig,
              "ts": time.time(),
            }),
            encoding="ascii",
          )
          self._last_target_shm_ts = now
      else:
        if TARGET_SHM_PATH.exists():
          TARGET_SHM_PATH.unlink(missing_ok=True)
        self._last_target_shm_ts = 0.0
    except Exception:
      pass

  def lookup(self, lat: float, lon: float, bearing_deg: float, v_kph: float | None = None, osm_limit_kph: float = 0.0, osm_road_name: str = "") -> dict[str, Any] | None:
    with self._lock:
      cfg = dict(self._cfg)
    if not cfg.get("enabled", True):
      self._active_section = None
      self._held_cam = None
      return None

    conn = self._get_conn()
    if conn is None or not (32.0 <= lat <= 39.5 and 124.0 <= lon <= 132.0):
      return None

    now_mono = time.monotonic()

    # Update traveled distance if inside an active section enforcement zone
    step_m = 0.0
    if self._last_pos is not None:
      step_m, _ = _haversine_bearing(self._last_pos[0], self._last_pos[1], lat, lon)
      if step_m > 250.0:
        step_m = 0.0
    self._last_pos = (lat, lon)

    if self._active_section is not None:
      if not cfg.get("section_speed", True):
        self._active_section = None
      else:
        self._active_section["traveled_m"] += step_m
        elapsed_s = now_mono - self._active_section["started_mono"]
        sec_road = str(self._active_section.get("road_name", ""))
        off_hw_road = bool(osm_road_name and (not sec_road or not _road_match(osm_road_name, sec_road)))
        if int(self._active_section["limit_kph"]) >= 90 and 0.0 < osm_limit_kph <= 60.0 and off_hw_road:
          self._active_section["low_osm_m"] = float(self._active_section.get("low_osm_m", 0.0)) + step_m
        else:
          self._active_section["low_osm_m"] = 0.0
        exited_hw = self._active_section["low_osm_m"] >= 150.0 and self._active_section["traveled_m"] > 300.0
        if self._active_section["traveled_m"] > self._active_section["max_m"] or elapsed_s > self._active_section["max_s"] or exited_hw:
          self._active_section = None

    dlat = MAX_LOOKAHEAD_M / 111320.0
    dlon = MAX_LOOKAHEAD_M / (111320.0 * max(0.2, math.cos(math.radians(lat))))

    try:
      rows = conn.execute(
        "SELECT lat, lon, limit_kph, cam_type, section_pos, section_len_km, road_name, COALESCE(route_name, ''), COALESCE(road_kind, '') FROM cams "
        "WHERE lat BETWEEN ? AND ? AND lon BETWEEN ? AND ?",
        (lat - dlat, lat + dlat, lon - dlon, lon + dlon),
      ).fetchall()
    except Exception:
      return None

    offset_kph = int(cfg.get("offset_kph", 0))
    best: dict[str, Any] | None = None
    best_coord: tuple[float, float] | None = None
    best_score = 1e9

    for clat, clon, limit_kph, cam_type, sec_pos, sec_len_km, road_name, route_name, road_kind in rows:
      cam_road = str(route_name or road_name or "")
      dist_m, cam_brg = _haversine_bearing(lat, lon, clat, clon)
      ang = _signed_angle_diff(cam_brg, bearing_deg)
      lateral_m = abs(dist_m * math.sin(math.radians(ang)))

      allowed = self._allow_cam(cfg, int(limit_kph), str(cam_type), int(sec_pos))
      if osm_road_name and cam_road and not _road_match(osm_road_name, cam_road):
        high_speed = osm_limit_kph >= 80.0 or (v_kph is not None and v_kph >= 70.0) or str(road_kind) == "고속국도"
        grade_sep = any(k in osm_road_name for k in ("고가", "지하차도", "터널"))
        if high_speed or grade_sep or int(limit_kph) <= 30 or lateral_m > 12.0 or str(cam_type).strip() in ("1", "01"):
          allowed = False

      # Check section start/end gate pass within PASS_THRESHOLD_M
      if allowed and dist_m <= PASS_THRESHOLD_M and abs(ang) <= 60.0 and lateral_m <= MAX_LATERAL_M:
        if sec_pos == 1 and cfg.get("section_speed", True):
          if self._active_section is None or self._active_section["traveled_m"] >= 150.0:
            raw_len = float(sec_len_km or 0.0)
            if raw_len > 100.0:
              raw_len = raw_len / 1000.0  # handle meter-entered CSV rows (e.g. 18637 -> 18.637 km)
            len_km = min(30.0, raw_len) if raw_len > 0.0 else 2.0
            max_m = max(800.0, len_km * 1150.0)
            min_exit_m = max(400.0, min(5000.0, len_km * 500.0))
            max_s = max(180.0, max_m / 6.0)
            self._active_section = {
              "limit_kph": int(limit_kph),
              "max_m": max_m,
              "min_exit_m": min_exit_m,
              "max_s": max_s,
              "started_mono": now_mono,
              "traveled_m": 0.0,
              "low_osm_m": 0.0,
              "road_name": str(road_name or ""),
            }
        elif sec_pos == 2 and self._active_section is not None and self._active_section["traveled_m"] >= self._active_section.get("min_exit_m", 400.0):
          self._active_section = None

      if dist_m < MIN_LOOKAHEAD_M or dist_m > MAX_LOOKAHEAD_M:
        continue
      max_ang = 32.0 if dist_m > 120.0 else MAX_BEARING_DIFF_DEG
      city_mode = (v_kph is not None and v_kph < 70.0) and osm_limit_kph < 80.0
      max_lat = max(14.0, min(18.0, dist_m * 0.10)) if city_mode else max(20.0, min(32.0, dist_m * 0.12))
      if abs(ang) > max_ang or lateral_m > max_lat:
        continue
      if (osm_limit_kph >= 90.0 or (v_kph is not None and v_kph >= 85.0)) and int(limit_kph) <= 60:
        continue
      if v_kph is not None and (v_kph - int(limit_kph)) >= 40.0 and lateral_m > 18.0:
        continue
      if not allowed:
        continue

      right_penalty = 0.0 if ang >= -4.0 else 8.0
      score = dist_m + lateral_m * 1.5 + right_penalty
      if score < best_score:
        best_score = score
        eff_kph = max(20, int(limit_kph) + offset_kph)
        best_coord = (float(clat), float(clon))
        best = {
          "next_speed_limit_ms": float(eff_kph) * CV.KPH_TO_MS,
          "next_distance_m": round(dist_m, 1),
          "limit_kph": eff_kph,
          "raw_limit_kph": int(limit_kph),
          "cam_type": str(cam_type),
          "section_pos": int(sec_pos),
          "road_name": str(road_name or ""),
        }

    # Short hysteresis hold (<= 2.0s) & keep active inside <15m until actually passed (|ang| > 95 deg)
    if best is not None and best_coord is not None:
      self._held_cam = {
        "cam": dict(best),
        "lat": best_coord[0],
        "lon": best_coord[1],
        "seen_mono": now_mono,
      }
    elif self._held_cam is not None:
      hc = self._held_cam
      d_now, brg_now = _haversine_bearing(lat, lon, hc["lat"], hc["lon"])
      ang_now = _signed_angle_diff(brg_now, bearing_deg)
      if (now_mono - hc["seen_mono"]) <= 2.0 and d_now <= (MAX_LOOKAHEAD_M + 20.0) and abs(ang_now) <= 95.0:
        best = dict(hc["cam"])
        best["next_distance_m"] = round(d_now, 1)
      else:
        self._held_cam = None

    # If inside an active section-enforcement zone, maintain section speed limit
    if self._active_section is not None:
      raw_sec_kph = int(self._active_section["limit_kph"])
      sec_kph = max(20, raw_sec_kph + offset_kph)
      sec_ms = float(sec_kph) * CV.KPH_TO_MS
      if best is not None and best["next_speed_limit_ms"] < sec_ms:
        return best
      end_dist = best["next_distance_m"] if (best is not None and best.get("section_pos") == 2) else 200.0
      return {
        "next_speed_limit_ms": sec_ms,
        "next_distance_m": end_dist,
        "limit_kph": sec_kph,
        "raw_limit_kph": raw_sec_kph,
        "cam_type": "section",
        "section_pos": 1,
        "road_name": self._active_section.get("road_name", ""),
      }

    return best
