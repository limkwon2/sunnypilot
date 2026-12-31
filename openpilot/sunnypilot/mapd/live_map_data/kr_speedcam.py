"""Offline Korean national speed-camera lookup (v3 OSM pre-map-matched with automatic v1 fallback)."""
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

try:
  from openpilot.common.constants import CV
  KPH_TO_MS = float(CV.KPH_TO_MS)
except Exception:
  KPH_TO_MS = 1.0 / 3.6

DB_V2_PATH = Path("/data/sunnypilot-collector/kr_speedcams_v2.sqlite3")
DB_PATH = Path("/data/sunnypilot-collector/kr_speedcams.sqlite3")
COLLECTOR_CFG_PATH = Path("/data/sunnypilot-collector/config.json")
LOCAL_CFG_PATH = Path("/data/sunnypilot-collector/speedcam_config.json")
CUSTOM_CAMS_PATH = Path("/data/sunnypilot-collector/custom_cams.json")
OVERSPEED_SHM_PATH = Path("/dev/shm/kr_overspeed_active")
TARGET_SHM_PATH = Path("/dev/shm/kr_speedcam_target.json")

MAX_LOOKAHEAD_M = 600.0
MIN_LOOKAHEAD_M = 15.0
PASS_THRESHOLD_M = 50.0
MAX_BEARING_DIFF_DEG = 28.0
MAX_LATERAL_M = 25.0
EARTH_R_M = 6371000.0

EXPRESSWAY_ALIAS_GROUPS = (
  ("수도권제1순환", "서울외곽순환"),
  ("당진영덕", "서산영덕", "청주상주", "영덕당진", "영덕서산"),
  ("인천공항", "인천국제공항"),
  ("제2중부", "중부제2"),
  ("천안논산", "논산천안"),
)

_RE_ROUTE_NO_1 = re.compile(r"(?:국도|지방도|고속국도)?\s*(\d{1,4})\s*(?:번|호선)")
_RE_ROUTE_NO_2 = re.compile(r"(?:국도|지방도|고속국도)\s*(\d{1,4})")
_RE_DIGITS = re.compile(r"\d{1,4}")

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


def _point_to_seg_dist_m(
  plat: float, plon: float, lat1: float, lon1: float, lat2: float, lon2: float
) -> float:
  cos_lat = max(0.2, math.cos(math.radians(plat)))
  m_lat = 111320.0
  m_lon = 111320.0 * cos_lat
  px = (plon - lon1) * m_lon
  py = (plat - lat1) * m_lat
  vx = (lon2 - lon1) * m_lon
  vy = (lat2 - lat1) * m_lat
  v2 = vx * vx + vy * vy
  if v2 < 1e-6:
    return math.hypot(px, py)
  t = max(0.0, min(1.0, (px * vx + py * vy) / v2))
  return math.hypot(px - t * vx, py - t * vy)


def _norm_road(name: str) -> str:
  s = re.sub(r"\([^)]*\)", "", str(name or ""))
  return re.sub(r"[\s\-_·]+", "", s).strip().lower()


def _canonical_expressway_stem(raw: str) -> str:
  s = _norm_road(raw)
  for suf in ("고속국도", "고속도로", "선"):
    if s.endswith(suf) and len(s) > len(suf) + 1:
      s = s[: -len(suf)]
      break
  return s


def _is_expressway_name(raw: str) -> bool:
  s = _norm_road(raw)
  return ("고속도로" in s) or ("고속국도" in s) or s.endswith("선")


def _expressway_alias_set(raw: str) -> set[str]:
  out: set[str] = set()
  stem = _canonical_expressway_stem(raw)
  if not stem:
    return out
  out.add(stem)
  if _is_expressway_name(raw) and len(stem) == 4:
    out.add(stem[2:4] + stem[0:2])
  for grp in EXPRESSWAY_ALIAS_GROUPS:
    if any(stem == g or g in stem or stem in g for g in grp):
      out.update(grp)
  return out


def _extract_route_nos(text: str) -> list[str]:
  s = str(text or "")
  nums: set[str] = set()
  for m in _RE_ROUTE_NO_1.findall(s):
    nums.add(str(int(m)))
  for m in _RE_ROUTE_NO_2.findall(s):
    nums.add(str(int(m)))
  return list(nums)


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


def _road_match_p2(
  osm_road: str,
  cam_road: str,
  osm_name_pre: str = "",
  road_no: str = "",
  route_no_tokens: list[str] | tuple[str, ...] | None = None,
) -> tuple[bool, str]:
  a = _norm_road(osm_road)
  if not a:
    return True, "empty_fallback"
  candidates = [x for x in (cam_road, osm_name_pre) if _norm_road(x)]
  if not candidates:
    return True, "empty_fallback"

  a_stem = _canonical_expressway_stem(osm_road)
  aa = _expressway_alias_set(osm_road)
  for cand in candidates:
    b = _norm_road(cand)
    if a == b or a in b or b in a:
      return True, "direct"
    b_stem = _canonical_expressway_stem(cand)
    if a_stem and b_stem and (a_stem == b_stem or a_stem in b_stem or b_stem in a_stem):
      return True, "stem"
    ba = _expressway_alias_set(cand)
    if aa and ba and (aa & ba):
      return True, "expressway_alias"

  osm_nos = _extract_route_nos(osm_road)
  if osm_nos:
    cam_no_set: set[str] = set(str(x) for x in (route_no_tokens or ()))
    cam_no_set.update(_extract_route_nos(cam_road))
    for n in _RE_DIGITS.findall(str(road_no or "")):
      cam_no_set.add(str(int(n)))
    if any(n in cam_no_set for n in osm_nos):
      return True, "route_no_alias"

  return False, "mismatch"


class KrSpeedCamLookup:
  def __init__(
    self,
    db_path: Path = DB_PATH,
    v2_db_path: Path = DB_V2_PATH,
    start_cfg_sync: bool = True,
  ) -> None:
    self._db_path = Path(db_path)
    self._v2_db_path = Path(v2_db_path)
    self._conn: sqlite3.Connection | None = None
    self._schema_mode: str = "none"  # "v3" | "v1" | "none"
    self._pair_ids_by_cam: dict[int, set[int]] = {}
    self._route_no_tokens_by_cam: dict[int, list[str]] = {}

    self._lock = threading.Lock()
    self._cfg: dict[str, Any] = dict(DEFAULT_CFG)
    self._active_section: dict[str, Any] | None = None
    self._held_cam: dict[str, Any] | None = None
    self._last_pos: tuple[float, float] | None = None
    self._heading_hist: list[tuple[float, float, float, float]] = []
    self._last_dist_by_cam: dict[int, float] = {}
    self._overspeed_active = False
    self._last_shm_ts = 0.0
    self._last_target_shm_ts = 0.0
    self._last_synced_rev = 0
    self._custom_cams: list[dict[str, Any]] = []
    self._custom_cams_mtime_ns: int = 0
    self._custom_cams_checked_at: float = 0.0
    self._last_custom_rev: int = -1
    self._load_local_cfg()
    self._load_custom_cams_if_changed(force=True)

    if start_cfg_sync:
      t = threading.Thread(target=self._cfg_sync_loop, name="kr_speedcam_cfg_sync", daemon=True)
      t.start()

  @property
  def engine_mode(self) -> str:
    self._get_conn()
    return self._schema_mode

  def reset(self) -> None:
    self._active_section = None
    self._held_cam = None
    self._last_pos = None
    self._heading_hist.clear()
    self._last_dist_by_cam.clear()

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

  def _load_custom_cams_if_changed(self, force: bool = False) -> list[dict[str, Any]]:
    now = time.monotonic()
    if (not force) and (now - self._custom_cams_checked_at) < 2.0:
      return self._custom_cams
    self._custom_cams_checked_at = now
    try:
      if not CUSTOM_CAMS_PATH.exists():
        if self._custom_cams:
          with self._lock:
            self._custom_cams = []
            self._custom_cams_mtime_ns = 0
        return self._custom_cams
      st = os.stat(CUSTOM_CAMS_PATH)
      if (not force) and st.st_mtime_ns == self._custom_cams_mtime_ns:
        return self._custom_cams
      raw = json.loads(CUSTOM_CAMS_PATH.read_text(encoding="utf-8"))
      arr = raw.get("cameras") if isinstance(raw, dict) else (raw if isinstance(raw, list) else [])
      parsed_cams: list[dict[str, Any]] = []
      kind_map = {
        "fixed": ("1", 0),
        "signal": ("2", 0),
        "section_start": ("1", 1),
        "section_end": ("1", 2),
        "mobile_box": ("9", 0),
      }
      for idx, item in enumerate(arr or []):
        if not isinstance(item, dict):
          continue
        try:
          lat_v = float(item.get("lat"))
          lon_v = float(item.get("lon"))
          lim_v = int(item.get("limit_kph"))
          cid_v = int(item.get("id") or (900001 + idx))
        except (TypeError, ValueError):
          continue
        if not (32.0 <= lat_v <= 39.5 and 124.0 <= lon_v <= 132.0 and 20 <= lim_v <= 150):
          continue
        ct, sp = kind_map.get(str(item.get("cam_kind") or "fixed"), ("1", 0))
        brg_raw = item.get("bearing")
        try:
          brg_v = float(brg_raw) if brg_raw is not None else None
        except (TypeError, ValueError):
          brg_v = None
        parsed_cams.append({
          "id": cid_v if cid_v >= 900000 else (900001 + idx),
          "lat": lat_v,
          "lon": lon_v,
          "limit_kph": lim_v,
          "cam_type": ct,
          "section_pos": sp,
          "bearing": brg_v,
        })
      with self._lock:
        self._custom_cams = parsed_cams
        self._custom_cams_mtime_ns = st.st_mtime_ns
        if isinstance(raw, dict) and "rev" in raw:
          self._last_custom_rev = int(raw.get("rev") or 0)
    except Exception:
      pass
    return self._custom_cams

  def _cfg_sync_loop(self) -> None:
    loop_idx = 0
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
              base = f"{parsed.scheme}://{parsed.netloc}"
              url = f"{base}/api/sunnypilot_arteon/speedcam_config"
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
                        ack_url = f"{base}/api/sunnypilot_arteon/speedcam_config?ack_rev={new_rev}"
                        try:
                          urllib.request.urlopen(urllib.request.Request(ack_url, headers={"Authorization": f"Bearer {token}"}), timeout=3.0).read()
                        except Exception:
                          pass
                      # Sync user-accepted custom speedcams every ~15s (5 x 3s)
                      if (loop_idx % 5) == 0:
                        try:
                          c_url = f"{base}/api/sunnypilot_arteon/custom_cams?env=prod"
                          c_req = urllib.request.Request(c_url, headers={"Authorization": f"Bearer {token}"})
                          with urllib.request.urlopen(c_req, timeout=4.0) as c_resp:
                            if c_resp.status == 200:
                              c_raw = c_resp.read().decode("utf-8")
                              c_data = json.loads(c_raw)
                              c_rev = int(c_data.get("rev") or 0) if isinstance(c_data, dict) else 0
                              if (not CUSTOM_CAMS_PATH.exists()) or (c_rev != self._last_custom_rev):
                                tmp_p = CUSTOM_CAMS_PATH.with_suffix(".tmp")
                                tmp_p.write_text(c_raw, encoding="utf-8")
                                tmp_p.replace(CUSTOM_CAMS_PATH)
                                self._last_custom_rev = c_rev
                        except Exception:
                          pass
                      break
              except Exception:
                continue
      except Exception:
        pass
      loop_idx += 1
      time.sleep(3.0)

  def _try_open_v2(self) -> sqlite3.Connection | None:
    if not self._v2_db_path.exists():
      return None
    conn: sqlite3.Connection | None = None
    try:
      conn = sqlite3.connect(f"file:{self._v2_db_path}?mode=ro", uri=True, check_same_thread=False)
      tables = {r[0] for r in conn.execute("SELECT name FROM sqlite_master WHERE type='table'").fetchall()}
      required = {"cams_raw", "cam_road_candidates", "cam_road_aliases", "section_pairs"}
      if not required.issubset(tables):
        conn.close()
        return None
      # Preload lossless many-to-one section pairs and route_no tokens into memory
      pair_map: dict[int, set[int]] = {}
      for pid, scid, ecid in conn.execute("SELECT pair_id, start_cam_id, end_cam_id FROM section_pairs").fetchall():
        if pid is None:
          continue
        ipid = int(pid)
        if scid is not None:
          pair_map.setdefault(int(scid), set()).add(ipid)
        if ecid is not None:
          pair_map.setdefault(int(ecid), set()).add(ipid)
      rn_map: dict[int, list[str]] = {}
      for cid, norm_a in conn.execute("SELECT cam_id, norm_alias FROM cam_road_aliases WHERE kind = 'route_no'").fetchall():
        s = str(norm_a or "")
        if s.startswith("no:"):
          rn_map.setdefault(int(cid), []).append(s[3:])
      self._pair_ids_by_cam = pair_map
      self._route_no_tokens_by_cam = rn_map
      self._schema_mode = "v3"
      return conn
    except Exception:
      if conn is not None:
        try:
          conn.close()
        except Exception:
          pass
      return None

  def _try_open_v1(self) -> sqlite3.Connection | None:
    if not self._db_path.exists():
      return None
    conn: sqlite3.Connection | None = None
    try:
      conn = sqlite3.connect(f"file:{self._db_path}?mode=ro", uri=True, check_same_thread=False)
      row = conn.execute("SELECT name FROM sqlite_master WHERE type='table' AND name='cams'").fetchone()
      if row is None:
        conn.close()
        return None
      self._schema_mode = "v1"
      return conn
    except Exception:
      if conn is not None:
        try:
          conn.close()
        except Exception:
          pass
      return None

  def _get_conn(self) -> sqlite3.Connection | None:
    if self._conn is not None:
      return self._conn
    conn = self._try_open_v2()
    if conn is not None:
      self._conn = conn
      return self._conn
    conn = self._try_open_v1()
    if conn is not None:
      self._conn = conn
      return self._conn
    self._schema_mode = "none"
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

  def _update_heading_history(self, lat: float, lon: float, brg_deg: float, now_s: float) -> None:
    self._heading_hist.append((lat, lon, brg_deg, now_s))
    if len(self._heading_hist) > 12:
      self._heading_hist = self._heading_hist[-12:]
    if len(self._heading_hist) >= 2:
      t0 = self._heading_hist[0][3]
      if (now_s - t0) > 6.0 or now_s < t0:
        self._heading_hist = [(lat, lon, brg_deg, now_s)]

  def _observed_heading_stability(self) -> tuple[bool, float]:
    if len(self._heading_hist) < 3:
      return True, 0.0
    first = self._heading_hist[0]
    last = self._heading_hist[-1]
    dt = max(0.2, last[3] - first[3])
    turn_rate = abs(_signed_angle_diff(last[2], first[2])) / dt
    return (turn_rate < 12.0), turn_rate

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
          sig = f"{res.get('id', '')}:{res.get('cam_type')}:{res.get('raw_limit_kph')}:{res.get('section_pos')}:{res.get('road_name')}"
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

  def lookup(
    self,
    lat: float,
    lon: float,
    bearing_deg: float,
    v_kph: float | None = None,
    osm_limit_kph: float = 0.0,
    osm_road_name: str = "",
    now_mono: float | None = None,
  ) -> dict[str, Any] | None:
    with self._lock:
      cfg = dict(self._cfg)
    if not cfg.get("enabled", True):
      self._active_section = None
      self._held_cam = None
      return None

    conn = self._get_conn()
    if conn is None or not (32.0 <= lat <= 39.5 and 124.0 <= lon <= 132.0):
      return None

    now_s = time.monotonic() if now_mono is None else float(now_mono)
    if self._schema_mode == "v3":
      return self._lookup_v3(conn, cfg, lat, lon, bearing_deg, v_kph, osm_limit_kph, osm_road_name, now_s)
    return self._lookup_v1(conn, cfg, lat, lon, bearing_deg, v_kph, osm_limit_kph, osm_road_name, now_s)

  def _lookup_v3(
    self,
    conn: sqlite3.Connection,
    cfg: dict[str, Any],
    lat: float,
    lon: float,
    bearing_deg: float,
    v_kph: float | None,
    osm_limit_kph: float,
    osm_road_name: str,
    now_s: float,
  ) -> dict[str, Any] | None:
    step_m = 0.0
    prev_pos: tuple[float, float] | None = None
    if self._last_pos is not None:
      step_m, _ = _haversine_bearing(self._last_pos[0], self._last_pos[1], lat, lon)
      if step_m > 250.0:
        step_m = 0.0
        self._heading_hist.clear()
        self._last_dist_by_cam.clear()
      elif step_m > 0.0:
        prev_pos = self._last_pos
    self._last_pos = (lat, lon)
    self._update_heading_history(lat, lon, bearing_deg, now_s)
    heading_stable, _ = self._observed_heading_stability()

    if self._active_section is not None:
      if not cfg.get("section_speed", True):
        self._active_section = None
      else:
        self._active_section["traveled_m"] += step_m
        elapsed_s = now_s - self._active_section["started_mono"]
        sec_road = str(self._active_section.get("road_name", ""))
        match_sec_ok, _ = _road_match_p2(
          osm_road_name,
          sec_road,
          str(self._active_section.get("osm_name_pre", "")),
          str(self._active_section.get("road_no", "")),
          self._active_section.get("route_no_tokens"),
        )
        off_hw_road = bool(osm_road_name and sec_road and not match_sec_ok)
        if int(self._active_section["limit_kph"]) >= 90 and 0.0 < osm_limit_kph <= 60.0 and off_hw_road:
          self._active_section["low_osm_m"] = float(self._active_section.get("low_osm_m", 0.0)) + step_m
        else:
          self._active_section["low_osm_m"] = 0.0
        exited_hw = self._active_section["low_osm_m"] >= 220.0 and self._active_section["traveled_m"] > 400.0
        if (
          self._active_section["traveled_m"] > self._active_section["max_m"]
          or elapsed_s > self._active_section["max_s"]
          or exited_hw
        ):
          self._active_section = None

    dlat = MAX_LOOKAHEAD_M / 111320.0
    dlon = MAX_LOOKAHEAD_M / (111320.0 * max(0.2, math.cos(math.radians(lat))))

    try:
      rows = conn.execute(
        "SELECT c.id, c.lat, c.lon, c.limit_kph, c.cam_type, c.section_pos, c.section_len_km, "
        "COALESCE(c.route_name, ''), COALESCE(c.road_kind, ''), COALESCE(c.road_no, ''), "
        "COALESCE(r.match_status, 'unmatched'), r.cam_bearing, COALESCE(r.is_oneway, 0), "
        "COALESCE(r.osm_name, ''), COALESCE(r.confidence, 0.0) "
        "FROM cams_raw c "
        "LEFT JOIN cam_road_candidates r ON r.cam_id = c.id "
        "WHERE c.lat BETWEEN ? AND ? AND c.lon BETWEEN ? AND ? "
        "ORDER BY c.id",
        (lat - dlat, lat + dlat, lon - dlon, lon + dlon),
      ).fetchall()
    except Exception:
      return None

    for cc in self._load_custom_cams_if_changed():
      clat_c, clon_c = cc["lat"], cc["lon"]
      if (lat - dlat) <= clat_c <= (lat + dlat) and (lon - dlon) <= clon_c <= (lon + dlon):
        brg_c = cc.get("bearing")
        rows.append((
          cc["id"], clat_c, clon_c, cc["limit_kph"], cc["cam_type"], cc["section_pos"], 0.0,
          "", "", "",
          "matched" if brg_c is not None else "unmatched",
          brg_c,
          1 if brg_c is not None else 0,
          "",
          1.0 if brg_c is not None else 0.0,
        ))

    offset_kph = int(cfg.get("offset_kph", 0))
    best: dict[str, Any] | None = None
    best_coord: tuple[float, float] | None = None
    best_score = 1e9
    next_dist_map: dict[int, float] = {}

    for (
      cid_raw, clat, clon, limit_kph_raw, cam_type_raw, sec_pos_raw, sec_len_km_raw,
      route_name, road_kind, road_no, match_status, cam_bearing_raw, is_oneway_raw,
      osm_name_pre, match_conf_raw,
    ) in rows:
      cid = int(cid_raw)
      limit_kph = int(limit_kph_raw or 0)
      cam_type = str(cam_type_raw or "")
      sec_pos = int(sec_pos_raw or 0)
      cam_road = str(route_name or "")
      road_kind_s = str(road_kind or "")
      road_no_s = str(road_no or "")
      osm_name_pre_s = str(osm_name_pre or "")
      match_status_s = str(match_status or "unmatched")
      is_oneway = int(is_oneway_raw or 0)
      cam_bearing = float(cam_bearing_raw) if cam_bearing_raw is not None else None
      match_conf = float(match_conf_raw or 0.0)
      route_no_tokens = self._route_no_tokens_by_cam.get(cid)
      cam_pair_ids = self._pair_ids_by_cam.get(cid)

      dist_m, cam_brg = _haversine_bearing(lat, lon, float(clat), float(clon))
      ang = _signed_angle_diff(cam_brg, bearing_deg)
      lateral_m = abs(dist_m * math.sin(math.radians(ang)))
      signed_lat_m = dist_m * math.sin(math.radians(ang))
      next_dist_map[cid] = dist_m

      allowed = self._allow_cam(cfg, limit_kph, cam_type, sec_pos)
      is_pre_matched_oneway = (match_status_s == "matched" and is_oneway == 1 and cam_bearing is not None)

      # 1) Strict OSM one-way travel-direction check
      if allowed and is_pre_matched_oneway and cam_bearing is not None:
        if abs(_signed_angle_diff(cam_bearing, bearing_deg)) > 65.0:
          allowed = False

      # 2) Road name / alias check (relaxed for high-confidence one-way highway matches)
      if allowed and osm_road_name and (cam_road or osm_name_pre_s):
        rm_ok, _ = _road_match_p2(osm_road_name, cam_road, osm_name_pre_s, road_no_s, route_no_tokens)
        if not rm_ok:
          high_speed = osm_limit_kph >= 80.0 or (v_kph is not None and v_kph >= 70.0) or road_kind_s == "고속국도"
          grade_sep = any(k in osm_road_name for k in ("고가", "지하차도", "터널"))
          is_fixed = cam_type.strip() in ("1", "01")
          far_city_mismatch = (not high_speed) and (dist_m > 150.0 or lateral_m > 10.0)
          relax_hw_match = (
            is_pre_matched_oneway
            and high_speed
            and (not grade_sep)
            and match_conf >= 0.75
            and limit_kph >= 80
            and lateral_m <= 20.0
          )
          if (not relax_hw_match) and (high_speed or grade_sep or limit_kph <= 30 or is_fixed or far_city_mismatch):
            allowed = False

      # 3) Section enforcement entry/exit (lossless many-to-one pair IDs + 1Hz-safe end-gate pass)
      if allowed and sec_pos == 1 and cfg.get("section_speed", True) and dist_m <= PASS_THRESHOLD_M and abs(ang) <= 60.0 and lateral_m <= MAX_LATERAL_M:
        raw_len = float(sec_len_km_raw or 0.0)
        if raw_len > 100.0:
          raw_len /= 1000.0
        len_source = "db" if raw_len > 0.0 else "fallback_2km"
        can_enter = (
          self._active_section is None
          or (
            self._active_section["traveled_m"] >= 200.0
            and not (self._active_section.get("len_source") == "db" and len_source == "fallback_2km")
          )
        )
        if can_enter:
          len_km = min(30.0, raw_len) if raw_len > 0.0 else 2.0
          max_m = max(800.0, len_km * 1080.0)
          min_exit_m = max(600.0, min(6000.0, len_km * 600.0))
          max_s = max(180.0, max_m / 6.0)
          self._active_section = {
            "id": cid,
            "pair_ids": set(cam_pair_ids) if cam_pair_ids else None,
            "limit_kph": limit_kph,
            "max_m": max_m,
            "min_exit_m": min_exit_m,
            "max_s": max_s,
            "len_source": len_source,
            "started_mono": now_s,
            "traveled_m": 0.0,
            "low_osm_m": 0.0,
            "road_name": cam_road,
            "osm_name_pre": osm_name_pre_s,
            "road_no": road_no_s,
            "route_no_tokens": route_no_tokens,
          }
      elif allowed and sec_pos == 2 and self._active_section is not None:
        end_passed = (
          (dist_m <= 65.0 and abs(ang) <= 60.0 and lateral_m <= MAX_LATERAL_M)
          or (dist_m <= 45.0 and abs(ang) <= 135.0 and lateral_m <= MAX_LATERAL_M)
          or (prev_pos is not None and _point_to_seg_dist_m(float(clat), float(clon), prev_pos[0], prev_pos[1], lat, lon) <= MAX_LATERAL_M)
        )
        if end_passed:
          a_pids = self._active_section.get("pair_ids")
          pair_confirmed = bool(a_pids and cam_pair_ids and (a_pids & cam_pair_ids))
          pair_ok = pair_confirmed or (not a_pids) or (not cam_pair_ids)
          sec_road = str(self._active_section.get("road_name", ""))
          road_ok = (not sec_road) or (not cam_road) or _road_match_p2(
            sec_road, cam_road, osm_name_pre_s, road_no_s, route_no_tokens
          )[0]
          if pair_ok and road_ok and self._active_section["traveled_m"] >= float(self._active_section.get("min_exit_m", 600.0)):
            self._active_section = None

      if dist_m < MIN_LOOKAHEAD_M or dist_m > MAX_LOOKAHEAD_M:
        continue
      max_ang = 30.0 if dist_m > 120.0 else MAX_BEARING_DIFF_DEG
      city_mode = (v_kph is not None and v_kph < 70.0) and osm_limit_kph < 80.0
      max_lat = max(12.0, min(16.0, dist_m * 0.09)) if city_mode else max(18.0, min(28.0, dist_m * 0.11))
      if abs(ang) > max_ang or lateral_m > max_lat:
        continue
      if (osm_limit_kph >= 90.0 or (v_kph is not None and v_kph >= 85.0)) and limit_kph <= 60:
        continue
      if v_kph is not None and (v_kph - limit_kph) >= 40.0 and lateral_m > 16.0:
        continue

      # Fallback opposite-side heuristic ONLY when NOT pre-matched by OSM
      if allowed and (not is_pre_matched_oneway) and heading_stable and (not city_mode):
        is_hw_context = osm_limit_kph >= 90.0 or road_kind_s == "고속국도"
        if is_hw_context and sec_pos == 0 and signed_lat_m < -9.5 and abs(ang) > 4.0:
          allowed = False

      if not allowed:
        continue

      prev_d = self._last_dist_by_cam.get(cid)
      receding_penalty = 25.0 if (prev_d is not None and dist_m < 180.0 and (dist_m - prev_d) > 2.5) else 0.0
      right_penalty = 0.0 if ang >= -2.5 else (8.0 + min(18.0, abs(signed_lat_m) * 1.1))
      conf_bonus = (-4.0 * match_conf) if is_pre_matched_oneway else 0.0
      score = dist_m + lateral_m * 1.8 + right_penalty + receding_penalty + conf_bonus

      if score < best_score:
        best_score = score
        eff_kph = max(20, limit_kph + offset_kph)
        best_coord = (float(clat), float(clon))
        best = {
          "id": cid,
          "next_speed_limit_ms": float(eff_kph) * KPH_TO_MS,
          "next_distance_m": round(dist_m, 1),
          "limit_kph": eff_kph,
          "raw_limit_kph": limit_kph,
          "cam_type": cam_type,
          "section_pos": sec_pos,
          "road_name": cam_road,
        }

    self._last_dist_by_cam = next_dist_map

    # Short hysteresis hold (<= 2.0s) & keep active inside <15m until actually passed (|ang| > 95 deg)
    if best is not None and best_coord is not None:
      self._held_cam = {
        "cam": dict(best),
        "lat": best_coord[0],
        "lon": best_coord[1],
        "seen_mono": now_s,
      }
    elif self._held_cam is not None:
      hc = self._held_cam
      d_now, brg_now = _haversine_bearing(lat, lon, hc["lat"], hc["lon"])
      ang_now = _signed_angle_diff(brg_now, bearing_deg)
      if (now_s - hc["seen_mono"]) <= 2.0 and d_now <= (MAX_LOOKAHEAD_M + 20.0) and abs(ang_now) <= 95.0:
        best = dict(hc["cam"])
        best["next_distance_m"] = round(d_now, 1)
      else:
        self._held_cam = None

    # If inside an active section-enforcement zone, maintain section speed limit
    if self._active_section is not None:
      raw_sec_kph = int(self._active_section["limit_kph"])
      sec_kph = max(20, raw_sec_kph + offset_kph)
      sec_ms = float(sec_kph) * KPH_TO_MS
      if best is not None and best["next_speed_limit_ms"] < sec_ms:
        return best
      end_dist = best["next_distance_m"] if (best is not None and best.get("section_pos") == 2) else 200.0
      return {
        "id": int(self._active_section["id"]),
        "next_speed_limit_ms": sec_ms,
        "next_distance_m": end_dist,
        "limit_kph": sec_kph,
        "raw_limit_kph": raw_sec_kph,
        "cam_type": "section",
        "section_pos": 1,
        "road_name": self._active_section.get("road_name", ""),
      }

    return best

  def _lookup_v1(
    self,
    conn: sqlite3.Connection,
    cfg: dict[str, Any],
    lat: float,
    lon: float,
    bearing_deg: float,
    v_kph: float | None,
    osm_limit_kph: float,
    osm_road_name: str,
    now_mono: float,
  ) -> dict[str, Any] | None:
    # Legacy v1 lookup (automatic fallback when kr_speedcams_v2.sqlite3 is absent)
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
        "SELECT id, lat, lon, limit_kph, cam_type, section_pos, section_len_km, road_name, COALESCE(route_name, ''), COALESCE(road_kind, '') FROM cams "
        "WHERE lat BETWEEN ? AND ? AND lon BETWEEN ? AND ?",
        (lat - dlat, lat + dlat, lon - dlon, lon + dlon),
      ).fetchall()
    except Exception:
      return None

    for cc in self._load_custom_cams_if_changed():
      clat_c, clon_c = cc["lat"], cc["lon"]
      if (lat - dlat) <= clat_c <= (lat + dlat) and (lon - dlon) <= clon_c <= (lon + dlon):
        rows.append((
          cc["id"], clat_c, clon_c, cc["limit_kph"], cc["cam_type"], cc["section_pos"], 0.0,
          "", "", "",
        ))

    offset_kph = int(cfg.get("offset_kph", 0))
    best: dict[str, Any] | None = None
    best_coord: tuple[float, float] | None = None
    best_score = 1e9

    for cid, clat, clon, limit_kph, cam_type, sec_pos, sec_len_km, road_name, route_name, road_kind in rows:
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

      if allowed and dist_m <= PASS_THRESHOLD_M and abs(ang) <= 60.0 and lateral_m <= MAX_LATERAL_M:
        if sec_pos == 1 and cfg.get("section_speed", True):
          if self._active_section is None or self._active_section["traveled_m"] >= 150.0:
            raw_len = float(sec_len_km or 0.0)
            if raw_len > 100.0:
              raw_len = raw_len / 1000.0
            len_km = min(30.0, raw_len) if raw_len > 0.0 else 2.0
            max_m = max(800.0, len_km * 1150.0)
            min_exit_m = max(400.0, min(5000.0, len_km * 500.0))
            max_s = max(180.0, max_m / 6.0)
            self._active_section = {
              "id": int(cid),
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
          "id": int(cid),
          "next_speed_limit_ms": float(eff_kph) * KPH_TO_MS,
          "next_distance_m": round(dist_m, 1),
          "limit_kph": eff_kph,
          "raw_limit_kph": int(limit_kph),
          "cam_type": str(cam_type),
          "section_pos": int(sec_pos),
          "road_name": str(road_name or ""),
        }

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

    if self._active_section is not None:
      raw_sec_kph = int(self._active_section["limit_kph"])
      sec_kph = max(20, raw_sec_kph + offset_kph)
      sec_ms = float(sec_kph) * KPH_TO_MS
      if best is not None and best["next_speed_limit_ms"] < sec_ms:
        return best
      end_dist = best["next_distance_m"] if (best is not None and best.get("section_pos") == 2) else 200.0
      return {
        "id": int(self._active_section.get("id", 0)),
        "next_speed_limit_ms": sec_ms,
        "next_distance_m": end_dist,
        "limit_kph": sec_kph,
        "raw_limit_kph": raw_sec_kph,
        "cam_type": "section",
        "section_pos": 1,
        "road_name": self._active_section.get("road_name", ""),
      }

    return best
