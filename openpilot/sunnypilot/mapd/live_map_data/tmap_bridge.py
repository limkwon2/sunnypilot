"""Safe UDP bridge receiving CarrotMan / modified TMAP speed limits for sunnypilot."""
from __future__ import annotations

import fcntl
import json
import select
import socket
import struct
import threading
import time
from pathlib import Path
from typing import Any

from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

BROADCAST_PORT = 7708
RECEIVE_PORT = 7707
STALE_TIMEOUT_S = 6.0
CFG_PATH = Path("/data/sunnypilot-collector/tmap_config.json")
MOBILE_CAM_TYPES = {7, 8}
SPEED_BUMP_TYPES = {22}


class TmapBridge:
  def __init__(self) -> None:
    self._lock = threading.Lock()
    self._road_limit: dict[str, Any] = {}
    self._apilot: dict[str, Any] = {}
    self._last_recv = 0.0
    self._remote_addr: tuple[str, int] | None = None
    self._params = Params()
    self._cfg_mtime = 0.0
    self._cfg: dict[str, Any] = {
      "enabled": True,
      "ignore_mobile": False,
      "ignore_speed_bump": True,
    }

    t_recv = threading.Thread(target=self._recv_loop, name="tmap_udp_recv", daemon=True)
    t_bcast = threading.Thread(target=self._broadcast_loop, name="tmap_udp_bcast", daemon=True)
    t_recv.start()
    t_bcast.start()

  def _refresh_cfg(self) -> dict[str, Any]:
    try:
      if CFG_PATH.exists():
        mt = CFG_PATH.stat().st_mtime
        if mt != self._cfg_mtime:
          raw = json.loads(CFG_PATH.read_text(encoding="utf-8"))
          if isinstance(raw, dict):
            self._cfg.update(raw)
          self._cfg_mtime = mt
    except Exception:
      pass
    return self._cfg

  @staticmethod
  def _get_wlan0_ip() -> str | None:
    try:
      with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        ip = fcntl.ioctl(s.fileno(), 0x8919, struct.pack("256s", b"wlan0"))[20:24]
        return socket.inet_ntoa(ip)
    except Exception:
      return None

  def _make_beacon(self) -> bytes:
    ver = "v2026.003.000"
    try:
      raw_ver = self._params.get("Version")
      if raw_ver:
        ver = raw_ver.decode("utf-8", errors="ignore") if isinstance(raw_ver, bytes) else str(raw_ver)
    except Exception:
      pass
    is_onroad = False
    try:
      is_onroad = bool(self._params.get_bool("IsOnroad"))
    except Exception:
      pass
    return json.dumps({"Carrot": ver, "IsOnroad": is_onroad}).encode("utf-8")

  def _broadcast_loop(self) -> None:
    frame = 0
    bcast_ip: str | None = None
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
      while True:
        try:
          if bcast_ip is None or frame % 10 == 0:
            bcast_ip = self._get_wlan0_ip()
          if bcast_ip and (time.monotonic() - self._last_recv > STALE_TIMEOUT_S):
            msg = self._make_beacon()
            ip_bytes = socket.inet_aton(bcast_ip)
            for i in range(1, 255):
              target = socket.inet_ntoa(ip_bytes[:-1] + bytes([i]))
              sock.sendto(msg, (target, BROADCAST_PORT))
        except Exception:
          pass
        frame += 1
        time.sleep(5.0)

  def _recv_loop(self) -> None:
    while True:
      try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
          sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
          sock.bind(("0.0.0.0", RECEIVE_PORT))
          sock.setblocking(False)
          while True:
            ready, _, _ = select.select([sock], [], [], 1.0)
            if not ready:
              continue
            data, addr = sock.recvfrom(4096)
            obj = json.loads(data.decode("utf-8", errors="ignore"))
            if not isinstance(obj, dict):
              continue
            with self._lock:
              self._remote_addr = addr
              if isinstance(obj.get("road_limit"), dict):
                self._road_limit = obj["road_limit"]
                self._last_recv = time.monotonic()
              if isinstance(obj.get("apilot"), dict):
                self._apilot = obj["apilot"]
                self._last_recv = time.monotonic()
      except Exception as e:
        cloudlog.warning(f"tmap_bridge recv error: {e}")
        time.sleep(2.0)

  @staticmethod
  def _num(d: dict[str, Any], *keys: str, default: float = 0.0) -> float:
    for k in keys:
      v = d.get(k)
      if v is not None:
        try:
          return float(v)
        except (TypeError, ValueError):
          pass
    return default

  def get_override(self) -> dict[str, Any] | None:
    cfg = self._refresh_cfg()
    if not cfg.get("enabled", True):
      return None
    with self._lock:
      if (time.monotonic() - self._last_recv) > STALE_TIMEOUT_S:
        return None
      rl = dict(self._road_limit)
      ap = dict(self._apilot)

    road_kph = self._num(rl, "road_limit_speed")
    if road_kph <= 0:
      road_kph = self._num(ap, "nRoadLimitSpeed")

    cam_type = int(self._num(rl, "cam_type", default=self._num(ap, "nSdiType", default=-1)))
    cam_kph = self._num(rl, "cam_limit_speed")
    cam_dist = self._num(rl, "cam_limit_speed_left_dist")
    if cam_kph <= 0:
      cam_kph = self._num(ap, "nSdiSpeedLimit")
      cam_dist = self._num(ap, "nSdiDist")

    sec_kph = self._num(rl, "section_limit_speed")
    sec_dist = self._num(rl, "section_left_dist")
    if sec_kph <= 0:
      sec_kph = self._num(ap, "nSdiBlockSpeed")
      sec_dist = self._num(ap, "nSdiBlockDist")

    if cfg.get("ignore_mobile") and cam_type in MOBILE_CAM_TYPES:
      cam_kph = 0.0
      cam_dist = 0.0
    if cfg.get("ignore_speed_bump", True) and cam_type in SPEED_BUMP_TYPES:
      cam_kph = 0.0
      cam_dist = 0.0

    next_kph = 0.0
    next_dist = 0.0
    if cam_kph > 0 and cam_dist > 0:
      next_kph = cam_kph
      next_dist = cam_dist
    elif sec_kph > 0 and sec_dist > 0:
      next_kph = sec_kph
      next_dist = sec_dist

    if road_kph <= 0 and next_kph <= 0:
      return None

    road_name = str(rl.get("road_name") or ap.get("szNearDirName") or "").strip()
    return {
      "speed_limit_ms": max(0.0, road_kph * CV.KPH_TO_MS),
      "next_speed_limit_ms": max(0.0, next_kph * CV.KPH_TO_MS),
      "next_distance_m": max(0.0, next_dist),
      "road_name": road_name,
      "cam_type": cam_type,
    }
