#!/usr/bin/env python3
"""Read-only UDS TPMS query for Chrysler CUSW (Jeep Cherokee KL) RF Hub (0x18DAC7F1)."""
import json
import os
import time
from typing import Any, Callable, Dict, Optional

_TX_ID = 0x18DAC7F1
_RX_ID = 0x18DAF1C7
_KPA_TO_PSI = 0.1450377377
_LAST_KNOWN_FILE = "/data/car_last_known_telemetry.json"

_PRESSURE_DIDS = {
  "flPsi": 0x31D0,
  "frPsi": 0x31D1,
  "rlPsi": 0x31D2,
  "rrPsi": 0x31D3,
}

_WARNING_DIDS = {
  "flLow": 0x40A6,
  "rlLow": 0x40A7,
  "frLow": 0x40A8,
  "rrLow": 0x40A9,
}

_PLACARD_DID = 0x31C6


def _read_did(
  can_recv: Callable,
  can_send: Callable,
  did: int,
  bus: int = 0,
  timeout: float = 0.08,
) -> Optional[bytes]:
  req = bytes([0x03, 0x22, (did >> 8) & 0xFF, did & 0xFF, 0x00, 0x00, 0x00, 0x00])
  can_send(_TX_ID, req, bus)
  t0 = time.monotonic()
  while time.monotonic() - t0 < timeout:
    for frame in can_recv():
      if len(frame) < 3:
        continue
      addr, dat, src = frame[0], frame[1], frame[2]
      if src != bus or addr != _RX_ID or len(dat) < 3:
        continue
      pci = dat[0] & 0xF0
      if pci == 0x00:
        ln = dat[0] & 0x0F
        payload = dat[1:1 + ln]
        if len(payload) >= 3 and payload[0] == 0x62 and payload[1] == ((did >> 8) & 0xFF) and payload[2] == (did & 0xFF):
          return bytes(payload[3:])
        if len(payload) >= 3 and payload[0] == 0x7F and payload[1] == 0x22:
          if payload[2] == 0x78:  # responsePending
            t0 = time.monotonic()
            continue
          return None
      elif pci == 0x10:
        total_len = ((dat[0] & 0x0F) << 8) | dat[1]
        buf = bytearray(dat[2:])
        if len(buf) >= 3 and buf[0] == 0x62 and buf[1] == ((did >> 8) & 0xFF) and buf[2] == (did & 0xFF):
          can_send(_TX_ID, b"\x30\x00\x00\x00\x00\x00\x00\x00", bus)
          t1 = time.monotonic()
          while len(buf) < total_len and time.monotonic() - t1 < 0.12:
            for f2 in can_recv():
              if len(f2) >= 3 and f2[2] == bus and f2[0] == _RX_ID and len(f2[1]) >= 2 and (f2[1][0] & 0xF0) == 0x20:
                buf.extend(f2[1][1:])
            if len(buf) < total_len:
              time.sleep(0.002)
          return bytes(buf[3:total_len])
    time.sleep(0.002)
  return None


def query_cusw_tpms(can_recv: Callable, can_send: Callable, bus: int = 0) -> Optional[Dict[str, Any]]:
  """Poll live tire pressures, placard target, and low-pressure flags from CUSW RF Hub."""
  result: Dict[str, Any] = {}

  for key, did in _PRESSURE_DIDS.items():
    data = _read_did(can_recv, can_send, did, bus=bus)
    if data and len(data) >= 2:
      raw = (data[0] << 8) | data[1]
      if 0 < raw < 0xFF00:
        result[key] = round((raw * 0.1) * _KPA_TO_PSI, 1)

  if len(result) < 4:
    return None

  placard = _read_did(can_recv, can_send, _PLACARD_DID, bus=bus)
  if placard and len(placard) >= 2:
    raw_p = (placard[0] << 8) | placard[1]
    if 0 < raw_p < 0xFF00:
      result["recommendedPsi"] = round((raw_p * 0.1) * _KPA_TO_PSI, 1)

  any_low = False
  for key, did in _WARNING_DIDS.items():
    data = _read_did(can_recv, can_send, did, bus=bus)
    is_low = bool(data and len(data) >= 1 and data[0] == 0x01)
    result[key] = is_low
    any_low = any_low or is_low

  result["warning"] = any_low
  result["updatedAt"] = time.time()
  return result


def persist_tpms(tpms: Dict[str, Any], path: str = _LAST_KNOWN_FILE) -> None:
  """Merge TPMS snapshot into CarLastKnownTelemetry JSON cache."""
  payload: Dict[str, Any] = {}
  if os.path.exists(path):
    try:
      with open(path, "r") as f:
        payload = json.load(f)
    except Exception:
      payload = {}
  payload["tpms"] = tpms
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = f"{path}.tmp"
  with open(tmp, "w") as f:
    json.dump(payload, f)
  os.replace(tmp, path)
