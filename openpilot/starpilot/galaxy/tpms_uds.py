#!/usr/bin/env python3
"""Read-only UDS TPMS query for Chrysler CUSW (Jeep Cherokee KL) RF Hub (0x18DAC7F1)."""
import json
import os
import time
from typing import Any, Callable, Dict, Iterable, Iterator, Optional, Tuple

from opendbc.car.can_definitions import CanData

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


def _extract_frame(frame: Any) -> Optional[Tuple[int, bytes, int]]:
  if isinstance(frame, CanData):
    return frame.address, frame.dat, frame.src
  if (
    isinstance(frame, (tuple, list))
    and len(frame) >= 3
    and isinstance(frame[0], int)
    and isinstance(frame[1], (bytes, bytearray))
    and isinstance(frame[2], int)
  ):
    return frame[0], bytes(frame[1]), frame[2]
  return None


def _iter_frames(packets: Any) -> Iterator[Tuple[int, bytes, int]]:
  if not packets:
    return
  for item in packets:
    direct = _extract_frame(item)
    if direct is not None:
      yield direct
      continue
    if isinstance(item, Iterable) and not isinstance(item, (bytes, bytearray, str)):
      for frame in item:
        parsed = _extract_frame(frame)
        if parsed is not None:
          yield parsed


def _read_did(
  can_recv: Callable,
  can_send: Callable,
  did: int,
  bus: int = 0,
  timeout: float = 0.15,
  cf_timeout: float = 0.20,
) -> Optional[bytes]:
  did_hi = (did >> 8) & 0xFF
  did_lo = did & 0xFF
  req = bytes([0x03, 0x22, did_hi, did_lo, 0x00, 0x00, 0x00, 0x00])
  can_recv()  # Drain any stale frames before issuing a new request
  can_send([CanData(_TX_ID, req, bus)])
  t0 = time.monotonic()
  while time.monotonic() - t0 < timeout:
    for addr, dat, src in _iter_frames(can_recv()):
      if src != bus or addr != _RX_ID or len(dat) < 3:
        continue
      pci = dat[0] & 0xF0
      if pci == 0x00:
        ln = dat[0] & 0x0F
        payload = dat[1:1 + ln]
        if len(payload) != ln or len(payload) < 3:
          continue
        if payload[0] == 0x62 and payload[1] == did_hi and payload[2] == did_lo:
          return bytes(payload[3:])
        if payload[0] == 0x7F and payload[1] == 0x22:
          if payload[2] == 0x78:  # responsePending
            t0 = time.monotonic()
            continue
          return None
      elif pci == 0x10:
        total_len = ((dat[0] & 0x0F) << 8) | dat[1]
        buf = bytearray(dat[2:])
        if total_len >= 3 and len(buf) >= 3 and buf[0] == 0x62 and buf[1] == did_hi and buf[2] == did_lo:
          can_send([CanData(_TX_ID, b"\x30\x00\x00\x00\x00\x00\x00\x00", bus)])
          expected_sn = 1
          t1 = time.monotonic()
          while len(buf) < total_len and time.monotonic() - t1 < cf_timeout:
            for addr2, dat2, src2 in _iter_frames(can_recv()):
              if src2 != bus or addr2 != _RX_ID or len(dat2) < 2 or (dat2[0] & 0xF0) != 0x20:
                continue
              if (dat2[0] & 0x0F) != expected_sn:
                return None
              buf.extend(dat2[1:])
              expected_sn = (expected_sn + 1) & 0x0F
              if len(buf) >= total_len:
                break
            if len(buf) < total_len:
              time.sleep(0.002)
          if len(buf) >= total_len:
            return bytes(buf[3:total_len])
          return None
    time.sleep(0.002)
  return None


def _read_did_with_retry(
  can_recv: Callable,
  can_send: Callable,
  did: int,
  bus: int = 0,
  retries: int = 1,
) -> Optional[bytes]:
  for _ in range(retries + 1):
    data = _read_did(can_recv, can_send, did, bus=bus)
    if data is not None:
      return data
  return None


def query_cusw_tpms(can_recv: Callable, can_send: Callable, bus: int = 0) -> Optional[Dict[str, Any]]:
  """Poll live tire pressures, placard target, and low-pressure flags from CUSW RF Hub."""
  result: Dict[str, Any] = {}

  for key, did in _PRESSURE_DIDS.items():
    data = _read_did_with_retry(can_recv, can_send, did, bus=bus)
    if data and len(data) >= 2:
      raw = (data[0] << 8) | data[1]
      if 0 < raw < 0xFF00:
        result[key] = round((raw * 0.1) * _KPA_TO_PSI, 1)

  if len(result) < 4:
    return None

  placard = _read_did_with_retry(can_recv, can_send, _PLACARD_DID, bus=bus)
  if placard and len(placard) >= 2:
    raw_p = (placard[0] << 8) | placard[1]
    if 0 < raw_p < 0xFF00:
      result["recommendedPsi"] = round((raw_p * 0.1) * _KPA_TO_PSI, 1)

  any_low = False
  for key, did in _WARNING_DIDS.items():
    data = _read_did_with_retry(can_recv, can_send, did, bus=bus)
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
        existing = json.load(f)
        if isinstance(existing, dict):
          payload = existing
    except Exception:
      payload = {}
  payload["tpms"] = tpms
  parent = os.path.dirname(path)
  if parent:
    os.makedirs(parent, exist_ok=True)
  tmp = f"{path}.{os.getpid()}.tmp"
  with open(tmp, "w") as f:
    json.dump(payload, f)
  os.replace(tmp, path)
