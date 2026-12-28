import copy
import importlib
import json
import os
import sys
import types

from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.ioniq6_handoff import TimestampedCanPacket

from openpilot.starpilot.galaxy import tpms_uds


def _sf_response(did: int, data: bytes) -> bytes:
  payload = bytes([0x62, (did >> 8) & 0xFF, did & 0xFF]) + data
  assert len(payload) <= 7
  return bytes([len(payload)]) + payload + bytes(7 - len(payload))


def _mf_frames(did: int, data: bytes) -> tuple[bytes, list[bytes]]:
  payload = bytes([0x62, (did >> 8) & 0xFF, did & 0xFF]) + data
  total_len = len(payload)
  assert 8 <= total_len <= 0x0FFF
  ff = bytes([0x10 | ((total_len >> 8) & 0x0F), total_len & 0xFF]) + payload[:6]
  cfs = []
  pos = 6
  sn = 1
  while pos < total_len:
    chunk = payload[pos:pos + 7]
    cfs.append(bytes([0x20 | (sn & 0x0F)]) + chunk + bytes([0xAA] * (7 - len(chunk))))
    pos += 7
    sn = (sn + 1) & 0x0F
  return ff, cfs


def _u16(val: int) -> bytes:
  return bytes([(val >> 8) & 0xFF, val & 0xFF])


def _load_telemetry(monkeypatch):
  try:
    return importlib.import_module("openpilot.starpilot.galaxy.telemetry")
  except (ImportError, OSError):
    # Cross-compiled aarch64 msgq._ipc.so cannot load on x86_64 hosts.
    cereal_pkg = types.ModuleType("openpilot.cereal")
    messaging_mod = types.ModuleType("openpilot.cereal.messaging")
    cereal_pkg.messaging = messaging_mod
    params_mod = types.ModuleType("openpilot.common.params")
    params_mod.Params = object
    monkeypatch.setitem(sys.modules, "openpilot.cereal", cereal_pkg)
    monkeypatch.setitem(sys.modules, "openpilot.cereal.messaging", messaging_mod)
    monkeypatch.setitem(sys.modules, "openpilot.common.params", params_mod)
    monkeypatch.delitem(sys.modules, "openpilot.starpilot.galaxy.telemetry", raising=False)
    return importlib.import_module("openpilot.starpilot.galaxy.telemetry")


class _MockBus:
  """Mock matching openpilot.selfdrive.car.can_callbacks.can_comm_callbacks exactly."""

  def __init__(self, handlers, *, bus: int = 0, inject_stale_before_req: bool = False):
    self.handlers = handlers
    self.bus = bus
    self.inject_stale_before_req = inject_stale_before_req
    self.sent: list[CanData] = []
    self.rx_batches: list[TimestampedCanPacket] = []
    self._ts = 1_000_000
    self._active_cfs: list[bytes] = []
    self._pending_by_did: dict[int, list[TimestampedCanPacket]] = {}
    self.drained_before_send: list[bool] = []
    self._did_seen_recv = True

  def _packet(self, frames: list[CanData]) -> TimestampedCanPacket:
    self._ts += 1_000
    return TimestampedCanPacket(frames, self._ts)

  def _noise(self) -> list[CanData]:
    return [
      CanData(0x1F0, b"\x01\x02\x03\x04\x05\x06\x07\x08", self.bus),
      CanData(tpms_uds._RX_ID, b"\x05\x62\x31\xD0\x00\x01\x00\x00", self.bus + 1),
      CanData(tpms_uds._RX_ID, b"\x02\x62", self.bus),
    ]

  def recv(self, wait_for_one: bool = False) -> list[list[CanData]]:
    self._did_seen_recv = True
    if self.inject_stale_before_req and not self.rx_batches and not self.sent:
      stale = _sf_response(0x31D0, _u16(1000))
      return [self._packet([CanData(tpms_uds._RX_ID, stale, self.bus)])]
    out = self.rx_batches
    self.rx_batches = []
    return out

  def send(self, msgs: list[CanData]) -> None:
    assert isinstance(msgs, list) and len(msgs) == 1
    msg = msgs[0]
    assert isinstance(msg, CanData)
    assert msg.address == tpms_uds._TX_ID
    assert msg.src == self.bus
    assert len(msg.dat) == 8
    self.sent.append(msg)

    pci = msg.dat[0] & 0xF0
    if pci == 0x00 and msg.dat[1] == 0x22:
      self.drained_before_send.append(self._did_seen_recv)
      self._did_seen_recv = False
      did = (msg.dat[2] << 8) | msg.dat[3]
      action = self.handlers.get(did)
      if callable(action):
        action = action()
      if action is None:
        return
      if isinstance(action, tuple) and action[0] == "mf":
        ff, cfs = action[1], action[2]
        self._active_cfs = list(cfs)
        self.rx_batches.append(self._packet(self._noise() + [CanData(tpms_uds._RX_ID, ff, self.bus)]))
      elif isinstance(action, list):
        for frame in action:
          self.rx_batches.append(self._packet(self._noise() + [CanData(tpms_uds._RX_ID, frame, self.bus)]))
      else:
        self.rx_batches.append(self._packet(self._noise() + [CanData(tpms_uds._RX_ID, action, self.bus)]))
    elif pci == 0x30:
      assert msg.dat == b"\x30\x00\x00\x00\x00\x00\x00\x00"
      if self._active_cfs:
        frames = [CanData(tpms_uds._RX_ID, cf, self.bus) for cf in self._active_cfs]
        self._active_cfs = []
        self.rx_batches.append(self._packet(self._noise() + frames))


def test_query_cusw_tpms_full_can_comm_callbacks_contract():
  handlers = {
    0x31D0: _sf_response(0x31D0, _u16(2480)),  # 36.0 psi
    0x31D1: _sf_response(0x31D1, _u16(2450)),  # 35.5 psi
    0x31D2: _sf_response(0x31D2, _u16(2200)),  # 31.9 psi
    0x31D3: _sf_response(0x31D3, _u16(2500)),  # 36.3 psi
    0x31C6: _sf_response(0x31C6, _u16(2480)),  # 36.0 psi placard
    0x40A6: ("mf", *_mf_frames(0x40A6, b"\x00" + b"\x00" * 6)),
    0x40A7: ("mf", *_mf_frames(0x40A7, b"\x01" + b"\x00" * 6)),
    0x40A8: ("mf", *_mf_frames(0x40A8, b"\x00" + b"\x00" * 6)),
    0x40A9: ("mf", *_mf_frames(0x40A9, b"\x00" + b"\x00" * 6)),
  }
  mock = _MockBus(handlers, inject_stale_before_req=True)

  result = tpms_uds.query_cusw_tpms(mock.recv, mock.send, bus=0)

  assert result is not None
  assert result["flPsi"] == 36.0
  assert result["frPsi"] == 35.5
  assert result["rlPsi"] == 31.9
  assert result["rrPsi"] == 36.3
  assert result["recommendedPsi"] == 36.0
  assert result["flLow"] is False
  assert result["rlLow"] is True
  assert result["frLow"] is False
  assert result["rrLow"] is False
  assert result["warning"] is True
  assert isinstance(result["updatedAt"], float) and result["updatedAt"] > 0
  # Every DID request drained stale frames first, and all 4 multi-frame warnings sent Flow Control.
  assert all(mock.drained_before_send)
  assert len(mock.drained_before_send) == 9
  fc_frames = [m for m in mock.sent if (m.dat[0] & 0xF0) == 0x30]
  assert len(fc_frames) == 4


def test_read_did_tolerates_flat_candata_and_tuples():
  did = 0x31D0
  resp = _sf_response(did, _u16(2400))

  for flat in (
    [CanData(tpms_uds._RX_ID, resp, 0)],
    [(tpms_uds._RX_ID, resp, 0)],
  ):
    calls = {"sent": 0}

    def recv():
      return list(flat) if calls["sent"] else []

    def send(msgs):
      assert isinstance(msgs, list) and isinstance(msgs[0], CanData)
      calls["sent"] += 1

    assert tpms_uds._read_did(recv, send, did, bus=0) == _u16(2400)


def test_read_did_response_pending_then_positive_and_negative_rejection():
  pending = bytes([0x03, 0x7F, 0x22, 0x78, 0x00, 0x00, 0x00, 0x00])
  pos = _sf_response(0x31D0, _u16(2480))
  mock = _MockBus({0x31D0: [pending, pos]})
  assert tpms_uds._read_did(mock.recv, mock.send, 0x31D0, bus=0) == _u16(2480)

  nrc = bytes([0x03, 0x7F, 0x22, 0x31, 0x00, 0x00, 0x00, 0x00])
  mock_nrc = _MockBus({0x31D0: nrc})
  assert tpms_uds._read_did(mock_nrc.recv, mock_nrc.send, 0x31D0, bus=0) is None


def test_query_cusw_tpms_retries_dropped_first_attempt():
  attempts = {"fl": 0, "warn": 0}

  def fl_handler():
    attempts["fl"] += 1
    return None if attempts["fl"] == 1 else _sf_response(0x31D0, _u16(2480))

  def warn_handler():
    attempts["warn"] += 1
    if attempts["warn"] == 1:
      return None
    return ("mf", *_mf_frames(0x40A6, b"\x01" + b"\x00" * 6))

  handlers = {
    0x31D0: fl_handler,
    0x31D1: _sf_response(0x31D1, _u16(2450)),
    0x31D2: _sf_response(0x31D2, _u16(2420)),
    0x31D3: _sf_response(0x31D3, _u16(2500)),
    0x31C6: _sf_response(0x31C6, _u16(2480)),
    0x40A6: warn_handler,
    0x40A7: ("mf", *_mf_frames(0x40A7, b"\x00" + b"\x00" * 6)),
    0x40A8: ("mf", *_mf_frames(0x40A8, b"\x00" + b"\x00" * 6)),
    0x40A9: ("mf", *_mf_frames(0x40A9, b"\x00" + b"\x00" * 6)),
  }
  mock = _MockBus(handlers)
  result = tpms_uds.query_cusw_tpms(mock.recv, mock.send, bus=0)

  assert result is not None
  assert result["flPsi"] == 36.0
  assert result["flLow"] is True
  assert result["warning"] is True
  assert attempts["fl"] == 2
  assert attempts["warn"] == 2


def test_read_did_truncated_and_bad_sn_multiframe_return_none():
  ff, cfs = _mf_frames(0x40A6, b"\x01" + bytes(range(12)))
  assert len(cfs) >= 2

  mock_trunc = _MockBus({0x40A6: ("mf", ff, cfs[:1])})
  assert tpms_uds._read_did(mock_trunc.recv, mock_trunc.send, 0x40A6, bus=0, cf_timeout=0.04) is None

  bad_cf = bytes([0x22]) + cfs[0][1:]  # Expected SN=1, got SN=2
  mock_bad_sn = _MockBus({0x40A6: ("mf", ff, [bad_cf] + cfs[1:])})
  assert tpms_uds._read_did(mock_bad_sn.recv, mock_bad_sn.send, 0x40A6, bus=0, cf_timeout=0.04) is None


def test_read_did_multiframe_sn_wraparound():
  # 115 bytes of payload requires FF (6 bytes) + 16 CFs (SN 1..15, then 0)
  payload = bytes(range(115))
  ff, cfs = _mf_frames(0x40A6, payload)
  assert (cfs[-1][0] & 0x0F) == 0
  mock = _MockBus({0x40A6: ("mf", ff, cfs)})
  assert tpms_uds._read_did(mock.recv, mock.send, 0x40A6, bus=0) == payload


def test_persist_tpms_preserves_existing_keys_atomically(tmp_path, monkeypatch):
  cache_path = tmp_path / "car_last_known_telemetry.json"
  original = {
    "vehicle": {"fuelLevelPercent": 62.5, "odometerMiles": 77100},
    "diagnostics": {"checkEngineLight": False, "dtcCount": 0, "codes": []},
  }
  cache_path.write_text(json.dumps(original))

  replace_calls = []
  real_replace = os.replace

  def spy_replace(src, dst):
    replace_calls.append((src, dst))
    return real_replace(src, dst)

  monkeypatch.setattr(tpms_uds.os, "replace", spy_replace)
  tpms = {"flPsi": 36.0, "frPsi": 35.5, "rlPsi": 34.0, "rrPsi": 36.2, "warning": False, "updatedAt": 1000.0}
  tpms_uds.persist_tpms(tpms, path=str(cache_path))

  expected_tmp = f"{cache_path}.{os.getpid()}.tmp"
  assert replace_calls == [(expected_tmp, str(cache_path))]
  assert not os.path.exists(expected_tmp)

  saved = json.loads(cache_path.read_text())
  assert saved["vehicle"] == original["vehicle"]
  assert saved["diagnostics"] == original["diagnostics"]
  assert saved["tpms"] == tpms


def test_telemetry_save_does_not_clobber_newer_tpms_and_load_is_monotonic(tmp_path, monkeypatch):
  telemetry = _load_telemetry(monkeypatch)
  cache_path = tmp_path / "car_last_known_telemetry.json"
  saved_state = copy.deepcopy(telemetry._telemetry_state)
  monkeypatch.setattr(telemetry, "_LAST_KNOWN_FILE", str(cache_path))

  try:
    # Seed stale TPMS in telemetry's memory (e.g. older galaxy process state).
    telemetry._telemetry_state["tpms"].update({
      "flPsi": 31.0,
      "frPsi": 31.0,
      "rlPsi": 31.0,
      "rrPsi": 31.0,
      "warning": True,
      "updatedAt": 100.0,
    })
    telemetry._telemetry_state["vehicle"]["fuelLevelPercent"] = 55.0

    # card.py writes a newer TPMS snapshot to disk.
    newer_tpms = {
      "flPsi": 36.0,
      "frPsi": 35.8,
      "rlPsi": 35.5,
      "rrPsi": 36.1,
      "flLow": False,
      "frLow": False,
      "rlLow": False,
      "rrLow": False,
      "recommendedPsi": 36.0,
      "warning": False,
      "updatedAt": 200.0,
    }
    tpms_uds.persist_tpms(newer_tpms, path=str(cache_path))

    replace_calls = []
    real_replace = os.replace

    def spy_replace(src, dst):
      replace_calls.append((src, dst))
      return real_replace(src, dst)

    monkeypatch.setattr(telemetry.os, "replace", spy_replace)
    telemetry._save_persisted_state()

    expected_tmp = f"{cache_path}.{os.getpid()}.tmp"
    assert replace_calls == [(expected_tmp, str(cache_path))]
    assert not os.path.exists(expected_tmp)

    on_disk = json.loads(cache_path.read_text())
    assert on_disk["vehicle"]["fuelLevelPercent"] == 55.0
    assert on_disk["tpms"] == newer_tpms
    assert telemetry._telemetry_state["tpms"]["updatedAt"] == 200.0
    assert telemetry._telemetry_state["tpms"]["flPsi"] == 36.0

    # Older snapshot on disk must NOT overwrite newer in-memory TPMS on load.
    stale_disk = {"tpms": {"flPsi": 28.0, "warning": True, "updatedAt": 150.0}}
    cache_path.write_text(json.dumps(stale_disk))
    telemetry._load_persisted_state()
    assert telemetry._telemetry_state["tpms"]["updatedAt"] == 200.0
    assert telemetry._telemetry_state["tpms"]["flPsi"] == 36.0

    # Even newer snapshot on disk MUST update in-memory TPMS on load.
    newest_disk = {"tpms": {"flPsi": 37.0, "warning": False, "updatedAt": 250.0}}
    cache_path.write_text(json.dumps(newest_disk))
    telemetry._load_persisted_state()
    assert telemetry._telemetry_state["tpms"]["updatedAt"] == 250.0
    assert telemetry._telemetry_state["tpms"]["flPsi"] == 37.0
  finally:
    telemetry._telemetry_state.clear()
    telemetry._telemetry_state.update(saved_state)
