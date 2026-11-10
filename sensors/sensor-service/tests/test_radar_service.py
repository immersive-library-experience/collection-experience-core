import json
import math

import pytest

from collectionkit_sensors.ld2450 import Target, format_mac
from collectionkit_sensors.radar_service import (RadarService, Telemetry, install_name, parse_config,
                                                 resolve_install)

CFG = {
    "radars": [{"name": "links", "id": "EC-E6-89-71-5B-C1", "port": "COM3", "x": 0.0, "y": 0.0},
               {"name": "rechts", "id": "fa:1a:b5:3a:a9:c3", "x": 1.56, "y": 0.0}],
    "zone": {"halfWidth": 1.2, "yMin": 0.3, "yMax": 2.5},
    "osc": "127.0.0.1:7401",
}


def test_mac_from_the_ack_payload():
    assert format_mac(bytes.fromhex("ece689715bc1")) == "ec:e6:89:71:5b:c1"
    assert format_mac(None) is None and format_mac(b"\x01\x02") is None


def test_config_normalises_ids_and_needs_two_radars():
    cfg = parse_config(CFG)
    assert [r.id for r in cfg.radars] == ["ec:e6:89:71:5b:c1", "fa:1a:b5:3a:a9:c3"]
    assert cfg.zone == (1.2, 0.3, 2.5) and cfg.osc == [("127.0.0.1", 7401)] and cfg.view_port == 7411
    with pytest.raises(ValueError):
        parse_config({"radars": [CFG["radars"][0]]})


def test_installation_by_the_lidar_rules(tmp_path):
    assert install_name(tmp_path / "radar.42.json") == "42"
    assert install_name(tmp_path / "radar.mask.json") is None and install_name(tmp_path / "lidar.42.json") is None
    for n in ("42", "etalage"):
        (tmp_path / f"radar.{n}.json").write_text("{}")
    name, _, _, warning = resolve_install(tmp_path, None)
    assert name == "etalage" and warning                      # two, no marker: production, with a warning
    (tmp_path / "active.install").write_text("# this desk\n42\n", encoding="utf-8-sig")   # BOM, as set-install.ps1 writes it
    assert resolve_install(tmp_path, None)[0] == "42"
    assert resolve_install(tmp_path, "ETALAGE")[0] == "etalage"
    with pytest.raises(ValueError):
        resolve_install(tmp_path, "zaal")


class FakeReader:
    """An LD2450 on a port, reporting the person at `person` by range (bearing straight ahead)."""
    at = {"COM3": 0.0, "COM4": 1.56}
    person = (0.5, 2.0)
    silent: set = set()
    clock = 0.0                                          # the test's clock: frames are stamped with it

    def __init__(self, port, baud=256000):
        self.port, self.n, self.closed = port, 0, False

    def latest(self):
        if self.port in FakeReader.silent:
            return [None, None, None], 0.0, self.n
        self.n += 1
        r = math.hypot(self.person[0] - self.at[self.port], self.person[1])
        return [Target(0.0, r, 0.0, 0), None, None], FakeReader.clock, self.n

    def close(self):
        self.closed = True


class FakeOsc:
    def __init__(self):
        self.sent, self.msgs = 0, []

    def send(self, msgs, now=None):
        self.msgs += msgs; self.sent += len(msgs)


def test_service_finds_radars_by_id_and_emits_the_contract(tmp_path):
    ports = {"ec:e6:89:71:5b:c1": "COM3", "fa:1a:b5:3a:a9:c3": "COM4"}
    osc, tel = FakeOsc(), Telemetry(str(tmp_path), "radar")
    svc = RadarService(parse_config(CFG), "42", scanner=lambda baud, skip: dict(ports), open_reader=FakeReader,
                       osc=osc, telemetry=tel)
    for k in range(15):
        FakeReader.clock = 100.0 + k * 0.1
        svc.step(FakeReader.clock)
    assert [l.port for l in svc.links] == ["COM3", "COM4"]
    pos = [a for addr, a in osc.msgs if addr == "/person/0/pos"]
    assert pos and math.isclose(pos[-1][0], 0.5 - 0.78, abs_tol=0.03) and math.isclose(pos[-1][1], 2.0, abs_tol=0.03)
    assert ("/engage/state", ["engaged"]) in osc.msgs
    assert any(addr == "/sensors/heartbeat" for addr, _ in osc.msgs)
    rows = [json.loads(l) for f in tmp_path.glob("telemetry-radar-*.jsonl") for l in f.read_text().splitlines()]
    assert rows and rows[0]["event"] == "heartbeat" and rows[0]["data"]["radars_alive"] == 2
    st = svc.state(FakeReader.clock)
    assert len(st["radars"]) == 2 and st["persons"][0]["slot"] == 0


def test_a_silent_radar_raises_one_alarm(tmp_path):
    ports = {"ec:e6:89:71:5b:c1": "COM3", "fa:1a:b5:3a:a9:c3": "COM4"}
    FakeReader.silent = {"COM4"}
    try:
        svc = RadarService(parse_config(CFG), "42", scanner=lambda baud, skip: {m: p for m, p in ports.items() if p not in skip},
                           open_reader=FakeReader, osc=FakeOsc(), telemetry=Telemetry(str(tmp_path), "radar"))
        for k in range(0, 1300, 10):
            FakeReader.clock = 1000.0 + k * 0.1
            svc.step(FakeReader.clock)                  # 130 s
    finally:
        FakeReader.silent = set()
    alarms = [json.loads(l) for f in tmp_path.glob("alarms-*.jsonl") for l in f.read_text().splitlines()]
    assert [a["event"] for a in alarms] == ["sensor_dead"] and alarms[0]["data"]["radar"] == "rechts"
    assert svc.links[1].reconnects >= 1                 # it was looked for again


def test_switching_quick_edit_off_never_throws():
    from collectionkit_sensors.radar_service import disable_quick_edit
    # under pytest there is no console of our own (or it is not ours to change): a bool, no exception
    assert disable_quick_edit() in (True, False)
