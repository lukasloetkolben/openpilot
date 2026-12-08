import hashlib
import json
import subprocess
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.modeld import nav_intent
from openpilot.selfdrive.modeld.nav_intent import NONE, TURN_LEFT, TURN_RIGHT, NavIntent, Pulser, from_blinker, from_maneuver, from_route


def maneuver(distance, mtype="turn", modifier="left"):
  return NS(distance=distance, type=mtype, modifier=modifier)


class TestFromManeuver:
  def test_turns_within_distance(self):
    assert from_maneuver("turn", "left", 30) == TURN_LEFT
    assert from_maneuver("turn", "sharp right", 0) == TURN_RIGHT
    assert from_maneuver("end of road", "right", 59) == TURN_RIGHT

  def test_too_far_or_passed(self):
    assert from_maneuver("turn", "left", 61) == NONE
    assert from_maneuver("turn", "left", -1) == NONE

  def test_slight_bend_along_road_is_no_turn(self):
    for mtype in ("continue", "new name", "fork"):
      assert from_maneuver(mtype, "slight left", 20) == NONE
      assert from_maneuver(mtype, "slight right", 20) == NONE
    assert from_maneuver("turn", "slight left", 20) == TURN_LEFT

  def test_other_types(self):
    for mtype in ("depart", "arrive", "merge", "on ramp", "roundabout"):
      assert from_maneuver(mtype, "left", 10) == NONE
    assert from_maneuver("turn", "straight", 10) == NONE


class TestFromRoute:
  def test_next_maneuver_moved_by_travel(self):
    route = [maneuver(80, modifier="right")]
    assert from_route(route, 0) == NONE
    assert from_route(route, 25) == TURN_RIGHT

  def test_skips_depart_and_passed(self):
    route = [maneuver(0, "depart", "right"), maneuver(-5), maneuver(40, modifier="right")]
    assert from_route(route, 0) == TURN_RIGHT

  def test_only_the_next_maneuver_counts(self):
    # a far straight step hides a turn behind it, as in training
    assert from_route([maneuver(100, modifier="straight"), maneuver(110)], 50) == NONE

  def test_empty(self):
    assert from_route([], 0) == NONE


class TestFromBlinker:
  def test_junction_speed(self):
    assert from_blinker(True, False, 5.0, False) == TURN_LEFT
    assert from_blinker(False, True, 5.0, False) == TURN_RIGHT

  def test_lane_change_or_fast_or_hazards(self):
    assert from_blinker(True, False, 5.0, True) == NONE
    assert from_blinker(True, False, 9.0, False) == NONE
    assert from_blinker(True, True, 5.0, False) == NONE


class TestPulser:
  def test_rising_edge_and_repulse(self):
    p = Pulser(hz=20)
    out = [p(TURN_LEFT)[TURN_LEFT] for _ in range(201)]
    assert np.flatnonzero(out).tolist() == [0, 100, 200]

  def test_switch_direction_pulses_at_once(self):
    p = Pulser(hz=20)
    p(TURN_LEFT)
    p(TURN_LEFT)
    assert p(TURN_RIGHT)[TURN_RIGHT] == 1

  def test_none_sends_nothing(self):
    p = Pulser(hz=20)
    assert not p(NONE).any()
    p(TURN_LEFT)
    assert not p(NONE).any()
    assert p(TURN_LEFT)[TURN_LEFT] == 1


class TestNavIntent:
  car = NS(leftBlinker=False, rightBlinker=True)

  def test_blinker_wins_over_route(self):
    nav = NS(allManeuvers=[maneuver(30, modifier="left")])
    assert NavIntent().update(nav, 0.5, self.car, 5.0, False)[TURN_RIGHT] == 1
    # also where the route has no turn ahead
    assert NavIntent().update(NS(allManeuvers=[maneuver(500)]), 0.5, self.car, 5.0, False)[TURN_RIGHT] == 1

  def test_route_without_turn_blinker(self):
    # no blinker, one above junction speed (a lane change) or during a lane change: the route's turn
    nav = NS(allManeuvers=[maneuver(30, modifier="left")])
    off = NS(leftBlinker=False, rightBlinker=False)
    assert NavIntent().update(nav, 0.5, off, 5.0, False)[TURN_LEFT] == 1
    assert NavIntent().update(nav, 0.5, self.car, nav_intent.BLINKER_MAX_SPEED + 1, False)[TURN_LEFT] == 1
    assert NavIntent().update(nav, 0.5, self.car, 5.0, True)[TURN_LEFT] == 1

  def test_blinker_then_route(self):
    # the blinker cancels in the turn, the route's next turn the other way pulses at once
    ni = NavIntent()
    nav = NS(allManeuvers=[maneuver(30, modifier="left")])
    assert ni.update(nav, 0.5, self.car, 5.0, False)[TURN_RIGHT] == 1
    assert ni.update(nav, 0.5, NS(leftBlinker=False, rightBlinker=False), 5.0, False)[TURN_LEFT] == 1

  def test_stale_route_falls_back_to_blinker(self):
    ni = NavIntent()
    nav = NS(allManeuvers=[maneuver(30, modifier="left")])
    assert ni.update(nav, nav_intent.NAV_TIMEOUT + 1, self.car, 5.0, False)[TURN_RIGHT] == 1
    assert NavIntent().update(nav, None, self.car, 5.0, False)[TURN_RIGHT] == 1

  def test_no_route_no_blinker(self):
    ni = NavIntent()
    car = NS(leftBlinker=False, rightBlinker=False)
    assert not ni.update(NS(allManeuvers=[]), 0.1, car, 5.0, False).any()


class TestTunedModelState:
  def test_pending_and_installed(self, tmp_path, monkeypatch):
    from openpilot.selfdrive.modeld import tuned_model as tm
    pkl, info = tmp_path / "big.pkl", tmp_path / "big.pkl.info"
    monkeypatch.setattr(tm, "TUNED_ONNX", tmp_path / "tuned.onnx")
    monkeypatch.setattr(tm, "TUNED_SHA", tmp_path / "tuned.onnx.sha256")
    monkeypatch.setattr(tm, "BIG_PKL", pkl)
    monkeypatch.setattr(tm, "INFO", info)
    pkl.write_bytes(b"x" * 10)

    assert not tm.pending() and not tm.installed()  # nothing dropped in
    tm.TUNED_ONNX.write_bytes(b"onnx")
    tm.TUNED_SHA.write_text("abc  tuned.onnx\n")
    assert tm.pending() and not tm.installed()
    info.write_text("abc 10\n")
    assert tm.installed() and not tm.pending()
    pkl.write_bytes(b"y" * 11)  # a branch switch put the stock pkl back
    assert tm.pending()
    info.write_text("old 11\n")  # a new tuned onnx was dropped in
    assert tm.pending()


class TestBundledModel:
  PKL = b"compiled tuned model " * 1000

  def setup(self, tmp_path, monkeypatch, tinygrad="abc"):
    from openpilot.selfdrive.modeld import tuned_model as tm
    src = tmp_path / "release.pkl"
    src.write_bytes(self.PKL)
    for name in ("TUNED_ONNX", "TUNED_SHA", "TUNED_CFG"):
      monkeypatch.setattr(tm, name, tmp_path / "opft" / getattr(tm, name).name)
    monkeypatch.setattr(tm, "TUNED_DIR", tmp_path / "opft")
    monkeypatch.setattr(tm, "BIG_PKL", tmp_path / "big.pkl")
    monkeypatch.setattr(tm, "INFO", tmp_path / "big.pkl.info")
    monkeypatch.setattr(tm, "BUNDLED", tmp_path / "tuned_model.json")
    monkeypatch.setattr(tm, "_tinygrad_commit", lambda: "abc")
    monkeypatch.setattr(tm.HARDWARE, "get_network_type", lambda: tm.log.DeviceState.NetworkType.wifi)
    tm.BIG_PKL.write_bytes(b"stock")
    self.manifest = {"name": "t", "url": src.as_uri(), "sha256": hashlib.sha256(self.PKL).hexdigest(), "size": len(self.PKL),
                     "tinygrad": tinygrad, "wide_focal": 305.0}
    tm.BUNDLED.write_text(json.dumps(self.manifest))
    return tm, src

  def test_downloads_then_installs_offroad(self, tmp_path, monkeypatch):
    tm, src = self.setup(tmp_path, monkeypatch)
    assert tm.bundled_pending() and not tm.pending() and not tm.installed()
    assert tm.install_bundled(lambda: False) == "waiting for the car to be off"
    assert tm.BIG_PKL.read_bytes() == b"stock" and not tm.installed()
    src.unlink()  # the download is kept
    assert tm.install_bundled(lambda: True) == "installed"
    assert tm.BIG_PKL.read_bytes() == self.PKL and tm.installed() and not tm.bundled_pending()
    assert tm.wide_focal() == 305.0
    # an update puts the stock pkl back: swapped in again without the network
    tm.BIG_PKL.write_bytes(b"stock")
    tm.INFO.unlink()
    monkeypatch.setattr(tm.HARDWARE, "get_network_type", lambda: tm.log.DeviceState.NetworkType.none)
    assert tm.bundled_pending() and tm.install_bundled(lambda: True) == "installed" and tm.installed()

  def test_waits_for_unmetered_network(self, tmp_path, monkeypatch):
    tm, _ = self.setup(tmp_path, monkeypatch)
    monkeypatch.setattr(tm.HARDWARE, "get_network_type", lambda: tm.log.DeviceState.NetworkType.cell4G)
    monkeypatch.setattr(tm.HARDWARE, "get_network_metered", lambda network: True)
    assert tm.install_bundled(lambda: True) == "waiting for Wi-Fi" and not tm.installed()

  def test_wrong_checksum_is_not_installed(self, tmp_path, monkeypatch):
    tm, src = self.setup(tmp_path, monkeypatch)
    src.write_bytes(self.PKL[:-1] + b"x")
    with pytest.raises(ValueError):
      tm.install_bundled(lambda: True)
    assert tm.BIG_PKL.read_bytes() == b"stock" and not tm.installed() and not list(tm.TUNED_DIR.glob("bundled_*"))

  def test_resumes_a_partial_download(self, tmp_path, monkeypatch):
    tm, _ = self.setup(tmp_path, monkeypatch)
    tm.TUNED_DIR.mkdir()
    (tm.TUNED_DIR / f"bundled_{self.manifest['sha256'][:16]}.pkl.part").write_bytes(self.PKL[:100])
    (tm.TUNED_DIR / "bundled_0123456789abcdef.pkl").write_bytes(b"an earlier model")
    assert tm.install_bundled(lambda: True) == "installed" and tm.BIG_PKL.read_bytes() == self.PKL
    assert [f.name for f in tm.TUNED_DIR.glob("bundled_*")] == [f"bundled_{self.manifest['sha256'][:16]}.pkl"]

  def test_other_tinygrad_or_dropped_onnx_wins(self, tmp_path, monkeypatch):
    tm, _ = self.setup(tmp_path, monkeypatch, tinygrad="other")
    assert not tm.bundled_pending() and not tm.installed() and tm.wide_focal() == tm.sbigmodel_fl
    tm, _ = self.setup(tmp_path, monkeypatch)
    tm.TUNED_DIR.mkdir(exist_ok=True)
    tm.TUNED_ONNX.write_bytes(b"onnx")
    tm.TUNED_SHA.write_text("abc  tuned.onnx\n")
    assert tm.pending() and not tm.bundled_pending()

  def test_install_by_hand_before_the_first_build(self, tmp_path, monkeypatch):
    tm, _ = self.setup(tmp_path, monkeypatch)
    monkeypatch.setattr(tm, "Params", None)  # libparams_c is built at the first start
    assert tm.install_now() == 0
    assert tm.BIG_PKL.read_bytes() == self.PKL and tm.installed()

  def test_branch_model_is_for_this_tinygrad(self):
    # a tinygrad bump needs the model compiled again (tools/publish_tuned_model.py), else nobody gets it
    from openpilot.selfdrive.modeld import tuned_model as tm
    if not tm.BUNDLED.is_file():
      pytest.skip("the branch has no compiled model")
    try:
      commit = subprocess.run(["git", "rev-parse", "HEAD:tinygrad_repo"], cwd=tm.BASEDIR, capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
      pytest.skip("not a git checkout")
    assert json.loads(tm.BUNDLED.read_text())["tinygrad"] == commit
