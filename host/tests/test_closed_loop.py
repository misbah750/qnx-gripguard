"""End-to-end: light simulator + bridge + the C++ host Guardian. Skipped if it is not built."""
import os

import pytest

from evaluator.runner import run
from scenarios.library import library

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
EXE = os.path.join(ROOT, "build", "gg_guardian_host.exe" if os.name == "nt" else "gg_guardian_host")

pytestmark = pytest.mark.skipif(not os.path.exists(EXE), reason="build the host Guardian first (scripts/build_host.sh)")


@pytest.mark.parametrize("scenario", ["ice_curve", "black_ice_curve", "ice_brake_in_curve"])
def test_gripguard_keeps_control_where_unguarded_planner_does_not(tmp_path, scenario):
    sc = library()[scenario]
    unguarded = run(sc, "none", None, str(tmp_path))
    guarded = run(sc, "gripguard", EXE, str(tmp_path), port=45900 + len(scenario))
    assert unguarded.metrics["loss_of_control"] == 1
    assert guarded.metrics["loss_of_control"] == 0
    assert guarded.metrics["max_abs_sideslip_deg"] < 5.0


def test_dry_road_costs_little(tmp_path):
    sc = library()["dry_curve"]
    unguarded = run(sc, "none", None, str(tmp_path))
    guarded = run(sc, "gripguard", EXE, str(tmp_path), port=45950)
    assert guarded.metrics["loss_of_control"] == 0
    assert guarded.metrics["duration_s"] <= 1.05 * unguarded.metrics["duration_s"]


def test_ground_truth_field_rejected_outside_oracle_mode(tmp_path):
    """A gripguard-mode run must never report the ORACLE evidence (GG-FR-046)."""
    sc = library()["ice_curve"]
    r = run(sc, "gripguard", EXE, str(tmp_path), port=45960)
    assert 4 not in set(r.series["evidence"].astype(int).tolist())


def test_remote_guardian_host_mode(tmp_path):
    """runner.run(..., guardian_host=...) drives an externally started Guardian without spawning one."""
    from evaluator.runner import _start_guardian

    port = 45970
    proc = _start_guardian(EXE, port, str(tmp_path / "ext_decisions.csv"), "gripguard", lockstep=True)
    try:
        r = run(library()["black_ice_curve"], "gripguard", None, str(tmp_path), port=port, guardian_host="127.0.0.1")
        assert r.metrics["loss_of_control"] == 0
        assert r.metrics["status"] == "completed"
    finally:
        proc.wait(timeout=8)
