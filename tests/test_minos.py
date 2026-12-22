"""minos's own tests.  uv run --with pytest --with jsonschema --with pyyaml pytest -q

Set DAEDALUS=<a Daedalus checkout> to also validate its robot specs (CI does this).
"""
from __future__ import annotations

import copy
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "spec"))
import sim2real  # noqa: E402

EXAMPLES = sorted((ROOT / "examples" / "sim2real").glob("*.sim2real.yaml"))


GAIN_RULE = ("outside the MIT range", "beyond the MIT t_ff", "outside p_des", "past p_des", "beyond v_des")


def _example() -> dict:
    return sim2real.load(ROOT / "examples" / "sim2real" / "humanoid_dynamic_smoke.sim2real.yaml")


def _base() -> dict:
    """The smoke example with its gains brought inside the MIT ranges (synthetic: a test fixture, not a real export)."""
    d = _example()
    for j in d["joints"] + d.get("held_joints", []):
        j["kp"], j["kd"] = min(j["kp"], 500.0), min(j["kd"], 5.0)
    return d


def _errors(data: dict, **kw) -> list[str]:
    return sim2real.check(data, **kw)[0]


def test_schemas_are_valid_json_schema():
    from jsonschema import Draft202012Validator
    for p in sorted((ROOT / "spec").glob("*.schema.json")):
        Draft202012Validator.check_schema(json.loads(p.read_text()))


@pytest.mark.parametrize("path", EXAMPLES, ids=lambda p: p.name)
def test_examples_fail_only_the_gains_rule(path):
    """The two real exports were trained with kp up to 800 and kd up to 12, above MyActuator's MIT ranges (kp <= 500,
    kd <= 5). Expected: the gains rule rejects them and nothing else does. Retraining inside the limits fixes it."""
    errs = _errors(sim2real.load(path))
    assert errs and all(any(g in e for g in GAIN_RULE) for e in errs), errs
    assert any("kp 800" in e for e in errs) and any("kd 12" in e for e in errs)


def test_base_fixture_passes():
    assert _errors(_base()) == []


@pytest.mark.parametrize("field, value, expect", [
    ("kp", 500.0001, "kp 500"), ("kd", 5.5, "kd 5.5"), ("feedforward_limit", 24.5, "feedforward_limit 24.5"),
    ("default_position", 13.0, "outside p_des"), ("position_limit", [-13.0, 1.0], "past p_des"),
    ("velocity_limit", 46.0, "beyond v_des"),
])
def test_gains_rule_rejects(field, value, expect):
    d = _base()
    d["joints"][0][field] = value
    if field == "default_position":
        d["joints"][0]["position_limit"] = None
    errs = _errors(d)
    assert any(expect in e for e in errs), errs


def test_gains_rule_edges_pass():
    d = _base()
    j = d["joints"][0]
    j.update(kp=500.0, kd=5.0, feedforward_limit=24.0, velocity_limit=45.0)
    assert _errors(d) == []


def test_gains_rule_skips_non_mit_joints():
    d = _example()
    for j in d["joints"] + d.get("held_joints", []):
        j["motor_interface"] = "other"
    assert _errors(d) == []


def test_gains_rule_uses_the_catalog():
    d = _example()
    spec = _mini_spec(d)
    for sj in spec["joints"]:
        sj["actuator"] = "servo" if sj["name"].startswith(("wrist", "neck")) else "rmd"
    catalog = {"actuators": [{"id": "rmd", "vendor": "MyActuator"}, {"id": "servo", "vendor": "Feetech"}]}
    errs, warns = sim2real.check(d, spec=spec, catalog=catalog)
    assert any("knee_left: kp 800" in e for e in errs)
    assert not any(w.startswith(("wrist", "neck")) and "velocity_limit" in w for w in warns)
    for sj in spec["joints"]:
        sj["actuator"] = "servo"
    assert sim2real.check(d, spec=spec, catalog=catalog)[0] == []


def test_per_model_ranges_take_over(monkeypatch, tmp_path):
    limits = json.loads((ROOT / "spec" / "motor_limits.json").read_text())
    limits["models"]["myactuator-x10-200"]["ranges"] = {"kp": {"min": 0.0, "max": 100.0}}
    f = tmp_path / "motor_limits.json"
    f.write_text(json.dumps(limits))
    monkeypatch.setattr(sim2real, "MOTOR_LIMITS", f)
    d = _base()
    spec = _mini_spec(d)
    for sj in spec["joints"]:
        sj["actuator"] = "myactuator-x10-200" if sj["name"] == "knee_left" else "myactuator-x8-120"
    errs = sim2real.check(d, spec=spec)[0]
    assert any("knee_left: kp 500 is outside the MIT range 0..100" in e for e in errs), errs
    assert not any(e.startswith("knee_right") for e in errs)
    assert _errors(d) == []  # without --spec the model is unknown: the interface ranges apply


def test_motor_limits_cite_sources():
    m = json.loads((ROOT / "spec" / "motor_limits.json").read_text())["interfaces"]["myactuator_mit"]
    assert m["ranges"]["kp"]["max"] == 500 and m["ranges"]["kd"]["max"] == 5 and m["ranges"]["t_ff"]["max"] == 24
    assert m["ranges"]["p_des"]["max"] == 12.5 and m["ranges"]["v_des"]["max"] == 45
    assert len(m["sources"]) == 4 and any("V4.4" in s for s in m["sources"])
    assert any("kp" in q and "kd" in q for q in m["open_questions"]) and any("Max Torque" in q for q in m["open_questions"])
    models = json.loads((ROOT / "spec" / "motor_limits.json").read_text())["models"]
    assert models["myactuator-x10-200"]["peak_torque_nm"] == 170 and models["myactuator-rh-25"]["peak_torque_nm"] == 157


def test_there_are_examples():
    assert len(EXAMPLES) >= 2


def test_yaml_keeps_full_precision(tmp_path):
    data = _base()
    data["joints"][0]["position_limit"] = [-0.5235987755982988, 0.5235987755982988]
    data["joints"][0]["velocity_limit"] = 7.75
    src = tmp_path / "c.json"
    src.write_text(json.dumps(data))
    dst = tmp_path / "sim2real.yaml"
    subprocess.run(["uv", "run", "-q", str(ROOT / "tools" / "contract_to_yaml.py"), str(src), str(dst)], check=True)
    assert yaml.safe_load(dst.read_text()) == data
    errs, warns = sim2real.check(sim2real.load(dst))
    assert errs == [] and not any(data["joints"][0]["name"] + ": position_limit" in w for w in warns)


def test_rounded_limit_is_a_warning_and_strict_fails(tmp_path):
    data = _base()
    errs, warns = sim2real.check(data)
    assert errs == [] and any("looks rounded" in w for w in warns)
    p = tmp_path / "c.json"
    p.write_text(json.dumps(data))
    assert sim2real.main([str(p)]) == 0
    assert sim2real.main([str(p), "--strict"]) == 1


@pytest.mark.parametrize("break_it, expect", [
    (lambda d: d.update(format="k1.sim2real"), "format"),
    (lambda d: d.update(version=2), "version"),
    (lambda d: d["observation"].update(frame_size=48), "add up to"),
    (lambda d: d["observation"].update(history=5), "frame_size 47 x history 5"),
    (lambda d: d["onnx"].update(input_size=48), "input_size"),
    (lambda d: d["action"].update(size=11), "action size"),
    (lambda d: d["joints"][1].update(name=d["joints"][0]["name"]), "duplicate joint names"),
    (lambda d: d["joints"][3].update(default_position=3.0), "outside"),
    (lambda d: d["joints"][0].update(kp=-1.0), "kp"),
    (lambda d: d["joints"][0].update(effort_limit=0.0), "effort_limit"),
    (lambda d: d["joints"][0].update(position_limit=[1.0, -1.0]), "lower, upper"),
    (lambda d: d["joints"][0].update(kd=float("nan")), "not finite"),
    (lambda d: d["observation"]["terms"].append({"name": "base_linear_velocity", "size": 3, "scale": 1.0}), "terms"),
    (lambda d: d["observation"]["terms"][3].update(size=11), "joint_position has size 11"),
    (lambda d: d["observation"]["terms"][2].pop("ranges"), "ranges"),
    (lambda d: d["timing"].update(policy_dt=0.0123), "whole number of physics steps"),
    (lambda d: d["timing"].update(policy_dt=0.001), "shorter than physics_dt"),
    (lambda d: d["joints"][0].update(stiffness=1.0), "Additional properties"),
])
def test_broken_contracts_fail(break_it, expect):
    data = copy.deepcopy(_base())
    break_it(data)
    errs = _errors(data)
    assert errs, "the broken contract passed"
    assert any(expect in e for e in errs), errs


def _mini_spec(contract: dict) -> dict:
    joints = [{"name": j["name"], "type": "revolute", "limits_deg": [-180, 180]}
              for j in contract["joints"] + contract.get("held_joints", [])]
    return {"id": contract["robot"], "joints": joints}


def test_spec_cross_check():
    data = _base()
    spec = _mini_spec(data)
    assert _errors(data, spec=spec) == []
    spec["joints"] = [j for j in spec["joints"] if j["name"] != "knee_left"]
    assert any("knee_left: not a joint" in e for e in _errors(data, spec=spec))
    spec = _mini_spec(data)
    next(j for j in spec["joints"] if j["name"] == "knee_left")["limits_deg"] = [0, 90]
    assert any("goes past the spec" in e for e in _errors(data, spec=spec))
    spec = _mini_spec(data)
    spec["id"] = "humanoid_streamlined"
    assert any("contract is for robot" in e for e in _errors(data, spec=spec))


def test_onnx_missing_is_an_error(tmp_path):
    data = _base()
    errs = _errors(data, folder=tmp_path, check_onnx=True)
    assert any("missing" in e for e in errs)


def test_validate_needs_a_daedalus_root(tmp_path):
    r = subprocess.run(["uv", "run", "-q", str(ROOT / "spec" / "validate.py"), "--root", str(tmp_path)],
                       capture_output=True, text=True)
    assert r.returncode != 0 and "actuators/catalog.json" in r.stderr


@pytest.mark.skipif(not os.environ.get("DAEDALUS"), reason="set DAEDALUS=<Daedalus checkout>")
def test_daedalus_specs_validate():
    r = subprocess.run(["uv", "run", "-q", str(ROOT / "spec" / "validate.py"), "--root", os.environ["DAEDALUS"]],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    assert r.stdout.strip().endswith("OK")


# ------------------------------------------------------------------ linkage motors (minos 0.4.0)

def _rsu(kp=390.0, kd=4.83, **extra) -> list[dict]:
    """Two crank motors driving the left ankle (numbers like Daedalus's worst case for humanoid_streamlined)."""
    joints = ["ankle_pitch_left", "ankle_roll_left"]
    return [dict(name=f"ankle_crank_left_{s}", actuator="myactuator-x8-120", motor_interface="myactuator_mit",
                 joints=joints, kp_max=kp, kd_max=kd, method="J^-T K J^-1, max over the joint range", **extra)
            for s in ("a", "b")]


def _stiff_ankle() -> dict:
    """_base() with the left ankle over the limit in joint space, as humanoid_streamlined's ankle gains are."""
    d = _base()
    for j in d["joints"]:
        if j["name"] == "ankle_pitch_left":
            j.update(kp=600.0, kd=7.5)
        if j["name"] == "ankle_roll_left":
            j.update(kd=5.5)
    return d


def test_linkage_section_passes_when_the_cranks_are_inside():
    d = _stiff_ankle()
    d["actuators"] = _rsu()
    assert _errors(d) == []
    assert sim2real.check_motor_limits(d)[0] == []


def test_missing_linkage_section_keeps_the_joint_space_check():
    errs = _errors(_stiff_ankle())
    assert any("ankle_pitch_left: kp 600" in e for e in errs)
    assert any("ankle_pitch_left: kd 7.5" in e for e in errs)
    assert any("ankle_roll_left: kd 5.5" in e for e in errs)


@pytest.mark.parametrize("kw, expect", [
    (dict(kp=520.0), "actuator ankle_crank_left_a: kp 520"),
    (dict(kd=5.2), "actuator ankle_crank_left_b: kd 5.2"),
    (dict(feedforward_limit=30.0), "actuator ankle_crank_left_a: feedforward_limit 30"),
])
def test_over_limit_crank_fails(kw, expect):
    d = _stiff_ankle()
    d["actuators"] = _rsu(**kw)
    errs = _errors(d)
    assert any(expect in e for e in errs), errs
    assert errs == sim2real.check_motor_limits(d)[0]  # every error here is a gains-rule error


def test_linkage_only_covers_its_own_joints():
    d = _stiff_ankle()
    d["joints"][0]["kp"] = 700.0  # hip_yaw_left, not driven by the cranks
    d["actuators"] = _rsu()
    errs = _errors(d)
    assert errs == [f"{d['joints'][0]['name']}: kp 700 is outside the MIT range 0..500"]


def test_linkage_keeps_joint_space_position_and_velocity_checks():
    d = _stiff_ankle()
    next(j for j in d["joints"] if j["name"] == "ankle_pitch_left")["velocity_limit"] = 50.0
    d["actuators"] = _rsu()
    assert any("ankle_pitch_left: velocity_limit 50" in e for e in _errors(d))


def test_linkage_shape_errors():
    d = _stiff_ankle()
    d["actuators"] = _rsu()
    d["actuators"][1]["name"] = d["actuators"][0]["name"]
    d["actuators"][0]["joints"] = ["ankle_pitch_left", "toe_left"]
    errs = _errors(d)
    assert any("duplicate actuator names" in e for e in errs)
    assert any("toe_left" in e and "not joints of this contract" in e for e in errs)
    bad = _stiff_ankle()
    bad["actuators"] = [{"name": "crank", "motor_interface": "myactuator_mit", "joints": [], "kp_max": 1, "kd_max": 1}]
    assert _errors(bad), "an actuator with no joints passed the schema"
