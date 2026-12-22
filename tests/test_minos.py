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


def _base() -> dict:
    return sim2real.load(ROOT / "examples" / "sim2real" / "humanoid_dynamic_smoke.sim2real.yaml")


def _errors(data: dict, **kw) -> list[str]:
    return sim2real.check(data, **kw)[0]


def test_schemas_are_valid_json_schema():
    from jsonschema import Draft202012Validator
    for p in sorted((ROOT / "spec").glob("*.schema.json")):
        Draft202012Validator.check_schema(json.loads(p.read_text()))


@pytest.mark.parametrize("path", EXAMPLES, ids=lambda p: p.name)
def test_examples_pass(path):
    assert _errors(sim2real.load(path)) == []


def test_there_are_examples():
    assert len(EXAMPLES) >= 2


def test_yaml_keeps_full_precision(tmp_path):
    data = _base()
    data["joints"][0]["position_limit"] = [-0.5235987755982988, 0.5235987755982988]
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
