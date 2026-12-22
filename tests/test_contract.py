"""Tests for minos.contract, the policy contract loader (moved from Daedalus deploy/tests/test_deploy.py).

    uv run --python 3.12 --with pytest --with onnx --with onnxruntime --with numpy pytest -q tests/test_contract.py

No ONNX file is committed: each test writes a tiny float32 graph (obs -> Gemm -> Tanh -> action) of the contract's
sizes, so the checks run against a real ONNX file and a real onnxruntime session.
"""
from __future__ import annotations

import copy
import hashlib
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from minos.contract import ContractError, check, load  # noqa: E402

FIX = Path(__file__).resolve().parent / "fixtures" / "humanoid_streamlined_smoke" / "policy_contract.json"


def write_onnx(path: Path, n_in: int, n_out: int, inp: str = "obs", out: str = "action") -> str:
    """A tiny policy graph [1, n_in] -> [1, n_out]; returns its sha256."""
    np = pytest.importorskip("numpy")
    onnx = pytest.importorskip("onnx")
    from onnx import TensorProto, helper, numpy_helper

    w = numpy_helper.from_array(np.full((n_in, n_out), 0.01, np.float32), "W")
    b = numpy_helper.from_array(np.zeros(n_out, np.float32), "B")
    graph = helper.make_graph(
        [helper.make_node("Gemm", [inp, "W", "B"], ["pre"]), helper.make_node("Tanh", ["pre"], [out])],
        "tiny_policy",
        [helper.make_tensor_value_info(inp, TensorProto.FLOAT, [1, n_in])],
        [helper.make_tensor_value_info(out, TensorProto.FLOAT, [1, n_out])],
        initializer=[w, b],
    )
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 17)])
    model.ir_version = 8
    onnx.checker.check_model(model)
    path.write_bytes(model.SerializeToString())
    return hashlib.sha256(path.read_bytes()).hexdigest()


def contract_dict() -> dict:
    return json.loads(FIX.read_text())


@pytest.fixture
def export(tmp_path):
    """A folder holding policy_contract.json and a matching tiny policy.onnx."""
    d = contract_dict()
    d["onnx"]["sha256"] = write_onnx(tmp_path / "policy.onnx", d["onnx"]["input_size"], d["onnx"]["output_size"])
    (tmp_path / "policy_contract.json").write_text(json.dumps(d))
    return tmp_path


def test_fixture_loads(export):
    pytest.importorskip("onnxruntime")
    c = load(export)
    assert c.n == 12 and c.data["observation"]["size"] == 47
    assert all(j["position_limit"] for j in c.data["joints"])
    assert c.policy_dt == 0.02 and len(c.held_joint_names) == 19
    s = c.onnx_session()
    assert [i.name for i in s.get_inputs()] == ["obs"]


def test_name_matching(export):
    c = load(export, check_onnx=False)
    names = list(reversed(c.joint_names)) + ["extra"]
    idx = c.index_in(names)
    assert [names[i] for i in idx] == c.joint_names
    with pytest.raises(ContractError):
        c.index_in(c.joint_names[:-1])


@pytest.mark.parametrize("breakage, expect", [
    (lambda d: d["observation"].update(history=2), "observation size"),
    (lambda d: d["joints"][0].update(default_position=9.0), "outside"),
    (lambda d: d["joints"][1].update(name=d["joints"][0]["name"]), "duplicate"),
    (lambda d: d["onnx"].update(sha256="0" * 64), "sha256"),
    (lambda d: d["observation"]["terms"].append({"name": "camera", "size": 0}), "unknown observation"),
    (lambda d: d["joints"][2].update(kp=float("nan")), "not finite"),
    (lambda d: d.update(version=99), "not supported"),
], ids=["history_size", "default_outside_range", "duplicate_joint", "sha256", "unknown_term", "nonfinite_kp",
        "version"])
def test_contract_rejects(export, breakage, expect):
    d = json.loads((export / "policy_contract.json").read_text())
    assert check(d, export) == []  # the unbroken export passes first
    breakage(d)
    errs = check(d, export)
    assert any(expect in e for e in errs), errs


def test_load_raises_with_every_problem(export):
    d = json.loads((export / "policy_contract.json").read_text())
    d["joints"][1]["name"] = d["joints"][0]["name"]
    d["observation"]["history"] = 2
    (export / "policy_contract.json").write_text(json.dumps(d))
    with pytest.raises(ContractError) as e:
        load(export, check_onnx=False)
    assert "duplicate" in str(e.value) and "observation size" in str(e.value)


def test_onnx_shape_mismatch_caught(export):
    pytest.importorskip("onnxruntime")
    d2 = copy.deepcopy(json.loads((export / "policy_contract.json").read_text()))
    d2["onnx"]["input_size"] = 48
    d2["observation"]["size"] = 48
    d2["observation"]["frame_size"] = 48
    d2["observation"]["terms"][-1]["size"] = 3
    assert any("graph shapes" in e for e in check(d2, export))


def test_onnx_names_checked(export):
    pytest.importorskip("onnxruntime")
    d = json.loads((export / "policy_contract.json").read_text())
    d["onnx"]["sha256"] = write_onnx(export / "policy.onnx", 47, 12, inp="input", out="output")
    assert any("graph names" in e for e in check(d, export))


def test_missing_onnx(tmp_path):
    d = contract_dict()
    assert any("missing" in e for e in check(d, tmp_path))


def test_fixture_matches_the_minos_schema():
    """The loader and spec/sim2real.py describe the same document: the fixture passes the schema and shape checks
    (the gains rule is a separate, stricter check and is not part of loading)."""
    sys.path.insert(0, str(ROOT / "spec"))
    import sim2real

    errs, _ = sim2real.check(contract_dict())
    assert all(any(g in e for g in ("MIT range", "t_ff", "p_des", "v_des")) for e in errs), errs


def test_loader_accepts_a_linkage_section(export):
    d = json.loads((export / "policy_contract.json").read_text())
    d["actuators"] = [{"name": "ankle_crank_left_a", "motor_interface": "myactuator_mit",
                       "joints": ["ankle_pitch_left", "ankle_roll_left"], "kp_max": 390.0, "kd_max": 4.83}]
    (export / "policy_contract.json").write_text(json.dumps(d))
    assert load(export, check_onnx=False).n == 12
