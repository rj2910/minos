# /// script
# requires-python = ">=3.10"
# dependencies = ["jsonschema>=4.21", "pyyaml>=6"]
# ///
"""Check sim-to-real policy contracts (sim2real.yaml, or policy_contract.json) against the schema and themselves.

    uv run spec/sim2real.py examples/sim2real/*.yaml
    uv run spec/sim2real.py export/sim2real.yaml --spec ../Daedalus/spec/examples/humanoid_dynamic.robot.json
    uv run --with onnxruntime spec/sim2real.py export/sim2real.yaml --onnx   # also open policy.onnx beside it

Checks, after the schema (spec/sim2real.schema.json):
  every number finite; joint names unique across joints and held_joints; default pose inside position limits;
  observation terms add up to frame_size, frame_size x history to size; per-joint terms sized to the joint count;
  onnx input_size == observation size, output_size == action size == joint count; policy_dt a whole number of
  physics steps.
With --spec: every contract joint exists in the robot spec, is revolute, and its position limit lies inside the
  spec's limits_deg.
With --onnx: the ONNX file beside the contract exists and matches its sha256; if onnxruntime is installed, the
  graph has one float32 input and one float32 output of the contract's names and sizes.
Warnings (errors with --strict): position limits that look rounded (a whole-degree angle written with only a few
  digits, the K1 weakness), and joints with no position limit.

Mirrors deploy/contract.py on Daedalus branch claude/k1-followups, so a contract that passes here loads there.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

import yaml
from jsonschema import Draft202012Validator

HERE = Path(__file__).resolve().parent
SCHEMA = HERE / "sim2real.schema.json"
PER_JOINT_TERMS = ("joint_position", "joint_velocity", "last_action")


def load(path: Path) -> dict:
    text = path.read_text()
    return json.loads(text) if path.suffix == ".json" else yaml.safe_load(text)


def _finite(x, where: str, errs: list[str]):
    if isinstance(x, bool) or x is None or isinstance(x, str):
        return
    if isinstance(x, (int, float)):
        if not math.isfinite(x):
            errs.append(f"{where} is not finite ({x})")
    elif isinstance(x, list):
        for i, v in enumerate(x):
            _finite(v, f"{where}[{i}]", errs)
    elif isinstance(x, dict):
        for k, v in x.items():
            _finite(v, f"{where}.{k}", errs)


def looks_rounded(v: float) -> bool:
    """True for a whole-degree angle stored with too few digits, e.g. 0.523599 for 30 deg (exactly 0.5235987755982988)."""
    d = math.degrees(v)
    whole = round(d)
    return abs(d - whole) < 1e-3 and v != math.radians(whole) and abs(v - math.radians(whole)) > 1e-12


def check(data: dict, spec: dict | None = None, folder: Path | None = None, check_onnx: bool = False):
    """Returns (errors, warnings), each a list of strings."""
    v = Draft202012Validator(json.loads(SCHEMA.read_text()))
    errs = [f"{'/'.join(str(x) for x in e.absolute_path) or '(root)'}: {e.message}"
            for e in sorted(v.iter_errors(data), key=str)]
    warns: list[str] = []
    if errs:  # the rest assumes the shape is right
        return errs, warns
    _finite(data, "contract", errs)

    joints, held = data["joints"], data.get("held_joints", [])
    names = [j["name"] for j in joints + held]
    dup = sorted({n for n in names if names.count(n) > 1})
    if dup:
        errs.append(f"duplicate joint names: {dup}")
    for j in joints + held:
        lim = j["position_limit"]
        if lim is None:
            warns.append(f"{j['name']}: no position_limit")
            continue
        if lim[0] >= lim[1]:
            errs.append(f"{j['name']}: position_limit {lim} is not [lower, upper]")
        elif not lim[0] - 1e-9 <= j["default_position"] <= lim[1] + 1e-9:
            errs.append(f"{j['name']}: default_position {j['default_position']} is outside {lim}")
        rounded = [x for x in lim if looks_rounded(x)]
        if rounded:
            warns.append(f"{j['name']}: position_limit {rounded} looks rounded; store full precision")

    obs, n = data["observation"], len(joints)
    frame = sum(t["size"] for t in obs["terms"])
    if frame != obs["frame_size"]:
        errs.append(f"observation terms add up to {frame}, frame_size says {obs['frame_size']}")
    if obs["size"] != obs["frame_size"] * obs["history"]:
        errs.append(f"observation size {obs['size']} != frame_size {obs['frame_size']} x history {obs['history']}")
    term_names = [t["name"] for t in obs["terms"]]
    if len(term_names) != len(set(term_names)):
        errs.append(f"an observation term appears twice: {term_names}")
    for t in obs["terms"]:
        if t["name"] in PER_JOINT_TERMS and t["size"] != n:
            errs.append(f"term {t['name']} has size {t['size']} for {n} policy joints")
    cmds = [x for x in term_names if x.endswith("_command")]
    if len(cmds) != 1:
        errs.append(f"expected exactly one command term, found {cmds}")

    o, act = data["onnx"], data["action"]
    if o["input_size"] != obs["size"]:
        errs.append(f"onnx input_size {o['input_size']} != observation size {obs['size']}")
    if not act["size"] == o["output_size"] == n:
        errs.append(f"action size {act['size']} / onnx output_size {o['output_size']} != {n} policy joints")
    if "clip" in act and act["clip"][0] >= act["clip"][1]:
        errs.append(f"action clip {act['clip']} is not [lower, upper]")

    t = data["timing"]
    if t["policy_dt"] < t["physics_dt"]:
        errs.append(f"policy_dt {t['policy_dt']} is shorter than physics_dt {t['physics_dt']}")
    else:
        ratio = t["policy_dt"] / t["physics_dt"]
        if abs(ratio - round(ratio)) > 1e-6:
            errs.append(f"policy_dt {t['policy_dt']} is not a whole number of physics steps ({ratio:g})")

    if spec is not None:
        errs += _check_against_spec(data, spec)
    if check_onnx and folder is not None:
        errs += _check_onnx(folder / o["file"], o)
    return errs, warns


def _check_against_spec(data: dict, spec: dict) -> list[str]:
    errs = []
    if spec.get("id") != data["robot"]:
        errs.append(f"contract is for robot {data['robot']!r}, the spec is {spec.get('id')!r}")
    by_name = {j["name"]: j for j in spec.get("joints", [])}
    for j in data["joints"] + data.get("held_joints", []):
        sj = by_name.get(j["name"])
        if sj is None:
            errs.append(f"{j['name']}: not a joint of spec {spec.get('id')}")
            continue
        if sj.get("type") != "revolute":
            errs.append(f"{j['name']}: the spec says {sj.get('type')}, the contract treats it as revolute")
            continue
        if j["position_limit"] and "limits_deg" in sj:
            lo, hi = (math.radians(x) for x in sj["limits_deg"])
            if j["position_limit"][0] < lo - 1e-5 or j["position_limit"][1] > hi + 1e-5:
                errs.append(f"{j['name']}: position_limit {j['position_limit']} rad goes past the spec's "
                            f"limits_deg {sj['limits_deg']}")
    return errs


def _check_onnx(f: Path, o: dict) -> list[str]:
    if not f.exists():
        return [f"{f} is missing"]
    errs = []
    if hashlib.sha256(f.read_bytes()).hexdigest() != o["sha256"]:
        errs.append(f"{f.name} does not match the contract's sha256 (a different export?)")
    try:
        import onnxruntime as ort
    except ImportError:
        return errs
    s = ort.InferenceSession(str(f), providers=["CPUExecutionProvider"])
    ins, outs = s.get_inputs(), s.get_outputs()
    if len(ins) != 1 or len(outs) != 1:
        return errs + [f"the graph has {len(ins)} inputs and {len(outs)} outputs; expected one of each"]
    if ins[0].name != o["input"] or outs[0].name != o["output"]:
        errs.append(f"graph names {ins[0].name} -> {outs[0].name}, contract {o['input']} -> {o['output']}")
    if ins[0].type != "tensor(float)" or outs[0].type != "tensor(float)":
        errs.append(f"graph types {ins[0].type} -> {outs[0].type}; expected float32")
    if ins[0].shape[-1] != o["input_size"] or outs[0].shape[-1] != o["output_size"]:
        errs.append(f"graph shapes {ins[0].shape} -> {outs[0].shape}, contract {o['input_size']} -> {o['output_size']}")
    return errs


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("contracts", nargs="+", type=Path)
    ap.add_argument("--spec", type=Path, help="a robot spec (.robot.json) to check the joints against")
    ap.add_argument("--onnx", action="store_true", help="also check the ONNX file beside each contract")
    ap.add_argument("--strict", action="store_true", help="treat warnings as errors")
    a = ap.parse_args(argv)
    spec = json.loads(a.spec.read_text()) if a.spec else None
    bad = 0
    for p in a.contracts:
        errs, warns = check(load(p), spec, p.parent, a.onnx)
        if a.strict:
            errs, warns = errs + warns, []
        for w in warns:
            print(f"{p}: warning: {w}")
        for e in errs:
            print(f"{p}: {e}")
        bad += bool(errs)
        print(f"checked {p}: {'FAILED' if errs else 'ok'}" + (f" ({len(warns)} warnings)" if warns else ""))
    if bad:
        return 1
    print("OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
