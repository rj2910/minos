"""Load a policy export (policy.onnx + policy_contract.json) and check the two against each other (K1 lesson 2).

    from minos.contract import load
    c = load("runs/<run>/export")          # raises ContractError with every problem found
    idx = c.index_in(robot_joint_names)    # policy order -> robot order, matched by name

Checks: format and version; every number finite; joint names unique and non-empty; kp, kd >= 0, effort > 0; default
pose inside each joint's position limits; observation terms add up to the frame size, frame x history to the input
size; action size equals the joint count; the ONNX file's sha256; and, if onnxruntime is installed, that the graph
has exactly one float32 input and one float32 output of the contract's sizes.

Moved to minos 0.3.0 from rj2910/Daedalus deploy/contract.py (branch claude/streamlined-deploy, 343567a) with its
behaviour unchanged; minos is its only owner. This is the load-time check a runtime runs. spec/sim2real.py is the
fuller offline check (JSON Schema, gains rule, robot-spec cross-check) for CI and exports.
"""
from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path

FORMAT = "daedalus.policy_contract"
VERSIONS = {1}
KNOWN_TERMS = {"base_angular_velocity", "projected_gravity", "velocity_command", "jump_command", "fall_command",
               "joint_position", "joint_velocity", "last_action", "gait_clock"}


class ContractError(ValueError):
    pass


@dataclass
class Contract:
    data: dict
    folder: Path

    @property
    def joint_names(self) -> list[str]:
        return [j["name"] for j in self.data["joints"]]

    @property
    def held_joint_names(self) -> list[str]:
        return [j["name"] for j in self.data.get("held_joints", [])]

    @property
    def n(self) -> int:
        return len(self.data["joints"])

    @property
    def policy_dt(self) -> float:
        return float(self.data["timing"]["policy_dt"])

    def field(self, key: str, joints: str = "joints") -> list:
        return [j[key] for j in self.data[joints]]

    def index_in(self, names: list[str]) -> list[int]:
        """For each policy joint, its index in `names` (a robot's own joint order). Never matches by position."""
        pos = {n: i for i, n in enumerate(names)}
        missing = [n for n in self.joint_names if n not in pos]
        if missing:
            raise ContractError(f"the robot has no joint named {missing}")
        return [pos[n] for n in self.joint_names]

    def onnx_session(self):
        import onnxruntime as ort
        return ort.InferenceSession(str(self.folder / self.data["onnx"]["file"]), providers=["CPUExecutionProvider"])


def _finite(x, path: str, errs: list[str]):
    if isinstance(x, bool) or x is None or isinstance(x, str):
        return
    if isinstance(x, (int, float)):
        if not math.isfinite(x):
            errs.append(f"{path} is not finite ({x})")
    elif isinstance(x, list):
        for i, v in enumerate(x):
            _finite(v, f"{path}[{i}]", errs)
    elif isinstance(x, dict):
        for k, v in x.items():
            _finite(v, f"{path}.{k}", errs)


def check(data: dict, folder: Path | None = None, check_onnx: bool = True) -> list[str]:
    errs: list[str] = []
    if data.get("format") != FORMAT:
        return [f"format is {data.get('format')!r}, not {FORMAT!r}"]
    if data.get("version") not in VERSIONS:
        return [f"contract version {data.get('version')} is not supported (supported: {sorted(VERSIONS)})"]
    _finite(data, "contract", errs)
    joints, held = data.get("joints", []), data.get("held_joints", [])
    names = [j.get("name") for j in joints + held]
    if not joints:
        errs.append("no policy joints")
    if any(not n for n in names):
        errs.append("a joint has no name")
    dup = sorted({n for n in names if names.count(n) > 1})
    if dup:
        errs.append(f"duplicate joint names: {dup}")
    for j in joints + held:
        n = j.get("name")
        if j.get("kp", -1) < 0 or j.get("kd", -1) < 0:
            errs.append(f"{n}: kp and kd must be >= 0")
        if not j.get("effort_limit", 0) > 0:
            errs.append(f"{n}: effort_limit must be > 0")
        lim = j.get("position_limit")
        if lim is not None:
            if len(lim) != 2 or lim[0] >= lim[1]:
                errs.append(f"{n}: bad position_limit {lim}")
            elif not lim[0] - 1e-9 <= j.get("default_position", 0.0) <= lim[1] + 1e-9:
                errs.append(f"{n}: default_position {j.get('default_position')} outside {lim}")
    obs = data.get("observation", {})
    terms = obs.get("terms", [])
    unknown = [t.get("name") for t in terms if t.get("name") not in KNOWN_TERMS]
    if unknown:
        errs.append(f"unknown observation terms {unknown}: this runtime cannot build them")
    frame = sum(int(t.get("size", 0)) for t in terms)
    if frame != obs.get("frame_size"):
        errs.append(f"observation terms add up to {frame}, frame_size says {obs.get('frame_size')}")
    for t in terms:
        if t.get("name") in ("joint_position", "joint_velocity", "last_action") and t.get("size") != len(joints):
            errs.append(f"term {t['name']} has size {t.get('size')} for {len(joints)} joints")
    hist = obs.get("history", 0)
    if not isinstance(hist, int) or hist < 1:
        errs.append(f"history must be an integer >= 1, got {hist}")
    elif obs.get("size") != frame * hist:
        errs.append(f"observation size {obs.get('size')} != frame {frame} x history {hist}")
    o = data.get("onnx", {})
    if o.get("input_size") != obs.get("size"):
        errs.append(f"onnx input_size {o.get('input_size')} != observation size {obs.get('size')}")
    act = data.get("action", {})
    if act.get("size") != len(joints) or o.get("output_size") != len(joints):
        errs.append(f"action size {act.get('size')} / onnx output {o.get('output_size')} != {len(joints)} joints")
    if not act.get("scale", 0) > 0:
        errs.append("action scale must be > 0")
    t = data.get("timing", {})
    if not (t.get("policy_dt", 0) > 0 and t.get("physics_dt", 0) > 0 and t["policy_dt"] >= t["physics_dt"]):
        errs.append(f"bad timing {t}")
    if folder is not None and check_onnx:
        f = folder / o.get("file", "policy.onnx")
        if not f.exists():
            errs.append(f"{f} is missing")
        else:
            if hashlib.sha256(f.read_bytes()).hexdigest() != o.get("sha256"):
                errs.append(f"{f.name} does not match the contract's sha256 (a different export?)")
            errs += _check_graph(f, o)
    return errs


def _check_graph(f: Path, o: dict) -> list[str]:
    try:
        import onnxruntime as ort
    except ImportError:
        return []
    s = ort.InferenceSession(str(f), providers=["CPUExecutionProvider"])
    ins, outs = s.get_inputs(), s.get_outputs()
    errs = []
    if len(ins) != 1 or len(outs) != 1:
        return [f"the graph has {len(ins)} inputs and {len(outs)} outputs; expected one of each"]
    if ins[0].name != o.get("input") or outs[0].name != o.get("output"):
        errs.append(f"graph names {ins[0].name} -> {outs[0].name}, contract {o.get('input')} -> {o.get('output')}")
    if ins[0].type != "tensor(float)" or outs[0].type != "tensor(float)":
        errs.append(f"graph types {ins[0].type} -> {outs[0].type}; expected float32")
    if ins[0].shape[-1] != o.get("input_size") or outs[0].shape[-1] != o.get("output_size"):
        errs.append(f"graph shapes {ins[0].shape} -> {outs[0].shape}, contract {o.get('input_size')} -> "
                    f"{o.get('output_size')}")
    return errs


def load(folder: str | Path, check_onnx: bool = True) -> Contract:
    folder = Path(folder)
    data = json.loads((folder / "policy_contract.json").read_text())
    errs = check(data, folder, check_onnx)
    if errs:
        raise ContractError("policy contract rejected:\n  " + "\n  ".join(errs))
    return Contract(data, folder)
