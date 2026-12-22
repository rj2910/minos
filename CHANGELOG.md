# Changelog

## 0.4.0 (2026-12-22)

- Linkage motors in the gains rule: the contract gains an optional `actuators` section listing motors that drive
  joints through a linkage (e.g. the two crank motors of an RSU ankle), each with its worst-case `kp_max` and
  `kd_max` over the joints' range as the exporter computes it (`J^-T K J^-1`), an optional `feedforward_limit` and
  catalog `actuator` id. `spec/sim2real.py` checks those against the MIT ranges (per-model ranges apply) and skips
  the joint-space kp, kd and feed-forward check for the joints they cover; position and velocity stay checked in
  joint space. Without the section the joint-space check applies, so it fails safe. No kinematics in minos.
- The contract format stays `daedalus.policy_contract` version 1; `minos.contract.load` accepts the section and is
  otherwise unchanged. `check_motor_limits()` keeps its name and signature, and its errors now include actuator ones.

## 0.3.0 (2026-12-22)

- minos becomes the single owner of the policy contract loader: `minos/contract.py`, moved from Daedalus
  `deploy/contract.py` (branch `claude/streamlined-deploy`, 343567a; the same file as PR #11's and theseus's copy)
  with its behaviour unchanged. `from minos.contract import load, check, Contract, ContractError`.
- minos is now an installable Python package (`pyproject.toml`, package `minos`, extra `[onnx]`), so theseus and
  knossos can pin it by tag.
- Tests for the loader (`tests/test_contract.py`): the seven broken-contract cases (history size, default outside
  range, duplicate joint, sha256, unknown observation term, non-finite kp, version), name matching, ONNX shape and
  name mismatch, a missing ONNX file. Each test writes a tiny ONNX graph; none is committed. Fixture: the
  `humanoid_streamlined` smoke contract from the same Daedalus branch.

## 0.2.1 (2026-12-22)

Data and documentation only; the enforced ranges are unchanged and no rule is stricter.
- `spec/motor_limits.json` cites MyActuator protocol V4.4 (§4.1 pp.153–154, §4.4, §2.19.1) and kokalos's write-up
  (`docs/myactuator_mit_limits.md` at 66474e5), and records V4.4's open questions: kp 0–1000 vs 0–500, kd 0–5 vs
  0–50, and a t_ff cap that is each motor's Max Torque setting on V4.4 firmware. The rule keeps kp ≤ 500, kd ≤ 5
  and t_ff ±24 N·m until a bench test settles them.
- Per-model rated, peak and stall torques from MyActuator's parameter sheets (X10-200 peak 170, stall 200; RH-25
  peak 157; X8-120 120; X6-60 60; X4-36-L 30, catalog only). For information; Daedalus's catalog is unchanged.
- Per-model MIT ranges can be set in `motor_limits.json` (`models.<id>.ranges`); none are set.

## 0.2.0 (2026-12-22)

- Gains rule: `spec/sim2real.py` rejects a contract if a joint driven in MyActuator MIT mode has kp > 500, kd > 5,
  a feed-forward limit beyond ±24 N·m, a default pose or position limit beyond ±12.5 rad, or a velocity limit beyond
  45 rad/s. Ranges and sources in the new `spec/motor_limits.json` (Servo Motor Control Protocol V4.3 and V3.9 §5.1,
  X-series Instruction Manual V1.1 Table 3-3); V4.4 and the per-model parameter files are not yet read.
- Contract joints gain two optional fields: `motor_interface` (`myactuator_mit` | `other`) and `feedforward_limit`.
  The contract format stays `daedalus.policy_contract` version 1; every 0.1.0 contract still matches the schema.
- `spec/sim2real.py --catalog`: with `--spec`, finds each joint's motor vendor in the actuator catalog.
- Both example contracts now fail the gains rule, as expected (trained with kp up to 800, kd up to 12).

## 0.1.0 (2026-12-21)

- Split from `rj2910/Daedalus` branch `claude/streamlined-strength-pages-256158` (`60ce1dc`) with `git filter-repo`:
  `spec/robot-spec.schema.json`, `spec/actuator.schema.json`, `spec/corrections.schema.json`, `spec/validate.py`,
  with their six commits of history. The schemas are unchanged.
- `spec/validate.py`: `--root` to validate a Daedalus checkout from outside it; the schemas always come from beside
  the script. Without `--root` it behaves as before.
- New `spec/sim2real.schema.json` and `spec/sim2real.py`: the sim-to-real policy contract (`daedalus.policy_contract`
  version 1, as `export_policy.py` writes it on `claude/k1-followups`), its checks, and `--spec` / `--onnx` cross-checks.
- New generated TypeScript types in `types/`.
- README, MIT licence, CI that validates every Daedalus robot spec.
