# minos: typed contracts for the Daedalus robots

> **Think of it as King Minos the lawgiver.** Every repo obeys the same written law, so the CAD, the simulator and the
> robot never disagree about a joint.

minos is layer 2 (contracts) of the Daedalus repo family; [ariadne](https://github.com/rj2910/ariadne) is the index.
It holds the schemas every stage reads and writes, the checks that enforce them, and the TypeScript types the portal
uses. It holds no robot. The robots (`spec/examples/*.robot.json`) and the actuator catalog stay in
[Daedalus](https://github.com/rj2910/Daedalus), and minos's CI validates them.

> [!NOTE]
> **Iteration 1.** `humanoid_streamlined` is designed and checked in simulation only; nothing has been built. Don't use
> these contracts to make safety decisions about a real robot without checking the source files.

## What is in it

| File | What it is | Version field |
|---|---|---|
| `spec/robot-spec.schema.json` | One robot: requirements, parts, joints, assets, expressions, provenance | `spec_version: "0.2"` |
| `spec/actuator.schema.json` | The actuator catalog (`actuators/catalog.json` in Daedalus) | — |
| `spec/corrections.schema.json` | Corrections to an imported design | — |
| `spec/validate.py` | Validates Daedalus's robot specs, catalog and corrections, plus cross-references (joint parents are real parts, actuator ids exist, mimic and AU targets exist) | — |
| `spec/sim2real.schema.json` | **New.** The sim-to-real policy contract shipped beside `policy.onnx` | `format: daedalus.policy_contract`, `version: 1` |
| `spec/sim2real.py` | **New.** Checks a contract against the schema, itself, a robot spec and its ONNX file | — |
| `minos/contract.py` | **0.3.0.** The policy contract loader a runtime runs at load time: `load(folder)` checks `policy_contract.json` against `policy.onnx` and raises `ContractError` with every problem; `index_in(names)` matches joints by name. Moved from Daedalus `deploy/contract.py`, behaviour unchanged | contract `version: 1` |
| `types/*.d.ts` | **New.** TypeScript types generated from the schemas, for the portal | — |
| `spec/motor_limits.json` | **0.2.0.** MyActuator MIT-mode ranges (p_des, v_des, kp, kd, t_ff) with their sources | `version: 1` |
| `examples/sim2real/` | Two real exports, converted to YAML. Both fail the gains rule (see below) | — |

The four Daedalus files keep their history: `git log -- spec/` shows the six commits that made them, from
"Add Wave 0 contracts" (2026-12-13) to the parallel-ankle prototype (2026-12-16).

The package version (`VERSION`, `package.json`) is minos's own, `0.1.0`. The format versions inside the documents
(`spec_version`, contract `version`) change only when a document written for the old version would stop validating.

## Checks

```bash
uv run spec/validate.py --root ../Daedalus                  # Daedalus's specs, catalog, corrections
uv run spec/sim2real.py export/sim2real.yaml --spec ../Daedalus/spec/examples/<robot>.robot.json \
    --catalog ../Daedalus/actuators/catalog.json             # one contract, motors found by joint
DAEDALUS=../Daedalus uv run --python 3.12 --with pytest --with jsonschema --with pyyaml pytest -q
npm ci && npm run types:check                               # types/ up to date, and it compiles
```

CI (`.github/workflows/check.yml`) runs all of these against `rj2910/Daedalus` branch
`claude/streamlined-strength-pages-256158` on every push, weekly, and on demand for any Daedalus ref. It also copies
minos's `spec/` files over a Daedalus checkout and runs the validator there, to prove a pinned copy drops in.

## The sim-to-real contract (`sim2real.yaml`)

Everything a runtime needs to feed a trained policy and use its output. It is the same document Daedalus's
`training/locomotion/export_policy.py` already writes as `policy_contract.json` and `deploy/contract.py` loads
(branch `claude/k1-followups`), so minos describes what exists instead of inventing a second format. YAML and JSON
are interchangeable: `tools/contract_to_yaml.py` converts, and the round trip is checked to change nothing.

| Section | Holds |
|---|---|
| `joints` | Policy joints **in policy order, by name**: `default_position`, `kp`, `kd`, `effort_limit`, `velocity_limit`, `position_limit`, `armature` |
| `held_joints` | Joints the policy does not drive, held at their default by PD |
| `timing` | `policy_dt` (step time) and `physics_dt`; the PD ran at the physics rate |
| `action` | `target = default_position + scale × clip(action)`, the trained latency |
| `observation` | Terms in order (`base_angular_velocity` ×0.25, `projected_gravity`, the command, `joint_position − default`, `joint_velocity` ×0.05, `last_action`, `gait_clock`), `frame_size`, `history` (env.py's `obs_history`, oldest first, first frame fills the history at start), `size` |
| `onnx` | File, sha256, input and output names and sizes, float32 |
| `limits_in_training`, `sensors`, `source`, `export_check` | What training assumed, and where the policy came from |

`spec/sim2real.py` checks the same things `deploy/contract.py` does (sizes add up, defaults inside limits, finite
numbers, unique names, ONNX sha256 and graph shape) and adds:

- `--spec robot.json`: every joint exists in the robot spec, is revolute, and stays inside the spec's `limits_deg`;
- the policy step is a whole number of physics steps, and there is exactly one command term;
- **the gains rule (0.2.0)**: every joint driven in MyActuator MIT mode must have kp ≤ 500, kd ≤ 5, a feed-forward
  limit ≤ 24 N·m (`feedforward_limit`, absent means 0), `default_position` and `position_limit` within ±12.5 rad and
  `velocity_limit` ≤ 45 rad/s. The ranges are in `spec/motor_limits.json`, read from MyActuator's Servo Motor Control
  Protocol V3.9 §5.1 p.86, V4.3 §5.1 p.88 and V4.4 §4.1 pp.153–154 and the X-series Instruction Manual V1.1
  Table 3-3, written up in [rj2910/kokalos `docs/myactuator_mit_limits.md`](https://github.com/rj2910/kokalos/blob/66474e5/docs/myactuator_mit_limits.md);
  no protocol has per-model ranges. **V4.4 contradicts itself** (kp 0–1000 in English, 0–500 in Chinese and its
  example; kd 0–5 in the text, 0–50 in its example) and makes the t_ff cap each motor's own Max Torque setting
  instead of ±24 N·m. The rule keeps the V3.9/V4.3 ranges until a bench test settles them; the open questions and
  each model's rated, peak and stall torque are in `motor_limits.json`. A joint
  counts as MIT if its `motor_interface` says so, else if its actuator in `--spec` + `--catalog` is a MyActuator, else
  by default (strict). kp and kd are checked as written at the joint; with an external reduction the motor sees less,
  so the rule errs on the strict side there. Only the t_ff field is capped by the protocol: large torques have to come
  from the in-motor PD.
  **Linkage motors (0.4.0):** a joint driven through a linkage, such as a parallel (RSU) ankle worked by two crank
  motors, has no motor of its own, so its joint gains are not what any motor sees. The contract's optional
  `actuators` section lists those motors with the worst-case `kp_max` and `kd_max` each sees over the joints' range,
  computed by the exporter (for an RSU, J⁻ᵀ K J⁻¹ from Daedalus `engine/ankle/rsu.py`; minos holds no kinematics).
  The rule checks those numbers against the MIT ranges and skips the joint-space kp, kd and feed-forward check for
  the joints they cover; position and velocity stay checked in joint space. Without the section, every joint is
  checked in joint space, so a contract that leaves it out still fails safe.
  **Expected today:** both examples fail it (kp 800 / kd 12 on hip pitch and knee, kp 600 / kd 10 on hip roll and
  ankle pitch, kd 8 on hip yaw and ankle roll). The streamlined training config uses the same gains and its MuJoCo
  model goes up to kp 2000, so its first exported contract will fail too, until it is retrained inside the limits;
- a warning (an error with `--strict`) for **rounded limits**, the K1 weakness. Both examples have 25: their limits
  come from the MJCF's 6-digit ranges (`0.523599` for 30°). The fix belongs in the MJCF writer, not here.

## The policy contract loader (`minos.contract`)

minos is the only owner of the policy contract. Runtimes (theseus) and exporters (knossos) pin it by tag:

```bash
pip install "minos @ git+https://github.com/rj2910/minos@v0.4.0"            # add [onnx] for the graph check
uv add "minos @ git+https://github.com/rj2910/minos@v0.4.0"
```

```python
from minos.contract import load, ContractError
c = load("export/")                 # policy_contract.json + policy.onnx; raises ContractError listing every problem
idx = c.index_in(robot_joint_names) # policy order -> robot order, by name
```

`load` checks what a runtime needs before it starts: format and version, finite numbers, unique names, kp and kd
≥ 0, effort > 0, default pose inside limits, observation sizes, action size, the ONNX sha256 and, with onnxruntime,
one float32 input and output of the right names and sizes. It does not apply the gains rule: run
`spec/sim2real.py` on an export (CI, the exporter) for the schema, the gains rule and the robot-spec cross-check.
The tests build a tiny ONNX graph on the fly; no ONNX file is committed.

## The TypeScript types

`npm run types` writes `types/robot-spec.d.ts`, `actuator.d.ts`, `corrections.d.ts` and `sim2real.d.ts` with
[json-schema-to-typescript](https://github.com/bcherny/json-schema-to-typescript), and `types/index.d.ts`
re-exports them (`RobotSpec`, `Joint`, `Part`, `ActuatorCatalog`, `Corrections`, `PolicyContract`, and the
contract's own types under `sim2real.*`). The portal's hand-written types in `portal/src/data/robots.ts` have already
drifted: its `Morphology` lacks `biped_arms`, which the schema has had since 2026-12-14.

## How Daedalus uses minos

See [docs/daedalus-consumption.md](docs/daedalus-consumption.md): a pinned copy now, nothing else in Daedalus changes.

## Learned from

- Pantheon's **harmonia** (ROBOTIS `robotis_interfaces`): one package that only defines the shared types, enums in
  the type, request and status kept apart, and nothing enforcing parallel arrays (so minos checks sizes itself).
- The **K1's `sim2real.yaml`**: joints by name, `step_dt`, gains, action scale and offset, observation terms with
  scale and history, checked against the ONNX at load. minos fixes two K1 weaknesses: it warns on rounded values and
  every joint must carry a `position_limit` field, and a `null` one is warned about.

## Licence

MIT, the same as Daedalus. See [LICENSE](LICENSE).
