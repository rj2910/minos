# Changelog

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
