# Changelog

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
