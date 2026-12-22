# How Daedalus uses minos

A proposal. Nothing in Daedalus has changed yet, and nothing below needs any robot to change.

## Recommendation: a pinned copy, synced by a script

Daedalus keeps its `spec/` folder where it is. minos's files are copied in at a tagged version, and a small
`spec/MINOS_VERSION` file records which one. A check in Daedalus's CI fails if the copy differs from that tag.

Why a copy and not a submodule:

- **Nothing that reads `spec/` moves.** The portal imports `../../../spec/examples/*.robot.json`, `corrections/`
  reads `spec/corrections.schema.json` and copies `spec/validate.py` into a temporary tree, and the docs link to
  `spec/*.schema.json`. A submodule at `spec/` would swallow `spec/examples/` (which belongs to Daedalus); a
  submodule anywhere else would mean changing every one of those paths.
- **GitHub Pages and clones keep working** without `--recurse-submodules`, and the per-wave branch workflow
  (`handoff/WORKSTREAMS.md`) keeps one checkout per branch.
- **The copy is additive.** At minos 0.1.0 the three schemas are byte-for-byte the files Daedalus has today.
  `validate.py` only gains a `--root` option; with no option it behaves as before (tested: Daedalus's own
  `uv run spec/validate.py` and `corrections/tests` pass with minos's copy dropped in). The new files are
  `spec/sim2real.schema.json` and `spec/sim2real.py`, which nothing reads yet.

A submodule becomes the better choice later, when robot-side repos (theseus, kokalos) need minos without Daedalus;
they can pin minos by tag directly. Daedalus can switch then without changing its paths again, by moving to
`vendor/minos` with a sync step.

## The Daedalus PR, when the owner says go

One PR against `rj2910/Daedalus`, base `claude/streamlined-strength-pages-256158`:

1. `tools/sync_minos.sh <tag>`: shallow-clones `rj2910/minos` at the tag, copies `spec/*.schema.json`,
   `spec/validate.py`, `spec/sim2real.py` into `spec/` and `types/*.d.ts` into `portal/src/data/minos/`, and writes
   the tag and commit to `spec/MINOS_VERSION`.
2. Run it once at `v0.1.0`. The diff is `validate.py` (+`--root`), two new spec files, the generated types and
   `MINOS_VERSION`.
3. A CI step: rerun the sync into a temp folder and `diff -r` against the committed copy, so hand edits to the
   pinned files fail. Schema changes then go to minos first, as `docs/architecture.md` already asks ("contract files
   owned by integration only").
4. A line in `docs/architecture.md` and `spec/README` (new): "these files come from minos; edit them there".

Not in that PR, each its own follow-up:

- **Portal types.** Replace the hand-written `RobotSpec`, `SpecPart`, `SpecJoint` and `Morphology` in
  `portal/src/data/robots.ts` with re-exports of the generated types. It fixes real drift (`Morphology` lacks
  `biped_arms`), but the generated types are stricter (for example `parts` must be non-empty and `spec_version`
  is `"0.2"`, while `DesignPage.tsx` has a placeholder spec with `spec_version: '0.1'` and `parts: []`), so it needs
  its own `tsc -b` run and portal check.
- **The contract export.** When `claude/k1-followups` merges, `export_policy.py` can also write `sim2real.yaml`
  (the same document, via minos's `tools/contract_to_yaml.py` logic) and run `spec/sim2real.py --spec` on it.
  `deploy/contract.py` keeps loading `policy_contract.json` unchanged.
- **Full-precision limits.** Contract limits are rounded to 6 digits because the MJCF writer writes ranges that
  way. Fixing it changes the MJCF files, so it belongs with icarus, robot by robot.
- **Deleting the copy** in favour of a package install, once minos publishes one (plan, Phase B: "make it an
  installable package, pin it from daedalus, then delete the folder in a follow-up PR").

## What does not change

- `spec/examples/*.robot.json`, `actuators/catalog.json`, `imports/`: they stay Daedalus's, and minos's CI reads
  them from Daedalus.
- Any robot, MJCF, URDF, CAD template or training config.
- The `spec_version` of any robot spec, and the contract `format`/`version` that `deploy/contract.py` accepts.
