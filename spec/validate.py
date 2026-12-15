# /// script
# requires-python = ">=3.10"
# dependencies = ["jsonschema>=4.21"]
# ///
"""Validate every robot spec in spec/examples/ and actuators/catalog.json against the schemas.

    uv run spec/validate.py

Also checks cross-references: joint parents/children are real part labels, labels are unique,
and every actuator id used by a spec exists in the catalog.
"""
import json
import sys
from pathlib import Path

from jsonschema import Draft202012Validator

ROOT = Path(__file__).resolve().parent.parent
errors: list[str] = []


def load(p: Path):
    return json.loads(p.read_text())


def check(schema_path: Path, doc_path: Path):
    v = Draft202012Validator(load(schema_path))
    for e in sorted(v.iter_errors(load(doc_path)), key=str):
        loc = "/".join(str(x) for x in e.absolute_path) or "(root)"
        errors.append(f"{doc_path.relative_to(ROOT)}: {loc}: {e.message}")


catalog_path = ROOT / "actuators" / "catalog.json"
check(ROOT / "spec" / "actuator.schema.json", catalog_path)
catalog_ids = {a["id"] for a in load(catalog_path).get("actuators", [])}

for spec_path in sorted((ROOT / "spec" / "examples").glob("*.robot.json")):
    check(ROOT / "spec" / "robot-spec.schema.json", spec_path)
    spec = load(spec_path)
    rel = spec_path.relative_to(ROOT)
    labels = [p["label"] for p in spec.get("parts", [])]
    if len(labels) != len(set(labels)):
        dupes = sorted({l for l in labels if labels.count(l) > 1})
        errors.append(f"{rel}: duplicate part labels {dupes}")
    names = [j["name"] for j in spec.get("joints", [])]
    if len(names) != len(set(names)):
        errors.append(f"{rel}: duplicate joint names")
    for j in spec.get("joints", []):
        for end in ("parent", "child"):
            if j.get(end) not in labels:
                errors.append(f"{rel}: joint {j['name']} {end} '{j.get(end)}' is not a part label")
        if "actuator" in j and j["actuator"] not in catalog_ids:
            errors.append(f"{rel}: joint {j['name']} uses unknown actuator '{j['actuator']}'")
    for j in spec.get("joints", []):
        if j.get("type") == "prismatic" and "limits_deg" in j:
            errors.append(f"{rel}: prismatic joint {j['name']} must use limits_mm, not limits_deg")
        if j.get("type") == "revolute" and "limits_mm" in j:
            errors.append(f"{rel}: revolute joint {j['name']} must use limits_deg, not limits_mm")
    for j in spec.get("joints", []):
        if "mimic" in j and j["mimic"]["joint"] not in names:
            errors.append(f"{rel}: joint {j['name']} mimics unknown joint '{j['mimic']['joint']}'")
    ex = spec.get("expressions", {})
    for au in ex.get("action_units", []):
        for d in au.get("drives", []):
            if d["joint"] not in names:
                errors.append(f"{rel}: AU {au['au']} drives unknown joint '{d['joint']}'")
    au_ids = {str(au["au"]) for au in ex.get("action_units", [])}
    for emo, mix in ex.get("emotions", {}).items():
        for k in mix:
            if au_ids and k not in au_ids:
                errors.append(f"{rel}: emotion '{emo}' uses AU {k}, which has no action_units entry")
    scr = ex.get("screen", {}).get("part")
    if scr and scr not in labels:
        errors.append(f"{rel}: expressions.screen.part '{scr}' is not a part label")
    for p in spec.get("parts", []):
        if "drives" in p and p["drives"] not in names:
            errors.append(f"{rel}: part {p['label']} drives unknown joint '{p['drives']}'")
        if p.get("layer") == "actuators" and "drives" not in p:
            errors.append(f"{rel}: actuator part {p['label']} has no 'drives' joint")
        if "actuator" in p and p["actuator"] not in catalog_ids:
            errors.append(f"{rel}: part {p['label']} uses unknown actuator '{p['actuator']}'")
    print(f"checked {rel}: {len(labels)} parts, {len(names)} joints")

print(f"checked {catalog_path.relative_to(ROOT)}: {len(catalog_ids)} actuators")
corr_schema = ROOT / "spec" / "corrections.schema.json"
for cp in sorted(list((ROOT / "imports").glob("*/corrections.json")) + list((ROOT / "spec" / "examples").glob("*.corrections.json"))):
    check(corr_schema, cp)
    print(f"checked {cp.relative_to(ROOT)}")
if errors:
    print("\n".join(errors))
    sys.exit(1)
print("OK")
