# /// script
# requires-python = ">=3.10"
# dependencies = ["pyyaml>=6"]
# ///
"""Write a policy_contract.json as sim2real.yaml: same document, same numbers (floats keep full precision).

    uv run tools/contract_to_yaml.py export/policy_contract.json export/sim2real.yaml [--note "where it came from"]
"""
import argparse
import json
from pathlib import Path

import yaml

ap = argparse.ArgumentParser()
ap.add_argument("src", type=Path)
ap.add_argument("dst", type=Path)
ap.add_argument("--note", default="")
a = ap.parse_args()
data = json.loads(a.src.read_text())
head = "# Daedalus sim-to-real policy contract (minos spec/sim2real.schema.json).\n"
if a.note:
    head += "".join(f"# {line}\n" for line in a.note.splitlines())


class Dumper(yaml.SafeDumper):
    pass


def _list(d, v):  # short lists of numbers on one line, everything else in block style
    flow = all(isinstance(x, (int, float, str)) or x is None for x in v)
    return d.represent_sequence("tag:yaml.org,2002:seq", v, flow_style=flow)


Dumper.add_representer(list, _list)
body = yaml.dump(data, Dumper=Dumper, sort_keys=False, default_flow_style=False, width=120, allow_unicode=True)
assert yaml.safe_load(body) == data, "YAML round trip changed the contract"
a.dst.write_text(head + body)
print(f"wrote {a.dst}")
