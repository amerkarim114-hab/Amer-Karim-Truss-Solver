#!/usr/bin/env python3
"""Builds demo_data.json for the live page by running the real solver binary.

Every number on the page comes from ./build/truss, so the page cannot drift
away from the implementation. Run `make demo` after `make`.
"""
import json
import pathlib
import subprocess
import sys
from datetime import datetime, timezone

ROOT = pathlib.Path(__file__).resolve().parents[1]
BIN = ROOT / "build" / "truss"


def run(nodes, members, loads=""):
    proc = subprocess.run(
        [str(BIN), "--nodes", nodes, "--members", members, "--loads", loads, "--json"],
        capture_output=True, text=True, check=False,
    )
    if not proc.stdout.strip():
        sys.exit("solver produced no output: " + proc.stderr)
    return json.loads(proc.stdout)


def warren(panels, top_loads):
    nodes = []
    for i in range(panels + 1):
        support = "pin" if i == 0 else ("roller" if i == panels else "free")
        nodes.append(f"{2*i},0,{support}")
    top = panels + 1
    for i in range(panels):
        nodes.append(f"{2*i+1},2,free")
    members = []
    for i in range(panels):
        members.append(f"{i}-{i+1}")
        if i + 1 < panels:
            members.append(f"{top+i}-{top+i+1}")
        members.append(f"{i}-{top+i}")
        members.append(f"{i+1}-{top+i}")
    loads = [f"{top+i}:0,{w}" for i, w in enumerate(top_loads) if w]
    return ";".join(nodes), ";".join(members), ";".join(loads)


def main():
    if not BIN.exists():
        sys.exit("build the solver first: make")

    cases = []

    cases.append({
        "name": "Roof triangle",
        "arabic": "جملون مثلث بسيط",
        "note": "Pin and roller supports, 10 kN down at the apex. The two rafters share the load in compression and the bottom tie holds them apart.",
        "input": {
            "nodes": "0,0,pin;4,0,roller;2,3,free",
            "members": "0-2;1-2;0-1",
            "loads": "2:0,-10",
        },
    })

    n, m, l = warren(4, [6, 6, 6, 6])
    cases.append({
        "name": "Warren truss, 4 panels",
        "arabic": "جملون وارن بأربع بلاطات",
        "note": "Symmetric bridge, 24 kN spread over the top chord. Diagonals alternate tension and compression.",
        "input": {"nodes": n, "members": m, "loads": l},
    })

    n, m, l = warren(6, [8, 0, 12, 0, 8, 0])
    cases.append({
        "name": "Warren truss, uneven load",
        "arabic": "حمل غير منتظم",
        "note": "The same family with the load off centre, so the reactions are no longer equal. Check that the two reactions still add up to the total load.",
        "input": {"nodes": n, "members": m, "loads": l},
    })

    cases.append({
        "name": "Cantilever bracket",
        "arabic": "كتيفة كابولية",
        "note": "A bracket bolted to a wall: a pin plus a horizontal roller. The load hangs 1 m below the wall line.",
        "input": {
            "nodes": "0,0,pin;0,-2,rollerx;2,-1,free",
            "members": "0-1;0-2;1-2",
            "loads": "2:0,-10",
        },
    })

    cases.append({
        "name": "Two bar hanger",
        "arabic": "تعليق بعضوين",
        "note": "A load hanging between two pins. Both bars work in tension, and each carries 7.07 kN for a 10 kN load.",
        "input": {
            "nodes": "0,0,pin;4,0,pin;2,-2,free",
            "members": "0-2;1-2",
            "loads": "2:0,-10",
        },
    })

    cases.append({
        "name": "Flat three bar chain",
        "arabic": "حالة فاسدة (آلية)",
        "note": "Every member lies on one line, so a vertical load has no load path. The solver refuses it instead of returning numbers that look fine.",
        "input": {
            "nodes": "0,0,pin;1,0,free;2,0,roller",
            "members": "0-1;1-2;0-2",
            "loads": "1:0,-1",
        },
    })

    for case in cases:
        case["result"] = run(case["input"]["nodes"], case["input"]["members"], case["input"]["loads"])

    payload = {
        "project": "Amer Karim Truss Solver",
        "generated_by": "tools/gen_demo.py",
        "generated_at": datetime.now(timezone.utc).replace(microsecond=0).isoformat(),
        "source": "build/truss (C++ solver in src/truss.cpp)",
        "trusses": cases,
    }
    out = ROOT / "demo_data.json"
    out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    ok = sum(1 for c in cases if c["result"].get("status") == "ok")
    print(f"wrote {out.name}: {len(cases)} trusses, {ok} solved, {len(cases)-ok} refused")


if __name__ == "__main__":
    main()
