<!-- ak-author -->
<p align="center">
  <a href="https://eng-amer-karim.vercel.app"><img src="author.png" width="88" height="88" alt="Eng. Amer Karim"></a><br>
  <a href="https://eng-amer-karim.vercel.app"><b>Eng. Amer Karim</b> — Senior 2027 · One Day or Day One</a>
</p>

---

# Amer Karim Truss Solver

Member forces and support reactions for statically determinate 2D trusses, written in C++17
with no dependencies. Give it the joint coordinates, the members and the loads; it returns the
force in every member, the reactions, and the residual of the equilibrium system so you can see
how well the numbers satisfy the physics.

Built by **Amer Karim** as part of the Thanawiya engineering tools: the same method of joints
that is used to analyse a roof truss or a bridge by hand, solved as one linear system instead of
node by node.

- Live page: https://amerkarim114-hab.github.io/Amer-Karim-Truss-Solver/
- Source: https://github.com/amerkarim114-hab/Amer-Karim-Truss-Solver

## Build

```bash
make            # builds build/truss
make test       # builds and runs the test suite
make demo       # regenerates demo_data.json from the binary
```

Only a C++17 compiler and `make` are needed. The demo generator also uses Python 3 (standard
library only).

## Use

```bash
./build/truss \
  --nodes   "0,0,pin;4,0,roller;2,3,free" \
  --members "0-2;1-2;0-1" \
  --loads   "2:0,-10"
```

```
Amer Karim truss solver
nodes 3  members 3  reactions 3  unknowns 6  equations 6
status: ok

member   nodes   length      force        state
     0   0-2     3.6056     -6.0093   compression
     1   1-2     3.6056     -6.0093   compression
     2   0-1     4.0000      3.3333   tension

reactions
  node 0  Rx =   0.0000 kN
  node 1  Ry =   5.0000 kN
  node 0  Ry =   5.0000 kN

max tension     3.3333 kN (member 2)
max compression -6.0093 kN (member 0)
equilibrium residual 4.441e-16
```

### Input format

| Flag | Format | Meaning |
|---|---|---|
| `--nodes` | `x,y,support;…` | joint coordinates in metres, `support` is `free`, `pin`, `roller` (vertical reaction) or `rollerx` (horizontal reaction) |
| `--members` | `a-b;…` | member between joint `a` and joint `b`, zero based |
| `--loads` | `node:fx,fy;…` | force on a joint in kN, `+x` right, `+y` up |
| `--json` | flag | machine readable output |

Exit codes: `0` solved, `2` bad input, `3` unstable (mechanism), `4` statically indeterminate,
`5` singular geometry.

### JSON output

```json
{
  "status": "ok",
  "message": "",
  "equations": 6, "unknowns": 6, "reactions": 3,
  "max_residual": 4.44e-16,
  "nodes":    [{"x": 0, "y": 0, "support": "pin"}],
  "members":  [{"a": 0, "b": 2, "length": 3.6056, "force": -6.0093, "state": "compression"}],
  "reaction_list": [{"node": 0, "axis": "x", "value": 0}],
  "max_tension":     {"member": 2, "force": 3.3333},
  "max_compression": {"member": 0, "force": -6.0093}
}
```

Tension is positive, compression negative. That is the usual engineering convention: a positive
number means the member pulls on its joints.

## What it refuses to do

The solver is honest about cases it cannot answer, which is most of the value:

| Case | Result |
|---|---|
| `members + reactions < 2 × joints` | `unstable` — the truss is a mechanism |
| `members + reactions > 2 × joints` | `indeterminate` — needs stiffness, not statics alone |
| Counts match but the geometry is degenerate (all members on one line) | `singular` — no load path for that direction |
| Zero length member, self-connected member, unknown support name, non-numeric input | `bad_input` with the offending token |

Every solved case also reports `max_residual`, the largest absolute violation of the original
equilibrium equations. A residual near machine precision is the check that the answer is a real
solution and not a plausible-looking list of numbers.

## Tests

`make test` runs 591 checks in eleven groups:

1. Roof triangle against the closed form `P / (2 sin θ)` and `P / 3` for the tie.
2. Two bar hanger: both bars in tension at `P / (2 cos 45°)`.
3. Cantilever bracket: post in tension, diagonal tension and compression pair.
4. Superposition: solving two load cases and adding equals solving the combined case.
5. Zero load gives zero forces and no spurious extreme member.
6. Determinacy errors: too few and too many unknowns, one reaction only.
7. Mechanisms: count-based instability and geometry-based singularity.
8. Bad input: zero length, self member, out of range index, out of range load node, empty truss.
9. Warren truss family, 1 to 8 panels: determinacy, residual, global reaction balance, and a
   per-joint equilibrium rebuild from the member forces.
10. Parsers: every accepted and rejected form.
11. Reaction counting per support type.

CI runs the suite on GCC and Clang, checks the CLI JSON against theory, checks that bad input is
rejected, and regenerates the demo data.

## The live page

`index.html` reads `demo_data.json`, which `tools/gen_demo.py` produces by running the compiled
binary on six cases. Nothing on the page is typed by hand, so the page cannot drift away from the
solver. One of the six cases is a mechanism on purpose: the page shows the refusal instead of
hiding it.

## Limits

- 2D trusses with pin joints only. No bending in members, no self weight, no member buckling
  check (a long compression member needs a separate stability check).
- Statically determinate only, by design.
- Loads are applied at joints, as the method of joints assumes.

## License

MIT, Copyright (c) 2026 Amer Karim. See [LICENSE](LICENSE).
