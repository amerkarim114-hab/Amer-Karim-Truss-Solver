# Method

## The system

A plane truss with `n` joints has `2n` equilibrium equations, two per joint. The unknowns are the
`m` member forces plus the `r` support reaction components, so the truss is solvable by statics
alone exactly when

```
m + r = 2n
```

`r` counts two components for a pin, one for a roller. `Amer Karim Truss Solver` builds the matrix
`A` of size `2n × (m + r)` and solves `A x = b`, where `b` holds the negative of the applied loads.

## Member columns

For member `k` from joint `a` to joint `b` with length `L` and direction cosines

```
cx = (xb - xa) / L        cy = (yb - ya) / L
```

the column of `A` holds `(+cx, +cy)` in the two rows of joint `a` and `(-cx, -cy)` in the two rows
of joint `b`. A positive `x[k]` is tension: it pulls joint `a` towards `b` and joint `b` towards
`a`, which is what a stretched member does.

## Reaction columns

Reaction components are appended in joint order: for each joint, a pin contributes an `x` column
and a `y` column, a vertical roller a `y` column, a horizontal roller an `x` column. Each column is
a single `1` in the row of the direction it restrains.

## Solving

Gauss-Jordan elimination with partial pivoting. If the largest available pivot in a column falls
below `1e-10` the matrix is treated as singular and the solver returns `singular` instead of
dividing by a near-zero number. That is what catches a truss whose member count looks right but
whose geometry gives a joint no stiffness in some direction.

## Sign convention and states

| Force | State | Effect on the joint |
|---|---|---|
| `> 1e-9` | tension | pulls the joint towards the member |
| `< -1e-9` | compression | pushes the joint away |
| otherwise | zero | carries no load |

## Residual

After solving, the solver recomputes `A x` from the original matrix and reports

```
max_residual = max | (A x - b)_i |
```

This is the honest check on the answer: a solved case with a large residual would mean the
elimination lost the solution. Every solved case in the tests and on the live page shows a residual
at or below `1e-9`.

## Worked example: roof triangle

Joints `A(0,0)` pin, `B(4,0)` vertical roller, `C(2,3)` free, members `AC`, `BC`, `AB`, load
`(0,-10)` at `C`.

At `C`, symmetry gives `T_AC = T_BC = T`. Vertical equilibrium:

```
2 T sin θ + (-10) = 0        sin θ = 3 / sqrt(13)
T = -5 / (3 / sqrt(13)) = -6.0093 kN
```

so both rafters are in compression at `6.0093 kN`. The bottom tie carries
`10 · 2 / (2 · 3) = 3.3333 kN` in tension, and the two reactions are `5 kN` each. The test suite
asserts all four numbers to `1e-9`.
