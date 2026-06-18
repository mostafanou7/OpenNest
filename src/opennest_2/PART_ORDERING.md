# Feature: Configurable part ordering (Order option) for OpenNestCollision

## Goal

Let the collision/physics solver pack a *better* layout by ordering the input parts before
nesting. The default **Largest First** mode settles big / more-constraining pieces before small
ones — similar to what often makes the NFP solver produce tighter layouts — which reduces cases
where small parts settle early and push large pieces onto later sheets.

This does not make the relaxation solver constructive like NFP; it only removes the
worst-ordering artifacts and improves robustness.

## Order modes

Exposed as the on-canvas **Order** choice on the `OpenNestCollision` component:

| Token | Mode | Sort (primary → tie-breakers) |
| --- | --- | --- |
| `0` | Input | original input order (no reordering) |
| `1` | **Largest First** (default) | area ↓, bbox-area ↓, max bbox dim ↓, original index ↑ |
| `2` | Smallest First | area ↑, bbox-area ↑, max bbox dim ↑, original index ↑ |
| `3` | Longest First | max bbox dim ↓, area ↓, bbox-area ↓, original index ↑ |
| `4` | Widest First | bbox width ↓, area ↓, bbox-area ↓, original index ↑ |
| `5` | Random | deterministic Fisher–Yates seeded by the component **Seed** |

Sort keys are taken from each part's **outer nesting polyline** (absolute polygon area + its
axis-aligned bounding box). The **original input index is always the final tie-breaker**, so the
order is deterministic for identical input. Sheets are never reordered.

## Outputs always stay in INPUT order (solver "visit order")

The ordering is applied as the solver **visit order**, NOT by mutating `nest_geo`:

- `nest_geo.compute_part_order(orderMode, seed)` returns a permutation `visit[]` where
  `visit[v] = originalGroupIndex`. It only *reads* the outer rings — it never reorders anything.
- In `NpRun.Flatten`, parts are *fed to the solver* in `visit` order (so larger / more-constraining
  pieces settle first), but each flat part records its **original** group index
  (`flatGroup.Add(i)`), and `to_xy`, `output_transforms`, `output_polygon_sheet_ids`, the borders,
  and the geometry are all keyed by that original index.

The result: the packing benefits from the ordering, but **every component output — Transforms,
Sheet Id, Borders, All Geo, Attributes — comes out in the original input order, identical-order to
`Order = Input`, for every Order mode.** This is required because callers apply the **Transforms**
output to their own *un-reordered* input geometry; if the outputs were permuted, the transforms
would land on the wrong parts.

`nest_geo` is never mutated by ordering, so the per-item lists (`geometry`, `attributes`,
`geometry_attributes`, `copies`, `rotations`, `indices`, `boundary_curves_non_sorted`) and the
group-level lists (`boundary_sorted`, `geometry_sorted`, `disply_texts`) all stay in their original
order and every embedded-index mapping is trivially preserved.

## Implementation

### C# (Grasshopper layer — where `nest_geo` and attribute mapping already live)

- [`nest_rhino_lib/part_order.cs`](nest_rhino_lib/part_order.cs) — **`part_order.compute_order_permutation(...)`**:
  the pure ordering core (no Rhino types). Given the per-group sort keys it returns a permutation
  `perm` where `perm[newPos] = originalGroupIndex`. Pulled out into its own Rhino-free file so it
  can be unit-tested headless.
- [`nest_rhino_lib/nest_geo.cs`](nest_rhino_lib/nest_geo.cs) — **`nest_geo.compute_part_order(int orderMode, int seed)`**:
  computes the sort keys from the Rhino geometry and calls `compute_order_permutation`, returning the
  `visit[]` permutation. Returns the identity for `orderMode <= 0` (Input). Does **not** mutate
  `nest_geo`.
- [`grasshopper/nest_options_catalog.cs`](grasshopper/nest_options_catalog.cs) — adds the `order`
  Choice (`Input … Random`, default `1`) to `Collision()`, inserted before `fit`.
- [`grasshopper/component_nest.cs`](grasshopper/component_nest.cs) — parses `order` and `seed` by
  name and passes them to `NpRun.Flatten(...)`. `Flatten` calls `compute_part_order` and feeds the
  solver in `visit` order while keying `flatGroup` / `to_xy` / all outputs by the **original** group
  index — so outputs stay in input order.

Option position note: inserting `order` before `fit` is safe — `NpRun.Flatten` only reads the
first three numeric option rows positionally (`GetP(0..2)` = rotations / seed / starts); everything
after is parsed by name.

### Tests

[`src/opennest_2_tests`](../opennest_2_tests) — a net8.0 console app that links `part_order.cs`
directly (no RhinoCommon / Grasshopper reference), so it runs on any machine without Rhino:

```
dotnet run -c Release --project src/opennest_2_tests
```

Covers (mapping to the design note's acceptance criteria):

- **Test 1** LargestFirst = descending area, identical across repeated runs (determinism).
- **Test 2/3/4** Smallest / Longest / Widest first orderings.
- **Test 5** Tie-break determinism (all-equal → identity via original-index tie-break; equal-area
  → bbox-area tie-break).
- **Test 6** Random is reproducible for a given seed, is a valid permutation, and varies across seeds.
- **Modes 1–5** each return a **valid bijective permutation** — the property that guarantees the
  parallel group lists stay aligned (i.e. attributes/labels/transforms never get swapped between
  parts; design-note Tests 3 & 4).

All 15 checks pass. The end-to-end solve and the actual reordering of Rhino `boundary_sorted`
records still require the Rhino/Grasshopper host (design-note Test 5's NFP comparison); the
bijection check is the headless proxy for the mapping-preservation property.

## Notes

- Parts only — sheets are never reordered, and holes are never sorted away from their parent part.
- Absolute polygon area is the primary Largest/Smallest key (orientation-agnostic); bounding-box
  area is only a tie-breaker.
- `Input` remains available for debugging or for geometry the user has intentionally pre-sorted
  upstream.
