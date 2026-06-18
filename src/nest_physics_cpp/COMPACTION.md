# Fix: Bottom-Left compaction left-margin gap

## Symptom

With `Compact = Bottom-Left` (or `Multi`), a sheet whose parts were already
valid and non-overlapping could still float away from the sheet's left/bottom
border, leaving an avoidable margin:

```text
+----------------------------------------------------+
|                                                    |
|    [part A] [part B] [part C]                      |   <- before
|                                                    |
+----------------------------------------------------+
 ^^^ avoidable left margin

+----------------------------------------------------+
|                                                    |
|[part A] [part B] [part C]                          |   <- after
|                                                    |
+----------------------------------------------------+
```

## Root cause

The per-strip `compact_left(...)` pass (`solver/driver.hpp`) slides each placed
part individually as far `-x` then `-y` as collision allows. Because a part is
blocked by its **neighbours**, the group as a whole can stay offset from the
sheet origin even though a **rigid translation of the entire group** would be
safe. Nothing in the output pipeline re-pinned the emitted per-sheet group to
`(0, 0)`.

## Fix

A final per-sheet normalization pass, `normalize_sheets_to_bottom_left(...)` in
[`nest_physics_capi.cpp`](nest_physics_capi.cpp), runs after the existing
`fill_sheet_gaps(...)` and `drop_invalid_placements(...)` passes and before the
output transforms are written:

```cpp
for (int round = 0; round < 6; ++round) {
    recompact_sheets(res, parts, holes_arg, sheet_w, sheet_h);                // slide each part bottom-left
    normalize_sheets_to_bottom_left(res, parts, holes_arg, sheet_w, sheet_h); // pin group -> clean gaps
    if (fill_sheet_gaps(res, parts, holes_arg, sheet_w, sheet_h) == 0) break; // pull spills forward; stop when none move
}
drop_invalid_placements(res, parts, holes_arg, sheet_w, sheet_h);
recompact_sheets(res, parts, holes_arg, sheet_w, sheet_h);                    // settle the last pulled-in parts
normalize_sheets_to_bottom_left(res, parts, holes_arg, sheet_w, sheet_h);     // final pin to (0,0)
```

The consolidate→fill cycle is **iterated to convergence**, not run once. This is
load-bearing and was found the hard way: `fill_sheet_gaps` can only seat a part
into space that is **clean** (contiguous, slid bottom-left, group pinned) at the
moment it runs — but the passes interact. Recompacting opens fresh full-height
gaps (especially between irregular / leaning parts that settle apart), and every
part the fill pulls forward shifts its target sheet, so the *next* recompact opens
*another* gap. A single recompact→fill therefore leaves visually-obvious gaps
unfilled: the clean column only appears on the settle that happens *after* the
fill which created it. Looping (recompact → normalize → fill) until a round pulls
nothing forward lets each newly-opened gap get used. `fill_sheet_gaps` returns the
number of parts it moved so the loop can detect convergence; the bound (6) is a
backstop. All three passes are verified-moves-only, so iterating can only tighten
and fill — never overlap.

Diagnosed via an instrumented build: the fill logged `rejOcc` (every candidate
position overlapped an existing part) on the layout it saw, while a `shapely`
check on the *exported* (post-settle) layout showed the column was genuinely
clear — proving the clean gap materialised only after fill had already run.

## Per-sheet recompaction (`recompact_sheets`)

`compact_left` runs **once on the long multi-sheet strip**, where a part can be
blocked by a neighbour that the column-cut then moves to a *different* sheet.
After the cut, each emitted sheet is an independent set with room the strip pass
never used — worst on the **spill sheets**, which get a smaller strip budget
(0.25 vs sheet 0's 0.65) and pack loosely (observed: a 40-unit internal gap and a
half-empty last sheet). `recompact_sheets` re-runs the exact bottom-left
slide-to-contact **per emitted sheet** so each part settles against its true
on-sheet neighbours. Same exact `brute_overlap` feasibility (bbox-gated), monotone
in −x then −y → never creates an overlap or leaves the sheet; compact-only.

For each sheet it:

1. Measures the transformed collision geometry's `(minX, minY)`.
2. Translates **every** placement on that sheet by `(-minX, -minY)` — one rigid
   shift for the whole group, so relative layout is preserved.
3. Commits the shift to both `pl.d_transf` and the cached `pl.verts`. Sheet IDs
   are never touched.

### Why it is safe

- A rigid whole-group translation preserves all relative positions, so
  **part-to-part overlaps cannot appear** — they are not re-checked.
- Before committing, the move is validated against the sheet bounds
  `[0, sheet_w] × [0, sheet_h]` and, when the sheet has holes, against each hole
  using the same `bbox_overlap(...)` / `brute_overlap(...)` primitives used
  elsewhere. If the shift would leave the sheet or clash a hole, that sheet is
  left unchanged.

### Behaviour guarantees

| Compact mode | `g_final_compact` | Normalization runs? |
| --- | --- | --- |
| Off (`0`) | false | **No** — output is byte-identical to baseline |
| Bottom-Left (`1`) | true | Yes |
| Multi (`2`) | true | Yes |

The pass returns immediately when `!g_final_compact`, so **`Compact = Off` is
unchanged**.

## Grasshopper wiring fix

The component previously collapsed the three-way `Compact` choice to a `bool`,
so `Multi` was indistinguishable from `Bottom-Left`. In
[`component_nest.cs`](../opennest_2/grasshopper/component_nest.cs) the option is
now carried as an integer mode end-to-end:

- `bool compact` → `int compactMode` (default `1`)
- parsed with `int.TryParse` (`compactMode = cv`) instead of `compact = (cv != 0.0)`
- `Flatten(...)` signature and call take `int compactMode`
- `np.final_compact = compactMode` (was `compact ? 1 : 0`)

The native side already distinguished the modes:

```cpp
g_final_compact    = (P.final_compact != 0);   // any compaction
g_compact_multidir = (P.final_compact >= 2);   // Multi
```

so `Compact = Multi` now correctly sends `final_compact = 2`.

## Acceptance criteria

1. **Rectangular sheet, three parts, left margin** (`Bottom-Left`): final group
   has `minX ≈ 0`, no overlaps, no out-of-bounds.
2. **Compact Off regression**: normalization does not run; output unchanged.
3. **Sheet holes**: normalization commits only if the whole-group translation
   does not enter a hole or leave the sheet; otherwise the sheet is untouched.
4. **Multi from Grasshopper**: C# sends `final_compact = 2` →
   `g_compact_multidir = true`.

## Notes

The fix is conservative: it does not re-nest or reorder parts. It only removes
avoidable global sheet margins after the result is already valid, targeting the
observed left-gap issue without changing the collision optimizer.
