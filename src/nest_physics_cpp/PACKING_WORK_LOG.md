# OpenNestCollision — packing-quality work log (branch `sheet_compact`)

A chronological record of the problems tackled in the physics nesting solver
(`nest_physics.dll`), what was tried, **what worked, and what didn't**. Written so
the next person (or the zero-magic-constant rewrite) doesn't repeat dead ends.

The solver: a strip packer (fixed sheet *height*, variable *width*) that minimizes
strip width via a penalty/separation relaxer (`solver/optimizer.hpp`), driven
greedily sheet-by-sheet (`solver/driver.hpp::greedy_fill`): pack all remaining
parts into one strip, slice off the `[0, sheet_w]` column as a finished sheet,
carry the spill to the next sheet. C ABI + post-passes live in
`nest_physics_capi.cpp`.

---

## 1. Rotation drift — the "Wiggle" option ✅ SUCCEEDED

**Symptom:** tall strip parts came out tilted a few degrees off-axis, leaving
triangular dead-zones; *more iterations made it worse*.

**Root cause:** parts default to **free continuous rotation** (`build_part`,
`driver.hpp`). The refinement step *wiggles* rotation (`wiggle = kind==Continuous`,
`sampler.hpp`), so parts drift off the sampled angle; more relaxation = more drift.
`num_rotations` only set the initial-placement *sample* count, never a constraint.

**Fix:** added a **Wiggle** option (Collision catalog, `nest_options_catalog.cs`,
default **Off**). Off feeds each part `part_rotations = num_rotations` (discrete) so
the solver samples the same orientations but **locks** rotation in refinement
(`wiggle=false`). Verified the only continuous-vs-discrete difference is the wiggle
flag, so it's behaviour-identical except no drift. **C#-only change.**

**Outcome:** tilting gone, packs tighter. Confirmed by user.

---

## 2. Cross-sheet gap-fill / "trivial room" ✅ SUCCEEDED (after several misfires)

**Symptom:** a sheet ~70–80% full while parts spilled to a near-empty later sheet,
with an obvious gap the spill would fit.

**Misfire A (insufficient):** added one `recompact_sheets` *before*
`fill_sheet_gaps`. Didn't help — the clean gap only appears after the *whole group
is pinned* (`normalize_sheets_to_bottom_left`), which ran after fill.

**Misfire B (insufficient):** ran `recompact → normalize → fill`. Still failed —
because the gap a fill needs often opens only on the settle *after* the fill that
created it (parts shift as movers are pulled in; leaning parts settle apart).

**Fix B (worked):** **iterate** `recompact → normalize → fill_sheet_gaps` until a
round pulls nothing forward (`fill_sheet_gaps` returns a moved-count). Each
newly-opened gap gets a chance. All verified-moves-only.

**Then: a deployment red herring 🐞** — fixes "didn't work" because the **native
DLL wasn't actually loaded**: Rhino caches `nest_physics.dll` in-process; reloading
the `.gha` or recomputing does **not** swap it — **Rhino must be fully restarted**.
Also Rhino 8 keeps **two** copies (`…/2.86.0.0/nest_physics.dll` for GH1 and
`…/grasshopper2/nest_physics.dll` for GH2). Diagnosed by hash-comparing the package
copies. *Lesson: always verify the running DLL hash + full Rhino restart.*

**Then: a real `recompact` bug 🐞→✅** — a sheet had two gaps (mid + right) that
**summed** to enough for a strip; the right block provably *could* slide left to
merge them (shapely-confirmed) but didn't. Cause: the slide routine bailed via
`if (!feasible(0)) return 0; // already in contact` — but `feasible(0)` tested *all*
neighbours, so a part **touching a neighbour on the side opposite the slide
direction** (interlocked leaning parts touch their right neighbour) was frozen even
though sliding *left* was free. **Fix:** removed that guard; the bisection already
returns 0 when genuinely blocked in the slide direction. Confirmed working.

---

## 3. "More iterations doesn't help / can be worse" → solve-loop rework ✅ (mostly)

**User insight (correct):** the relaxer *already* keeps its best — but by **strip
width**, while the true objective is **sheet count + fullness after cut +
consolidation**. Those don't track: a narrower strip can cut/consolidate *worse*.
And whatever the *last* iteration produced was emitted.

**Why same seed + different iteration count differ:** the seed only fixes the RNG
*sequence*; iteration count is *how far down it runs*, and the compression shrink
schedule is parameterized by the budget. More iters = a genuinely different (often
less-reducible) layout.

**Rework:** in `np_nest`,
- `finalize(raw)` — consolidation pipeline as a function (remap → holes-first →
  `fill_cavities` → iterated recompact/normalize/fill → drop-invalid → settle).
- `score_nest()` — score by `(unplaced, sheets, last-sheet width)`, recomputed from
  placements (consolidation doesn't refresh counts/widths).
- **Candidate loop** keeping the best, warm-restarting sheet 0 from the best
  attempt's strip (`run_strip`/`greedy_fill` gained an `ext_init` / `warm_sheet0`).

**Outcome:** correct framework, but with one candidate at typical iter counts it was
still non-monotone — fixed later by multi-candidate (§5).

**❌ FAILED: `NP_CMPR_SHARE`** — exposed a knob to shift budget from exploration to
compression (raise density). User tried 0.4/0.6 → **no change**. The bottleneck was
never strip density; it was sheet *assignment*. (Knob left in, default 0.2.)

---

## 4. Global sheet reduction — shuffle parts between sheets ✅ (the core capability)

**User's real problem:** parts fit *exactly* in N sheets but the solver gives N+1;
every sheet has slack; the last sheet's parts don't fit any single gap, but
**shuffling parts between sheets** would fit. The greedy + insert-only gap-fill
cannot do this — they never *displace* committed parts.

**Built:** `reduce_sheets` (`nest_physics_capi.cpp`) — find the **sparsest** sheet,
try to **empty** it by re-relaxing each *target* sheet *together with* the movers,
so the target's own parts **shuffle aside** to make room. Oracle = `fit_one_sheet`
(re-pack a set into one bin; fits iff width ≤ sheet_w **and verified overlap-free**).
Commits only when a whole sheet empties (else reverts), renumbers.

The journey to make it usable:

- **🐞 88s/solve:** first version called the full *parallel* relaxer hundreds of
  times. ✅ Fixed with: single-worker oracle, per-mover assignment, hard cap on
  oracle calls.
- **🐞 Hangs (iter 1, 2000):** seed-retry with no ceiling re-ran the costly oracle.
  ✅ Fixed with **hard total call cap** + **area-feasibility pre-check** (free area
  on other sheets ≥ this sheet's area, else provably impossible → skip, zero calls;
  this is the user's "compare occupied vs total area" idea) + **lower-bound stop**
  (`ceil(total_area/sheet_area)` — provably optimal, stop).
- **🐞 Still missed reductions (3000→5):** the spilled parts were full-height strips
  needing the target to re-pack to **94–98% density**; a weak cold oracle gave
  **false negatives**. Tried: stronger oracle (more workers/budget), seed-retry with
  **target-order rotation** (so retries explore different greedy assignments). Helped
  but whack-a-mole (3000 ok → 3200 broke).
- **✅ Warm-start oracle:** build the re-pack's initial layout from the **target's
  current dense pack + the mover dropped in a corner** (`StripProblem::place_item` +
  `save()` → `run_strip` `ext_init`). Confirming "can it absorb a mover" becomes a
  fast, reliable *settle* instead of a cold re-derivation.
- **🐞 CRITICAL — collisions (all counts):** warm-start drops the mover overlapping;
  the oracle accepted on `width ≤ sheet_w` **alone**, but width ≤ sheet_w does **not**
  imply overlap-free (an unseparated overlapping part doesn't widen the strip) →
  committed colliding parts. ✅ **Fix:** `fit_one_sheet` now *explicitly verifies*
  in-bounds + no part-part + no part-hole overlap (`brute_overlap`) before accepting.
  *Lesson: never trust a derived metric (width) as a feasibility proxy.*

---

## 5. Reliability + monotonicity across iteration counts ✅

After §4, results were **valid** but: 400–2000 → 4, **3000/3200 → 5**, low iters → 5.

- **❌ Adaptive budget escalation alone:** start cheap, escalate the re-pack budget
  ×1.8 on failure. Didn't crack 3000/3200 — their *single base layout* defeats the
  greedy reduction regardless of re-pack strength.
- **✅ Multi-candidate keep-best:** key data — 2000→4 and 4000→4 but 3000→5, so it's
  the *base layout*, not the iter count; and ~1000-iter layouts reduce reliably.
  So: run several **diverse** candidates, **reduce each**, **keep the best**, and
  **early-exit at the lower bound**. High iter counts now behave like the reliable
  1000 case. This is just **multi-start** — principled, not tuned.
- **🐞 30000 → 5 (regression):** with candidate count capped, `per_cand = budget/N`
  grew to 7500 → *deep* (less-reducible) layouts again. ✅ **Fix:** cap per-candidate
  *depth* — `per_cand = min(budget/N, cand_cap)`. Extra Iterations buy **diversity**
  (more candidates), never **depth**. (General principle: over-relaxing a candidate
  past convergence chases strip-width into less-reducible configs.)

**Final sweep (hash `6834E36F`):** 400/500/1000/2000/3000/3200/4000/10000/12000/
**30000** → **valid 4**, ~15–25s. iter 1–200 → 5 (too few iterations for a usable
base layout — preview-quality, expected).

---

## Key principles learned (carry these forward)

1. **The relaxer optimizes the wrong objective** (strip width, not sheet count). Most
   surprises trace back to this.
2. **More relaxation ≠ better nest.** Past convergence, deeper relaxation produces
   *less-reducible* layouts. Cap candidate depth; spend extra budget on diversity.
3. **Robustness = diversity + keep-best** (multi-start), not any single magic budget.
4. **Reduction must shuffle** (displace committed parts via re-relaxation), not just
   insert into frozen gaps.
5. **Warm-start** the re-pack oracle from the existing dense pack — fast *and*
   reliable for tight fits.
6. **Never trust a proxy for feasibility** — always verify overlap-free explicitly.
7. **Area lower bound** (`ceil(ΣpartArea / sheetArea)`) is the stop signal: provably
   optimal, and the area-feasibility pre-check kills impossible work for free.
8. **Deployment:** native DLL needs a **full Rhino restart**; mind the GH1 vs
   `grasshopper2/` copies; verify by hash.

## Current config / knobs (env vars)

- `NP_REDUCE=0` — disable sheet reduction.
- `NP_CANDS` (default 4) — max diverse candidates.
- `NP_CAND_CAP` (default 1000) — per-candidate relaxation depth cap.
- `NP_REDUCE_BUDGET` / `NP_REDUCE_BUDGET_MAX` (1000 / 5000) — re-pack relax budget
  (adaptive, escalates on failure).
- `NP_REDUCE_CALLS` (default 50) — hard cap on oracle calls per reduction.
- `NP_REDUCE_WORKERS` (default 4) — oracle worker pool.
- `NP_CMPR_SHARE` (default 0.2) — exploration/compression budget split (low impact).

## Known limitations / honest caveats

- **The Iterations slider saturates** beyond ~`NP_CANDS × NP_CAND_CAP` (~4000): more
  iterations genuinely don't improve the nest (diminishing returns, made explicit).
- **Low iteration counts (≲200)** give a poor base layout → may not reach the
  optimum. They're preview-quality.
- `cand_cap` / `max_cand` are **general defaults** (convergence depth, diversity
  count), but they ARE constants. The next branch replaces `cand_cap` with
  **run-each-candidate-to-plateau** (no-improvement stop) so there is no per-candidate
  budget constant at all — Iterations then purely controls candidate count.
- The reduction is a **greedy heuristic** (empty the sparsest sheet into the others).
  A layout requiring a *global* multi-sheet reshuffle (A→B, B→C simultaneously) is not
  expressible; multi-candidate diversity sidesteps most such cases, but a true global
  multi-bin re-pack remains the ultimate (unbuilt) lever.

## Dev tools (untracked, in scratchpad)

`dxf_parse.py` / `dxf_spline.py` (Cox–de Boor B-spline eval) / `dxf_analyze.py`
(per-sheet util + enclosed-void flood-fill) / `dxf_zoom.py` / shapely exact
free-rect + overlap tests — parse, render, and measure debug DXFs.
`compact_test.cpp` (proves `compact_left` closes gaps in isolation).
