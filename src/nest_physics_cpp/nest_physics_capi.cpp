// Implementation of the nest_physics C ABI (see nest_physics_capi.h). Drives the SAME solver as the
// CLI exe via solver/driver.hpp (penetration-depth overlap proxy, USE_DEPTH_PROXY=1 by default).
#include "solver/driver.hpp"
#include "nest_physics_capi.h"
#include <vector>
#include <cmath>
#include <thread>
#include <algorithm>
#include <cstdlib>
#include <set>

using namespace nest;

// dedup consecutive points + drop the closing duplicate (Polygon::create rejects duplicates).
static std::vector<Point> clean_ring(std::vector<Point> pts) {
    if (pts.size() >= 2 && pts.front() == pts.back()) pts.pop_back();
    std::vector<Point> clean;
    for (auto& p : pts) if (clean.empty() || !(clean.back() == p)) clean.push_back(p);
    if (!clean.empty() && clean.size() >= 2 && clean.front() == clean.back()) clean.pop_back();
    return clean;
}

static std::vector<Point> read_poly(const double* xy, int nverts, int& cursor) {
    std::vector<Point> pts;
    pts.reserve((usize)nverts);
    for (int k = 0; k < nverts; ++k) {
        pts.push_back(Point((f32)xy[2 * cursor], (f32)xy[2 * cursor + 1]));
        ++cursor;
    }
    return pts;
}

// Live-preview support: np_poll_layout (called from the host's UI thread) needs the part-centering
// offsets (craw) + the solver-part -> original-input index mapping that np_nest builds. Stash them
// globally for the duration of a solve, guarded by g_live.mtx.
static std::vector<int>   g_poll_orig_index;
static std::vector<Point> g_poll_craw;

// FILL-HOLES post-pass: relocate smaller placed parts INTO larger parts' cavities wherever they fit
// with no overlap. The width-minimizing relaxation only uses a hole when it shrinks the strip; on a
// roomy sheet it leaves parts in open space. This pass actively pulls them into cavities (material
// efficiency) — deterministic, and it only commits a move that is verified collision-free, so it can
// never create an overlap. Operates on the final placements (sheet-local frame).
static void fill_cavities(Sheets& res, const std::vector<std::pair<Part, usize>>& parts,
                          const std::vector<std::vector<Polygon>>& part_holes_centered) {
    auto& P = res.placements;
    int N = (int)P.size();
    if (N == 0) return;
    const f32 TWO_PI = 6.28318530718f;
    const int NROT = 16;    // orientations tried when fitting a part into a cavity (handles parts that only fit rotated)
    const int G = 24;       // position-grid resolution inside a cavity

    // Every cavity (a placed hole) across ALL sheets. Hole geometry comes from the side-table (the
    // engine is solid/hole-unaware), placed via the host's transform.
    struct Cavity { int host; Polygon poly; int sheet; std::vector<Polygon> occ; f32 area; };
    std::vector<Cavity> cavities;
    for (int bi = 0; bi < N; ++bi) {
        usize bc = P[bi].color_id; if (bc >= parts.size() || bc >= part_holes_centered.size()) continue;
        const std::vector<Polygon>& bholes = part_holes_centered[bc];
        if (bholes.empty()) continue;
        AffineTransform bT = P[bi].d_transf.compose();
        for (const auto& h : bholes) {
            Cavity cv{bi, h.transform_clone(bT), P[bi].sheet, {}, 0.0f};
            cv.area = cv.poly.area;
            // Seed occupants with any part the RELAXATION already placed (partly) inside this cavity, so
            // a relocated part is checked against them too (otherwise the move could overlap one of them).
            for (int k = 0; k < N; ++k) {
                if (k == bi || P[k].sheet != cv.sheet || (usize)P[k].color_id >= parts.size()) continue;
                Polygon kp = parts[P[k].color_id].first.collision_shape->transform_clone(P[k].d_transf.compose());
                if (brute_overlap(kp, cv.poly)) cv.occ.push_back(std::move(kp));
            }
            cavities.push_back(std::move(cv));
        }
    }
    if (cavities.empty()) return;

    // Seat parts LONGEST-dimension-first (then area): long/thin parts need a contiguous slot, so claim
    // them before the grid fragments the cavity; bulky parts and small fillers follow.
    std::vector<int> order(N);
    for (int i = 0; i < N; ++i) order[i] = i;
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
        const Polygon* pa = ((usize)P[a].color_id < parts.size()) ? parts[P[a].color_id].first.collision_shape.get() : nullptr;
        const Polygon* pb = ((usize)P[b].color_id < parts.size()) ? parts[P[b].color_id].first.collision_shape.get() : nullptr;
        f32 da = pa ? pa->diameter : 0.0f, db = pb ? pb->diameter : 0.0f;
        if (da != db) return da > db;
        return (pa ? pa->area : 0.0f) > (pb ? pb->area : 0.0f); });

    std::vector<char> relocated(N, 0);
    for (int oi = 0; oi < N; ++oi) {
        int si = order[oi];
        if (relocated[si]) continue;
        usize sc = P[si].color_id; if (sc >= parts.size()) continue;
        const Polygon& sshape = *parts[sc].first.collision_shape;
        bool done = false;
        for (auto& cav : cavities) {
            if (done) break;
            if (cav.host == si || sshape.area >= cav.area) continue;     // not its own hole; must be smaller than the cavity
            for (int r = 0; r < NROT && !done; ++r) {
                f32 ang = TWO_PI * (f32)r / (f32)NROT;
                Polygon srot = sshape.transform_clone(RigidTransform(ang, 0.0f, 0.0f).compose());   // rotate about origin
                if (srot.bbox.width() > cav.poly.bbox.width() + 1e-3f ||
                    srot.bbox.height() > cav.poly.bbox.height() + 1e-3f) continue;
                f32 spanx = cav.poly.bbox.width() - srot.bbox.width(), spany = cav.poly.bbox.height() - srot.bbox.height();
                for (int iy = 0; iy <= G && !done; ++iy)
                    for (int ix = 0; ix <= G && !done; ++ix) {
                        f32 tx = cav.poly.bbox.x_min - srot.bbox.x_min + (spanx > 0 ? spanx * (f32)ix / (f32)G : 0.0f);
                        f32 ty = cav.poly.bbox.y_min - srot.bbox.y_min + (spany > 0 ? spany * (f32)iy / (f32)G : 0.0f);
                        Polygon cand = srot.transform_clone(AffineTransform::from_translation(tx, ty));
                        bool inside = true;
                        for (const auto& v : cand.vertices) if (!collides(cav.poly, v)) { inside = false; break; }
                        if (!inside) continue;
                        // No poking through the hole wall into the host's material: with every cand vertex
                        // inside the cavity ring, additionally require no cand edge to cross a ring edge.
                        // Together these certify cand lies WHOLLY within the cavity. (The engine is now
                        // solid / hole-unaware, so a donut-overlap test would wrongly reject an in-cavity part.)
                        bool crosses = false;
                        for (usize ei = 0; ei < cand.n_vertices() && !crosses; ++ei)
                            for (usize ej = 0; ej < cav.poly.n_vertices(); ++ej)
                                if (collides(cand.edge(ei), cav.poly.edge(ej))) { crosses = true; break; }
                        if (crosses) continue;
                        bool clash = false;
                        for (const auto& o : cav.occ) if (brute_overlap(cand, o)) { clash = true; break; }
                        if (clash) continue;
                        P[si].d_transf = RigidTransform(ang, tx, ty);            // commit: new pose of the centered shape
                        P[si].verts = cand.vertices;
                        P[si].sheet = cav.sheet;
                        cav.occ.push_back(std::move(cand));
                        relocated[si] = 1; done = true;
                    }
            }
        }
    }

    // Compact sheet indices (a sheet emptied by cross-sheet relocation must not be emitted) + recount.
    int ns = res.n_sheets > 0 ? res.n_sheets : 1;
    std::vector<int> used(ns, 0);
    for (auto& p : P) if (p.sheet >= 0 && p.sheet < ns) used[p.sheet] = 1;
    std::vector<int> remap(ns, -1); int next = 0;
    for (int s = 0; s < ns; ++s) if (used[s]) remap[s] = next++;
    for (auto& p : P) if (p.sheet >= 0 && p.sheet < ns && remap[p.sheet] >= 0) p.sheet = remap[p.sheet];
    res.n_sheets = next > 0 ? next : res.n_sheets;
}

// DROP INVALID placements (g_drop_invalid): a part the solver could not actually fit can be left reported
// on a sheet while it hangs OUT OF BOUNDS (x/y outside [0,sheet_w]x[0,sheet_h]) or overlaps a sheet hole —
// i.e. it consumed a sheet for nothing. Demote every such placement to UNPLACED (remove it from the result)
// so the host lays it out OUTSIDE the sheets. Sheets are recounted (a sheet emptied this way is dropped).
static void drop_invalid_placements(Sheets& res, const std::vector<std::pair<Part, usize>>& parts,
                                    const std::vector<std::vector<Polygon>>& per_sheet_holes,
                                    f32 sheet_w, f32 sheet_h) {
    if (!g_drop_invalid) return;
    auto& P = res.placements;
    const f32 TOL = 1.0f;
    auto holes_for = [&](int s) -> const std::vector<Polygon>* {
        if (per_sheet_holes.empty()) return nullptr;
        usize hi = (s >= 0 && s < (int)per_sheet_holes.size()) ? (usize)s : per_sheet_holes.size() - 1;
        return &per_sheet_holes[hi];
    };
    std::vector<SheetPlacement> keep; keep.reserve(P.size());
    for (auto& pl : P) {
        usize c = pl.color_id;
        if (c >= parts.size()) { keep.push_back(pl); continue; }
        Polygon poly = parts[c].first.collision_shape->transform_clone(pl.d_transf.compose());
        bool valid = poly.bbox.x_min >= -TOL && poly.bbox.y_min >= -TOL &&
                     poly.bbox.x_max <= sheet_w + TOL && poly.bbox.y_max <= sheet_h + TOL;
        if (valid) {
            if (const std::vector<Polygon>* H = holes_for(pl.sheet))
                for (const auto& h : *H)
                    if (bbox_overlap(poly.bbox, h.bbox) && brute_overlap(poly, h)) { valid = false; break; }
        }
        if (valid) keep.push_back(pl);   // else: dropped -> the part stays unplaced (out_sheet_id == -1)
    }
    if (keep.size() == P.size()) return;
    P.swap(keep);
    int ns = res.n_sheets > 0 ? res.n_sheets : 1;
    std::vector<int> used(ns, 0);
    for (auto& p : P) if (p.sheet >= 0 && p.sheet < ns) used[p.sheet] = 1;
    std::vector<int> remap(ns, -1); int next = 0;
    for (int s = 0; s < ns; ++s) if (used[s]) remap[s] = next++;
    for (auto& p : P) if (p.sheet >= 0 && p.sheet < ns && remap[p.sheet] >= 0) p.sheet = remap[p.sheet];
    res.n_sheets = next;
}

// Minimum bounding height of a polygon over all rotations (= its minimum width): rotate the verts and take
// the smallest (max_y - min_y) across `samples` orientations spanning [0,pi). A part whose min width exceeds
// the strip height can't fit the sheet at ANY orientation, so it must be set aside (else it poisons the nest).
static f32 min_bounding_height(const Polygon& p, int samples) {
    const auto& V = p.vertices;
    if (V.empty()) return 0.0f;
    const f32 PI = 3.14159265358979f;
    f32 best = std::numeric_limits<f32>::max();
    for (int k = 0; k < samples; ++k) {
        f32 a = PI * (f32)k / (f32)samples;
        f32 c = std::cos(a), s = std::sin(a);
        f32 mn = std::numeric_limits<f32>::max(), mx = -mn;
        for (const auto& v : V) { f32 y = s * v.x + c * v.y; if (y < mn) mn = y; if (y > mx) mx = y; }
        f32 h = mx - mn; if (h < best) best = h;
    }
    return best;
}

// HOLES-FIRST pre-pairing (g_holes_first): BEFORE the sheet nest, assign smaller parts INTO bigger parts'
// holes (in the host's CENTERED frame, where the holes live in part_holes_centered). Each assigned small is
// removed from the main nest and rides inside its host; after the host is placed, the small's sheet pose =
// host_transform o rel. Mirrors fill_cavities' fit test (vertices inside the hole ring + no edge crossing +
// no clash with siblings already placed in that hole) but in centered (un-placed) coordinates. Returns the
// pairs (small,host,rel); `deferred[i]` marks the smalls removed from the main nest.
struct HolePair { int small; int host; RigidTransform rel; };
static std::vector<HolePair> precompute_hole_pairs(
        const std::vector<std::pair<Part, usize>>& parts,
        const std::vector<std::vector<Polygon>>& part_holes_centered,
        std::vector<char>& deferred) {
    int N = (int)parts.size();
    deferred.assign((size_t)N, 0);
    std::vector<HolePair> pairs;
    const f32 TWO_PI = 6.28318530718f;
    const int NROT = 16, G = 24;
    for (int h = 0; h < N; ++h) {
        if ((usize)h >= part_holes_centered.size()) continue;
        const std::vector<Polygon>& holes = part_holes_centered[(usize)h];
        for (const auto& hole : holes) {
            std::vector<Polygon> occ;                  // smalls already seated in THIS hole
            f32 harea = hole.area;
            std::vector<int> cand;                     // unpaired parts smaller than the hole, biggest first
            for (int s = 0; s < N; ++s)
                if (s != h && !deferred[(size_t)s] && parts[(size_t)s].first.collision_shape &&
                    parts[(size_t)s].first.collision_shape->area < harea)
                    cand.push_back(s);
            std::stable_sort(cand.begin(), cand.end(), [&](int a, int b) {
                return parts[(size_t)a].first.collision_shape->area > parts[(size_t)b].first.collision_shape->area; });
            for (int s : cand) {
                if (deferred[(size_t)s]) continue;
                const Polygon& ss = *parts[(size_t)s].first.collision_shape;
                bool done = false;
                for (int r = 0; r < NROT && !done; ++r) {
                    f32 ang = TWO_PI * (f32)r / (f32)NROT;
                    Polygon srot = ss.transform_clone(RigidTransform(ang, 0.0f, 0.0f).compose());
                    if (srot.bbox.width() > hole.bbox.width() + 1e-3f || srot.bbox.height() > hole.bbox.height() + 1e-3f) continue;
                    f32 spanx = hole.bbox.width() - srot.bbox.width(), spany = hole.bbox.height() - srot.bbox.height();
                    for (int iy = 0; iy <= G && !done; ++iy)
                        for (int ix = 0; ix <= G && !done; ++ix) {
                            f32 tx = hole.bbox.x_min - srot.bbox.x_min + (spanx > 0 ? spanx * (f32)ix / (f32)G : 0.0f);
                            f32 ty = hole.bbox.y_min - srot.bbox.y_min + (spany > 0 ? spany * (f32)iy / (f32)G : 0.0f);
                            Polygon cand_poly = srot.transform_clone(AffineTransform::from_translation(tx, ty));
                            bool inside = true;
                            for (const auto& v : cand_poly.vertices) if (!collides(hole, v)) { inside = false; break; }
                            if (!inside) continue;
                            bool cross = false;
                            for (usize ei = 0; ei < cand_poly.n_vertices() && !cross; ++ei)
                                for (usize ej = 0; ej < hole.n_vertices(); ++ej)
                                    if (collides(cand_poly.edge(ei), hole.edge(ej))) { cross = true; break; }
                            if (cross) continue;
                            bool clash = false;
                            for (const auto& o : occ) if (brute_overlap(cand_poly, o)) { clash = true; break; }
                            if (clash) continue;
                            pairs.push_back({s, h, RigidTransform(ang, tx, ty)});
                            occ.push_back(std::move(cand_poly));
                            deferred[(size_t)s] = 1; done = true;
                        }
                }
            }
        }
    }
    return pairs;
}

// SHEET GAP-FILL post-pass (g_fill_gaps): the greedy packs big-first and carries the spill to the next
// sheet, but a SMALLER part can be stranded on a later sheet while it would fit a GAP a bigger part left
// on an earlier sheet. This pass pulls such parts FORWARD: for each sheet (earliest first) it grid-searches
// every part currently on a LATER sheet (smallest-area first, with rotation) into the sheet's open free
// space. A move is committed only if the candidate lies wholly within [0,sheet_w]x[0,sheet_h], clear of
// every part already on that sheet AND every sheet hole (exact brute_overlap) — verified moves only, so it
// can never create an overlap; it can only fill gaps and empty later sheets. Sheets are recounted after.
// Returns the number of parts pulled forward (so the caller can iterate consolidate+fill to convergence).
static int fill_sheet_gaps(Sheets& res, const std::vector<std::pair<Part, usize>>& parts,
                            const std::vector<std::vector<Polygon>>& per_sheet_holes,
                            f32 sheet_w, f32 sheet_h) {
    if (!g_fill_gaps) return 0;
    auto& P = res.placements;
    int N = (int)P.size();
    int ns = res.n_sheets > 0 ? res.n_sheets : 1;
    if (N < 2 || ns < 2) return 0;               // only meaningful when there's a later sheet to pull from
    int nPlaced = 0;
    const f32 TWO_PI = 6.28318530718f;
    int NROT = 24, G = 40;                        // rotations x position-grid resolution per candidate (fine,
                                                  // so fragmented frame gaps are actually found). Env-tunable.
    if (const char* e = std::getenv("NP_GAP_ROT")) { int v = std::atoi(e); if (v > 0) NROT = v; }
    if (const char* e = std::getenv("NP_GAP_GRID")) { int v = std::atoi(e); if (v > 0) G = v; }

    auto holes_for = [&](int s) -> const std::vector<Polygon>* {
        if (per_sheet_holes.empty()) return nullptr;
        usize hi = (s >= 0 && s < (int)per_sheet_holes.size()) ? (usize)s : per_sheet_holes.size() - 1;
        return &per_sheet_holes[hi];
    };

    // smallest-area first: a small part is the one most likely to drop into a leftover gap.
    std::vector<int> order(N);
    for (int i = 0; i < N; ++i) order[i] = i;
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
        const Polygon* pa = ((usize)P[a].color_id < parts.size()) ? parts[P[a].color_id].first.collision_shape.get() : nullptr;
        const Polygon* pb = ((usize)P[b].color_id < parts.size()) ? parts[P[b].color_id].first.collision_shape.get() : nullptr;
        f32 aa = pa ? pa->area : 0.0f, ab = pb ? pb->area : 0.0f;
        return aa < ab; });

    for (int ts = 0; ts < ns; ++ts) {
        const std::vector<Polygon>* holes = holes_for(ts);
        std::vector<Polygon> occ;                // parts already on the target sheet (grows as we add)
        for (int k = 0; k < N; ++k)
            if (P[k].sheet == ts && (usize)P[k].color_id < parts.size())
                occ.push_back(parts[P[k].color_id].first.collision_shape->transform_clone(P[k].d_transf.compose()));

        for (int oi = 0; oi < N; ++oi) {
            int si = order[oi];
            if (P[si].sheet <= ts) continue;     // only pull a part FORWARD from a later sheet
            usize sc = P[si].color_id; if (sc >= parts.size()) continue;
            const Polygon& sshape = *parts[sc].first.collision_shape;
            bool placed = false;
            for (int r = 0; r < NROT && !placed; ++r) {
                f32 ang = TWO_PI * (f32)r / (f32)NROT;
                Polygon srot = sshape.transform_clone(RigidTransform(ang, 0.0f, 0.0f).compose());
                if (srot.bbox.width() > sheet_w + 1e-3f || srot.bbox.height() > sheet_h + 1e-3f) continue;
                f32 spanx = sheet_w - srot.bbox.width(), spany = sheet_h - srot.bbox.height();
                for (int iy = 0; iy <= G && !placed; ++iy)
                    for (int ix = 0; ix <= G && !placed; ++ix) {
                        f32 tx = -srot.bbox.x_min + (spanx > 0 ? spanx * (f32)ix / (f32)G : 0.0f);
                        f32 ty = -srot.bbox.y_min + (spany > 0 ? spany * (f32)iy / (f32)G : 0.0f);
                        Polygon cand = srot.transform_clone(AffineTransform::from_translation(tx, ty));
                        if (cand.bbox.x_min < -1e-3f || cand.bbox.y_min < -1e-3f ||
                            cand.bbox.x_max > sheet_w + 1e-3f || cand.bbox.y_max > sheet_h + 1e-3f) continue;
                        bool bad = false;
                        if (holes) for (const auto& h : *holes) {
                            if (!bbox_overlap(cand.bbox, h.bbox)) continue;
                            if (brute_overlap(cand, h)) { bad = true; break; }
                        }
                        if (bad) continue;
                        for (const auto& o : occ) {
                            if (!bbox_overlap(cand.bbox, o.bbox)) continue;
                            if (brute_overlap(cand, o)) { bad = true; break; }
                        }
                        if (bad) continue;
                        P[si].d_transf = RigidTransform(ang, tx, ty);   // commit: pull si onto sheet ts
                        P[si].verts = cand.vertices;
                        P[si].sheet = ts;
                        occ.push_back(std::move(cand));
                        placed = true; nPlaced++;
                    }
            }
        }
    }

    int ns2 = res.n_sheets > 0 ? res.n_sheets : 1;
    std::vector<int> used(ns2, 0);
    for (auto& p : P) if (p.sheet >= 0 && p.sheet < ns2) used[p.sheet] = 1;
    std::vector<int> remap(ns2, -1); int next = 0;
    for (int s = 0; s < ns2; ++s) if (used[s]) remap[s] = next++;
    for (auto& p : P) if (p.sheet >= 0 && p.sheet < ns2 && remap[p.sheet] >= 0) p.sheet = remap[p.sheet];
    res.n_sheets = next > 0 ? next : res.n_sheets;
    return nPlaced;
}

// BOTTOM-LEFT NORMALIZE post-pass (compact only): the per-strip compact_left slide tightens each part
// against its NEIGHBOURS, but the emitted per-sheet group can still float off the sheet origin (an
// avoidable left/bottom margin) because individual parts are blocked by each other while the whole
// group could still slide. This pass translates EVERY placement on a sheet together by (-minX,-minY)
// so the group is pinned to (0,0). A rigid whole-group translation preserves all relative positions,
// so part-to-part collisions can't appear; we only re-validate bounds and sheet holes before committing
// (skip the sheet entirely if the move would leave the sheet or clash a hole). Runs only when the
// compact option is on, so Compact = Off is byte-identical to baseline.
static void normalize_sheets_to_bottom_left(Sheets& res, const std::vector<std::pair<Part, usize>>& parts,
                                            const std::vector<std::vector<Polygon>>& per_sheet_holes,
                                            f32 sheet_w, f32 sheet_h) {
    if (!g_final_compact) return;
    int ns = res.n_sheets > 0 ? res.n_sheets : 1;
    const f32 TOL = 1e-3f;
    auto holes_for = [&](int s) -> const std::vector<Polygon>* {
        if (per_sheet_holes.empty()) return nullptr;
        usize hi = (s >= 0 && s < (int)per_sheet_holes.size()) ? (usize)s : per_sheet_holes.size() - 1;
        const auto& holes = per_sheet_holes[hi];
        return holes.empty() ? nullptr : &holes;
    };

    for (int s = 0; s < ns; ++s) {
        f32 minx = F32_MAX, miny = F32_MAX;
        bool any = false;
        for (const auto& pl : res.placements) {
            if (pl.sheet != s) continue;
            if (pl.color_id >= parts.size()) continue;
            Polygon poly = parts[pl.color_id].first.collision_shape->transform_clone(pl.d_transf.compose());
            minx = min_f(minx, poly.bbox.x_min);
            miny = min_f(miny, poly.bbox.y_min);
            any = true;
        }
        if (!any) continue;

        f32 dx = -minx, dy = -miny;
        if (std::abs(dx) <= TOL && std::abs(dy) <= TOL) continue;

        const std::vector<Polygon>* holes = holes_for(s);
        // Feasibility of shifting the WHOLE sheet group by (ddx,ddy): bounds + sheet holes only (a rigid
        // translation preserves all relative positions, so part-to-part overlaps can't appear).
        auto feasible = [&](f32 ddx, f32 ddy) -> bool {
            for (const auto& pl : res.placements) {
                if (pl.sheet != s) continue;
                if (pl.color_id >= parts.size()) continue;
                RigidTransform moved = pl.d_transf;
                moved.tx += ddx; moved.ty += ddy;
                Polygon poly = parts[pl.color_id].first.collision_shape->transform_clone(moved.compose());
                if (poly.bbox.x_min < -TOL || poly.bbox.y_min < -TOL ||
                    poly.bbox.x_max > sheet_w + TOL || poly.bbox.y_max > sheet_h + TOL) return false;
                if (holes) for (const auto& h : *holes) {
                    if (!bbox_overlap(poly.bbox, h.bbox)) continue;
                    if (brute_overlap(poly, h)) return false;
                }
            }
            return true;
        };

        // Prefer the full bottom-left pin; if a sheet hole / non-rect frame blocks it, DECOUPLE the axes so
        // one blocked axis doesn't forfeit the other (x-only, then y-only). All-or-nothing on both axes left
        // an avoidable margin "from time to time" on holed / non-rectangular sheets.
        if (!feasible(dx, dy)) {
            bool fx = std::abs(dx) > TOL && feasible(dx, 0.0f);
            bool fy = std::abs(dy) > TOL && feasible(0.0f, dy);
            dx = fx ? dx : 0.0f;
            dy = fy ? dy : 0.0f;
        }
        if (std::abs(dx) <= TOL && std::abs(dy) <= TOL) continue;

        // Commit: shift the transform and the cached placed verts (sheet id untouched).
        for (auto& pl : res.placements) {
            if (pl.sheet != s) continue;
            pl.d_transf.tx += dx; pl.d_transf.ty += dy;
            for (auto& v : pl.verts) { v.x += dx; v.y += dy; }
        }
    }
}

// PER-SHEET RECOMPACTION post-pass (compact only): the strip-level compact_left runs ONCE on the long
// multi-sheet strip, where a part can be blocked by a neighbour that the column-cut later moves to a
// DIFFERENT sheet. After the cut, each emitted sheet is an independent set with extra room the strip
// pass never used — most visible on the spill sheets, which get a far smaller strip budget (0.25 vs
// 0.65) and pack loosely. This re-runs the exact bottom-left slide-to-contact PER emitted sheet so each
// part settles against its true on-sheet neighbours / the sheet origin. Exact brute_overlap feasibility
// (bbox-gated), monotone in -x then -y, so it can never create an overlap or leave the sheet; verified
// again downstream. Compact-only (Off == baseline). Mirrors compact_left's BL path.
static void recompact_sheets(Sheets& res, const std::vector<std::pair<Part, usize>>& parts,
                             const std::vector<std::vector<Polygon>>& per_sheet_holes,
                             f32 sheet_w, f32 sheet_h) {
    if (!g_final_compact) return;
    int ns = res.n_sheets > 0 ? res.n_sheets : 1;
    const f32 TOL = 1e-3f;
    const int BISECT = 18, SWEEPS = 40;
    auto holes_for = [&](int s) -> const std::vector<Polygon>* {
        if (per_sheet_holes.empty()) return nullptr;
        usize hi = (s >= 0 && s < (int)per_sheet_holes.size()) ? (usize)s : per_sheet_holes.size() - 1;
        const auto& h = per_sheet_holes[hi];
        return h.empty() ? nullptr : &h;
    };

    struct PP { int idx; Polygon poly; RigidTransform dt; };
    for (int s = 0; s < ns; ++s) {
        std::vector<PP> ps;
        for (int k = 0; k < (int)res.placements.size(); ++k) {
            const auto& pl = res.placements[k];
            if (pl.sheet != s) continue;
            if ((usize)pl.color_id >= parts.size()) continue;
            ps.push_back({k, parts[pl.color_id].first.collision_shape->transform_clone(pl.d_transf.compose()), pl.d_transf});
        }
        int N = (int)ps.size();
        if (N < 2) continue;
        const std::vector<Polygon>* SH = holes_for(s);

        // Slide part i maximally along one axis (xaxis => -x, else -y); returns the distance moved.
        auto slide = [&](int i, bool xaxis) -> f32 {
            f32 maxd = xaxis ? ps[i].poly.bbox.x_min : ps[i].poly.bbox.y_min;  // can't cross the 0 wall
            if (maxd <= TOL) return 0.0f;
            auto feasible = [&](f32 d) -> bool {
                Polygon t = ps[i].poly;
                t.transform(AffineTransform::from_translation(xaxis ? -d : 0.0f, xaxis ? 0.0f : -d));
                if ((xaxis ? t.bbox.x_min : t.bbox.y_min) < -TOL) return false;
                for (int j = 0; j < N; ++j) {
                    if (j == i) continue;
                    if (!bbox_overlap(t.bbox, ps[j].poly.bbox)) continue;
                    if (brute_overlap(t, ps[j].poly)) return false;
                }
                if (SH) for (const auto& h : *SH) {
                    if (!bbox_overlap(t.bbox, h.bbox)) continue;
                    if (brute_overlap(t, h)) return false;
                }
                return true;
            };
            // NOTE: do NOT bail on !feasible(0): a part may TOUCH a neighbour on the side OPPOSITE the
            // slide direction (e.g. interlocked leaning parts touch their right neighbour) yet still be free
            // to slide left. The bisection below already returns 0 if no positive slide is feasible (i.e. the
            // part is blocked in the slide direction), so the old feasible(0) guard only ever WRONGLY froze
            // such parts, leaving avoidable gaps that no later fill could use.
            f32 lo = 0.0f, hi = maxd, best = 0.0f;
            for (int it = 0; it < BISECT; ++it) { f32 mid = 0.5f * (lo + hi); if (feasible(mid)) { best = mid; lo = mid; } else hi = mid; }
            if (best > TOL) {
                ps[i].poly.transform(AffineTransform::from_translation(xaxis ? -best : 0.0f, xaxis ? 0.0f : -best));
                if (xaxis) ps[i].dt.tx -= best; else ps[i].dt.ty -= best;
                return best;
            }
            return 0.0f;
        };

        for (int sweep = 0; sweep < SWEEPS; ++sweep) {
            bool moved = false;
            std::sort(ps.begin(), ps.end(), [](const PP& a, const PP& b) { return a.poly.bbox.x_min < b.poly.bbox.x_min; });
            for (int i = 0; i < N; ++i) if (slide(i, true) > TOL) moved = true;
            std::sort(ps.begin(), ps.end(), [](const PP& a, const PP& b) { return a.poly.bbox.y_min < b.poly.bbox.y_min; });
            for (int i = 0; i < N; ++i) if (slide(i, false) > TOL) moved = true;
            if (!moved) break;
        }

        for (auto& p : ps) {       // commit (idx survives the sorts)
            auto& pl = res.placements[p.idx];
            pl.d_transf = p.dt;
            pl.verts = p.poly.vertices;
        }
    }
}

// FIT-ON-ONE-SHEET oracle (for reduce_sheets): can the given parts (by FULL part index `ids`) co-exist on a
// single sheet_w x sheet_h bin? Returns true + each part's new (transform, verts) in `out` (parallel to
// `ids`) iff the relaxer packs them all within sheet_w with zero overlap. `init_pose` (parallel to `ids`,
// optional) is a WARM-START layout: the target sheet's parts at their CURRENT positions + the new mover at a
// guess pose. Warm-starting from the target's already-dense pack turns "absorb a mover" into a fast, reliable
// settle (the relaxer only has to make room for the addition) instead of cold-packing everything from scratch
// — which a weak relaxer falsely reports as "doesn't fit" when the required density is high (94-98%).
static bool fit_one_sheet(const std::vector<std::pair<Part, usize>>& parts, const CollisionConfig& engine,
                          const std::vector<int>& ids, const std::vector<RigidTransform>& init_pose,
                          const std::vector<Polygon>* holes,
                          f32 sheet_w, f32 sheet_h, double budget, uint64_t seed,
                          std::vector<std::pair<RigidTransform, std::vector<Point>>>& out) {
    if (ids.empty()) return false;
    f32 area = 0.0f;
    for (int id : ids) {
        if ((usize)id >= parts.size() || !parts[(usize)id].first.collision_shape) return false;
        area += parts[(usize)id].first.collision_shape->area;
    }
    if (area > sheet_w * sheet_h * 0.999f) return false;          // can't fit by area alone
    std::vector<usize> idx(ids.begin(), ids.end());
    auto sub = subset_items(parts, idx);                          // re-ids to 0..k-1 in `ids` order
    // Build the warm-start layout (parts placed at init_pose; overlaps are fine, the relaxer separates them).
    StripSolution warm; bool have_warm = (init_pose.size() == ids.size());
    if (have_warm) {
        Strip wstrip(sheet_h, engine, part_modify(), sheet_w);
        StripProblem wprob(StripInstance(sub, wstrip));
        try { for (usize i = 0; i < ids.size(); ++i) wprob.place_item(Placement{i, init_pose[i]}); }
        catch (...) { have_warm = false; }
        if (have_warm) warm = wprob.save();
    }
    unsigned saved_nw = g_n_workers;
    g_n_workers = 4u;
    if (const char* e = std::getenv("NP_REDUCE_WORKERS")) { int w = std::atoi(e); if (w > 0) g_n_workers = (unsigned)w; }
    StripResult R = run_strip(sub, engine, sheet_h, sheet_w, budget, seed, 2, holes, nullptr, have_warm ? &warm : nullptr);
    g_n_workers = saved_nw;
    if (R.width > sheet_w + 1e-2f) return false;                  // doesn't compress within one sheet's width
    Layout live = Layout::from_snapshot(R.sol.layout_snapshot);
    compact_left(live, sheet_w, sheet_h, holes);                  // tidy left (no-op unless g_final_compact)
    out.assign(ids.size(), { RigidTransform(), {} });
    std::vector<Polygon> placed; placed.reserve(ids.size());
    int n = 0;
    live.placed_parts.for_each([&](PartKey, const PlacedPart& pi) {
        if ((usize)pi.part_id < ids.size()) { out[(usize)pi.part_id] = { pi.d_transf, pi.shape->vertices }; placed.push_back(*pi.shape); n++; }
    });
    if (n != (int)ids.size()) return false;
    // CRITICAL: width <= sheet_w does NOT imply a valid pack — the relaxer may not have separated all parts
    // (esp. from a warm start where the mover begins overlapping). Verify EXACTLY: every part in-bounds, no
    // part-part overlap, no part-hole overlap. Only an overlap-free, in-bounds layout is a real fit.
    for (const auto& p : placed)
        if (p.bbox.x_min < -1e-2f || p.bbox.y_min < -1e-2f || p.bbox.x_max > sheet_w + 1e-2f || p.bbox.y_max > sheet_h + 1e-2f)
            return false;
    for (usize i = 0; i < placed.size(); ++i)
        for (usize j = i + 1; j < placed.size(); ++j)
            if (bbox_overlap(placed[i].bbox, placed[j].bbox) && brute_overlap(placed[i], placed[j])) return false;
    if (holes) for (const auto& p : placed)
        for (const auto& h : *holes)
            if (bbox_overlap(p.bbox, h.bbox) && brute_overlap(p, h)) return false;
    return true;
}

// SHEET-REDUCTION pass: try to use FEWER sheets by EMPTYING the sparsest sheet — redistributing its parts
// onto the others. Unlike fill_sheet_gaps (which only inserts a part into a FROZEN gap), this re-relaxes a
// target sheet TOGETHER WITH the movers, so the target's own parts SHUFFLE to make room. This reaches
// packings the greedy slice-and-carry can't (e.g. collapsing 5 loosely-filled sheets to 4). Strictly
// improving: it commits only when a whole sheet is emptied (partial moves are reverted). Returns true if a
// sheet was removed (caller should re-consolidate and call again until it returns false).
static bool reduce_sheets(Sheets& res, const std::vector<std::pair<Part, usize>>& parts,
                          const CollisionConfig& engine,
                          const std::vector<std::vector<Polygon>>& per_sheet_holes,
                          f32 sheet_w, f32 sheet_h, double budget, uint64_t seed, int& calls_budget) {
    int ns = res.n_sheets > 0 ? res.n_sheets : 1;
    if (ns < 2 || calls_budget <= 0) return false;
    auto holes_for = [&](int s) -> const std::vector<Polygon>* {
        if (per_sheet_holes.empty()) return nullptr;
        usize hi = (s >= 0 && s < (int)per_sheet_holes.size()) ? (usize)s : per_sheet_holes.size() - 1;
        const auto& h = per_sheet_holes[hi];
        return h.empty() ? nullptr : &h;
    };
    std::vector<std::vector<int>> bySheet(ns);     // placement indices per sheet
    std::vector<f32> areaSheet(ns, 0.0f);
    for (int k = 0; k < (int)res.placements.size(); ++k) {
        const auto& pl = res.placements[k];
        if (pl.sheet < 0 || pl.sheet >= ns || (usize)pl.color_id >= parts.size()) continue;
        bySheet[pl.sheet].push_back(k);
        areaSheet[pl.sheet] += parts[(usize)pl.color_id].first.collision_shape->area;
    }
    std::vector<int> cand;                          // sheets to TRY to eliminate, sparsest (least area) first
    for (int s = 0; s < ns; ++s) if (!bySheet[s].empty()) cand.push_back(s);
    std::sort(cand.begin(), cand.end(), [&](int a, int b) { return areaSheet[a] < areaSheet[b]; });
    const f32 SHEET_AREA = sheet_w * sheet_h;
    // total free area across all used sheets (for the per-candidate feasibility pre-check)
    f32 totalFree = 0.0f;
    for (int s = 0; s < ns; ++s) if (!bySheet[s].empty()) totalFree += SHEET_AREA - areaSheet[s];

    for (int L : cand) {
        if (calls_budget <= 0) break;
        // FEASIBILITY PRE-CHECK (free, no relaxer call): emptying L needs the OTHER sheets' free area to be
        // at least L's area. If not, it's provably impossible -> skip instantly. (This is the "compare
        // occupied vs total area" guard: when the used sheets are too full to absorb a whole sheet, we stop
        // wasting relaxer calls and accept the current count as optimal.)
        if ((totalFree - (SHEET_AREA - areaSheet[L])) < areaSheet[L]) continue;
        std::vector<SheetPlacement> snapshot = res.placements;   // revert partial moves if L can't be emptied
        // movers, LARGEST area first (hardest to seat first => fail fast if L can't be emptied)
        std::vector<int> movers;
        for (int k : bySheet[L]) movers.push_back((int)res.placements[k].color_id);
        std::sort(movers.begin(), movers.end(), [&](int a, int b) {
            return parts[(usize)a].first.collision_shape->area > parts[(usize)b].first.collision_shape->area; });
        std::vector<int> targets;                                // other sheets, most free area first
        for (int s = 0; s < ns; ++s) if (s != L && !bySheet[s].empty()) targets.push_back(s);
        std::sort(targets.begin(), targets.end(), [&](int a, int b) {
            return (SHEET_AREA - areaSheet[a]) > (SHEET_AREA - areaSheet[b]); });
        // Seed-driven rotation of the target order: each retry (fresh seed) tries movers against a different
        // first target, so the seed-retry explores different GREEDY ASSIGNMENTS — not just a re-rolled re-pack
        // RNG. Some layouts are only reducible under a particular assignment order, so this matters.
        if (targets.size() > 1) {
            size_t off = (size_t)(seed % (uint64_t)targets.size());
            std::rotate(targets.begin(), targets.begin() + (long)off, targets.end());
        }

        // Each target accumulates movers (indexed by sheet id): tIds[T] = its current id set, tPose[T] = the
        // matching CURRENT poses (warm-start seed), tOut[T] = the re-packed placements, touched[T] = gained a
        // mover. A mover goes to the first target that can absorb it (that target's parts shuffle to fit).
        std::vector<std::vector<int>> tIds(ns);
        std::vector<std::vector<RigidTransform>> tPose(ns);
        std::vector<std::vector<std::pair<RigidTransform, std::vector<Point>>>> tOut(ns);
        std::vector<char> touched(ns, 0);
        for (int T : targets)
            for (int k : bySheet[T]) { tIds[T].push_back((int)res.placements[k].color_id); tPose[T].push_back(res.placements[k].d_transf); }

        bool all_placed = true;
        for (int m : movers) {
            const Polygon& mcs = *parts[(usize)m].first.collision_shape;
            f32 marea = mcs.area;
            // warm-start guess for the mover: drop it at the bottom-right corner, in-bounds (relaxer settles it)
            RigidTransform mguess(0.0f, sheet_w - mcs.bbox.x_max, -mcs.bbox.y_min);
            bool placed = false;
            for (int T : targets) {
                if (calls_budget <= 0) { all_placed = false; break; }
                f32 used = 0.0f; for (int id : tIds[T]) used += parts[(usize)id].first.collision_shape->area;
                if (used + marea > SHEET_AREA * 0.999f) continue;          // area gate (cheap reject)
                std::vector<int> tryIds = tIds[T]; tryIds.push_back(m);
                std::vector<RigidTransform> tryPose = tPose[T]; tryPose.push_back(mguess);
                std::vector<std::pair<RigidTransform, std::vector<Point>>> o2;
                --calls_budget;
                if (fit_one_sheet(parts, engine, tryIds, tryPose, holes_for(T), sheet_w, sheet_h, budget, seed, o2)) {
                    tIds[T] = std::move(tryIds);
                    tPose[T].clear(); for (auto& pr : o2) tPose[T].push_back(pr.first);   // update warm-start seed
                    tOut[T] = std::move(o2); touched[T] = 1; placed = true; break;
                }
            }
            if (!placed) { all_placed = false; break; }
        }

        if (all_placed) {                           // every mover seated -> L empties; commit + renumber
            for (int T = 0; T < ns; ++T) {
                if (!touched[T]) continue;
                auto& out = tOut[T]; auto& ids = tIds[T];
                for (size_t i = 0; i < ids.size() && i < out.size(); ++i) {
                    int cid = ids[i];
                    for (auto& pl : res.placements)
                        if ((int)pl.color_id == cid) { pl.sheet = T; pl.d_transf = out[i].first; pl.verts = out[i].second; break; }
                }
            }
            std::vector<int> used(ns, 0);
            for (auto& pl : res.placements) if (pl.sheet >= 0 && pl.sheet < ns) used[pl.sheet] = 1;
            std::vector<int> remap(ns, -1); int next = 0;
            for (int s = 0; s < ns; ++s) if (used[s]) remap[s] = next++;
            for (auto& pl : res.placements) if (pl.sheet >= 0 && pl.sheet < ns && remap[pl.sheet] >= 0) pl.sheet = remap[pl.sheet];
            res.n_sheets = next > 0 ? next : res.n_sheets;
            return true;
        }
        res.placements = std::move(snapshot);       // couldn't empty L -> undo, try the next candidate
    }
    return false;
}

extern "C" NP_EXPORT int np_nest(
    int           part_count,
    const int*    part_vertex_counts,
    const double* part_xy,
    const int*    part_rotations,
    int           sheet_count,
    const int*    sheet_outer_vertex_counts,
    const double* sheet_outer_xy,
    const int*    sheet_hole_counts,
    const int*    hole_vertex_counts,
    const double* hole_xy,
    const int*    part_hole_counts,
    const int*    part_hole_vertex_counts,
    const double* part_hole_xy,
    const NpParams* params,
    double*       out_tx,
    double*       out_ty,
    double*       out_angle,
    int*          out_sheet_id,
    int*          out_n_sheets)
{
    try {
        if (out_n_sheets) *out_n_sheets = 0;
        for (int i = 0; i < part_count; ++i) {
            if (out_tx) out_tx[i] = 0.0;
            if (out_ty) out_ty[i] = 0.0;
            if (out_angle) out_angle[i] = 0.0;
            if (out_sheet_id) out_sheet_id[i] = -1;
        }
        if (!params || part_count <= 0 || sheet_count <= 0) return 0;

        NpParams P = *params;
        ROT_N_SAMPLES = (usize)(P.num_rotations < 1 ? 1 : P.num_rotations);
        g_iter_mode = (P.iter_mode != 0);
        g_iter_count = 0;
        g_iter_pub.store(0, std::memory_order_relaxed);   // reset the host-facing progress sum
        g_cancel.store(false);   // clear any stale cancel from a previous (cancelled) run

        // Adaptive preview vs quality (the C ABI owns these globals; set them every call). A tiny
        // iteration budget runs a FAST rough look — few best-of-N workers + lean poles, ~sub-second —
        // because the per-round cost is dominated by copying collision state to every worker. A large
        // budget uses the full best-of-N + dense poles for the tight all-on-one-sheet pack.
        // STEP 1 post-relaxation compaction: driven by the component's "compact" option (P.final_compact);
        // NP_COMPACT env overrides for dev A/B. Monotone + collision-checked, so OFF == baseline.
        g_final_compact = (P.final_compact != 0);
        if (const char* e = std::getenv("NP_COMPACT")) g_final_compact = (std::atoi(e) != 0);
        // Multi-directional slide-to-contact variant (CG-SHOP 2024 / Shadoks). Component selects it with
        // final_compact==2 (1 = plain bottom-left baseline). NP_COMPACT_MULTIDIR env overrides for dev A/B.
        g_compact_multidir = (P.final_compact >= 2);
        if (const char* e = std::getenv("NP_COMPACT_MULTIDIR")) g_compact_multidir = (std::atoi(e) != 0);
        // Sheet-hole keep-out guard for compaction (default on). NP_COMPACT_HOLE_GUARD=0 disables it for A/B.
        g_compact_hole_guard = true;
        if (const char* e = std::getenv("NP_COMPACT_HOLE_GUARD")) g_compact_hole_guard = (std::atoi(e) != 0);
        // Sheet gap-fill post-pass (default on). NP_FILL_GAPS=0 disables it for A/B.
        g_fill_gaps = true;
        if (const char* e = std::getenv("NP_FILL_GAPS")) g_fill_gaps = (std::atoi(e) != 0);
        // Drop out-of-bounds / in-hole placements -> unplaced (default on). NP_DROP_INVALID=0 disables for A/B.
        g_drop_invalid = true;
        if (const char* e = std::getenv("NP_DROP_INVALID")) g_drop_invalid = (std::atoi(e) != 0);
        // STEP 3 feasibility-wall bisection: dev-only env (no measured benefit on near-frontier instances;
        // the limiter there is the arrangement/basin, not the width-step — so it is NOT a component option).
        g_expl_bisect = false;
        if (const char* e = std::getenv("NP_BISECT")) g_expl_bisect = (std::atoi(e) != 0);
        // PART ORDER: when the host drives ordering (P.part_order != 0) the initial placement keeps the
        // fed order; otherwise the solver's internal largest-first sort is used (default). NP_PRESERVE_ORDER
        // env overrides for dev A/B.
        g_preserve_input_order = (P.part_order != 0);
        if (const char* e = std::getenv("NP_PRESERVE_ORDER")) g_preserve_input_order = (std::atoi(e) != 0);

        bool preview = g_iter_mode && P.iter_budget > 0 && P.iter_budget < 500;
        g_n_workers = preview ? 4u : 0u;   // 0 => resolve to ~75% of cores
        // Surrogate pole cap: preview => 12 (fast rough look); else the component's "poles" option
        // (P.pole_max>0, ~16 is ~2.7x faster per round and not worse), else default 48. NP_POLES env overrides.
        g_pole_max  = preview ? 12u : (P.pole_max > 0 ? (unsigned)P.pole_max : 0u);
        if (const char* e = std::getenv("NP_POLES")) { int p = std::atoi(e); if (p > 0) g_pole_max = (unsigned)p; }

        // NOTE: part spacing/offset is applied UPSTREAM by the host (Grasshopper offsets parts &
        // sheets with their dedicated components and passes the already-offset outline here). The
        // solver does NOT offset: ShapeModifyConfig::offset stays unset so the unported offset_shape
        // stub is never reached. P.spacing is accepted for ABI stability but intentionally ignored.
        ShapeModifyConfig mc = part_modify();
        if (P.simplify_tolerance > 0.0) mc.simplify_tolerance = (f32)P.simplify_tolerance;

        // Build parts. Degenerate parts are skipped and stay unplaced (sheet id -1). `craw`/`orig_index`
        // stay parallel to the solver parts list (whose ids are the greedy_fill color_id).
        std::vector<std::pair<Part, usize>> parts;
        std::vector<Point> craw;
        std::vector<int> orig_index;
        std::vector<std::vector<Polygon>> part_holes_centered;  // per-part interior holes (centered frame) for the cavity-fill post-pass
        int pcur = 0;
        // FILL-HOLES mode: read each part's interior holes so other parts may nest inside them. Cursors
        // advance whenever the arrays are present (mode-independent) so they stay aligned; the holes are
        // only ATTACHED when part_holes_mode==1 (else this is byte-identical to the keep-empty path).
        bool have_part_holes = part_hole_counts && part_hole_vertex_counts && part_hole_xy;
        bool fill_holes = (P.part_holes_mode >= 1) && have_part_holes;   // 1 = post-pass, 2 = holes-first
        g_holes_first = (P.part_holes_mode >= 2) && have_part_holes;
        if (const char* e = std::getenv("NP_HOLES_FIRST")) g_holes_first = (std::atoi(e) != 0) && have_part_holes;
        int phvcur = 0, phcur = 0;
        for (int i = 0; i < part_count; ++i) {
            std::vector<Point> pts = read_poly(part_xy, part_vertex_counts[i], pcur);
            std::vector<std::vector<Point>> phs;
            if (have_part_holes) {
                int nh = part_hole_counts[i];
                for (int h = 0; h < nh; ++h) {
                    int nv = part_hole_vertex_counts[phvcur++];
                    std::vector<Point> hp = read_poly(part_hole_xy, nv, phcur);
                    if (fill_holes) phs.push_back(std::move(hp));
                }
            }
            Point cc;
            // Per-part rotation override: N>0 restricts this part to N discrete orientations
            // (RotationRange::discrete_of); 0/NULL keeps free continuous rotation as before.
            int rot_n = (part_rotations && part_rotations[i] > 0) ? part_rotations[i] : 0;
            auto p = build_part(parts.size(), std::move(pts), &cc, &mc, rot_n);
            if (p) {
                parts.emplace_back(std::move(*p), 1); craw.push_back(cc); orig_index.push_back(i);
                // Centered part-holes (input hole - input centroid) kept in a SIDE-TABLE parallel to
                // `parts`, NOT attached to the Polygon: the relaxation engine stays solid / hole-unaware
                // (byte-identical no-hole behaviour); only the isolated cavity-fill post-pass reads these
                // to relocate small parts into cavities.
                std::vector<Polygon> chs;
                if (fill_holes) for (auto& hin : phs) {
                    std::vector<Point> hc;
                    hc.reserve(hin.size());
                    for (auto pt : hin) hc.push_back(Point(pt.x - cc.x, pt.y - cc.y));
                    std::vector<Point> cl = clean_ring(std::move(hc));
                    if (cl.size() >= 3) { try { chs.push_back(Polygon::create(std::move(cl))); } catch (...) {} }
                }
                part_holes_centered.push_back(std::move(chs));
            }
        }
        if (parts.empty()) return 0;

        // Publish the centering/index mapping + open the live-preview channel for np_poll_layout.
        {
            std::lock_guard<std::mutex> lk(g_live.mtx);
            g_poll_orig_index = orig_index;
            g_poll_craw = craw;
            g_live.items.clear();
            g_live.gen = 0;
            g_live.active = true;
        }

        // Sheet dimensions = first sheet's bbox (v1). Holes are translated into each sheet's local
        // frame (origin at that sheet's bbox min) so they line up with the strip-packing frame.
        int ocur = 0, hcur = 0, hszcur = 0;
        f32 sheet_w = 0.0f, sheet_h = 0.0f;
        std::vector<std::vector<Polygon>> per_sheet_holes((usize)sheet_count);
        bool any_hole = false;
        for (int s = 0; s < sheet_count; ++s) {
            std::vector<Point> outer = read_poly(sheet_outer_xy, sheet_outer_vertex_counts[s], ocur);
            f32 minx = F32_MAX, miny = F32_MAX, maxx = F32_MIN, maxy = F32_MIN;
            for (auto& pt : outer) {
                minx = min_f(minx, pt.x); miny = min_f(miny, pt.y);
                maxx = max_f(maxx, pt.x); maxy = max_f(maxy, pt.y);
            }
            if (s == 0) { sheet_w = maxx - minx; sheet_h = maxy - miny; }
            int nh = sheet_hole_counts ? sheet_hole_counts[s] : 0;
            for (int h = 0; h < nh; ++h) {
                int nv = hole_vertex_counts[hszcur++];
                std::vector<Point> hp = read_poly(hole_xy, nv, hcur);
                for (auto& pt : hp) { pt.x -= minx; pt.y -= miny; }   // -> sheet-local
                std::vector<Point> cl = clean_ring(std::move(hp));
                if (cl.size() < 3) continue;
                try { per_sheet_holes[(usize)s].push_back(Polygon::create(std::move(cl))); any_hole = true; }
                catch (...) { /* skip degenerate/self-intersecting hole */ }
            }
        }

        CollisionConfig engine;
        engine.quadtree_depth = 4; engine.cd_threshold = 16;
        engine.part_surrogate_config = surrogate_config();

        double budget = g_iter_mode ? (double)P.iter_budget : P.time_budget_secs;
        int max_bins = P.max_sheets > 0 ? P.max_sheets : 6;
        const int fit_mode = P.fit_mode;
        if (fit_mode == 1) max_bins = 1;   // one-sheet max-fill: never open a 2nd sheet; overflow stays unplaced
        uint64_t seed = (uint64_t)(P.seed >= 0 ? P.seed : 0);
        int n_starts = P.n_starts > 0 ? P.n_starts : 1;
        const std::vector<std::vector<Polygon>> empty_holes;
        const std::vector<std::vector<Polygon>>& holes_arg = any_hole ? per_sheet_holes : empty_holes;

        // Build the list the multi-start actually packs (nest_parts), EXCLUDING:
        //  (a) OVERSIZED parts whose minimum width > the strip height -> they can't fit at ANY rotation and
        //      would poison the whole relaxation; set aside as unplaced (the host lays them OUTSIDE).
        //  (b) HOLES-FIRST deferred smalls -> pre-paired inside a bigger part's hole, re-added after placement.
        // hf_keep maps each kept (nested) part back to its full index for the post-nest remap.
        int NP_all = (int)parts.size();
        std::vector<char> oversized((size_t)NP_all, 0);
        for (int i = 0; i < NP_all; ++i)
            if (parts[(size_t)i].first.collision_shape &&
                min_bounding_height(*parts[(size_t)i].first.collision_shape, 180) > sheet_h * 1.001f)
                oversized[(size_t)i] = 1;
        std::vector<char> hf_deferred((size_t)NP_all, 0);
        std::vector<HolePair> hf_pairs;
        if (g_holes_first) hf_pairs = precompute_hole_pairs(parts, part_holes_centered, hf_deferred);
        std::vector<int> hf_keep;
        std::vector<std::pair<Part, usize>> parts_reduced;
        for (int i = 0; i < NP_all; ++i)
            if (!oversized[(size_t)i] && !hf_deferred[(size_t)i]) { hf_keep.push_back(i); parts_reduced.push_back(parts[(size_t)i]); }
        bool reduced = ((int)hf_keep.size() != NP_all);
        const std::vector<std::pair<Part, usize>>& nest_parts = reduced ? parts_reduced : parts;

        const size_t n_to_place = nest_parts.size();

        // FINALIZE a raw greedy_fill result into a fully consolidated, FULL-part-indexed nest: remap the
        // reduced indices back, re-seat the holes-first smalls, fill cavities, run the iterated
        // recompact/normalize/gap-fill loop, drop parts that don't fit, then a final settle. The result is
        // exactly what would be emitted, so we can SCORE the true (post-consolidation) quality of an attempt.
        auto finalize = [&](Sheets r) -> Sheets {
            // reduced (oversized/holes-first) -> full part indices
            if (reduced)
                for (auto& pl : r.placements)
                    if ((usize)pl.color_id < hf_keep.size()) pl.color_id = (usize)hf_keep[(size_t)pl.color_id];
            // holes-first: re-add each deferred small inside its now-placed host
            if (g_holes_first) {
                for (const auto& pr : hf_pairs) {
                    int hsheet = -1; RigidTransform hT;
                    for (const auto& pl : r.placements)
                        if ((int)pl.color_id == pr.host) { hsheet = pl.sheet; hT = pl.d_transf; break; }
                    if (hsheet < 0) continue;
                    RigidTransform sd = pr.rel.compose().transform(hT.compose()).decompose();
                    SheetPlacement sp; sp.color_id = (usize)pr.small; sp.sheet = hsheet; sp.d_transf = sd;
                    sp.verts = parts[(size_t)pr.small].first.collision_shape->transform_clone(sd.compose()).vertices;
                    r.placements.push_back(std::move(sp));
                }
            }
            // fill cavities, then the iterated consolidate+gap-fill loop, drop-invalid, final settle.
            if (fill_holes && !g_holes_first) fill_cavities(r, parts, part_holes_centered);
            for (int round = 0; round < 6; ++round) {
                recompact_sheets(r, parts, holes_arg, sheet_w, sheet_h);
                normalize_sheets_to_bottom_left(r, parts, holes_arg, sheet_w, sheet_h);
                if (fill_sheet_gaps(r, parts, holes_arg, sheet_w, sheet_h) == 0) break;  // converged
            }
            drop_invalid_placements(r, parts, holes_arg, sheet_w, sheet_h);
            recompact_sheets(r, parts, holes_arg, sheet_w, sheet_h);
            normalize_sheets_to_bottom_left(r, parts, holes_arg, sheet_w, sheet_h);
            return r;
        };

        // SCORE a FINALISED nest by the TRUE objective (recomputed from placements, since consolidation does
        // not refresh counts/widths): fewest UNPLACED, then fewest USED sheets, then the fullest last sheet
        // (smallest max-x on it). Lower = better. fit_mode 1 (one-sheet max-fill) instead maximises parts
        // placed. The candidate loop keeps the best by this, so more attempts can only hold or improve it.
        auto score_nest = [&](const Sheets& r) -> double {
            int ns = 0; long placed = 0, unplaced = 0; int last = -1;
            for (const auto& pl : r.placements) {
                if (pl.sheet < 0) { unplaced++; continue; }
                placed++; if (pl.sheet + 1 > ns) ns = pl.sheet + 1; if (pl.sheet > last) last = pl.sheet;
            }
            f32 lastw = 0.0f;
            for (const auto& pl : r.placements) {
                if (pl.sheet != last || (usize)pl.color_id >= parts.size()) continue;
                f32 xm = parts[pl.color_id].first.collision_shape->transform_clone(pl.d_transf.compose()).bbox.x_max;
                if (xm > lastw) lastw = xm;
            }
            if (fit_mode == 1) {
                long overflow = (long)n_to_place - placed; if (overflow < 0) overflow = 0;
                return (double)overflow * 1e9 + (double)lastw;
            }
            return (double)unplaced * 1e15 + (double)ns * 1e9 + (double)lastw;
        };

        // BUDGET -> CANDIDATE ATTEMPTS (keep the best CONSOLIDATED). A single relaxation attempt plateaus
        // (no-improvement early-stop) well before a large iteration budget is spent; driving it deeper only
        // chases narrower STRIP WIDTH, which is NOT the true objective and can cut/consolidate WORSE (the
        // "higher iterations can hurt" effect). So cap each attempt at a "deep enough" budget and spend the
        // rest of the Iterations budget on MORE attempts: each is fully finalised (consolidated) and scored,
        // and we keep the best. Each new attempt warm-restarts sheet 0 from the BEST attempt's sheet-0 strip
        // (deepen the known-good basin) with a fresh seed for diversity. Monotone in budget: more Iterations
        // -> more attempts -> never worse. NP_CAND_CAP overrides the per-attempt cap (iteration mode only).
        double cand_cap = 1000.0;   // ~1000-iter base layouts reduce to the optimum most reliably (empirical)
        if (const char* e = std::getenv("NP_CAND_CAP")) { double v = std::atof(e); if (v > 0) cand_cap = v; }
        int max_cand = P.n_candidates > 0 ? P.n_candidates : 4;   // host "Candidates" option (each gets fully reduced)
        if (const char* e = std::getenv("NP_CANDS")) { int v = std::atoi(e); if (v > 0) max_cand = v; }  // env overrides
        int n_cand = 1;
        if (g_iter_mode && budget > 0) n_cand = (int)std::llround(budget / cand_cap);
        if (n_cand < 1) n_cand = 1;
        if (n_cand < n_starts) n_cand = n_starts;     // Starts still raises the attempt count
        if (n_cand > max_cand) n_cand = max_cand;     // ...but cap it (each candidate is fully reduced)
        // CAP per-candidate depth at cand_cap: a candidate past its convergence point doesn't pack better and
        // actually relaxes into LESS-reducible layouts (deeper strip-width chase). So extra Iterations buy
        // DIVERSITY (more candidates), never DEPTH. Beyond max_cand x cand_cap the extra budget is ignored —
        // honest diminishing returns, not wasted compute. (This is what makes high iter counts stop regressing.)
        double per_cand = std::min(budget / (double)n_cand, cand_cap);

        g_n_workers = preview ? 4u : 0u;              // full strength per attempt (0 => ~75% cores)
        if (const char* e = std::getenv("NP_STARTS_WORKERS")) { int w = std::atoi(e); if (w > 0) g_n_workers = (unsigned)w; }

        // Area lower bound on sheet count: no packing uses fewer than ceil(total_part_area / sheet_area).
        auto lb_of = [&](const Sheets& r) -> int {
            f32 a = 0.0f;
            for (const auto& pl : r.placements)
                if (pl.sheet >= 0 && (usize)pl.color_id < parts.size()) a += parts[(usize)pl.color_id].first.collision_shape->area;
            int lb = (int)std::ceil((double)a / (double)(sheet_w * sheet_h)); return lb < 1 ? 1 : lb;
        };
        // GLOBAL SHEET REDUCTION on one finalized nest: empty the sparsest sheet by re-relaxing target sheets
        // together with its parts (target parts SHUFFLE aside to absorb them). Adaptive re-pack budget (cheap
        // start, escalate ×1.8 on failure up to rb_max, reset on success), seed-retry, stop at the lower bound.
        bool do_reduce = (fit_mode == 0);
        if (const char* e = std::getenv("NP_REDUCE")) do_reduce = do_reduce && (std::atoi(e) != 0);
        auto reduce_nest = [&](Sheets& r) {
            if (!do_reduce) return;
            double rb_base = 1000.0, rb_max = 5000.0;
            if (const char* e = std::getenv("NP_REDUCE_BUDGET")) { double v = std::atof(e); if (v > 0) rb_base = v; }
            if (const char* e = std::getenv("NP_REDUCE_BUDGET_MAX")) { double v = std::atof(e); if (v > 0) rb_max = v; }
            int call_cap = 50;
            if (const char* e = std::getenv("NP_REDUCE_CALLS")) { int v = std::atoi(e); if (v > 0) call_cap = v; }
            int lb = lb_of(r), calls_left = call_cap, fails = 0; double rb = rb_base; uint64_t rseed = seed;
            while (r.n_sheets > lb && fails < 5 && calls_left > 0 && !g_cancel.load()) {
                int before = r.n_sheets;
                if (reduce_sheets(r, parts, engine, holes_arg, sheet_w, sheet_h, rb, rseed, calls_left) && r.n_sheets < before) {
                    fails = 0; rb = rb_base;
                    for (int round = 0; round < 4; ++round) {
                        recompact_sheets(r, parts, holes_arg, sheet_w, sheet_h);
                        normalize_sheets_to_bottom_left(r, parts, holes_arg, sheet_w, sheet_h);
                        if (fill_sheet_gaps(r, parts, holes_arg, sheet_w, sheet_h) == 0) break;
                    }
                } else { fails++; rb = std::min(rb * 1.8, rb_max); }
                rseed += 0x9E3779B97F4A7C15ull;
            }
            recompact_sheets(r, parts, holes_arg, sheet_w, sheet_h);
            normalize_sheets_to_bottom_left(r, parts, holes_arg, sheet_w, sheet_h);
        };

        Sheets res; bool have = false; double best_sc = 0.0;
        StripSolution warm; bool have_warm = false;   // the BEST attempt's sheet-0 strip, carried forward
        for (int c = 0; c < n_cand && !g_cancel.load(); ++c) {
            uint64_t st_seed = seed + (uint64_t)c * 1009ull;
            StripSolution s0;
            Sheets raw = greedy_fill(nest_parts, engine, sheet_w, sheet_h, per_cand, max_bins, holes_arg,
                                     st_seed, /*publish_live=*/true, have_warm ? &warm : nullptr, &s0);
            Sheets fin = finalize(std::move(raw));
            reduce_nest(fin);                          // shuffle toward the lower bound (per candidate)
            double sc = score_nest(fin);
            int fin_sheets = fin.n_sheets;
            if (!have || sc < best_sc) { best_sc = sc; res = std::move(fin); have = true; warm = std::move(s0); have_warm = true; }
            std::fprintf(stderr, "[np] attempt %d/%d seed=%llu -> %d sheet(s) (best=%d)\n",
                         c + 1, n_cand, (unsigned long long)st_seed, fin_sheets, res.n_sheets);
            long placed_best = 0; for (const auto& pl : res.placements) if (pl.sheet >= 0) placed_best++;
            // stop as soon as we reach the optimum: lower-bound sheets (min-sheets) or all parts placed (max-fill)
            if (fit_mode == 1 ? (placed_best >= (long)n_to_place) : (res.n_sheets <= lb_of(res))) break;
        }

        for (const auto& pl : res.placements) {
            usize ci = pl.color_id;            // solver part index
            if (ci >= orig_index.size()) continue;
            int oi = orig_index[ci];           // original input index
            // Fold the part-centering (translate(-input_centroid)) into the placement transform so
            // the host applies ONE rigid transform (rotate about origin, then translate) to its
            // original geometry. M_pre.transform(D) = D . M_pre  => center first, then place.
            AffineTransform mpre = AffineTransform::from_translation(-craw[ci].x, -craw[ci].y);
            AffineTransform finalT = mpre.transform(pl.d_transf.compose());
            RigidTransform rd = finalT.decompose();
            if (out_angle) out_angle[oi] = (double)rd.rotation;
            if (out_tx) out_tx[oi] = (double)rd.tx;
            if (out_ty) out_ty[oi] = (double)rd.ty;
            if (out_sheet_id) out_sheet_id[oi] = pl.sheet;
        }
        if (out_n_sheets) *out_n_sheets = res.n_sheets;
        { std::lock_guard<std::mutex> lk(g_live.mtx); g_live.active = false; }
        return 0;
    } catch (...) {
        { std::lock_guard<std::mutex> lk(g_live.mtx); g_live.active = false; }
        return 1;
    }
}

// --- Cooperative cancel + progress (for an interactive/async host like the Grasshopper component) ---
// np_cancel() asks the currently-running np_nest to stop at the next relaxation round and return the
// best layout it has so far (it does NOT abort mid-evaluation, so the returned nest is always valid).
// np_progress() returns the relaxation-round counter, monotonically increasing during a solve, so the
// host can show a live "rounds done" readout while np_nest runs on a background thread.
extern "C" NP_EXPORT void np_cancel()       { g_cancel.store(true); }
extern "C" NP_EXPORT void np_cancel_reset() { g_cancel.store(false); }
extern "C" NP_EXPORT long long np_progress() { return (long long)g_iter_pub.load(std::memory_order_relaxed); }

// Snapshot the CURRENT best layout mid-solve for an animated host preview. Bands the running strip
// into sheet-width columns and folds in part-centering, exactly like np_nest's final output, so the
// preview is in the same (angle, tx, ty, sheet) convention. Host preallocates buffers length
// part_count; unplaced parts come back as sheet_id -1. Returns the number of placed parts (0 if no
// solve is active yet). Thread-safe: reads g_live under its mutex while the solve thread writes it.
extern "C" NP_EXPORT int np_poll_layout(
    int part_count,
    double* out_tx, double* out_ty, double* out_angle, int* out_sheet_id, int* out_n_sheets)
{
    for (int i = 0; i < part_count; ++i) {
        if (out_tx) out_tx[i] = 0.0; if (out_ty) out_ty[i] = 0.0;
        if (out_angle) out_angle[i] = 0.0; if (out_sheet_id) out_sheet_id[i] = -1;
    }
    if (out_n_sheets) *out_n_sheets = 0;
    std::lock_guard<std::mutex> lk(g_live.mtx);
    if (!g_live.active || g_live.items.empty()) return 0;
    f32 sw = g_live.sheet_w > 0.0f ? g_live.sheet_w : 1.0f;
    int base = g_live.sheet_base, maxb = g_live.max_bins;
    int max_sheet = 0, written = 0;
    for (const auto& it : g_live.items) {
        usize ci = it.color_id;
        if (ci >= g_poll_orig_index.size() || ci >= g_poll_craw.size()) continue;
        int oi = g_poll_orig_index[ci];
        if (oi < 0 || oi >= part_count) continue;
        int band = (int)(it.xmin / sw); if (band < 0) band = 0;
        int sh = base + band; if (sh > maxb - 1) sh = maxb - 1;
        f32 dx = -(f32)(sh - base) * sw;
        AffineTransform mpre = AffineTransform::from_translation(-g_poll_craw[ci].x, -g_poll_craw[ci].y);
        RigidTransform dtb = it.dt; dtb.tx += dx;
        AffineTransform finalT = mpre.transform(dtb.compose());
        RigidTransform rd = finalT.decompose();
        if (out_angle) out_angle[oi] = (double)rd.rotation;
        if (out_tx) out_tx[oi] = (double)rd.tx;
        if (out_ty) out_ty[oi] = (double)rd.ty;
        if (out_sheet_id) out_sheet_id[oi] = sh;
        if (sh + 1 > max_sheet) max_sheet = sh + 1;
        ++written;
    }
    if (out_n_sheets) *out_n_sheets = max_sheet;
    return written;
}
