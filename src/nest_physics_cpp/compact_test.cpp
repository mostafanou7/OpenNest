// Standalone sanity test for compact_left (bottom-left slide-to-contact). Builds a tiny Layout with
// two 10x10 squares separated by a 10-unit gap and checks the right square slides left to touch the
// left one. Compile from src/nest_physics_cpp with the headers on the include path. Not part of the build.
#include "solver/driver.hpp"
#include <cstdio>

using namespace nest;

static Polygon square(f32 x0, f32 y0, f32 s) {
    std::vector<Point> v = { Point(x0, y0), Point(x0 + s, y0), Point(x0 + s, y0 + s), Point(x0, y0 + s) };
    return Polygon::create(std::move(v));
}

int main() {
    g_final_compact = true;     // compaction enabled
    g_compact_multidir = false; // BOTTOM-LEFT path

    Layout live;
    // Left square: [0,10] x [0,10], already at the wall.
    PlacedPart a; a.part_id = 0; a.d_transf = RigidTransform(0.0f, 0.0f, 0.0f);
    a.shape = std::make_shared<Polygon>(square(0.0f, 0.0f, 10.0f));
    // Right square: [20,30] x [0,10] -> a 10-unit gap to the left square (should close to x_min=10).
    PlacedPart b; b.part_id = 1; b.d_transf = RigidTransform(0.0f, 20.0f, 0.0f);
    b.shape = std::make_shared<Polygon>(square(20.0f, 0.0f, 10.0f));

    live.placed_parts.insert(a);
    live.placed_parts.insert(b);

    printf("BEFORE:\n");
    live.placed_parts.for_each([](PartKey, const PlacedPart& pi) {
        printf("  part %zu: tx=%.3f  x_min=%.3f x_max=%.3f\n",
               (size_t)pi.part_id, (double)pi.d_transf.tx,
               (double)pi.shape->bbox.x_min, (double)pi.shape->bbox.x_max);
    });

    compact_left(live, 100.0f, 100.0f, nullptr);

    printf("AFTER compact_left (BL):\n");
    live.placed_parts.for_each([](PartKey, const PlacedPart& pi) {
        printf("  part %zu: tx=%.3f  x_min=%.3f x_max=%.3f\n",
               (size_t)pi.part_id, (double)pi.d_transf.tx,
               (double)pi.shape->bbox.x_min, (double)pi.shape->bbox.x_max);
    });
    printf("EXPECT: part 1 x_min ~= 10 (touching part 0). If it stayed ~20, compact_left did not slide it.\n");

    // ---- Scenario 2: B slightly OVERLAPS A (exact geometry), and has a gap to C on its right.
    // Mimics the relaxer leaving a sub-mm exact overlap (it packs against the pole surrogate). If
    // compact_left bails on B (feasible(0)==false), B never slides and the B->C gap stays open.
    printf("\n--- Scenario 2: B overlaps A by 1 unit; C has a gap ---\n");
    Layout l2;
    PlacedPart A; A.part_id = 0; A.d_transf = RigidTransform(0.0f, 0.0f, 0.0f);
    A.shape = std::make_shared<Polygon>(square(0.0f, 0.0f, 10.0f));        // [0,10]
    PlacedPart B; B.part_id = 1; B.d_transf = RigidTransform(0.0f, 9.0f, 0.0f);
    B.shape = std::make_shared<Polygon>(square(9.0f, 0.0f, 10.0f));        // [9,19] -> overlaps A by 1
    PlacedPart C; C.part_id = 2; C.d_transf = RigidTransform(0.0f, 30.0f, 0.0f);
    C.shape = std::make_shared<Polygon>(square(30.0f, 0.0f, 10.0f));       // [30,40] -> gap
    l2.placed_parts.insert(A);
    l2.placed_parts.insert(B);
    l2.placed_parts.insert(C);
    compact_left(l2, 100.0f, 100.0f, nullptr);
    l2.placed_parts.for_each([](PartKey, const PlacedPart& pi) {
        printf("  part %zu: x_min=%.3f x_max=%.3f\n",
               (size_t)pi.part_id, (double)pi.shape->bbox.x_min, (double)pi.shape->bbox.x_max);
    });
    printf("If part 1 stays at x_min~=9 (still overlapping part 0) and part 2 stops at its right edge,\n");
    printf("that's the skip-on-overlap wedge: overlapping parts are never slid.\n");

    // ---- Scenario 3: the REAL comb parts from open_nest_debug.svg (x-900, y-1500).
    // Two identical comb borders placed in a row. In the solver output they sit with a ~2.42 gap
    // (combA teeth tip x_max=38.02, combB flat spine x_min=40.44). The user expects them touching.
    // Run the bottom-left compact_left and measure the final gap.
    printf("\n--- Scenario 3: real comb parts (expected gap in output was ~2.42) ---\n");
    auto poly_from = [](const std::vector<f32>& xy) {
        std::vector<Point> v; v.reserve(xy.size() / 2);
        for (usize i = 0; i + 1 < xy.size(); i += 2) v.push_back(Point(xy[i], xy[i + 1]));
        return Polygon::create(std::move(v));
    };
    std::vector<f32> combA = {
        25.79486f,86.3927f, 25.79486f,19.3285f, 30.1034f,19.3285f, 30.34106f,19.5155f, 30.66f,19.9812f,
        31.2077f,20.1176f, 31.7078f,19.8561f, 31.9082f,19.3285f, 31.9082f,16.6997f, 35.45404f,16.6997f,
        35.45404f,43.9305f, 35.267f,44.1682f, 34.80133f,44.4872f, 34.66486f,45.0348f, 34.9264f,45.5349f,
        35.45404f,45.7354f, 38.02167f,45.7354f, 38.02167f,57.3569f, 35.45404f,57.3569f, 34.9264f,57.5575f,
        34.66486f,58.0576f, 34.80133f,58.6052f, 35.267f,58.9242f, 35.45404f,59.1619f, 35.45404f,113.6235f,
        35.267f,113.8612f, 34.80133f,114.1802f, 34.66486f,114.7279f, 34.9264f,115.228f, 35.45404f,115.4283f,
        38.02167f,115.4283f, 38.02167f,127.05f, 35.45404f,127.05f, 34.9264f,127.2504f, 34.66486f,127.7505f,
        34.80133f,128.2983f, 35.267f,128.6172f, 35.45404f,128.8549f, 35.45404f,156.0857f, 31.9082f,156.0857f,
        31.9082f,153.4569f, 31.7078f,152.9293f, 31.2077f,152.6677f, 30.66f,152.8043f, 30.34106f,153.2699f,
        30.1034f,153.4569f, 25.79486f,153.4569f };
    std::vector<f32> combB = {
        40.44257f,86.3927f, 40.44257f,19.3285f, 44.75116f,19.3285f, 44.98883f,19.5155f, 45.3078f,19.9812f,
        45.8554f,20.1176f, 46.3556f,19.8561f, 46.556f,19.3285f, 46.556f,16.6997f, 50.1018f,16.6997f,
        50.1018f,43.9305f, 49.9148f,44.1682f, 49.44916f,44.4872f, 49.3126f,45.0348f, 49.57416f,45.5349f,
        50.1018f,45.7354f, 52.66943f,45.7354f, 52.66943f,57.3569f, 50.1018f,57.3569f, 49.57416f,57.5575f,
        49.3126f,58.0576f, 49.44916f,58.6052f, 49.9148f,58.9242f, 50.1018f,59.1619f, 50.1018f,113.6235f,
        49.9148f,113.8612f, 49.44916f,114.1802f, 49.3126f,114.7279f, 49.57416f,115.228f, 50.1018f,115.4283f,
        52.66943f,115.4283f, 52.66943f,127.05f, 50.1018f,127.05f, 49.57416f,127.2504f, 49.3126f,127.7505f,
        49.44916f,128.2983f, 49.9148f,128.6172f, 50.1018f,128.8549f, 50.1018f,156.0857f, 46.556f,156.0857f,
        46.556f,153.4569f, 46.3556f,152.9293f, 45.8554f,152.6677f, 45.3078f,152.8043f, 44.98883f,153.2699f,
        44.75116f,153.4569f, 40.44257f,153.4569f };

    Layout l3;
    PlacedPart pa; pa.part_id = 0; pa.d_transf = RigidTransform(0,0,0);
    pa.shape = std::make_shared<Polygon>(poly_from(combA));
    PlacedPart pb; pb.part_id = 1; pb.d_transf = RigidTransform(0,0,0);
    pb.shape = std::make_shared<Polygon>(poly_from(combB));
    l3.placed_parts.insert(pa);
    l3.placed_parts.insert(pb);

    f32 ax0 = 0, bx0 = 0;
    l3.placed_parts.for_each([&](PartKey, const PlacedPart& pi) {
        if (pi.part_id == 0) ax0 = pi.shape->bbox.x_max;
        else bx0 = pi.shape->bbox.x_min;
    });
    printf("BEFORE: combA x_max=%.4f  combB x_min=%.4f  gap=%.4f\n", (double)ax0, (double)bx0, (double)(bx0 - ax0));

    compact_left(l3, 1000.0f, 1000.0f, nullptr);

    f32 ax1 = 0, bx1 = 0;
    l3.placed_parts.for_each([&](PartKey, const PlacedPart& pi) {
        if (pi.part_id == 0) ax1 = pi.shape->bbox.x_max;
        else bx1 = pi.shape->bbox.x_min;
    });
    printf("AFTER compact_left (BL): combA x_max=%.4f  combB x_min=%.4f  gap=%.4f\n",
           (double)ax1, (double)bx1, (double)(bx1 - ax1));
    printf("If gap -> ~0, compact_left CAN close the 2.42 the solver left (so the real run isn't compacting).\n");
    printf("If gap stays ~2.42, the comb geometry itself blocks it (structural, not a compaction miss).\n");
    return 0;
}
