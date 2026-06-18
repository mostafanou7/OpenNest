using System;
using System.Linq;
using nest_rhino_lib;

namespace opennest_2_tests
{
    // Headless tests for part_order.compute_order_permutation — the pure ordering core behind the
    // OpenNestCollision "Order" option. Mirrors the acceptance criteria in
    // opennest_collision_order_largest_first.md (Tests 1-6). No Rhino runtime required.
    internal static class Program
    {
        private static int _failures;

        private static int Main()
        {
            // Three parts with clearly different sizes (index -> keys).
            //   idx 0: area 10, bboxArea 12, w 3, h 4, maxDim 4
            //   idx 1: area 30, bboxArea 40, w 8, h 5, maxDim 8
            //   idx 2: area 20, bboxArea 25, w 5, h 5, maxDim 5
            double[] area     = { 10, 30, 20 };
            double[] bboxArea = { 12, 40, 25 };
            double[] width    = {  3,  8,  5 };
            double[] height   = {  4,  5,  5 };
            double[] maxDim   = {  4,  8,  5 };

            // Test 1: LargestFirst — descending area; deterministic across repeated runs.
            var large = Perm(1, 100, area, bboxArea, width, height, maxDim);
            AssertSeq("Test1 LargestFirst order", large, new[] { 1, 2, 0 });
            var largeAgain = Perm(1, 100, area, bboxArea, width, height, maxDim);
            AssertSeq("Test1 LargestFirst deterministic", largeAgain, large);

            // Test 2: SmallestFirst — ascending area.
            AssertSeq("Test2 SmallestFirst order",
                Perm(2, 0, area, bboxArea, width, height, maxDim), new[] { 0, 2, 1 });

            // Test 3: LongestFirst — descending maxDim (1:8, 2:5, 0:4).
            AssertSeq("Test3 LongestFirst order",
                Perm(3, 0, area, bboxArea, width, height, maxDim), new[] { 1, 2, 0 });

            // Test 4: WidestFirst — descending width (1:8, 2:5, 0:3).
            AssertSeq("Test4 WidestFirst order",
                Perm(4, 0, area, bboxArea, width, height, maxDim), new[] { 1, 2, 0 });

            // Test 5: Tie-break determinism. Equal area -> fall through to bboxArea, then maxDim, then
            // ORIGINAL INDEX ascending. With everything equal, LargestFirst must return identity.
            double[] eq = { 5, 5, 5, 5 };
            AssertSeq("Test5 all-equal -> identity (index tie-break)",
                Perm(1, 0, eq, eq, eq, eq, eq), new[] { 0, 1, 2, 3 });
            // Equal area, distinct bboxArea -> ordered by bboxArea desc.
            double[] eqA = { 7, 7, 7 };
            double[] bb  = { 1, 3, 2 };
            AssertSeq("Test5 equal-area, bboxArea tie-break",
                Perm(1, 0, eqA, bb, eqA, eqA, eqA), new[] { 1, 2, 0 });

            // Test 6: Random reproducibility + validity.
            var r1 = Perm(5, 42, area, bboxArea, width, height, maxDim);
            var r2 = Perm(5, 42, area, bboxArea, width, height, maxDim);
            AssertSeq("Test6 Random same-seed reproducible", r1, r2);
            AssertPermutation("Test6 Random is a valid permutation", r1, 3);
            // Different seeds CAN produce a different order (scan a few; at least one must differ).
            double[] a8 = Enumerable.Range(0, 8).Select(i => (double)i).ToArray();
            var baseR = Perm(5, 1, a8, a8, a8, a8, a8);
            bool anyDiff = Enumerable.Range(2, 10)
                .Any(s => !Perm(5, s, a8, a8, a8, a8, a8).SequenceEqual(baseR));
            Assert("Test6 Random varies with seed", anyDiff);

            // Every mode must yield a valid permutation (this is what guarantees parallel group lists —
            // boundary_sorted / geometry_sorted / disply_texts — stay aligned, i.e. Tests 3 & 4 in the spec).
            foreach (int mode in new[] { 1, 2, 3, 4, 5 })
                AssertPermutation($"Mode {mode} produces a valid permutation",
                    Perm(mode, 7, area, bboxArea, width, height, maxDim), 3);

            Console.WriteLine(_failures == 0
                ? "\nAll part-ordering tests PASSED."
                : $"\n{_failures} test(s) FAILED.");
            return _failures == 0 ? 0 : 1;
        }

        private static int[] Perm(int mode, int seed,
            double[] area, double[] bboxArea, double[] width, double[] height, double[] maxDim)
            => part_order.compute_order_permutation(mode, seed, area, bboxArea, width, height, maxDim);

        private static void AssertSeq(string name, int[] actual, int[] expected)
        {
            bool ok = actual.Length == expected.Length && actual.SequenceEqual(expected);
            Report(name, ok, $"expected [{string.Join(",", expected)}], got [{string.Join(",", actual)}]");
        }

        private static void AssertPermutation(string name, int[] perm, int n)
        {
            bool ok = perm.Length == n && perm.OrderBy(x => x).SequenceEqual(Enumerable.Range(0, n));
            Report(name, ok, $"got [{string.Join(",", perm)}]");
        }

        private static void Assert(string name, bool ok) => Report(name, ok, "condition was false");

        private static void Report(string name, bool ok, string detail)
        {
            if (ok) { Console.WriteLine($"  PASS  {name}"); }
            else { _failures++; Console.WriteLine($"  FAIL  {name}: {detail}"); }
        }
    }
}
