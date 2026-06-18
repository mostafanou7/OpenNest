using System;

namespace nest_rhino_lib
{
    // Pure part-ordering core for the collision solver — NO Rhino types, so it can be unit-tested headless
    // (the test project links this single file directly; see src/opennest_2_tests). nest_geo.reorder_groups
    // computes the per-group sort keys from Rhino geometry and delegates the permutation to this class.
    //
    // orderMode: 0 = Input (caller treats as no-op), 1 = LargestFirst, 2 = SmallestFirst, 3 = LongestFirst,
    //            4 = WidestFirst, 5 = Random.
    public static class part_order
    {
        // Returns a permutation `perm` where perm[newPosition] = originalGroupIndex.
        // Determinism: every comparison sort uses the original index as the FINAL tie-breaker; Random uses a
        // seeded Fisher-Yates so the same seed + same input always yields the same order.
        public static int[] compute_order_permutation(
            int orderMode, int seed,
            double[] area, double[] bboxArea, double[] width, double[] height, double[] maxDim)
        {
            int n = area.Length;
            var perm = new int[n];
            for (int i = 0; i < n; i++) perm[i] = i;

            if (orderMode == 5)
            {
                // Deterministic Fisher-Yates: same seed + same input => same order.
                var rng = new Random(seed);
                for (int i = n - 1; i > 0; i--)
                {
                    int j = rng.Next(i + 1);
                    int t = perm[i]; perm[i] = perm[j]; perm[j] = t;
                }
                return perm;
            }

            Comparison<int> cmp;
            switch (orderMode)
            {
                case 2: // SmallestFirst: area asc, bboxArea asc, maxDim asc, index asc
                    cmp = (a, b) =>
                    {
                        int c = area[a].CompareTo(area[b]); if (c != 0) return c;
                        c = bboxArea[a].CompareTo(bboxArea[b]); if (c != 0) return c;
                        c = maxDim[a].CompareTo(maxDim[b]); if (c != 0) return c;
                        return a.CompareTo(b);
                    };
                    break;
                case 3: // LongestFirst: maxDim desc, area desc, bboxArea desc, index asc
                    cmp = (a, b) =>
                    {
                        int c = maxDim[b].CompareTo(maxDim[a]); if (c != 0) return c;
                        c = area[b].CompareTo(area[a]); if (c != 0) return c;
                        c = bboxArea[b].CompareTo(bboxArea[a]); if (c != 0) return c;
                        return a.CompareTo(b);
                    };
                    break;
                case 4: // WidestFirst: width desc, area desc, bboxArea desc, index asc
                    cmp = (a, b) =>
                    {
                        int c = width[b].CompareTo(width[a]); if (c != 0) return c;
                        c = area[b].CompareTo(area[a]); if (c != 0) return c;
                        c = bboxArea[b].CompareTo(bboxArea[a]); if (c != 0) return c;
                        return a.CompareTo(b);
                    };
                    break;
                default: // 1 = LargestFirst: area desc, bboxArea desc, maxDim desc, index asc
                    cmp = (a, b) =>
                    {
                        int c = area[b].CompareTo(area[a]); if (c != 0) return c;
                        c = bboxArea[b].CompareTo(bboxArea[a]); if (c != 0) return c;
                        c = maxDim[b].CompareTo(maxDim[a]); if (c != 0) return c;
                        return a.CompareTo(b);
                    };
                    break;
            }
            Array.Sort(perm, cmp);
            return perm;
        }
    }
}
