// Shared with the CollectionWall OpenStack-2.0 pipeline (CollectionMapperLib, MIT) - keep in sync when tuning.
namespace CollectionKit.Processing
{
    /// <summary>
    /// Post-processing for UMAP layouts shown on the physical wall (2026-07 layout-quality work).
    ///
    /// UMAP optimises neighbourhood structure, not display density: cluster members can land
    /// (near-)on top of each other. Measured on the previous positions3D.json, the median
    /// nearest-neighbour distance was 0.034 in a cloud spanning ~25 units — books rendered as
    /// overlapping / z-fighting covers in TouchDesigner. This pass iteratively pushes any pair of
    /// points closer than a minimum separation apart, preserving the overall shape while
    /// guaranteeing breathing room between books.
    /// </summary>
    public static class Relaxation
    {
        /// <summary>
        /// Enforces a minimum pairwise distance between points, in place. Works for any dimensionality
        /// (2D and 3D layouts alike). Each iteration moves every too-close pair symmetrically apart along
        /// their connecting line; iteration stops as soon as no pair violates the minimum (typically a
        /// handful of iterations) or after <paramref name="maxIterations"/> as a hard safety cap.
        /// Deterministic: coincident points are separated along a direction derived from a fixed seed.
        /// </summary>
        /// <param name="positions">Point rows, modified in place.</param>
        /// <param name="minSeparationFraction">Minimum allowed pair distance as a fraction of the initial
        /// bounding-box diagonal, so the setting is independent of UMAP's arbitrary output scale.
        /// 0.02 means "2% of the cloud size"; raise it for more breathing room, at the cost of distorting
        /// dense clusters more.</param>
        public static void EnforceMinimumSeparation(float[][] positions, float minSeparationFraction = 0.02f, int maxIterations = 200)
        {
            var n = positions.Length;
            if (n < 2)
                return;
            var dims = positions[0].Length;

            // Fix the target distance from the *initial* bounding box, so the repulsion itself cannot
            // inflate the target as the cloud grows
            var diagonalSquared = 0.0;
            for (var d = 0; d < dims; d++)
            {
                float min = float.MaxValue, max = float.MinValue;
                foreach (var p in positions)
                {
                    if (p[d] < min) min = p[d];
                    if (p[d] > max) max = p[d];
                }
                diagonalSquared += (double)(max - min) * (max - min);
            }
            var minSeparation = (float)(Math.Sqrt(diagonalSquared) * minSeparationFraction);
            if (minSeparation <= 0)
                return;
            var minSeparationSquared = minSeparation * minSeparation;

            var rng = new Random(42);
            for (var iteration = 0; iteration < maxIterations; iteration++)
            {
                var violations = 0;
                for (var i = 0; i < n; i++)
                {
                    for (var j = i + 1; j < n; j++)
                    {
                        var distSquared = 0f;
                        for (var d = 0; d < dims; d++)
                        {
                            var delta = positions[i][d] - positions[j][d];
                            distSquared += delta * delta;
                        }
                        if (distSquared >= minSeparationSquared)
                            continue;
                        violations++;

                        var dist = MathF.Sqrt(distSquared);
                        if (dist < 1e-9f)
                        {
                            // Coincident points (e.g. duplicate records): pick a random direction to split along
                            for (var d = 0; d < dims; d++)
                            {
                                var nudge = ((float)rng.NextDouble() - 0.5f) * minSeparation;
                                positions[i][d] += nudge;
                                positions[j][d] -= nudge;
                            }
                            continue;
                        }

                        // Push both points half the deficit apart along their connecting line
                        var push = 0.5f * (minSeparation - dist) / dist;
                        for (var d = 0; d < dims; d++)
                        {
                            var delta = (positions[i][d] - positions[j][d]) * push;
                            positions[i][d] += delta;
                            positions[j][d] -= delta;
                        }
                    }
                }
                if (violations == 0)
                    return;
            }
        }
    }
}
