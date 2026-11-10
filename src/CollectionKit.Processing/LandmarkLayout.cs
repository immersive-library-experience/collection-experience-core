using CollectionKit.Core;

namespace CollectionKit.Processing;

/// <summary>
/// Global maps past the direct-UMAP ceiling: lay out a deterministic sample of "landmark"
/// items with the inner provider, then place every remaining item at the similarity-weighted
/// average of its nearest landmarks (found via <see cref="IvfIndex"/> over the landmarks),
/// plus a deterministic jitter so co-located items don't stack exactly. At wall zoom levels
/// the projection is indistinguishable from a full layout — the cloud only ever shows a few
/// hundred works at once — and placing a NEW item is O(landmark lookup), no rebake needed.
/// </summary>
public static class LandmarkLayout
{
    /// <summary>Landmark layout for a VECTOR-consuming inner provider (UMAP).</summary>
    public static async Task<float[][]> ComputeAsync(ILayoutProvider inner, float[][] vectors,
        int dimensions, int landmarkCount, IProgress<string>? progress = null,
        CancellationToken ct = default)
    {
        var n = vectors.Length;
        if (n <= landmarkCount)
            return await inner.ComputeLayoutAsync(new LayoutInput { Vectors = vectors }, dimensions, progress, ct);

        var landmarks = Stride(n, landmarkCount);
        progress?.Report($"landmark: inner layout of {landmarkCount}/{n} items");
        var landmarkVectors = landmarks.Select(i => vectors[i]).ToArray();
        var landmarkLayout = await inner.ComputeLayoutAsync(
            new LayoutInput { Vectors = landmarkVectors }, dimensions, progress, ct);
        return Project(vectors, landmarks, landmarkLayout, progress, ct);
    }

    /// <summary>
    /// Landmark layout for a DISTANCE-consuming inner provider (Sammon): exact cosine distances
    /// are computed for the landmark×landmark matrix only (5k landmarks ≈ 100 MB — fine, where
    /// the full collection would be petabytes). With <paramref name="rankNormalize"/> the
    /// distances are replaced by their rank scaled to (0,1]: e5 cosine distances bunch in a
    /// narrow band ("everything moderately far from everything"), whose metric optimum is a
    /// near-uniform ball — spreading the band to uniform lets Sammon articulate the structure
    /// that IS there. Duplicates (distance 0) keep distance 0 and are skipped as always.
    /// See docs/layout-choices.md for the full Sammon-vs-UMAP trade-off.
    /// </summary>
    public static async Task<float[][]> ComputeWithDistancesAsync(ILayoutProvider inner,
        float[][] vectors, int dimensions, int landmarkCount, bool rankNormalize = true,
        IProgress<string>? progress = null, CancellationToken ct = default)
    {
        var n = vectors.Length;
        var landmarks = n <= landmarkCount
            ? Enumerable.Range(0, n).ToArray()
            : Stride(n, landmarkCount);
        var k = landmarks.Length;

        progress?.Report($"landmark: exact distances for {k}/{n} landmarks");
        var normalized = new float[k][];
        Parallel.For(0, k, l => normalized[l] = IvfIndex.Normalize(vectors[landmarks[l]]));
        var distances = new float[k][];
        Parallel.For(0, k, a =>
        {
            distances[a] = new float[k];
        });
        Parallel.For(0, k, a =>
        {
            ct.ThrowIfCancellationRequested();
            for (var b = a + 1; b < k; b++)
            {
                var raw = 1f - IvfIndex.Dot(normalized[a], normalized[b]);
                var d = raw < 1e-4f ? 0f : raw; // duplicate snap, same as the cosine provider
                distances[a][b] = d;
                distances[b][a] = d;
            }
        });

        if (rankNormalize)
            RankNormalize(distances, progress);

        progress?.Report($"landmark: inner layout of {k}/{n} items");
        var landmarkLayout = await inner.ComputeLayoutAsync(
            new LayoutInput { Distances = distances }, dimensions, progress, ct);
        return n <= landmarkCount
            ? landmarkLayout
            : Project(vectors, landmarks, landmarkLayout, progress, ct);
    }

    /// <summary>Replaces every non-zero distance with its rank across the whole matrix, scaled
    /// to (0,1] — the distribution becomes uniform, only the ORDERING of distances survives.
    /// That is exactly what a wall map needs from Sammon (nearer = more similar) without the
    /// ball-shaped optimum a narrow distance band produces. Public: the Explorer's network
    /// stage applies the same treatment to its subset matrices for a consistent look.</summary>
    public static void RankNormalize(float[][] distances, IProgress<string>? progress = null)
    {
        progress?.Report("landmark: rank-normalising distances");
        var k = distances.Length;
        var values = new List<float>(k * (k - 1) / 2);
        for (var a = 0; a < k; a++)
            for (var b = a + 1; b < k; b++)
                if (distances[a][b] > 0f)
                    values.Add(distances[a][b]);
        var sorted = values.ToArray();
        Array.Sort(sorted);
        if (sorted.Length == 0)
            return;

        for (var a = 0; a < k; a++)
            for (var b = a + 1; b < k; b++)
                if (distances[a][b] > 0f)
                {
                    var rank = Array.BinarySearch(sorted, distances[a][b]);
                    if (rank < 0) rank = ~rank;
                    var d = (rank + 1f) / sorted.Length;
                    distances[a][b] = d;
                    distances[b][a] = d;
                }
    }

    /// <summary>Deterministic even stride through the collection — every set/era/category the
    /// harvest interleaves is represented among the landmarks.</summary>
    private static int[] Stride(int n, int landmarkCount)
    {
        var landmarks = new int[landmarkCount];
        for (var l = 0; l < landmarkCount; l++)
            landmarks[l] = (int)((long)l * n / landmarkCount);
        return landmarks;
    }

    /// <summary>Places every non-landmark item at the similarity-weighted average of its
    /// nearest landmarks (via an IVF index over the landmarks) plus a deterministic jitter.</summary>
    private static float[][] Project(float[][] vectors, int[] landmarks, float[][] landmarkLayout,
        IProgress<string>? progress, CancellationToken ct)
    {
        var n = vectors.Length;
        var landmarkCount = landmarks.Length;
        var isLandmark = new bool[n];
        foreach (var i in landmarks) isLandmark[i] = true;

        // Typical landmark spacing, for jitter scale
        float minX = float.MaxValue, maxX = float.MinValue, minY = float.MaxValue, maxY = float.MinValue;
        foreach (var p in landmarkLayout)
        {
            minX = Math.Min(minX, p[0]); maxX = Math.Max(maxX, p[0]);
            minY = Math.Min(minY, p[1]); maxY = Math.Max(maxY, p[1]);
        }
        var spacing = MathF.Sqrt((maxX - minX) * (maxY - minY) / landmarkCount);

        progress?.Report("landmark: projecting the rest");
        var normalizedLandmarks = new float[landmarkCount][];
        Parallel.For(0, landmarkCount, l => normalizedLandmarks[l] = IvfIndex.Normalize(vectors[landmarks[l]]));
        var index = IvfIndex.Build(normalizedLandmarks, progress: progress, ct: ct);

        var layout = new float[n][];
        for (var l = 0; l < landmarkCount; l++)
            layout[landmarks[l]] = landmarkLayout[l];

        var done = 0;
        Parallel.For(0, n, i =>
        {
            if (isLandmark[i]) return;
            ct.ThrowIfCancellationRequested();
            var nearest = index.Search(IvfIndex.Normalize(vectors[i]), topK: 8);

            // Sharpened similarity weights keep the projection local; the softmax-style shift
            // makes weights scale-free
            var maxScore = nearest[0].Score;
            float weightSum = 0, x = 0, y = 0;
            foreach (var (landmark, score) in nearest)
            {
                var weight = MathF.Exp(12f * (score - maxScore));
                weightSum += weight;
                x += weight * landmarkLayout[landmark][0];
                y += weight * landmarkLayout[landmark][1];
            }
            x /= weightSum;
            y /= weightSum;

            // Deterministic per-item jitter (golden-angle spiral by index) — items projected
            // onto the same landmarks fan out instead of stacking
            var angle = 2.399963f * i;
            var radius = 0.35f * spacing * (0.3f + 0.7f * (i % 97) / 97f);
            layout[i] = [x + radius * MathF.Cos(angle), y + radius * MathF.Sin(angle)];

            var progressCount = Interlocked.Increment(ref done);
            if (progressCount % 50000 == 0) progress?.Report($"landmark: projected {progressCount}");
        });

        return layout;
    }
}
