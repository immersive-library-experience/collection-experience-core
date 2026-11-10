using System.Numerics;

namespace CollectionKit.Processing;

/// <summary>
/// Inverted-file approximate-nearest-neighbour index over L2-normalised vectors: a k-means
/// coarse quantizer assigns every vector to its nearest centroid; a query probes the closest
/// few centroid lists and scores only those candidates with exact SIMD dot products. This is
/// the "rough similarity over everything" stage that scales to the full collection — recall is
/// approximate, but every consumer re-ranks its candidate pool exactly, so ranking quality
/// only depends on the true neighbours being *somewhere* in the probed lists.
/// </summary>
public sealed class IvfIndex
{
    private readonly float[][] _vectors;
    private readonly float[][] _centroids;
    private readonly int[][] _lists; // centroid → member indices

    public int Count => _vectors.Length;

    private IvfIndex(float[][] vectors, float[][] centroids, int[][] lists)
    {
        _vectors = vectors;
        _centroids = centroids;
        _lists = lists;
    }

    /// <param name="vectors">Must be L2-normalised (dot = cosine similarity).</param>
    /// <param name="clusters">0 = auto (≈4√n, clamped).</param>
    public static IvfIndex Build(float[][] vectors, int clusters = 0,
        IProgress<string>? progress = null, CancellationToken ct = default)
    {
        var n = vectors.Length;
        var k = clusters > 0 ? clusters : Math.Clamp((int)(4 * Math.Sqrt(n)), 8, 4096);
        k = Math.Min(k, Math.Max(1, n));

        // Init centroids from an even stride through the data (deterministic), then a few
        // Lloyd iterations — coarse quantization doesn't need convergence, just balance
        var centroids = new float[k][];
        for (var c = 0; c < k; c++)
            centroids[c] = (float[])vectors[(int)((long)c * n / k)].Clone();

        var assignment = new int[n];
        for (var iteration = 0; iteration < 6; iteration++)
        {
            ct.ThrowIfCancellationRequested();
            Parallel.For(0, n, i => assignment[i] = Nearest(centroids, vectors[i]));

            var sums = new float[k][];
            var counts = new int[k];
            for (var c = 0; c < k; c++) sums[c] = new float[vectors[0].Length];
            for (var i = 0; i < n; i++)
            {
                counts[assignment[i]]++;
                var sum = sums[assignment[i]];
                var v = vectors[i];
                for (var d = 0; d < v.Length; d++) sum[d] += v[d];
            }
            for (var c = 0; c < k; c++)
                if (counts[c] > 0)
                    centroids[c] = Normalize(sums[c]);
            progress?.Report($"knn: k-means iteration {iteration + 1}/6");
        }

        var lists = Enumerable.Range(0, k)
            .Select(c => Enumerable.Range(0, n).Where(i => assignment[i] == c).ToArray())
            .ToArray();
        return new IvfIndex(vectors, centroids, lists);
    }

    /// <summary>Indices of the (approximately) most similar vectors to the query, best first,
    /// with their dot products. Excludes <paramref name="exclude"/> (pass -1 to keep all).</summary>
    public (int Index, float Score)[] Search(float[] query, int topK, int probes = 0, int exclude = -1)
    {
        probes = probes > 0 ? probes : Math.Clamp(_centroids.Length / 16, 4, 64);
        probes = Math.Min(probes, _centroids.Length);

        // Best `probes` centroids by dot product
        var centroidScores = new (int C, float S)[_centroids.Length];
        for (var c = 0; c < _centroids.Length; c++)
            centroidScores[c] = (c, Dot(_centroids[c], query));
        Array.Sort(centroidScores, (a, b) => b.S.CompareTo(a.S));

        var best = new List<(int Index, float Score)>(topK * 4);
        for (var p = 0; p < probes; p++)
            foreach (var i in _lists[centroidScores[p].C])
                if (i != exclude)
                    best.Add((i, Dot(_vectors[i], query)));

        return best
            .OrderByDescending(candidate => candidate.Score)
            .Take(topK)
            .ToArray();
    }

    private static int Nearest(float[][] centroids, float[] v)
    {
        var best = 0;
        var bestScore = float.MinValue;
        for (var c = 0; c < centroids.Length; c++)
        {
            var score = Dot(centroids[c], v);
            if (score > bestScore) { bestScore = score; best = c; }
        }
        return best;
    }

    /// <summary>SIMD dot product (the hot path — everything above funnels into this).</summary>
    public static float Dot(float[] a, float[] b)
    {
        var acc = Vector<float>.Zero;
        var lanes = Vector<float>.Count;
        var i = 0;
        for (; i + lanes <= a.Length; i += lanes)
            acc += new Vector<float>(a, i) * new Vector<float>(b, i);
        var dot = Vector.Dot(acc, Vector<float>.One);
        for (; i < a.Length; i++)
            dot += a[i] * b[i];
        return dot;
    }

    public static float[] Normalize(float[] v)
    {
        var norm = MathF.Sqrt(Dot(v, v));
        if (norm < 1e-8f) return (float[])v.Clone();
        var result = new float[v.Length];
        for (var i = 0; i < v.Length; i++) result[i] = v[i] / norm;
        return result;
    }
}
