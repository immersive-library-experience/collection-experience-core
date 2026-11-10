using CollectionKit.Core;

namespace CollectionKit.Processing;

/// <summary>
/// Open similarity provider: cosine distance over the bundle's embedding vectors.
/// This is the baseline signal for every collection that ships vectors (e.g. multilingual-e5
/// sentence embeddings for books, audio/metadata feature vectors for albums). Proprietary
/// providers (e.g. character-pattern fuzzy similarity) implement the same interface and can be
/// swapped in per profile.
/// </summary>
public sealed class CosineSimilarityProvider : ISimilarityProvider
{
    public string Name => "cosine";

    public Task<SimilarityResult> ComputeAsync(CollectionBundle bundle, int topK,
        IProgress<string>? progress = null, CancellationToken ct = default) => Task.Run(() =>
    {
        var vectors = bundle.Vectors
            ?? throw new InvalidOperationException("cosine similarity needs vectors.json in the bundle.");
        var n = vectors.Length;
        var distances = new float[n][];

        for (var a = 0; a < n; a++)
        {
            ct.ThrowIfCancellationRequested();
            if (a % 100 == 0) progress?.Report($"cosine distances {a}/{n}");
            distances[a] = new float[n];
        }

        // Distance = 1 - cosine similarity, symmetric — compute the upper triangle once
        for (var a = 0; a < n; a++)
        {
            ct.ThrowIfCancellationRequested();
            for (var b = a + 1; b < n; b++)
            {
                // Snap near-zero distances to exactly 0. Two reasons, both learned on a 4.8k
                // harvest: float arithmetic yields cosine fractionally ABOVE 1 for identical
                // vectors (distance -1e-7 drove Sammon stress to -810), and catalogue
                // near-duplicates (same description, one word apart) yield d ≈ 1e-5, whose
                // (d*−d)²/d* stress terms explode (stress 30,000). Consumers treat exact 0
                // as "same item" and skip the pair.
                var raw = 1f - Cosine(vectors[a], vectors[b]);
                var d = raw < 1e-4f ? 0f : raw;
                distances[a][b] = d;
                distances[b][a] = d;
            }
        }

        var neighbors = new int[n][];
        for (var i = 0; i < n; i++)
        {
            var row = distances[i];
            var self = i;
            neighbors[i] = Enumerable.Range(0, n)
                .Where(j => j != self)
                .OrderBy(j => row[j])
                .Take(topK)
                .ToArray();
        }

        return new SimilarityResult { Distances = distances, Neighbors = neighbors };
    }, ct);

    private static float Cosine(float[] a, float[] b)
    {
        float dot = 0, na = 0, nb = 0;
        for (var i = 0; i < a.Length; i++)
        {
            dot += a[i] * b[i];
            na += a[i] * a[i];
            nb += b[i] * b[i];
        }
        var denominator = MathF.Sqrt(na) * MathF.Sqrt(nb);
        return denominator < 1e-8f ? 0f : dot / denominator;
    }
}
