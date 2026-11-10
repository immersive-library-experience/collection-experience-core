using CollectionKit.Core;

namespace CollectionKit.Processing;

/// <summary>
/// kNN-only similarity for collections past the full-matrix ceiling: an <see cref="IvfIndex"/>
/// over the bundle vectors yields each item's top-k neighbour list WITHOUT materialising any
/// n² distances (843k works = a ~200 MB neighbour graph instead of petabytes). Distances stays
/// null by contract — consumers that need exact distances (Sammon, the network stage) compute
/// them on their (small) relevant subset, which is the "accurate second stage" of the design.
/// </summary>
public sealed class KnnSimilarityProvider : ISimilarityProvider
{
    public string Name => "knn";

    public Task<SimilarityResult> ComputeAsync(CollectionBundle bundle, int topK,
        IProgress<string>? progress = null, CancellationToken ct = default) => Task.Run(() =>
    {
        var vectors = bundle.Vectors
            ?? throw new InvalidOperationException("knn similarity needs vectors.json in the bundle.");
        var n = vectors.Length;
        var neighbors = new int[n][];
        if (n == 0)
            return new SimilarityResult { Neighbors = neighbors };

        progress?.Report($"knn: normalising {n} vectors");
        var normalized = new float[n][];
        Parallel.For(0, n, i => normalized[i] = IvfIndex.Normalize(vectors[i]));

        var index = IvfIndex.Build(normalized, progress: progress, ct: ct);

        progress?.Report($"knn: querying top-{topK} for {n} items");
        var done = 0;
        Parallel.For(0, n, () => 0, (i, _, local) =>
        {
            ct.ThrowIfCancellationRequested();
            neighbors[i] = index.Search(normalized[i], topK, exclude: i)
                .Select(hit => hit.Index).ToArray();
            var progress100 = Interlocked.Increment(ref done);
            if (progress100 % 20000 == 0) progress?.Report($"knn: {progress100}/{n}");
            return local;
        }, _ => { });

        return new SimilarityResult { Neighbors = neighbors }; // Distances intentionally null
    }, ct);
}
