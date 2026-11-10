using CollectionKit.Core;
using UMAP;

namespace CollectionKit.Processing;

/// <summary>
/// Open layout provider: UMAP over embedding vectors, using the full recipe tuned for the
/// TU Delft Collection Wall (July 2026 — see the vendored UMAP's VENDORED.md and the Pca class
/// docs for the reasoning):
///   1. center + PCA-reduce + row-normalise the vectors (fixes sentence-embedding anisotropy),
///   2. UMAP with numberOfNeighbors 15 / minDist 0.5 and the top PCA components as the initial
///      embedding (deterministic global structure; the port lacks spectral init),
///   3. a minimum-separation relaxation pass so covers stay individually visible on a wall.
/// </summary>
public sealed class UmapLayoutProvider : ILayoutProvider
{
    public string Name => "umap";

    public int NumberOfNeighbors { get; init; } = 15;
    public float MinDist { get; init; } = 0.5f;
    public int PcaComponents { get; init; } = 50;
    public float MinSeparationFraction { get; init; } = 0.02f;

    public Task<float[][]> ComputeLayoutAsync(LayoutInput input, int dimensions,
        IProgress<string>? progress = null, CancellationToken ct = default) => Task.Run(() =>
    {
        var vectors = input.Vectors
            ?? throw new InvalidOperationException("umap layout needs vectors (bundle vectors.json).");

        progress?.Report("umap: PCA preprocessing");
        var projected = Pca.Reduce(vectors, Math.Min(PcaComponents, vectors[0].Length));
        var normalized = Pca.NormalizeRows(projected);
        var initial = Pca.TakeColumns(projected, dimensions);

        progress?.Report("umap: fitting");
        var umap = new Umap(distance: Umap.DistanceFunctions.Cosine,
            numberOfNeighbors: NumberOfNeighbors, dimensions: dimensions, minDist: MinDist);
        var epochs = umap.InitializeFit(normalized, initial);
        for (var i = 0; i < epochs; i++)
        {
            ct.ThrowIfCancellationRequested();
            if (i % 50 == 0) progress?.Report($"umap: epoch {i}/{epochs}");
            umap.Step();
        }

        var layout = umap.GetEmbedding();
        progress?.Report("umap: relaxation");
        Relaxation.EnforceMinimumSeparation(layout, MinSeparationFraction);
        return layout;
    }, ct);
}
