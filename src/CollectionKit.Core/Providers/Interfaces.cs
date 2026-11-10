namespace CollectionKit.Core;

/// <summary>
/// Provider contracts — the extension points of the framework. The public CollectionKit repo ships
/// open implementations of each (embedding cosine similarity, UMAP, force-directed); proprietary
/// packages (e.g. Sammon mapping, character-pattern fuzzy search) implement the same interfaces and
/// are discovered at runtime via <see cref="ProviderRegistry.LoadPluginAssembly"/>. RULE: grant
/// deliverables must run end-to-end on open providers only — proprietary providers are optional
/// enhancers, never requirements.
/// </summary>
public interface IImporter
{
    string Name { get; }

    /// <summary>Converts a source (API dump, harvest directory, curated JSON…) into a bundle.
    /// Settings are importer-specific key/value pairs from the profile or CLI.</summary>
    Task<CollectionBundle> ImportAsync(IReadOnlyDictionary<string, string> settings,
        IProgress<string>? progress = null, CancellationToken ct = default);
}

public interface ISimilarityProvider
{
    string Name { get; }

    /// <summary>Computes pairwise distances (lower = more similar) and top-k neighbors for the
    /// bundle's items. Implementations choose their signal: embedding vectors, fuzzy text
    /// patterns, metadata overlap…</summary>
    Task<SimilarityResult> ComputeAsync(CollectionBundle bundle, int topK,
        IProgress<string>? progress = null, CancellationToken ct = default);
}

public sealed class SimilarityResult
{
    /// <summary>Full symmetric distance matrix, aligned with bundle items. May be null for
    /// providers that only produce neighbor lists on large collections.</summary>
    public float[][]? Distances { get; init; }

    /// <summary>Top-k most similar item indices per item, best first.</summary>
    public required int[][] Neighbors { get; init; }
}

public interface ILayoutProvider
{
    string Name { get; }

    /// <summary>Projects items to 2D/3D positions (rows aligned with bundle items).
    /// Providers consume whichever inputs they need and must throw a clear error when a
    /// required input is missing (e.g. Sammon needs Distances, UMAP needs Vectors).</summary>
    Task<float[][]> ComputeLayoutAsync(LayoutInput input, int dimensions,
        IProgress<string>? progress = null, CancellationToken ct = default);
}

/// <summary>Everything a layout provider might want; producers fill what they have.</summary>
public sealed class LayoutInput
{
    public float[][]? Vectors { get; init; }
    public float[][]? Distances { get; init; }

    /// <summary>Item dates (aligned), for time-aware layouts such as the time-hybrid provider
    /// used by the Beeld &amp; Geluid music/news concept.</summary>
    public DateOnly?[]? Dates { get; init; }

    /// <summary>Item kinds (aligned) so layouts can treat e.g. "news" satellites differently.</summary>
    public string[]? Kinds { get; init; }

    /// <summary>Directed item relations as index pairs (from CollectionItem.Links), so layouts can
    /// keep linked items together (force-directed links, news satellites around albums…).</summary>
    public (int From, int To)[]? Links { get; init; }

    public static LayoutInput FromBundle(CollectionBundle bundle, float[][]? distances = null)
    {
        var indexById = new Dictionary<string, int>(bundle.Items.Count);
        for (var i = 0; i < bundle.Items.Count; i++)
            indexById[bundle.Items[i].Id] = i;

        var links = new List<(int, int)>();
        for (var i = 0; i < bundle.Items.Count; i++)
            foreach (var link in bundle.Items[i].Links)
                if (indexById.TryGetValue(link.TargetId, out var target))
                    links.Add((i, target));

        return new LayoutInput
        {
            Vectors = bundle.Vectors,
            Distances = distances,
            Dates = bundle.Items.Select(i => i.Date).ToArray(),
            Kinds = bundle.Items.Select(i => i.Kind).ToArray(),
            Links = links.ToArray(),
        };
    }
}

/// <summary>Layout providers that can also run as a LIVE, steppable session — the original
/// Rijksmuseum CollectionBrowser's signature look was the collection visibly organising itself
/// while the mapping iterated. Renderers detect this interface on the active layout's provider
/// and animate: start a session from the current positions, step it on a background thread, and
/// paint the moving positions each frame.</summary>
public interface IAnimatedLayoutProvider : ILayoutProvider
{
    /// <summary>Starts a steppable session. <paramref name="initialPositions"/> (e.g. the layout
    /// currently on screen) makes the animation continue from what the visitor sees instead of
    /// exploding from random positions.</summary>
    ILayoutSession StartSession(LayoutInput input, float[][]? initialPositions = null);
}

public interface ILayoutSession
{
    /// <summary>Advances the layout; returns false once converged (further calls are no-ops).</summary>
    bool Step(int iterations);

    /// <summary>Current positions, aligned with the input items. The returned buffer is reused
    /// across calls — copy the values out, don't hold the reference.</summary>
    float[][] Positions { get; }

    /// <summary>Provider-specific quality number (Sammon: stress; force: alpha). Lower/smaller is
    /// generally better; renderers may show it in the HUD.</summary>
    double Quality { get; }

    int Iteration { get; }
}

public interface ISearchProvider
{
    string Name { get; }

    /// <summary>Builds the index for a bundle. Called once at startup; must be safe to call again
    /// when the bundle is reloaded.</summary>
    void Index(CollectionBundle bundle);

    /// <summary>Free-text (possibly fuzzy) search over indexed items.</summary>
    IReadOnlyList<SearchHit> Search(string query, int maxResults = 20);
}

public readonly record struct SearchHit(int ItemIndex, float Score, string MatchedField);

/// <summary>A search provider with settings a profile can carry (profile.json, <c>"search": { … }</c>).
/// The whole bag is handed over; a provider takes the keys that are its own and falls back to its
/// defaults for the ones that are absent, so the same instance can serve another profile next.</summary>
public interface IConfigurableSearchProvider : ISearchProvider
{
    void Configure(IReadOnlyDictionary<string, string> settings);
}
