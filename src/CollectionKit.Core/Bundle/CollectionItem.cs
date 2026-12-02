namespace CollectionKit.Core;

/// <summary>
/// One object in a collection: a book, music album, artwork, news article, photo…
/// The bundle format is deliberately generic — installation-specific meaning goes into
/// <see cref="Kind"/>, <see cref="Fields"/> and <see cref="Links"/> rather than new properties,
/// so every importer/renderer/provider can work with every collection.
/// </summary>
public sealed class CollectionItem
{
    /// <summary>Stable unique id within the bundle (importers should derive it from the source id).</summary>
    public required string Id { get; init; }

    public required string Title { get; set; }
    public string Subtitle { get; set; } = string.Empty;

    /// <summary>Author / artist / maker, display-ready.</summary>
    public string Creator { get; set; } = string.Empty;

    /// <summary>Publication/creation date. Only the parts that are known need to be meaningful
    /// (e.g. year-only sources use Jan 1). Null when unknown.</summary>
    public DateOnly? Date { get; set; }

    /// <summary>Item type, e.g. "book", "album", "artwork", "news". Renderers may style per kind;
    /// layout providers may treat kinds differently (e.g. news items orbit their linked album).</summary>
    public string Kind { get; set; } = "item";

    /// <summary>Longer description / abstract / AI summary. Optional.</summary>
    public string Summary { get; set; } = string.Empty;

    /// <summary>Link to the canonical source page (catalogue, museum page, Muziekweb…). Optional.</summary>
    public string Url { get; set; } = string.Empty;

    /// <summary>Path of the item's image relative to the bundle's media/ directory. Empty = no image.</summary>
    public string MediaFile { get; set; } = string.Empty;

    /// <summary>Free-form source-specific metadata (publisher, genre, materials, OCLC number…).
    /// Search providers index these, and renderers can show them in detail panels, all but the hints
    /// that are for the renderer alone (<see cref="RendererHints"/>).</summary>
    public Dictionary<string, string> Fields { get; set; } = new();

    /// <summary>Typed relations to other items in the same bundle (e.g. a news item
    /// linking to the album it contextualises with relation "context-of").</summary>
    public List<ItemLink> Links { get; set; } = new();
}

/// <summary>A typed, directed relation between two items in the same bundle.</summary>
public sealed class ItemLink
{
    public required string TargetId { get; init; }

    /// <summary>Relation name, e.g. "context-of", "same-creator", "similar". Conventions, not enums —
    /// installations can invent relations without touching Core.</summary>
    public required string Relation { get; init; }
}
