namespace CollectionKit.Core;

/// <summary>
/// The renderer hints in <see cref="CollectionItem.Fields"/> that are for the renderer alone
/// (docs/bundle-format.md, "Renderer hints in fields"): no search finds an item through them and no
/// panel lists them. The time axis in pieces ("tijdas") is one: the Tijdbeeld importer writes the
/// same "120|950:5|1500:14" on every item of such a wall, so a visitor searching for "1500" would
/// otherwise light the whole wall. The press on a theme is another (the Fonos gothic reception,
/// 28-11-2026): "thema", the tone a model or a person gave a piece ("toon", "toon_door"), "landelijk",
/// and the pop agendas ("agenda", "agenda_data", a long list of dates) steer the dwaal's band of the
/// papers; a panel that listed "toon: -1" would show a model's reading as a fact. The other hints are
/// searched as they always were.
/// </summary>
public static class RendererHints
{
    private static readonly HashSet<string> RendererOnly = new(StringComparer.Ordinal)
    {
        "tijdas", "thema", "toon", "toon_door", "landelijk", "agenda", "agenda_data"
    };

    /// <summary>Whether a field is for the renderer alone: kept out of every search and every panel.</summary>
    public static bool IsRendererOnly(string field) => RendererOnly.Contains(field);
}
