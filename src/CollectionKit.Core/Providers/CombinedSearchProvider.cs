namespace CollectionKit.Core;

/// <summary>
/// Several search providers behind one, for a profile that names them with a plus
/// (<c>"searchProvider": "fuzzy+siglip"</c>): a text search finds names, titles and object numbers,
/// a search by description finds what is on the picture, and neither replaces the other. Their scores
/// are not on one scale, so the hits are not sorted together but dealt in turn, best of each first;
/// an item both found keeps its first place.
/// </summary>
public sealed class CombinedSearchProvider(IReadOnlyList<ISearchProvider> parts) : ISearchProvider
{
    public string Name => string.Join('+', parts.Select(p => p.Name));

    public void Index(CollectionBundle bundle)
    {
        foreach (var part in parts)
            part.Index(bundle);
    }

    public IReadOnlyList<SearchHit> Search(string query, int maxResults = 20)
    {
        var lists = parts.Select(p => p.Search(query, maxResults)).ToArray();
        var seen = new HashSet<int>();
        var hits = new List<SearchHit>(maxResults);
        for (var rank = 0; hits.Count < maxResults && lists.Any(l => rank < l.Count); rank++)
            foreach (var list in lists)
                if (rank < list.Count && hits.Count < maxResults && seen.Add(list[rank].ItemIndex))
                    hits.Add(list[rank]);
        return hits;
    }
}
