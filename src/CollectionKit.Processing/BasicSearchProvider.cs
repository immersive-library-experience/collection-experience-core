using CollectionKit.Core;

namespace CollectionKit.Processing;

/// <summary>
/// Open baseline search: case-insensitive substring matching over title, creator, summary and
/// fields (all but the renderer's own, <see cref="RendererHints"/>), scored by field weight and
/// match position. Deliberately simple — it exists so the
/// open-only profile has working search out of the box. The proprietary character-pattern fuzzy
/// engine plugs in as a drop-in ISearchProvider upgrade (typo tolerance, product codes, ranking).
/// </summary>
public sealed class BasicSearchProvider : ISearchProvider
{
    public string Name => "basic";

    private sealed record Entry(int ItemIndex, string Text, string Field, float Weight);
    private readonly List<Entry> _index = new();

    public void Index(CollectionBundle bundle)
    {
        _index.Clear();
        for (var i = 0; i < bundle.Items.Count; i++)
        {
            var item = bundle.Items[i];
            Add(i, item.Title, "title", 1.0f);
            Add(i, item.Creator, "creator", 0.8f);
            Add(i, item.Subtitle, "subtitle", 0.6f);
            Add(i, item.Summary, "summary", 0.4f);
            foreach (var (key, value) in item.Fields)
                if (!RendererHints.IsRendererOnly(key))   // layout numbers, not words a visitor looks for
                    Add(i, value, key, 0.5f);
        }

        void Add(int itemIndex, string text, string field, float weight)
        {
            if (!string.IsNullOrWhiteSpace(text))
                _index.Add(new Entry(itemIndex, text.ToLowerInvariant(), field, weight));
        }
    }

    public IReadOnlyList<SearchHit> Search(string query, int maxResults = 20)
    {
        var needle = query.Trim().ToLowerInvariant();
        if (needle.Length == 0)
            return [];

        var best = new Dictionary<int, SearchHit>();
        foreach (var entry in _index)
        {
            var position = entry.Text.IndexOf(needle, StringComparison.Ordinal);
            if (position < 0)
                continue;
            // Earlier matches in more important fields score higher
            var score = entry.Weight * (position == 0 ? 1f : 1f / (1f + position / 20f));
            if (!best.TryGetValue(entry.ItemIndex, out var existing) || score > existing.Score)
                best[entry.ItemIndex] = new SearchHit(entry.ItemIndex, score, entry.Field);
        }

        return best.Values.OrderByDescending(h => h.Score).Take(maxResults).ToArray();
    }
}
