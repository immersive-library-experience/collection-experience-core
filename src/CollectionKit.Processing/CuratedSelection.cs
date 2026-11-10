using CollectionKit.Core;

namespace CollectionKit.Processing;

/// <summary>
/// Picks the subset of items a visitor sees first: the most iconic works, spread across the
/// whole collection. Greedy maximal-marginal-relevance over the bundle's vectors — each pick
/// maximises `λ·iconic + (1−λ)·distance to everything already picked`, so the wall opens with
/// recognisable works AND covers every corner of the collection instead of one dense cluster.
/// The result is ordered (most iconic first) so hosts can also take a smaller prefix.
/// </summary>
public static class CuratedSelection
{
    /// <param name="prior">Optional per-item iconic-ness prior in [0,1] from the importer
    /// (e.g. paintings over shards); combined with generic signals (image present, description
    /// richness, named creator).</param>
    /// <param name="categories">Optional per-item category label (e.g. the "soort" field).
    /// When given, every category gets a guaranteed share of the selection (√-scaled by its
    /// size, so small categories punch above their weight) — the opening view then spans
    /// paintings AND prints AND weapons AND costumes instead of drifting to the majority
    /// category, giving every visitor an entry point for their interest.</param>
    public static int[] Select(CollectionBundle bundle, int count, float[]? prior = null,
        string[]? categories = null, float lambda = 0.55f)
    {
        var vectors = bundle.Vectors
            ?? throw new InvalidOperationException("curated selection needs vectors.json in the bundle.");
        int n = bundle.Items.Count;
        count = Math.Min(count, n);

        // Per-category quotas: share ∝ √(category size), minimum 3 for any category that has 3
        var quota = new Dictionary<string, int>();
        if (categories is not null)
        {
            var sizes = categories.GroupBy(c => c).ToDictionary(g => g.Key, g => g.Count());
            var sqrtTotal = sizes.Values.Sum(size => Math.Sqrt(size));
            foreach (var (category, size) in sizes)
                quota[category] = Math.Min(size,
                    Math.Max(Math.Min(size, 3), (int)Math.Round(count * Math.Sqrt(size) / sqrtTotal)));
            // Rounding can under/overshoot the target count — the selection loop below treats
            // quotas as soft once every category has had its guaranteed turn
        }
        var takenPerCategory = new Dictionary<string, int>();

        var iconic = new float[n];
        for (int i = 0; i < n; i++)
        {
            var item = bundle.Items[i];
            float score = 0f;
            if (item.MediaFile.Length > 0) score += 0.30f;                       // a wall shows images
            score += 0.25f * Math.Min(1f, item.Summary.Length / 240f);           // documented = iconic
            var creator = item.Creator.ToLowerInvariant();
            if (creator.Length > 0 && creator != "anoniem" && creator != "onbekend" && creator != "unknown")
                score += 0.15f;
            // The importer's prior carries the popularity signal (masterpieces, famous
            // masters, type) — weighted so a true masterpiece reliably wins its slot
            score += 0.30f * (prior is null ? 0.5f : prior[i]);
            iconic[i] = score;
        }

        // minDist[i] = distance from i to the nearest already-selected item (farthest-point core)
        var selected = new List<int>(count);
        var minDist = new float[n];
        Array.Fill(minDist, float.MaxValue);
        var taken = new bool[n];

        // Past ~20× the target size, restrict the MMR to a per-category shortlist of the most
        // iconic items: O(pool·picks) instead of O(n·picks) keeps full-collection bakes fast,
        // and the discarded tail was never going to win a slot anyway
        if (n > count * 20)
        {
            var pool = new HashSet<int>();
            if (categories is not null)
            {
                foreach (var group in Enumerable.Range(0, n).GroupBy(i => categories[i]))
                    foreach (var i in group.OrderByDescending(i => iconic[i])
                                 .Take(Math.Max(quota.GetValueOrDefault(group.Key) * 8, 8)))
                        pool.Add(i);
            }
            else
            {
                foreach (var i in Enumerable.Range(0, n).OrderByDescending(i => iconic[i]).Take(count * 15))
                    pool.Add(i);
            }
            for (var i = 0; i < n; i++)
                if (!pool.Contains(i))
                    taken[i] = true; // out of the running AND out of the minDist bookkeeping
        }

        // Seed with the single most iconic item, then trade off iconic-ness against coverage.
        // Two passes when categories are given: first respecting the per-category quotas
        // (guaranteed diversity), then topping up freely if rounding left slots open.
        int first = Array.IndexOf(iconic, iconic.Max());
        Take(first);

        foreach (var respectQuota in categories is null ? new[] { false } : new[] { true, false })
        {
            while (selected.Count < count)
            {
                int best = -1;
                float bestScore = float.MinValue;
                for (int i = 0; i < n; i++)
                {
                    if (taken[i]) continue;
                    if (respectQuota && categories is not null &&
                        takenPerCategory.GetValueOrDefault(categories[i]) >= quota.GetValueOrDefault(categories[i]))
                        continue;
                    var score = lambda * iconic[i] + (1f - lambda) * Math.Min(1f, minDist[i]);
                    if (score > bestScore) { bestScore = score; best = i; }
                }
                if (best < 0) break; // all quotas exhausted — the top-up pass fills the rest
                Take(best);
            }
        }

        return [.. selected];

        void Take(int index)
        {
            taken[index] = true;
            selected.Add(index);
            if (categories is not null)
                takenPerCategory[categories[index]] = takenPerCategory.GetValueOrDefault(categories[index]) + 1;
            for (int i = 0; i < n; i++)
            {
                if (taken[i]) continue;
                var d = Distance(vectors[index], vectors[i]);
                if (d < minDist[i]) minDist[i] = d;
            }
        }
    }

    // Cosine distance on L2-normalised vectors reduces to 1 − dot
    private static float Distance(float[] a, float[] b) =>
        MathF.Max(0f, 1f - IvfIndex.Dot(a, b));
}
