using CollectionKit.Core;

namespace CollectionKit.Processing;

/// <summary>
/// Open layout provider for time-anchored collections (the Beeld &amp; Geluid music/news concept):
/// the x axis is publication time, the y axis is similarity structure. Implemented as a force
/// simulation with every dated item's x pinned to its date position — similarity links and
/// collision then organise y, so albums from the same year stack by relatedness instead of
/// overlapping. Items whose kind is "news" get no similarity links of their own; their explicit
/// links (news → album, relation "context-of") pull them next to the album they contextualise.
/// </summary>
public sealed class TimeHybridLayoutProvider : ILayoutProvider
{
    public string Name => "timeline";

    /// <summary>Width of the time axis in layout units (y organises itself around ±height/2).</summary>
    public float TimeAxisWidth { get; init; } = 2400f;

    public int MaxTicks { get; init; } = 600;

    /// <summary>Collision radius of a cover (layout units). The renderer sizes covers by the
    /// layout's own spacing, so this sets the spacing, not the pixels.</summary>
    public float CoverRadius { get; init; } = 40f;

    /// <summary>Radius of the text cards ("news", "movement") relative to a cover's.</summary>
    public float CardRadiusShare { get; init; } = 1f;

    /// <summary>Mass of a text card relative to a cover: below 1 the cards yield to the covers when
    /// they overlap, so the albums keep their place and the cards fill the gaps.</summary>
    public float CardMass { get; init; } = 1f;

    /// <summary>0 = a linear time axis; 1 = every item gets the same width of axis, so busy years
    /// stretch and empty ones shrink; in between a blend. Counts are smoothed over three years.</summary>
    public float DensityWarp { get; init; } = 0f;

    /// <summary>What a text card counts for in the density (a cover counts 1).</summary>
    public float CardDensityWeight { get; init; } = 0.5f;

    private static bool IsCard(string? kind) => kind == "news" || kind == "movement";

    /// <summary>x of every dated item on an axis of <paramref name="width"/>: linear in time,
    /// blended with the cumulative density of items so that busy years take more room.</summary>
    public static float[] TimeAxis(DateOnly?[] dates, string[]? kinds, float width, float warp, float cardWeight)
    {
        var n = dates.Length;
        var x = new float[n];
        var dated = dates.Where(d => d.HasValue).Select(d => d!.Value.DayNumber).ToArray();
        if (dated.Length == 0) return x;
        float minDay = dated.Min(), maxDay = dated.Max();
        var daySpan = MathF.Max(1f, maxDay - minDay);

        // density per year, smoothed over the year before and after
        var minYear = dates.Where(d => d.HasValue).Min(d => d!.Value.Year);
        var maxYear = dates.Where(d => d.HasValue).Max(d => d!.Value.Year);
        var years = maxYear - minYear + 1;
        var count = new float[years];
        for (var i = 0; i < n; i++)
            if (dates[i] is { } d)
                count[d.Year - minYear] += kinds != null && IsCard(kinds[i]) ? cardWeight : 1f;
        var smooth = new float[years];
        for (var y = 0; y < years; y++)
            smooth[y] = 0.25f * (y > 0 ? count[y - 1] : 0) + 0.5f * count[y] + 0.25f * (y < years - 1 ? count[y + 1] : 0) + 0.15f;
        // cumulative, at the START of each year; within a year, linear by day
        var cumulative = new float[years + 1];
        for (var y = 0; y < years; y++) cumulative[y + 1] = cumulative[y] + smooth[y];
        var total = cumulative[years];

        for (var i = 0; i < n; i++)
        {
            if (dates[i] is not { } d) continue;
            var linear = (d.DayNumber - minDay) / daySpan;
            var y = d.Year - minYear;
            var intoYear = (d.DayOfYear - 1) / 366f;
            var warped = (cumulative[y] + smooth[y] * intoYear) / total;
            var t = (1 - warp) * linear + warp * warped;
            x[i] = t * width - width / 2;
        }
        return x;
    }

    public Task<float[][]> ComputeLayoutAsync(LayoutInput input, int dimensions,
        IProgress<string>? progress = null, CancellationToken ct = default) => Task.Run(() =>
    {
        if (dimensions != 2)
            throw new NotSupportedException("timeline layout is 2D by design (time axis + similarity axis).");
        var dates = input.Dates
            ?? throw new InvalidOperationException("timeline layout needs item dates.");
        var n = dates.Length;

        if (!dates.Any(d => d.HasValue))
            throw new InvalidOperationException("timeline layout: no item has a date.");

        var links = ForceDirectedLayoutProvider.BuildLinks(input, n);
        var kinds = input.Kinds;
        var sim = new ForceSimulation(n, links)
        {
            // Gentler charge than the free-form swarm: x is pinned, so repulsion only works in y
            // and too much of it stretches the band into a thin line.
            ChargeStrength = -120,
            LinkDistance = 250,
            CollisionRadius = CoverRadius,
            Radii = kinds == null ? null : kinds.Select(k => IsCard(k) ? CoverRadius * CardRadiusShare : CoverRadius).ToArray(),
            Mass = kinds == null ? null : kinds.Select(k => IsCard(k) ? CardMass : 1f).ToArray(),
        };

        var axis = TimeAxis(dates, kinds, TimeAxisWidth, DensityWarp, CardDensityWeight);
        for (var i = 0; i < n; i++)
        {
            if (dates[i].HasValue)
                sim.Pin(i, axis[i], null); // x fixed to (warped) time, y free for the similarity forces
            // Undated items (should be rare) float freely and settle near their links
        }

        for (var tick = 0; tick < MaxTicks; tick++)
        {
            ct.ThrowIfCancellationRequested();
            if (tick % 100 == 0) progress?.Report($"timeline: tick {tick}/{MaxTicks}");
            if (!sim.Tick())
                break;
        }

        var layout = new float[n][];
        for (var i = 0; i < n; i++)
            layout[i] = [sim.X[i], sim.Y[i]];
        return layout;
    }, ct);
}
