using CollectionKit.Core;

namespace CollectionKit.Processing;

/// <summary>
/// Steppable 2D force-directed simulation (charge repulsion, similarity links, centering,
/// collision), ported from the JazzSwarm prototype and generalised to index-based nodes.
/// Two uses:
///  • offline: <see cref="ForceDirectedLayoutProvider"/> runs it to convergence and bakes a layout;
///  • runtime: renderers tick it live for the organic "swarm" motion the Beeld &amp; Geluid concept
///    wants, calling <see cref="Reheat"/> on interaction. Pin nodes via <see cref="Pin"/>
///    (e.g. the time-hybrid layout pins x to the publication year).
/// </summary>
public sealed class ForceSimulation
{
    public sealed record Link(int Source, int Target, float Similarity);

    public readonly float[] X, Y, Vx, Vy;
    private readonly float?[] _fx, _fy;
    private readonly IReadOnlyList<Link> _links;
    private readonly int _n;

    public double Alpha { get; private set; } = 1.0;
    public double AlphaDecay { get; set; } = 0.02;
    public double AlphaMin { get; set; } = 0.001;

    public double ChargeStrength { get; set; } = -300;
    public double CollisionRadius { get; set; } = 40;
    /// <summary>Per-node collision radius; null = <see cref="CollisionRadius"/> for every node.</summary>
    public float[]? Radii { get; set; }
    /// <summary>Per-node mass: when two nodes overlap the lighter one moves more (a card yields
    /// to a cover). null = equal masses, the symmetric push-apart.</summary>
    public float[]? Mass { get; set; }
    public double LinkDistance { get; set; } = 400;
    public double LinkStrength { get; set; } = 0.3;
    public double CenterStrength { get; set; } = 0.03;
    public double VelocityDecay { get; set; } = 0.4;
    public double CenterX { get; set; }
    public double CenterY { get; set; }

    public ForceSimulation(int nodeCount, IReadOnlyList<Link> links, int seed = 42)
    {
        _n = nodeCount;
        _links = links;
        X = new float[_n]; Y = new float[_n]; Vx = new float[_n]; Vy = new float[_n];
        _fx = new float?[_n]; _fy = new float?[_n];

        var rng = new Random(seed);
        for (var i = 0; i < _n; i++)
        {
            X[i] = (float)((rng.NextDouble() - 0.5) * 1000);
            Y[i] = (float)((rng.NextDouble() - 0.5) * 1000);
        }
    }

    /// <summary>Pin a coordinate (null unpins). Pinned axes ignore forces — used for fixed
    /// time axes and for "grab and hold" interactions.</summary>
    public void Pin(int index, float? fx, float? fy)
    {
        _fx[index] = fx;
        _fy[index] = fy;
    }

    public void Reheat(double alpha = 0.5) => Alpha = Math.Max(Alpha, alpha);

    /// <summary>Advances one tick; returns false once settled (alpha below minimum).</summary>
    public bool Tick()
    {
        Alpha += (AlphaMin - Alpha) * AlphaDecay;
        if (Alpha < AlphaMin)
            return false;

        // Charge: quadratic n-body repulsion — fine for the hundreds of nodes these installations show
        for (var i = 0; i < _n; i++)
        {
            for (var j = i + 1; j < _n; j++)
            {
                double dx = X[j] - X[i], dy = Y[j] - Y[i];
                var dist = Math.Sqrt(dx * dx + dy * dy) + 1;
                var force = ChargeStrength * Alpha / (dist * dist);
                var fx = dx / dist * force;
                var fy = dy / dist * force;
                Vx[i] -= (float)fx; Vy[i] -= (float)fy;
                Vx[j] += (float)fx; Vy[j] += (float)fy;
            }
        }

        // Links: springs whose rest length grows as similarity shrinks
        foreach (var link in _links)
        {
            double dx = X[link.Target] - X[link.Source], dy = Y[link.Target] - Y[link.Source];
            var dist = Math.Sqrt(dx * dx + dy * dy) + 1;
            var targetDist = (1 - link.Similarity) * LinkDistance + 50;
            var strength = link.Similarity * LinkStrength * Alpha;
            var force = (dist - targetDist) * strength / dist;
            Vx[link.Source] += (float)(dx * force); Vy[link.Source] += (float)(dy * force);
            Vx[link.Target] -= (float)(dx * force); Vy[link.Target] -= (float)(dy * force);
        }

        // Centering
        for (var i = 0; i < _n; i++)
        {
            Vx[i] += (float)((CenterX - X[i]) * CenterStrength * Alpha);
            Vy[i] += (float)((CenterY - Y[i]) * CenterStrength * Alpha);
        }

        // Collision: push-apart when circles overlap, split by mass (the lighter node moves more)
        for (var i = 0; i < _n; i++)
        {
            var ri = Radii?[i] ?? CollisionRadius;
            var mi = Mass?[i] ?? 1f;
            for (var j = i + 1; j < _n; j++)
            {
                double dx = X[j] - X[i], dy = Y[j] - Y[i];
                var dist = Math.Sqrt(dx * dx + dy * dy) + 0.1;
                var reach = ri + (Radii?[j] ?? CollisionRadius);
                if (dist >= reach)
                    continue;
                var mj = Mass?[j] ?? 1f;
                var overlap = reach - dist;
                var shareI = mj / (mi + mj); // i moves in proportion to the OTHER's mass
                Vx[i] -= (float)(dx / dist * overlap * shareI); Vy[i] -= (float)(dy / dist * overlap * shareI);
                Vx[j] += (float)(dx / dist * overlap * (1 - shareI)); Vy[j] += (float)(dy / dist * overlap * (1 - shareI));
            }
        }

        // Integrate (pinned axes snap and zero their velocity)
        for (var i = 0; i < _n; i++)
        {
            if (_fx[i] is { } fx) { X[i] = fx; Vx[i] = 0; }
            else { Vx[i] *= (float)(1 - VelocityDecay); X[i] += Vx[i]; }

            if (_fy[i] is { } fy) { Y[i] = fy; Vy[i] = 0; }
            else { Vy[i] *= (float)(1 - VelocityDecay); Y[i] += Vy[i]; }
        }

        return true;
    }
}

/// <summary>
/// Open layout provider that bakes the force simulation to convergence. Links come from
/// <see cref="LayoutInput.Links"/> when present (explicit relations, e.g. news→album) plus the
/// top similarity pairs from <see cref="LayoutInput.Distances"/> when available.
/// </summary>
public sealed class ForceDirectedLayoutProvider : ILayoutProvider
{
    public string Name => "force";

    /// <summary>How many strongest similarity links to derive per item when distances are given.</summary>
    public int SimilarityLinksPerItem { get; init; } = 3;
    public int MaxTicks { get; init; } = 600;

    public Task<float[][]> ComputeLayoutAsync(LayoutInput input, int dimensions,
        IProgress<string>? progress = null, CancellationToken ct = default) => Task.Run(() =>
    {
        if (dimensions != 2)
            throw new NotSupportedException("force layout is 2D (use umap for 3D layouts).");

        var n = input.Kinds?.Length ?? input.Vectors?.Length ?? input.Distances?.Length
            ?? throw new InvalidOperationException("force layout needs kinds, vectors or distances to know the item count.");

        var links = BuildLinks(input, n, SimilarityLinksPerItem);
        var sim = new ForceSimulation(n, links);

        for (var tick = 0; tick < MaxTicks; tick++)
        {
            ct.ThrowIfCancellationRequested();
            if (tick % 100 == 0) progress?.Report($"force: tick {tick}/{MaxTicks}");
            if (!sim.Tick())
                break;
        }

        var layout = new float[n][];
        for (var i = 0; i < n; i++)
            layout[i] = [sim.X[i], sim.Y[i]];
        Relaxation.EnforceMinimumSeparation(layout, 0.02f);
        return layout;
    }, ct);

    internal static List<ForceSimulation.Link> BuildLinks(LayoutInput input, int n, int linksPerItem = 3)
    {
        var links = new List<ForceSimulation.Link>();

        if (input.Links is not null)
            foreach (var (from, to) in input.Links)
                links.Add(new ForceSimulation.Link(from, to, Similarity: 0.9f)); // explicit relations bind tightly

        if (input.Distances is { } distances)
        {
            var maxDistance = distances.SelectMany(row => row).Max();
            if (maxDistance <= 0) maxDistance = 1;
            for (var i = 0; i < n; i++)
            {
                var row = distances[i];
                var self = i;
                foreach (var j in Enumerable.Range(0, n).Where(j => j != self).OrderBy(j => row[j]).Take(linksPerItem))
                {
                    if (j > i) // add each pair once
                        links.Add(new ForceSimulation.Link(i, j, Similarity: 1f - row[j] / maxDistance));
                }
            }
        }

        return links;
    }
}
