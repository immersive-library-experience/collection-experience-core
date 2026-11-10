using System.Net.Http;
using System.Numerics;
using System.Text.Json;
using CollectionKit.Core;

namespace CollectionKit.Processing;

/// <summary>
/// Search by description: "een schip op zee" finds the works that show one. The bundle carries an image
/// vector per item (vectors-image.bin, SigLIP 2); a query is turned into a vector in the same space and
/// every item gets SigLIP's probability that text and picture belong together,
/// <c>sigmoid(logitScale × cosine + logitBias)</c>. Concrete, visible descriptions work; abstract ones
/// ("a biblical scene") and names do not, which is why a profile offers this next to a text search
/// ("fuzzy+siglip"), not instead of one.
///
/// The text vector must come from the text tower of exactly the model that made the image vectors.
/// That tower runs outside this process: <c>tools/siglip_text_server.py</c> answers
/// <c>GET /embed?q=…</c> with <c>{ "model": …, "vector": […] }</c> on 127.0.0.1:8778 (or wherever
/// COLLECTIONKIT_SIGLIP_URL points). Its answer names its model and this provider refuses another
/// one: vectors of a different variant have the right length and mean nothing. No server, no image
/// layer, or the wrong model: no hits, said once on the console, and the text search next to it goes on.
/// The image vectors are read at the first search, not at start-up: they are hundreds of megabytes.
/// </summary>
public sealed class SiglipSearchProvider : IConfigurableSearchProvider
{
    public string Name => "siglip";

    public const float DefaultMinScore = 0.2f;

    /// <summary>From this probability up an item counts as a hit (measured on Rijksmuseum paintings:
    /// right answers score 0.6–0.99, something that is not there 0.000). A profile sets it with
    /// <c>"search": { "siglipMinScore": "0.1" }</c>.</summary>
    public float MinScore { get; set; } = DefaultMinScore;

    /// <summary>The hub correction (<c>"siglipHubCorrection": "true"</c>, off by default): take off each
    /// image what it scores against any text (the bundle's vectors-image-bias.bin) before scoring. It
    /// removes the pictures that answer every query, a photo with a caption, a page of print; the price
    /// is that a work which is itself such a picture can drop out of a query it belongs to.</summary>
    public bool HubCorrection { get; set; }

    /// <summary>The relative cut (<c>"siglipMargin": "0.03"</c>, 0 = off, the default): when the best
    /// item passes <see cref="MinScore"/>, every item whose cosine lies within this margin of the best
    /// is a hit too. The model ranks well but its probability is poorly calibrated: what belongs to a
    /// query sits right behind the best item, often below any fixed threshold. A query for something
    /// that is not there has no best item above the threshold, so it still finds nothing.</summary>
    public float Margin { get; set; }

    public void Configure(IReadOnlyDictionary<string, string> settings)
    {
        // a number strictly between 0 and 1, or the fallback
        float Number(string key, float fallback) =>
            settings.TryGetValue(key, out var text)
            && float.TryParse(text, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var value)
            && value > 0f && value < 1f
                ? value : fallback;
        MinScore = Number("siglipMinScore", DefaultMinScore);
        Margin = Number("siglipMargin", 0f);
        HubCorrection = settings.TryGetValue("siglipHubCorrection", out var hub)
                        && (hub.Equals("true", StringComparison.OrdinalIgnoreCase) || hub == "1");
    }

    private readonly Func<string, (string Model, float[] Vector)?> _embedText;
    private readonly object _gate = new();
    private CollectionBundle? _bundle;
    private float[]? _vectors;
    private float[]? _bias;
    private int _dim;
    private string _said = "";

    public SiglipSearchProvider() : this(EmbedOverHttp) { }

    /// <summary>With another source for the text vector (a test, an in-process model).</summary>
    public SiglipSearchProvider(Func<string, (string Model, float[] Vector)?> embedText) => _embedText = embedText;

    public void Index(CollectionBundle bundle)
    {
        lock (_gate)
        {
            _bundle = bundle;
            _vectors = null;
            _bias = null;
        }
    }

    public IReadOnlyList<SearchHit> Search(string query, int maxResults = 20)
    {
        query = query.Trim();
        var bundle = _bundle;
        var info = bundle?.ImageVectorInfo;
        if (query.Length < 3 || bundle is null || info is null)
            return [];

        (string Model, float[] Vector)? text;
        try { text = _embedText(query); }
        catch (Exception ex) { Say($"siglip: no text vector ({ex.Message}); search by description is off until tools/siglip_text_server.py answers"); return []; }
        if (text is null)
            return [];
        if (!string.Equals(text.Value.Model, info.Model, StringComparison.Ordinal) || text.Value.Vector.Length != info.Dim)
        {
            Say($"siglip: the text server runs {text.Value.Model} ({text.Value.Vector.Length}), the bundle's image vectors are {info.Model} ({info.Dim}); no search by description");
            return [];
        }

        float[] vectors;
        float[]? bias;
        int dim;
        lock (_gate)
        {
            if (!ReferenceEquals(bundle, _bundle))
                return [];
            _vectors ??= bundle.ImageVectors is { } rows ? Flatten(rows, out _dim) : bundle.ReadImageVectors(out _dim);
            if (_vectors is null)
                return [];
            if (HubCorrection && _bias is null)
            {
                _bias = bundle.ImageBias ?? bundle.ReadImageBias();
                if (_bias is null)
                    Say("siglip: the profile asks for the hub correction but the bundle has no vectors-image-bias.bin; searching without it (rerun tools/siglip_image_vectors.py and the importer)");
            }
            vectors = _vectors;
            bias = HubCorrection ? _bias : null;
            dim = _dim;
        }

        var queryVector = text.Value.Vector;
        var count = vectors.Length / dim;
        var cosines = new float[count];
        Parallel.For(0, count, i =>
        {
            var cosine = Dot(vectors, i * dim, queryVector);
            cosines[i] = bias is null ? cosine : cosine - bias[i];
        });
        float Score(int i) => 1f / (1f + MathF.Exp(-(info.LogitScale * cosines[i] + info.LogitBias)));

        // What passes: the threshold, and with a margin also what lies right behind the best item,
        // as long as that best item itself passes (and never an item without an image: cosine 0)
        var best = 0;
        for (var i = 1; i < count; i++)
            if (cosines[i] > cosines[best]) best = i;
        var floor = Margin > 0f && count > 0 && Score(best) >= MinScore ? cosines[best] - Margin : float.MaxValue;

        return Enumerable.Range(0, count)
            .Where(i => Score(i) >= MinScore || (cosines[i] >= floor && cosines[i] > 0f))
            .OrderByDescending(i => cosines[i])
            .Take(maxResults)
            .Select(i => new SearchHit(i, Score(i), "beeld"))
            .ToArray();
    }

    private void Say(string message)
    {
        if (message == _said) return;
        _said = message;
        Console.WriteLine(message);
    }

    private static float[] Flatten(float[][] rows, out int dim)
    {
        dim = rows.Length == 0 ? 0 : rows[0].Length;
        var flat = new float[(long)rows.Length * dim];
        for (var i = 0; i < rows.Length; i++)
            rows[i].CopyTo(flat, i * dim);
        return flat;
    }

    private static float Dot(float[] rows, int offset, float[] query)
    {
        var acc = Vector<float>.Zero;
        var lanes = Vector<float>.Count;
        var i = 0;
        for (; i + lanes <= query.Length; i += lanes)
            acc += new Vector<float>(rows, offset + i) * new Vector<float>(query, i);
        var dot = Vector.Dot(acc, Vector<float>.One);
        for (; i < query.Length; i++)
            dot += rows[offset + i] * query[i];
        return dot;
    }

    private static readonly HttpClient Http = new() { Timeout = TimeSpan.FromSeconds(4) };

    private static (string Model, float[] Vector)? EmbedOverHttp(string query)
    {
        var baseUrl = Environment.GetEnvironmentVariable("COLLECTIONKIT_SIGLIP_URL") is { Length: > 0 } url ? url : "http://127.0.0.1:8778";
        var json = Http.GetStringAsync($"{baseUrl.TrimEnd('/')}/embed?q={Uri.EscapeDataString(query)}").GetAwaiter().GetResult();
        using var doc = JsonDocument.Parse(json);
        var vector = doc.RootElement.GetProperty("vector").EnumerateArray().Select(v => v.GetSingle()).ToArray();
        return (doc.RootElement.GetProperty("model").GetString() ?? "", vector);
    }
}
