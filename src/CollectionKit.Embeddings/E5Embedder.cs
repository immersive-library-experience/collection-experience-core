using Microsoft.ML.OnnxRuntime;
using Microsoft.ML.OnnxRuntime.Tensors;
using System.Text;
using System.Text.Json;

namespace CollectionKit.Embeddings;

/// <summary>
/// Produces multilingual sentence embeddings from a local ONNX model (default:
/// intfloat/multilingual-e5-base via the Xenova export — 768-dim, supports Dutch, English and
/// 50+ other languages). Embeddings from a composed title/creator/description text give layout
/// and similarity providers far better discrimination than metadata one-hots: works cluster by
/// what they depict, not just by who made them.
///
/// Handles:
///  - WordPiece (BERT-style, vocab = JSON object, special tokens [CLS]/[SEP])
///  - SentencePiece Unigram (XLM-RoBERTa-style, vocab = JSON array, special tokens &lt;s&gt;/&lt;/s&gt;)
///  - Pre-pooled output [1, hidden] and unpooled [1, seq_len, hidden]
///  - Instruction prefixes ("query: " for the E5 family — quality degrades measurably without
///    one; for symmetric doc-to-doc similarity the E5 authors recommend "query: " on both sides)
/// </summary>
public sealed class E5Embedder : IDisposable
{
    private const string ModelUrl = "https://huggingface.co/Xenova/multilingual-e5-base/resolve/main/onnx/model.onnx";
    private const string TokenizerUrl = "https://huggingface.co/Xenova/multilingual-e5-base/resolve/main/tokenizer.json";
    private const string TextPrefix = "query: ";
    private const int MaxTokens = 512;
    private const char SpaceMark = '▁'; // U+2581 SentencePiece word-boundary marker

    private readonly InferenceSession _session;
    private readonly Dictionary<string, int> _vocab;
    private readonly bool _hasTokenTypeIds;
    private readonly bool _isSentencePiece;
    private readonly int _clsId;
    private readonly int _sepId;
    private readonly int _unkId;

    /// <summary>
    /// Shared model location: the same directory the CollectionWall pipeline downloads to, so
    /// one 1.1 GB model file serves every project on the machine.
    /// </summary>
    public static string DefaultModelDirectory => Path.Combine(
        Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
        "mlnet-resources", "MultilingualE5Base");

    /// <summary>True when the model files are already on disk (i.e. Create needs no network).</summary>
    public static bool IsModelAvailable(string? modelDirectory = null)
    {
        var dir = modelDirectory ?? DefaultModelDirectory;
        return File.Exists(Path.Combine(dir, "model.onnx")) && File.Exists(Path.Combine(dir, "tokenizer.json"));
    }

    private E5Embedder(InferenceSession session, Dictionary<string, int> vocab, bool isSentencePiece)
    {
        _session = session;
        _vocab = vocab;
        _isSentencePiece = isSentencePiece;
        _hasTokenTypeIds = session.InputMetadata.ContainsKey("token_type_ids");

        if (isSentencePiece)
        {
            _clsId = vocab.GetValueOrDefault("<s>", 0);
            _sepId = vocab.GetValueOrDefault("</s>", 2);
            _unkId = vocab.GetValueOrDefault("<unk>", 3);
        }
        else
        {
            _clsId = vocab["[CLS]"];
            _sepId = vocab["[SEP]"];
            _unkId = vocab.GetValueOrDefault("[UNK]", 100);
        }
    }

    public static async Task<E5Embedder> CreateAsync(string? modelDirectory = null,
        IProgress<string>? progress = null, HttpClient? http = null)
    {
        var modelDir = modelDirectory ?? DefaultModelDirectory;
        var modelPath = Path.Combine(modelDir, "model.onnx");
        var tokenizerPath = Path.Combine(modelDir, "tokenizer.json");

        Directory.CreateDirectory(modelDir);
        if (!File.Exists(tokenizerPath) || !File.Exists(modelPath))
        {
            using var ownHttp = http is null ? new HttpClient { Timeout = TimeSpan.FromMinutes(30) } : null;
            var client = http ?? ownHttp!;
            await DownloadIfMissingAsync(client, tokenizerPath, TokenizerUrl, "tokenizer.json", progress);
            await DownloadIfMissingAsync(client, modelPath, ModelUrl, "ONNX model (~1.1 GB)", progress);
        }

        var (vocab, isSentencePiece) = LoadTokenizerJson(tokenizerPath);
        progress?.Report($"e5: {(isSentencePiece ? "SentencePiece Unigram" : "WordPiece")} tokenizer, vocab {vocab.Count}");
        return new E5Embedder(new InferenceSession(modelPath), vocab, isSentencePiece);
    }

    // ── Vocab loading ─────────────────────────────────────────────────────────

    private static (Dictionary<string, int> vocab, bool isSentencePiece) LoadTokenizerJson(string path)
    {
        using var doc = JsonDocument.Parse(File.ReadAllText(path));
        var modelElem = doc.RootElement.GetProperty("model");
        var tokenizerType = modelElem.TryGetProperty("type", out var typeProp)
            ? typeProp.GetString() ?? string.Empty : string.Empty;
        var vocabProp = modelElem.GetProperty("vocab");
        var vocab = new Dictionary<string, int>();

        if (vocabProp.ValueKind == JsonValueKind.Object)
        {
            // WordPiece / BPE: { "token": id, … }
            foreach (var entry in vocabProp.EnumerateObject())
                vocab[entry.Name] = entry.Value.GetInt32();
        }
        else if (vocabProp.ValueKind == JsonValueKind.Array)
        {
            // SentencePiece Unigram: [ [token, score], … ] — array index IS the id
            int idx = 0;
            foreach (var element in vocabProp.EnumerateArray())
            {
                string? token = element.ValueKind == JsonValueKind.Array
                    ? element[0].GetString()
                    : element.GetString();
                if (token is not null) vocab[token] = idx;
                idx++;
            }
        }
        else
        {
            throw new InvalidDataException($"Unexpected vocab format ({vocabProp.ValueKind}) in tokenizer.json");
        }

        bool isSentencePiece = tokenizerType is "Unigram" || vocabProp.ValueKind == JsonValueKind.Array;
        return (vocab, isSentencePiece);
    }

    // ── Embedding ─────────────────────────────────────────────────────────────

    public float[] Embed(string text)
    {
        var (inputIds, attMask, tokenTypeIds) = Tokenize(TextPrefix + text);
        int seqLen = inputIds.Length;
        int[] tensorDims = [1, seqLen];

        var inputs = new List<NamedOnnxValue>
        {
            NamedOnnxValue.CreateFromTensor("input_ids",
                new DenseTensor<long>(new Memory<long>(inputIds), tensorDims)),
            NamedOnnxValue.CreateFromTensor("attention_mask",
                new DenseTensor<long>(new Memory<long>(attMask), tensorDims)),
        };
        if (_hasTokenTypeIds)
            inputs.Add(NamedOnnxValue.CreateFromTensor("token_type_ids",
                new DenseTensor<long>(new Memory<long>(tokenTypeIds), tensorDims)));

        using var results = _session.Run(inputs);
        var outputTensor = results[0].AsTensor<float>();
        var outputShape = outputTensor.Dimensions; // [1,hidden] or [1,seq_len,hidden]
        float[] flat = outputTensor.ToArray();

        float[] embedding = outputShape.Length == 2
            ? flat[..outputShape[1]]                              // model pools internally
            : MeanPool(flat, attMask, seqLen, outputShape[2]);    // token-level → mean pool

        return L2Normalize(embedding);
    }

    private static float[] MeanPool(float[] flat, long[] attMask, int seqLen, int hidden)
    {
        var result = new float[hidden];
        int valid = 0;
        for (int i = 0; i < seqLen; i++)
        {
            if (attMask[i] == 0) continue;
            valid++;
            int off = i * hidden;
            for (int j = 0; j < hidden; j++)
                result[j] += flat[off + j];
        }
        if (valid > 0)
            for (int j = 0; j < hidden; j++) result[j] /= valid;
        return result;
    }

    private static float[] L2Normalize(float[] v)
    {
        float norm = MathF.Sqrt(v.Sum(x => x * x));
        if (norm > 1e-8f)
            for (int i = 0; i < v.Length; i++) v[i] /= norm;
        return v;
    }

    // ── Tokenization ─────────────────────────────────────────────────────────

    private (long[] inputIds, long[] attMask, long[] tokenTypeIds) Tokenize(string text)
    {
        var ids = new List<int> { _clsId };

        if (_isSentencePiece)
            SentencePieceTokenize(text, ids);
        else
            WordPieceTokenize(text, ids);

        ids.Add(_sepId);
        if (ids.Count > MaxTokens)
        {
            ids.RemoveRange(MaxTokens - 1, ids.Count - MaxTokens);
            ids.Add(_sepId);
        }

        var inputIds = ids.Select(x => (long)x).ToArray();
        var attMask = Enumerable.Repeat(1L, inputIds.Length).ToArray();
        var tokenTypeIds = new long[inputIds.Length];
        return (inputIds, attMask, tokenTypeIds);
    }

    // SentencePiece Unigram: normalise spaces → ▁, greedy longest-match
    private void SentencePieceTokenize(string text, List<int> ids)
    {
        var normalised = SpaceMark + text.Trim().Replace(' ', SpaceMark);
        int start = 0;
        while (start < normalised.Length && ids.Count < MaxTokens - 1)
        {
            int end = Math.Min(normalised.Length, start + 32);
            int bestId = -1, bestLen = 0;
            while (end > start)
            {
                if (_vocab.TryGetValue(normalised[start..end], out int subId))
                { bestId = subId; bestLen = end - start; break; }
                end--;
            }
            if (bestId == -1) { ids.Add(_unkId); start++; }
            else { ids.Add(bestId); start += bestLen; }
        }
    }

    // WordPiece: whitespace/punct split, then greedy subword with ## prefix
    private void WordPieceTokenize(string text, List<int> ids)
    {
        foreach (var word in BasicTokenize(text))
        {
            if (_vocab.TryGetValue(word, out int directId))
            {
                ids.Add(directId);
            }
            else
            {
                int start = 0; bool isBad = false;
                while (start < word.Length)
                {
                    int end = word.Length, bestId = -1;
                    while (start < end)
                    {
                        var sub = start == 0 ? word[start..end] : "##" + word[start..end];
                        if (_vocab.TryGetValue(sub, out int subId)) { bestId = subId; break; }
                        end--;
                    }
                    if (bestId == -1) { isBad = true; break; }
                    ids.Add(bestId); start = end;
                }
                if (isBad) ids.Add(_unkId);
            }
            if (ids.Count >= MaxTokens - 1) break;
        }
    }

    private static IEnumerable<string> BasicTokenize(string text)
    {
        var buf = new StringBuilder();
        foreach (char c in text)
        {
            if (char.IsWhiteSpace(c))
            { if (buf.Length > 0) { yield return buf.ToString(); buf.Clear(); } }
            else if (char.IsPunctuation(c) || char.IsSymbol(c))
            { if (buf.Length > 0) { yield return buf.ToString(); buf.Clear(); } yield return c.ToString(); }
            else buf.Append(c);
        }
        if (buf.Length > 0) yield return buf.ToString();
    }

    // ── Download helper ───────────────────────────────────────────────────────

    private static async Task DownloadIfMissingAsync(HttpClient http, string path, string url,
        string label, IProgress<string>? progress)
    {
        if (File.Exists(path)) return;

        progress?.Report($"e5: downloading {label} …");
        using var response = await http.GetAsync(url, HttpCompletionOption.ResponseHeadersRead);
        response.EnsureSuccessStatusCode();
        var total = response.Content.Headers.ContentLength ?? 0;

        await using var src = await response.Content.ReadAsStreamAsync();
        await using (var dst = new FileStream(path + ".tmp", FileMode.Create, FileAccess.Write, FileShare.None, 65536, true))
        {
            var buf = new byte[65536]; long read = 0; int lastPct = -1; int n;
            while ((n = await src.ReadAsync(buf)) > 0)
            {
                await dst.WriteAsync(buf.AsMemory(0, n));
                read += n;
                if (total > 0)
                {
                    int pct = (int)(100.0 * read / total);
                    if (pct != lastPct && pct % 10 == 0) { progress?.Report($"e5: {label}: {pct}%"); lastPct = pct; }
                }
            }
            await dst.FlushAsync();
        }

        if (File.Exists(path)) File.Delete(path);
        File.Move(path + ".tmp", path);
        progress?.Report($"e5: {label} ready.");
    }

    public void Dispose() => _session.Dispose();
}
