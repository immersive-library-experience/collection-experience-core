using System.Security.Cryptography;
using System.Text;
using System.Text.Json;

namespace CollectionKit.Embeddings;

/// <summary>
/// Append-only binary store for embedding vectors: &lt;base&gt;.ids (one row per line, insertion
/// order: <c>id</c> or <c>id\thash</c>) + &lt;base&gt;.bin (raw little-endian float32, rows × dim).
/// The JSON cache it replaces rewrote the full dictionary on every flush — O(n²) I/O that stops
/// being funny around 10k works; appending a vector here is one 3 KB write. A full collection
/// (843k × 768) is ~2.6 GB, loaded once per bake (the bake needs every vector anyway for the ANN
/// index and layouts).
///
/// A vector is only as good as the text it was made from, so every row carries the hash of that
/// text (docs/stabiele-ids.md, step 2): <see cref="TryGet"/> misses when the text changed, and the
/// new vector is appended as a later row for the same id (the latest row wins). Rows written before
/// hashes existed have none; they are trusted once, the caller's hash is adopted, and
/// <see cref="Compact"/> writes it out. <see cref="Compact"/> also drops superseded rows and ids
/// that left the set, so the store cannot grow without bound across rebuilds.
/// </summary>
public sealed class EmbeddingStore
{
    private readonly string _idsPath;
    private readonly string _binPath;
    private readonly Dictionary<string, int> _index = new();     // id -> latest row
    private readonly List<string> _ids = new();                   // per row
    private readonly List<string?> _hashes = new();               // per row, null = written before hashes
    private readonly List<float[]> _vectors = new();              // per row
    private int _dim;
    private int _adopted;                                        // hashes taken over in memory, not yet on disk

    /// <summary>Rows in the files, superseded ones included.</summary>
    public int Count => _vectors.Count;

    /// <summary>Distinct ids that resolve to a vector.</summary>
    public int Distinct => _index.Count;

    private EmbeddingStore(string basePath)
    {
        _idsPath = basePath + ".ids";
        _binPath = basePath + ".bin";
    }

    /// <summary>Opens (creating if absent) the store at basePath (no extension). When a legacy
    /// JSON cache exists at <paramref name="legacyJsonPath"/> and the store is empty, its
    /// entries are imported once and the JSON is renamed to .bak.</summary>
    public static EmbeddingStore Open(string basePath, string? legacyJsonPath = null)
    {
        var store = new EmbeddingStore(basePath);
        store.LoadExisting();

        if (store.Count == 0 && legacyJsonPath is not null && File.Exists(legacyJsonPath))
        {
            var legacy = JsonSerializer.Deserialize<Dictionary<string, float[]>>(
                File.ReadAllText(legacyJsonPath),
                new JsonSerializerOptions { PropertyNameCaseInsensitive = true })!;
            foreach (var (id, vector) in legacy)
                store.Append(id, vector);
            File.Move(legacyJsonPath, legacyJsonPath + ".bak", overwrite: true);
        }
        return store;
    }

    /// <summary>The content hash of an embedded text: what a row is checked against.</summary>
    public static string HashOf(string text) =>
        Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(text)))[..32].ToLowerInvariant();

    private void LoadExisting()
    {
        if (!File.Exists(_idsPath) || !File.Exists(_binPath))
            return;
        var lines = File.ReadAllLines(_idsPath);
        var bytes = File.ReadAllBytes(_binPath);
        if (lines.Length == 0)
            return;
        _dim = bytes.Length / lines.Length / sizeof(float);
        if (_dim == 0 || (long)_dim * lines.Length * sizeof(float) != bytes.Length)
            throw new InvalidDataException($"{_binPath}: {bytes.Length} bytes do not divide over {lines.Length} rows of {_idsPath}");
        for (var i = 0; i < lines.Length; i++)
        {
            var vector = new float[_dim];
            Buffer.BlockCopy(bytes, i * _dim * sizeof(float), vector, 0, _dim * sizeof(float));
            var tab = lines[i].IndexOf('\t');
            var id = tab < 0 ? lines[i] : lines[i][..tab];
            var hash = tab < 0 ? null : lines[i][(tab + 1)..];
            _index[id] = _vectors.Count;                          // a later row supersedes an earlier one
            _ids.Add(id);
            _hashes.Add(string.IsNullOrEmpty(hash) ? null : hash);
            _vectors.Add(vector);
        }
    }

    public bool Contains(string id) => _index.ContainsKey(id);

    /// <summary>The latest vector for the id, whatever text it was made from.</summary>
    public float[] Get(string id) => _vectors[_index[id]];

    /// <summary>The vector for the id when it was made from text with this hash. A row without a
    /// hash (written before hashes existed) is trusted and takes this hash from now on.</summary>
    public bool TryGet(string id, string hash, out float[] vector)
    {
        if (_index.TryGetValue(id, out var row))
        {
            if (_hashes[row] is null)
            {
                _hashes[row] = hash;
                _adopted++;
            }
            if (_hashes[row] == hash)
            {
                vector = _vectors[row];
                return true;
            }
        }
        vector = [];
        return false;
    }

    /// <summary>Stores the vector for the id as made from text with this hash; an earlier row for
    /// the id is superseded (and removed by <see cref="Compact"/>).</summary>
    public void Put(string id, string hash, float[] vector)
    {
        if (id.Contains('\t') || id.Contains('\n'))
            throw new ArgumentException($"id may not contain a tab or newline: {id}");
        if (_index.TryGetValue(id, out var row) && _hashes[row] == hash)
            return;
        AppendRow(id, hash, vector);
    }

    /// <summary>Stores a vector without a content hash. Kept for the legacy JSON import; new code
    /// uses <see cref="Put"/> so a changed text is noticed.</summary>
    public void Append(string id, float[] vector)
    {
        if (_index.ContainsKey(id))
            return;
        AppendRow(id, null, vector);
    }

    private void AppendRow(string id, string? hash, float[] vector)
    {
        if (_dim == 0) _dim = vector.Length;
        if (vector.Length != _dim)
            throw new InvalidOperationException($"embedding dim {vector.Length} != store dim {_dim}");

        var bytes = new byte[_dim * sizeof(float)];
        Buffer.BlockCopy(vector, 0, bytes, 0, bytes.Length);
        using (var bin = new FileStream(_binPath, FileMode.Append, FileAccess.Write))
            bin.Write(bytes);
        File.AppendAllLines(_idsPath, [hash is null ? id : $"{id}\t{hash}"]);

        _index[id] = _vectors.Count;
        _ids.Add(id);
        _hashes.Add(hash);
        _vectors.Add(vector);
    }

    /// <summary>Rewrites the store with one row per id, only for the ids to keep, with every hash
    /// known so far. Returns the number of rows dropped (superseded rows and ids no longer in the
    /// set). The files are replaced atomically after the new ones are complete.</summary>
    public int Compact(IEnumerable<string> keep)
    {
        var keepSet = new HashSet<string>(keep);
        var rows = _index.Where(kv => keepSet.Contains(kv.Key)).Select(kv => kv.Value).OrderBy(r => r).ToList();
        var dropped = _vectors.Count - rows.Count;
        if (dropped == 0 && _adopted == 0)
            return 0;

        var idsTmp = _idsPath + ".tmp";
        var binTmp = _binPath + ".tmp";
        using (var ids = new StreamWriter(idsTmp, false, new UTF8Encoding(false)) { NewLine = "\n" })
        using (var bin = new FileStream(binTmp, FileMode.Create, FileAccess.Write))
        {
            var bytes = new byte[_dim * sizeof(float)];
            foreach (var row in rows)
            {
                ids.WriteLine(_hashes[row] is null ? _ids[row] : $"{_ids[row]}\t{_hashes[row]}");
                Buffer.BlockCopy(_vectors[row], 0, bytes, 0, bytes.Length);
                bin.Write(bytes);
            }
        }
        File.Move(idsTmp, _idsPath, overwrite: true);
        File.Move(binTmp, _binPath, overwrite: true);
        _adopted = 0;

        var newIds = rows.Select(r => _ids[r]).ToList();
        var newHashes = rows.Select(r => _hashes[r]).ToList();
        var newVectors = rows.Select(r => _vectors[r]).ToList();
        _ids.Clear(); _hashes.Clear(); _vectors.Clear(); _index.Clear();
        for (var i = 0; i < newIds.Count; i++)
        {
            _ids.Add(newIds[i]); _hashes.Add(newHashes[i]); _vectors.Add(newVectors[i]);
            _index[newIds[i]] = i;
        }
        return dropped;
    }
}
