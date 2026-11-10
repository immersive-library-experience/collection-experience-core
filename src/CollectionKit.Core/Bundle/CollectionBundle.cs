using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;

namespace CollectionKit.Core;

/// <summary>
/// The collection bundle: the file-based interchange format between the three planes of the
/// framework (processing → runtime → presentation). A bundle is a directory:
///
///   bundle/
///     manifest.json          counts, source, licence, schema version, itemsHash (hash of the ordered ids)
///     items.json             CollectionItem[] — array order is the canonical item order
///     vectors.json           optional float[][] aligned with items.json (embedding per item)
///     vectors-image.bin/.json  optional image embedding per item + what it is and whose it is
///     layouts/&lt;name&gt;.json    float[][] aligned with items.json; 2 or 3 columns per row
///     neighbors.json         optional int[][] top-k similar item indices per item
///     curated.json           optional string[] of item ids, most iconic first (indices in memory)
///     media/                 images referenced by CollectionItem.MediaFile
///
/// Design rules:
///  • Everything is aligned arrays keyed by item order — compact, trivially consumable from
///    TouchDesigner (DATs), .NET and web alike. items.json is the single source of that order.
///  • Bundles are immutable artifacts produced by the processing plane. Curation edits mean
///    re-running an importer/processor, never hand-editing derived files.
///  • No live-API dependency at runtime: both PICA installations deliberately run from curated
///    bundles, so "a directory of JSON + images" is the whole runtime data contract.
/// </summary>
public sealed class CollectionBundle
{
    public BundleManifest Manifest { get; set; } = new();
    public List<CollectionItem> Items { get; set; } = new();

    /// <summary>Optional embedding per item, aligned with <see cref="Items"/>.</summary>
    public float[][]? Vectors { get; set; }

    /// <summary>
    /// Optional second vector layer: an IMAGE embedding per item (SigLIP), aligned with Items, a zero
    /// row for an item without an image. On disk vectors-image.bin (same layout as vectors.bin) plus
    /// vectors-image.json (<see cref="ImageVectorInfo"/>). <see cref="Load"/> reads only the small
    /// json and checks it against the items: the rows are hundreds of megabytes and only a search by
    /// description needs them, so they come in on request through <see cref="ReadImageVectors"/>.
    /// Set by an importer; <see cref="Save"/> writes them.
    /// </summary>
    [JsonIgnore]
    public float[][]? ImageVectors { get; set; }

    /// <summary>What the image vectors are (model, score constants) and which items they belong to;
    /// null when the bundle has no image layer.</summary>
    [JsonIgnore]
    public ImageVectorInfo? ImageVectorInfo { get; set; }

    /// <summary>
    /// Optional, with the image vectors: per item how much higher its image scores against ANY text
    /// than the collection's images do on the whole (a cosine, never below zero). Some pictures are
    /// hubs, a photo with a caption or a page of print that answers every query; a search takes this
    /// off before it scores (vectors-image-bias.bin, read on request through <see cref="ReadImageBias"/>).
    /// </summary>
    [JsonIgnore]
    public float[]? ImageBias { get; set; }

    /// <summary>Named layouts ("umap3d", "force2d", "sammon2d", …), each aligned with Items.</summary>
    public Dictionary<string, float[][]> Layouts { get; set; } = new();

    /// <summary>Optional top-k similar item indices per item, aligned with Items.</summary>
    public int[][]? Neighbors { get; set; }

    /// <summary>
    /// Optional curated item indices, most iconic first: the subset a visitor sees before any
    /// interaction (a wall shows ~300 works, not all 800k). See Processing.CuratedSelection.
    /// On disk (curated.json) these are item IDS, so the file cannot silently point at other works
    /// after a rebuild changes the order; they are translated to indices on load.
    /// </summary>
    public int[]? Curated { get; set; }

    /// <summary>Directory this bundle was loaded from (empty for in-memory bundles);
    /// media paths resolve against &lt;Directory&gt;/media.</summary>
    [JsonIgnore]
    public string Directory { get; private set; } = string.Empty;

    public string MediaDirectory => System.IO.Path.Combine(Directory, "media");

    public string ResolveMediaPath(CollectionItem item) =>
        item.MediaFile.Length == 0 ? string.Empty : System.IO.Path.Combine(MediaDirectory, item.MediaFile);

    private static readonly JsonSerializerOptions JsonOptions = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        PropertyNameCaseInsensitive = true,
        WriteIndented = true,
        DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingDefault,
    };

    public static CollectionBundle Load(string directory)
    {
        var bundle = new CollectionBundle
        {
            Manifest = ReadJson<BundleManifest>(Path.Combine(directory, "manifest.json")) ?? new BundleManifest(),
            Items = ReadJson<List<CollectionItem>>(Path.Combine(directory, "items.json"))
                    ?? throw new InvalidDataException($"items.json missing in bundle: {directory}"),
            Vectors = ReadVectorsBinary(Path.Combine(directory, "vectors.bin"))
                      ?? ReadJson<float[][]>(Path.Combine(directory, "vectors.json")),
            Neighbors = ReadJson<int[][]>(Path.Combine(directory, "neighbors.json")),
            ImageVectorInfo = File.Exists(Path.Combine(directory, ImageVectorsFile))
                ? ReadJson<ImageVectorInfo>(Path.Combine(directory, ImageVectorsInfoFile))
                  ?? throw new InvalidDataException($"{ImageVectorsFile} without {ImageVectorsInfoFile} in bundle: {directory}")
                : null,
            Directory = Path.GetFullPath(directory),
        };
        bundle.Curated = ReadCurated(Path.Combine(directory, "curated.json"), bundle.Items);

        var layoutsDir = Path.Combine(directory, "layouts");
        if (System.IO.Directory.Exists(layoutsDir))
        {
            foreach (var file in System.IO.Directory.EnumerateFiles(layoutsDir, "*.json"))
            {
                var layout = ReadJson<float[][]>(file);
                if (layout is not null)
                    bundle.Layouts[Path.GetFileNameWithoutExtension(file)] = layout;
            }
        }

        bundle.Validate();
        return bundle;
    }

    public void Save(string directory)
    {
        System.IO.Directory.CreateDirectory(directory);
        Manifest.ItemCount = Items.Count;
        Manifest.ItemsHash = ComputeItemsHash(Items);
        Manifest.SchemaVersion = BundleManifest.CurrentSchemaVersion;
        WriteJson(Path.Combine(directory, "manifest.json"), Manifest);
        WriteJson(Path.Combine(directory, "items.json"), Items);
        if (Vectors is not null)
        {
            // Binary: as JSON text the vectors are ~10× the size and gigabytes at full-collection
            // scale (843k × 768 floats). A stale vectors.json must go — Load prefers the .bin
            WriteVectorsBinary(Path.Combine(directory, "vectors.bin"), Vectors);
            File.Delete(Path.Combine(directory, "vectors.json"));
        }
        // Optional files: absent in the bundle means absent on disk — a stale curated.json from
        // an earlier import would otherwise keep hiding everything outside the old curated set
        if (Neighbors is not null) WriteJson(Path.Combine(directory, "neighbors.json"), Neighbors);
        else File.Delete(Path.Combine(directory, "neighbors.json"));
        if (Curated is not null) WriteJson(Path.Combine(directory, "curated.json"), Curated.Select(i => Items[i].Id).ToArray());
        else File.Delete(Path.Combine(directory, "curated.json"));
        // The image layer: written when the importer set it. Not set = it stays only when it is the
        // one this bundle was loaded with and still belongs to these items (Load leaves the rows on
        // disk); in every other case it is another build's and goes
        if (ImageVectors is not null)
        {
            ImageVectorInfo ??= new ImageVectorInfo();
            ImageVectorInfo.Count = ImageVectors.Length;
            ImageVectorInfo.Dim = ImageVectors.Length == 0 ? 0 : ImageVectors[0].Length;
            ImageVectorInfo.ItemsHash = Manifest.ItemsHash;
            ImageVectorInfo.MissingImages = ImageVectors.Count(row => Array.TrueForAll(row, v => v == 0f));
            WriteVectorsBinary(Path.Combine(directory, ImageVectorsFile), ImageVectors);
            WriteJson(Path.Combine(directory, ImageVectorsInfoFile), ImageVectorInfo);
            if (ImageBias is not null)
            {
                using var writer = new BinaryWriter(File.Create(Path.Combine(directory, ImageBiasFile)));
                writer.Write(ImageBias.Length);
                writer.Write(System.Runtime.InteropServices.MemoryMarshal.AsBytes(ImageBias.AsSpan()));
            }
            else File.Delete(Path.Combine(directory, ImageBiasFile));
        }
        else if (ImageVectorInfo is null || ImageVectorInfo.ItemsHash != Manifest.ItemsHash
                 || !string.Equals(Path.GetFullPath(directory), Directory, StringComparison.OrdinalIgnoreCase))
        {
            ImageVectorInfo = null;
            File.Delete(Path.Combine(directory, ImageVectorsFile));
            File.Delete(Path.Combine(directory, ImageVectorsInfoFile));
            File.Delete(Path.Combine(directory, ImageBiasFile));
        }
        if (Layouts.Count > 0)
        {
            var layoutsDir = Path.Combine(directory, "layouts");
            System.IO.Directory.CreateDirectory(layoutsDir);
            // Save owns the layouts dir: a leftover layout from a previous (smaller) import
            // fails row-count validation on the next Load, so stale files must go
            foreach (var stale in System.IO.Directory.GetFiles(layoutsDir, "*.json"))
                if (!Layouts.ContainsKey(Path.GetFileNameWithoutExtension(stale)))
                    File.Delete(stale);
            foreach (var (name, layout) in Layouts)
                WriteJson(Path.Combine(layoutsDir, name + ".json"), layout);
        }
        System.IO.Directory.CreateDirectory(Path.Combine(directory, "media"));
        Directory = Path.GetFullPath(directory);
    }

    /// <summary>The identity of an item set: SHA-256 over the ordered ids (32 hex). The manifest
    /// carries it, td/items.tsv repeats it, so a file from another build can be told apart from
    /// one that merely has the same number of rows.</summary>
    public static string ComputeItemsHash(IEnumerable<CollectionItem> items) =>
        Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(string.Join('\n', items.Select(i => i.Id)))))[..32].ToLowerInvariant();

    /// <summary>The hash of a source folder: every *.json directly in it except *.config.json (accounts,
    /// never content), plus pages/pages.json (which newspaper pages are there), sorted by path. Per file
    /// "path\nsha256\n" (forward slashes, lower-case hex), SHA-256 of that text, first 32 hex. Carriage
    /// returns are left out of every file before hashing: git's autocrlf gives the same file different
    /// line endings on different machines. Simple enough to repeat in a PowerShell script (demo.ps1
    /// -Update does), which is the point.</summary>
    public static string ComputeSourceHash(string sourceDirectory)
    {
        var files = System.IO.Directory.EnumerateFiles(sourceDirectory, "*.json", SearchOption.TopDirectoryOnly)
            .Where(f => !Path.GetFileName(f).EndsWith(".config.json", StringComparison.OrdinalIgnoreCase))
            .Select(f => Path.GetFileName(f))
            .ToList();
        if (File.Exists(Path.Combine(sourceDirectory, "pages", "pages.json")))
            files.Add("pages/pages.json");
        var text = new StringBuilder();
        foreach (var rel in files.OrderBy(f => f, StringComparer.Ordinal))
        {
            var bytes = File.ReadAllBytes(Path.Combine(sourceDirectory, rel.Replace('/', Path.DirectorySeparatorChar))).Where(b => b != (byte)'\r').ToArray();
            text.Append(rel).Append('\n').Append(Convert.ToHexString(SHA256.HashData(bytes)).ToLowerInvariant()).Append('\n');
        }
        return Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(text.ToString())))[..32].ToLowerInvariant();
    }

    /// <summary>Alignment is the core invariant of the format — fail loudly, not with off-by-one art.
    /// Counts catch a file with the wrong number of rows; the items hash catches one with the right
    /// number from a different build (the TU Delft lesson: identity before position).</summary>
    public void Validate()
    {
        if (Manifest.ItemsHash.Length > 0 && Manifest.ItemsHash != ComputeItemsHash(Items))
            throw new InvalidDataException("manifest.json itemsHash does not match the ids in items.json — the files are from different builds.");

        Check(Vectors?.Length, "vectors.json");
        Check(Neighbors?.Length, "neighbors.json");
        Check(ImageVectors?.Length, ImageVectorsFile);
        Check(ImageBias?.Length, ImageBiasFile);
        // The image layer names the items it was made for: a bundle rebuilt without it would
        // otherwise answer a search by description with other works, and nothing would count differently
        if (ImageVectorInfo is not null && ImageVectors is null)
        {
            Check(ImageVectorInfo.Count, ImageVectorsInfoFile);
            if (ImageVectorInfo.ItemsHash != ComputeItemsHash(Items))
                throw new InvalidDataException($"{ImageVectorsInfoFile} itemsHash does not match the ids in items.json — the image vectors are from another build.");
        }
        foreach (var (name, layout) in Layouts)
            Check(layout.Length, $"layouts/{name}.json");

        if (Curated is not null && Curated.Any(i => i < 0 || i >= Items.Count))
            throw new InvalidDataException("curated.json contains indices outside items.json — bundle is misaligned.");

        var duplicates = Items.GroupBy(i => i.Id).Where(g => g.Count() > 1).Select(g => g.Key).ToArray();
        if (duplicates.Length > 0)
            throw new InvalidDataException($"Duplicate item ids in bundle: {string.Join(", ", duplicates.Take(5))}");

        void Check(int? count, string what)
        {
            if (count is not null && count != Items.Count)
                throw new InvalidDataException($"{what} has {count} rows but items.json has {Items.Count} — bundle is misaligned.");
        }
    }

    public int IndexOf(string itemId) => Items.FindIndex(i => i.Id == itemId);

    public const string ImageVectorsFile = "vectors-image.bin";
    public const string ImageVectorsInfoFile = "vectors-image.json";
    public const string ImageBiasFile = "vectors-image-bias.bin";

    /// <summary>The hub correction of a loaded bundle's image layer ([int32 count][count float32]), or
    /// null when it has none. See <see cref="ImageBias"/>.</summary>
    public float[]? ReadImageBias()
    {
        var path = Path.Combine(Directory, ImageBiasFile);
        if (ImageVectorInfo is null || Directory.Length == 0 || !File.Exists(path))
            return null;
        using var stream = File.OpenRead(path);
        Span<byte> header = stackalloc byte[4];
        stream.ReadExactly(header);
        var count = BitConverter.ToInt32(header);
        if (count != Items.Count)
            throw new InvalidDataException($"{ImageBiasFile} has {count} rows but items.json has {Items.Count} — bundle is misaligned.");
        var bias = new float[count];
        stream.ReadExactly(System.Runtime.InteropServices.MemoryMarshal.AsBytes(bias.AsSpan()));
        return bias;
    }

    /// <summary>The image vectors of a loaded bundle as one flat array (row i at i × dim), or null
    /// when the bundle has none. Read on request: see <see cref="ImageVectors"/>.</summary>
    public float[]? ReadImageVectors(out int dim)
    {
        dim = 0;
        var path = Path.Combine(Directory, ImageVectorsFile);
        if (ImageVectorInfo is null || Directory.Length == 0 || !File.Exists(path))
            return null;
        using var stream = File.OpenRead(path);
        Span<byte> header = stackalloc byte[8];
        stream.ReadExactly(header);
        var count = BitConverter.ToInt32(header[..4]);
        dim = BitConverter.ToInt32(header[4..]);
        if (count != Items.Count || dim != ImageVectorInfo.Dim)
            throw new InvalidDataException($"{ImageVectorsFile} is {count} × {dim} but {ImageVectorsInfoFile} says {ImageVectorInfo.Count} × {ImageVectorInfo.Dim} for {Items.Count} items.");
        var flat = new float[(long)count * dim];
        stream.ReadExactly(System.Runtime.InteropServices.MemoryMarshal.AsBytes(flat.AsSpan()));
        return flat;
    }

    private static T? ReadJson<T>(string path) where T : class =>
        File.Exists(path) ? JsonSerializer.Deserialize<T>(File.ReadAllText(path), JsonOptions) : null;

    // curated.json: ids (schema 1.1) translated to indices; a schema 1.0 file of indices still loads
    private static int[]? ReadCurated(string path, List<CollectionItem> items)
    {
        if (!File.Exists(path))
            return null;
        using var doc = JsonDocument.Parse(File.ReadAllText(path));
        if (doc.RootElement.ValueKind != JsonValueKind.Array)
            throw new InvalidDataException("curated.json must be an array of item ids.");
        var elements = doc.RootElement.EnumerateArray().ToArray();
        if (elements.Length == 0)
            return [];
        if (elements[0].ValueKind == JsonValueKind.Number)
            return elements.Select(e => e.GetInt32()).ToArray();
        var index = new Dictionary<string, int>(items.Count);
        for (var i = 0; i < items.Count; i++)
            index[items[i].Id] = i;
        var unknown = new List<string>();
        var curated = new List<int>(elements.Length);
        foreach (var e in elements)
        {
            var id = e.GetString() ?? "";
            if (index.TryGetValue(id, out var i)) curated.Add(i);
            else unknown.Add(id);
        }
        if (unknown.Count > 0)
            throw new InvalidDataException($"curated.json names {unknown.Count} ids that are not in items.json: {string.Join(", ", unknown.Take(5))}");
        return curated.ToArray();
    }

    // vectors.bin: [int32 count][int32 dim][count × dim little-endian float32]
    private static float[][]? ReadVectorsBinary(string path)
    {
        if (!File.Exists(path))
            return null;
        using var reader = new BinaryReader(File.OpenRead(path));
        var count = reader.ReadInt32();
        var dim = reader.ReadInt32();
        var vectors = new float[count][];
        var rowBytes = dim * sizeof(float);
        for (var i = 0; i < count; i++)
        {
            var row = new float[dim];
            Buffer.BlockCopy(reader.ReadBytes(rowBytes), 0, row, 0, rowBytes);
            vectors[i] = row;
        }
        return vectors;
    }

    private static void WriteVectorsBinary(string path, float[][] vectors)
    {
        using var writer = new BinaryWriter(File.Create(path));
        var dim = vectors.Length == 0 ? 0 : vectors[0].Length;
        writer.Write(vectors.Length);
        writer.Write(dim);
        var rowBytes = new byte[dim * sizeof(float)];
        foreach (var row in vectors)
        {
            Buffer.BlockCopy(row, 0, rowBytes, 0, rowBytes.Length);
            writer.Write(rowBytes);
        }
    }

    private static void WriteJson<T>(string path, T value) =>
        File.WriteAllText(path, JsonSerializer.Serialize(value, JsonOptions));
}

/// <summary>vectors-image.json: what the image vectors are and which items they belong to. The score
/// of a text against an image is <c>sigmoid(LogitScale × cosine + LogitBias)</c>: SigLIP's probability
/// that the two belong together (the bare cosine is not calibrated). The text must come from the text
/// tower of exactly this <see cref="Model"/>, padded to <see cref="TextMaxLength"/> tokens.</summary>
public sealed class ImageVectorInfo
{
    public string Model { get; set; } = string.Empty;
    public int Dim { get; set; }
    public int Count { get; set; }
    public float LogitScale { get; set; }
    public float LogitBias { get; set; }
    public int TextMaxLength { get; set; }

    /// <summary>The <see cref="BundleManifest.ItemsHash"/> of the items the rows were lined up with.</summary>
    public string ItemsHash { get; set; } = string.Empty;

    /// <summary>Items without an image vector (a zero row).</summary>
    public int MissingImages { get; set; }
}

public sealed class BundleManifest
{
    /// <summary>1.1 (September 2026): itemsHash in the manifest, curated.json on ids, td/items.tsv
    /// with a bundle column. 1.0 bundles still load (no hash to check, curated as indices).</summary>
    public const string CurrentSchemaVersion = "1.1";

    /// <summary>Bump on breaking format changes; readers should refuse newer major versions.</summary>
    public string SchemaVersion { get; set; } = CurrentSchemaVersion;

    public string Name { get; set; } = string.Empty;
    public string Description { get; set; } = string.Empty;

    /// <summary>Where the data came from (importer name + source), for provenance.</summary>
    public string Source { get; set; } = string.Empty;

    /// <summary>Licence of the DATA in this bundle (not of the software). E.g. "CC BY 4.0",
    /// "demo data — not for publication". Renderers may display this.</summary>
    public string DataLicense { get; set; } = string.Empty;

    public int ItemCount { get; set; }

    /// <summary>SHA-256 (32 hex) over the ordered item ids; set by Save, checked by Validate.</summary>
    public string ItemsHash { get; set; } = string.Empty;

    /// <summary>Hash of the curated source files the bundle was built from (see
    /// <see cref="CollectionBundle.ComputeSourceHash"/>); empty when the importer did not say. A
    /// deployment script recomputes it over its own source folder: a different value means the
    /// bundle is older (or newer) than the source it sits next to.</summary>
    public string SourceHash { get; set; } = string.Empty;

    public DateTime Created { get; set; } = DateTime.UtcNow;
}
