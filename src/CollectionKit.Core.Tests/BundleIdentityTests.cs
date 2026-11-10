using System.Globalization;
using System.Text.Json;
using CollectionKit.Core;
using Xunit;

namespace CollectionKit.Core.Tests;

public sealed class BundleIdentityTests : IDisposable
{
    private readonly string _dir = Path.Combine(Path.GetTempPath(), "ck-bundle-" + Guid.NewGuid().ToString("N"));

    public BundleIdentityTests() => Directory.CreateDirectory(_dir);
    public void Dispose() => Directory.Delete(_dir, recursive: true);

    private static CollectionBundle Sample()
    {
        var bundle = new CollectionBundle
        {
            Manifest = new BundleManifest { Name = "test" },
            Items =
            [
                new CollectionItem { Id = "album:mb:aaa", Title = "A", Kind = "album", Date = new DateOnly(1959, 1, 1) },
                new CollectionItem { Id = "album:mw:BBB1", Title = "B", Kind = "album", Date = new DateOnly(1965, 1, 1) },
                new CollectionItem { Id = "krant:kb:X:1:mpeg21:a0001", Title = "C", Kind = "news" },
            ],
            Curated = [2, 0],
        };
        bundle.Layouts["swarm"] = [[0.5f, -1.25f], [2f, 3f], [-4.125f, 0f]];
        return bundle;
    }

    [Fact]
    public void Items_hash_depends_on_ids_and_order()
    {
        var a = Sample();
        var b = Sample();
        Assert.Equal(CollectionBundle.ComputeItemsHash(a.Items), CollectionBundle.ComputeItemsHash(b.Items));
        b.Items.Reverse();
        Assert.NotEqual(CollectionBundle.ComputeItemsHash(a.Items), CollectionBundle.ComputeItemsHash(b.Items));
        Assert.Equal(32, CollectionBundle.ComputeItemsHash(a.Items).Length);
    }

    [Fact]
    public void Source_hash_follows_the_curated_json_and_ignores_accounts()
    {
        var source = Path.Combine(_dir, "source");
        Directory.CreateDirectory(Path.Combine(source, "pages"));
        File.WriteAllText(Path.Combine(source, "albums.json"), "[1]");
        File.WriteAllText(Path.Combine(source, "news.json"), "[2]");
        File.WriteAllText(Path.Combine(source, "muziekweb.config.json"), "{\"user\":\"x\"}");
        var a = CollectionBundle.ComputeSourceHash(source);
        Assert.Equal(32, a.Length);
        Assert.Equal(a, CollectionBundle.ComputeSourceHash(source));                       // deterministic

        File.WriteAllText(Path.Combine(source, "muziekweb.config.json"), "{\"user\":\"y\"}");
        Assert.Equal(a, CollectionBundle.ComputeSourceHash(source));                       // an account is not content

        File.WriteAllText(Path.Combine(source, "pages", "pages.json"), "[]");
        var b = CollectionBundle.ComputeSourceHash(source);
        Assert.NotEqual(a, b);                                                             // the page index counts

        File.WriteAllText(Path.Combine(source, "news.json"), "[3]");
        Assert.NotEqual(b, CollectionBundle.ComputeSourceHash(source));                    // and so does an edit

        var c = CollectionBundle.ComputeSourceHash(source);
        File.WriteAllText(Path.Combine(source, "albums.json"), "[\r\n1\r\n]");
        File.WriteAllText(Path.Combine(source, "albums.json"), "[\n1\n]");
        var lf = CollectionBundle.ComputeSourceHash(source);
        File.WriteAllText(Path.Combine(source, "albums.json"), "[\r\n1\r\n]");
        Assert.Equal(lf, CollectionBundle.ComputeSourceHash(source));                      // git autocrlf must not matter
        Assert.NotEqual(c, lf);
        File.WriteAllText(Path.Combine(source, "albums.json"), "[1]");

        // the value a script gets when it repeats the recipe by hand (path, newline, sha256 hex, newline)
        var text = "albums.json\n" + Sha("[1]") + "\nnews.json\n" + Sha("[3]") + "\npages/pages.json\n" + Sha("[]") + "\n";
        var expected = Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(System.Text.Encoding.UTF8.GetBytes(text)))[..32].ToLowerInvariant();
        Assert.Equal(expected, CollectionBundle.ComputeSourceHash(source));

        var bundle = Sample();
        bundle.Manifest.SourceHash = expected;
        bundle.Save(_dir);
        Assert.Equal(expected, CollectionBundle.Load(_dir).Manifest.SourceHash);

        static string Sha(string s) => Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(System.Text.Encoding.UTF8.GetBytes(s))).ToLowerInvariant();
    }

    [Fact]
    public void Save_writes_hash_and_curated_ids_and_load_restores_indices()
    {
        Sample().Save(_dir);

        var manifest = JsonDocument.Parse(File.ReadAllText(Path.Combine(_dir, "manifest.json"))).RootElement;
        Assert.Equal("1.1", manifest.GetProperty("schemaVersion").GetString());
        Assert.Equal(CollectionBundle.ComputeItemsHash(Sample().Items), manifest.GetProperty("itemsHash").GetString());

        var curated = JsonSerializer.Deserialize<string[]>(File.ReadAllText(Path.Combine(_dir, "curated.json")))!;
        Assert.Equal(["krant:kb:X:1:mpeg21:a0001", "album:mb:aaa"], curated);

        var loaded = CollectionBundle.Load(_dir);
        Assert.Equal([2, 0], loaded.Curated);
    }

    [Fact]
    public void Items_from_another_build_are_refused_even_with_the_same_count()
    {
        Sample().Save(_dir);
        var other = Sample();
        other.Items[1] = new CollectionItem { Id = "album:mb:zzz", Title = "Z", Kind = "album" };   // same count, other id
        File.WriteAllText(Path.Combine(_dir, "items.json"), JsonSerializer.Serialize(other.Items, new JsonSerializerOptions { PropertyNamingPolicy = JsonNamingPolicy.CamelCase }));
        var ex = Assert.Throws<InvalidDataException>(() => CollectionBundle.Load(_dir));
        Assert.Contains("itemsHash", ex.Message);
    }

    [Fact]
    public void Curated_id_that_left_the_bundle_is_named()
    {
        Sample().Save(_dir);
        File.WriteAllText(Path.Combine(_dir, "curated.json"), "[\"album:mb:aaa\", \"album:mb:gone\"]");
        var ex = Assert.Throws<InvalidDataException>(() => CollectionBundle.Load(_dir));
        Assert.Contains("album:mb:gone", ex.Message);
    }

    [Fact]
    public void Schema_1_0_bundle_with_curated_indices_and_no_hash_still_loads()
    {
        Sample().Save(_dir);
        File.WriteAllText(Path.Combine(_dir, "curated.json"), "[1, 2]");
        var manifest = File.ReadAllText(Path.Combine(_dir, "manifest.json"));
        manifest = manifest.Replace("\"schemaVersion\": \"1.1\"", "\"schemaVersion\": \"1.0\"");
        manifest = System.Text.RegularExpressions.Regex.Replace(manifest, "\"itemsHash\": \"[0-9a-f]+\",?\\s*", "");
        File.WriteAllText(Path.Combine(_dir, "manifest.json"), manifest);

        var loaded = CollectionBundle.Load(_dir);
        Assert.Equal([1, 2], loaded.Curated);
        Assert.Equal("1.0", loaded.Manifest.SchemaVersion);
    }

    [Fact]
    public void Tsv_carries_the_bundle_hash_and_uses_a_decimal_point_in_any_culture()
    {
        var culture = CultureInfo.CurrentCulture;
        CultureInfo.CurrentCulture = new CultureInfo("nl-NL");
        try
        {
            var bundle = Sample();
            bundle.Save(_dir);
            var path = TdExport.WriteTsv(bundle, _dir);
            var lines = File.ReadAllLines(path);
            var header = lines[0].Split('\t');
            Assert.Equal("index", header[0]);
            Assert.Equal("id", header[1]);
            Assert.Equal("bundle", header[^1]);
            Assert.Equal(4, lines.Length);

            var row = lines[1].Split('\t');
            Assert.Equal("album:mb:aaa", row[1]);
            Assert.Equal("0.500", row[Array.IndexOf(header, "swarm_x")]);
            Assert.Equal("-1.250", row[Array.IndexOf(header, "swarm_y")]);
            Assert.Equal(CollectionBundle.ComputeItemsHash(bundle.Items), row[^1]);
            Assert.DoesNotContain(",", lines[3]);
        }
        finally
        {
            CultureInfo.CurrentCulture = culture;
        }
    }
}
