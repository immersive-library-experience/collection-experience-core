using CollectionKit.Core;
using Xunit;

namespace CollectionKit.Core.Tests;

/// <summary>The image layer of a bundle (vectors-image.bin + .json) and the combined search provider.</summary>
public sealed class ImageLayerTests : IDisposable
{
    private readonly string _dir = Path.Combine(Path.GetTempPath(), "ck-image-" + Guid.NewGuid().ToString("N"));

    public ImageLayerTests() => Directory.CreateDirectory(_dir);
    public void Dispose() => Directory.Delete(_dir, recursive: true);

    private static CollectionBundle Sample(params string[] ids)
    {
        var bundle = new CollectionBundle { Manifest = new BundleManifest { Name = "test" } };
        foreach (var id in ids.Length > 0 ? ids : ["SK-A-1", "SK-A-2", "SK-A-3"])
            bundle.Items.Add(new CollectionItem { Id = id, Title = id, Kind = "artwork" });
        return bundle;
    }

    private static CollectionBundle WithImages(CollectionBundle bundle)
    {
        bundle.ImageVectors = bundle.Items.Select((_, i) => i == 1 ? new float[4] : new[] { 1f, 0f, i, 0.5f }).ToArray();
        bundle.ImageVectorInfo = new ImageVectorInfo { Model = "test/model", LogitScale = 100f, LogitBias = -15f, TextMaxLength = 64 };
        return bundle;
    }

    [Fact]
    public void Image_vectors_are_written_named_and_read_back_on_request()
    {
        WithImages(Sample()).Save(_dir);

        var loaded = CollectionBundle.Load(_dir);
        Assert.Null(loaded.ImageVectors);                                   // not read at load: they are large
        Assert.NotNull(loaded.ImageVectorInfo);
        Assert.Equal("test/model", loaded.ImageVectorInfo!.Model);
        Assert.Equal(3, loaded.ImageVectorInfo.Count);
        Assert.Equal(4, loaded.ImageVectorInfo.Dim);
        Assert.Equal(1, loaded.ImageVectorInfo.MissingImages);              // the zero row
        Assert.Equal(loaded.Manifest.ItemsHash, loaded.ImageVectorInfo.ItemsHash);

        var flat = loaded.ReadImageVectors(out var dim);
        Assert.Equal(4, dim);
        Assert.Equal([1f, 0f, 0f, 0.5f, 0f, 0f, 0f, 0f, 1f, 0f, 2f, 0.5f], flat!);
    }

    [Fact]
    public void The_hub_correction_travels_with_the_image_layer()
    {
        var bundle = WithImages(Sample());
        bundle.ImageBias = [0f, 0f, 0.0625f];
        bundle.Save(_dir);

        var loaded = CollectionBundle.Load(_dir);
        Assert.Null(loaded.ImageBias);                                      // read on request, like the rows
        Assert.Equal([0f, 0f, 0.0625f], loaded.ReadImageBias()!);

        loaded.Save(_dir);                                                  // same items, same place: it stays
        Assert.NotNull(CollectionBundle.Load(_dir).ReadImageBias());

        WithImages(Sample()).Save(_dir);                                    // a bake without a correction
        Assert.False(File.Exists(Path.Combine(_dir, CollectionBundle.ImageBiasFile)));
        Assert.Null(CollectionBundle.Load(_dir).ReadImageBias());
    }

    [Fact]
    public void Image_vectors_of_another_build_are_refused()
    {
        WithImages(Sample()).Save(_dir);
        // the same number of items, other works: nothing counts differently
        var other = Sample("SK-A-1", "SK-A-9", "SK-A-3");
        File.WriteAllText(Path.Combine(_dir, "items.json"), System.Text.Json.JsonSerializer.Serialize(other.Items,
            new System.Text.Json.JsonSerializerOptions { PropertyNamingPolicy = System.Text.Json.JsonNamingPolicy.CamelCase }));
        var manifestPath = Path.Combine(_dir, "manifest.json");
        File.WriteAllText(manifestPath, File.ReadAllText(manifestPath)
            .Replace(CollectionBundle.ComputeItemsHash(Sample().Items), CollectionBundle.ComputeItemsHash(other.Items)));

        var ex = Assert.Throws<InvalidDataException>(() => CollectionBundle.Load(_dir));
        Assert.Contains("vectors-image.json", ex.Message);
    }

    [Fact]
    public void A_save_keeps_the_layer_it_was_loaded_with_and_drops_one_that_is_not_its_own()
    {
        WithImages(Sample()).Save(_dir);

        var loaded = CollectionBundle.Load(_dir);
        loaded.Save(_dir);                                                  // same items, same place: it stays
        Assert.True(File.Exists(Path.Combine(_dir, CollectionBundle.ImageVectorsFile)));
        Assert.NotNull(CollectionBundle.Load(_dir).ReadImageVectors(out _));

        Sample("SK-A-1", "SK-A-2").Save(_dir);                              // a rebuild without an image layer
        Assert.False(File.Exists(Path.Combine(_dir, CollectionBundle.ImageVectorsFile)));
        Assert.False(File.Exists(Path.Combine(_dir, CollectionBundle.ImageVectorsInfoFile)));
        Assert.Null(CollectionBundle.Load(_dir).ImageVectorInfo);
    }

    private sealed class Fixed(string name, params int[] items) : ISearchProvider
    {
        public string Name => name;
        public void Index(CollectionBundle bundle) { }
        public IReadOnlyList<SearchHit> Search(string query, int maxResults = 20) =>
            items.Take(maxResults).Select((item, rank) => new SearchHit(item, 1f - rank * 0.1f, name)).ToArray();
    }

    [Fact]
    public void Combined_search_deals_the_hits_in_turn_and_names_an_item_once()
    {
        var registry = new ProviderRegistry();
        registry.Register<ISearchProvider>(new Fixed("text", 5, 6, 7));
        registry.Register<ISearchProvider>(new Fixed("image", 9, 5, 8, 4));

        var combined = registry.GetSearch("text + image");
        Assert.Equal("text+image", combined.Name);
        Assert.Equal([5, 9, 6, 7, 8, 4], combined.Search("x").Select(h => h.ItemIndex));
        Assert.Equal(["text", "image", "text", "text", "image", "image"], combined.Search("x").Select(h => h.MatchedField));
        Assert.Equal([5, 9, 6], combined.Search("x", 3).Select(h => h.ItemIndex));

        Assert.Same(registry.Get<ISearchProvider>("text"), registry.GetSearch("text"));   // one name: the provider itself
    }
}
