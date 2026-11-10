using CollectionKit.Core;
using CollectionKit.Processing;
using Xunit;

namespace CollectionKit.Processing.Tests;

public sealed class SiglipSearchTests
{
    private const string Model = "test/siglip";

    // Four works on four axes; the third has no image (a zero row)
    private static CollectionBundle Bundle()
    {
        var bundle = new CollectionBundle { Manifest = new BundleManifest { Name = "test" } };
        foreach (var id in new[] { "schip", "stilleven", "zonder-beeld", "portret" })
            bundle.Items.Add(new CollectionItem { Id = id, Title = id, Kind = "artwork" });
        bundle.ImageVectors = [[1f, 0f, 0f, 0f], [0f, 1f, 0f, 0f], [0f, 0f, 0f, 0f], [0.6f, 0f, 0f, 0.8f]];
        // SigLIP's own constants: a cosine of 0.145 is the break-even point
        bundle.ImageVectorInfo = new ImageVectorInfo { Model = Model, Dim = 4, Count = 4, LogitScale = 109.875f, LogitBias = -15.93f };
        return bundle;
    }

    private static SiglipSearchProvider Provider(float[] textVector, string model = Model)
    {
        var provider = new SiglipSearchProvider(_ => (model, textVector));
        provider.Index(Bundle());
        return provider;
    }

    [Fact]
    public void A_description_finds_the_works_that_show_it_best_first()
    {
        var hits = Provider([1f, 0f, 0f, 0f]).Search("een schip op zee");
        Assert.Equal([0, 3], hits.Select(h => h.ItemIndex));               // the ship, then the work that is 0.6 ship
        Assert.True(hits[0].Score > 0.99f && hits[1].Score > 0.99f);
        Assert.All(hits, h => Assert.Equal("beeld", h.MatchedField));
    }

    [Fact]
    public void Something_that_is_not_there_gives_nothing_and_neither_does_a_work_without_an_image()
    {
        Assert.Empty(Provider([0f, 0f, 1f, 0f]).Search("een hond"));       // only the zero row lies on that axis
        Assert.DoesNotContain(Provider([0f, 1f, 0f, 0f]).Search("bloemen"), h => h.ItemIndex == 2);
    }

    [Fact]
    public void A_profile_sets_the_threshold_and_a_profile_without_one_gets_the_default_back()
    {
        // a text at cosine 0.14 from the ship: probability 0.37, a hit at the default 0.2 but not at 0.5
        float[] near = [0.14f, 0f, 0.99f, 0f];
        var registry = new ProviderRegistry();
        registry.Register<ISearchProvider>(new SiglipSearchProvider(_ => (Model, near)));

        var strict = registry.GetSearch("siglip", new Dictionary<string, string> { ["siglipMinScore"] = "0.5" });
        strict.Index(Bundle());
        Assert.Empty(strict.Search("een schip"));

        var plain = registry.GetSearch("siglip");                           // the same instance, another profile
        plain.Index(Bundle());
        Assert.Equal([0], plain.Search("een schip").Select(h => h.ItemIndex));

        var loose = registry.GetSearch("siglip", new Dictionary<string, string> { ["siglipMinScore"] = "0.0001" });
        loose.Index(Bundle());
        Assert.Equal([0, 3], loose.Search("een schip").Select(h => h.ItemIndex));   // 0.6 x 0.14: probability 0.001

        registry.GetSearch("siglip", new Dictionary<string, string> { ["siglipMinScore"] = "veel" });
        Assert.Equal(SiglipSearchProvider.DefaultMinScore, ((SiglipSearchProvider)registry.Get<ISearchProvider>("siglip")).MinScore);
    }

    [Fact]
    public void A_margin_lets_in_what_lies_right_behind_the_best_item_and_nothing_when_nothing_passes()
    {
        float[] text = [0.16f, 0f, 0.9798f, 0.04f];                       // cosines: ship 0.16 (probability 0.84), portrait 0.128 (0.13)
        var provider = Provider(text);
        Assert.Equal([0], provider.Search("een schip").Select(h => h.ItemIndex));          // 0.13 is under the threshold

        provider.Configure(new Dictionary<string, string> { ["siglipMargin"] = "0.04" });
        Assert.Equal([0, 3], provider.Search("een schip").Select(h => h.ItemIndex));       // within 0.04 of the best
        Assert.True(provider.Search("een schip")[1].Score < 0.2f);                         // and it says what it scored

        provider.Configure(new Dictionary<string, string> { ["siglipMargin"] = "0.01" });
        Assert.Equal([0], provider.Search("een schip").Select(h => h.ItemIndex));          // too far behind

        // nothing passes the threshold: the margin lets nothing in, not even what is right behind the best
        var absent = Provider([0.10f, 0f, 0.99f, 0.08f]);                  // ship 0.10 (0.007), portrait 0.124 (0.09)
        absent.Configure(new Dictionary<string, string> { ["siglipMargin"] = "0.04" });
        Assert.Empty(absent.Search("een astronaut"));
    }

    [Fact]
    public void The_hub_correction_takes_off_what_an_image_scores_against_anything()
    {
        // the portrait is a hub: it scores 0.2 against the neutral texts, the others 0
        var bundle = Bundle();
        float[][] neutral = [[0f, 0f, 0f, 0.25f], [0f, 0f, 0f, 0.25f], [0f, 0f, 0f, 0.25f]];
        bundle.ImageBias = ImageLayer.HubBias(bundle.ImageVectors!, [true, true, false, true], neutral);
        Assert.Equal([0f, 0f, 0f, 0.2f], bundle.ImageBias);

        float[] text = [0.2f, 0f, 0f, 0.2f];                               // ship 0.20, portrait 0.28: the hub wins
        var provider = new SiglipSearchProvider(_ => (Model, text));
        provider.Index(bundle);
        Assert.Equal([3, 0], provider.Search("een schip").Select(h => h.ItemIndex));

        provider.Configure(new Dictionary<string, string> { ["siglipHubCorrection"] = "true" });
        Assert.Equal([0], provider.Search("een schip").Select(h => h.ItemIndex));          // portrait at 0.08: gone

        var without = new SiglipSearchProvider(_ => (Model, text));        // asked for, but the bundle has none
        without.Configure(new Dictionary<string, string> { ["siglipHubCorrection"] = "true" });
        without.Index(Bundle());
        Assert.Equal([3, 0], without.Search("een schip").Select(h => h.ItemIndex));
    }

    [Fact]
    public void Text_vectors_of_another_model_are_refused()
    {
        Assert.Empty(Provider([1f, 0f, 0f, 0f], model: "test/another-variant").Search("een schip op zee"));
        Assert.Empty(Provider([1f, 0f, 0f]).Search("een schip op zee"));   // another dimension
    }

    [Fact]
    public void No_text_server_or_no_image_layer_means_no_hits_not_an_error()
    {
        var down = new SiglipSearchProvider(_ => throw new InvalidOperationException("connection refused"));
        down.Index(Bundle());
        Assert.Empty(down.Search("een schip op zee"));

        var plain = new CollectionBundle();
        plain.Items.Add(new CollectionItem { Id = "a", Title = "a" });
        var provider = new SiglipSearchProvider(_ => (Model, [1f, 0f, 0f, 0f]));
        provider.Index(plain);
        Assert.Empty(provider.Search("een schip op zee"));
        Assert.Empty(Provider([1f, 0f, 0f, 0f]).Search("ee"));              // too short to be a description
    }
}
