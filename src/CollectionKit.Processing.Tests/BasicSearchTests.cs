using CollectionKit.Core;
using CollectionKit.Processing;
using Xunit;

namespace CollectionKit.Processing.Tests;

public sealed class BasicSearchTests
{
    private const string Axis = "120|950:5|1500:14";

    // Three works of a wall whose axis runs in pieces: the Tijdbeeld importer writes that axis on every item
    private static BasicSearchProvider Indexed()
    {
        var bundle = new CollectionBundle { Manifest = new BundleManifest { Name = "test" } };
        bundle.Items.Add(new CollectionItem { Id = "lof", Title = "Lof der Zotheid", Creator = "Erasmus", Kind = "book" });
        bundle.Items.Add(new CollectionItem { Id = "kroniek", Title = "Kroniek van 1500", Kind = "book" });
        bundle.Items.Add(new CollectionItem { Id = "kaart", Title = "Kaart van Holland", Kind = "artwork" });
        bundle.Items[0].Fields["jaar"] = "1511";
        bundle.Items[2].Fields["bijschrift"] = "gedrukt in 1500";
        foreach (var item in bundle.Items)
            item.Fields["tijdas"] = Axis;
        var provider = new BasicSearchProvider();
        provider.Index(bundle);
        return provider;
    }

    [Fact]
    public void A_year_finds_the_works_that_name_it_and_not_every_work_through_the_time_axis()
    {
        var hits = Indexed().Search("1500");
        Assert.Equal([1, 2], hits.Select(h => h.ItemIndex).Order());      // the title and the caption, not the Lof
        Assert.DoesNotContain(hits, h => h.MatchedField == "tijdas");
    }

    [Fact]
    public void What_only_the_time_axis_says_finds_nothing()
    {
        var provider = Indexed();
        foreach (var query in new[] { Axis, "950", "120", ":14", "|" })
            Assert.Empty(provider.Search(query));
    }

    [Fact]
    public void The_other_fields_are_searched_as_before()
    {
        var provider = Indexed();
        Assert.Equal([0], provider.Search("1511").Select(h => h.ItemIndex)); // field "jaar"
        Assert.Equal("jaar", provider.Search("1511")[0].MatchedField);
        Assert.Equal([0], provider.Search("erasmus").Select(h => h.ItemIndex));
        Assert.True(RendererHints.IsRendererOnly("tijdas"));
        Assert.True(RendererHints.IsRendererOnly("toon"));        // a model's reading of a piece, never a fact in a panel
        Assert.True(RendererHints.IsRendererOnly("agenda_data"));
        Assert.False(RendererHints.IsRendererOnly("jaar"));
    }
}
