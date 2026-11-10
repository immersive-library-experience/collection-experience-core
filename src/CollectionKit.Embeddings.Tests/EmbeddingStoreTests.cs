using CollectionKit.Embeddings;
using Xunit;

namespace CollectionKit.Embeddings.Tests;

public sealed class EmbeddingStoreTests : IDisposable
{
    private readonly string _dir = Path.Combine(Path.GetTempPath(), "ck-e5-" + Guid.NewGuid().ToString("N"));
    private string Base => Path.Combine(_dir, "embeddings-e5");

    public EmbeddingStoreTests() => Directory.CreateDirectory(_dir);
    public void Dispose() => Directory.Delete(_dir, recursive: true);

    private static float[] V(float x) => [x, x + 1, x + 2];

    [Fact]
    public void Hash_is_stable_and_text_sensitive()
    {
        Assert.Equal(EmbeddingStore.HashOf("Kind of Blue. Miles Davis"), EmbeddingStore.HashOf("Kind of Blue. Miles Davis"));
        Assert.NotEqual(EmbeddingStore.HashOf("Kind of Blue"), EmbeddingStore.HashOf("Kind of Blue."));
        Assert.Equal(32, EmbeddingStore.HashOf("x").Length);
    }

    [Fact]
    public void Changed_text_misses_and_the_new_vector_supersedes()
    {
        var store = EmbeddingStore.Open(Base);
        var h1 = EmbeddingStore.HashOf("first text");
        store.Put("album:mb:a", h1, V(1));
        Assert.True(store.TryGet("album:mb:a", h1, out var v));
        Assert.Equal(V(1), v);

        var h2 = EmbeddingStore.HashOf("changed text");
        Assert.False(store.TryGet("album:mb:a", h2, out _));
        store.Put("album:mb:a", h2, V(2));
        Assert.True(store.TryGet("album:mb:a", h2, out v));
        Assert.Equal(V(2), v);
        Assert.False(store.TryGet("album:mb:a", h1, out _));      // the old text no longer resolves
        Assert.Equal(2, store.Count);                              // both rows are in the files
        Assert.Equal(1, store.Distinct);

        var reopened = EmbeddingStore.Open(Base);                  // the later row wins after a reload too
        Assert.Equal(V(2), reopened.Get("album:mb:a"));
        Assert.True(reopened.TryGet("album:mb:a", h2, out _));
    }

    [Fact]
    public void Put_with_the_same_hash_is_a_no_op()
    {
        var store = EmbeddingStore.Open(Base);
        var h = EmbeddingStore.HashOf("t");
        store.Put("a", h, V(1));
        store.Put("a", h, V(9));
        Assert.Equal(1, store.Count);
        Assert.Equal(V(1), store.Get("a"));
    }

    [Fact]
    public void Legacy_rows_without_hash_are_trusted_once_and_adopt_the_hash()
    {
        var store = EmbeddingStore.Open(Base);
        store.Append("album:1", V(1));                             // the pre-hash format
        Assert.Equal("album:1", File.ReadAllLines(Base + ".ids").Single());

        var reopened = EmbeddingStore.Open(Base);
        var h = EmbeddingStore.HashOf("whatever the text is now");
        Assert.True(reopened.TryGet("album:1", h, out var v));
        Assert.Equal(V(1), v);
        Assert.False(reopened.TryGet("album:1", EmbeddingStore.HashOf("other"), out _));   // adopted: now checked

        reopened.Compact(["album:1"]);                             // compact writes the adopted hash out
        Assert.Equal($"album:1\t{h}", File.ReadAllLines(Base + ".ids").Single());
    }

    [Fact]
    public void Compact_keeps_one_row_per_kept_id_and_drops_the_rest()
    {
        var store = EmbeddingStore.Open(Base);
        var ha = EmbeddingStore.HashOf("a"); var ha2 = EmbeddingStore.HashOf("a2");
        var hb = EmbeddingStore.HashOf("b"); var hc = EmbeddingStore.HashOf("c");
        store.Put("a", ha, V(1));
        store.Put("b", hb, V(2));
        store.Put("a", ha2, V(3));                                 // supersedes
        store.Put("c", hc, V(4));                                  // will leave the set
        Assert.Equal(4, store.Count);

        var dropped = store.Compact(["a", "b"]);
        Assert.Equal(2, dropped);
        Assert.Equal(2, store.Count);
        Assert.Equal(V(3), store.Get("a"));
        Assert.Equal(V(2), store.Get("b"));
        Assert.False(store.Contains("c"));
        Assert.Equal(0, store.Compact(["a", "b"]));               // idempotent

        var reopened = EmbeddingStore.Open(Base);
        Assert.Equal(2, reopened.Count);
        Assert.True(reopened.TryGet("a", ha2, out var v)); Assert.Equal(V(3), v);
        Assert.True(reopened.TryGet("b", hb, out v)); Assert.Equal(V(2), v);
        Assert.Equal(2 * 3 * sizeof(float), new FileInfo(Base + ".bin").Length);
        Assert.False(File.Exists(Base + ".ids.tmp"));
        Assert.False(File.Exists(Base + ".bin.tmp"));
    }

    [Fact]
    public void Ids_with_tabs_are_refused()
    {
        var store = EmbeddingStore.Open(Base);
        Assert.Throws<ArgumentException>(() => store.Put("a\tb", EmbeddingStore.HashOf("t"), V(1)));
    }

    [Fact]
    public void Corrupt_bin_length_is_reported_not_guessed()
    {
        var store = EmbeddingStore.Open(Base);
        store.Put("a", EmbeddingStore.HashOf("t"), V(1));
        File.WriteAllBytes(Base + ".bin", new byte[5]);
        Assert.Throws<InvalidDataException>(() => EmbeddingStore.Open(Base));
    }
}
