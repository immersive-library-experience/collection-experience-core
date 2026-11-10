using CollectionKit.Core;

namespace CollectionKit.Processing;

/// <summary>
/// The image layer of a bundle: what an item LOOKS like, next to what its text says. An importer has a
/// store of image vectors keyed by item id (source/embeddings-siglip.*, filled by
/// tools/siglip_image_vectors.py) and hands a lookup to <see cref="AddAsync"/>, which lines the rows
/// up with the items: <see cref="CollectionBundle.ImageVectors"/> for the search by description, and
/// on request a layout where items lie next to items that look alike. An item without a vector (no
/// image, or added since the last run of the script) gets a zero row and, in the layout, the place of
/// its nearest text neighbour that has one. See docs/bundle-format.md, "The image layer".
/// </summary>
public static class ImageLayer
{
    /// <summary>Sets the image vectors (and the layout, when <paramref name="layoutName"/> is given)
    /// on the bundle, or clears both when no item has a vector. Returns how many items have one.</summary>
    public static async Task<int> AddAsync(CollectionBundle bundle, ImageVectorInfo info, Func<string, float[]?> vectorOf,
        string? layoutName = null, ILayoutProvider? layoutProvider = null, int landmarkCount = 15000,
        IProgress<string>? progress = null, CancellationToken ct = default, float[][]? neutralTexts = null)
    {
        bundle.ImageVectors = null;
        bundle.ImageVectorInfo = null;
        bundle.ImageBias = null;
        if (layoutName is not null)
            bundle.Layouts.Remove(layoutName);

        var count = bundle.Items.Count;
        var vectors = new float[count][];
        var has = new bool[count];
        for (var i = 0; i < count; i++)
        {
            var vector = bundle.Items[i].MediaFile.Length > 0 ? vectorOf(bundle.Items[i].Id) : null;
            if (vector is not null && vector.Length != info.Dim)
                throw new InvalidDataException($"image vector of {bundle.Items[i].Id} has {vector.Length} values, the store says {info.Dim}");
            has[i] = vector is not null;
            vectors[i] = vector ?? new float[info.Dim];
        }
        var covered = has.Count(h => h);
        if (covered == 0)
            return 0;

        if (layoutName is not null)
        {
            if (layoutProvider is null)
                throw new ArgumentNullException(nameof(layoutProvider), "a layout by picture needs a layout provider");
            var present = Enumerable.Range(0, count).Where(i => has[i]).ToArray();
            var placed = await LandmarkLayout.ComputeAsync(layoutProvider, present.Select(i => vectors[i]).ToArray(),
                2, landmarkCount, progress, ct);
            var layout = new float[count][];
            for (var p = 0; p < present.Length; p++)
                layout[present[p]] = placed[p];
            float centreX = placed.Average(p => p[0]), centreY = placed.Average(p => p[1]);
            for (var i = 0; i < count; i++)
            {
                if (layout[i] is not null) continue;
                var neighbour = bundle.Neighbors is { } all ? Array.FindIndex(all[i], n => has[n]) : -1;
                var anchor = neighbour >= 0 ? layout[bundle.Neighbors![i][neighbour]] : [centreX, centreY];
                var angle = 2.399963f * i;   // off its anchor by a hair, so the two do not stack exactly
                layout[i] = [anchor[0] + 0.05f * MathF.Cos(angle), anchor[1] + 0.05f * MathF.Sin(angle)];
            }
            bundle.Layouts[layoutName] = layout;
        }

        bundle.ImageVectors = vectors;
        bundle.ImageVectorInfo = info;
        if (neutralTexts is { Length: > 0 })
            bundle.ImageBias = HubBias(vectors, has, neutralTexts);
        return covered;
    }

    /// <summary>
    /// The hub correction: per image the median cosine against a set of unrelated texts, minus the
    /// median of that over all images, never below zero. An image that answers every text (a photo
    /// with a caption, a page of print) gets a positive number, an ordinary one zero; a search takes
    /// it off the cosine before scoring. The median, not the mean: an image that really shows one of
    /// the neutral subjects must not be punished for it.
    /// </summary>
    public static float[] HubBias(float[][] vectors, bool[] has, float[][] neutralTexts)
    {
        var count = vectors.Length;
        var typical = new float[count];
        Parallel.For(0, count, i =>
        {
            if (!has[i]) return;
            var cosines = new float[neutralTexts.Length];
            for (var t = 0; t < neutralTexts.Length; t++)
                cosines[t] = IvfIndex.Dot(vectors[i], neutralTexts[t]);
            Array.Sort(cosines);
            typical[i] = cosines[cosines.Length / 2];
        });
        var present = Enumerable.Range(0, count).Where(i => has[i]).Select(i => typical[i]).Order().ToArray();
        var centre = present.Length == 0 ? 0f : present[present.Length / 2];
        return typical.Select((value, i) => has[i] ? MathF.Max(0f, value - centre) : 0f).ToArray();
    }

    /// <summary>The neutral text vectors next to a store (&lt;store&gt;.neutral.bin: rows × dim float32,
    /// written by tools/siglip_image_vectors.py), or null when the store has none.</summary>
    public static float[][]? ReadNeutralTexts(string storeBase, int dim)
    {
        var path = storeBase + ".neutral.bin";
        if (!File.Exists(path))
            return null;
        var bytes = File.ReadAllBytes(path);
        if (dim <= 0 || bytes.Length % (dim * sizeof(float)) != 0)
            throw new InvalidDataException($"{path}: {bytes.Length} bytes do not divide into rows of {dim} floats");
        var rows = new float[bytes.Length / (dim * sizeof(float))][];
        for (var r = 0; r < rows.Length; r++)
        {
            rows[r] = new float[dim];
            Buffer.BlockCopy(bytes, r * dim * sizeof(float), rows[r], 0, dim * sizeof(float));
        }
        return rows;
    }
}
