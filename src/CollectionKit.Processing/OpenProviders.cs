using CollectionKit.Core;

namespace CollectionKit.Processing;

/// <summary>Registers every open provider shipped with the framework. Hosts call this first,
/// then load any proprietary plugin assemblies the profile lists on top.</summary>
public static class OpenProviders
{
    public static ProviderRegistry RegisterAll(ProviderRegistry? registry = null)
    {
        registry ??= new ProviderRegistry();
        registry.Register(new CosineSimilarityProvider());
        registry.Register(new KnnSimilarityProvider());
        registry.Register(new UmapLayoutProvider());
        registry.Register(new ForceDirectedLayoutProvider());
        registry.Register(new TimeHybridLayoutProvider());
        registry.Register(new BasicSearchProvider());
        registry.Register(new SiglipSearchProvider());
        return registry;
    }
}
