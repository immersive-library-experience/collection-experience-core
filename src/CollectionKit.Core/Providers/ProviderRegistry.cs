using System.Reflection;
using System.Runtime.Loader;

namespace CollectionKit.Core;

/// <summary>
/// Runtime registry of providers, by interface and name. Open providers register themselves in
/// code; proprietary providers ship as separate assemblies that a profile points to
/// (<c>pluginAssemblies</c> in profile.json) and are discovered by reflection — the public repo
/// never references them at compile time, which is what keeps the open-core licence split honest.
/// </summary>
public sealed class ProviderRegistry
{
    private readonly Dictionary<Type, Dictionary<string, object>> _providers = new();

    public void Register<T>(T provider) where T : class
    {
        var name = NameOf(provider);
        foreach (var iface in ProviderInterfaces(provider.GetType()))
        {
            if (!_providers.TryGetValue(iface, out var byName))
                _providers[iface] = byName = new(StringComparer.OrdinalIgnoreCase);
            byName[name] = provider;
        }
    }

    public T Get<T>(string name) where T : class =>
        _providers.TryGetValue(typeof(T), out var byName) && byName.TryGetValue(name, out var p)
            ? (T)p
            : throw new KeyNotFoundException(
                $"No {typeof(T).Name} named '{name}' is registered. Available: " +
                $"{(_providers.TryGetValue(typeof(T), out var reg) ? string.Join(", ", reg.Keys) : "(none)")}. " +
                "If this is a proprietary provider, check the profile's pluginAssemblies paths.");

    /// <summary>The search provider a profile names: one name, or several joined with a plus
    /// ("fuzzy+siglip"), which gives them behind one <see cref="CombinedSearchProvider"/>.</summary>
    public ISearchProvider GetSearch(string name, IReadOnlyDictionary<string, string>? settings = null)
    {
        var names = name.Split('+', StringSplitOptions.TrimEntries | StringSplitOptions.RemoveEmptyEntries);
        var parts = names.Select(Get<ISearchProvider>).ToArray();
        // the profile's "search" settings: every provider that has any gets the whole bag
        foreach (var part in parts.OfType<IConfigurableSearchProvider>())
            part.Configure(settings ?? new Dictionary<string, string>());
        return parts.Length == 1 ? parts[0] : new CombinedSearchProvider(parts);
    }

    public IEnumerable<string> Names<T>() where T : class =>
        _providers.TryGetValue(typeof(T), out var byName) ? byName.Keys : [];

    /// <summary>Loads every provider type (public parameterless ctor implementing one of the
    /// provider interfaces) from an external assembly, e.g. a proprietary provider package.
    /// Uses a dedicated AssemblyLoadContext with the plugin's .deps.json so the plugin's own
    /// NuGet dependencies resolve from ITS output folder — plain Assembly.LoadFrom does not do
    /// that on .NET Core+. Assemblies the host already has (CollectionKit.Core, framework)
    /// come from the default context so interface type identities match.</summary>
    public int LoadPluginAssembly(string assemblyPath)
    {
        var fullPath = Path.GetFullPath(assemblyPath);
        var assembly = new PluginLoadContext(fullPath).LoadFromAssemblyPath(fullPath);
        var loaded = 0;
        foreach (var type in assembly.GetExportedTypes())
        {
            if (type.IsAbstract || type.GetConstructor(Type.EmptyTypes) is null)
                continue;
            if (!ProviderInterfaces(type).Any())
                continue;
            Register(Activator.CreateInstance(type)!);
            loaded++;
        }
        return loaded;
    }

    private static IEnumerable<Type> ProviderInterfaces(Type type) =>
        type.GetInterfaces().Where(i =>
            i == typeof(ILayoutProvider) || i == typeof(ISimilarityProvider) ||
            i == typeof(ISearchProvider) || i == typeof(IImporter));

    private sealed class PluginLoadContext(string pluginPath) : AssemblyLoadContext(isCollectible: false)
    {
        private readonly AssemblyDependencyResolver _resolver = new(pluginPath);

        protected override Assembly? Load(AssemblyName assemblyName)
        {
            // Shared contract/framework assemblies must keep the HOST's type identity — a
            // plugin-local copy of CollectionKit.Core would make its ISearchProvider a
            // different type and every provider cast fail
            var hostAssembly = Default.Assemblies.FirstOrDefault(a => a.GetName().Name == assemblyName.Name);
            if (hostAssembly is not null)
                return hostAssembly;

            var path = _resolver.ResolveAssemblyToPath(assemblyName);
            return path is null ? null : LoadFromAssemblyPath(path);
        }
    }

    private static string NameOf(object provider) => provider switch
    {
        ILayoutProvider p => p.Name,
        ISimilarityProvider p => p.Name,
        ISearchProvider p => p.Name,
        IImporter p => p.Name,
        _ => provider.GetType().Name,
    };
}
