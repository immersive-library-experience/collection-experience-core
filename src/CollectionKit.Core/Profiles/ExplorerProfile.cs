using System.Text.Json;

namespace CollectionKit.Core;

/// <summary>
/// An installation profile (profile.json): everything that makes one deployment different from
/// another without code changes. The TU Delft wall, the Beeld &amp; Geluid music swarm and the
/// Rijksmuseum browser are each "a bundle + a profile" on top of the same framework — this file
/// IS the reusable-blueprint story both PICA proposals promise.
/// </summary>
public sealed class ExplorerProfile
{
    public string Name { get; set; } = string.Empty;

    /// <summary>Bundle directory, absolute or relative to the profile file's directory.</summary>
    public string BundlePath { get; set; } = "data";

    /// <summary>Layout to show at startup — must exist in the bundle's layouts/ directory.</summary>
    public string DefaultLayout { get; set; } = "";

    /// <summary>Name of the registered ISearchProvider to use; empty disables search. Several names
    /// joined with a plus ("fuzzy+siglip") search side by side.</summary>
    public string SearchProvider { get; set; } = "";

    /// <summary>Settings for the search providers, a loose bag like <see cref="Renderer"/>; each
    /// provider reads the keys that carry its name and ignores the rest. Known:
    /// <c>siglipMinScore</c> (0..1, default 0.2): from which match probability the search by
    /// description counts an item as a hit; <c>siglipHubCorrection</c> ("true"): take off each image
    /// what it scores against any text; <c>siglipMargin</c> (a cosine, e.g. 0.03, default off): also
    /// what lies right behind the best hit. See docs/bundle-format.md for what each did when measured.</summary>
    public Dictionary<string, string> Search { get; set; } = new();

    /// <summary>Extra provider assemblies to load at startup (absolute or profile-relative paths).
    /// This is how proprietary providers plug in without the public repo referencing them.</summary>
    public List<string> PluginAssemblies { get; set; } = new();

    /// <summary>Renderer tuning; deliberately a loose bag so renderers (Skia, TouchDesigner
    /// bridge) can evolve settings without schema churn. Conventions documented per renderer.</summary>
    public Dictionary<string, string> Renderer { get; set; } = new();

    /// <summary>Command line that keeps this profile's bundle alive (typically the importer in
    /// --sync mode). When set, the Explorer spawns it in the background at startup — a fresh
    /// install starts harvesting immediately and the wall fills as bakes land — and hot-swaps
    /// the scene whenever the bundle grows. Runs with the profile directory as working dir.</summary>
    public string SyncCommand { get; set; } = "";

    /// <summary>Directory of this profile on disk after Load (for resolving relative paths).</summary>
    public string ProfileDirectory { get; private set; } = string.Empty;

    public string ResolvedBundlePath =>
        Path.IsPathRooted(BundlePath) ? BundlePath : Path.Combine(ProfileDirectory, BundlePath);

    public string ResolvePath(string path) =>
        Path.IsPathRooted(path) ? path : Path.Combine(ProfileDirectory, path);

    private static readonly JsonSerializerOptions JsonOptions = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        PropertyNameCaseInsensitive = true,
        WriteIndented = true,
    };

    public static ExplorerProfile Load(string profileJsonPath)
    {
        var profile = JsonSerializer.Deserialize<ExplorerProfile>(File.ReadAllText(profileJsonPath), JsonOptions)
                      ?? throw new InvalidDataException($"Cannot parse profile: {profileJsonPath}");
        profile.ProfileDirectory = Path.GetDirectoryName(Path.GetFullPath(profileJsonPath))!;
        return profile;
    }

    public void Save(string profileJsonPath) =>
        File.WriteAllText(profileJsonPath, JsonSerializer.Serialize(this, JsonOptions));
}
