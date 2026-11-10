using System.Globalization;
using System.Text;

namespace CollectionKit.Core;

/// <summary>
/// TouchDesigner-friendly flat export of a bundle: one TSV with items + all layout coordinates.
/// TD consumes tables natively (Table DAT → CHOPs/instancing) — far more convenient there than
/// nested JSON. Written into &lt;bundle&gt;/td/items.tsv by importers so the TD renderer needs
/// nothing but a File In DAT pointed at the bundle. Media paths are relative to the bundle dir.
/// The last column, `bundle`, repeats the manifest's itemsHash on every row: a TSV that does not
/// carry the hash of the bundle next to it belongs to another build. Decimals always use a point.
/// </summary>
public static class TdExport
{
    public static string WriteTsv(CollectionBundle bundle, string bundleDirectory)
    {
        var tdDir = Path.Combine(bundleDirectory, "td");
        Directory.CreateDirectory(tdDir);

        var layoutNames = bundle.Layouts.Keys.OrderBy(n => n).ToArray();
        var sb = new StringBuilder();

        var itemsHash = CollectionBundle.ComputeItemsHash(bundle.Items);
        sb.Append("index\tid\tkind\ttitle\tcreator\tyear\tgenre\tmedia");
        foreach (var name in layoutNames)
            sb.Append($"\t{name}_x\t{name}_y");
        sb.Append("\tbundle");
        sb.AppendLine();

        for (var i = 0; i < bundle.Items.Count; i++)
        {
            var item = bundle.Items[i];
            sb.Append(string.Join('\t',
                i,
                Clean(item.Id),
                Clean(item.Kind),
                Clean(item.Title),
                Clean(item.Creator),
                item.Date?.Year.ToString() ?? "",
                Clean(item.Fields.GetValueOrDefault("genre", "")),
                item.MediaFile.Length > 0 ? "media/" + Clean(item.MediaFile) : ""));
            foreach (var name in layoutNames)
            {
                var row = bundle.Layouts[name][i];
                sb.Append('\t').Append(row[0].ToString("F3", CultureInfo.InvariantCulture))
                  .Append('\t').Append(row[1].ToString("F3", CultureInfo.InvariantCulture));
            }
            sb.Append('\t').Append(itemsHash);
            sb.AppendLine();
        }

        var path = Path.Combine(tdDir, "items.tsv");
        File.WriteAllText(path, sb.ToString());
        return path;

        // Tabs/newlines are the format's only reserved characters
        static string Clean(string value) => value.Replace('\t', ' ').Replace('\n', ' ').Replace('\r', ' ');
    }
}
