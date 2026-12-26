// Downloads the raw source data for an operational area.
//
//   dotnet run Utils/FetchGisData.cs -- <operational_area.txt> [output-dir]
//
// Writes into output-dir (default: next to the area file):
//   gis_streets.geojson    Wroclaw GIS, layer "ulice" (street centre lines)
//   gis_addresses.geojson  Wroclaw GIS, layer "punkty_adresowe" (address points)
//   osm.json               Overpass: highways, buildings, crossings, kerbs, address nodes
#:property PublishAot=false

using System.Globalization;
using System.Net.Http;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;

const string GisLayers = "https://gis.um.wroc.pl/portal_srv/rest/services/emuia_wroclaw/MapServer";
string[] overpassUrls =
[
    "https://overpass-api.de/api/interpreter",
    "https://overpass.kumi.systems/api/interpreter",
    "https://overpass.private.coffee/api/interpreter",
];

if (args.Length is < 1 or > 2)
{
    Console.Error.WriteLine("Usage: dotnet run Utils/FetchGisData.cs -- <operational_area.txt> [output-dir]");
    return 1;
}

var areaPath = Path.GetFullPath(args[0]);
var outDir = Path.GetFullPath(args.Length == 2 ? args[1] : Path.GetDirectoryName(areaPath)!);
Directory.CreateDirectory(outDir);

var ring = ReadArea(areaPath);
Console.WriteLine($"Area: {ring.Count - 1} vertices from {areaPath}");

using var http = new HttpClient { Timeout = TimeSpan.FromMinutes(3) };
http.DefaultRequestHeaders.UserAgent.ParseAdd("RoverDeliverySim-FetchGisData/1.0");

await SaveGisLayerAsync(http, layer: 2, ring, Path.Combine(outDir, "gis_streets.geojson"));
await SaveGisLayerAsync(http, layer: 0, ring, Path.Combine(outDir, "gis_addresses.geojson"));
await SaveOverpassAsync(http, overpassUrls, ring, Path.Combine(outDir, "osm.json"));
return 0;

// Returns a closed ring of (lat, lon). Two vertices are read as a bounding box.
static List<(double Lat, double Lon)> ReadArea(string path)
{
    var points = new List<(double Lat, double Lon)>();
    foreach (var raw in File.ReadLines(path))
    {
        var line = raw.Trim();
        // "key: value" lines are settings of the simulator.
        if (line.Length == 0 || line[0] == '#' || line.Contains(':'))
            continue;
        var parts = line.Split([' ', '\t', ',', ';'], StringSplitOptions.RemoveEmptyEntries);
        if (parts.Length != 2
            || !double.TryParse(parts[0], NumberStyles.Float, CultureInfo.InvariantCulture, out var lat)
            || !double.TryParse(parts[1], NumberStyles.Float, CultureInfo.InvariantCulture, out var lon))
            throw new FormatException($"{path}: expected '<lat> <lon>', got '{line}'");
        points.Add((lat, lon));
    }

    if (points.Count == 2)
    {
        var (a, b) = (points[0], points[1]);
        points =
        [
            (a.Lat, a.Lon), (a.Lat, b.Lon), (b.Lat, b.Lon), (b.Lat, a.Lon),
        ];
    }
    if (points.Count < 3)
        throw new FormatException($"{path}: need a polygon (3+ vertices) or a bounding box (2 vertices)");

    if (points[0] != points[^1])
        points.Add(points[0]);
    return points;
}

static async Task SaveGisLayerAsync(
    HttpClient http, int layer, List<(double Lat, double Lon)> ring, string path)
{
    // ArcGIS expects [x, y] = [lon, lat].
    var rings = new JsonArray(new JsonArray(
        ring.Select(p => (JsonNode)new JsonArray(p.Lon, p.Lat)).ToArray()));
    var polygon = new JsonObject
    {
        ["rings"] = rings,
        ["spatialReference"] = new JsonObject { ["wkid"] = 4326 },
    }.ToJsonString();

    // The server caps the number of records per response, so page through the result.
    JsonObject? merged = null;
    for (var offset = 0; ; )
    {
        var form = new Dictionary<string, string>
        {
            ["f"] = "geojson",
            ["where"] = "1=1",
            ["geometry"] = polygon,
            ["geometryType"] = "esriGeometryPolygon",
            ["inSR"] = "4326",
            ["spatialRel"] = "esriSpatialRelIntersects",
            ["outFields"] = "*",
            ["outSR"] = "4326",
            ["resultOffset"] = offset.ToString(CultureInfo.InvariantCulture),
        };
        using var response = await http.PostAsync($"{GisLayers}/{layer}/query", new FormUrlEncodedContent(form));
        var body = await response.Content.ReadAsStringAsync();
        response.EnsureSuccessStatusCode();

        var page = JsonNode.Parse(body)!.AsObject();
        if (page["error"] is { } error)
            throw new InvalidOperationException($"GIS layer {layer}: {error.ToJsonString()}");

        var features = page["features"]!.AsArray();
        var pageCount = features.Count;
        if (merged is null)
            merged = page;
        else
            foreach (var feature in features.ToList())
            {
                features.Remove(feature);
                merged["features"]!.AsArray().Add(feature);
            }

        // ArcGIS puts the flag at the top level or inside "properties", depending on the server version.
        var more = (page["exceededTransferLimit"] ?? page["properties"]?["exceededTransferLimit"])?.GetValue<bool>() ?? false;
        offset += pageCount;
        if (!more || pageCount == 0)
            break;
    }

    await File.WriteAllTextAsync(path, merged!.ToJsonString(), new UTF8Encoding(false));
    Console.WriteLine($"GIS layer {layer}: {merged["features"]!.AsArray().Count} features -> {path}");
}

static async Task SaveOverpassAsync(
    HttpClient http, string[] urls, List<(double Lat, double Lon)> ring, string path)
{
    // The closing vertex is implicit in Overpass poly filters.
    var poly = string.Join(' ', ring.SkipLast(1).Select(p =>
        string.Create(CultureInfo.InvariantCulture, $"{p.Lat:0.0000000} {p.Lon:0.0000000}")));
    var query = $$"""
        [out:json][timeout:120];
        (
          way[~"^(highway|building)$"~"."](poly:"{{poly}}");
          node[~"^(highway|barrier|addr:housenumber)$"~"."](poly:"{{poly}}");
        );
        out geom;
        """;

    // Public Overpass servers are often overloaded (502/504), so fall back to mirrors.
    // A busy server may also answer 200 with an HTML error page, so the body must parse as JSON.
    string? body = null;
    JsonObject? root = null;
    foreach (var url in urls)
    {
        try
        {
            using var response = await http.PostAsync(url, new FormUrlEncodedContent(new Dictionary<string, string> { ["data"] = query }));
            response.EnsureSuccessStatusCode();
            body = await response.Content.ReadAsStringAsync();
            root = JsonNode.Parse(body)!.AsObject();
            if (root["elements"] is not null)
                break;
        }
        catch (Exception e) when (e is HttpRequestException or JsonException or TaskCanceledException)
        {
            Console.Error.WriteLine($"Overpass {url}: {e.Message}, trying the next server");
        }
        root = null;
    }
    if (root is null || body is null)
        throw new HttpRequestException("All Overpass servers failed, retry later");

    if (root["remark"] is { } remark)
        Console.Error.WriteLine($"Overpass remark: {remark}");
    await File.WriteAllTextAsync(path, body, new UTF8Encoding(false));
    Console.WriteLine($"Overpass: {root["elements"]!.AsArray().Count} elements -> {path}");
}
