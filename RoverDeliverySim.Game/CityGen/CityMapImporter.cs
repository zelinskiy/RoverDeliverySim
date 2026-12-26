using NetTopologySuite.Features;
using NetTopologySuite.Geometries;
using NetTopologySuite.Index.Strtree;
using NetTopologySuite.IO.Converters;
using Stride.Core.Diagnostics;
using Stride.Core.Mathematics;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Threading.Tasks;

namespace RoverDeliverySim.CityGen;

// Wroclaw GIS is the source of truth for streets and addresses. OpenStreetMap only supplies buildings here: footprints
// (the same ones, tagged source=WroclawGIS) and floors. Other OSM data is added by a later stage.
internal static class CityMapImporter
{
    private const double MinHouseArea = 30; // square metres, anything smaller is a shed even if it has an address
    private const double MinHostArea = 50; // square metres, an address outside any building is not given to a garage
    private const double MaxAddressDistance = 5; // metres, from an address point to a building without an address

    private static readonly Logger Log = GlobalLogger.GetLogger(nameof(CityMapImporter));
    private static readonly JsonSerializerOptions JsonOptions = CreateJsonOptions();

    private static JsonSerializerOptions CreateJsonOptions()
    {
        var options = new JsonSerializerOptions();
        options.Converters.Add(new GeoJsonConverterFactory());
        return options;
    }

    public static async Task<CityGraph> ImportAsync(string gisStreetsPath, string gisAddressesPath, string osmPath)
    {
        var graph = new CityGraph();
        ImportStreets(graph, await ReadFeaturesAsync(gisStreetsPath));
        ImportBuildings(graph, await ReadOsmBuildingsAsync(osmPath), await ReadFeaturesAsync(gisAddressesPath));
        return graph;
    }

    private static async Task<FeatureCollection> ReadFeaturesAsync(string path)
    {
        await using var stream = File.OpenRead(path);
        return await JsonSerializer.DeserializeAsync<FeatureCollection>(stream, JsonOptions)
            ?? throw new InvalidDataException($"{path} is not a FeatureCollection");
    }

    private static void ImportStreets(CityGraph graph, FeatureCollection features)
    {
        // Streets meet where they share an exact source vertex.
        var nodesByVertex = new Dictionary<(double X, double Y), CityNode>();

        foreach (var feature in features)
        {
            var street = new Street(Id: Attr(feature, "ID_ULICY"), Name: Attr(feature, "NAZWA_ULICY"));
            LineString[] lines = feature.Geometry switch
            {
                LineString line => [line],
                MultiLineString multi => multi.Geometries.Cast<LineString>().ToArray(),
                var g => throw new InvalidDataException($"Street {street.Name}: expected a line, got {g.GeometryType}")
            };

            foreach (var line in lines)
            {
                var nodes = line.Coordinates.Select(c => NodeAt(graph, nodesByVertex, c)).ToList();
                for (var i = 0; i < nodes.Count - 1; i++)
                    if (nodes[i] != nodes[i + 1])
                        graph.AddRoad(street, nodes[i], nodes[i + 1]);
            }
        }
    }

    private static CityNode NodeAt(
        CityGraph graph,
        Dictionary<(double X, double Y), CityNode> nodesByVertex,
        Coordinate c)
    {
        if (!nodesByVertex.TryGetValue((c.X, c.Y), out var node))
            nodesByVertex[(c.X, c.Y)] = node = graph.AddNode(ToMetres(c));
        return node;
    }

    private static async Task<List<(long OsmId, Polygon Outline, BuildingTags Tags)>> ReadOsmBuildingsAsync(string path)
    {
        await using var stream = File.OpenRead(path);
        using var document = await JsonDocument.ParseAsync(stream);

        var buildings = new List<(long, Polygon, BuildingTags)>();
        foreach (var element in document.RootElement.GetProperty("elements").EnumerateArray())
        {
            if (element.GetProperty("type").GetString() != "way"
                || !element.TryGetProperty("tags", out var tags)
                || !tags.TryGetProperty("building", out _)
                || !element.TryGetProperty("geometry", out var geometry))
                continue;

            var ring = geometry.EnumerateArray()
                .Select(p => new Coordinate(p.GetProperty("lon").GetDouble(), p.GetProperty("lat").GetDouble()))
                .ToArray();
            // Open or degenerate ways are not building outlines.
            if (ring.Length < 4 || !ring[0].Equals2D(ring[^1]))
                continue;
            buildings.Add((element.GetProperty("id").GetInt64(), new Polygon(new LinearRing(ring)), ReadTags(tags)));
        }
        return buildings;
    }

    private static BuildingTags ReadTags(JsonElement tags)
    {
        int? floors = int.TryParse(Tag("building:levels"), CultureInfo.InvariantCulture, out var levels) && levels > 0
            ? levels
            : null;
        // "yes" is an untyped building, most houses are tagged like that.
        var isResidential = Tag("building") is "yes" or "house" or "residential" or "detached" or "semidetached_house"
            or "terrace" or "apartments" or "construction";
        return new BuildingTags(floors, isResidential);

        string? Tag(string name) => tags.TryGetProperty(name, out var value) ? value.GetString() : null;
    }

    private static void ImportBuildings(
        CityGraph graph,
        List<(long OsmId, Polygon Outline, BuildingTags Tags)> buildings,
        FeatureCollection addressFeatures)
    {
        var houses = new Dictionary<long, House>();
        var index = new STRtree<long>();
        var outlines = new Dictionary<long, Polygon>();

        foreach (var (osmId, outline, tags) in buildings)
        {
            var center = ToMetres(outline.Centroid.Coordinate);
            houses[osmId] = new House
            {
                OsmId = osmId,
                Center = center,
                // NTS rings are closed, drop the repeated last vertex.
                Footprint = outline.ExteriorRing.Coordinates[..^1].Select(c => ToMetres(c) - center).ToList(),
                Tags = tags,
            };
            outlines[osmId] = outline;
            index.Insert(outline.EnvelopeInternal, osmId);
        }
        index.Build();

        foreach (var feature in addressFeatures)
        {
            var street = Attr(feature, "NAZWA_ULICY");
            var houseNumber = Attr(feature, "NUMER_PORZADKOWY");

            var point = feature.Geometry.Coordinate;
            var pointGeometry = new NetTopologySuite.Geometries.Point(point);
            var hostId = index.Query(pointGeometry.EnvelopeInternal)
                .Where(id => outlines[id].Covers(pointGeometry))
                .Select(id => (long?)id)
                .FirstOrDefault();

            var address = new Address(
                Street: street,
                StreetId: Attr(feature, "ID_ULICY"),
                PostalCode: Attr(feature, "KOD_POCZTOWY"),
                HouseNumber: houseNumber,
                Kind: BuildingKind.Detached,
                Floors: AddressClassifier.DefaultFloors);

            if (hostId is { } id)
                houses[id].Addresses.Add(new HouseAddress(address, ToMetres(point) - houses[id].Center));
            else
                graph.LooseAddresses.Add(new AddressPoint(address, ToMetres(point)));
        }

        graph.Houses.AddRange(KeepRealHouses(houses.Values.ToList(), graph.LooseAddresses));
        AddressClassifier.Classify(graph.Houses);
    }

    // Only homes are of use to the simulator. Churches, shops and offices are dropped with their addresses, sheds and
    // garages leave their addresses as loose ones.
    private static List<House> KeepRealHouses(List<House> buildings, List<AddressPoint> looseAddresses)
    {
        foreach (var other in buildings.Where(b => !b.Tags.IsResidential && b.Addresses.Count > 0))
            Log.Info($"Dropped, not residential: {other}");
        var residential = buildings.Where(b => b.Tags.IsResidential).ToList();
        var outlines = residential.ToDictionary(b => b, b => b.Outline());

        foreach (var shed in residential.Where(b => outlines[b].Area < MinHouseArea))
        {
            looseAddresses.AddRange(shed.Addresses.Select(a => new AddressPoint(a.Address, shed.Center + a.Offset)));
            shed.Addresses.Clear();
        }

        // Some address points stand just outside their house.
        foreach (var loose in looseAddresses.ToList())
        {
            var point = new NetTopologySuite.Geometries.Point(loose.Position.ToCoordinate());
            var host = residential
                .Where(b => b.Addresses.Count == 0
                    && outlines[b].Area >= MinHostArea
                    && outlines[b].Distance(point) <= MaxAddressDistance)
                .MinBy(b => outlines[b].Distance(point));
            if (host is null)
                continue;
            host.Addresses.Add(new HouseAddress(loose.Address, loose.Position - host.Center));
            looseAddresses.Remove(loose);
            Log.Info($"{loose.Address} moved to a building of {outlines[host].Area:F0} m2 next to it");
        }

        var houses = residential.Where(b => b.Addresses.Count > 0).ToList();
        Log.Info($"Buildings: {buildings.Count} -> {houses.Count}");
        return houses;
    }

    // GeoJSON coordinates are X = lon, Y = lat.
    private static Vector2 ToMetres(Coordinate c) => PositionUtils.StrideFromGeoJson(lat: c.Y, lon: c.X);

    private static string Attr(IFeature feature, string name) =>
        feature.Attributes.Exists(name) && feature.Attributes[name] is { } value
            ? value.ToString()!
            : throw new InvalidDataException($"Feature is missing attribute '{name}'");
}
