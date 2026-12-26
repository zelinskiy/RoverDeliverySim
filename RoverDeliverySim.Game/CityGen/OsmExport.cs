using NetTopologySuite.Geometries;
using NetTopologySuite.Operation.Buffer;
using NetTopologySuite.Operation.Union;
using Stride.Core.Diagnostics;
using Stride.Core.Mathematics;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Xml;

namespace RoverDeliverySim.CityGen;

// Writes the generated city as OSM XML with GPS coordinates. See README.md for the tags.
internal sealed class OsmExport
{
    private const float DoorOnWall = 0.05f; // metres, a door this close to a wall becomes a point of the wall
    private const double MaxGap = 0.2; // metres, half of the gap between two parts of a house that is closed
    private static readonly BufferParameters SharpCorners = new() { JoinStyle = JoinStyle.Mitre };

    private static readonly Logger Log = GlobalLogger.GetLogger(nameof(OsmExport));

    private readonly record struct Tag(string Key, string Value);

    private sealed record OsmNode(long Id, Vector2 Position, List<Tag> Tags);

    private sealed record OsmWay(long Id, IReadOnlyList<OsmNode> Nodes, IReadOnlyList<Tag> Tags);

    private readonly List<OsmNode> nodes = [];
    private readonly List<OsmWay> ways = [];
    private readonly Dictionary<CityNode, OsmNode> known = [];

    private OsmExport() { }

    public static void Write(
        string path,
        CityGraph graph,
        CityLayout layout,
        FootwayNetwork footways,
        OperationalArea area)
    {
        var export = new OsmExport();
        foreach (var road in graph.Roads)
            export.AddWay(
                [export.NodeAt(road.From), export.NodeAt(road.To)],
                [new("highway", "residential"), new("name", road.Street.Name), new("sidewalk", "separate"), SourceTag(road)]);
        foreach (var footway in footways.Graph.Paths)
            export.AddWay(
                [export.NodeAt(footway.From), export.NodeAt(footway.To)],
                [.. TagsOf(footway.Kind), SourceTag(footway)]);

        foreach (var entrance in footways.Entrances)
            export.AddDoor(entrance, area);
        var doors = footways.Entrances.ToLookup(e => e.House.House, e => export.NodeAt(e.Node));
        foreach (var parts in layout.Houses.GroupBy(h => h.House))
            export.AddBuilding(parts.Key, parts, doors[parts.Key].Distinct().ToList());

        export.Save(path);
        Log.Info($"Wrote {export.nodes.Count} nodes and {export.ways.Count} ways to {path}");
    }

    // Negative ids are for objects that are not in the OpenStreetMap database.
    private OsmNode AddNode(Vector2 position)
    {
        var node = new OsmNode(-1 - nodes.Count, position, []);
        nodes.Add(node);
        return node;
    }

    private OsmNode NodeAt(CityNode node)
    {
        if (!known.TryGetValue(node, out var result))
            known[node] = result = AddNode(node.Position);
        return result;
    }

    private void AddWay(IReadOnlyList<OsmNode> points, IReadOnlyList<Tag> tags) =>
        ways.Add(new OsmWay(-1 - ways.Count, points, tags));

    private void AddDoor(Entrance entrance, OperationalArea area)
    {
        // One point has one address in OSM, other streets behind the same door get their own points next to each other.
        foreach (var (i, addresses) in entrance.Addresses.GroupBy(a => (a.Street, a.PostalCode)).Index())
        {
            var node = i == 0 ? NodeAt(entrance.Node) : AddNode(entrance.Node.Position);
            if (i > 0)
                AddWay([NodeAt(entrance.Node), node], TagsOf(PathKind.Access));
            node.Tags.AddRange(
            [
                new("entrance", "yes"),
                new("addr:street", addresses.Key.Street),
                new("addr:housenumber", string.Join(';', addresses.Select(a => a.HouseNumber))),
                new("addr:postcode", addresses.Key.PostalCode),
            ]);
            if (addresses.Any(a => area.Pharmacies.Contains(new PharmacyAddress(a.Street, a.HouseNumber))))
                node.Tags.Add(new("amenity", "pharmacy"));
        }
    }

    // The outline is that of the placed models, not of the real house: the doors and paths belong to the models.
    private void AddBuilding(House house, IEnumerable<PlacedHouse> parts, IReadOnlyList<OsmNode> doors)
    {
        Tag[] tags =
        [
            new("building", house.Kind switch
            {
                BuildingKind.Panel => "apartments",
                BuildingKind.Row => "terrace",
                _ => "detached",
            }),
            new("building:levels", house.Floors.ToString(CultureInfo.InvariantCulture)),
        ];
        var shape = UnaryUnionOp.Union(parts.Select(p => p.Outline.ToPolygon().Buffer(MaxGap, SharpCorners)).ToList())
            .Buffer(-MaxGap, SharpCorners);
        for (var i = 0; i < shape.NumGeometries; i++)
        {
            var corners = ((NetTopologySuite.Geometries.Polygon)shape.GetGeometryN(i)).ExteriorRing.Coordinates[..^1]
                .Select(c => AddNode(new Vector2((float)c.X, (float)c.Y)))
                .ToList();
            var ring = new List<OsmNode>();
            foreach (var (from, to) in corners.Zip([.. corners.Skip(1), corners[0]]))
            {
                var wall = new LineSegment(from.Position.ToCoordinate(), to.Position.ToCoordinate());
                ring.Add(from);
                ring.AddRange(doors
                    .Where(d => wall.Distance(d.Position.ToCoordinate()) < DoorOnWall && !ring.Contains(d))
                    .OrderBy(d => Vector2.Distance(d.Position, from.Position)));
            }
            AddWay([.. ring, ring[0]], tags);
        }
    }

    private static Tag[] TagsOf(PathKind kind) => kind switch
    {
        PathKind.Sidewalk => [new("highway", "footway"), new("footway", "sidewalk")],
        PathKind.Crossing => [new("highway", "footway"), new("footway", "crossing"), new("crossing", "marked")],
        PathKind.Access => [new("highway", "footway"), new("footway", "link")],
        PathKind.Driveway => [new("highway", "service"), new("service", "driveway")],
        _ => [new("highway", "footway")],
    };

    private static Tag SourceTag(CityEdge edge) => new("source", edge.Source.ToString());

    private void Save(string path)
    {
        using var xml = XmlWriter.Create(path, new XmlWriterSettings { Indent = true });
        xml.WriteStartElement("osm");
        xml.WriteAttributeString("version", "0.6");
        xml.WriteAttributeString("generator", "RoverDeliverySim");
        // Keeps the JOSM editor from sending the invented city to the real map.
        xml.WriteAttributeString("upload", "never");
        xml.WriteAttributeString("attribution", "OpenStreetMap contributors, GIS Wroclaw");
        xml.WriteAttributeString("license", "http://opendatacommons.org/licenses/odbl/1-0/");

        foreach (var node in nodes)
        {
            var (latE7, lonE7, _, _) = PositionUtils.StrideToMavlink(new Vector3(node.Position.X, 0, node.Position.Y));
            xml.WriteStartElement("node");
            WriteId(node.Id);
            xml.WriteAttributeString("lat", ToDegrees(latE7));
            xml.WriteAttributeString("lon", ToDegrees(lonE7));
            WriteTags(node.Tags);
            xml.WriteEndElement();
        }
        foreach (var way in ways)
        {
            xml.WriteStartElement("way");
            WriteId(way.Id);
            foreach (var node in way.Nodes)
            {
                xml.WriteStartElement("nd");
                xml.WriteAttributeString("ref", node.Id.ToString(CultureInfo.InvariantCulture));
                xml.WriteEndElement();
            }
            WriteTags(way.Tags);
            xml.WriteEndElement();
        }
        xml.WriteEndElement();

        void WriteId(long id)
        {
            xml.WriteAttributeString("id", id.ToString(CultureInfo.InvariantCulture));
            xml.WriteAttributeString("version", "1");
            xml.WriteAttributeString("visible", "true");
        }

        void WriteTags(IEnumerable<Tag> tags)
        {
            foreach (var (key, value) in tags)
            {
                xml.WriteStartElement("tag");
                xml.WriteAttributeString("k", key);
                xml.WriteAttributeString("v", value);
                xml.WriteEndElement();
            }
        }

        static string ToDegrees(int e7) => (e7 / 1e7).ToString("F7", CultureInfo.InvariantCulture);
    }
}
