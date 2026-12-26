using NetTopologySuite.Geometries;
using NetTopologySuite.Operation.Union;
using Stride.Core.Diagnostics;
using Stride.Core.Mathematics;
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Threading.Tasks;

namespace RoverDeliverySim.CityGen;

// Adds what the Wroclaw GIS does not have: driveways, footpaths away from the roads and places to cross the road.
// Whatever OSM has inside the road corridor (mostly sidewalks) is cut out, because sidewalks are generated from the
// road tiles. A path that enters the corridor is joined to the road by a straight generated connector.
internal static class OsmOverlay
{
    private const float RoadCorridor = 7f; // metres from the road centre line, most OSM sidewalks are 2-6 m away
    private const float SnapDistance = 0.01f; // metres
    private const float MinRoadPiece = 0.5f; // metres, joints on a road closer than this share one node

    private static readonly Logger Log = GlobalLogger.GetLogger(nameof(OsmOverlay));

    private sealed record OsmWay(PathKind Kind, List<(long Id, Vector2 Position)> Nodes);

    private sealed class PathNode
    {
        public required Vector2 Position { get; init; }
        // The path was cut by the road corridor here.
        public required bool IsAtRoad { get; init; }
        public List<PathPiece> Pieces { get; } = [];
    }

    private sealed record PathPiece(PathKind Kind, PathNode From, PathNode To)
    {
        public float Length => Vector2.Distance(From.Position, To.Position);
        public PathNode Opposite(PathNode node) => node == From ? To : From;
    }

    public static async Task<CityGraph> ApplyAsync(CityGraph source, OperationalArea area, string osmPath)
    {
        var (ways, crossings) = await ReadAsync(osmPath);

        var pieces = CutPaths(ways, source, area);
        var imported = pieces.Sum(p => p.Length);
        pieces = DropDetached(pieces);
        var attached = pieces.Sum(p => p.Length);
        pieces = DropUselessDeadEnds(pieces, source);

        var result = Merge(source, pieces, crossings);
        Log.Info($"Paths outside the road corridor: {imported:F0} m, detached {imported - attached:F0} m dropped, " +
            $"leading to no address {attached - pieces.Sum(p => p.Length):F0} m dropped. " +
            $"Added {result.Paths.Count} path edges, {result.Crossings.Count} crossings");
        return result;
    }

    private static async Task<(List<OsmWay> Ways, List<Vector2> Crossings)> ReadAsync(string path)
    {
        await using var stream = File.OpenRead(path);
        using var document = await JsonDocument.ParseAsync(stream);

        var ways = new List<OsmWay>();
        var crossings = new List<Vector2>();
        foreach (var element in document.RootElement.GetProperty("elements").EnumerateArray())
        {
            if (!element.TryGetProperty("tags", out var tags) || !tags.TryGetProperty("highway", out var highway))
                continue;

            if (element.GetProperty("type").GetString() == "node")
            {
                if (highway.GetString() == "crossing")
                    crossings.Add(ToMetres(element));
                continue;
            }

            // Streets come from the GIS. Steps are impassable for the rover.
            PathKind? kind = highway.GetString() switch
            {
                "service" => PathKind.Driveway,
                "footway" or "path" => PathKind.Footpath,
                _ => null
            };
            if (kind is { } k)
                ways.Add(new OsmWay(k, element.GetProperty("nodes").EnumerateArray().Select(n => n.GetInt64())
                    .Zip(element.GetProperty("geometry").EnumerateArray().Select(ToMetres))
                    .ToList()));
        }
        return (ways, crossings);
    }

    private static Vector2 ToMetres(JsonElement point) => PositionUtils.MetresFromGeoJson(
        lat: point.GetProperty("lat").GetDouble(),
        lon: point.GetProperty("lon").GetDouble());

    private static List<PathPiece> CutPaths(List<OsmWay> ways, CityGraph source, OperationalArea area)
    {
        var corridor = UnaryUnionOp.Union(source.Roads
            .Select(r => new LineString([r.From.Position.ToCoordinate(), r.To.Position.ToCoordinate()]).Buffer(RoadCorridor))
            .ToList());
        var allowed = area.Polygon.Difference(corridor);

        var pieces = new List<PathPiece>();
        var nodes = new Dictionary<long, PathNode>();
        foreach (var way in ways)
            foreach (var (a, b) in way.Nodes.Zip(way.Nodes.Skip(1)))
                foreach (var (begin, end) in allowed.PiecesInside(a.Position, b.Position))
                {
                    var piece = new PathPiece(way.Kind, NodeAt(begin, a, b), NodeAt(end, a, b));
                    piece.From.Pieces.Add(piece);
                    piece.To.Pieces.Add(piece);
                    pieces.Add(piece);
                }
        return pieces;

        PathNode NodeAt(Vector2 position, (long Id, Vector2 Position) a, (long Id, Vector2 Position) b)
        {
            var original = Vector2.Distance(position, a.Position) < SnapDistance ? a
                : Vector2.Distance(position, b.Position) < SnapDistance ? b
                : ((long Id, Vector2 Position)?)null;
            if (original is not { } osmNode)
                return new PathNode
                {
                    Position = position,
                    IsAtRoad = source.Roads.Min(r => r.DistanceTo(position)) < RoadCorridor + SnapDistance,
                };
            if (!nodes.TryGetValue(osmNode.Id, out var node))
                nodes[osmNode.Id] = node = new PathNode { Position = osmNode.Position, IsAtRoad = false };
            return node;
        }
    }

    // Keeps the paths that can be reached from a road.
    private static List<PathPiece> DropDetached(List<PathPiece> pieces)
    {
        var reached = pieces.SelectMany(p => new[] { p.From, p.To }).Where(n => n.IsAtRoad).ToHashSet();
        var stack = new Stack<PathNode>(reached);
        while (stack.TryPop(out var node))
            foreach (var next in node.Pieces.Select(p => p.Opposite(node)))
                if (reached.Add(next))
                    stack.Push(next);
        return pieces.Where(p => reached.Contains(p.From)).ToList();
    }

    // The rule for roads applied to paths: a dead end stays only if some address is nearer to it than to any road.
    private static List<PathPiece> DropUselessDeadEnds(List<PathPiece> pieces, CityGraph source)
    {
        if (pieces.Count == 0)
            return pieces;

        var useful = new HashSet<PathPiece>();
        foreach (var address in source.AddressPoints)
        {
            var nearest = pieces.MinBy(p => Distance(p, address.Position))!;
            if (Distance(nearest, address.Position) < source.Roads.Min(r => r.DistanceTo(address.Position)))
                useful.Add(nearest);
        }

        var left = pieces.ToHashSet();
        var candidates = new Queue<PathPiece>(pieces);
        while (candidates.TryDequeue(out var piece))
        {
            if (!left.Contains(piece) || useful.Contains(piece) || (!IsDeadEnd(piece.From) && !IsDeadEnd(piece.To)))
                continue;
            left.Remove(piece);
            // The neighbours may have become dead ends.
            foreach (var neighbour in piece.From.Pieces.Concat(piece.To.Pieces))
                candidates.Enqueue(neighbour);
        }
        return pieces.Where(left.Contains).ToList();

        bool IsDeadEnd(PathNode node) => !node.IsAtRoad && node.Pieces.Count(left.Contains) <= 1;
    }

    private static float Distance(PathPiece piece, Vector2 point)
    {
        var direction = (piece.To.Position - piece.From.Position) / piece.Length;
        var along = Math.Clamp(Vector2.Dot(point - piece.From.Position, direction), 0, piece.Length);
        return Vector2.Distance(point, piece.From.Position + direction * along);
    }

    private static CityGraph Merge(CityGraph source, List<PathPiece> pieces, List<Vector2> crossings)
    {
        var result = new CityGraph();
        var ends = source.Nodes.ToDictionary(n => n, n => result.AddNode(n.Position));
        var jointsOnRoad = source.Roads.ToDictionary(r => r, _ => new List<(float Along, CityNode Node)>());

        var nodes = new Dictionary<PathNode, CityNode>();
        foreach (var piece in pieces)
            result.AddPath(
                kind: piece.Kind,
                source: DataSource.OpenStreetMap,
                from: NodeAt(piece.From, piece.Kind),
                to: NodeAt(piece.To, piece.Kind));

        foreach (var position in crossings)
        {
            var road = NearestRoad(position);
            if (road.DistanceTo(position) > RoadCorridor)
                continue;
            var node = JointOn(road, position);
            if (result.Crossings.All(c => c.Node != node))
                result.Crossings.Add(new Crossing(node, DataSource.OpenStreetMap));
        }

        foreach (var road in source.Roads)
        {
            List<CityNode> stops =
                [ends[road.From], .. jointsOnRoad[road].OrderBy(j => j.Along).Select(j => j.Node), ends[road.To]];
            foreach (var (from, to) in stops.Zip(stops.Skip(1)))
                result.AddRoad(road.Street, from, to);
        }
        result.Houses.AddRange(source.Houses.Select(h => h.Copy()));
        result.LooseAddresses.AddRange(source.LooseAddresses);
        return result;

        CityNode NodeAt(PathNode node, PathKind kind)
        {
            if (nodes.TryGetValue(node, out var copy))
                return copy;
            nodes[node] = copy = result.AddNode(node.Position);
            if (node.IsAtRoad)
                result.AddPath(
                    kind: kind,
                    source: DataSource.Generated,
                    from: JointOn(NearestRoad(node.Position), node.Position),
                    to: copy);
            return copy;
        }

        RoadEdge NearestRoad(Vector2 position) => source.Roads.MinBy(r => r.DistanceTo(position))!;

        CityNode JointOn(RoadEdge road, Vector2 near)
        {
            var (along, position) = road.Project(near);
            if (along < MinRoadPiece)
                return ends[road.From];
            if (along > road.Length - MinRoadPiece)
                return ends[road.To];
            var joints = jointsOnRoad[road];
            foreach (var joint in joints)
                if (MathF.Abs(joint.Along - along) < MinRoadPiece)
                    return joint.Node;
            var node = result.AddNode(position);
            joints.Add((along, node));
            return node;
        }
    }
}
