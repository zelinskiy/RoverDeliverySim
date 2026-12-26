using NetTopologySuite.Geometries;
using NetTopologySuite.Index.Strtree;
using NetTopologySuite.Operation.Distance;
using NetTopologySuite.Operation.Union;
using Stride.Core.Diagnostics;
using Stride.Core.Mathematics;
using System;
using System.Collections.Generic;
using System.Linq;

namespace RoverDeliverySim.CityGen;

// Where the rover may go on a road tile. The tile is 1 x 1, X runs along the road, the origin is in the centre.
internal sealed record MarkupLine(PathKind Kind, Vector2 Begin, Vector2 End);

// The door of a house part, the end of a delivery. Several addresses may share it.
internal sealed record Entrance(CityNode Node, PlacedHouse House, IReadOnlyList<Address> Addresses);

// Graph has only paths: everything the rover may drive on, down to the doors.
internal sealed record FootwayNetwork(CityGraph Graph, IReadOnlyList<Entrance> Entrances, IReadOnlyList<Entrance> Unreachable);

// Builds one connected footway network: sidewalks and crossings from the markup of the placed road tiles, driveways and
// footpaths from OpenStreetMap, and a link to the door of every address. No address is dropped.
internal static class CityRepair
{
    private const float JointDistance = 0.1f; // metres, line ends closer than this are one point
    private const float MinPiece = 0.5f; // metres, a link that ends closer than this to the end of a line ends there
    private const float MaxConnectorLength = 15f; // metres, from an OpenStreetMap path to the sidewalk
    private const float MaxDetour = 2f; // a path led around a house may become this many times longer
    private const float MaxExtraDetour = 20f; // metres, on top of that
    private const float MaxAccessLength = 150f; // metres, from a door to the network
    private const float CornerDistance = 0.5f; // metres, how close a link goes around the corner of a house
    private const float AsphaltShare = 0.8f; // of the road width, the rest is sidewalks
    private const double Clearance = 0.2; // metres, a path may cut this deep into the rectangle of a house

    private static readonly Logger Log = GlobalLogger.GetLogger(nameof(CityRepair));

    private sealed record Line(PathKind Kind, DataSource Source, int From, int To);

    private sealed class Network
    {
        private readonly Dictionary<(int X, int Y), List<int>> cells = [];

        public List<Vector2> Points { get; } = [];
        public List<Line> Lines { get; set; } = [];

        public int PointAt(Vector2 position)
        {
            var (x, y) = ((int)MathF.Floor(position.X / JointDistance), (int)MathF.Floor(position.Y / JointDistance));
            for (var i = x - 1; i <= x + 1; i++)
                for (var j = y - 1; j <= y + 1; j++)
                    if (cells.TryGetValue((i, j), out var known))
                        foreach (var point in known)
                            if (Vector2.Distance(Points[point], position) < JointDistance)
                                return point;
            Points.Add(position);
            if (!cells.TryGetValue((x, y), out var cell))
                cells[(x, y)] = cell = [];
            cell.Add(Points.Count - 1);
            return Points.Count - 1;
        }

        public void Add(PathKind kind, DataSource source, Vector2 from, Vector2 to) =>
            Add(new Line(kind, source, PointAt(from), PointAt(to)));

        public void Add(Line line)
        {
            if (line.From != line.To)
                Lines.Add(line);
        }

        public Vector2 Nearest(Line line, Vector2 point)
        {
            var (from, to) = (Points[line.From], Points[line.To]);
            var direction = to - from;
            var along = Math.Clamp(Vector2.Dot(point - from, direction) / direction.LengthSquared(), 0, 1);
            return from + direction * along;
        }

        public Line LineAt(Vector2 position, Func<Line, bool> isAllowed) =>
            Lines.Where(isAllowed).MinBy(l => Vector2.DistanceSquared(Nearest(l, position), position))!;

        // Splits the line at the given position on it.
        public int Split(Line line, Vector2 position)
        {
            if (Vector2.Distance(Points[line.From], position) < MinPiece)
                return line.From;
            if (Vector2.Distance(Points[line.To], position) < MinPiece)
                return line.To;
            var middle = PointAt(position);
            Lines.Remove(line);
            Add(line with { To = middle });
            Add(line with { From = middle });
            return middle;
        }

        // Point indices of each connected part.
        public List<HashSet<int>> Parts()
        {
            var neighbours = Lines
                .SelectMany(l => new[] { (l.From, l.To), (From: l.To, To: l.From) })
                .ToLookup(l => l.From, l => l.To);
            var parts = new List<HashSet<int>>();
            var visited = new HashSet<int>();
            foreach (var start in neighbours.Select(n => n.Key))
            {
                if (!visited.Add(start))
                    continue;
                var part = new HashSet<int> { start };
                var stack = new Stack<int>([start]);
                while (stack.TryPop(out var point))
                    foreach (var next in neighbours[point])
                        if (visited.Add(next))
                        {
                            part.Add(next);
                            stack.Push(next);
                        }
                parts.Add(part);
            }
            return parts;
        }

        public float Length(IEnumerable<Line> lines) => lines.Sum(l => Vector2.Distance(Points[l.From], Points[l.To]));
    }

    // Things that a link must go around.
    private sealed class Obstacles
    {
        private readonly STRtree<Geometry> index = new();

        public Obstacles(IEnumerable<Geometry> shapes)
        {
            foreach (var shape in shapes)
                index.Insert(shape.EnvelopeInternal, shape);
            index.Build();
        }

        public bool Block(Vector2 from, Vector2 to)
        {
            var line = new LineString([from.ToCoordinate(), to.ToCoordinate()]);
            return index.Query(line.EnvelopeInternal).Any(o => o.Intersects(line));
        }

        // A point inside an obstacle is moved to the nearest place next to it.
        public Vector2 MoveOut(Vector2 position)
        {
            var point = new NetTopologySuite.Geometries.Point(position.ToCoordinate());
            if (index.Query(point.EnvelopeInternal).FirstOrDefault(o => o.Covers(point)) is not { } obstacle)
                return position;
            var nearest = DistanceOp.NearestPoints(obstacle.Buffer(CornerDistance).Boundary, point)[0];
            return new Vector2((float)nearest.X, (float)nearest.Y);
        }
    }

    public static FootwayNetwork Repair(
        CityGraph graph,
        CityLayout layout,
        OperationalArea area,
        IReadOnlyDictionary<RoadTile, IReadOnlyList<MarkupLine>> markup)
    {
        // The parts of one building are merged, there must be no gap between them.
        var houseShapes = layout.Houses
            .GroupBy(h => h.House)
            .Select(g => UnaryUnionOp.Union(g.Select(h => h.Outline.ToPolygon().Buffer(Clearance)).ToList()))
            .Select(shape => shape.Buffer(-2 * Clearance))
            .ToList();
        var houses = new Obstacles(houseShapes);
        var housesAndRoads = new Obstacles(houseShapes
            .Concat(layout.Tiles.Select(t => AsphaltOf(t).Outline.ToPolygon()))
            .Concat(layout.Junctions.Select(j => j.Shape.Asphalt.Select(p => p + j.Position).ToPolygon())));

        var network = new Network();
        AddSidewalks(network, layout, markup);
        var corners = layout.Houses.SelectMany(CornersAround).ToList();
        AddOsmPaths(network, graph, corners, houses, housesAndRoads);
        KeepMainPart(network);

        var doors = LinkDoors(network, graph, layout, corners, housesAndRoads);
        return ToResult(network, doors, area);
    }

    private static void AddSidewalks(
        Network network,
        CityLayout layout,
        IReadOnlyDictionary<RoadTile, IReadOnlyList<MarkupLine>> markup)
    {
        foreach (var tile in layout.Tiles)
            foreach (var line in markup[tile.Tile])
                network.Add(line.Kind, DataSource.Generated, OnMap(tile, line.Begin), OnMap(tile, line.End));

        foreach (var (position, shape) in layout.Junctions)
            foreach (var line in shape.Sidewalks.Select(s => s.CenterLine.ToList()))
                foreach (var (from, to) in line.Zip(line.Skip(1)))
                    network.Add(PathKind.Sidewalk, DataSource.Generated, position + from, position + to);

        static Vector2 OnMap(PlacedTile tile, Vector2 point) => tile.Position
            + tile.Direction * (point.X * tile.Length)
            + new Vector2(-tile.Direction.Y, tile.Direction.X) * (point.Y * tile.Width);
    }

    // House models are a bit larger than the real houses, so some paths run into them. Such a path is led around the
    // house. OsmOverlay joins the paths to the centre line of the road, here they are joined to the sidewalk instead.
    private static void AddOsmPaths(
        Network network,
        CityGraph graph,
        List<Vector2> corners,
        Obstacles houses,
        Obstacles housesAndRoads)
    {
        var (moved, rerouted, dropped) = (new Dictionary<CityNode, Vector2>(), 0f, 0f);
        foreach (var path in graph.Paths.Where(p => p.Source == DataSource.OpenStreetMap))
        {
            var (from, to) = (OutsideHouses(path.From), OutsideHouses(path.To));
            if (!houses.Block(from, to))
            {
                network.Add(path.Kind, path.Source, from, to);
                continue;
            }
            var way = FindWay(
                from: from,
                corners: corners,
                obstacles: housesAndRoads,
                maxLength: path.Length * MaxDetour + MaxExtraDetour,
                finish: (point, _) => housesAndRoads.Block(point, to) ? null : to);
            if (way is null)
            {
                dropped += path.Length;
                Log.Info($"No way around the houses for a path of {path.Length:F0} m at {path.From.Position}");
                continue;
            }
            rerouted += path.Length;
            foreach (var (a, b) in way.Zip(way.Skip(1)))
                network.Add(path.Kind, path.Source, a, b);
        }

        foreach (var connector in graph.Paths.Where(p => p.Source == DataSource.Generated))
        {
            var end = OutsideHouses(connector.To);
            if (NearestVisible(
                    network: network,
                    from: end,
                    obstacles: housesAndRoads,
                    isAllowed: l => l.Kind == PathKind.Sidewalk,
                    maxDistance: MaxConnectorLength) is var (sidewalk, to))
                network.Add(new Line(
                    Kind: connector.Kind,
                    Source: DataSource.Generated,
                    From: network.PointAt(end),
                    To: network.Split(sidewalk, to)));
        }
        Log.Info($"OpenStreetMap paths that run into houses: {rerouted:F0} m led around, {dropped:F0} m dropped");

        Vector2 OutsideHouses(CityNode node)
        {
            if (!moved.TryGetValue(node, out var position))
                moved[node] = position = houses.MoveOut(node.Position);
            return position;
        }
    }

    private static void KeepMainPart(Network network)
    {
        var parts = network.Parts();
        var main = parts.MaxBy(p => p.Count)!;
        var other = network.Lines.Where(l => !main.Contains(l.From)).ToList();
        if (other.Any(l => l.Kind is PathKind.Sidewalk or PathKind.Crossing))
            Log.Warning("Some sidewalks are not connected to the others and are dropped");
        if (other.Count > 0)
            Log.Info($"Not connected to the sidewalks: {network.Length(other):F0} m of paths dropped");
        network.Lines = network.Lines.Where(l => main.Contains(l.From)).ToList();
    }

    private static List<(int Point, PlacedHouse House, List<Address> Addresses)> LinkDoors(
        Network network,
        CityGraph graph,
        CityLayout layout,
        List<Vector2> corners,
        Obstacles obstacles)
    {
        var addressesOf = graph.Houses.ToDictionary(
            h => h,
            h => h.Addresses.Select(a => new AddressPoint(a.Address, h.Center + a.Offset)).ToList());
        foreach (var loose in graph.LooseAddresses)
        {
            var sameStreet = layout.Houses
                .Where(h => h.House.Addresses[0].Address.StreetId == loose.Address.StreetId)
                .ToList();
            var heir = (sameStreet.Count > 0 ? sameStreet : layout.Houses).MinBy(h => DistanceTo(h, loose.Position))!;
            var address = loose.Address with { Kind = heir.House.Kind, Floors = heir.House.Floors };
            addressesOf[heir.House].Add(loose with { Address = address });
            Log.Info($"{loose.Address} has no house, given to {heir.House}, {DistanceTo(heir, loose.Position):F0} m away");
        }

        var parts = layout.Houses.ToLookup(h => h.House);
        var result = new List<(int, PlacedHouse, List<Address>)>();
        foreach (var (house, addresses) in addressesOf)
        {
            // Another side is taken only if there is no way to any front.
            var doors = FindWays(p => [FrontDoor(p)]);
            if (doors.Count == 0)
                doors = FindWays(OtherDoors);
            if (doors.Count == 0)
            {
                var part = parts[house].First();
                result.Add((network.PointAt(FrontDoor(part)), part, addresses.Select(a => a.Address).ToList()));
                continue;
            }

            // A long building has many doors, an address takes the one nearest to it and to the street.
            foreach (var group in addresses.GroupBy(a =>
                doors.MinBy(d => Vector2.Distance(d.Way[0], a.Position) + LengthOf(d.Way))))
            {
                var points = group.Key.Way.SkipLast(1).Select(network.PointAt).ToList();
                points.Add(network.Split(network.LineAt(group.Key.Way[^1], IsDestination), group.Key.Way[^1]));
                foreach (var (from, to) in points.Zip(points.Skip(1)))
                    network.Add(new Line(PathKind.Access, DataSource.Generated, from, to));
                result.Add((points[0], group.Key.Part, group.Select(a => a.Address).ToList()));
            }

            List<(PlacedHouse Part, List<Vector2> Way)> FindWays(Func<PlacedHouse, Vector2[]> doorsOf) => parts[house]
                .SelectMany(part => doorsOf(part).Select(door => (Part: part, Way: WayFrom(door)!)))
                .Where(d => d.Way is not null)
                .ToList();
        }
        return result;

        List<Vector2>? WayFrom(Vector2 door) => FindWay(
            from: door,
            corners: corners,
            obstacles: obstacles,
            maxLength: MaxAccessLength,
            finish: (point, maxDistance) => NearestVisible(
                network: network,
                from: point,
                obstacles: obstacles,
                isAllowed: IsDestination,
                maxDistance: maxDistance)?.To);
    }

    // Links end on real paths, not on a zebra and not on other links.
    private static bool IsDestination(Line line) => line.Kind is not (PathKind.Crossing or PathKind.Access);

    private static float LengthOf(List<Vector2> way) => way.Zip(way.Skip(1), Vector2.Distance).Sum();

    // The shortest way around the corners of houses. Finish gives the end of the way if it can be reached in a straight
    // line from the given point and is not farther than the given distance.
    private static List<Vector2>? FindWay(
        Vector2 from,
        List<Vector2> corners,
        Obstacles obstacles,
        float maxLength,
        Func<Vector2, float, Vector2?> finish)
    {
        List<Vector2>? best = null;
        var bestLength = maxLength;
        var visited = new HashSet<Vector2>();
        var queue = new PriorityQueue<List<Vector2>, float>();
        queue.Enqueue([from], 0);
        while (queue.TryDequeue(out var way, out var length) && length < bestLength)
        {
            var point = way[^1];
            if (!visited.Add(point))
                continue;
            if (finish(point, bestLength - length) is { } end
                && length + Vector2.Distance(point, end) is var total
                && total < bestLength)
                (best, bestLength) = ([.. way, end], total);
            foreach (var corner in corners)
            {
                var next = length + Vector2.Distance(point, corner);
                if (next < bestLength && !visited.Contains(corner) && !obstacles.Block(point, corner))
                    queue.Enqueue([.. way, corner], next);
            }
        }
        return best;
    }

    // The nearest place of the network that can be reached in a straight line.
    private static (Line Line, Vector2 To)? NearestVisible(
        Network network,
        Vector2 from,
        Obstacles obstacles,
        Func<Line, bool> isAllowed,
        float maxDistance)
    {
        foreach (var (line, to) in network.Lines
            .Where(isAllowed)
            .Select(l => (Line: l, To: network.Nearest(l, from)))
            .Where(c => Vector2.Distance(c.To, from) < maxDistance)
            .OrderBy(c => Vector2.Distance(c.To, from)))
            if (!obstacles.Block(from, to))
                return (line, to);
        return null;
    }

    private static FootwayNetwork ToResult(
        Network network,
        List<(int Point, PlacedHouse House, List<Address> Addresses)> doors,
        OperationalArea area)
    {
        var graph = new CityGraph();
        var nodes = new Dictionary<int, CityNode>();
        foreach (var line in network.Lines)
            graph.AddPath(kind: line.Kind, source: line.Source, from: NodeAt(line.From), to: NodeAt(line.To));
        var entrances = doors.Select(d => new Entrance(NodeAt(d.Point), d.House, d.Addresses)).ToList();

        var components = graph.Components();
        var reachable = new HashSet<CityNode>();
        foreach (var pharmacy in area.Pharmacies)
        {
            var start = entrances.FirstOrDefault(e => e.Addresses.Any(a =>
                a.Street == pharmacy.Street && a.HouseNumber == pharmacy.HouseNumber));
            if (start is null)
                Log.Warning($"Pharmacy {pharmacy.Street} {pharmacy.HouseNumber} is not on the map");
            else
                reachable.UnionWith(components.First(c => c.Contains(start.Node)));
        }
        var unreachable = entrances.Where(e => !reachable.Contains(e.Node)).ToList();
        foreach (var entrance in unreachable)
            Log.Warning($"No way from a pharmacy to {string.Join(", ", entrance.Addresses)}");

        Log.Info($"Footways: {graph.Paths.Sum(p => p.Length):F0} m, {entrances.Sum(e => e.Addresses.Count)} addresses at " +
            $"{entrances.Count} doors, {unreachable.Count} doors cannot be reached");
        return new FootwayNetwork(graph, entrances, unreachable);

        CityNode NodeAt(int point)
        {
            if (!nodes.TryGetValue(point, out var node))
                nodes[point] = node = graph.AddNode(network.Points[point]);
            return node;
        }
    }

    private static Vector2 FrontDoor(PlacedHouse house) => house.Position + house.Front * (house.Depth / 2);

    private static Vector2[] OtherDoors(PlacedHouse house)
    {
        var side = new Vector2(-house.Front.Y, house.Front.X) * (house.Width / 2);
        return [house.Position + side, house.Position - side, house.Position - house.Front * (house.Depth / 2)];
    }

    private static IEnumerable<Vector2> CornersAround(PlacedHouse house) => (house with
    {
        Width = house.Width + 2 * CornerDistance,
        Depth = house.Depth + 2 * CornerDistance,
    }).Outline;

    private static PlacedTile AsphaltOf(PlacedTile tile)
    {
        var asphalt = tile with { Width = tile.Width * AsphaltShare };
        if (tile.Tile != RoadTile.End)
            return asphalt;
        // The sidewalk goes around the closed end.
        var sidewalk = tile.Length * (1 - AsphaltShare) / 2;
        return asphalt with { Length = tile.Length - sidewalk, Position = tile.Position + tile.Direction * (sidewalk / 2) };
    }

    private static float DistanceTo(PlacedHouse house, Vector2 point) =>
        (float)house.Outline.ToPolygon().Distance(new NetTopologySuite.Geometries.Point(point.ToCoordinate()));
}
