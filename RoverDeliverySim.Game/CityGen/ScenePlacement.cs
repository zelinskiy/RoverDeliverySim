using NetTopologySuite.Geometries;
using NetTopologySuite.Index.Strtree;
using NetTopologySuite.Simplify;
using Stride.Core.Diagnostics;
using Stride.Core.Mathematics;
using System;
using System.Collections.Generic;
using System.Linq;

namespace RoverDeliverySim.CityGen;

internal enum RoadTile { Straight, Crossing, End }

// Position is the centre of the tile. Direction is a unit vector along the road, local +X of the tile. The open side of
// an End tile is +X.
internal sealed record PlacedTile(RoadTile Tile, Vector2 Position, Vector2 Direction, float Length, float Width)
{
    public IReadOnlyList<Vector2> Outline
    {
        get
        {
            var along = Direction * Length / 2;
            var across = new Vector2(-Direction.Y, Direction.X) * Width / 2;
            return [Position - along - across, Position + along - across, Position + along + across, Position - along + across];
        }
    }
}

internal sealed record PlacedJunction(Vector2 Position, Junction Shape);

internal enum PlacementProblemKind
{
    HouseOnRoad,
    HousesOverlap,
    RoadsOverlap,
    RoadTooShort,
    NoRoomForCrossing,
}

// Amount is the overlapping area in square metres or the missing length in metres.
internal sealed record PlacementProblem(
    PlacementProblemKind Kind,
    Vector2 Position,
    float Amount,
    IReadOnlyList<House> Houses);

internal sealed record CityLayout(
    IReadOnlyList<PlacedTile> Tiles,
    IReadOnlyList<PlacedJunction> Junctions,
    IReadOnlyList<PlacedHouse> Houses,
    IReadOnlyList<PlacementProblem> Problems);

// Turns the graph into tiles, junctions and houses with exact positions and reports what does not fit. Houses are
// replaced by models but not moved. Everything is in metres, the scene scale is applied by CityBuilder.
internal static class ScenePlacement
{
    public const float RoadWidth = 8f; // metres, with sidewalks

    private const float CrossingLength = 4f; // metres along the road
    private const float EndLength = 8f; // metres
    private const float MinCrossingSpacing = 20f; // metres, a crossing closer than this to another one is skipped
    private const float MaxStraightening = 0.25f; // metres, smaller wiggles of a road are straightened
    private const float NoBendsNearJunction = 12f; // metres, a bend closer than this does not fit next to the junction
    private const float MinTileLength = 0.01f; // metres
    private const float MinOverlap = 0.1f; // square metres, ignores rounding
    private const float MinHouseOverlap = 2f; // square metres, neighbours with a shared wall overlap a little

    private static readonly Logger Log = GlobalLogger.GetLogger(nameof(ScenePlacement));

    // A straight part of a road between two bends. Free is what is left for tiles, distances from Begin.
    private sealed class Segment
    {
        public required Vector2 Begin { get; init; }
        public required Vector2 End { get; init; }
        public required float DistanceFromStart { get; init; }
        public float FreeFrom { get; set; }
        public float FreeTo { get; set; }
        public List<PlacedTile> Tiles { get; } = [];
        public float Length => Vector2.Distance(Begin, End);
        public Vector2 Direction => (End - Begin) / Length;

        public PlacedTile Place(RoadTile tile, float from, float to) => new(
            Tile: tile,
            Position: Begin + Direction * ((from + to) / 2),
            Direction: Direction,
            Length: to - from,
            Width: RoadWidth);
    }

    private sealed record Road(RoadChain Chain, List<Segment> Segments);

    public static CityLayout Place(CityGraph graph, IReadOnlyList<HouseModelSize> houseModels)
    {
        var roads = graph.RoadChains().Select(c => new Road(c, Straighten(c))).ToList();
        var junctions = new List<PlacedJunction>();
        var problems = new List<PlacementProblem>();

        PlaceJunctions(roads, junctions);
        PlaceBends(roads, junctions);
        var tiles = roads
            .SelectMany(r => PlaceTiles(r, graph.Crossings.Select(c => c.Node).ToHashSet(), problems))
            .ToList();
        var houses = HouseFitter.Fit(graph, houseModels).ToList();
        CheckOverlaps(tiles, junctions, houses, problems);

        foreach (var group in problems.GroupBy(p => p.Kind))
            Log.Warning($"{group.Key}: {group.Count()}");
        Log.Info($"Placed {tiles.Count} tiles and {junctions.Count} junctions and bends, {houses.Count} house models");
        return new CityLayout(tiles, junctions, houses, problems);
    }

    private static List<Segment> Straighten(RoadChain chain)
    {
        var line = new LineString(chain.Nodes.Select(n => n.Position.ToCoordinate()).ToArray());
        var points = DouglasPeuckerSimplifier.Simplify(line, MaxStraightening).Coordinates
            .Select(c => new Vector2((float)c.X, (float)c.Y))
            .ToList();
        points = points
            .Where((p, i) => i == 0 || i == points.Count - 1 || (!IsNear(p, chain.Start) && !IsNear(p, chain.End)))
            .ToList();

        var segments = new List<Segment>();
        var distance = 0f;
        foreach (var (begin, end) in points.Zip(points.Skip(1)))
        {
            var segment = new Segment { Begin = begin, End = end, DistanceFromStart = distance };
            segment.FreeTo = segment.Length;
            segments.Add(segment);
            distance += segment.Length;
        }
        return segments;

        static bool IsNear(Vector2 point, CityNode end) =>
            end.IsJunction && Vector2.Distance(point, end.Position) < NoBendsNearJunction;
    }

    private static void PlaceJunctions(List<Road> roads, List<PlacedJunction> junctions)
    {
        var ends = roads.SelectMany(r => new[]
        {
            (Node: r.Chain.Start, Segment: r.Segments[0], AtBegin: true),
            (Node: r.Chain.End, Segment: r.Segments[^1], AtBegin: false),
        });
        foreach (var node in ends.Where(e => e.Node.IsJunction).GroupBy(e => e.Node))
            junctions.Add(Join(node.Key.Position, node.Select(e => (e.Segment, e.AtBegin)).ToList()));
    }

    private static void PlaceBends(List<Road> roads, List<PlacedJunction> junctions)
    {
        foreach (var road in roads)
            foreach (var (before, after) in road.Segments.Zip(road.Segments.Skip(1)))
                junctions.Add(Join(after.Begin, [(before, false), (after, true)]));
    }

    private static PlacedJunction Join(Vector2 position, List<(Segment Segment, bool AtBegin)> roads)
    {
        var shape = JunctionBuilder.Build(roads.Select(r => DirectionAway(r.Segment, r.AtBegin)), RoadWidth);
        foreach (var (segment, atBegin) in roads)
        {
            var direction = DirectionAway(segment, atBegin);
            var setback = shape.Arms.MaxBy(a => Vector2.Dot(a.Direction, direction))!.Setback;
            if (atBegin)
                segment.FreeFrom = setback;
            else
                segment.FreeTo = segment.Length - setback;
        }
        return new PlacedJunction(position, shape);
    }

    private static Vector2 DirectionAway(Segment segment, bool atBegin) =>
        atBegin ? segment.Direction : -segment.Direction;

    private static List<PlacedTile> PlaceTiles(Road road, HashSet<CityNode> crossings, List<PlacementProblem> problems)
    {
        foreach (var s in road.Segments.Where(s => s.FreeTo < s.FreeFrom))
            problems.Add(new PlacementProblem(
                Kind: PlacementProblemKind.RoadTooShort,
                Position: (s.Begin + s.End) / 2,
                Amount: s.FreeFrom - s.FreeTo,
                Houses: []));

        var tiles = new List<PlacedTile>();
        if (road.Chain.Start.IsDeadEnd)
            tiles.Add(PlaceEnd(road.Segments[0], atBegin: true));
        if (road.Chain.End.IsDeadEnd)
            tiles.Add(PlaceEnd(road.Segments[^1], atBegin: false));

        // Distances from the start of the road.
        var crossingsAt = new List<float>();
        if (road.Chain.Start.IsJunction)
            PlaceCrossingAtJunction(road.Segments, atBegin: true);
        if (road.Chain.End.IsJunction)
            PlaceCrossingAtJunction(Enumerable.Reverse(road.Segments), atBegin: false);
        // A dead end can do without a crossing, its sidewalk goes around the end.
        if (crossingsAt.Count == 0 && road.Chain.Start.IsJunction && road.Chain.End.IsJunction)
            problems.Add(new PlacementProblem(
                Kind: PlacementProblemKind.NoRoomForCrossing,
                Position: road.Segments[0].Begin,
                Amount: CrossingLength,
                Houses: []));

        foreach (var node in road.Chain.Nodes.Where(crossings.Contains))
            PlaceCrossingAt(node.Position);

        foreach (var segment in road.Segments)
            tiles.AddRange(FillWithStraights(segment));
        return tiles;

        // Bends right after a junction may leave no room, then the crossing moves further along the road.
        void PlaceCrossingAtJunction(IEnumerable<Segment> fromJunction, bool atBegin)
        {
            var segment = fromJunction.FirstOrDefault(s => s.FreeTo - s.FreeFrom >= CrossingLength);
            if (segment is null)
                return;
            var from = atBegin ? segment.FreeFrom : segment.FreeTo - CrossingLength;
            var at = segment.DistanceFromStart + from + CrossingLength / 2;
            if (crossingsAt.Any(other => MathF.Abs(other - at) < MinCrossingSpacing))
                return;
            segment.Tiles.Add(segment.Place(RoadTile.Crossing, from, from + CrossingLength));
            crossingsAt.Add(at);
            if (atBegin)
                segment.FreeFrom += CrossingLength;
            else
                segment.FreeTo -= CrossingLength;
        }

        void PlaceCrossingAt(Vector2 position)
        {
            foreach (var segment in road.Segments)
            {
                var along = Vector2.Dot(position - segment.Begin, segment.Direction);
                var at = segment.DistanceFromStart + along;
                if (along - CrossingLength / 2 < segment.FreeFrom
                    || along + CrossingLength / 2 > segment.FreeTo
                    || crossingsAt.Any(other => MathF.Abs(other - at) < MinCrossingSpacing))
                    continue;
                segment.Tiles.Add(segment.Place(RoadTile.Crossing, along - CrossingLength / 2, along + CrossingLength / 2));
                crossingsAt.Add(at);
                return;
            }
        }
    }

    // The tile keeps its length. If the road is too short for it, it sticks out behind the dead end.
    private static PlacedTile PlaceEnd(Segment segment, bool atBegin)
    {
        var inside = Math.Clamp(segment.FreeTo - segment.FreeFrom, 0, EndLength);
        if (atBegin)
        {
            segment.FreeFrom += inside;
            return segment.Place(RoadTile.End, segment.FreeFrom - EndLength, segment.FreeFrom);
        }
        segment.FreeTo -= inside;
        var tile = segment.Place(RoadTile.End, segment.FreeTo, segment.FreeTo + EndLength);
        return tile with { Direction = -tile.Direction };
    }

    // Crossings in the middle of the segment split what is left between them.
    private static List<PlacedTile> FillWithStraights(Segment segment)
    {
        var tiles = new List<PlacedTile>(segment.Tiles);
        var from = segment.FreeFrom;
        foreach (var crossing in segment.Tiles
            .Select(t => Vector2.Dot(t.Position - segment.Begin, segment.Direction))
            .Where(at => at > segment.FreeFrom && at < segment.FreeTo)
            .Order())
        {
            AddStraight(crossing - CrossingLength / 2);
            from = crossing + CrossingLength / 2;
        }
        AddStraight(segment.FreeTo);
        return tiles;

        void AddStraight(float to)
        {
            if (to - from > MinTileLength)
                tiles.Add(segment.Place(RoadTile.Straight, from, to));
        }
    }

    private static void CheckOverlaps(
        List<PlacedTile> tiles,
        List<PlacedJunction> junctions,
        List<PlacedHouse> houses,
        List<PlacementProblem> problems)
    {
        var roads = tiles.Select(t => t.Outline.ToPolygon()).Concat(junctions.Select(OutlineOf)).ToList();
        ReportOverlaps(roads, MinOverlap, (_, _) => true, (area, position, _, _) => new PlacementProblem(
            Kind: PlacementProblemKind.RoadsOverlap,
            Position: position,
            Amount: area,
            Houses: []));

        var outlines = houses.Select(h => h.Outline.ToPolygon()).ToList();
        ReportOverlaps(outlines, MinHouseOverlap, (a, b) => houses[a].House != houses[b].House, (area, position, a, b) => new PlacementProblem(
            Kind: PlacementProblemKind.HousesOverlap,
            Position: position,
            Amount: area,
            Houses: [houses[a].House, houses[b].House]));

        var roadIndex = new STRtree<Geometry>();
        foreach (var road in roads)
            roadIndex.Insert(road.EnvelopeInternal, road);
        for (var i = 0; i < houses.Count; i++)
        {
            var area = (float)roadIndex.Query(outlines[i].EnvelopeInternal).Sum(r => r.Intersection(outlines[i]).Area);
            if (area > MinOverlap)
                problems.Add(new PlacementProblem(
                    Kind: PlacementProblemKind.HouseOnRoad,
                    Position: houses[i].Position,
                    Amount: area,
                    Houses: [houses[i].House]));
        }

        void ReportOverlaps(
            List<Geometry> shapes,
            float minArea,
            Func<int, int, bool> isRelevant,
            Func<float, Vector2, int, int, PlacementProblem> toProblem)
        {
            var index = new STRtree<int>();
            for (var i = 0; i < shapes.Count; i++)
                index.Insert(shapes[i].EnvelopeInternal, i);
            for (var i = 0; i < shapes.Count; i++)
                foreach (var other in index.Query(shapes[i].EnvelopeInternal).Where(o => o > i && isRelevant(i, o)))
                {
                    var common = shapes[i].Intersection(shapes[other]);
                    if (common.Area > minArea)
                        problems.Add(toProblem(
                            (float)common.Area,
                            new Vector2((float)common.Centroid.X, (float)common.Centroid.Y),
                            i,
                            other));
                }
        }
    }

    // The outer edges of the sidewalks go around the whole junction.
    private static Geometry OutlineOf(PlacedJunction junction) =>
        junction.Shape.Sidewalks.SelectMany(s => s.Outer).Select(p => junction.Position + p).ToPolygon();
}
