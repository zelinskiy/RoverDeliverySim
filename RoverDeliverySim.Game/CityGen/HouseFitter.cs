using NetTopologySuite.Algorithm;
using NetTopologySuite.Geometries;
using NetTopologySuite.Index.Strtree;
using NetTopologySuite.Simplify;
using Stride.Core.Mathematics;
using System;
using System.Collections.Generic;
using System.Linq;
using NtsPolygon = NetTopologySuite.Geometries.Polygon;

namespace RoverDeliverySim.CityGen;

// Size of a house model in its own units. The front of the model looks along local -Z, Width is along local X.
internal sealed record HouseModelSize(float Width, float Depth, float Height, BuildingKind Kind, int Floors);

// One house model on the map. Front is a unit vector. A long building consists of several of them.
internal sealed record PlacedHouse(
    House House,
    int Model,
    Vector2 Position,
    Vector2 Front,
    float Width,
    float Depth,
    float Height)
{
    public IReadOnlyList<Vector2> Outline
    {
        get
        {
            var across = new Vector2(-Front.Y, Front.X) * Width / 2;
            var along = Front * Depth / 2;
            return [Position - across - along, Position + across - along, Position + across + along, Position - across + along];
        }
    }
}

// Replaces a building outline by the models of the same kind with the closest size and number of floors, stretched to
// cover the outline. The front looks at the street of the address if the house is close to it, otherwise at the nearest
// path or road.
internal static class HouseFitter
{
    public const float ModelUnit = 8f; // metres in one unit of a kenney house, a typical one becomes 10 x 8 m

    private const double PanelSectionLength = 16; // metres
    private const double HouseLength = 12; // metres
    private const double MaxStretch = 1.5; // longer buildings are cut into several parts
    private const double MinFill = 0.75; // share of the bounding rectangle, less than this is not a rectangular building
    private const double MaxSimpleArea = 150; // square metres, smaller buildings are never cut because of their shape
    private const double MinPartArea = 25; // square metres, a cut must not leave less
    private const float MinNotchSine = 0.3f; // inner corners flatter than this are not where two wings meet
    private const float CutWidth = 0.01f; // metres
    private const double MaxStreetDistance = 18; // metres from the wall to the middle of the road, the front row of houses
    private const float FrontClearance = 1f; // metres

    public static IEnumerable<PlacedHouse> Fit(CityGraph graph, IReadOnlyList<HouseModelSize> models)
    {
        var outlines = graph.Houses.ToDictionary(h => h, h => h.Outline());
        var walls = new STRtree<Geometry>();
        foreach (var outline in outlines.Values)
            walls.Insert(outline.EnvelopeInternal, outline);
        walls.Build();

        foreach (var (house, outline) in outlines)
        {
            var isNearStreet = IsNearStreet(house, outline, graph);
            List<CityEdge> toFace = isNearStreet
                ? [.. graph.Roads.Where(r => r.Street.Id == house.Addresses[0].Address.StreetId)]
                : [.. graph.Roads, .. graph.Paths];
            var partLength = house.Kind == BuildingKind.Panel ? PanelSectionLength : HouseLength;
            foreach (var corners in Polygons(outline).SelectMany(p => Cut(p, partLength)))
                yield return Choose(
                    house: house,
                    corners: corners,
                    toFace: toFace,
                    isNearStreet: isNearStreet,
                    walls: walls,
                    models: models);
        }
    }

    // Corners of the rectangles that together cover the shape.
    private static IEnumerable<List<Vector2>> Cut(NtsPolygon shape, double partLength)
    {
        var rectangle = MinimumAreaRectangle.GetMinimumRectangle(shape);
        if (shape.Area < MinFill * rectangle.Area && shape.Area >= MaxSimpleArea && CutAtNotch(shape) is { } pieces)
            return pieces.SelectMany(p => Cut(p, partLength));

        var c = rectangle.Coordinates.Select(ToVector).ToList();
        var (start, side, end) = Vector2.Distance(c[0], c[1]) >= Vector2.Distance(c[1], c[2])
            ? (c[0], c[3], c[1])
            : (c[1], c[0], c[2]);
        var columns = PartCount(start, end);
        var rows = PartCount(start, side);
        var along = (end - start) / columns;
        var across = (side - start) / rows;
        return
            from column in Enumerable.Range(0, columns)
            from row in Enumerable.Range(0, rows)
            let corner = start + along * column + across * row
            select new List<Vector2> { corner, corner + along, corner + along + across, corner + across };

        int PartCount(Vector2 a, Vector2 b)
        {
            var length = Vector2.Distance(a, b);
            return length <= partLength * MaxStretch ? 1 : (int)Math.Round(length / partLength);
        }
    }

    // Buildings of several wings are cut where one wing meets another: an edge that ends in an inner corner is continued
    // through the building. The shortest such cut is taken.
    private static List<NtsPolygon>? CutAtNotch(NtsPolygon shape)
    {
        var ring = shape.ExteriorRing.Coordinates[..^1].Select(ToVector).ToList();
        var turn = shape.Shell.IsCCW ? 1 : -1;
        List<NtsPolygon>? best = null;
        var bestLength = double.MaxValue;
        for (var i = 0; i < ring.Count; i++)
        {
            var corner = ring[i];
            var before = Vector2.Normalize(corner - ring[(i + ring.Count - 1) % ring.Count]);
            var after = Vector2.Normalize(corner - ring[(i + 1) % ring.Count]);
            var isInner = turn * (before.Y * after.X - before.X * after.Y) < -MinNotchSine;
            if (!isInner)
                continue;
            foreach (var direction in new[] { before, after })
            {
                var chord = shape.PiecesInside(corner, corner + direction * (float)shape.Length)
                    .OrderBy(p => Vector2.Distance(p.Begin, corner))
                    .FirstOrDefault();
                var length = Vector2.Distance(chord.Begin, chord.End);
                if (length >= bestLength || length < CutWidth)
                    continue;
                var line = new LineString([corner.ToCoordinate(), (chord.End + direction * CutWidth).ToCoordinate()]);
                // Simplifying removes the tiny edges that the cut leaves at its ends.
                var pieces = Polygons(shape.Difference(line.Buffer(CutWidth)))
                    .SelectMany(p => Polygons(TopologyPreservingSimplifier.Simplify(p, CutWidth * 5)))
                    .ToList();
                if (pieces.Count < 2 || pieces.Any(p => p.Area < MinPartArea))
                    continue;
                (best, bestLength) = (pieces, length);
            }
        }
        return best;
    }

    private static PlacedHouse Choose(
        House house,
        List<Vector2> corners,
        List<CityEdge> toFace,
        bool isNearStreet,
        STRtree<Geometry> walls,
        IReadOnlyList<HouseModelSize> models)
    {
        var center = (corners[0] + corners[2]) / 2;
        var sideA = corners[1] - corners[0];
        var sideB = corners[2] - corners[1];
        var towards = DirectionToNearest(center, toFace);

        (Vector2 Front, Vector2 Side)[] options = [(sideA, sideB), (-sideA, sideB), (sideB, sideA), (-sideB, sideA)];
        var (front, side) = options
            .OrderBy(o => FacesWall(o.Front))
            // Away from the street the houses of a row look sideways, also the last one.
            .ThenBy(o => !isNearStreet && FacesWall(-o.Front))
            .ThenByDescending(o => Vector2.Dot(Vector2.Normalize(o.Front), towards))
            .First();

        var (width, depth) = (side.Length(), front.Length());
        var model = Enumerable.Range(0, models.Count)
            .Where(i => models[i].Kind == house.Kind)
            .MinBy(i => Stretch(width, models[i].Width * ModelUnit)
                + Stretch(depth, models[i].Depth * ModelUnit)
                + Stretch(DrawnFloors(i), models[i].Floors));
        return new PlacedHouse(
            House: house,
            Model: model,
            Position: center,
            Front: Vector2.Normalize(front),
            Width: width,
            Depth: depth,
            Height: models[model].Height * ModelUnit * DrawnFloors(model) / models[model].Floors);

        // The next part of the same building or another house stands there.
        bool FacesWall(Vector2 direction)
        {
            var point = new NetTopologySuite.Geometries.Point(
                (center + direction / 2 + Vector2.Normalize(direction) * FrontClearance).ToCoordinate());
            return walls.Query(point.EnvelopeInternal).Any(w => w.Contains(point));
        }

        // Panel buildings are not drawn taller than their model for now.
        int DrawnFloors(int i) => house.Kind == BuildingKind.Panel
            ? Math.Min(house.Floors, models[i].Floors)
            : house.Floors;

        static float Stretch(float size, float modelSize)
        {
            var ratio = MathF.Log(size / modelSize);
            return ratio * ratio;
        }
    }

    private static bool IsNearStreet(House house, Geometry outline, CityGraph graph) => graph.Roads
        .Where(r => r.Street.Id == house.Addresses[0].Address.StreetId)
        .Any(r => outline.IsWithinDistance(ToLine(r), MaxStreetDistance));

    private static Vector2 DirectionToNearest(Vector2 center, IEnumerable<CityEdge> edges) =>
        edges.MinBy(e => e.DistanceTo(center))!.Project(center).Position - center;

    private static LineString ToLine(CityEdge edge) =>
        new([edge.From.Position.ToCoordinate(), edge.To.Position.ToCoordinate()]);

    private static IEnumerable<NtsPolygon> Polygons(Geometry shape) =>
        Enumerable.Range(0, shape.NumGeometries).Select(shape.GetGeometryN).OfType<NtsPolygon>();

    private static Vector2 ToVector(Coordinate c) => new((float)c.X, (float)c.Y);
}
