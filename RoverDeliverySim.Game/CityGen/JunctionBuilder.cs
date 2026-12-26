using Stride.Core.Mathematics;
using System;
using System.Collections.Generic;
using System.Linq;

namespace RoverDeliverySim.CityGen;

// Where one road leaves the junction. Direction is a unit vector away from the centre, the road tiles start at Setback
// metres from the centre.
internal sealed record JunctionArm(Vector2 Direction, float Setback);

// A flat strip that joins the matching strips of two neighbouring arms. Both edges run from one arm to the other and
// have the same number of points: 2, or 3 where the strip goes around an outer corner.
internal sealed record JunctionStrip(IReadOnlyList<Vector2> Outer, IReadOnlyList<Vector2> Inner)
{
    public IEnumerable<Vector2> CenterLine => Outer.Zip(Inner, (a, b) => (a + b) / 2);
}

// All positions are metres relative to the centre of the junction.
internal sealed record Junction(
    IReadOnlyList<JunctionArm> Arms,
    IReadOnlyList<JunctionStrip> Sidewalks,
    IReadOnlyList<JunctionStrip> Gutters,
    IReadOnlyList<Vector2> Asphalt);

// Builds the place where two or more roads meet at any angles: the roads stop short of the centre, the ends of
// neighbouring sidewalks are joined by straight pieces, the middle is filled with asphalt.
internal static class JunctionBuilder
{
    // Profile of the kenney road tile, fractions of the road width from the centre line.
    private const float SidewalkOuterEdge = 0.5f;
    private const float SidewalkInnerEdge = 0.4f;
    private const float GutterInnerEdge = 0.3f;

    // Extra room before the roads start, so that the corners of a junction are cut and not sharp.
    private const float CornerCut = 1f; // metres

    public static Junction Build(IEnumerable<Vector2> directions, float roadWidth)
    {
        var sorted = directions.Select(Vector2.Normalize).OrderBy(d => MathF.Atan2(d.Y, d.X)).ToList();
        if (sorted.Count < 2)
            throw new ArgumentException("A junction needs at least two roads", nameof(directions));

        // gaps[i] is the angle from road i to the next one.
        var gaps = sorted.Select((d, i) => AngleBetween(d, sorted[(i + 1) % sorted.Count])).ToList();
        var cut = sorted.Count > 2 ? CornerCut : 0;
        var arms = sorted
            .Select((d, i) => new JunctionArm(
                d,
                cut + MathF.Max(ClearDistance(gaps[i]), ClearDistance(gaps[(i + gaps.Count - 1) % gaps.Count]))))
            .ToList();

        var corners = arms.Select((arm, i) => (From: arm, To: arms[(i + 1) % arms.Count], Gap: gaps[i])).ToList();
        return new Junction(
            Arms: arms,
            Sidewalks: corners.Select(c => Strip(c, SidewalkOuterEdge, SidewalkInnerEdge)).ToList(),
            Gutters: corners.Select(c => Strip(c, SidewalkInnerEdge, GutterInnerEdge)).ToList(),
            Asphalt: corners.SelectMany(c => Edge(c, GutterInnerEdge)).ToList());

        // Closer to the centre than this the outer edges of two roads overlap.
        float ClearDistance(float gap) =>
            gap < MathF.PI ? SidewalkOuterEdge * roadWidth / MathF.Tan(gap / 2) : 0;

        JunctionStrip Strip((JunctionArm From, JunctionArm To, float Gap) corner, float outer, float inner) =>
            new(Edge(corner, outer), Edge(corner, inner));

        // The line that keeps the given distance from the centre line on both roads.
        List<Vector2> Edge((JunctionArm From, JunctionArm To, float Gap) corner, float fraction)
        {
            var (from, to, gap) = corner;
            var offset = fraction * roadWidth;
            var begin = from.Direction * from.Setback + Left(from.Direction) * offset;
            var end = to.Direction * to.Setback - Left(to.Direction) * offset;
            if (gap <= MathF.PI)
                return [begin, end];

            // A straight piece would cut through the asphalt here, go around the corner.
            var bend = (gap - MathF.PI) / 2;
            var towardsCorner = Rotate(from.Direction, gap / 2);
            return [begin, towardsCorner * (offset / MathF.Cos(bend)), end];
        }
    }

    // Counted in the direction of growing atan2, 0 to 2 pi.
    private static float AngleBetween(Vector2 a, Vector2 b)
    {
        var angle = MathF.Atan2(b.Y, b.X) - MathF.Atan2(a.Y, a.X);
        return angle < 0 ? angle + MathF.Tau : angle;
    }

    private static Vector2 Left(Vector2 d) => new(-d.Y, d.X);

    private static Vector2 Rotate(Vector2 d, float angle)
    {
        var (sin, cos) = MathF.SinCos(angle);
        return new Vector2(d.X * cos - d.Y * sin, d.X * sin + d.Y * cos);
    }
}
