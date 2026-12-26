using NetTopologySuite.Geometries;
using Stride.Core.Mathematics;
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using NtsPolygon = NetTopologySuite.Geometries.Polygon;

namespace RoverDeliverySim.CityGen;

// A pharmacy is an address point of the map, deliveries start there.
internal sealed record PharmacyAddress(string Street, string HouseNumber);

// The part of the source map the simulator actually uses. Everything outside is cut off.
// See CityGen/README.md for how it must be built.
internal sealed class OperationalArea
{
    // Metres, same axes as CityGraph.
    public NtsPolygon Polygon { get; }

    public IReadOnlyList<PharmacyAddress> Pharmacies { get; }

    public OperationalArea(NtsPolygon polygon, IReadOnlyList<PharmacyAddress> pharmacies)
    {
        Polygon = polygon;
        Pharmacies = pharmacies;
    }

    // Reads the same operational_area.txt that Utils/FetchGisData.cs uses. The format is described in the file itself.
    public static OperationalArea Load(string path)
    {
        var ring = new List<Coordinate>();
        var pharmacies = new List<PharmacyAddress>();
        foreach (var raw in File.ReadLines(path))
        {
            var line = raw.Trim();
            if (line.Length == 0 || line[0] == '#')
                continue;
            if (line.Split(':', 2, StringSplitOptions.TrimEntries) is [var key, var value])
            {
                var split = value.LastIndexOf(' ');
                if (key != "pharmacy" || split < 0)
                    throw new InvalidDataException($"{path}: expected 'pharmacy: <street> <house number>', got '{line}'");
                pharmacies.Add(new PharmacyAddress(value[..split].Trim(), value[(split + 1)..]));
                continue;
            }
            var parts = line.Split([' ', '\t', ',', ';'], StringSplitOptions.RemoveEmptyEntries);
            if (parts.Length != 2
                || !double.TryParse(parts[0], NumberStyles.Float, CultureInfo.InvariantCulture, out var lat)
                || !double.TryParse(parts[1], NumberStyles.Float, CultureInfo.InvariantCulture, out var lon))
                throw new InvalidDataException($"{path}: expected '<lat> <lon>', got '{line}'");
            var metres = PositionUtils.MetresFromGeoJson(lat: lat, lon: lon);
            ring.Add(new Coordinate(metres.X, metres.Y));
        }

        if (ring.Count < 3)
            throw new InvalidDataException($"{path}: an operational area needs at least 3 vertices");
        ring.Add(ring[0].Copy());
        return new OperationalArea(new NtsPolygon(new LinearRing(ring.ToArray())), pharmacies);
    }

    public bool Contains(Vector2 point) => Polygon.Covers(new NetTopologySuite.Geometries.Point(point.X, point.Y));
}

internal static class AreaGeometry
{
    private const float MinPieceLength = 0.01f; // metres

    // The area may be concave or have holes, so one line can be inside it several times.
    public static List<(Vector2 Begin, Vector2 End)> PiecesInside(this Geometry area, Vector2 from, Vector2 to)
    {
        var inside = area.Intersection(new LineString([from.ToCoordinate(), to.ToCoordinate()]));
        return Enumerable.Range(0, inside.NumGeometries)
            .Select(inside.GetGeometryN)
            .OfType<LineString>()
            .Where(line => line.Length > MinPieceLength)
            .Select(line => (ToVector(line.StartPoint.Coordinate), ToVector(line.EndPoint.Coordinate)))
            .ToList();
    }

    public static Coordinate ToCoordinate(this Vector2 v) => new(v.X, v.Y);

    public static Geometry ToPolygon(this IEnumerable<Vector2> corners)
    {
        var ring = corners.Select(c => c.ToCoordinate()).ToList();
        ring.Add(ring[0].Copy());
        // Buffer(0) repairs outlines that touch themselves.
        return new NtsPolygon(new LinearRing(ring.ToArray())).Buffer(0);
    }

    private static Vector2 ToVector(Coordinate c) => new((float)c.X, (float)c.Y);
}
