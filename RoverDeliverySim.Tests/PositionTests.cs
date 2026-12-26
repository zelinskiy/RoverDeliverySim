using NetTopologySuite.Geometries;
using RoverDeliverySim.CityGen;
using Stride.Core.Mathematics;
using System.Globalization;
using System.Xml.Linq;
using Xunit;

namespace RoverDeliverySim.Tests;

// One GPS point must be the same place for the rover, the city on the scene, the exported map and the map tiles.
public class PositionTests
{
    private const float MaxError = 0.03f; // scene units, degE7 coordinates are 1 cm apart
    private const float MaxTileError = 0.1f; // scene units, a tile is drawn flat

    // Latitude and longitude: the origin of the scene and the edges of the city.
    public static TheoryData<double, double> Points => new()
    {
        { 51.1041661, 16.9631966 },
        { 51.1121, 16.9587 },
        { 51.1118, 16.9705 },
        { 51.1036, 16.9611 },
        { 51.1052, 16.9711 },
    };

    [Theory]
    [MemberData(nameof(Points))]
    public void MavlinkPositionSurvivesRoundTrip(double lat, double lon)
    {
        var (latE7, lonE7, _, _) = PositionUtils.StrideToMavlink(RoverAt(lat, lon));

        AssertClose(RoverAt(lat, lon), PositionUtils.MavlinkToStride(latE7, lonE7), MaxError);
        Assert.InRange(latE7, ToE7(lat) - 2, ToE7(lat) + 2);
        Assert.InRange(lonE7, ToE7(lon) - 2, ToE7(lon) + 2);
    }

    [Theory]
    [MemberData(nameof(Points))]
    public void CityStandsWhereTheRoverDrives(double lat, double lon)
    {
        var metres = PositionUtils.MetresFromGeoJson(lat: lat, lon: lon);

        AssertClose(RoverAt(lat, lon), CityBuilder.ToScene(metres, 0), MaxError);
    }

    [Theory]
    [MemberData(nameof(Points))]
    public void MissionToExportedDoorEndsAtTheDoorOnTheScene(double lat, double lon)
    {
        var door = PositionUtils.MetresFromGeoJson(lat: lat, lon: lon);

        var (exportedLat, exportedLon) = ExportDoor(door);

        AssertClose(CityBuilder.ToScene(door, 0), RoverAt(exportedLat, exportedLon), MaxError);
    }

    [Theory]
    [MemberData(nameof(Points))]
    public void MapTileShowsThePlaceWhereTheRoverIs(double lat, double lon)
    {
        foreach (var zoom in Enumerable.Range(16, 5))
        {
            // The usual web map formula, the same as in QGroundControl.
            var tiles = Math.Pow(2, zoom);
            var x = (lon + 180) / 360 * tiles;
            var y = (1 - Math.Asinh(Math.Tan(lat * Math.PI / 180)) / Math.PI) / 2 * tiles;

            var (min, max) = PositionUtils.MapTileToStride((int)x, (int)y, zoom);
            var onTile = min + (max - min) * new Vector2((float)(x - (int)x), (float)(y - (int)y));

            AssertClose(RoverAt(lat, lon), new Vector3(onTile.X, 0, onTile.Y), MaxTileError);
        }
    }

    private static Vector3 RoverAt(double lat, double lon) => PositionUtils.MavlinkToStride(ToE7(lat), ToE7(lon));

    private static int ToE7(double degrees) => (int)Math.Round(degrees * 1e7);

    private static void AssertClose(Vector3 expected, Vector3 actual, float maxError)
    {
        var error = Vector3.Distance(expected, actual);
        Assert.True(error <= maxError, $"{error:F3} m between {expected} and {actual}");
    }

    private static (double Lat, double Lon) ExportDoor(Vector2 position)
    {
        var address = new CityGen.Address(
            Street: "Test",
            StreetId: "1",
            PostalCode: "00-000",
            HouseNumber: "1",
            Kind: BuildingKind.Detached,
            Floors: 2);
        var house = new House
        {
            OsmId = 1,
            Center = position - new Vector2(0, 5),
            Footprint = [new(-5, -5), new(5, -5), new(5, 5), new(-5, 5)],
            Tags = new BuildingTags(Floors: null, IsResidential: true),
        };
        house.Addresses.Add(new HouseAddress(address, Vector2.Zero));
        var placed = new PlacedHouse(
            House: house,
            Model: 0,
            Position: house.Center,
            Front: new Vector2(0, 1),
            Width: 10,
            Depth: 10,
            Height: 6);
        var footways = new CityGraph();
        var entrance = new Entrance(footways.AddNode(position), placed, [address]);

        var path = Path.GetTempFileName();
        try
        {
            OsmExport.Write(
                path: path,
                graph: new CityGraph(),
                layout: new CityLayout(Tiles: [], Junctions: [], Houses: [placed], Problems: []),
                footways: new FootwayNetwork(footways, [entrance], []),
                area: new OperationalArea(new NetTopologySuite.Geometries.Polygon(null), []));
            var door = XDocument.Load(path).Descendants("node")
                .Single(n => n.Elements("tag").Any(t => (string?)t.Attribute("k") == "entrance"));
            return (Degrees("lat"), Degrees("lon"));

            double Degrees(string name) => double.Parse(door.Attribute(name)!.Value, CultureInfo.InvariantCulture);
        }
        finally
        {
            File.Delete(path);
        }
    }
}
