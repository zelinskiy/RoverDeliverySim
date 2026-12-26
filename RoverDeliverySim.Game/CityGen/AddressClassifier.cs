using NetTopologySuite.Geometries;
using NetTopologySuite.Index.Strtree;
using Stride.Core.Diagnostics;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

namespace RoverDeliverySim.CityGen;

// Sets the kind and the number of floors of every address that has a house. The kind follows from the map: a large
// building is a panel block, a smaller one is a row house if it shares a wall with another house and detached if not.
internal static class AddressClassifier
{
    public const int DefaultFloors = 2;

    private const int DefaultPanelFloors = 4;
    private const double MinPanelArea = 300; // square metres, on the map of Muchobor nothing is between 254 and 351
    private const double WallGap = 0.5; // metres, outlines of touching houses do not match exactly
    private const double MinSharedWall = 3; // metres, less is only a touching corner

    private static readonly Logger Log = GlobalLogger.GetLogger(nameof(AddressClassifier));

    public static void Classify(IReadOnlyList<House> houses)
    {
        var outlines = houses.Select(h => h.Outline()).ToList();
        var index = new STRtree<Geometry>();
        foreach (var outline in outlines)
            index.Insert(outline.EnvelopeInternal, outline);
        index.Build();

        foreach (var (house, outline) in houses.Zip(outlines))
        {
            var kind = outline.Area >= MinPanelArea ? BuildingKind.Panel
                : SharesWall(outline, index) ? BuildingKind.Row
                : BuildingKind.Detached;
            for (var i = 0; i < house.Addresses.Count; i++)
            {
                var address = house.Addresses[i].Address;
                var floors = house.Tags.Floors
                    ?? KnownFloors(address)
                    ?? (kind == BuildingKind.Panel ? DefaultPanelFloors : DefaultFloors);
                house.Addresses[i] = house.Addresses[i] with { Address = address with { Kind = kind, Floors = floors } };
            }
        }
        foreach (var group in houses.GroupBy(h => h.Kind))
            Log.Info($"{group.Key}: {group.Count()} buildings");
    }

    private static bool SharesWall(Geometry outline, STRtree<Geometry> index)
    {
        var around = outline.EnvelopeInternal.Copy();
        around.ExpandBy(WallGap);
        return index.Query(around)
            .Where(other => other != outline)
            .Any(other => outline.Boundary.Intersection(other.Buffer(WallGap)).Length >= MinSharedWall);
    }

    // Floors that OpenStreetMap does not have.
    private static int? KnownFloors(Address address)
    {
        // "15d" is number 15.
        var number = int.Parse(
            string.Concat(address.HouseNumber.TakeWhile(char.IsAsciiDigit)),
            CultureInfo.InvariantCulture);
        return (address.Street, number) switch
        {
            // Number 7 has 8 floors on a photo, the others are assumed to be the same.
            ("Hiszpańska", 3 or 5 or 7 or 19) => 8,
            _ => null,
        };
    }
}
