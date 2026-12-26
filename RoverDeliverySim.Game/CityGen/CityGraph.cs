using NetTopologySuite.Geometries;
using Stride.Core.Mathematics;
using System;
using System.Collections.Generic;
using System.Linq;

namespace RoverDeliverySim.CityGen;

// Positions are real-world metres in scene axes: X = east, Y = scene Z (south). Scene scale is applied by CityBuilder.

public enum BuildingKind { Detached, Row, Panel }

internal sealed record Address(
    string Street,
    string StreetId,
    string PostalCode,
    string HouseNumber,
    BuildingKind Kind,
    int Floors)
{
    public override string ToString() => $"{Street} {HouseNumber}";
}

internal sealed record Street(string Id, string Name);

internal sealed class CityNode
{
    public required int Id { get; init; }
    public required Vector2 Position { get; set; }
    public List<CityEdge> Edges { get; } = [];
    private int RoadCount => Edges.OfType<RoadEdge>().Count();
    public bool IsJunction => RoadCount > 2;
    public bool IsDeadEnd => RoadCount == 1;
}

internal enum DataSource { WroclawGis, OpenStreetMap, Generated }

internal abstract class CityEdge
{
    public required int Id { get; init; }
    public required CityNode From { get; init; }
    public required CityNode To { get; init; }
    public required DataSource Source { get; init; }
    public float Length => Vector2.Distance(From.Position, To.Position);
    public CityNode Opposite(CityNode node) => node == From ? To : From;

    // The point of the edge nearest to the given one. Along is its distance from From.
    public (float Along, Vector2 Position) Project(Vector2 point)
    {
        var direction = (To.Position - From.Position) / Length;
        var along = Math.Clamp(Vector2.Dot(point - From.Position, direction), 0, Length);
        return (along, From.Position + direction * along);
    }

    public float DistanceTo(Vector2 point) => Vector2.Distance(point, Project(point).Position);
}

internal sealed class RoadEdge : CityEdge
{
    public required Street Street { get; init; }
}

// Consecutive roads between two nodes that are junctions or dead ends. The nodes in between join exactly two roads.
internal sealed record RoadChain(IReadOnlyList<CityNode> Nodes)
{
    public CityNode Start => Nodes[0];
    public CityNode End => Nodes[^1];
    public float Length => Nodes.Zip(Nodes.Skip(1), (a, b) => Vector2.Distance(a.Position, b.Position)).Sum();
}

// Access is the link from a door to the rest of the network.
internal enum PathKind { Driveway, Footpath, Sidewalk, Crossing, Access }

internal sealed class PathEdge : CityEdge
{
    public required PathKind Kind { get; init; }
}

// A place to cross the road, the node lies on a road.
internal sealed record Crossing(CityNode Node, DataSource Source);

// What OpenStreetMap says about a building. Floors is null where it says nothing.
internal sealed record BuildingTags(int? Floors, bool IsResidential);

internal sealed class House
{
    public required long OsmId { get; init; }
    public required Vector2 Center { get; set; }
    // Relative to Center, so moving a house only touches Center.
    public required IReadOnlyList<Vector2> Footprint { get; init; }
    public required BuildingTags Tags { get; init; }
    public List<HouseAddress> Addresses { get; } = [];
    public BuildingKind Kind => Addresses[0].Address.Kind;
    public int Floors => Addresses[0].Address.Floors;

    public Geometry Outline() => Footprint.Select(p => Center + p).ToPolygon();

    public House Copy()
    {
        var copy = new House { OsmId = OsmId, Center = Center, Footprint = Footprint, Tags = Tags };
        copy.Addresses.AddRange(Addresses);
        return copy;
    }

    public override string ToString() => string.Join(", ", Addresses.Select(a => a.Address));
}

// Offset is relative to the house centre, like the footprint.
internal sealed record HouseAddress(Address Address, Vector2 Offset);

internal sealed record AddressPoint(Address Address, Vector2 Position);

internal sealed class CityGraph
{
    public List<CityNode> Nodes { get; } = [];
    public List<RoadEdge> Roads { get; } = [];
    // Driveways and footpaths, added by OsmOverlay.
    public List<PathEdge> Paths { get; } = [];
    public List<Crossing> Crossings { get; } = [];
    public List<House> Houses { get; } = [];
    // Address points with no building polygon in the source data.
    public List<AddressPoint> LooseAddresses { get; } = [];

    public IEnumerable<AddressPoint> AddressPoints => Houses
        .SelectMany(h => h.Addresses.Select(a => new AddressPoint(a.Address, h.Center + a.Offset)))
        .Concat(LooseAddresses);

    public IEnumerable<Street> Streets => Roads.Select(e => e.Street).Distinct();

    public CityNode AddNode(Vector2 position)
    {
        var node = new CityNode { Id = Nodes.Count, Position = position };
        Nodes.Add(node);
        return node;
    }

    public RoadEdge AddRoad(Street street, CityNode from, CityNode to)
    {
        var road = new RoadEdge
        {
            Id = NextEdgeId, Street = street, From = from, To = to, Source = DataSource.WroclawGis,
        };
        Roads.Add(road);
        return Attach(road);
    }

    public PathEdge AddPath(PathKind kind, DataSource source, CityNode from, CityNode to)
    {
        var path = new PathEdge { Id = NextEdgeId, Kind = kind, From = from, To = to, Source = source };
        Paths.Add(path);
        return Attach(path);
    }

    private int NextEdgeId => Roads.Count + Paths.Count;

    private static T Attach<T>(T edge) where T : CityEdge
    {
        edge.From.Edges.Add(edge);
        edge.To.Edges.Add(edge);
        return edge;
    }

    public List<RoadChain> RoadChains()
    {
        var chains = new List<RoadChain>();
        var visited = new HashSet<RoadEdge>();
        foreach (var start in Nodes.Where(n => n.IsJunction || n.IsDeadEnd))
            foreach (var first in start.Edges.OfType<RoadEdge>())
            {
                if (!visited.Add(first))
                    continue;
                var nodes = new List<CityNode> { start, first.Opposite(start) };
                var road = first;
                while (!nodes[^1].IsJunction && !nodes[^1].IsDeadEnd)
                {
                    road = nodes[^1].Edges.OfType<RoadEdge>().First(e => e != road);
                    visited.Add(road);
                    nodes.Add(road.Opposite(nodes[^1]));
                }
                chains.Add(new RoadChain(nodes));
            }
        return chains;
    }

    public List<List<CityNode>> Components()
    {
        var components = new List<List<CityNode>>();
        var visited = new HashSet<CityNode>();
        foreach (var start in Nodes)
        {
            if (!visited.Add(start))
                continue;
            var component = new List<CityNode>();
            var stack = new Stack<CityNode>([start]);
            while (stack.TryPop(out var node))
            {
                component.Add(node);
                foreach (var next in node.Edges.Select(e => e.Opposite(node)))
                    if (visited.Add(next))
                        stack.Push(next);
            }
            components.Add(component);
        }
        return components;
    }
}
