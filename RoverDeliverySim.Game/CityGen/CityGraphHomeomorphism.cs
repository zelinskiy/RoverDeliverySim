using NetTopologySuite.Geometries;
using Stride.Core.Diagnostics;
using Stride.Core.Mathematics;
using System;
using System.Collections.Generic;
using System.Linq;

namespace RoverDeliverySim.CityGen;

// One interchangeable transform of the road network. Returns a new graph, the input is left untouched.
// Works on roads, houses and addresses only, so it must run before OsmOverlay.
internal interface ICityGraphHomeomorphism
{
    CityGraph Apply(CityGraph source);
}

// Cuts roads at the area boundary and drops everything outside. A cut road ends in a new dead-end node.
internal sealed class ClipToOperationalArea(OperationalArea area) : ICityGraphHomeomorphism
{
    private const float NodeSnapDistance = 0.01f; // metres

    private static readonly Logger Log = GlobalLogger.GetLogger(nameof(ClipToOperationalArea));

    public CityGraph Apply(CityGraph source)
    {
        var clipped = new CityGraph();
        var kept = new Dictionary<CityNode, CityNode>();
        var cutEdges = 0;
        var droppedEdges = 0;

        foreach (var edge in source.Roads)
        {
            var pieces = area.Polygon.PiecesInside(edge.From.Position, edge.To.Position);
            if (pieces.Count == 0)
                droppedEdges++;
            else if (pieces.Sum(p => Vector2.Distance(p.Begin, p.End)) < edge.Length - NodeSnapDistance)
                cutEdges++;

            foreach (var (begin, end) in pieces)
                clipped.AddRoad(edge.Street, NodeAt(begin, edge), NodeAt(end, edge));
        }

        var result = KeepMainRoadNetwork(clipped);

        // A house on the boundary stays whole.
        foreach (var house in source.Houses.Where(h => area.Polygon.Intersects(Outline(h))))
            result.Houses.Add(house.Copy());
        result.LooseAddresses.AddRange(source.LooseAddresses.Where(a => area.Contains(a.Position)));

        Log.Info($"Edges: {cutEdges} cut, {droppedEdges} dropped, {result.Roads.Count} left. " +
            $"Road length: {source.Roads.Sum(e => e.Length):F0} -> {result.Roads.Sum(e => e.Length):F0} m. " +
            $"Houses: {source.Houses.Count} -> {result.Houses.Count}. " +
            $"Loose addresses: {source.LooseAddresses.Count} -> {result.LooseAddresses.Count}");
        return result;

        CityNode NodeAt(Vector2 position, RoadEdge edge)
        {
            var original = Vector2.Distance(position, edge.From.Position) < NodeSnapDistance ? edge.From
                : Vector2.Distance(position, edge.To.Position) < NodeSnapDistance ? edge.To
                : null;
            if (original is null)
                return clipped.AddNode(position);
            if (!kept.TryGetValue(original, out var node))
                kept[original] = node = clipped.AddNode(original.Position);
            return node;
        }
    }

    // Clipping leaves scraps of roads that only touch the area. The rover cannot reach them, so only the longest
    // connected network survives.
    private static CityGraph KeepMainRoadNetwork(CityGraph roads)
    {
        var networks = roads.Components()
            .Select(nodes => nodes.SelectMany(n => n.Edges).OfType<RoadEdge>().Distinct().ToList())
            .OrderByDescending(edges => edges.Sum(e => e.Length))
            .ToList();
        foreach (var scrap in networks.Skip(1))
            Log.Warning($"Dropped a disconnected road scrap, {scrap.Sum(e => e.Length):F0} m: " +
                string.Join(", ", scrap.Select(e => e.Street.Name).Distinct()));

        var result = new CityGraph();
        var copies = new Dictionary<CityNode, CityNode>();
        foreach (var edge in networks.FirstOrDefault() ?? [])
            result.AddRoad(edge.Street, CopyOf(edge.From), CopyOf(edge.To));
        return result;

        CityNode CopyOf(CityNode node)
        {
            if (!copies.TryGetValue(node, out var copy))
                copies[node] = copy = result.AddNode(node.Position);
            return copy;
        }
    }

    private static Polygon Outline(House house)
    {
        var ring = house.Footprint.Select(p => (house.Center + p).ToCoordinate()).ToList();
        ring.Add(ring[0].Copy());
        return new Polygon(new LinearRing(ring.ToArray()));
    }
}

// Keeps only the roads that lie on a shortest path between two addresses. Roads that lead to no house and street ends
// past the last address disappear, everything else stays, loops included.
// An address is reached at the nearest point of its own street, or of any road if its street is not in the graph.
internal sealed class KeepShortestPaths : ICityGraphHomeomorphism
{
    private const float StopSnapDistance = 0.01f; // metres

    private static readonly Logger Log = GlobalLogger.GetLogger(nameof(KeepShortestPaths));

    // Null means that paths start at every address.
    private readonly IReadOnlyList<PharmacyAddress>? pharmacies;

    private KeepShortestPaths(IReadOnlyList<PharmacyAddress>? pharmacies) => this.pharmacies = pharmacies;

    // The rule for the city map.
    public static KeepShortestPaths BetweenAllAddresses() => new(pharmacies: null);

    // The delivery skeleton: a tree per pharmacy, streets may break off in the middle of a block.
    public static KeepShortestPaths FromPharmacies(OperationalArea area) => area.Pharmacies.Count > 0
        ? new(area.Pharmacies)
        : throw new ArgumentException("The operational area has no pharmacies", nameof(area));

    // A place where paths start, end or branch: a road node or the point where an address is reached.
    private sealed class Stop
    {
        public required Vector2 Position { get; init; }
        public List<Piece> Pieces { get; } = [];
    }

    // The part of a road between two neighbouring stops.
    private sealed class Piece
    {
        public required Stop From { get; init; }
        public required Stop To { get; init; }
        public required float Length { get; init; }
        public bool IsUsed { get; set; }
        public Stop Opposite(Stop stop) => stop == From ? To : From;
    }

    // Pieces are ordered from the start of the source edge to its end.
    private sealed record Road(Street Street, List<Piece> Pieces);

    public CityGraph Apply(CityGraph source)
    {
        var (roads, stopByAddress) = SplitRoads(source);
        var targets = stopByAddress.Values.Distinct().ToList();
        var starts = pharmacies?.Select(p => PharmacyStop(p, stopByAddress)).Distinct().ToList() ?? targets;

        var missingPaths = starts.Sum(start => MarkPaths(start, targets));
        if (missingPaths > 0)
            Log.Warning($"{missingPaths} paths do not exist, the road network is not connected");

        var result = JoinUsedPieces(roads);
        result.Houses.AddRange(source.Houses.Select(h => h.Copy()));
        result.LooseAddresses.AddRange(source.LooseAddresses);

        Log.Info($"{starts.Count} starts, {targets.Count} stops. " +
            $"Road length: {source.Roads.Sum(e => e.Length):F0} -> {result.Roads.Sum(e => e.Length):F0} m");
        return result;
    }

    private static (List<Road> Roads, Dictionary<AddressPoint, Stop> StopByAddress) SplitRoads(CityGraph source)
    {
        var edgesByStreet = source.Roads.ToLookup(e => e.Street.Id);
        var ends = source.Nodes.ToDictionary(n => n, n => new Stop { Position = n.Position });
        var stopsOnEdge = source.Roads.ToDictionary(e => e, _ => new List<(float Along, Stop Stop)>());
        var stopByAddress = new Dictionary<AddressPoint, Stop>();

        foreach (var address in source.AddressPoints)
        {
            var streetId = address.Address.StreetId;
            var (edge, along, position) = (edgesByStreet.Contains(streetId) ? edgesByStreet[streetId] : source.Roads)
                .Select(e => (Edge: e, e.Project(address.Position).Along, e.Project(address.Position).Position))
                .MinBy(p => Vector2.DistanceSquared(p.Position, address.Position));

            if (along < StopSnapDistance)
                stopByAddress[address] = ends[edge.From];
            else if (along > edge.Length - StopSnapDistance)
                stopByAddress[address] = ends[edge.To];
            else
            {
                var stop = new Stop { Position = position };
                stopsOnEdge[edge].Add((along, stop));
                stopByAddress[address] = stop;
            }
        }

        var roads = source.Roads
            .Select(e => new Road(
                e.Street,
                Connect([ends[e.From], .. stopsOnEdge[e].OrderBy(s => s.Along).Select(s => s.Stop), ends[e.To]])))
            .ToList();
        return (roads, stopByAddress);
    }

    private static List<Piece> Connect(List<Stop> stops)
    {
        var pieces = new List<Piece>();
        foreach (var (from, to) in stops.Zip(stops.Skip(1)))
        {
            var piece = new Piece { From = from, To = to, Length = Vector2.Distance(from.Position, to.Position) };
            from.Pieces.Add(piece);
            to.Pieces.Add(piece);
            pieces.Add(piece);
        }
        return pieces;
    }

    private static Stop PharmacyStop(PharmacyAddress pharmacy, Dictionary<AddressPoint, Stop> stopByAddress) =>
        stopByAddress
            .Where(x => x.Key.Address.Street == pharmacy.Street && x.Key.Address.HouseNumber == pharmacy.HouseNumber)
            .Select(x => x.Value)
            .FirstOrDefault()
            ?? throw new InvalidOperationException($"Pharmacy {pharmacy.Street} {pharmacy.HouseNumber} is not an address on the map");

    // Returns the number of targets that cannot be reached.
    private static int MarkPaths(Stop start, List<Stop> targets)
    {
        var arrivals = ShortestPaths(start);
        var walked = new HashSet<Stop> { start };
        var missing = 0;
        foreach (var target in targets)
        {
            if (target != start && !arrivals.ContainsKey(target))
            {
                missing++;
                continue;
            }
            for (var at = target; walked.Add(at); at = arrivals[at].Opposite(at))
                arrivals[at].IsUsed = true;
        }
        return missing;
    }

    // Dijkstra. Returns the last piece of the shortest path to every reachable stop except the start.
    private static Dictionary<Stop, Piece> ShortestPaths(Stop start)
    {
        var distance = new Dictionary<Stop, float> { [start] = 0 };
        var arrivals = new Dictionary<Stop, Piece>();
        var done = new HashSet<Stop>();
        var queue = new PriorityQueue<Stop, float>();
        queue.Enqueue(start, 0);
        while (queue.TryDequeue(out var stop, out _))
        {
            if (!done.Add(stop))
                continue;
            foreach (var piece in stop.Pieces)
            {
                var next = piece.Opposite(stop);
                var candidate = distance[stop] + piece.Length;
                if (distance.TryGetValue(next, out var known) && known <= candidate)
                    continue;
                distance[next] = candidate;
                arrivals[next] = piece;
                queue.Enqueue(next, candidate);
            }
        }
        return arrivals;
    }

    // Neighbouring used pieces of one source edge become one edge again.
    private static CityGraph JoinUsedPieces(List<Road> roads)
    {
        var result = new CityGraph();
        var nodes = new Dictionary<Stop, CityNode>();
        foreach (var road in roads)
        {
            Stop? begin = null;
            foreach (var piece in road.Pieces)
            {
                if (piece.IsUsed)
                    begin ??= piece.From;
                else
                    Finish(road.Street, ref begin, piece.From);
            }
            Finish(road.Street, ref begin, road.Pieces[^1].To);
        }
        return result;

        void Finish(Street street, ref Stop? begin, Stop end)
        {
            if (begin is not null)
                result.AddRoad(street, NodeAt(begin), NodeAt(end));
            begin = null;
        }

        CityNode NodeAt(Stop stop)
        {
            if (!nodes.TryGetValue(stop, out var node))
                nodes[stop] = node = result.AddNode(stop.Position);
            return node;
        }
    }
}

// Junctions that stand too close to each other to be built separately become one junction in the middle.
internal sealed class MergeCloseJunctions(float maxDistance) : ICityGraphHomeomorphism
{
    private static readonly Logger Log = GlobalLogger.GetLogger(nameof(MergeCloseJunctions));

    public CityGraph Apply(CityGraph source)
    {
        var shortChains = source.RoadChains()
            .Where(c => c.Start.IsJunction && c.End.IsJunction && c.Length < maxDistance)
            .ToList();
        var clusters = Clusters(shortChains);
        var absorbed = shortChains
            .SelectMany(c => c.Nodes.Zip(c.Nodes.Skip(1)))
            .SelectMany(p => new[] { (p.First, p.Second), (p.Second, p.First) })
            .ToHashSet();

        var result = new CityGraph();
        var nodes = new Dictionary<CityNode, CityNode>();
        foreach (var cluster in clusters)
        {
            var center = cluster.Aggregate(Vector2.Zero, (sum, n) => sum + n.Position) / cluster.Count;
            var merged = result.AddNode(center);
            foreach (var node in cluster)
                nodes[node] = merged;
            Log.Info($"Merged {cluster.Count} junctions at {center}: " + string.Join(", ", cluster
                .SelectMany(n => n.Edges).OfType<RoadEdge>().Select(e => e.Street.Name).Distinct()));
        }
        foreach (var road in source.Roads.Where(r => !absorbed.Contains((r.From, r.To))))
            result.AddRoad(road.Street, NodeAt(road.From), NodeAt(road.To));
        result.Houses.AddRange(source.Houses.Select(h => h.Copy()));
        result.LooseAddresses.AddRange(source.LooseAddresses);
        return result;

        CityNode NodeAt(CityNode original)
        {
            if (!nodes.TryGetValue(original, out var node))
                nodes[original] = node = result.AddNode(original.Position);
            return node;
        }
    }

    private static List<HashSet<CityNode>> Clusters(List<RoadChain> chains)
    {
        var clusters = new List<HashSet<CityNode>>();
        foreach (var chain in chains)
        {
            var touched = clusters.Where(c => c.Contains(chain.Start) || c.Contains(chain.End)).ToList();
            clusters.RemoveAll(touched.Contains);
            clusters.Add([chain.Start, chain.End, .. touched.SelectMany(c => c)]);
        }
        return clusters;
    }
}
