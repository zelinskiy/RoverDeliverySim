using Stride.Core;
using Stride.Core.Mathematics;
using Stride.Engine;
using Stride.Graphics;
using Stride.Rendering;
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using Buffer = Stride.Graphics.Buffer;

namespace RoverDeliverySim.CityGen;

// Floors is counted by eye on the model, its front must look along local -Z.
[DataContract]
public class CityHouseModel
{
    public Model? Model { get; set; }
    public BuildingKind Kind { get; set; }
    public int Floors { get; set; }
}

// Generates the city and puts it on the scene as children of its own entity. The rest of the generator works in metres
// and does not know about the scene.
public class CityBuilder : AsyncScript
{
    private const float MergeDistance = 12f; // metres
    private const float GroundMargin = 50f; // metres around the city

    // Heights of the kenney road tiles, scene units.
    private const float GroundHeight = -0.01f;
    private const float RoadHeight = 0.01f;
    private const float SidewalkHeight = 0.02f;

    // Tops of the paths, scene units. Sidewalks hide the ends of the paths, footpaths lie over driveways.
    private const float DrivewayHeight = 0.012f;
    private const float FootpathHeight = 0.015f;

    // Places of the plain colours in the texture of the kenney road tiles.
    private static readonly Vector2 SidewalkColor = new(0.4688f, 0.525f);
    private static readonly Vector2 KerbColor = new(0.4688f, 0.725f);
    private static readonly Vector2 GutterColor = new(0.0312f, 0.875f);
    private static readonly Vector2 AsphaltColor = new(0.2812f, 0.875f);

    public Model? Ground;
    // Prefabs from Assets/CityGen: the root is the road model, its children mark where the rover may go.
    public Prefab? RoadStraight;
    public Prefab? RoadCrossing;
    public Prefab? RoadEnd;
    // Suburban models at the scale of the houses, their length is along local Z.
    public Model? Footpath;
    public Model? Driveway;
    public List<CityHouseModel> Houses = [];
    // Parent of the hand-made entities that stand where the city goes, removed as soon as the city is ready.
    public Entity? TestBlock;

    // Also true when the city could not be built.
    [DataMemberIgnore]
    public bool IsFinished { get; private set; }

    public override async Task Execute()
    {
        try
        {
            await BuildAsync();
        }
        finally
        {
            IsFinished = true;
        }
    }

    private async Task BuildAsync()
    {
        if (Ground is null || RoadStraight is null || RoadCrossing is null || RoadEnd is null
            || Footpath is null || Driveway is null
            || Enum.GetValues<BuildingKind>().Any(kind => !Houses.Any(h => h.Kind == kind))
            || Houses.Any(h => h.Model is null || h.Floors < 1))
        {
            Log.Error("The city is not built: some models are not assigned or have no floors.");
            return;
        }

        var houseSizes = Houses.Select(ToHouseSize).ToList();
        var tiles = new Dictionary<RoadTile, Entity>
        {
            [RoadTile.Straight] = RoadStraight.Entities[0],
            [RoadTile.Crossing] = RoadCrossing.Entities[0],
            [RoadTile.End] = RoadEnd.Entities[0],
        };
        var tileModels = tiles.ToDictionary(t => t.Key, t => t.Value.Get<ModelComponent>().Model);
        var markup = tiles.ToDictionary(t => t.Key, t => ReadMarkup(t.Value));
        CityLayout layout;
        FootwayNetwork footways;
        try
        {
            (layout, footways) = await Task.Run(() => GenerateAsync(houseSizes, markup));
        }
        catch (IOException e)
        {
            Log.Error($"The city is not built, run Utils/FetchGisData.cs to download the map: {e.Message}");
            return;
        }

        if (TestBlock is not null)
            TestBlock.Scene = null;

        foreach (var tile in layout.Tiles)
            AddTile(tile, tileModels[tile.Tile]);
        AddModel("Junctions", BuildJunctions(layout.Junctions, tileModels[RoadTile.Straight].Materials[0]));
        foreach (var house in layout.Houses)
            AddHouse(house);
        // Sidewalks and crossings are parts of the road tiles.
        var paths = footways.Graph.Paths.ToLookup(p => p.Kind);
        AddPaths(paths: paths[PathKind.Driveway], name: "Driveways", model: Driveway, height: DrivewayHeight);
        AddPaths(
            paths: paths[PathKind.Footpath].Concat(paths[PathKind.Access]),
            name: "Footpaths",
            model: Footpath,
            height: FootpathHeight);
        AddGround(layout);
        Log.Info($"Built {layout.Tiles.Count} road tiles, {layout.Junctions.Count} junctions, {layout.Houses.Count} houses, " +
            $"{footways.Entrances.Count} doors");
    }

    private async Task<(CityLayout Layout, FootwayNetwork Footways)> GenerateAsync(
        List<HouseModelSize> houseSizes,
        Dictionary<RoadTile, IReadOnlyList<MarkupLine>> markup)
    {
        var data = Path.Combine(AppContext.BaseDirectory, "Data");
        var osmPath = Path.Combine(data, "osm.json");
        var cityPath = Path.Combine(MapServer.StaticDir, "city.osm");
        // The city of the previous start must not be served while this one is being built.
        Directory.CreateDirectory(MapServer.StaticDir);
        File.Delete(cityPath);
        var area = OperationalArea.Load(Path.Combine(data, "operational_area.txt"));
        var graph = await CityMapImporter.ImportAsync(
            gisStreetsPath: Path.Combine(data, "gis_streets.geojson"),
            gisAddressesPath: Path.Combine(data, "gis_addresses.geojson"),
            osmPath: osmPath);

        ICityGraphHomeomorphism[] transforms =
        [
            new ClipToOperationalArea(area),
            KeepShortestPaths.BetweenAllAddresses(),
            new MergeCloseJunctions(MergeDistance),
        ];
        foreach (var transform in transforms)
            graph = transform.Apply(graph);
        graph = await OsmOverlay.ApplyAsync(graph, area, osmPath);
        var layout = ScenePlacement.Place(graph, houseSizes);
        var footways = CityRepair.Repair(graph, layout, area, markup);
        try
        {
            // The server never sees a half-written file.
            var draftPath = Path.Combine(data, "city.osm.tmp");
            OsmExport.Write(
                path: draftPath,
                graph: graph,
                layout: layout,
                footways: footways,
                area: area);
            File.Move(draftPath, cityPath, overwrite: true);
        }
        catch (Exception e) when (e is IOException or UnauthorizedAccessException)
        {
            Log.Error($"The map of the city is not saved: {e.Message}");
        }
        return (layout, footways);
    }

    // A markup entity is a bar of length 1 along its local X.
    private static IReadOnlyList<MarkupLine> ReadMarkup(Entity tile)
    {
        var lines = new List<MarkupLine>();
        foreach (var child in tile.Transform.Children)
        {
            PathKind? kind = child.Entity.Name.StartsWith("Sidewalk", StringComparison.Ordinal) ? PathKind.Sidewalk
                : child.Entity.Name.StartsWith("Crossing", StringComparison.Ordinal) ? PathKind.Crossing
                : null;
            if (kind is not { } known)
                continue;
            child.UpdateLocalMatrix();
            lines.Add(new MarkupLine(known, End(child, -0.5f), End(child, 0.5f)));
        }
        return lines;

        static Vector2 End(TransformComponent line, float x)
        {
            var point = Vector3.TransformCoordinate(new Vector3(x, 0, 0), line.LocalMatrix);
            return new Vector2(point.X, point.Z);
        }
    }

    private static HouseModelSize ToHouseSize(CityHouseModel house)
    {
        var size = house.Model!.BoundingBox.Maximum - house.Model.BoundingBox.Minimum;
        return new HouseModelSize(
            Width: size.X,
            Depth: size.Z,
            Height: size.Y,
            Kind: house.Kind,
            Floors: house.Floors);
    }

    private void AddTile(PlacedTile tile, Model model)
    {
        var entity = AddModel(tile.Tile.ToString(), model);
        entity.Transform.Position = ToScene(tile.Position, 0);
        // Turns local +X to the direction of the road.
        entity.Transform.Rotation = Quaternion.RotationY(MathF.Atan2(-tile.Direction.Y, tile.Direction.X));
        entity.Transform.Scale = new Vector3(tile.Length * GpsLoader.Scale, 1, tile.Width * GpsLoader.Scale);
    }

    private void AddHouse(PlacedHouse house)
    {
        var size = ToHouseSize(Houses[house.Model]);
        var entity = AddModel(house.House.ToString(), Houses[house.Model].Model!);
        entity.Transform.Position = ToScene(house.Position, 0);
        // Turns local -Z to the front.
        entity.Transform.Rotation = Quaternion.RotationY(MathF.Atan2(-house.Front.X, -house.Front.Y));
        entity.Transform.Scale = GpsLoader.Scale
            * new Vector3(house.Width / size.Width, house.Height / size.Height, house.Depth / size.Depth);
    }

    // All paths of one model are one entity: there are too many of them to draw one by one.
    private void AddPaths(IEnumerable<PathEdge> paths, string name, Model model, float height)
    {
        var size = model.BoundingBox.Maximum - model.BoundingBox.Minimum;
        var width = size.X * HouseFitter.ModelUnit;
        var instances = new InstancingUserArray();
        instances.UpdateWorldMatrices(paths.Select(ToWorld).ToArray());
        AddModel(name, model).Add(new InstancingComponent { Type = instances });

        Matrix ToWorld(PathEdge path)
        {
            var direction = Vector2.Normalize(path.To.Position - path.From.Position);
            var begin = path.From.Position - direction * Overlap(path.From);
            var end = path.To.Position + direction * Overlap(path.To);
            var scale = new Vector3(
                width * GpsLoader.Scale / size.X,
                (height - GroundHeight) / size.Y,
                Vector2.Distance(begin, end) * GpsLoader.Scale / size.Z);
            // Turns local +Z to the direction of the path.
            return Matrix.Scaling(scale)
                * Matrix.RotationY(MathF.Atan2(direction.X, direction.Y))
                * Matrix.Translation(ToScene((begin + end) / 2, GroundHeight));
        }

        // Half of the width more closes the gaps at bends. At a sidewalk it would stick out on the road.
        float Overlap(CityNode node) =>
            node.Edges.OfType<PathEdge>().Any(e => e.Kind is PathKind.Sidewalk or PathKind.Crossing) ? 0 : width / 2;
    }

    private void AddGround(CityLayout layout)
    {
        var points = layout.Tiles.SelectMany(t => t.Outline).Concat(layout.Houses.SelectMany(h => h.Outline)).ToList();
        var min = points.Aggregate(Vector2.Min) - new Vector2(GroundMargin);
        var max = points.Aggregate(Vector2.Max) + new Vector2(GroundMargin);
        var size = Ground!.BoundingBox.Maximum - Ground.BoundingBox.Minimum;

        var entity = AddModel("Ground", Ground);
        entity.Transform.Position = ToScene((min + max) / 2, GroundHeight);
        entity.Transform.Scale = new Vector3(
            (max.X - min.X) * GpsLoader.Scale / size.X,
            1,
            (max.Y - min.Y) * GpsLoader.Scale / size.Z);
    }

    private Entity AddModel(string name, Model model)
    {
        var entity = new Entity(name) { new ModelComponent(model) };
        Entity.AddChild(entity);
        return entity;
    }

    internal static Vector3 ToScene(Vector2 metres, float height) =>
        new(metres.X * GpsLoader.Scale, height, metres.Y * GpsLoader.Scale);

    // All junctions are one mesh with the material of the road tiles.
    private Model BuildJunctions(IReadOnlyList<PlacedJunction> junctions, MaterialInstance material)
    {
        var vertices = new List<VertexPositionNormalTexture>();
        foreach (var (position, shape) in junctions)
        {
            for (var i = 0; i < shape.Asphalt.Count; i++)
                AddTriangle(
                    ToScene(position, RoadHeight),
                    ToScene(position + shape.Asphalt[i], RoadHeight),
                    ToScene(position + shape.Asphalt[(i + 1) % shape.Asphalt.Count], RoadHeight),
                    AsphaltColor);
            foreach (var gutter in shape.Gutters)
                AddStrip(gutter.Outer, RoadHeight, gutter.Inner, RoadHeight, GutterColor);
            foreach (var sidewalk in shape.Sidewalks)
            {
                AddStrip(sidewalk.Outer, SidewalkHeight, sidewalk.Inner, SidewalkHeight, SidewalkColor);
                AddStrip(sidewalk.Inner, SidewalkHeight, sidewalk.Inner, RoadHeight, KerbColor);
                AddStrip(sidewalk.Outer, GroundHeight, sidewalk.Outer, SidewalkHeight, KerbColor);
            }

            void AddStrip(IReadOnlyList<Vector2> a, float heightA, IReadOnlyList<Vector2> b, float heightB, Vector2 color)
            {
                for (var i = 0; i < a.Count - 1; i++)
                {
                    var a0 = ToScene(position + a[i], heightA);
                    var a1 = ToScene(position + a[i + 1], heightA);
                    var b0 = ToScene(position + b[i], heightB);
                    var b1 = ToScene(position + b[i + 1], heightB);
                    AddTriangle(a0, a1, b1, color);
                    AddTriangle(a0, b1, b0, color);
                }
            }
        }

        var data = vertices.ToArray();
        var box = BoundingBox.FromPoints(data.Select(v => v.Position).ToArray());
        var mesh = new Mesh
        {
            Draw = new MeshDraw
            {
                PrimitiveType = PrimitiveType.TriangleList,
                DrawCount = data.Length,
                VertexBuffers =
                [
                    new VertexBufferBinding(
                        Buffer.Vertex.New(GraphicsDevice, data),
                        VertexPositionNormalTexture.Layout,
                        data.Length),
                ],
            },
            BoundingBox = box,
            BoundingSphere = BoundingSphere.FromBox(box),
        };
        return new Model { Meshes = { mesh }, Materials = { material }, BoundingBox = box, BoundingSphere = mesh.BoundingSphere };

        void AddTriangle(Vector3 a, Vector3 b, Vector3 c, Vector2 color)
        {
            var normal = Vector3.Normalize(Vector3.Cross(c - a, b - a));
            foreach (var corner in new[] { a, b, c })
                vertices.Add(new VertexPositionNormalTexture(corner, normal, color));
        }
    }
}
