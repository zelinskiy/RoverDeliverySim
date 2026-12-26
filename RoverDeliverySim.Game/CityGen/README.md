# CityGen

City generation pipeline. One file per stage, namespace `RoverDeliverySim.CityGen`.

## Stages

1. `CityMapImporter`: source data to `CityGraph`. The Wroclaw GIS (`Data/gis_streets.geojson`, `Data/gis_addresses.geojson`) is the source of truth for streets and addresses; OpenStreetMap (`Data/osm.json`) is used to complete the model (driveways, footways, crossings). All three files are produced by `Utils/FetchGisData.cs`. Everything that is not a home is dropped here, see "Which buildings are houses".
2. `CityGraphHomeomorphism`: interchangeable transforms of the model (`ICityGraphHomeomorphism`), each returns a new `CityGraph`. Implemented, in the order they are applied:
   - `ClipToOperationalArea`: cuts roads at the area boundary, keeps only the longest connected road network, keeps boundary houses whole.
   - `KeepShortestPaths.BetweenAllAddresses`: decides which roads stay, see "Road selection rule".
   - `MergeCloseJunctions`: junctions closer than the given distance (12 m for Muchobor) become one junction in the middle, there is no room to build them separately.

   TBD: compaction/stretching of streets.
3. `OsmOverlay`: adds driveways, footpaths and crossings from OpenStreetMap, see "Paths from OpenStreetMap". Runs after the transforms of stage 2, which only know roads.
4. `ScenePlacement`: turns the graph into tiles, junctions and houses with exact positions and reports what does not fit, see "Placement". Houses are replaced by models (`HouseFitter`) but not moved.
5. `CityRepair`: builds one connected footway network from the placed tiles and OpenStreetMap paths and links the door of every address to it, see "Footway network".
6. `OsmExport`: writes the generated city to `wwwroot/static/city.osm` next to the program, see "Exported map".
7. `CityBuilder`: the only Stride-dependent class. A script on the `City` entity of `MainScene`: runs stages 1 to 6 at start and adds the result as children of its entity, at half of the real size (`GpsLoader.Scale`): one scene unit is 2 real metres. The rover model is not scaled. MAVLink positions and speeds are converted to real metres, so the GPS positions of the rover fit the city. Paths of the footway network are drawn with suburban models: `path-long` for footpaths and ways to a door (1.6 m wide), `driveway-long` for driveways (2.9 m wide). Sidewalks and crossings are parts of the road tiles. As soon as the city is ready, the hand-made test block (all of it is under the `TestBlock` entity) is removed from the running scene, the scene file keeps it. Its models are disabled, so it is not visible while the city is being built either. The `LoadingScreen` entity covers the main window until then. The `Ground` entity stays, the rover stands on its collider.

## Which buildings are houses

Only residential buildings are kept for now.

- Buildings that OpenStreetMap tags as something else (church, shop, office, kiosk) are dropped together with their addresses. An untyped building (`building=yes`) counts as residential, most houses are tagged like that.
- A building with an address is a house if it is at least 30 m2. The address of a smaller one stays as an address without a house.
- An address point outside any building goes to a building without an address that is at most 5 m away and at least 50 m2.
- All other buildings without an address are dropped.

## Road selection rule

A road stays only if it lies on a shortest path between two addresses. The road network is the union of the shortest paths between all pairs of address points in the operational area.

- Each address is reached at the nearest point of its own street. If its street is not in the network (it lies outside the area), the nearest road is used.
- Roads that lead to no house disappear, and a dead end stops at its last address.
- Blocks stay closed: loops are kept, streets do not break off between two houses.
- A road without addresses stays only if it is a shortcut between some addresses.
- Houses and addresses are never removed by this rule.
- There are no manual exceptions: no street is removed or kept by hand.

`KeepShortestPaths.FromPharmacies` is the same calculation with paths starting only at the pharmacies. It gives the delivery skeleton (a tree per pharmacy), not a city map: streets break off in the middle of a block.

## Paths from OpenStreetMap

- Taken: `highway=service` (driveways), `highway=footway` and `highway=path` (footpaths), `highway=crossing` nodes. Not taken: steps, cycleways, tracks, and streets (those come from the GIS).
- Everything within 7 m of a road centre line is cut out, because sidewalks are generated from the road tiles. Where a path enters this corridor it is joined to the nearest road by a straight generated connector.
- Paths that cannot be reached from a road are dropped. A dead end stays only if some address is nearer to it than to any road.
- A crossing is placed on the nearest road and splits it there. Crossings farther than 7 m from a remaining road are ignored.
- Every edge knows its source: `WroclawGis`, `OpenStreetMap` or `Generated`.
- TBD: gates, private access and paths that run through buildings are not handled.

## Junctions

`JunctionBuilder` makes the place where two or more roads meet at any angles, so junctions and bends do not need their own tiles:

1. Every road stops short of the centre, just far enough for neighbouring roads not to overlap (plus 1 m at junctions, so that corners are cut).
2. The ends of neighbouring sidewalks are joined by straight pieces, the gutter next to them in the same way. An outer corner is followed around.
3. The middle is filled with asphalt.
4. At a junction every road starts with a `RoadCrossingTile`, so crossings are always square to their road and end on the sidewalks.

The strip widths are those of the kenney road tile.

## Placement

- A road is 8 m wide with sidewalks. Wiggles under 0.25 m are straightened, and so are bends closer than 12 m to a junction.
- Every junction and bend is made by `JunctionBuilder`, the rest of the road is covered with stretched `RoadStraightTile`s.
- A crossing takes 4 m of the road. It stands at every road of a junction and where OpenStreetMap has one, but not closer than 20 m to another crossing on the same road.
- A dead end is closed by an 8 m `RoadEndTile`. If the road is too short for it, the tile sticks out behind the dead end.
- A house is replaced by the model of the same kind with the closest width, depth and number of floors, stretched to the bounding rectangle of its outline. See "Building kinds".
- The front looks at the street of the address if a wall of the house is at most 18 m from the middle of that street (the front row of houses). A house farther away looks at the nearest driveway, footpath or road. A side with another house or another part of the building right in front of it is not taken, and away from the street the houses of a row all look sideways.
- A building of several wings is cut where the wings meet. Parts longer than 1.5 x 12 m (16 m for panel buildings) are cut further.
- Reported problems: house on a road, houses overlapping by more than 2 m2, overlapping roads, road too short for its junctions, no room for a crossing between two junctions.

## Footway network

`CityRepair` returns a graph that has only paths, down to the doors (`Entrance`). Kinds of paths: `Sidewalk`, `Crossing`, `Driveway`, `Footpath`, `Access` (from a door to the rest).

- Sidewalks and crossings come from the tile markup. At junctions and bends the line runs along the middle of the sidewalk strip.
- Paths from OpenStreetMap are joined to the nearest sidewalk on their side of the road. House models are a bit larger than the real houses, so some pieces run into them: their points are moved out of the house and the piece is led around its corners. A piece is dropped only if the way around is longer than twice its length plus 20 m, the log names it.
- What is not connected to the sidewalks is dropped before the doors are linked.
- The door is in the middle of the front of the house. A link is the shortest way from the door to a sidewalk, driveway or footpath, around the corners of houses. It never goes through a house or over the road. Fences are not known.
- A building of several parts has several doors. An address takes the one that is nearest to the address point and to the street together. Addresses with the same door share one `Entrance`.
- An address without a house goes to the nearest house of the same street. No address is dropped.
- The result lists the doors that cannot be reached from any pharmacy, each is also a warning in the log.

## Exported map

`city.osm` is OSM XML 0.6 with real GPS coordinates. It is written again every time the city is generated and is served by `MapServer` at `http://localhost:8080/static/city.osm`, which answers 404 until the city is ready. All ids are negative and the file has `upload="never"`: this is an invented city, it must not get into OpenStreetMap.

| Object | Tags |
| --- | --- |
| Road, centre line | `highway=residential`, `name`, `sidewalk=separate` |
| Sidewalk | `highway=footway`, `footway=sidewalk` |
| Crossing | `highway=footway`, `footway=crossing`, `crossing=marked` |
| Driveway | `highway=service`, `service=driveway` |
| Footpath | `highway=footway` |
| Way to a door | `highway=footway`, `footway=link` |
| House | `building=detached`, `terrace` or `apartments`, `building:levels` |
| Door | `entrance=yes`, `addr:street`, `addr:housenumber`, `addr:postcode` |
| Pharmacy | the same as a door, plus `amenity=pharmacy` |

- The rover may use `highway=footway` and `highway=service`. These ways share their points, so a route can be found from the pharmacy to every door. Roads do not share points with them.
- Several addresses at one door are written as `addr:housenumber=23;25`.
- A house has the outline of its models, not of the real building, because doors and paths belong to the models. The number of floors is that of the address, a panel model may have fewer.
- `source` tells where a road or path comes from: `WroclawGis`, `OpenStreetMap` or `Generated`.

## Road tile markup

Every prefab in `Assets/CityGen` is a kenney road tile (City Kit Roads) plus child entities that mark where the rover may go: `Sidewalk ...` (green) and `Crossing ...` (pink). To change the markup, open the prefab in Game Studio and move, rotate or scale the lines.

- One child entity is one line. The model is a bar of length 1 along local X, so the line goes from local (-0.5, 0, 0) to (0.5, 0, 0) of the entity. Scale X is its length.
- The name must start with `Sidewalk` or `Crossing`, the rest is only a label.
- Lines are connected where their ends meet. Ends closer than 0.1 m on the map are one point.
- A tile is 1 x 1 unit with the origin in the centre. Keep the scale of the prefab root at 1: the tile is stretched when it is placed, and the lines stretch with it.
- A `Crossing` line runs along the middle of the zebra.
- On a tile edge a sidewalk must end at 0.45 from the centre line, otherwise it will not meet the next tile.
- The prefabs are assigned to the `City` entity. `CityBuilder` takes the road model from the root and the lines from its direct children, the prefab itself is not placed on the scene.

| Prefab | Used for | Roads leave the tile at |
| --- | --- | --- |
| `RoadStraightTile` | road between two nodes | -X, +X |
| `RoadCrossingTile` | crossing, also at every road of a junction | -X, +X |
| `RoadEndTile` | dead end | +X |

## Building kinds

Every address has a kind and a number of floors, `AddressClassifier` sets them. The kind is calculated from the building outlines:

| Building | Kind |
| --- | --- |
| at least 300 m2 | `Panel` |
| smaller, shares at least 3 m of a wall with another house | `Row` |
| smaller, stands alone | `Detached` |

- Only houses count as neighbours, a shared wall with a garage does not. Two houses side by side are already `Row`.
- 300 m2 fits Muchobor, where no house is between 254 and 351 m2.
- Floors come from the `building:levels` tag of OpenStreetMap. Most buildings do not have it. Hiszpańska 3, 5, 7 and 19 have 8 (counted on a photo of number 7, assumed for the others), other panel buildings 4 and the rest 2 (assumed).
- An address without a house takes both values from the house it is given to.

## House models

The models in use, their kinds and floors are in `Houses` of the `City` entity. The front of a kenney house looks along local -Z: that side has the main door, the awning and the garage, the opposite side has a back door. One model unit is taken as 8 m when sizes are compared. A panel building with more floors than its model is drawn with the floors of the model (4), the address keeps the real number.

Floors, counted by eye:

| Kit | 1 | 2 | 3 | 4 | 5 | 6 |
| --- | --- | --- | --- | --- | --- | --- |
| Suburban `building-type-` | g h i m | a b c d e f j k l n o p q r s t u | | | | |
| Commercial `building-` | | c d e | a b h k | f g i j | l n | m |

Skyscrapers and low-detail buildings of the commercial kit are not counted. In use: 16 suburban models for `Detached`, suburban k and commercial c for `Row`, commercial j for `Panel`.

## Operational area

`OperationalArea` (`Utils/operational_area.txt`, one `<lat> <lon>` vertex per line, plus any number of `pharmacy: <street> <house number>` lines) is the part of the source map the simulator uses. Everything outside is cut off. How it must be built:

1. The user picks the outer contour of the streets. The contour must be closed.
2. After that it may only be adjusted in two ways, and in no other way:
   - Moved or stretched parallel to the streets, so that houses lying outside the outermost streets are captured.
   - Extended slightly along a street, so that dead-end stubs ("whiskers", for example at the top of the map) are captured.
3. It must not be a bounding box, a convex hull or a grid-aligned shape, and must not cut through houses or through street blocks.

The tooling that produced the current polygon was a one-off script: outer street faces, offset by 30 m with mitre joins, simplified. Hand-edit the vertices in the text file if it needs correction, then re-download the data with `Utils/FetchGisData.cs`.
