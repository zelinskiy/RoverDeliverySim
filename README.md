![Rover Delivery Sim demo](demo.gif)

# Rover Delivery Sim

A 3D simulator of a delivery rover, built on the [Stride](https://www.stride3d.net/) game engine (C#, .NET 10). It stands in for the real rover hardware, so the rest of the delivery system can be developed and tested without a physical vehicle.

The simulator acts as a MAVLink vehicle (system id 1, component id 1):

- **Telemetry and missions.** It exchanges MAVLink with a ground control station such as QGroundControl over UDP, and the rover drives the missions it receives.
- **Map server.** A built-in HTTP server renders the simulated map, so QGroundControl can show the simulated world as its map, and serves static files such as the generated city in OSM format.
- **Camera stream.** The rover camera is read back from the GPU, converted to NV12 and streamed as frames over UDP and/or a Hyper-V socket to a consumer (for example a VM running the onboard software).

## Related projects

- [PanteleimonDrive](https://github.com/zelinskiy/PanteleimonDrive): TBD (short description)
- [Panteleimon](https://github.com/zelinskiy/Panteleimon): TBD (short description)

## Setup

### Requirements

- Windows 10/11 (the project is Windows-only: `RoverDeliverySim.Windows`)
- .NET SDK 10.0.404 or newer 10.0 feature band (pinned in `RoverDeliverySim.Game/global.json`)
- Visual Studio 2022+ with the Stride extension (recommended for editing scenes and assets), or Stride GameStudio 4.4.1 (TBD: exact version of the editor)
- A GPU with DirectX support (TBD: minimum requirements)
- Optional: QGroundControl, to connect to the simulated rover
- Optional: Hyper-V, only for streaming the camera into a VM

### Build and run

```powershell
git clone https://github.com/zelinskiy/RoverDeliverySim.git
cd RoverDeliverySim
dotnet build RoverDeliverySim.slnx
dotnet run --project RoverDeliverySim.Windows
```

Or open `RoverDeliverySim.slnx` in Visual Studio and run `RoverDeliverySim.Windows` (it is the startup project). The main scene is `RoverDeliverySim.Game/Assets/MainScene.sdscene`.

### Tests

```powershell
dotnet test RoverDeliverySim.Tests
```

`PositionTests` check that the same GPS point is the same place for the rover (MAVLink), the city on the scene, the exported map and the map tiles.

### Map data

The source geodata (`gis_streets.geojson`, `gis_addresses.geojson`, `osm.json`) lives in `RoverDeliverySim.Game/Data/`, is git-ignored and is downloaded by the script below for the area in `Utils/operational_area.txt`. TBD: the scene loader is being rewritten for these files (city generation work, see `RoverDeliverySim.Game/CityGen/README.md`).

#### Downloading source data for an operational area

`Utils/FetchGisData.cs` downloads the raw source data for an area described by a text file (needs .NET 10 SDK or newer, no project required):

```powershell
dotnet run Utils/FetchGisData.cs -- Utils/operational_area.txt RoverDeliverySim.Game/Data
```

- Input: a text file with one `<lat> <lon>` vertex (WGS84) per line, `#` starts a comment line. 3 or more vertices make a polygon (closed automatically), exactly 2 vertices make a bounding box (south-west corner, then north-east corner). `pharmacy: <street> <house number>` lines are used by the city generation, the script ignores them. See `Utils/operational_area.txt` for the example (Muchobor, Wroclaw).
- Output folder (optional, default: next to the area file): `gis_streets.geojson` and `gis_addresses.geojson` from the Wroclaw GIS (layers `ulice` and `punkty_adresowe`), and `osm.json` from Overpass (highways, buildings, crossings, kerbs, address nodes).
- Public Overpass servers are sometimes overloaded; the script tries three servers in turn, and if all fail, re-run it later.

The city generation pipeline that uses this data is described in `RoverDeliverySim.Game/CityGen/README.md`.

### Connecting QGroundControl (MAVLink)

Defaults of `RoverMavLinkConnection` (127.0.0.1 only, all fields are editable in the scene):

| Direction | Address |
| --- | --- |
| Simulator listens on | `127.0.0.1:14560` (UDP) |
| Simulator sends to (GCS) | `127.0.0.1:14550` (UDP) |

QGroundControl listens on UDP 14550 by default, so it should detect the rover automatically on the same machine. To forward MAVLink to another machine, a MAVProxy bridge can be used:

```
mavproxy --master=udpin:127.0.0.1:14550 --out=udpout:<GCS-IP>:14560
```

(copied from a comment in the code, TBD: not verified)

### Map tiles in QGroundControl

The simulator serves tiles on `http://localhost:8080/map.png?X={x}&Y={y}&Z={z}`. In QGroundControl, add this as a custom map URL (TBD: exact menu path in the QGC version you use, and whether the HTTP listener needs `netsh http add urlacl` or an elevated run on a fresh machine).

### Static files

The same server gives the files of `wwwroot/static` next to the program at `http://localhost:8080/static/<path>`. The generated city is put there at start: `http://localhost:8080/static/city.osm`, 404 until the city is ready. The server listens on `localhost` only.

### Camera streaming (optional)

`RoverCameraStreamer` is configured on its scene entity. Both outputs are off by default and can be enabled independently:

| Option | Default | Notes |
| --- | --- | --- |
| `UdpEnabled` | off | NV12 frames in UDP chunks to `RemoteHost:RemotePort` (`127.0.0.1:5602`, packet size 1400) |
| `HyperVEnabled` | off | NV12 frames over a Hyper-V socket to the VM given by `HyperVVmId` and `HyperVServiceId` |
| `TargetFps` | 15 | capped at 30 |

For Hyper-V, the VM id comes from `Get-VM <name> | Select-Object Id`, and the guest-side service must be registered in the host registry under `HKLM\SOFTWARE\Microsoft\Windows NT\CurrentVersion\Virtualization\GuestCommunicationServices` (TBD: exact steps and the default service id, which is only a template and not verified inside the VM). The receiver must parse the frame header defined in `RoverDeliverySim.Game/Camera/FrameHeader.cs`.

### Controls

TBD (camera and rover controls in the simulator window).
