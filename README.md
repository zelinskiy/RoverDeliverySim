![Rover Delivery Sim demo](demo.gif)

# Rover Delivery Sim

A 3D simulator of a delivery rover, built on the [Stride](https://www.stride3d.net/) game engine (C#, .NET 10). It stands in for the real rover hardware, so the rest of the delivery system can be developed and tested without a physical vehicle.

The simulator acts as a MAVLink vehicle (system id 1, component id 1):

- **Telemetry and missions.** It exchanges MAVLink with a ground control station such as QGroundControl over UDP, and the rover drives the missions it receives.
- **Map tiles.** A built-in HTTP tile server renders the simulated map, so QGroundControl can show the simulated world as its map.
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

### Map data

The map is loaded from `RoverDeliverySim.Game/Data/muchobor.map.json`. A second file, `Data/muchobor.json`, is git-ignored (TBD: what it contains and where to get it).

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
