using Asv.Common;
using Asv.IO;
using Asv.Mavlink;
using Asv.Mavlink.Ardupilotmega;
using Asv.Mavlink.Common;
using Asv.Mavlink.Diagnostic;
using Asv.Mavlink.Minimal;
using CommunityToolkit.HighPerformance;
using DotNext;
using Geodesy;
using R3;
using RoverDeliverySim.MavlinkExtensions;
using Stride.Core;
using Stride.Core.Diagnostics;
using Stride.Core.Mathematics;
using Stride.Engine;
using Stride.Physics;
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Collections.Specialized;
using System.Linq;
using System.Reflection;
using System.Threading;
using System.Threading.Tasks;
using System.Timers;
using ArduPilotCmd = Asv.Mavlink.Ardupilotmega.MavCmd;
using MavCmd = Asv.Mavlink.Common.MavCmd;

namespace RoverDeliverySim;


// Controller -> Connection
public abstract record ControllerMsg
{
    public sealed record WaypointReached(ushort Seq) : ControllerMsg;
    public sealed record Fail(string Reason) : ControllerMsg;
    public sealed record ModeChanged(RoverController.RoverMode Mode) : ControllerMsg;
}

// Connection -> Controller
public abstract record ConnectionMsg
{
    public sealed record LoadMission(RoverMission Mission) : ConnectionMsg;
    public sealed record StartMission : ConnectionMsg;
    public sealed record ClearMission : ConnectionMsg;
    public sealed record CancelMission : ConnectionMsg;
    public sealed record PauseMission : ConnectionMsg;
    public sealed record FinishMission : ConnectionMsg;
    public sealed record ChangeWaypoint(ushort Seq) : ConnectionMsg;
    public sealed record SetMode(RoverController.RoverMode Mode) : ConnectionMsg;
    // Forward speed (m/s) and yaw rate (rad/s, positive = clockwise seen from above, as in MAVLink)
    public sealed record SetVelocity(float Vx, float YawRate) : ConnectionMsg;
}
public sealed class MissionBus
{
    private readonly Subject<ControllerMsg> _fromController = new();
    private readonly Subject<ConnectionMsg> _fromConnection = new();

    public Observable<ControllerMsg> FromController => _fromController;
    public Observable<ConnectionMsg> FromConnection => _fromConnection;

    public void Send(ControllerMsg m) => _fromController.OnNext(m);
    public void Send(ConnectionMsg m) => _fromConnection.OnNext(m);
}


// TODO: Move all mission-related mavlink stuff in a separate component
// TODO: Loose coupling Controller <-> Connection
public class RoverMavLinkConnection : AsyncScript
{
    // TODO: 
    // - Handle SYSTEM_TIME
    // - Handle MSG_SET_INTERVAL: Param1 = 242, 245
    // mavproxy --master=udpin:127.0.0.1:14550 --out=udpout:192.168.1.50:14560 [--no-console]

    // Events used to communicate with RoverController:
    public MissionBus MissionBusAdapter { get; } = new();

    // TODO: private class UDPConfig
    // UDP configuration:
    public int RemotePort = 14550;
    public string RemoteHost = "127.0.0.1";
    public int LocalPort = 14560;
    public string LocalHost = "127.0.0.1";
    // Separate port for the companion computer (CC), so its traffic never mixes with GCS
    // Host side of the Hyper-V switch of panteleimon-sim VM and the VM itself
    public string CompanionLocalHost = "192.168.77.1";
    public string CompanionRemoteHost = "192.168.77.10";
    public int CompanionLocalPort = 14570;
    public int CompanionRemotePort = 14571;
    public float CompanionTimeoutSeconds = 3f; //TBD
    private long _lastCompanionHeartbeatMs = -1;
    private bool _companionConnected;
    private int _navCommandsCount;
    private long _navCommandsLogMs;
    private IServerDevice _serverDevice;
    // Should be available like shown below, but unfortunately it doesn't :(
    //var hbConfig = _serverDevice.Configuration.Get<MavlinkHeartbeatServerConfig>(
    //    nameof(MavlinkHeartbeatServerConfig), 
    //    new (() => throw new InvalidOperationException("Missing heartbeat config"))
    //);
    private MavlinkHeartbeatServerConfig _heartbeatConfig;
    private CancellationTokenSource _cts;
    // TODO: Move all this stuff to a separate static class.
    private static readonly MavlinkIdentity MavlinkId = new(1, 1);
    // To disable single sensor:
    // var sensors = Sensors & ~MavSysStatusSensor.MavSysStatusSensorGps;
    private static readonly MavSysStatusSensor Sensors =
        (MavSysStatusSensor.MavSysStatusPrearmCheck    // Skip arming checks in QGC
        | MavSysStatusSensor.MavSysStatusSensor3dGyro
        | MavSysStatusSensor.MavSysStatusSensor3dAccel
        | MavSysStatusSensor.MavSysStatusSensor3dMag
        //| MavSysStatusSensor.MavSysStatusSensorGps
        | MavSysStatusSensor.MavSysStatusSensorMotorOutputs
        | MavSysStatusSensor.MavSysStatusSensorRcReceiver
        );
    private static readonly MavProtocolCapability Capabilities =
        (MavProtocolCapability.MavProtocolCapabilityMissionFloat
        | MavProtocolCapability.MavProtocolCapabilityParamFloat
        | MavProtocolCapability.MavProtocolCapabilityMissionInt
        | MavProtocolCapability.MavProtocolCapabilityCommandInt
        | MavProtocolCapability.MavProtocolCapabilityMavlink2
        //| MavProtocolCapability.MavProtocolCapabilityFtp
        );
    private readonly string[] MUTED_MESSAGES =
    {
        "ATTITUDE",
        "HEARTBEAT",
        "GLOBAL_POSITION_INT",
        "LOCAL_POSITION_NED",
        "SYS_STATUS",
        "REQUEST_DATA_STREAM",
        "FILE_TRANSFER_PROTOCOL",
        "SET_POSITION_TARGET_LOCAL_NED", // has its own throttled log
    };

    // Values are changed by PARAM_SET, so access only under _paramsLock
    private readonly object _paramsLock = new();
    private readonly (string Name, float Value, MavParamType Type)[] MAVLINK_PARAMETERS =
    [
        ("SYSID_THISMAV", MavlinkId.SystemId, MavParamType.MavParamTypeUint8),
        ("FRAME_CLASS", 1f, MavParamType.MavParamTypeUint8), // Rover
        ("ARMING_CHECK", 0f, MavParamType.MavParamTypeInt32), // Only for testing!
        ("CRUISE_SPEED", 2f, MavParamType.MavParamTypeReal32), //TBD
        ("WP_RADIUS", 2f, MavParamType.MavParamTypeReal32), //TBD

        // Hardcoded from Ardupilot
        ("FLTMODE1", (float) RoverMode.RoverModeManual, MavParamType.MavParamTypeUint8),
        ("FLTMODE2", (float) RoverMode.RoverModeHold, MavParamType.MavParamTypeUint8),
        ("FLTMODE3", (float) RoverMode.RoverModeGuided, MavParamType.MavParamTypeUint8),
        ("FLTMODE4", (float) RoverMode.RoverModeAuto, MavParamType.MavParamTypeUint8),
        ("FLTMODE5", (float) RoverMode.RoverModeSmartRtl, MavParamType.MavParamTypeUint8),
        ("FLTMODE6", (float) RoverMode.RoverModeFollow, MavParamType.MavParamTypeUint8),
        ("GUID_OPTIONS", 0f, MavParamType.MavParamTypeInt32),
        ("GUID_TIMEOUT", 3f, MavParamType.MavParamTypeReal32),
        ("WP_SPEED", 2f, MavParamType.MavParamTypeReal32), //TBD

        // Manual RC mapping
        ("RCMAP_ROLL", 1f, MavParamType.MavParamTypeUint8),
        ("RCMAP_PITCH", 2f, MavParamType.MavParamTypeUint8),
        ("RCMAP_THROTTLE", 3f, MavParamType.MavParamTypeUint8),
        ("RCMAP_YAW", 4f, MavParamType.MavParamTypeUint8),

        // Channel PWM Calibration
        // QGC will consider RC as uncalibrated if set these to 0 or defaults
        ("RC1_MIN", 1000f, MavParamType.MavParamTypeInt32),
        ("RC1_MAX", 1950f, MavParamType.MavParamTypeInt32),
        ("RC1_TRIM", 1500f, MavParamType.MavParamTypeInt32),
        ("RC1_REV", 1f, MavParamType.MavParamTypeInt32),

        ("RC2_MIN", 1000f, MavParamType.MavParamTypeInt32),
        ("RC2_MAX", 1950f, MavParamType.MavParamTypeInt32),
        ("RC2_TRIM", 1500f, MavParamType.MavParamTypeInt32),
        ("RC2_REV", 1f, MavParamType.MavParamTypeInt32),

        ("RC3_MIN", 1000f, MavParamType.MavParamTypeInt32),
        ("RC3_MAX", 1950f, MavParamType.MavParamTypeInt32),
        ("RC3_TRIM", 1500f, MavParamType.MavParamTypeInt32),
        ("RC3_REV", 1f, MavParamType.MavParamTypeInt32),

        ("RC4_MIN", 1000f, MavParamType.MavParamTypeInt32),
        ("RC4_MAX", 1950f, MavParamType.MavParamTypeInt32),
        ("RC4_TRIM", 1500f, MavParamType.MavParamTypeInt32),
        ("RC4_REV", 1f, MavParamType.MavParamTypeInt32),

        // Failsafe Configuration
        ("FS_OPTIONS", 0f, MavParamType.MavParamTypeInt32),   // Bitmask, each bit = mode
        ("FS_GCS_ENABLE", 1f, MavParamType.MavParamTypeInt32),
        ("FS_GCS_TIMEOUT", 5f, MavParamType.MavParamTypeReal32),
        
        // Accelerometer stuff
        ("INS_ACCL_ID", 67f, MavParamType.MavParamTypeInt32),  // whatever
        ("INS_ACCL_0_ID", 68f, MavParamType.MavParamTypeInt32),  // whatever
        ("INS_ACCOFFS_X", 0.01f, MavParamType.MavParamTypeReal32), // non-zero to pass calibration
        ("INS_ACCOFFS_Y", 0.01f, MavParamType.MavParamTypeReal32), // non-zero to pass calibration
        ("INS_ACCOFFS_Z", 0.01f, MavParamType.MavParamTypeReal32), // non-zero to pass calibration
        ("INS_POS1_X", 0f, MavParamType.MavParamTypeReal32),
        ("INS_POS1_Y", 0f, MavParamType.MavParamTypeReal32),
        ("INS_POS1_Z", 0f, MavParamType.MavParamTypeReal32),

        // Compass stuff 
        ("COMPASS_DEV_ID", 1024f, MavParamType.MavParamTypeInt32), // whatever
        ("COMPASS_DEV_ID2", 0f, MavParamType.MavParamTypeInt32),
        ("COMPASS_DEV_ID3", 0f, MavParamType.MavParamTypeInt32),

        ("COMPASS_USE", 1f, MavParamType.MavParamTypeInt32),

        ("COMPASS_OFS_X", 5.0f, MavParamType.MavParamTypeReal32), // non-zero to pass calibration
        ("COMPASS_OFS_Y", 10.0f, MavParamType.MavParamTypeReal32), // non-zero to pass calibration
        ("COMPASS_OFS_Z", -15.0f, MavParamType.MavParamTypeReal32), // non-zero to pass calibration

        ("COMPASS_OFS2_X", 1f, MavParamType.MavParamTypeReal32),
        ("COMPASS_OFS2_Y", 1f, MavParamType.MavParamTypeReal32),
        ("COMPASS_OFS2_Z", 1f, MavParamType.MavParamTypeReal32),

        ("COMPASS_OFS3_X", 0f, MavParamType.MavParamTypeReal32),
        ("COMPASS_OFS3_Y", 0f, MavParamType.MavParamTypeReal32),
        ("COMPASS_OFS3_Z", 0f, MavParamType.MavParamTypeReal32),

        ("COMPASS_DIA_X", 0f, MavParamType.MavParamTypeReal32),
        ("COMPASS_DIA_Y", 0f, MavParamType.MavParamTypeReal32),
        ("COMPASS_DIA_Z", 0f, MavParamType.MavParamTypeReal32),

        ("COMPASS_DEC", 0f, MavParamType.MavParamTypeReal32),  // Magnetic declination (radians)
        ("COMPASS_AUTODEC", 1f, MavParamType.MavParamTypeInt32),

        // Battery Stuff
        ("BATT_MONITOR", 0f, MavParamType.MavParamTypeUint8),   // Disabled to prevent low voltage pre-arm block
        ("BATT_VOLT_MSRC", 12600f, MavParamType.MavParamTypeReal32),

        // Gyroscope Stuff
        ("INS_GYRO_ID", 42f, MavParamType.MavParamTypeReal32),
        ("INS_GYRO_0_ID", 43f, MavParamType.MavParamTypeReal32),

        ("AHRS_ORIENTATION", 0f,   MavParamType.MavParamTypeInt32),
    ];


    private static RoverController.RoverMode ToRoverMode(ArduRoverMode mode) => mode switch
    {
        var m when m == ArduRoverMode.SmartRtl  => RoverController.RoverMode.RTL,
        var m when m == ArduRoverMode.Rtl       => RoverController.RoverMode.RTL,
        var m when m == ArduRoverMode.Auto      => RoverController.RoverMode.Auto,
        var m when m == ArduRoverMode.Guided    => RoverController.RoverMode.Guided,
        var m when m == ArduRoverMode.Manual    => RoverController.RoverMode.Manual,
        var m when m == ArduRoverMode.Steering  => RoverController.RoverMode.Manual,
        _                                       => RoverController.RoverMode.Hold
    };

    private static ArduRoverMode ToArduRoverMode(RoverController.RoverMode mode) => mode switch
    {
        RoverController.RoverMode.RTL    => ArduRoverMode.SmartRtl,
        RoverController.RoverMode.Auto   => ArduRoverMode.Auto,
        RoverController.RoverMode.Guided => ArduRoverMode.Guided,
        RoverController.RoverMode.Manual => ArduRoverMode.Manual,
        _                                => ArduRoverMode.Hold
    };

    // MAVLink mission item seq <-> index in RoverMission.Waypoints.
    // They differ as soon as the mission has items skipped on import (DO_*, etc.).
    private Dictionary<ushort, ushort> _seqToWaypoint = new();
    private static readonly List<ArduRoverMode> SupportedModes =
    [ ArduRoverMode.Manual
    //, ArduRoverMode.Steering, do we need it?
    , ArduRoverMode.Hold
    , ArduRoverMode.Guided
    , ArduRoverMode.Auto
    , ArduRoverMode.Follow
    , ArduRoverMode.Rtl
    , ArduRoverMode.SmartRtl
    //, ArduRoverMode.Initializing, do we need it??
    ];

    // TODO: Encapsulate these two collections into one entity somehow
    // These are handled inside Stride Execute() loop
    private readonly TimerCollection<int, RoverMavLinkConnection> messageTimers =
        new(TimeSpan.FromSeconds(1))
    {
        { ExtendedSysStatePacket.MessageId },
        { LocalPositionNedPacket.MessageId, c => c.SendLocalPosition() },
        { GlobalPositionIntPacket.MessageId, c => c.SendGlobalPosition() },
        { AttitudePacket.MessageId, c => c.SendAttitude() },
        { SysStatusPacket.MessageId, c => c.SendSysStatus() },
    };
    // Update called once and basically handled by services
    private readonly Dictionary<int, Func<RoverMavLinkConnection,TimeSpan, Task>> setMsgIntervalHandlers = new()
    {
        [HomePositionPacket.MessageId] = (c, i) => Task.CompletedTask,
        [HeartbeatPacket.MessageId] = (c, i) => c.UpdateHeartbeatInterval(i),
    };

    private class RoverModeHandler : IWorkModeHandler
    {
        private readonly ArduRoverMode _mode;

        public RoverModeHandler(Action<string> logCall, Action<ConnectionMsg> roverBusCall, ICustomMode mode)
        {
            LogCall = logCall;
            RoverBusCall = roverBusCall;
            if (mode is ArduRoverMode roverMode)
            {
                _mode = roverMode;
            }
            else
            {
                throw new ArgumentException($"Expected ArduRoverMode, got {mode?.GetType().Name}");
            }
        }
        public ArduRoverMode Mode => _mode;
        ICustomMode IWorkModeHandler.Mode => _mode;
        private Action<string> LogCall;
        private Action<ConnectionMsg> RoverBusCall;
        public Task Init(CancellationToken cancel)
        {
            LogCall($"Handler for {_mode.Name} mode created");
            RoverBusCall(new ConnectionMsg.SetMode(ToRoverMode(_mode)));
            return Task.CompletedTask;
        }

        public Task Destroy(CancellationToken cancel)
        {
            LogCall($"Handler for {_mode.Name} mode destroyed");
            //if (mode == ArduCopterMode.Guided)
            return Task.CompletedTask;
        }
        public void Dispose()
        {

        }
    }

    public override async Task Execute()
    {
        var tcs = new TaskCompletionSource();
        _cts = new CancellationTokenSource();
        _cts.Token.Register(() => tcs.TrySetCanceled());

        var messageFactory = MavlinkV2Protocol.CreateMessageFactory();
        var protocol = Protocol.Create(builder =>
        {
            builder.SetTimeProvider(TimeProvider.System);
            builder.RegisterMavlinkV2Protocol(messageFactory);
            builder.Features.RegisterBroadcastFeature<MavlinkMessage>();
            builder.Formatters.RegisterSimpleFormatter();
        });
        var router = SetupRouter(protocol);
        var core = new CoreServices(
            router,
            messageFactory,
            new PacketSequenceCalculator(),
            logFactory: null,
            timeProvider: TimeProvider.System,
            new DefaultMeterFactory()
        );

        _serverDevice = ServerDevice.Create(
            MavlinkId,
            core,
            builder =>
            {
                _heartbeatConfig = new MavlinkHeartbeatServerConfig();
                UpdateHeartbeatInterval(TimeSpan.FromSeconds(1));
                builder.RegisterHeartbeat(_heartbeatConfig);
                builder.RegisterParams();
                builder.RegisterCommand();
                builder.RegisterCommandIntEx();
                builder.RegisterCommandLongEx();
                builder.RegisterMission();
                builder.RegisterMissionEx();
                //builder.RegisterMissionClient();
                //builder.Register<MissionClient>(x => { });
                //builder.Register<MissionClientEx>(x => { });
                builder.RegisterStatus();

                // Can't use the standard mode microservice since it got mode mapping implemented
                // only for Px4 and ArduCopter, and we need ArduPilotMega Drones.
                // TODO: Perhaps make our own microservice OR implement RoverMode : ICustomMode?

                builder.RegisterMode(
                    ArduRoverMode.Hold,
                    SupportedModes,
                    mode => new RoverModeHandler(message => Log.Info(message), MissionBusAdapter.Send, mode)
                );

                //builder.RegisterFtpEx(); // File transfer
                //builder.RegisterGbsEx(); //GBS (Ground Control Station)   
                builder.RegisterDiagnostic();
                //builder.Register((id, _, _) => new DiagnosticServer(id, new DiagnosticServerConfig(), core));

                //RSGA (Radiosonde Ground Apparatus) -- e.g. radio track points?
                //builder.RegisterRsgaEx();     
                //builder.RegisterV2Ext();
                //builder.Register<DgpsServer>();
                // Currently unavailable in asv-mavlink:
                //builder.Register<ControlServer>();
                // Currently unavailable in asv-mavlink:
                //builder.Register<TelemetryServer>();
            });

        await SetupHeartbeatService();
        await SetupParamsService();
        await SetupCommandService();
        await SetupMissionService();
        await SetupStatusService();
        await SetupModeService();
        SetupControllerModeFeedback();
        SetupCompanionHandlers();
        await SetupDiagnostic();
        //await SetupMission(); -- already handled by MissionEx
        //await SetupFileTransfer()

        // TODO: Match frequencies:
        // HEARTBEAT, SYS_STATUS: 1 Hz
        // GLOBAL_POSITION_INT, LOCAL_POSITION_NED: 2-5 Hz
        // ATTITUDE: 10-20 Hz

        while (Game.IsRunning && !_cts.IsCancellationRequested)
        {
            await messageTimers.TickAsync(Game.UpdateTime.Total, this);
            CheckCompanionLink();
            await Script.NextFrame();
        }

        await _cts.CancelAsync();
        //_router.Dispose(); TBD ???
        // TODO: properly dispose all subscriptions and resources, including Setup*() method calls
        // TODO: Check _cts is propagated everywhere
    }

    private Task UpdateHeartbeatInterval(TimeSpan interval)
    {
        // 0 means default rate; heartbeat can't be switched off
        if (interval <= TimeSpan.Zero) interval = TimeSpan.FromSeconds(1);
        _heartbeatConfig.HeartbeatRateMs = (int)interval.TotalMilliseconds;
        return Task.CompletedTask;
    }

    // Mode changes made by the rover itself (keyboard, mission finished) must reach GCS via heartbeat
    private void SetupControllerModeFeedback()
    {
        var heartbeatService = _serverDevice.GetHeartbeat();
        MissionBusAdapter.FromController
            .OfType<ControllerMsg, ControllerMsg.ModeChanged>()
            .Subscribe(m => heartbeatService.Set(ToArduRoverMode(m.Mode).Fill));
    }

    private void SetupCompanionHandlers()
    {
        var connection = _serverDevice.Context.Connection;
        connection.OnRxMessage
            .FilterByType<SetPositionTargetLocalNedPacket>()
            .Subscribe(HandleSetPositionTarget);
        connection.OnRxMessage
            .FilterByType<HeartbeatPacket>()
            .Where(p => p.Payload.Type == MavType.MavTypeOnboardController)
            .Subscribe(_ => Volatile.Write(ref _lastCompanionHeartbeatMs, Environment.TickCount64));
    }

    // ArduRover GUIDED semantics: type_mask says which fields are used; only velocity + yaw rate supported
    private void HandleSetPositionTarget(SetPositionTargetLocalNedPacket packet)
    {
        var p = packet.Payload;
        LogNavCommand(p);
        if (p.TargetSystem != MavlinkId.SystemId)
        {
            return;
        }
        if (p.CoordinateFrame is not (MavFrame.MavFrameBodyOffsetNed or MavFrame.MavFrameBodyNed))
        {
            Log.Warning($"SET_POSITION_TARGET_LOCAL_NED: unsupported frame {p.CoordinateFrame}");
            return;
        }
        var mask = p.TypeMask;
        float vx = mask.HasFlag(PositionTargetTypemask.PositionTargetTypemaskVxIgnore) ? 0f : p.Vx;
        float yawRate = mask.HasFlag(PositionTargetTypemask.PositionTargetTypemaskYawRateIgnore) ? 0f : p.YawRate;
        float maxSpeed = GetParam("WP_SPEED");
        MissionBusAdapter.Send(new ConnectionMsg.SetVelocity(Math.Clamp(vx, -maxSpeed, maxSpeed), yawRate));
    }

    // Throttled: CC sends these at 10-20 Hz
    private void LogNavCommand(SetPositionTargetLocalNedPayload p)
    {
        _navCommandsCount++;
        var now = Environment.TickCount64;
        if (now - _navCommandsLogMs < 1000) return;
        Log.Info($"SET_POSITION_TARGET_LOCAL_NED x{_navCommandsCount}/s: " +
            $"target {p.TargetSystem}/{p.TargetComponent}, frame {p.CoordinateFrame}, " +
            $"mask {(ulong)p.TypeMask}, vx {p.Vx:0.##}, yaw_rate {p.YawRate:0.##}");
        _navCommandsCount = 0;
        _navCommandsLogMs = now;
    }

    private void CheckCompanionLink()
    {
        var lastMs = Volatile.Read(ref _lastCompanionHeartbeatMs);
        if (lastMs < 0) return;
        bool alive = Environment.TickCount64 - lastMs < CompanionTimeoutSeconds * 1000;
        if (alive && !_companionConnected)
        {
            _companionConnected = true;
            OnCompanionConnected();
        }
        else if (!alive && _companionConnected)
        {
            _companionConnected = false;
            OnCompanionLost();
        }
    }

    private void OnCompanionConnected()
    {
        Log.Info("Companion computer connected");
        // TBD: notify server/stop?
    }

    private void OnCompanionLost()
    {
        Log.Warning($"Companion computer heartbeat lost for {CompanionTimeoutSeconds} s");
        // TBD: notify server/stop?
    }

    public float GetParam(string name)
    {
        lock (_paramsLock)
        {
            return MAVLINK_PARAMETERS[FindParamIndex(name)].Value;
        }
    }

    private int FindParamIndex(string name) => Array.FindIndex(MAVLINK_PARAMETERS, p => p.Name == name) switch
    {
        < 0 => throw new KeyNotFoundException($"Unknown parameter {name}"),
        var i => i
    };

    private async Task SetupDiagnostic()
    {
        //DiagnosticServer diagnosticService = _serverDevice.Get<DiagnosticServer>();
        var diagnosticService = _serverDevice.GetDiagnostic();
        if (!diagnosticService.IsInit) await diagnosticService.Init(_cts.Token);

        //diagnosticService.Send("")

        diagnosticService.Start();
    }

    private IProtocolRouter SetupRouter(IProtocolFactory protocol)
    {
        Log.Info($"Listening on {LocalHost}:{LocalPort} (Rover)");
        Log.Info($"Sending to {RemoteHost}:{RemotePort} (GCS)");
        Log.Info($"Listening on {CompanionLocalHost}:{CompanionLocalPort} (CC), replies to {CompanionRemoteHost}:{CompanionRemotePort}");

        var router = protocol.CreateRouter("ROUTER");
        router.AddUdpPort(p =>
        {
            p.Query.Set("rhost", RemoteHost);
            p.Query.Set("rport", RemotePort.ToString());
            p.Host = LocalHost;
            p.Port = LocalPort;
        });
        router.AddUdpPort(p =>
        {
            p.Query.Set("rhost", CompanionRemoteHost);
            p.Query.Set("rport", CompanionRemotePort.ToString());
            p.Host = CompanionLocalHost;
            p.Port = CompanionLocalPort;
        });

        foreach (var port in router.Ports)
        {
            port.EndpointAdded.Subscribe(ep =>
            {
                if (ep.GetPortId() == LocalPort.ToString()) return;
                Log.Info($"Endpoint added: {ep.DisplayName}");
            });
            port.EndpointRemoved.Subscribe(ep =>
            {
                if (ep.GetPortId() == LocalPort.ToString()) return;
                Log.Info($"Endpoint removed: {ep.DisplayName}");
            });
        }

        router.OnRxMessage.Subscribe(async msg =>
        {
            try
            {
                // TODO: Pay attention to SystemId/ComponentId
                if (msg is not MavlinkV2Message mavlinkMsg || mavlinkMsg.FullId == MavlinkId)
                {
                    return;
                }
                // Handled before the mute filter: muting only hides the log noise
                if (msg is FileTransferProtocolPacket ftpPacket)
                {
                    var responsePacket = new FileTransferProtocolPacket();
                    responsePacket.Payload.TargetSystem = ftpPacket.SystemId;
                    responsePacket.Payload.TargetComponent = ftpPacket.ComponentId;
                    responsePacket.Payload.TargetNetwork = ftpPacket.Payload.TargetNetwork;

                    // Byte 0: 0x84 (NAK response), Byte 2: Error code (e.g., Fail = 1 or NoSessionsAvailable = 3)
                    responsePacket.Payload.Payload[0] = 0x84; // NAK
                    responsePacket.Payload.Payload[2] = 3;   // Fail / Unsupported error code

                    await _serverDevice.Context.Connection.Send(responsePacket);
                    return;
                }
                if (MUTED_MESSAGES.Contains(msg.Name))
                {
                    return;
                }
                Log.Info($"Received {mavlinkMsg.Name} from ({mavlinkMsg.SystemId}, {mavlinkMsg.ComponentId})");
                if (msg is CommandLongPacket cmdLong)
                {
                    Log.Info($"Mavlink CMD_LONG: {cmdLong.Payload.Command}, " +
                        $"Params: {cmdLong.Payload.Param1}:" +
                        $"{cmdLong.Payload.Param2}:" +
                        $"{cmdLong.Payload.Param3}:" +
                        $"{cmdLong.Payload.Param4}:" +
                        $"{cmdLong.Payload.Param5}:" +
                        $"{cmdLong.Payload.Param6}:" +
                        $"{cmdLong.Payload.Param7}:");
                }
                else if (msg is CommandIntPacket cmdInt)
                {
                    Log.Info($"Mavlink CMD_INT: {cmdInt.Payload.Command}, " +
                        $"Params: {cmdInt.Payload.Param1}:" +
                        $"{cmdInt.Payload.Param2}:" +
                        $"{cmdInt.Payload.Param3}:" +
                        $"{cmdInt.Payload.Param4}");
                }
            }
            catch (Exception e)
            {
                Log.Error($"Failed to handle {msg.Name}: {e.Message}");
            }
        });
        router.OnTxMessage.Subscribe(msg =>
        {
            if (msg is MavlinkV2Message mavlinkMsg && mavlinkMsg.FullId == MavlinkId)
            {
                if (MUTED_MESSAGES.Contains(msg.Name))
                {
                    return;
                }
                else if (msg is StatustextPacket statusMsg)
                {
                    Log.Info($"Sent status msg [{statusMsg.Payload.Severity}]: {string.Concat(statusMsg.Payload.Text)}");
                }
                Log.Info($"Transmitted {msg.Name}");
            }
        });
        return router;
    }

    private async Task SetupFileTransfer()
    {
        var ftpService = _serverDevice.GetFtpEx();
        if (!ftpService.IsInit) await ftpService.Init(_cts.Token);
        ftpService.Start();
    }

    private async Task SetupParamsService()
    {
        // Base ParamsServer only filters packets, every reply is on us.
        // TODO: Use IParamsServerEx
        var paramsService = _serverDevice.GetParams();
        paramsService.OnParamRequestRead.SubscribeAwait(async (request, ct) =>
        {
            var name = MavlinkTypesHelper.GetString(request.Payload.ParamId);
            var index = request.Payload.ParamIndex >= 0
                ? request.Payload.ParamIndex
                : Array.FindIndex(MAVLINK_PARAMETERS, p => p.Name == name);
            if (index < 0 || index >= MAVLINK_PARAMETERS.Length)
            {
                Log.Warning($"Parameter read requested for unknown {name} ({request.Payload.ParamIndex})");
                return;
            }
            Log.Info($"Parameter read requested: {MAVLINK_PARAMETERS[index].Name}");
            await SendParam(paramsService, (ushort)index, ct);
        });
        paramsService.OnParamRequestList.SubscribeAwait(async (req, ct) =>
        {
            Log.Info("Parameter list requested");
            for (ushort i = 0; i < MAVLINK_PARAMETERS.Length; i++)
            {
                await SendParam(paramsService, i, ct);
                await Task.Delay(10, ct);
            }
        });
        paramsService.OnParamSet.SubscribeAwait(async (packet, ct) =>
        {
            var name = MavlinkTypesHelper.GetString(packet.Payload.ParamId);
            var index = Array.FindIndex(MAVLINK_PARAMETERS, p => p.Name == name);
            if (index < 0)
            {
                Log.Warning($"Parameter set for unknown {name} ignored");
                return;
            }
            lock (_paramsLock)
            {
                MAVLINK_PARAMETERS[index].Value = packet.Payload.ParamValue;
            }
            Log.Info($"Parameter set: {name} = {packet.Payload.ParamValue}");
            await SendParam(paramsService, (ushort)index, ct);
        });
        await paramsService.Init(_cts.Token);
        paramsService.Start();
    }

    private ValueTask SendParam(IParamsServer paramsService, ushort index, CancellationToken ct)
    {
        (string Name, float Value, MavParamType Type) param;
        lock (_paramsLock)
        {
            param = MAVLINK_PARAMETERS[index];
        }
        return paramsService.SendParamValue(p =>
        {
            MavlinkTypesHelper.SetString(p.ParamId, param.Name);
            p.ParamValue = param.Value;
            p.ParamType = param.Type;
            p.ParamCount = (ushort)MAVLINK_PARAMETERS.Length;
            p.ParamIndex = index;
        }, ct);
    }

    private async Task SetupStatusService()
    {
        var statusService = _serverDevice.GetStatus();
        if (!statusService.IsInit) await statusService.Init(_cts.Token);
        //statusService.
        //statusService.Info("Rover is OK");
        statusService.Start();
    }

    private async Task SetupHeartbeatService()
    {
        var heartbeatService = _serverDevice.GetHeartbeat();
        if (!heartbeatService.IsInit) await heartbeatService.Init(_cts.Token);
        heartbeatService.Set(hb =>
        {
            var modeService = _serverDevice.GetMode();
            modeService.CurrentMode.CurrentValue.Mode.Fill(hb);
            
            hb.Type = MavType.MavTypeGroundRover;
            // QGC has hardcoded mode flags from Ardupilot
            //hb.Autopilot = MavAutopilot.MavAutopilotArdupilotmega;
            hb.Autopilot = MavAutopilot.MavAutopilotArdupilotmega;
            hb.SystemStatus = MavState.MavStateActive;
            hb.MavlinkVersion = 3;
        });
        _serverDevice.GetCommand();       
        heartbeatService.Start();
    }

    private TPacket createPacket<TPacket, TPayload>(
        Action<TPayload, TransformComponent, RigidbodyComponent> packer)
        where TPacket : MavlinkV2Message<TPayload>, new()
        where TPayload : IPayload
    {
        // TODO: This should set seq, etc.? But not doing it. What's the point then?
        //var packet = _serverDevice.Context.MessageFactory.Create(GlobalPositionIntPacket.MessageId);
        //var payload = (GlobalPositionIntPayload)packet.GetPayload();

        var packet = new TPacket
        {
            SystemId = MavlinkId.SystemId,
            ComponentId = MavlinkId.ComponentId,
            Sequence = _serverDevice.Context.Sequence.GetNextSequenceNumber()
        };

        var t = Entity.Transform;
        var rb = Entity.Get<RigidbodyComponent>();
        var payload = (TPayload)packet.GetPayload();
        packer(payload, t, rb);

        // Hold on with metaprogramming black magic here due to possible performance impact
        //payload.VisitFields((s, ft) => { 
        //    if(ft.Name == "TimeBootMs")
        //    {
        //        var f = s.Peek();
        //        var prop = f.GetType().GetProperty(ft.Name);
        //        prop.SetValue(f, (uint)Game.UpdateTime.Total.TotalMilliseconds);
        //    }
        //});

        return packet;
    }

    private async Task SetupCommandService()
    {

        var commandIntService = _serverDevice.GetCommandIntEx();
        if (!commandIntService.IsInit) await commandIntService.Init(_cts.Token);
        commandIntService[MavCmd.MavCmdGetHomePosition] = async (id, packet, ct) =>
        {
            Log.Info("Get home called");
            return CommandResult.Accepted;
        };
        commandIntService[MavCmd.MavCmdDoSetHome] = async (id, packet, ct) =>
        {
            Log.Info("Set home called");
            return CommandResult.Accepted;
        };
        commandIntService.Start();

        var commandLongService = _serverDevice.GetCommandLongEx();
        if (!commandLongService.IsInit) await commandLongService.Init(_cts.Token);
        commandLongService[MavCmd.MavCmdRequestMessage] = async (id, packet, ct) =>
        {
            var messageId = packet.Payload.Param1;
            switch (messageId)
            {
                case AutopilotVersionPacket.MessageId:
                    Log.Info("Requested Autopilot Version");
                    await SendAutopilotVersion();
                    return CommandResult.Accepted;
                case 395: // URI pointing to a JSON metadata (old)
                    return CommandResult.Unsupported;
                case 397: // URI pointing to a JSON metadata (recent)
                    return CommandResult.Unsupported;
                case 280: // GIMBAL_MANAGER_INFORMATION
                    return CommandResult.Unsupported;
                case 435: // AVAILABLE_MODES
                    await SendAvailableModes();
                    return CommandResult.Accepted;
                default:
                    Log.Info($"Requested unhandled message {messageId}");
                    return CommandResult.Unsupported;
            }

        };
        commandLongService[MavCmd.MavCmdRequestAutopilotCapabilities] = async (id, packet, ct) =>
        {
            await SendAutopilotVersion();
            return CommandResult.Accepted;
        };
        commandLongService[MavCmd.MavCmdDoSetMode] = async (id, packet, ct) =>
        {
            Log.Info("Set mode called (LONG)");
            var modeService = _serverDevice.GetMode();
            var mode_code = (int)packet.Payload.Param2;
            var mode = ArduRoverMode.FromInt(mode_code);
            if (mode is null || !modeService.AvailableModes.Contains(mode))
            {
                Log.Info($"Bad mode: {mode_code}");
                return CommandResult.Denied;
            }
            // From the docs (ModeServer.md):
            // > The current `ModeServer.SetMode` implementation has two known limitations:
            // after a different mode handler is initialized successfully, it is not assigned to `CurrentMode`, 
            // so the previous mode remains in outgoing heartbeats;
            // Which is quite bizarre TBH
            await modeService.SetMode(mode, null, _cts.Token);

            // NB: hbService.SetCustomMode() is a utility function used
            // with firmwares that pack multiple bits inside CustomMode msg, e.g. PX4.
            var hbService = _serverDevice.GetHeartbeat();
            hbService.Set(mode.Fill);
            Log.Info($"Changed mode to {mode.Name}");
            return CommandResult.Accepted;
        };
        commandLongService[MavCmd.MavCmdSetMessageInterval] = async (id, packet, ct) =>
        {
            var messageId = (int)packet.Payload.Param1;
            // MAV_CMD_SET_MESSAGE_INTERVAL: microseconds; 0 = default rate, -1 = disable
            var intervalUs = (long)packet.Payload.Param2;
            if (messageTimers.Contains(messageId))
            {
                messageTimers.PostIntervalMicroseconds(messageId, intervalUs);
                return CommandResult.Accepted;
            } 
            else if (setMsgIntervalHandlers.TryGetValue(messageId, out var handler))
            {
                await handler(this, TimeSpan.FromMicroseconds(intervalUs));
                return CommandResult.Accepted;
            }
            else
            {
                Log.Warning($"Requested to set interval for unsupported message {messageId}");
                return CommandResult.Unsupported;
            }            
        };
        commandLongService[MavCmd.MavCmdComponentArmDisarm] = async (id, packet, ct) =>
        {
            var armed = packet.Payload.Param1 == 1;
            Log.Info($"Arm/disarm requested: {packet.Payload.Param1}");
            var hbService = _serverDevice.GetHeartbeat();
            hbService.Set(hb =>
            {
                if (armed)
                {
                    hb.BaseMode |= MavModeFlag.MavModeFlagSafetyArmed;
                }
                else
                {
                    hb.BaseMode &= ~MavModeFlag.MavModeFlagSafetyArmed;
                }                
            });
            return CommandResult.Accepted;
        };
        // TODO: Duplicates missionServiceEx[MavCmd.MavCmdNavReturnToLaunch]!
        commandLongService[MavCmd.MavCmdNavReturnToLaunch] = async (id, packet, ct) =>
        {
            Log.Info($"Mission RTL");
            MissionBusAdapter.Send(new ConnectionMsg.SetMode(RoverController.RoverMode.RTL));
            return CommandResult.Accepted;
        };
        commandLongService.Start();
    }
    
    private async Task SendAvailableModes()
    {
        var modeService = _serverDevice.GetMode();
        List<ArduRoverMode> modes = SupportedModes;

        for (int i = 0; i < SupportedModes.Count; i++)
        {
            var mode = SupportedModes[i];
            var packet = createPacket<AvailableModesPacket, AvailableModesPayload>((payload, t, rb) =>
            {
                payload.StandardMode = mode.ToStandardMode();
                payload.CustomMode = (uint)mode.CustomMode;
                payload.ModeIndex = (byte)(i + 1);
                payload.NumberModes = (byte)modes.Count;
                payload.Properties = 0;

                Array.Clear(payload.ModeName, 0, payload.ModeName.Length);
                System.Text.Encoding.ASCII.GetBytes(mode.Name).AsSpan().CopyTo(payload.ModeName);
            });

            await _serverDevice.Context.Connection.Send(packet);
        }
    }

    private async Task SetupMissionService()
    {
        var missionServiceEx = _serverDevice.GetMissionEx();

        var missionService = missionServiceEx.Base;
        //var missionService = _serverDevice.GetMission();

        // --- CHANGE ACTIVE ITEM ---
        // COMMAND_LONG (MAV_CMD_DO_SET_MISSION_CURRENT) -> COMMAND_ACK + MISSION_CURRENT (Broadcast)

        missionServiceEx[MavCmd.MavCmdNavWaypoint] = async (item, ct) =>
        {
            Log.Info($"Moving to waypoint {item.Seq} ({item.X}, {item.Y})");
            if (!_seqToWaypoint.TryGetValue(item.Seq, out var waypointIndex))
            {
                Log.Warning($"Mission item {item.Seq} has no matching rover waypoint");
                return;
            }
            var controllerListener = MissionBusAdapter.FromController
                .Where(m =>
                    m is ControllerMsg.Fail
                    || m is ControllerMsg.WaypointReached r
                    && r.Seq == waypointIndex
                ).FirstAsync(ct);
            MissionBusAdapter.Send(new ConnectionMsg.ChangeWaypoint(waypointIndex));
            try
            {
                var controllerMsg = await controllerListener;
                if (controllerMsg is ControllerMsg.Fail f)
                {
                    Log.Error($"Waypoint execution failed: {f.Reason}");
                    //throw new InvalidOperationException(f.Reason);
                }
                    
            }
            catch (OperationCanceledException) when (ct.IsCancellationRequested)
            {
                Log.Warning($"Waypoint {item.Seq} cancelled.");
                MissionBusAdapter.Send(new ConnectionMsg.CancelMission());
                //throw;
            }            
        };
        missionServiceEx[MavCmd.MavCmdMissionStart] = async (item, ct) =>
        {
            Log.Info($"Mission START");
            missionService.Start();
            MissionBusAdapter.Send(new ConnectionMsg.StartMission());
            //await Task.Delay(TimeSpan.FromSeconds(3), ct);
            // TODO: send MAV_RESULT_ACCEPTED? Or is it done by mission service?
        };
        missionServiceEx[MavCmd.MavCmdNavReturnToLaunch] = async (item, ct) =>
        {
            Log.Info($"Mission RTL");
            MissionBusAdapter.Send(new ConnectionMsg.SetMode(RoverController.RoverMode.RTL));
        };
        //missionServiceEx[MavCmd.MavCmdDoSetMode] = async (item, ct) =>
        //{

        //    Log.Info($"SMART_RTL mode enabled");
        //    await Task.Delay(TimeSpan.FromSeconds(3), ct);
        //};
        missionServiceEx.State.Subscribe(m => 
        {
            Log.Info($"Mission state changed: {m}");
            ConnectionMsg command = m switch
            {
                MissionServerState.Idle => new ConnectionMsg.PauseMission(),
                MissionServerState.Canceled => new ConnectionMsg.CancelMission(),
                MissionServerState.Running => new ConnectionMsg.StartMission(),
                MissionServerState.CompleteSuccess => new ConnectionMsg.FinishMission(),
                _ => throw new NotImplementedException(),
            };
            MissionBusAdapter.Send(command);
        });
        missionServiceEx.Current.Subscribe(m =>
        {
            Log.Info($"Current mission item changed: {m}");
            if (!_seqToWaypoint.TryGetValue(m, out var waypointIndex))
            {
                Log.Info($"Mission item {m} has no matching rover waypoint");
                return;
            }
            MissionBusAdapter.Send(new ConnectionMsg.ChangeWaypoint(waypointIndex));
        });
        missionServiceEx.Items.CollectionChanged += (in e) =>
        {
            switch (e.Action, e.IsSingleItem)
            {
                case (NotifyCollectionChangedAction.Add, true):
                    {
                        Log.Info($"Mission item added: {e.NewItem.Seq}");
                        break;
                    }
                case (NotifyCollectionChangedAction.Add, false):
                    {
                        var new_items = e.NewItems.ToArray().Select(i => i.Seq);
                        Log.Info($"Mission items added: {string.Join(",", new_items)}");
                        break;
                    }                    
                case (NotifyCollectionChangedAction.Remove, true):
                    {
                        Log.Info($"Mission item removed: {e.OldItem.Seq}");
                        break;
                    }
                case (NotifyCollectionChangedAction.Remove, false):
                    {
                        var old_items = e.OldItems.ToArray().Select(i => i.Seq);
                        Log.Info($"Mission items removed: {string.Join(",", old_items)}");
                        break;
                    }
                case (NotifyCollectionChangedAction.Replace or NotifyCollectionChangedAction.Reset, _):
                    {
                        var new_items = e.NewItems.ToArray().Select(i => i.Seq);
                        var old_items = e.OldItems.ToArray().Select(i => i.Seq);
                        Log.Info($"Mission item changed: {string.Join(",", old_items)} => {string.Join(",", new_items)}");
                        break;
                    }
                default:
                    throw new NotImplementedException();
            }
        };
        missionServiceEx.Reached.Subscribe(m =>
        {
            Log.Info($"Mission waypoint reached: {m}");
        });
        // missionService.OnMissionAck handles RX channel only
        missionService.Core.Connection.OnTxMessage
            .FilterByType<MissionAckPacket>()
            .Where(p => p.FullId == MavlinkId)
            .Subscribe(msg =>
        {
        if (missionServiceEx.Items.Count == 0)
        {
            // Mission cleared
            return;
        }
        var originalWaypoints = missionServiceEx.Items
            .Select(i => (i.X, i.Y, i.Command))
            .ToList();
        Log.Info($"Mavlink mission endpoints: {string.Join(", ", originalWaypoints)}");

        var points = originalWaypoints
            .Select(wp => PositionUtils.MavlinkToStride(wp.X, wp.Y).XZ())
            .ToList();

        // By MAVLINK convention, wp 0 is home
        var homePos = points[0];
        List<Vector2> strideWaypoints = [homePos];
        Dictionary<ushort, ushort> seqToWaypoint = new() { [0] = 0 };
        for (int i = 1; i < originalWaypoints.Count; i++)
        {
            switch (originalWaypoints[i].Command)
            {
                case MavCmd.MavCmdDoSetHome:
                    homePos = points[i];
                    strideWaypoints[0] = homePos;
                    seqToWaypoint[(ushort)i] = 0;
                    break;
                case MavCmd.MavCmdNavWaypoint:
                    seqToWaypoint[(ushort)i] = (ushort)strideWaypoints.Count;
                    strideWaypoints.Add(points[i]);
                    break;
                //ArduPilotCmd.SmartRtl?
                case MavCmd.MavCmdNavReturnToLaunch:
                    //strideWaypoints.Add(homePos);
                    // Quick and dirty fix to match wp count in both lists
                    seqToWaypoint[(ushort)i] = (ushort)strideWaypoints.Count;
                    strideWaypoints.Add(points[i-1]);
                    //strideWaypoints.AddRange(strideWaypoints.Reverse<Vector2>().Skip(1));
                    break;
                default:
                    // TODO:
                    // NAV_LOITER_UNLIM, NAV_LOITER_TIME
                    // NAV_DELAY
                    // NAV_RETURN_TO_LAUNCH
                    // DO_JUMP/177 -- jump to %seq%
                    // DO_CHANGE_SPEED, DO_SET_SERVO, DO_SET_RELAY, DO_SET_CAM_TRIGG_DIST, ...
                    // CONDITION_DELAY/112, CONDITION_DISTANCE/114, CONDITION_YAW/115
                    Log.Info($"Skipped mission item {i} ({originalWaypoints[i].Command})");
                    break;
                }
            }
            Log.Info($"Stride mission endpoints: {string.Join(", ", strideWaypoints)}");
            _seqToWaypoint = seqToWaypoint;
            var mission = new RoverMission(strideWaypoints);
            MissionBusAdapter.Send(new ConnectionMsg.LoadMission(mission));
        });
        missionService.OnMissionClearAll.Subscribe(async msg =>
        {
            MissionBusAdapter.Send(new ConnectionMsg.ClearMission());
            // Shouldn't this be handled by missionServiceEx? -- seems it doesn't though.
            //var cts = new CancellationTokenSource();
            // Use global CTS?
            //missionServiceEx.StopMission(cts.Token);
            //missionServiceEx.ClearItems();
            await missionService.SendMissionAck(MavMissionResult.MavMissionAccepted, msg.SystemId, msg.ComponentId);
        });
        //missionService.OnMissionSetCurrent -- lifted to missionServiceEx.Current
        
        Log.Info($"Mission service started, available commands: {string.Join(", ", missionServiceEx.SupportedCommands)}");
        await missionServiceEx.Init(_cts.Token);
        missionServiceEx.Start();
    }

    // Basically this is handled by the MissionServerEx
    // Let's save this code unused by now, just in case we'll need something more customizable later
    private async Task SetupMission()
    {
        // --- LOAD (GCS -> Rover) ---
        // MISSION_COUNT -> MISSION_REQUEST_INT -> [MISSION_ITEM_INT x N] -> MISSION_ACK (Rover)
        var missionService = _serverDevice.GetMission();
        await missionService.Init(_cts.Token);
        var mission = new ConcurrentDictionary<ushort, ServerMissionItem>();

        using var onMissionCount =
            missionService.OnMissionCount.SubscribeAwait(async (req, ct) =>
            {
                ushort itemsCount = req.Payload.Count;
                Log.Info($"Mission COUNT {itemsCount}");
                var missionType = req.Payload.MissionType;
                for (ushort i = 0; i < itemsCount; i++)
                {
                    var item = await missionService.RequestMissionItem(i, missionType);
                    Log.Info($"Mission item {i + 1}/{itemsCount} received");
                }
                await missionService.SendMissionAck(MavMissionResult.MavMissionAccepted);
                // TODO: Check that GCS and Rover COUNT match
            });

        using var onMissionRequest =
            missionService.OnMissionRequestInt.SubscribeAwait(async (req, ct) =>
            {
                Log.Info($"Mission REQUEST_INT {req.Payload.Seq}");
                mission.TryGetValue(req.Payload.Seq, out var item);
                if (item is null)
                {
                    Log.Warning($"Requested mission item {req.Payload.Seq} not found.");
                    await missionService.SendMissionAck(MavMissionResult.MavMissionInvalidSequence);
                    return;
                }
                await missionService.SendMissionItemInt(item, cancel: ct);
            });


        using var onMissionAck =
            missionService.OnMissionAck.SubscribeAwait(async (req, ct) =>
            {
                Log.Info("Mission ACK");
            });

        // --- DOWNLOAD (Rover -> GCS) ---
        // MISSION_REQUEST_LIST -> MISSION_COUNT -> [MISSION_REQUEST_INT x N] -> [MISSION_ITEM_INT x N] -> MISSION_ACK (GCS)

        using var onMissionList =
            missionService.OnMissionRequestList.SubscribeAwait(async (req, ct) =>
            {
                Log.Info("Mission LIST");
                await missionService.SendMissionCount((ushort)mission.Count);
                foreach (var item in mission.Values)
                {
                    // It's disadvised to send these concurrently
                    // TODO: specify target system id and component id to GCS
                    await missionService.SendMissionItemInt(item, cancel: ct);
                }
                await missionService.SendMissionAck(MavMissionResult.MavMissionAccepted);
            });


        // --- CLEAR ---
        // MISSION_CLEAR_ALL -> MISSION_ACK (Rover)

        using var onMissionClear =
            missionService.OnMissionClearAll.SubscribeAwait(async (req, ct) =>
            {
                Log.Info("Mission COUNT");
                //items.Clear();
                await missionService.SendMissionAck(
                    MavMissionResult.MavMissionAccepted,
                    req.SystemId,
                    req.ComponentId
                );
            });

        missionService.Start();
    }

    private async Task SetupModeService()
    {
        var modeService = _serverDevice.GetMode();
        if (!modeService.IsInit) await modeService.Init(_cts.Token);

        //await modeService.SetMode(ArduCopterMode.Loiter, handler =>
        //{
        //    Console.WriteLine("Mode change requested: Loiter");
        //    // optional: configure handler / initial state
        //});
        modeService.CurrentMode.Subscribe(modeHandler =>
        {
            var mavlinkMode = (ArduRoverMode)modeHandler.Mode;
            Log.Info($"Current mode change request: {mavlinkMode.Name}");
            MissionBusAdapter.Send(new ConnectionMsg.SetMode(ToRoverMode(mavlinkMode)));
        });

        modeService.Start();
        var modesList = string.Join(", ", modeService.AvailableModes.Select(m => m.Name));
        Log.Info($"Started modes microservice. Supported modes: {modesList}");
    }

    protected async Task SendLocalPosition()
    {
        var packet = createPacket<LocalPositionNedPacket, LocalPositionNedPayload>((payload, t, rb) =>
        {
            var p = t.Position / GpsLoader.Scale;
            payload.X = -p.Z;
            payload.Y = p.X;
            payload.Z = -p.Y;
            var v = rb.LinearVelocity / GpsLoader.Scale;
            payload.Vx = -v.Z;
            payload.Vy = v.X;
            payload.Vz = -v.Y;
            payload.TimeBootMs = (uint)Game.UpdateTime.Total.TotalMilliseconds;
        });
        await _serverDevice.Context.Connection.Send(packet);
    }

    protected async Task SendGlobalPosition()
    {
        var packet = createPacket<GlobalPositionIntPacket, GlobalPositionIntPayload>((payload, t, rb) =>
        {
            (payload.Lat, payload.Lon, payload.Alt, payload.RelativeAlt) = 
                PositionUtils.StrideToMavlink(t.Position);

            var v = rb.LinearVelocity / GpsLoader.Scale;
            payload.Vx = (short)(-v.Z * 100);
            payload.Vy = (short)(v.X * 100);
            payload.Vz = (short)(-v.Y * 100);

            var forward = t.WorldMatrix.Forward;
            float theta = (float)Math.Atan2(forward.X, -forward.Z);
            float hdg = MathUtil.RadiansToDegrees(theta);
            hdg = (hdg % 360f + 360f) % 360f;
            payload.Hdg = (ushort)Math.Min(hdg * 100f, 35999f);

            payload.TimeBootMs = (uint)Game.UpdateTime.Total.TotalMilliseconds;
        });
        await _serverDevice.Context.Connection.Send(packet);
    }

    protected async Task SendAttitude()
    {
        var packet = createPacket<AttitudePacket, AttitudePayload>((payload, t, rb) =>
        {
            var wm = t.WorldMatrix;
            var f = Vector3.Normalize(wm.Forward);
            var r = Vector3.Normalize(wm.Right);
            var u = Vector3.Normalize(wm.Up);
            payload.Yaw = MathF.Atan2(f.X, -f.Z);
            payload.Pitch = MathF.Asin(Math.Clamp(f.Y, -1f, 1f));
            payload.Roll = MathF.Atan2(-r.Y, u.Y);

            var w = rb.AngularVelocity;
            payload.Yawspeed = -Vector3.Dot(w, u);
            payload.Pitchspeed = Vector3.Dot(w, r);
            payload.Rollspeed = Vector3.Dot(w, f);

            payload.TimeBootMs = (uint)Game.UpdateTime.Total.TotalMilliseconds;
        });
        await _serverDevice.Context.Connection.Send(packet);
    }

    protected async Task SendSysStatus()
    {
        var packet = createPacket<SysStatusPacket, SysStatusPayload>((payload, t, rb) =>
        {
            payload.OnboardControlSensorsPresent = Sensors;
            payload.OnboardControlSensorsEnabled = Sensors;
            payload.OnboardControlSensorsHealth = Sensors;
            payload.VoltageBattery = 12600; // V * 10^(-3)
            payload.CurrentBattery = 150;   // A * 10^(-2)
            payload.BatteryRemaining = 100; // 100%
            payload.Load = 50;              // 5% CPU load
            payload.DropRateComm = 0;       // 0% packet drop
            payload.ErrorsComm = 0;         // 0 link errors
            payload.ErrorsCount1 = 0;
            payload.ErrorsCount2 = 0;
            payload.ErrorsCount3 = 0;
            payload.ErrorsCount4 = 0;
        });
        await _serverDevice.Context.Connection.Send(packet);
    }

    protected async Task SendAutopilotVersion()
    {
        var packet = createPacket<AutopilotVersionPacket, AutopilotVersionPayload>((payload, t, rb) =>
        {
            payload.Capabilities = Capabilities;
            // Bypassing qgc irrelevant firmware warning:
            payload.FlightSwVersion = 0x04070200;
            payload.Uid = 123456789L;
            payload.BoardVersion = 0;
            payload.VendorId = 0;
            payload.ProductId = 0;

        });
        await _serverDevice.Context.Connection.Send(packet);
    }
}