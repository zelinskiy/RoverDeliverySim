using Asv.Mavlink;
using DotNext.Collections.Generic;
using R3;
using RoverDeliverySim.MavlinkExtensions;
using Stride.Core;
using Stride.Core.Diagnostics;
using Stride.Core.Mathematics;
using Stride.Engine;
using Stride.Input;
using Stride.Physics;
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using System.Threading.Tasks;

namespace RoverDeliverySim;

public class RoverController : SyncScript
{

    public enum RoverMode
    {
        Manual,
        Hold,
        Guided,
        Auto,
        RTL,
    }

    public float MoveSpeed { get; set; } = 10.0f;
    public float TurnSpeed { get; set; } = 4.0f;
    // TODO: Navigate along predefined safe routes
    public Entity NavNetwork { get; set; }
    private List<Entity> NavNetworkPoints { get; set; }
    public Entity MissionWaypointTemplate { get; set; }
    [DataMemberIgnore]
    public RoverMission? Mission;
    private RoverMission? SmartRtlMission;
    // Link to RigidbodyComponent.MissionBusAdapter
    [DataMemberIgnore]
    public MissionBus MissionBusAdapter;
    public readonly float WaypointReachedTolerance = 0.25f;
    // Messages arrive on the MAVLink thread, but are handled on the game thread in Update()
    private readonly ConcurrentQueue<ConnectionMsg> _incoming = new();
    private RoverMavLinkConnection _connection;
    private ConnectionMsg.SetVelocity? _velocityCommand;
    private TimeSpan _velocityCommandTime;
    private RigidbodyComponent _rigidBody;
    // TODO: mk method to hide from editor
    [DataMemberIgnore]
    public Vector2? TargetPosition { get; set; } = null;
    [DataMemberIgnore]
    public Vector2 HomePosition { get; set; }
    public RoverMode Mode { get; set; } = RoverMode.Hold;

    public override void Start()
    {
        _rigidBody = Entity.Get<RigidbodyComponent>();
        if (_rigidBody != null)
        {
            // Only the code below turns the rover, never friction or collisions
            _rigidBody.AngularFactor = Vector3.Zero;
        }
        NavNetworkPoints = NavNetwork.GetChildren().ToList();
        if (NavNetworkPoints.Count < 2)
        {
            throw new ArgumentException("Navigation Network should have at least 2 points");
        }
        _connection = Entity.Get<RoverMavLinkConnection>();
        MissionBusAdapter = _connection.MissionBusAdapter;
        MissionBusAdapter.FromConnection.Subscribe(_incoming.Enqueue);
        HomePosition = Entity.Transform.Position.XZ();
        //RunTestMission();
    }

    public override void Update()
    {
        while (_incoming.TryDequeue(out var msg))
        {
            ConnectionMessageHandler(msg);
        }

        bool arrowPressed = Input.IsKeyDown(Keys.Up) || Input.IsKeyDown(Keys.Down)
            || Input.IsKeyDown(Keys.Left) || Input.IsKeyDown(Keys.Right);
        if (Input.HasKeyboard && arrowPressed && Mode != RoverMode.Manual)
        {
            Mode = RoverMode.Manual;
            _velocityCommand = null;
            MissionBusAdapter.Send(new ControllerMsg.ModeChanged(Mode));
        }

        switch (Mode)
        {
            case RoverMode.Hold:
                Stop();
                return;
            case RoverMode.Manual:
                HandleInput();
                return;
            case RoverMode.Auto:
                HandleMission();
                return;
            case RoverMode.Guided:
                if (HasFreshVelocityCommand())
                    DriveVelocity(_velocityCommand);
                else if (TargetPosition is Vector2 target)
                    RideTo(target);
                else
                    Stop();
                return;
            case RoverMode.RTL:
                // TODO: Trace smart way back home even without set mission
                HandleSmartRtlMission();
                return;
        }
    }

    private void RunTestMission()
    {            
        var waypoints = NavNetworkPoints.Select(p => new Vector2(p.Transform.Position.X, p.Transform.Position.Z));
        waypoints = Enumerable.Repeat(waypoints, 3).SelectMany(wp => wp);
        var mission = new RoverMission(waypoints);
        // To remove interference with MissionServer in RoverMavlinkConnection
        MissionBusAdapter = new MissionBus();
        MissionBusAdapter.FromConnection.Subscribe(_incoming.Enqueue);
        MissionBusAdapter.Send(new ConnectionMsg.LoadMission(mission));
        MissionBusAdapter.Send(new ConnectionMsg.StartMission());
    }

    private void ConnectionMessageHandler(ConnectionMsg msg)
    {
        List<Type> missionCommands = [
            typeof(ConnectionMsg.StartMission),
            typeof(ConnectionMsg.PauseMission),
            typeof(ConnectionMsg.FinishMission),
            typeof(ConnectionMsg.CancelMission),
            typeof(ConnectionMsg.ClearMission),
            typeof(ConnectionMsg.ChangeWaypoint),
        ];

        if(Mission is null && missionCommands.Contains(msg.GetType()))
        {
            Log.Warning($"Trying to execute {msg} without a set mission");
            return;
        }
        switch (msg)
        {
            case ConnectionMsg.LoadMission payload:
                Log.Info("Load mission");
                Mission = payload.Mission;
                Mission.Reset();
                return;
            case ConnectionMsg.StartMission:
                Log.Info("Start mission");
                Mission.Start();
                TargetPosition = Mission.Target;
                return;
            case ConnectionMsg.PauseMission:
                Log.Info("Mission paused");
                Mission.Pause();
                TargetPosition = null;
                return;
            case ConnectionMsg.FinishMission:
                Log.Info("Mission finished");
                Mode = RoverMode.Hold;
                MissionBusAdapter.Send(new ControllerMsg.ModeChanged(Mode));
                Mission.Finish();
                TargetPosition = null;
                return;
            case ConnectionMsg.CancelMission:
                Log.Info("Mission cancelled");
                Mission.Cancel();
                TargetPosition = null;
                return;
            case ConnectionMsg.ClearMission:
                Log.Info($"Mission cleared");
                Mission = null;
                TargetPosition = null;
                return;
            case ConnectionMsg.ChangeWaypoint payload:
                Log.Info($"Moving to waypoint {payload.Seq}");
                try
                {
                    Mission.SetTarget(payload.Seq);
                    TargetPosition = Mission.Target;
                }
                catch (ArgumentException e)
                {
                    Log.Warning(e.Message);
                }
                return;                
            case ConnectionMsg.SetVelocity command:
                if (Mode == RoverMode.Guided)
                {
                    _velocityCommand = command;
                    _velocityCommandTime = Game.UpdateTime.Total;
                }
                return;
            case ConnectionMsg.SetMode payload:
                var mode = payload.Mode;
                Log.Info($"Changing mode to {mode}");
                Mode = mode;
                _velocityCommand = null;
                if(mode == RoverMode.RTL)
                {
                    if(Mission is not null)
                    {
                        Log.Info($"Executing Smart RTL mission");
                        if (!Mission.Finished) Mission.Cancel();
                        SmartRtlMission = Mission.GetSmartRtlMission();
                    }
                    else
                    {
                        Log.Info($"Executing direct RTL");
                        SmartRtlMission = new RoverMission([HomePosition]);
                    }
                    TargetPosition = SmartRtlMission.Target;
                    SmartRtlMission.Start();
                }
                else if(mode == RoverMode.Auto && Mission is not null)
                {
                    Mission.Start();
                }
                return;
            default:
                throw new NotImplementedException();
        }
    }

    private void HandleMission()
    {
        if (Mission is null || Mission.Status is not MissionStatus.Running)
        {
            Stop();
            return;
        }

        var position = Entity.Transform.Position.XZ();
        bool reachedLast = Vector2.Distance(position, Mission.Waypoints.Last()) 
                < WaypointReachedTolerance && Mission.Seq == Mission.Waypoints.Count - 1;  
        if (reachedLast)
        {
            var response = new ControllerMsg.WaypointReached(Mission.Seq);
            MissionBusAdapter.Send(response);
            Mission.Finish();
            TargetPosition = null;
            Stop();
            return;
        }

        if (TargetPosition is Vector2 target)
        {
            if(Vector2.Distance(position, target) < WaypointReachedTolerance)
            {
                var response = new ControllerMsg.WaypointReached(Mission.Seq);
                MissionBusAdapter.Send(response);
                TargetPosition = Mission.TargetNextWaypoint();
            }
            RideTo(target);
            return;
        }
        Stop();
        
    }

    private void HandleSmartRtlMission()
    {
        if (SmartRtlMission is null || SmartRtlMission.Status is not MissionStatus.Running)
        {
            Stop();
            return;
        }
        var position = Entity.Transform.Position.XZ();
        if (Vector2.Distance(position, SmartRtlMission.Waypoints.Last()) < WaypointReachedTolerance)
        {
            // TODO: Notify we're home
            TargetPosition = null;
            SmartRtlMission.Finish();
            Stop();
            return;
        }
        if (TargetPosition is Vector2 target)
        {
            if (Vector2.Distance(position, target) < WaypointReachedTolerance)
            {
                TargetPosition = SmartRtlMission.TargetNextWaypoint();
            }
            RideTo(target);
            return;
        }
        Stop();
    }

    // ArduRover stops if no velocity command arrives within GUID_TIMEOUT
    private bool HasFreshVelocityCommand()
    {
        if (_velocityCommand is null) return false;
        var timeout = TimeSpan.FromSeconds(_connection.GetParam("GUID_TIMEOUT"));
        if (Game.UpdateTime.Total - _velocityCommandTime <= timeout) return true;
        Log.Info("Velocity command timed out");
        _velocityCommand = null;
        return false;
    }

    // MoveSpeed and TurnSpeed are hard limits on top of the MAVLink parameters
    private void DriveVelocity(ConnectionMsg.SetVelocity command)
    {
        if (_rigidBody is null) return;

        Vector3 forward = Entity.Transform.WorldMatrix.Forward;
        forward.Y = 0f;
        if (forward.LengthSquared() < 1e-6f) return;
        forward.Normalize();

        Vector3 velocity = forward * Math.Clamp(command.Vx * GpsLoader.Scale, -MoveSpeed, MoveSpeed);
        velocity.Y = _rigidBody.LinearVelocity.Y;
        _rigidBody.LinearVelocity = velocity;

        // MAVLink yaw rate is clockwise seen from above, Stride +Y is counter-clockwise
        Vector3 angularVel = _rigidBody.AngularVelocity;
        angularVel.Y = -Math.Clamp(command.YawRate, -TurnSpeed, TurnSpeed);
        _rigidBody.AngularVelocity = angularVel;
    }

    private void Stop()
    {
        if (_rigidBody is null) return;
        _rigidBody.LinearVelocity = new Vector3(0, _rigidBody.LinearVelocity.Y, 0);
        _rigidBody.AngularVelocity = Vector3.Zero;
    }

    private void HandleInput()
    {
        float moveInput = 0.0f;
        float turnInput = 0.0f;

        if (Input.IsKeyDown(Keys.Up)) moveInput += 1.0f;
        if (Input.IsKeyDown(Keys.Down)) moveInput -= 1.0f;
        if (Input.IsKeyDown(Keys.Left)) turnInput += 1.0f;
        if (Input.IsKeyDown(Keys.Right)) turnInput -= 1.0f;

        if (_rigidBody != null)
        {
            Vector3 angularVel = _rigidBody.AngularVelocity;
            angularVel.Y = turnInput * TurnSpeed;
            _rigidBody.AngularVelocity = angularVel;

            Vector3 forwardDir = Entity.Transform.WorldMatrix.Forward;
            forwardDir.Normalize();

            Vector3 targetVelocity = forwardDir * (moveInput * MoveSpeed);
            targetVelocity.Y = _rigidBody.LinearVelocity.Y; // Preserve gravity
            _rigidBody.LinearVelocity = targetVelocity;
        }
    }

    private void RideTo(Vector2 targetPosition)
    {
        const float angleTolerance = 0.98f;

        Vector3 pos = Entity.Transform.Position;

        Vector3 toTarget = new(targetPosition.X - pos.X, 0f, targetPosition.Y - pos.Z);
        float distance = toTarget.Length();

        // Arrived at point
        if (distance < WaypointReachedTolerance)
        {
            _rigidBody.LinearVelocity = new Vector3(0, _rigidBody.LinearVelocity.Y, 0);
            _rigidBody.AngularVelocity = Vector3.Zero;
            return;
        }
        toTarget /= distance;

        Vector3 currentDirection = Entity.Transform.WorldMatrix.Forward;
        currentDirection.Y = 0f;
        if (currentDirection.LengthSquared() < 1e-6f) return;
        currentDirection.Normalize();

        float dot = Vector3.Dot(currentDirection, toTarget);
        float angle = MathF.Atan2(Vector3.Cross(currentDirection, toTarget).Y, dot);

        // On a slow frame the full speed would jump over the target or its direction, and the rover would spin around it
        float frameTime = MathF.Max((float)Game.UpdateTime.Elapsed.TotalSeconds, 1e-3f);
        float turnSpeed = Math.Clamp(angle / frameTime, -TurnSpeed, TurnSpeed);
        // Turn in place until the rover faces the target
        float moveSpeed = dot > angleTolerance ? Math.Min(MoveSpeed, distance / frameTime) : 0f;

        _rigidBody.AngularVelocity = new Vector3(0, turnSpeed, 0);
        Vector3 driveVel = currentDirection * moveSpeed;
        driveVel.Y = _rigidBody.LinearVelocity.Y;
        _rigidBody.LinearVelocity = driveVel;
    }
}