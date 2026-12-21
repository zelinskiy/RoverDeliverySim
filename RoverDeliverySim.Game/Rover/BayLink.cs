using System;
using System.Collections.Concurrent;
using System.Threading;
using System.Threading.Tasks;
using RenodeExternalControl;
using Stride.Core.Diagnostics;

namespace RoverDeliverySim;

/// <summary>
/// Link to the bay (body node) firmware running in Renode, over the External Control protocol.
/// Firmware outputs arrive on the client's dispatcher thread and are queued; the game thread drains them.
/// Pins follow firmware/bay/README.md (assumed, the schematic names nets only).
/// </summary>
public sealed class BayLink : IDisposable
{
    public enum HatchRequest
    {
        Open,
        Close,
    }

    private const string MachineName = "bay";
    private const string LatchPort = "gpioPortB";
    private const int LatchPin = 0;
    private const string MotorPort = "gpioPortA";
    private const int MotorPin = 8;
    private const string ReedPort = "gpioPortB";
    private const int ReedPin = 5;
    private static readonly TimeSpan RetryDelay = TimeSpan.FromSeconds(2);

    private static readonly Logger Log = GlobalLogger.GetLogger(nameof(BayLink));

    private readonly string _host;
    private readonly int _port;
    private readonly ConcurrentQueue<HatchRequest> _requests = new();
    private readonly CancellationTokenSource _cts = new();
    private readonly object _sync = new();
    private RenodeClient? _client;
    private GpioPort? _reedPort;
    private bool? _reedClosed;

    public BayLink(string host, int port)
    {
        _host = host;
        _port = port;
        _ = Task.Run(ConnectLoop);
    }

    public bool TryDequeue(out HatchRequest request) => _requests.TryDequeue(out request);

    /// <summary>HAT_CLOSED_IN has a pull-up: low = closed. Sent again after a reconnect.</summary>
    public void SetReedClosed(bool closed)
    {
        lock (_sync)
        {
            if (_reedClosed == closed && _reedPort != null) return;
            _reedClosed = closed;
            if (_reedPort == null) return;
            try
            {
                _reedPort.SetState(ReedPin, state: !closed);
            }
            catch (Exception ex)
            {
                Log.Warning($"Renode: reed write failed: {ex.Message}");
                Drop();
            }
        }
    }

    private async Task ConnectLoop()
    {
        while (!_cts.IsCancellationRequested)
        {
            lock (_sync)
            {
                if (_client == null) TryConnect();
                else Probe();
            }
            try
            {
                await Task.Delay(RetryDelay, _cts.Token);
            }
            catch (TaskCanceledException)
            {
                return;
            }
        }
    }

    private void TryConnect()
    {
        RenodeClient? client = null;
        try
        {
            client = RenodeClient.Connect(_host, _port);
            var machine = client.GetMachine(MachineName);
            machine.GetGpioPort(LatchPort).OnStateChanged(LatchPin, change =>
            {
                if (change.State) _requests.Enqueue(HatchRequest.Open);
            });
            machine.GetGpioPort(MotorPort).OnStateChanged(MotorPin, change =>
            {
                if (change.State) _requests.Enqueue(HatchRequest.Close);
            });
            _reedPort = machine.GetGpioPort(ReedPort);
            _client = client;
            if (_reedClosed is { } closed) _reedPort.SetState(ReedPin, state: !closed);
            Log.Info($"Renode: connected to {_host}:{_port}, machine '{MachineName}'");
        }
        catch (Exception ex)
        {
            client?.Dispose();
            _reedPort = null;
            Log.Verbose($"Renode: {_host}:{_port} not reachable: {ex.Message}");
        }
    }

    /// <summary>The client has no disconnect event, so a cheap request detects a dead Renode.</summary>
    private void Probe()
    {
        try
        {
            _client!.GetTime();
        }
        catch (Exception ex)
        {
            Log.Warning($"Renode: connection lost: {ex.Message}");
            Drop();
        }
    }

    private void Drop()
    {
        _client?.Dispose();
        _client = null;
        _reedPort = null;
    }

    public void Dispose()
    {
        _cts.Cancel();
        lock (_sync) Drop();
        _cts.Dispose();
    }
}
