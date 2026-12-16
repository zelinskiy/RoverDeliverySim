using Stride.Engine;
using Stride.Graphics;
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Net.Sockets;
using System.Threading;
using System.Threading.Tasks;

namespace RoverDeliverySim;

/// <summary>
/// A frame read back from the rover camera RenderTexture.
/// Pixels are raw bytes as returned by the GPU (see <see cref="Format"/>),
/// row-major, no padding. The buffer is reused for the next frame, so consumers
/// must finish with it (or copy it) before returning from the handler.
/// </summary>
public readonly record struct CapturedFrame(
    byte[] Pixels,
    int Width,
    int Height,
    PixelFormat Format,
    // Synchronized with MAVLink time_boot_ms.
    ulong CaptureTimeBootUs,
    uint FrameId);

public class RoverCameraStreamer : AsyncScript
{
    public Texture RenderTargetAsset;
    public int TargetFps = 15;
    public float StatsIntervalSeconds = 1f;
    public bool UdpEnabled = true;
    public string RemoteHost = "127.0.0.1";
    public int RemotePort = 5602;
    public int MaxPacketBytes = 1400;
    public bool HyperVEnabled;
    public string HyperVVmId = "92005e54-cfdb-41f4-8618-16d05d98698c";
    // TBD: template for port 5602, not verified inside the VM.
    public string HyperVServiceId = "000015e2-facb-11e6-bd58-64006a7986d3";
    // Number of staging textures. More slots tolerate a slower GPU but allow more frames in flight.
    public int RingSize = 3;

    /// <summary>Raised on the game thread for every captured frame.</summary>
    public event Action<CapturedFrame> FrameCaptured;

    private readonly record struct PendingCopy(int Slot, ulong CaptureTimeBootUs, long IssuedTimestamp);

    private uint _frameId;
    private bool _formatLogged;

    // Hand-off to the encoder thread. Only the newest frame is kept: if the worker is busy,
    // the older frame is dropped so that latency does not accumulate in a queue.
    private readonly object _handoffLock = new();
    private readonly Queue<byte[]> _freeBuffers = new();
    private CapturedFrame? _latest;
    private readonly SemaphoreSlim _frameReady = new(0);
    private int _encoded;
    private int _replaced;
    private double _encodeMsSum;
    private double _encodeMsMax;
    private long _bytesSent;
    private int _sendErrors;
    private string _lastSendError;

    public override async Task Execute()
    {
        if (RenderTargetAsset == null)
        {
            Log.Error("RoverCameraStreamer: RenderTargetAsset is not assigned.");
            return;
        }
        if (TargetFps <= 0)
        {
            Log.Error($"RoverCameraStreamer: invalid TargetFps={TargetFps}.");
            return;
        }
        if (TargetFps > 30)
        {
            Log.Warning("RoverCameraStreamer: TargetFps trimmed to 30 FPS.");
            TargetFps = 30;
        }
        if (RingSize < 2)
        {
            Log.Warning("RoverCameraStreamer: RingSize raised to 2.");
            RingSize = 2;
        }

        var senders = new List<IFrameSender>();
        if (UdpEnabled)
        {
            senders.Add(new UdpFrameSender(RemoteHost, RemotePort, MaxPacketBytes));
            Log.Info($"RoverCameraStreamer: UDP NV12 to {RemoteHost}:{RemotePort}, max packet {MaxPacketBytes} bytes.");
        }
        if (HyperVEnabled)
        {
            if (!Guid.TryParse(HyperVVmId, out var vmId) || !Guid.TryParse(HyperVServiceId, out var serviceId))
            {
                Log.Error("RoverCameraStreamer: HyperVVmId or HyperVServiceId is not a valid GUID.");
                return;
            }
            senders.Add(new HyperVFrameSender(vmId, serviceId, message => Log.Info(message)));
            Log.Info($"RoverCameraStreamer: Hyper-V socket NV12 to VM {vmId}.");
        }
        if (senders.Count == 0)
            Log.Warning("RoverCameraStreamer: no transport enabled, frames are only captured.");

        var commandList = Game.GraphicsContext.CommandList;
        int width = RenderTargetAsset.Width;
        int height = RenderTargetAsset.Height;
        var format = RenderTargetAsset.Format;

        // The copy is issued on one game frame and read on a later one with doNotWait,
        // so the game thread never blocks until the GPU finishes the frame.
        var staging = new Texture[RingSize];
        var freeSlots = new Queue<int>();
        for (int i = 0; i < RingSize; i++)
        {
            staging[i] = RenderTargetAsset.ToStaging();
            freeSlots.Enqueue(i);
        }
        var pending = new Queue<PendingCopy>();
        // One blocking readback at startup, only to learn the buffer size for this pixel format.
        var readBuffer = new byte[RenderTargetAsset.GetData<byte>(commandList).Length];

        var period = TimeSpan.FromSeconds(1.0 / TargetFps);
        var nextCapture = Game.UpdateTime.Total;

        // Stats
        var statsStart = Stopwatch.GetTimestamp();
        int statsFrames = 0;
        double readbackMsSum = 0;
        double readbackMsMax = 0;
        double lagMsSum = 0;
        double lagMsMax = 0;
        int skippedCaptures = 0;
        int gameFrames = 0;
        double gameFrameMsMax = 0;
        uint lastFrameId = 0;
        ulong lastCaptureUs = 0;

        using var cts = new CancellationTokenSource();
        var worker = Task.Run(() => SendLoop(senders, cts.Token));

        try
        {
            while (Game.IsRunning)
            {
                await Script.NextFrame();

                gameFrames++;
                gameFrameMsMax = Math.Max(gameFrameMsMax, Game.UpdateTime.Elapsed.TotalMilliseconds);

                var now = Game.UpdateTime.Total;

                while (pending.Count > 0)
                {
                    var copy = pending.Peek();

                    var t0 = Stopwatch.GetTimestamp();
                    // The staging texture is passed as its own source, so no new copy is issued here.
                    bool ready = staging[copy.Slot].GetData<byte>(
                        commandList: commandList,
                        stagingTexture: staging[copy.Slot],
                        toData: readBuffer,
                        arrayIndex: 0,
                        mipLevel: 0,
                        doNotWait: true);
                    if (!ready)
                        break;
                    double readbackMs = Stopwatch.GetElapsedTime(t0).TotalMilliseconds;
                    double lagMs = Stopwatch.GetElapsedTime(copy.IssuedTimestamp).TotalMilliseconds;

                    pending.Dequeue();
                    freeSlots.Enqueue(copy.Slot);

                    var frame = new CapturedFrame(
                        Pixels: readBuffer,
                        Width: width,
                        Height: height,
                        Format: format,
                        CaptureTimeBootUs: copy.CaptureTimeBootUs,
                        FrameId: _frameId++);

                    if (!_formatLogged)
                    {
                        _formatLogged = true;
                        double ratio = readBuffer.Length / (width * height);
                        Log.Info($"RoverCameraStreamer: texture {width}x{height}, " +
                                 $"format={format}, bytes={readBuffer.Length}, " +
                                 $"expected bytes/pixel={ratio:0.##}");
                    }

                    FrameCaptured?.Invoke(frame);
                    Submit(frame);

                    statsFrames++;
                    readbackMsSum += readbackMs;
                    readbackMsMax = Math.Max(readbackMsMax, readbackMs);
                    lagMsSum += lagMs;
                    lagMsMax = Math.Max(lagMsMax, lagMs);
                    lastFrameId = frame.FrameId;
                    lastCaptureUs = frame.CaptureTimeBootUs;
                }

                // Half-frame tolerance: when the game frame interval is about equal to the period,
                // a strict comparison fails by microseconds and skips every other frame.
                if (now + Game.UpdateTime.Elapsed / 2 >= nextCapture)
                {
                    nextCapture += period;
                    // Don't try to catch up after a stall: schedule from now.
                    if (nextCapture < now)
                        nextCapture = now + period;

                    if (freeSlots.Count > 0)
                    {
                        int slot = freeSlots.Dequeue();
                        commandList.Copy(RenderTargetAsset, staging[slot]);
                        pending.Enqueue(new PendingCopy(
                            Slot: slot,
                            CaptureTimeBootUs: (ulong)(now.Ticks / 10),
                            IssuedTimestamp: Stopwatch.GetTimestamp()));
                    }
                    else
                    {
                        // The GPU is more than RingSize captures behind: drop this one instead of waiting.
                        skippedCaptures++;
                    }
                }

                if (StatsIntervalSeconds > 0)
                {
                    double elapsed = Stopwatch.GetElapsedTime(statsStart).TotalSeconds;
                    if (elapsed >= StatsIntervalSeconds)
                    {
                        double fps = statsFrames / elapsed;
                        double n = Math.Max(statsFrames, 1);
                        int encoded, replaced, sendErrors;
                        double encodeMsSum, encodeMsMax;
                        long bytesSent;
                        string lastSendError;
                        lock (_handoffLock)
                        {
                            encoded = _encoded;
                            replaced = _replaced;
                            encodeMsSum = _encodeMsSum;
                            encodeMsMax = _encodeMsMax;
                            bytesSent = _bytesSent;
                            sendErrors = _sendErrors;
                            lastSendError = _lastSendError;
                            _encoded = _replaced = _sendErrors = 0;
                            _encodeMsSum = _encodeMsMax = 0;
                            _bytesSent = 0;
                        }
                        Log.Info($"RoverCameraStreamer: {fps:0.#} fps, " +
                                 $"map avg {readbackMsSum / n:0.##} ms, max {readbackMsMax:0.##} ms, " +
                                 $"ring lag avg {lagMsSum / n:0.#} ms, max {lagMsMax:0.#} ms, " +
                                 $"convert+send (thread) avg {encodeMsSum / Math.Max(encoded, 1):0.##} ms, max {encodeMsMax:0.##} ms, " +
                                 $"{bytesSent * 8 / elapsed / 1e6:0.##} Mbit/s, " +
                                 $"game {gameFrames / elapsed:0.#} fps, frame max {gameFrameMsMax:0.#} ms, " +
                                 $"skipped {skippedCaptures}, dropped by sender {replaced}, last frame id={lastFrameId} t={lastCaptureUs} us");
                        if (sendErrors > 0)
                            Log.Warning($"RoverCameraStreamer: {sendErrors} send errors, last: {lastSendError}");
                        statsStart = Stopwatch.GetTimestamp();
                        statsFrames = 0;
                        gameFrames = 0;
                        skippedCaptures = 0;
                        readbackMsSum = readbackMsMax = lagMsSum = lagMsMax = gameFrameMsMax = 0;
                    }
                }
            }
        }
        finally
        {
            cts.Cancel();
            await worker;
            foreach (var sender in senders)
                sender.Dispose();
            foreach (var texture in staging)
                texture.Dispose();
        }
    }

    private void Submit(CapturedFrame frame)
    {
        lock (_handoffLock)
        {
            byte[] copy = _freeBuffers.Count > 0 ? _freeBuffers.Dequeue() : new byte[frame.Pixels.Length];
            System.Buffer.BlockCopy(frame.Pixels, 0, copy, 0, frame.Pixels.Length);
            if (_latest is { } old)
            {
                _freeBuffers.Enqueue(old.Pixels);
                _replaced++;
            }
            _latest = frame with { Pixels = copy };
        }
        _frameReady.Release();
    }

    private async Task SendLoop(List<IFrameSender> senders, CancellationToken ct)
    {
        var nv12 = new byte[Nv12Converter.SizeFor(RenderTargetAsset.Width, RenderTargetAsset.Height)];
        try
        {
            while (true)
            {
                await _frameReady.WaitAsync(ct);
                CapturedFrame frame;
                lock (_handoffLock)
                {
                    if (_latest is not { } latest)
                        continue;
                    frame = latest;
                    _latest = null;
                }

                var t0 = Stopwatch.GetTimestamp();
                long sent = 0;
                string error = null;
                int errors = 0;
                try
                {
                    Nv12Converter.Convert(
                        source: frame.Pixels,
                        format: frame.Format,
                        width: frame.Width,
                        height: frame.Height,
                        destination: nv12);
                    var nv12Frame = new Nv12Frame(
                        Data: nv12,
                        Width: frame.Width,
                        Height: frame.Height,
                        FrameId: frame.FrameId,
                        CaptureTimeBootUs: frame.CaptureTimeBootUs);
                    foreach (var sender in senders)
                    {
                        try
                        {
                            sent += sender.Send(nv12Frame);
                        }
                        catch (SocketException ex)
                        {
                            errors++;
                            error = ex.Message;
                        }
                    }
                }
                catch (Exception ex) when (ex is NotSupportedException or ArgumentException)
                {
                    errors++;
                    error = ex.Message;
                }
                double ms = Stopwatch.GetElapsedTime(t0).TotalMilliseconds;

                lock (_handoffLock)
                {
                    _freeBuffers.Enqueue(frame.Pixels);
                    _encoded++;
                    _encodeMsSum += ms;
                    _encodeMsMax = Math.Max(_encodeMsMax, ms);
                    _bytesSent += sent;
                    if (errors > 0)
                    {
                        _sendErrors += errors;
                        _lastSendError = error;
                    }
                }
            }
        }
        catch (OperationCanceledException)
        {
        }
    }
}
