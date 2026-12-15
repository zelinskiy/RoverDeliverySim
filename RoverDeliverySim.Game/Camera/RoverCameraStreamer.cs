using Stride.Engine;
using Stride.Graphics;
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Net.Sockets;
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
    public string RemoteHost = "127.0.0.1";
    public int RemotePort = 5602;
    public int JpegQuality = 75;
    public int MaxPacketBytes = 1400;
    // Number of staging textures. More slots tolerate a slower GPU but allow more frames in flight.
    public int RingSize = 3;

    /// <summary>Raised on the game thread for every captured frame.</summary>
    public event Action<CapturedFrame> FrameCaptured;

    private readonly record struct PendingCopy(int Slot, ulong CaptureTimeBootUs, long IssuedTimestamp);

    private uint _frameId;
    private bool _formatLogged;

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

        using var encoder = new TurboJpegEncoder(JpegQuality);
        var packetizer = new RtpJpegPacketizer(
            ssrc: (uint)Random.Shared.Next(),
            maxPacketBytes: MaxPacketBytes);
        using var udp = new UdpClient();
        if (OperatingSystem.IsWindows())
        {
            // Without this, an ICMP "port unreachable" from a closed receiver makes the
            // next Send throw (SIO_UDP_CONNRESET).
            udp.Client.IOControl((IOControlCode)(-1744830452), new byte[4], null);
        }
        udp.Connect(RemoteHost, RemotePort);
        Log.Info($"RoverCameraStreamer: sending RTP/JPEG to {RemoteHost}:{RemotePort}, " +
                 $"quality {JpegQuality}, max packet {MaxPacketBytes} bytes, ring {RingSize}.");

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
        double encodeMsSum = 0;
        double encodeMsMax = 0;
        long bytesSent = 0;
        int sendErrors = 0;
        string lastSendError = null;
        int skippedCaptures = 0;
        int gameFrames = 0;
        double gameFrameMsMax = 0;
        uint lastFrameId = 0;
        ulong lastCaptureUs = 0;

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

                    var t1 = Stopwatch.GetTimestamp();
                    try
                    {
                        byte[] jpeg = encoder.Encode(frame);
                        foreach (var packet in packetizer.Packetize(jpeg: jpeg, captureTimeBootUs: frame.CaptureTimeBootUs))
                        {
                            udp.Send(packet, packet.Length);
                            bytesSent += packet.Length;
                        }
                    }
                    catch (Exception ex) when (ex is SocketException or NotSupportedException or FormatException)
                    {
                        sendErrors++;
                        lastSendError = ex.Message;
                    }
                    double encodeMs = Stopwatch.GetElapsedTime(t1).TotalMilliseconds;

                    statsFrames++;
                    readbackMsSum += readbackMs;
                    readbackMsMax = Math.Max(readbackMsMax, readbackMs);
                    lagMsSum += lagMs;
                    lagMsMax = Math.Max(lagMsMax, lagMs);
                    encodeMsSum += encodeMs;
                    encodeMsMax = Math.Max(encodeMsMax, encodeMs);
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
                        Log.Info($"RoverCameraStreamer: {fps:0.#} fps, " +
                                 $"map avg {readbackMsSum / n:0.##} ms, max {readbackMsMax:0.##} ms, " +
                                 $"ring lag avg {lagMsSum / n:0.#} ms, max {lagMsMax:0.#} ms, " +
                                 $"encode+send avg {encodeMsSum / n:0.##} ms, max {encodeMsMax:0.##} ms, " +
                                 $"{bytesSent * 8 / elapsed / 1e6:0.##} Mbit/s, " +
                                 $"game {gameFrames / elapsed:0.#} fps, frame max {gameFrameMsMax:0.#} ms, " +
                                 $"skipped {skippedCaptures}, last frame id={lastFrameId} t={lastCaptureUs} us");
                        if (sendErrors > 0)
                            Log.Warning($"RoverCameraStreamer: {sendErrors} send errors, last: {lastSendError}");
                        statsStart = Stopwatch.GetTimestamp();
                        statsFrames = 0;
                        gameFrames = 0;
                        bytesSent = 0;
                        sendErrors = 0;
                        skippedCaptures = 0;
                        readbackMsSum = readbackMsMax = lagMsSum = lagMsMax = 0;
                        encodeMsSum = encodeMsMax = gameFrameMsMax = 0;
                    }
                }
            }
        }
        finally
        {
            foreach (var texture in staging)
                texture.Dispose();
        }
    }
}
