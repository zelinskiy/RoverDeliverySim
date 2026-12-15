using Stride.Engine;
using Stride.Graphics;
using System;
using System.Diagnostics;
using System.Net.Sockets;
using System.Threading.Tasks;

namespace RoverDeliverySim;

/// <summary>
/// A frame read back from the rover camera RenderTexture.
/// Pixels are raw bytes as returned by the GPU (see <see cref="Format"/>),
/// row-major, no padding.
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

    /// <summary>Raised on the game thread for every captured frame.</summary>
    public event Action<CapturedFrame> FrameCaptured;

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
                 $"quality {JpegQuality}, max packet {MaxPacketBytes} bytes.");

        var period = TimeSpan.FromSeconds(1.0 / TargetFps);
        var nextCapture = Game.UpdateTime.Total;

        // Stats
        var statsStart = Stopwatch.GetTimestamp();
        int statsFrames = 0;
        double readbackMsSum = 0;
        double readbackMsMax = 0;
        double encodeMsSum = 0;
        double encodeMsMax = 0;
        long bytesSent = 0;
        int sendErrors = 0;
        string lastSendError = null;
        int gameFrames = 0;
        double gameFrameMsMax = 0;

        while (Game.IsRunning)
        {
            await Script.NextFrame();

            gameFrames++;
            gameFrameMsMax = Math.Max(gameFrameMsMax, Game.UpdateTime.Elapsed.TotalMilliseconds);

            var now = Game.UpdateTime.Total;
            // Half-frame tolerance: when the game frame interval is about equal to the period,
            // a strict comparison fails by microseconds and skips every other frame.
            if (now + Game.UpdateTime.Elapsed / 2 < nextCapture)
                continue;
            nextCapture += period;
            // Don't try to catch up after a stall: schedule from now.
            if (nextCapture < now)
                nextCapture = now + period;

            var t0 = Stopwatch.GetTimestamp();
            // Synchronous GPU->CPU readback: simple, but stalls the pipeline.
            // Its cost is exactly what the stats below measure.
            byte[] pixels = RenderTargetAsset.GetData<byte>(Game.GraphicsContext.CommandList);
            double readbackMs = Stopwatch.GetElapsedTime(t0).TotalMilliseconds;

            var frame = new CapturedFrame(
                Pixels: pixels,
                Width: RenderTargetAsset.Width,
                Height: RenderTargetAsset.Height,
                Format: RenderTargetAsset.Format,
                CaptureTimeBootUs: (ulong)(now.Ticks / 10),
                FrameId: _frameId++);

            if (!_formatLogged)
            {
                _formatLogged = true;
                double ratio = pixels.Length / (frame.Width * frame.Height);
                Log.Info($"RoverCameraStreamer: texture {frame.Width}x{frame.Height}, " +
                         $"format={frame.Format}, bytes={pixels.Length}, " +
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
            encodeMsSum += encodeMs;
            encodeMsMax = Math.Max(encodeMsMax, encodeMs);

            if (StatsIntervalSeconds > 0)
            {
                double elapsed = Stopwatch.GetElapsedTime(statsStart).TotalSeconds;
                if (elapsed >= StatsIntervalSeconds)
                {
                    double readback_avg = readbackMsSum / statsFrames;
                    double fps = statsFrames / elapsed;
                    Log.Info($"RoverCameraStreamer: {fps:0.#} fps, " +
                             $"readback avg {readback_avg:0.##} ms, max {readbackMsMax:0.##} ms, " +
                             $"encode+send avg {encodeMsSum / statsFrames:0.##} ms, max {encodeMsMax:0.##} ms, " +
                             $"{bytesSent * 8 / elapsed / 1e6:0.##} Mbit/s, " +
                             $"game {gameFrames / elapsed:0.#} fps, frame max {gameFrameMsMax:0.#} ms, " +
                             $"last frame id={frame.FrameId} t={frame.CaptureTimeBootUs} us");
                    if (sendErrors > 0)
                        Log.Warning($"RoverCameraStreamer: {sendErrors} send errors, last: {lastSendError}");
                    statsStart = Stopwatch.GetTimestamp();
                    statsFrames = 0;
                    gameFrames = 0;
                    bytesSent = 0;
                    sendErrors = 0;
                    readbackMsSum = readbackMsMax = encodeMsSum = encodeMsMax = gameFrameMsMax = 0;
                }
            }
        }
    }
}
