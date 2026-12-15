using Stride.Engine;
using Stride.Graphics;
using System;
using System.Diagnostics;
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

        var period = TimeSpan.FromSeconds(1.0 / TargetFps);
        var nextCapture = Game.UpdateTime.Total;

        // Stats
        var statsStart = Stopwatch.GetTimestamp();
        int statsFrames = 0;
        double readbackMsSum = 0;
        double readbackMsMax = 0;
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

            statsFrames++;
            readbackMsSum += readbackMs;
            readbackMsMax = Math.Max(readbackMsMax, readbackMs);

            if (StatsIntervalSeconds > 0)
            {
                double elapsed = Stopwatch.GetElapsedTime(statsStart).TotalSeconds;
                if (elapsed >= StatsIntervalSeconds)
                {
                    double readback_avg = readbackMsSum / statsFrames;
                    double fps = statsFrames / elapsed;
                    Log.Info($"RoverCameraStreamer: {fps:0.#} fps, " +
                             $"readback avg {readback_avg:0.##} ms, max {readbackMsMax:0.##} ms, " +
                             $"game {gameFrames / elapsed:0.#} fps, frame max {gameFrameMsMax:0.#} ms, " +
                             $"last frame id={frame.FrameId} t={frame.CaptureTimeBootUs} us");
                    statsStart = Stopwatch.GetTimestamp();
                    statsFrames = 0;
                    gameFrames = 0;
                    readbackMsSum = readbackMsMax = gameFrameMsMax = 0;
                }
            }
        }
    }
}
