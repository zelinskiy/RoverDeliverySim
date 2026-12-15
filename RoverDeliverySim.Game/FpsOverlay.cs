using Stride.Core.Mathematics;
using Stride.Engine;
using System;

namespace RoverDeliverySim;

public class FpsOverlay : SyncScript
{
    public Int2 Position = new(10, 10);

    private double _frameMsMax;
    private double _windowStart;
    private double _shownMax;

    public override void Update()
    {
        double frameMs = Game.UpdateTime.Elapsed.TotalMilliseconds;
        _frameMsMax = Math.Max(_frameMsMax, frameMs);

        double now = Game.UpdateTime.Total.TotalSeconds;
        if (now - _windowStart >= 1.0)
        {
            _shownMax = _frameMsMax;
            _frameMsMax = 0;
            _windowStart = now;
        }

        DebugText.Print($"FPS {Game.UpdateTime.FramePerSecond:0.#}, frame {frameMs:0.#} ms, max {_shownMax:0.#} ms", Position);
    }
}
