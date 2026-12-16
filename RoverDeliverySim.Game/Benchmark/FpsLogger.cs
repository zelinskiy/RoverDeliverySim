using Stride.Engine;
using System;

namespace RoverDeliverySim;

public class FpsLogger : SyncScript
{
    private int _frames;
    private double _frameMsMax;
    private double _windowStart;

    public override void Update()
    {
        _frames++;
        _frameMsMax = Math.Max(_frameMsMax, Game.UpdateTime.Elapsed.TotalMilliseconds);

        double now = Game.UpdateTime.Total.TotalSeconds;
        double elapsed = now - _windowStart;
        if (elapsed < 1.0)
            return;

        Log.Info($"FpsLogger: {_frames / elapsed:0.#} fps, frame max {_frameMsMax:0.#} ms");
        _frames = 0;
        _frameMsMax = 0;
        _windowStart = now;
    }
}
