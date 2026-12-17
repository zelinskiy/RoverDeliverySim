using System;

namespace RoverDeliverySim;

public readonly record struct Nv12Frame(
    byte[] Data,
    int Width,
    int Height,
    uint FrameId,
    ulong CaptureTimeBootUs);

public interface IFrameSender : IDisposable
{
    /// <summary>Sends one frame and returns the number of bytes written (0 if it was skipped).</summary>
    int Send(Nv12Frame frame);
}
