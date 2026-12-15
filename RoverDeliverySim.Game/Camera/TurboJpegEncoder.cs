using Stride.Graphics;
using System;
using TurboJpegWrapper;

namespace RoverDeliverySim;

public sealed class TurboJpegEncoder : IJpegEncoder, IDisposable
{
    private readonly TJCompressor _compressor = new();
    private readonly int _quality;

    public TurboJpegEncoder(int quality = 75)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(quality, 1);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(quality, 100);
        _quality = quality;
    }

    // libjpeg-turbo writes the standard Huffman tables unless optimization is requested,
    // which RtpJpegPacketizer (RFC 2435) relies on.
    public byte[] Encode(in CapturedFrame frame) => _compressor.Compress(
        srcBuf: frame.Pixels,
        stride: 0,
        width: frame.Width,
        height: frame.Height,
        pixelFormat: ToTurboFormat(frame.Format),
        subSamp: TJSubsamplingOptions.TJSAMP_420,
        quality: _quality,
        flags: TJFlags.NONE);

    public void Dispose() => _compressor.Dispose();

    private static TJPixelFormats ToTurboFormat(PixelFormat format) => format switch
    {
        PixelFormat.B8G8R8A8_UNorm or PixelFormat.B8G8R8A8_UNorm_SRgb => TJPixelFormats.TJPF_BGRA,
        PixelFormat.R8G8B8A8_UNorm or PixelFormat.R8G8B8A8_UNorm_SRgb => TJPixelFormats.TJPF_RGBA,
        _ => throw new NotSupportedException($"Unsupported pixel format for JPEG: {format}")
    };
}
