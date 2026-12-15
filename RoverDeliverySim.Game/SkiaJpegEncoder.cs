using SkiaSharp;
using Stride.Graphics;
using System;
using System.Runtime.InteropServices;

namespace RoverDeliverySim;

public sealed class SkiaJpegEncoder : IJpegEncoder
{
    private readonly SKJpegEncoderOptions _options;

    public SkiaJpegEncoder(int quality = 75)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(quality, 1);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(quality, 100);
        // 4:2:0 chroma subsampling is what hardware MJPEG cameras produce.
        _options = new SKJpegEncoderOptions(
            quality: quality,
            downsample: SKJpegEncoderDownsample.Downsample420,
            alphaOption: SKJpegEncoderAlphaOption.Ignore);
    }

    public byte[] Encode(in CapturedFrame frame)
    {
        var info = new SKImageInfo(
            width: frame.Width,
            height: frame.Height,
            colorType: ToSkColorType(frame.Format),
            alphaType: SKAlphaType.Opaque);

        // Pinned instead of copied: the pixel array is only read during the call.
        var handle = GCHandle.Alloc(frame.Pixels, GCHandleType.Pinned);
        try
        {
            using var pixmap = new SKPixmap(info, handle.AddrOfPinnedObject(), info.RowBytes);
            using var stream = new SKDynamicMemoryWStream();
            if (!pixmap.Encode(stream, _options))
                throw new InvalidOperationException("Skia failed to encode the frame as JPEG.");
            using var data = stream.DetachAsData();
            return data.ToArray();
        }
        finally
        {
            handle.Free();
        }
    }

    private static SKColorType ToSkColorType(PixelFormat format) => format switch
    {
        PixelFormat.B8G8R8A8_UNorm or PixelFormat.B8G8R8A8_UNorm_SRgb => SKColorType.Bgra8888,
        PixelFormat.R8G8B8A8_UNorm or PixelFormat.R8G8B8A8_UNorm_SRgb => SKColorType.Rgba8888,
        _ => throw new NotSupportedException($"Unsupported pixel format for JPEG: {format}")
    };
}
