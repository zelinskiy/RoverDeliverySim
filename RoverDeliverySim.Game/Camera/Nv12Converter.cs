using Stride.Graphics;
using System;

namespace RoverDeliverySim;

/// <summary>
/// BGRA/RGBA to NV12 (BT.601, limited range) on the CPU.
/// If this becomes too slow, replace with libyuv (ARGBToNV12: BGRA bytes in memory are libyuv's "ARGB"),
/// which is SIMD-optimized native code. No verified NuGet package for Windows yet (TBD).
/// </summary>
public static class Nv12Converter
{
    public static int SizeFor(int width, int height) => width * height * 3 / 2;

    public static void Convert(ReadOnlySpan<byte> source, PixelFormat format, int width, int height, Span<byte> destination)
    {
        if ((width | height) % 2 != 0)
            throw new NotSupportedException($"NV12 needs even dimensions, got {width}x{height}.");
        if (source.Length < width * height * 4 || destination.Length < SizeFor(width, height))
            throw new ArgumentException("Buffer is too small.");

        int rOffset, bOffset;
        switch (format)
        {
            case PixelFormat.B8G8R8A8_UNorm:
            case PixelFormat.B8G8R8A8_UNorm_SRgb:
                rOffset = 2;
                bOffset = 0;
                break;
            case PixelFormat.R8G8B8A8_UNorm:
            case PixelFormat.R8G8B8A8_UNorm_SRgb:
                rOffset = 0;
                bOffset = 2;
                break;
            default:
                throw new NotSupportedException($"Unsupported pixel format {format}.");
        }

        var uv = destination[(width * height)..];
        for (int y = 0; y < height; y += 2)
        {
            for (int x = 0; x < width; x += 2)
            {
                int rSum = 0, gSum = 0, bSum = 0;
                for (int dy = 0; dy < 2; dy++)
                {
                    for (int dx = 0; dx < 2; dx++)
                    {
                        int p = ((y + dy) * width + x + dx) * 4;
                        int r = source[p + rOffset];
                        int g = source[p + 1];
                        int b = source[p + bOffset];
                        destination[(y + dy) * width + x + dx] = (byte)(((66 * r + 129 * g + 25 * b + 128) >> 8) + 16);
                        rSum += r;
                        gSum += g;
                        bSum += b;
                    }
                }
                // Average of the 2x2 block, rounded.
                int ra = (rSum + 2) >> 2;
                int ga = (gSum + 2) >> 2;
                int ba = (bSum + 2) >> 2;
                int uvIndex = (y / 2) * width + x;
                uv[uvIndex] = (byte)(((-38 * ra - 74 * ga + 112 * ba + 128) >> 8) + 128);
                uv[uvIndex + 1] = (byte)(((112 * ra - 94 * ga - 18 * ba + 128) >> 8) + 128);
            }
        }
    }
}
