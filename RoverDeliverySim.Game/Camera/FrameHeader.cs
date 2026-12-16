using System;
using System.Buffers.Binary;

namespace RoverDeliverySim;

public enum FrameFormat : byte
{
    Nv12 = 1,
}

/// <summary>
/// Header in front of every raw frame (hv_sock stream) and of every UDP chunk.
/// Little-endian: magic u16 | fmt u8 | width u16 | height u16 | seq u32 | capture_us u64 | len u32.
/// A UDP chunk additionally carries offset u32 right after this header.
/// </summary>
public static class FrameHeader
{
    public const ushort Magic = 0xCA4D;
    public const int Size = 23;
    public const int ChunkOffsetSize = 4;

    public static void Write(
        Span<byte> destination,
        FrameFormat format,
        ushort width,
        ushort height,
        uint sequence,
        ulong captureTimeBootUs,
        uint length)
    {
        BinaryPrimitives.WriteUInt16LittleEndian(destination[0..], Magic);
        destination[2] = (byte)format;
        BinaryPrimitives.WriteUInt16LittleEndian(destination[3..], width);
        BinaryPrimitives.WriteUInt16LittleEndian(destination[5..], height);
        BinaryPrimitives.WriteUInt32LittleEndian(destination[7..], sequence);
        BinaryPrimitives.WriteUInt64LittleEndian(destination[11..], captureTimeBootUs);
        BinaryPrimitives.WriteUInt32LittleEndian(destination[19..], length);
    }
}
