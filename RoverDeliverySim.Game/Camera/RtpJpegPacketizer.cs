using System;
using System.Buffers.Binary;
using System.Collections.Generic;
using System.Security.Cryptography;

namespace RoverDeliverySim;

/// <summary>
/// Splits a baseline JFIF JPEG into RTP packets per RFC 2435 (payload type 26).
/// The JPEG must use the standard (Annex K) Huffman tables: receivers rebuild the
/// JPEG header from them. The first packet of every frame carries an RFC 8285
/// one-byte header extension (id 1) with the capture time in microseconds, big-endian,
/// on the same clock as MAVLink time_boot_ms.
/// </summary>
public sealed class RtpJpegPacketizer
{
    public const byte PayloadType = 26;
    public const byte CaptureTimeExtensionId = 1;

    private const int RtpHeaderBytes = 12;
    private const int ExtensionBytes = 16;
    private const int JpegHeaderBytes = 8;
    private const int QuantHeaderBytes = 4;
    private const byte QuantTablesInBand = 255;
    private const int StandardDcSymbols = 12;
    private const int StandardAcSymbols = 162;

    private readonly uint _ssrc;
    private readonly int _maxPacketBytes;
    private ushort _sequence;

    private readonly record struct ParsedJpeg(
        int Width,
        int Height,
        byte Type,
        byte[] QuantTables,
        int ScanStart,
        int ScanLength);

    /// <param name="maxPacketBytes">Largest RTP packet (the UDP payload), headers included.</param>
    public RtpJpegPacketizer(uint ssrc, int maxPacketBytes = 1400)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(maxPacketBytes, 256);
        _ssrc = ssrc;
        _maxPacketBytes = maxPacketBytes;
        _sequence = (ushort)RandomNumberGenerator.GetInt32(ushort.MaxValue + 1);
    }

    public IReadOnlyList<byte[]> Packetize(byte[] jpeg, ulong captureTimeBootUs)
    {
        var parsed = Parse(jpeg);
        // 90 kHz RTP clock derived from the capture time,
        // so RTP timestamps share its clock.
        uint timestamp = unchecked((uint)(captureTimeBootUs * 9 / 100));

        var packets = new List<byte[]>();
        int offset = 0;
        bool first = true;
        while (offset < parsed.ScanLength)
        {
            int headerBytes = RtpHeaderBytes + JpegHeaderBytes;
            if (first)
                headerBytes += ExtensionBytes + QuantHeaderBytes + parsed.QuantTables.Length;

            int chunk = Math.Min(_maxPacketBytes - headerBytes, parsed.ScanLength - offset);
            bool last = offset + chunk == parsed.ScanLength;
            var packet = new byte[headerBytes + chunk];

            WriteRtpHeader(packet, hasExtension: first, marker: last, timestamp: timestamp);
            int pos = RtpHeaderBytes;

            if (first)
            {
                WriteCaptureTimeExtension(packet.AsSpan(pos), captureTimeBootUs);
                pos += ExtensionBytes;
            }

            packet[pos] = 0;
            packet[pos + 1] = (byte)(offset >> 16);
            packet[pos + 2] = (byte)(offset >> 8);
            packet[pos + 3] = (byte)offset;
            packet[pos + 4] = parsed.Type;
            packet[pos + 5] = QuantTablesInBand;
            packet[pos + 6] = (byte)(parsed.Width / 8);
            packet[pos + 7] = (byte)(parsed.Height / 8);
            pos += JpegHeaderBytes;

            if (first)
            {
                packet[pos] = 0;
                packet[pos + 1] = 0;
                BinaryPrimitives.WriteUInt16BigEndian(packet.AsSpan(pos + 2), (ushort)parsed.QuantTables.Length);
                pos += QuantHeaderBytes;
                parsed.QuantTables.CopyTo(packet, pos);
                pos += parsed.QuantTables.Length;
            }

            Buffer.BlockCopy(
                src: jpeg,
                srcOffset: parsed.ScanStart + offset,
                dst: packet,
                dstOffset: pos,
                count: chunk);

            packets.Add(packet);
            offset += chunk;
            first = false;
        }
        return packets;
    }

    private void WriteRtpHeader(byte[] packet, bool hasExtension, bool marker, uint timestamp)
    {
        packet[0] = (byte)(0x80 | (hasExtension ? 0x10 : 0));
        packet[1] = (byte)((marker ? 0x80 : 0) | PayloadType);
        BinaryPrimitives.WriteUInt16BigEndian(packet.AsSpan(2), _sequence++);
        BinaryPrimitives.WriteUInt32BigEndian(packet.AsSpan(4), timestamp);
        BinaryPrimitives.WriteUInt32BigEndian(packet.AsSpan(8), _ssrc);
    }

    private static void WriteCaptureTimeExtension(Span<byte> dst, ulong captureTimeBootUs)
    {
        dst[0] = 0xBE;
        dst[1] = 0xDE;
        BinaryPrimitives.WriteUInt16BigEndian(dst[2..], 3); // length in 32-bit words
        dst[4] = (byte)((CaptureTimeExtensionId << 4) | (8 - 1)); // id, data length - 1
        BinaryPrimitives.WriteUInt64BigEndian(dst[5..], captureTimeBootUs);
        dst[13] = dst[14] = dst[15] = 0; // padding to a 32-bit boundary
    }

    private static ParsedJpeg Parse(byte[] jpeg)
    {
        if (jpeg.Length < 4 || jpeg[0] != 0xFF || jpeg[1] != 0xD8)
            throw new FormatException("Not a JPEG: missing SOI marker.");

        var tables = new byte[2][];
        int width = 0;
        int height = 0;
        byte type = 0;
        bool haveFrame = false;

        int pos = 2;
        while (pos + 4 <= jpeg.Length)
        {
            if (jpeg[pos] != 0xFF)
                throw new FormatException($"Expected a JPEG marker at offset {pos}.");
            byte marker = jpeg[pos + 1];
            if (marker == 0xFF)
            {
                pos++;
                continue;
            }

            int length = BinaryPrimitives.ReadUInt16BigEndian(jpeg.AsSpan(pos + 2));
            int data = pos + 4;
            int end = pos + 2 + length;
            if (end > jpeg.Length)
                throw new FormatException("Truncated JPEG segment.");

            switch (marker)
            {
                case 0xDB:
                    ReadQuantTables(jpeg, data, end, tables);
                    break;
                case 0xC0:
                    (width, height, type) = ReadFrameHeader(jpeg, data);
                    haveFrame = true;
                    break;
                case 0xC1 or 0xC2 or 0xC3 or (>= 0xC5 and <= 0xCF and not 0xC8 and not 0xC4):
                    throw new NotSupportedException("Only baseline (SOF0) JPEG is supported.");
                case 0xC4:
                    CheckStandardHuffman(jpeg, data, end);
                    break;
                case 0xDD:
                    throw new NotSupportedException("JPEG restart intervals are not supported.");
                case 0xDA:
                    if (!haveFrame || tables[0] == null || tables[1] == null)
                        throw new FormatException("JPEG scan before frame header or quantization tables.");
                    if (jpeg[^2] != 0xFF || jpeg[^1] != 0xD9)
                        throw new FormatException("JPEG does not end with EOI.");
                    var quant = new byte[128];
                    tables[0].CopyTo(quant, 0);
                    tables[1].CopyTo(quant, 64);
                    return new ParsedJpeg(
                        Width: width,
                        Height: height,
                        Type: type,
                        QuantTables: quant,
                        ScanStart: end,
                        ScanLength: jpeg.Length - 2 - end);
            }
            pos = end;
        }
        throw new FormatException("JPEG has no scan (SOS) segment.");
    }

    private static void ReadQuantTables(byte[] jpeg, int pos, int end, byte[][] tables)
    {
        while (pos < end)
        {
            int precision = jpeg[pos] >> 4;
            int id = jpeg[pos] & 0x0F;
            if (precision != 0)
                throw new NotSupportedException("Only 8-bit quantization tables are supported.");
            if (id > 1)
                throw new NotSupportedException("Only quantization table ids 0 and 1 are supported.");
            tables[id] = jpeg[(pos + 1)..(pos + 65)];
            pos += 65;
        }
    }

    private static (int Width, int Height, byte Type) ReadFrameHeader(byte[] jpeg, int pos)
    {
        int height = BinaryPrimitives.ReadUInt16BigEndian(jpeg.AsSpan(pos + 1));
        int width = BinaryPrimitives.ReadUInt16BigEndian(jpeg.AsSpan(pos + 3));
        if (jpeg[pos] != 8 || jpeg[pos + 5] != 3)
            throw new NotSupportedException("Only 8-bit, 3-component JPEG is supported.");
        if (width % 8 != 0 || height % 8 != 0 || width > 2040 || height > 2040)
            throw new NotSupportedException("RFC 2435 needs width and height that are multiples of 8, at most 2040.");

        // Components start at pos + 6: id, sampling, quantization table id.
        int y = pos + 6;
        if (jpeg[y + 2] != 0 || jpeg[y + 5] != 1 || jpeg[y + 8] != 1
            || jpeg[y + 4] != 0x11 || jpeg[y + 7] != 0x11)
            throw new NotSupportedException("Unexpected component layout (need YCbCr, Cb/Cr 1x1, tables 0/1/1).");

        byte type = jpeg[y + 1] switch
        {
            0x22 => 1,
            0x21 => 0,
            _ => throw new NotSupportedException("Only 4:2:0 and 4:2:2 chroma subsampling is supported.")
        };
        return (width, height, type);
    }

    private static void CheckStandardHuffman(byte[] jpeg, int pos, int end)
    {
        while (pos < end)
        {
            bool isAc = (jpeg[pos] >> 4) != 0;
            int symbols = 0;
            for (int i = 1; i <= 16; i++)
                symbols += jpeg[pos + i];
            if (symbols != (isAc ? StandardAcSymbols : StandardDcSymbols))
                throw new NotSupportedException(
                    "Non-standard Huffman tables: RFC 2435 receivers assume the Annex K tables. " +
                    "Disable optimized Huffman coding in the encoder.");
            pos += 17 + symbols;
        }
    }
}
