using System;
using System.Net.Sockets;

namespace RoverDeliverySim;

/// <summary>
/// Sends a frame as UDP chunks. Every chunk carries the full frame header plus its own offset,
/// so a receiver can assemble by (seq, offset) and drops the frame if any chunk is lost.
/// </summary>
public sealed class UdpFrameSender : IFrameSender
{
    private readonly UdpClient _udp = new();
    private readonly byte[] _packet;
    private readonly int _chunkSize;

    public UdpFrameSender(string host, int port, int maxPacketBytes)
    {
        int headers = FrameHeader.Size + FrameHeader.ChunkOffsetSize;
        if (maxPacketBytes <= headers)
            throw new ArgumentOutOfRangeException(nameof(maxPacketBytes));
        _packet = new byte[maxPacketBytes];
        _chunkSize = maxPacketBytes - headers;
        if (OperatingSystem.IsWindows())
        {
            // Without this, an ICMP "port unreachable" from a closed receiver makes the
            // next Send throw (SIO_UDP_CONNRESET).
            _udp.Client.IOControl((IOControlCode)(-1744830452), new byte[4], null);
        }
        _udp.Connect(host, port);
    }

    public int Send(Nv12Frame frame)
    {
        int sent = 0;
        for (int offset = 0; offset < frame.Data.Length; offset += _chunkSize)
        {
            int count = Math.Min(_chunkSize, frame.Data.Length - offset);
            FrameHeader.Write(
                destination: _packet,
                format: FrameFormat.Nv12,
                width: (ushort)frame.Width,
                height: (ushort)frame.Height,
                sequence: frame.FrameId,
                captureTimeBootUs: frame.CaptureTimeBootUs,
                length: (uint)frame.Data.Length);
            System.Buffers.Binary.BinaryPrimitives.WriteUInt32LittleEndian(_packet.AsSpan(FrameHeader.Size), (uint)offset);
            Buffer.BlockCopy(frame.Data, offset, _packet, FrameHeader.Size + FrameHeader.ChunkOffsetSize, count);
            sent += _udp.Send(_packet, FrameHeader.Size + FrameHeader.ChunkOffsetSize + count);
        }
        return sent;
    }

    public void Dispose() => _udp.Dispose();
}
