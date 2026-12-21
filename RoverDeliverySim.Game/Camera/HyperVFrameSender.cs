using System;
using System.Diagnostics;
using System.Net;
using System.Net.Sockets;
using Stride.Core.Diagnostics;

namespace RoverDeliverySim;

/// <summary>AF_HYPERV endpoint: family, reserved, VM id, service id (36 bytes).</summary>
internal sealed class HyperVEndPoint(Guid vmId, Guid serviceId) : EndPoint
{
    public const AddressFamily Family = (AddressFamily)34;

    public override AddressFamily AddressFamily => Family;

    public override SocketAddress Serialize()
    {
        var address = new SocketAddress(Family, 36);
        var vm = vmId.ToByteArray();
        var service = serviceId.ToByteArray();
        for (int i = 0; i < 16; i++)
        {
            address[4 + i] = vm[i];
            address[20 + i] = service[i];
        }
        return address;
    }
}

/// <summary>
/// Streams frames (header + NV12 data) to a listener inside a Hyper-V VM.
/// While the VM is not listening, frames are skipped and a connect is retried about once a second.
/// </summary>
public sealed class HyperVFrameSender : IFrameSender
{
    private static readonly TimeSpan RetryInterval = TimeSpan.FromSeconds(1);
    private static readonly Logger Log = GlobalLogger.GetLogger(typeof(HyperVFrameSender).FullName);

    private readonly HyperVEndPoint _endPoint;
    private Socket _socket;
    private long _lastAttempt = Stopwatch.GetTimestamp() - Stopwatch.Frequency * 10;
    private byte[] _buffer = Array.Empty<byte>();
    private bool _failureLogged;

    public HyperVFrameSender(Guid vmId, Guid serviceId)
    {
        _endPoint = new HyperVEndPoint(vmId, serviceId);
    }

    public int Send(Nv12Frame frame)
    {
        if (_socket == null && !TryConnect())
            return 0;

        int total = FrameHeader.Size + frame.Data.Length;
        if (_buffer.Length != total)
            _buffer = new byte[total];
        FrameHeader.Write(
            destination: _buffer,
            format: FrameFormat.Nv12,
            width: (ushort)frame.Width,
            height: (ushort)frame.Height,
            sequence: frame.FrameId,
            captureTimeBootUs: frame.CaptureTimeBootUs,
            length: (uint)frame.Data.Length);
        Buffer.BlockCopy(frame.Data, 0, _buffer, FrameHeader.Size, frame.Data.Length);

        try
        {
            int sent = 0;
            while (sent < total)
                sent += _socket.Send(_buffer, sent, total - sent, SocketFlags.None);
            return sent;
        }
        catch (SocketException)
        {
            Disconnect();
            throw;
        }
    }

    private bool TryConnect()
    {
        if (Stopwatch.GetElapsedTime(_lastAttempt) < RetryInterval)
            return false;
        _lastAttempt = Stopwatch.GetTimestamp();
        var socket = new Socket(HyperVEndPoint.Family, SocketType.Stream, (ProtocolType)1);
        try
        {
            socket.Connect(_endPoint);
        }
        catch (SocketException ex)
        {
            socket.Dispose();
            if (!_failureLogged)
                Log.Warning($"Connect failed ({ex.SocketErrorCode}), retrying every second.");
            _failureLogged = true;
            return false;
        }
        _socket = socket;
        _failureLogged = false;
        Log.Info("Connected.");
        return true;
    }

    private void Disconnect()
    {
        _socket?.Dispose();
        _socket = null;
    }

    public void Dispose() => Disconnect();
}
