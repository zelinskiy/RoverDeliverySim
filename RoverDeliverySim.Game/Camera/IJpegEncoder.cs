namespace RoverDeliverySim;

public interface IJpegEncoder
{
    /// <summary>Encodes the frame as a complete JFIF JPEG file.</summary>
    byte[] Encode(in CapturedFrame frame);
}
