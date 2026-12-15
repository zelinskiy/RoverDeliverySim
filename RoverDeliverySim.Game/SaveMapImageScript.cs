using Stride.Core.Mathematics;
using Stride.Engine;
using Stride.Graphics;
using Stride.Input;
using System;
using System.Collections.Concurrent;
using System.IO;
using System.Net.NetworkInformation;
using System.Threading.Tasks;

namespace RoverDeliverySim;

public class SaveMapImageScript : AsyncScript
{
    private class CaptureRequest
    {
        public int X, Y, Z;
        public TaskCompletionSource<byte[]> Result =
            new(TaskCreationOptions.RunContinuationsAsynchronously);
    }
    
    private readonly ConcurrentQueue<CaptureRequest> _requestsQueue = new();
    public Texture RenderTargetAsset;
    private Vector3 _initPosition;

    public override async Task Execute()
    {
        _initPosition = Entity.Transform.Position;
        if (RenderTargetAsset == null)
        {
            Log.Error("RenderTargetAsset is not assigned.");
            return;
        }

        // The camera renders only while a capture is in progress. The RenderTexture
        // keeps its last frame, so reading it later is still valid.
        var camera = Entity.Get<CameraComponent>();
        camera.Enabled = false;

        while (Game.IsRunning)
        {
            await Script.NextFrame();

            if (Input.IsKeyPressed(Keys.F12))
            {
                try
                {
                    camera.Enabled = true;
                    // Move over rover?
                    Entity.Transform.Position = _initPosition;
                    await Script.NextFrame();
                    var timestamp = DateTime.Now.ToString("yyyyMMddHHmmssffff");
                    string filePath = Path.Combine(AppContext.BaseDirectory, "local", $"map.{timestamp}.png");
                    GetTileShot(filePath);
                }
                finally
                {
                    camera.Enabled = false;
                }
                continue;
            }

            if (!_requestsQueue.TryDequeue(out var req))
                continue;

            try
            {
                camera.Enabled = true;
                MoveToWebMercatorPos(req.X, req.Y, req.Z);
                await Script.NextFrame();
                string filePath = Path.Combine(
                    AppContext.BaseDirectory, 
                    "wwwroot/tiles", 
                    $"{req.Z}_{req.X}_{req.Y}.png"
                );                
                var res = GetTileShot(filePath);
                req.Result.SetResult(res);
            }
            catch (Exception ex)
            {
                // Don't leave the HTTP request hanging
                req.Result.SetException(ex);
            }
            finally
            {
                camera.Enabled = false;
            }
        }
    }
    public Task<byte[]> GetTileShotAt(int x, int y, int z)
    {
        var req = new CaptureRequest { X = x, Y = y, Z = z };
        _requestsQueue.Enqueue(req);
        return req.Result.Task;
    }    

    private void MoveToWebMercatorPos(int x, int y, int z)
    {
        const double originShift = Math.PI * 6378137.0;
        double resolution = (2.0 * originShift) / (256.0 * Math.Pow(2, z));

        // Tile centre in Mercator meters (XYZ: Y grows southward)
        double tileMx = (x * 256.0 + 128.0) * resolution - originShift;
        double tileMy = originShift - (y * 256.0 + 128.0) * resolution; // northing

        double k = Math.Cos(PositionUtils.SceneOriginGPS.Lat * Math.PI / 180.0);

        double east = (tileMx - PositionUtils.SceneOriginMercator.Lat) * k;   // ground meters
        double north = (tileMy - PositionUtils.SceneOriginMercator.Lon) * k;

        var camera = Entity.Get<CameraComponent>();
        Entity.Transform.Position = new Vector3((float)east, 500f, (float)(-north));
        camera.OrthographicSize = (float)(256.0 * resolution * k);
        Log.Info($"Moved map view camera to E={east}, N={north}");
    }

    private byte[] GetTileShot(string tilePath)
    {
        if (File.Exists(tilePath))
        {
            Log.Info($"Read {tilePath}");
            return File.ReadAllBytes(tilePath);
        }
        var commandList = Game.GraphicsContext.CommandList;
        using var image = RenderTargetAsset.GetDataAsImage(commandList);
        using var fstream = File.Open(tilePath, FileMode.Create);
        image.Save(fstream, ImageFileType.Png);
        using var mstream = new MemoryStream();
        fstream.CopyTo(mstream);        
        Log.Info($"Saved {tilePath}");
        //image.Save(ms, ImageFileType.Png);
        //File.WriteAllBytes(tilePath, png);
        //return png;
        return mstream.ToArray();
        //return File.ReadAllBytes("wwwroot/empty.png");
    }
}