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
    
    private static readonly string TilesDir = Path.Combine(AppContext.BaseDirectory, "wwwroot", "tiles");
    private static readonly string ScreenshotsDir = Path.Combine(AppContext.BaseDirectory, "local");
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
        Directory.CreateDirectory(TilesDir);
        Directory.CreateDirectory(ScreenshotsDir);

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
                    string filePath = Path.Combine(ScreenshotsDir, $"map.{timestamp}.png");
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
                string filePath = Path.Combine(TilesDir, $"{req.Z}_{req.X}_{req.Y}.png");                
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
        var (min, max) = PositionUtils.MapTileToStride(x, y, z);
        var (center, size) = ((min + max) / 2, max - min);
        var camera = Entity.Get<CameraComponent>();
        Entity.Transform.Position = new Vector3(center.X, 500f, center.Y);
        camera.OrthographicSize = size.Y;
        // Slightly off 1: a degree of latitude and a degree of longitude are not stretched equally on a web map.
        camera.AspectRatio = size.X / size.Y;
        Log.Info($"Moved map view camera to {center}");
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
        using var mstream = new MemoryStream();
        image.Save(mstream, ImageFileType.Png);
        var png = mstream.ToArray();
        File.WriteAllBytes(tilePath, png);
        Log.Info($"Saved {tilePath}");
        return png;
    }
}