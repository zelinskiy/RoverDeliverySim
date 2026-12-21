using Stride.Core.Mathematics;
using Stride.Engine;
using Stride.Input;
using System;
using System.IO;
using System.Net;
using System.Threading.Tasks;

namespace RoverDeliverySim;

public class TileServer : AsyncScript{    
    private HttpListener _listener;
    // TODO: pass proper cancellation token;
    private bool _isRunning;
    // QGC string: http://localhost:8080/map.png?X={x}&Y={y}&Z={z}
    private string _url = "http://localhost:8080/";
    public void StartServer()
    {
        _listener = new HttpListener();
        _listener.Prefixes.Add(_url);
        _listener.Start();
        _isRunning = true;
        // Got second thoughts on this...
        Task.Run(ListenLoop);
    }

    private async Task ListenLoop()
    {
        while (_isRunning && _listener.IsListening)
        {
            HttpListenerContext context;
            try
            {
                context = await _listener.GetContextAsync();
            }
            catch (Exception e)
            {
                if (!_listener.IsListening) break;
                Log.Warning($"Failed to accept request: {e.Message}");
                continue;
            }
            await HandleRequest(context);
        }
    }

    // One failed request must not stop the server
    private async Task HandleRequest(HttpListenerContext context)
    {
        var request = context.Request;
        var response = context.Response;
        try
        {
            byte[] buffer;

            // Check if QGC is requesting the map tile
            if (request.Url.AbsolutePath.Equals("/map.png", StringComparison.OrdinalIgnoreCase))
            {
                
                // Parse X, Y, Z from query string (e.g., /map.png?X=573915&Y=350537&Z=20)
                int x = int.TryParse(request.QueryString["X"], out var px) ? px : 0;
                int y = int.TryParse(request.QueryString["Y"], out var py) ? py : 0;
                int z = int.TryParse(request.QueryString["Z"], out var pz) ? pz : 0;

                Log.Info($"Requested tile {x}:{y}:{z}");

                var mapViewCatch = Entity.Get<SaveMapImageScript>();
                buffer = await mapViewCatch.GetTileShotAt(x, y, z);
                response.ContentType = "image/png";
                response.StatusCode = (int)HttpStatusCode.OK;
            }
            else
            {
                response.StatusCode = (int)HttpStatusCode.NotFound;
                buffer = Array.Empty<byte>();
            }

            response.ContentLength64 = buffer.Length;
            await response.OutputStream.WriteAsync(buffer, 0, buffer.Length);
        }
        catch (HttpListenerException e)
        {
            // Client went away, e.g. QGC cancels tiles while panning
            Log.Info($"Request {request.Url} aborted: {e.Message}");
        }
        catch (Exception e)
        {
            Log.Error($"Failed to serve {request.Url}: {e.Message}");
            try
            {
                response.StatusCode = (int)HttpStatusCode.InternalServerError;
            }
            catch (InvalidOperationException)
            {
                // Headers already sent
            }
        }
        finally
        {
            try
            {
                response.Close();
            }
            catch (Exception)
            {
                // Connection may already be gone
            }
        }
    }

    public void Stop()
    {
        _isRunning = false;
        _listener?.Stop();
    }


    public override async Task Execute()
    {
        StartServer();
        while (Game.IsRunning)
        {
            await Script.NextFrame();
        }
    }
}
