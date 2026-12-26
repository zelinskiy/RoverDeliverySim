using Stride.Engine;
using System;
using System.IO;
using System.Net;
using System.Threading.Tasks;

namespace RoverDeliverySim;

// HTTP server of the simulator: /map.png renders the map for QGC, /static/ gives the files of StaticDir.
public class MapServer : AsyncScript
{
    // QGC string: http://localhost:8080/map.png?X={x}&Y={y}&Z={z}
    private const string Url = "http://localhost:8080/";
    private const string MapRoute = "/map.png";
    private const string StaticRoute = "/static/";
    public static readonly string StaticDir = Path.Combine(AppContext.BaseDirectory, "wwwroot", "static");

    private readonly HttpListener _listener = new();

    public override async Task Execute()
    {
        Directory.CreateDirectory(StaticDir);
        _listener.Prefixes.Add(Url);
        _listener.Start();
        _ = Task.Run(ListenLoop);
        while (Game.IsRunning)
        {
            await Script.NextFrame();
        }
    }

    public override void Cancel() => _listener.Close();

    private async Task ListenLoop()
    {
        while (_listener.IsListening)
        {
            try
            {
                // Not awaited: a file must not wait until the map is rendered
                _ = HandleRequest(await _listener.GetContextAsync());
            }
            catch (Exception e)
            {
                if (!_listener.IsListening) break;
                Log.Warning($"Failed to accept request: {e.Message}");
            }
        }
    }

    // One failed request must not stop the server
    private async Task HandleRequest(HttpListenerContext context)
    {
        var request = context.Request;
        var response = context.Response;
        try
        {
            var path = request.Url!.AbsolutePath;
            if (request.HttpMethod != "GET")
                response.StatusCode = (int)HttpStatusCode.MethodNotAllowed;
            else if (path.Equals(MapRoute, StringComparison.OrdinalIgnoreCase))
                await SendTile(request, response);
            else if (path.StartsWith(StaticRoute, StringComparison.OrdinalIgnoreCase))
                await SendFile(Uri.UnescapeDataString(path[StaticRoute.Length..]), response);
            else
                response.StatusCode = (int)HttpStatusCode.NotFound;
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

    // E.g. /map.png?X=573915&Y=350537&Z=20
    private async Task SendTile(HttpListenerRequest request, HttpListenerResponse response)
    {
        var (x, y, z) = (Number("X"), Number("Y"), Number("Z"));
        Log.Info($"Requested tile {x}:{y}:{z}");
        var tile = await Entity.Get<SaveMapImageScript>().GetTileShotAt(x, y, z);
        response.ContentType = "image/png";
        response.ContentLength64 = tile.Length;
        await response.OutputStream.WriteAsync(tile);

        int Number(string name) => int.TryParse(request.QueryString[name], out var number) ? number : 0;
    }

    private static async Task SendFile(string name, HttpListenerResponse response)
    {
        var path = Path.GetFullPath(Path.Combine(StaticDir, name));
        // The name may lead out of the folder: "../" or a full path
        var isInside = path.StartsWith(StaticDir + Path.DirectorySeparatorChar, StringComparison.OrdinalIgnoreCase);
        if (!isInside || !File.Exists(path))
        {
            response.StatusCode = (int)HttpStatusCode.NotFound;
            return;
        }

        await using var file = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite | FileShare.Delete);
        response.ContentType = ContentType(path);
        response.ContentLength64 = file.Length;
        await file.CopyToAsync(response.OutputStream);
    }

    private static string ContentType(string path) => Path.GetExtension(path).ToLowerInvariant() switch
    {
        ".osm" or ".xml" => "application/xml",
        ".json" or ".geojson" => "application/json",
        ".html" => "text/html; charset=utf-8",
        ".txt" => "text/plain; charset=utf-8",
        ".css" => "text/css",
        ".js" => "text/javascript",
        ".png" => "image/png",
        ".svg" => "image/svg+xml",
        _ => "application/octet-stream",
    };
}
