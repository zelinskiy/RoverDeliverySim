using System;
using Stride.Core.Diagnostics;
using Stride.Engine;

using var game = new Game();
// Built-in console listener has no timestamps and isn't reachable, so replace it with our own
game.ConsoleLogMode = ConsoleLogMode.None;
GlobalLogger.GlobalMessageLogged += new ConsoleLogListener
{
    LogMode = ConsoleLogMode.Auto,
    MinimumLevel = game.ConsoleLogLevel,
    TextFormatter = m => $"[{DateTime.Now:HH:mm:ss.fff}] [{m.Module}]: {m.Type}: {m.Text}",
};
game.Run();
