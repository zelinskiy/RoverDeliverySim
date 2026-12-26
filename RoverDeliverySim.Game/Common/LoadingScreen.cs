using RoverDeliverySim.CityGen;
using Stride.Core.Mathematics;
using Stride.Engine;
using Stride.Graphics;
using Stride.Rendering;
using Stride.UI;
using Stride.UI.Controls;
using Stride.UI.Panels;
using System;
using System.Diagnostics;
using System.Threading.Tasks;

namespace RoverDeliverySim;

// Covers the main window until the city is built.
public class LoadingScreen : AsyncScript
{
    // Only the main camera draws this group: the rover camera and the map must not see the screen.
    private const RenderGroup Group = RenderGroup.Group2;
    // The first frames with the city are slow, they stay behind the screen.
    private const int ExtraFrames = 3;

    public CityBuilder? City;
    public SpriteFont? Font;

    public override async Task Execute()
    {
        var text = new TextBlock
        {
            Font = Font,
            TextSize = 32,
            TextColor = Color.White,
            HorizontalAlignment = HorizontalAlignment.Center,
            VerticalAlignment = VerticalAlignment.Center,
        };
        var screen = new UIComponent
        {
            Page = new UIPage { RootElement = new Grid { BackgroundColor = new Color(24, 28, 36), Children = { text } } },
            RenderGroup = Group,
        };
        Entity.Add(screen);

        var time = Stopwatch.StartNew();
        while (City is { IsFinished: false })
        {
            text.Text = FormattableString.Invariant($"Building the city... {time.Elapsed.TotalSeconds:0} s");
            await Script.NextFrame();
        }
        for (var i = 0; i < ExtraFrames; i++)
            await Script.NextFrame();
        Entity.Remove(screen);
    }
}
