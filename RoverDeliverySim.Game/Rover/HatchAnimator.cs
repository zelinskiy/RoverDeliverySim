using Stride.Engine;
using Stride.Input;

namespace RoverDeliverySim;

public class HatchAnimator : SyncScript
{
    public string OpenClipName { get; set; } = "OpenHatch";
    public string CloseClipName { get; set; } = "CloseHatch";
    public Keys OpenKey { get; set; } = Keys.H;
    public Keys CloseKey { get; set; } = Keys.J;
    private AnimationComponent _animation;

    public override void Start()
    {
        _animation = Entity.Get<AnimationComponent>();
    }

    public override void Update()
    {
        if (!Input.HasKeyboard) return;
        if (Input.IsKeyPressed(OpenKey)) Open();
        if (Input.IsKeyPressed(CloseKey)) Close();
    }

    public void Open() => PlayClip(OpenClipName);

    public void Close() => PlayClip(CloseClipName);

    private void PlayClip(string name)
    {
        if (_animation == null || _animation.IsPlaying(name)) return;
        _animation.Play(name);
    }
}
