using Stride.Core;
using Stride.Engine;
using Stride.Input;

namespace RoverDeliverySim;

public class HatchAnimator : SyncScript
{
    public string OpenClipName { get; set; } = "OpenHatch";
    public string CloseClipName { get; set; } = "CloseHatch";
    public Keys ToggleKey { get; set; } = Keys.H;
    /// <summary>Renode External Control server running the bay firmware; empty = keyboard only.</summary>
    public string RenodeHost { get; set; } = "192.168.77.10";
    public int RenodePort { get; set; } = 3344;
    [DataMemberIgnore]
    public bool IsOpen { get; private set; }
    private AnimationComponent _animation;
    private BayLink? _bayLink;

    public override void Start()
    {
        _animation = Entity.Get<AnimationComponent>();
        if (!string.IsNullOrEmpty(RenodeHost))
        {
            _bayLink = new BayLink(RenodeHost, RenodePort);
        }
    }

    public override void Update()
    {
        if (Input.HasKeyboard && Input.IsKeyPressed(ToggleKey))
        {
            if (IsOpen) Close();
            else Open();
        }
        if (_bayLink == null) return;

        while (_bayLink.TryDequeue(out var request))
        {
            if (request == BayLink.HatchRequest.Open) Open();
            else Close();
        }
        // The reed reports the hatch closed only after the close clip has finished, so the firmware stops its motor then
        if (_animation != null && _animation.PlayingAnimations.Count == 0)
        {
            _bayLink.SetReedClosed(!IsOpen);
        }
    }

    public override void Cancel()
    {
        _bayLink?.Dispose();
        _bayLink = null;
    }

    public bool Open() => TryPlay(OpenClipName, targetOpen: true);

    public bool Close() => TryPlay(CloseClipName, targetOpen: false);

    private bool TryPlay(string clipName, bool targetOpen)
    {
        // Play() replaces the current clip, so a press mid-animation must be dropped
        if (_animation == null || _animation.PlayingAnimations.Count > 0 || IsOpen == targetOpen) return false;
        _animation.Play(clipName);
        IsOpen = targetOpen;
        return true;
    }
}
