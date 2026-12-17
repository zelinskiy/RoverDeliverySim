using Stride.Core.Mathematics;
using Stride.Engine;
using Stride.Input;

namespace RoverDeliverySim
{
    public class GroundClicker : SyncScript
    {
        // Off: the sphere is a target for cc_vision.py, the rover must not drive to it by itself
        private static readonly bool ClickGuidanceEnabled = false;
        public bool Enabled = true;
        public CameraComponent Camera;
        public Entity MouseClickSphere { get; set; }
        public Entity Rover { get; set; }
        private RoverController RoverController;
        private float showMouseClickDelay;

        public override void Start()
        {
            RoverController = Rover.Get<RoverController>();
        }

        public override void Update()
        {
            bool clicked = Enabled && Input.HasMouse && Input.IsMouseButtonPressed(MouseButton.Left);
            if (clicked)
            {
                Vector2 mousePos = Input.MousePosition;
                Ray ray = ScreenToWorldRay(mousePos, Camera);
                Plane groundPlane = new Plane(Vector3.Zero, Vector3.UnitY);

                if (ray.Intersects(ref groundPlane, out Vector3 hitPoint))
                {
                    // Show click indicator sphere
                    if (MouseClickSphere != null)
                    {
                        var modelComp = MouseClickSphere.Get<ModelComponent>();
                        if (modelComp != null) modelComp.Enabled = true;

                        showMouseClickDelay = 5.0f;
                        var mouseClickY = MouseClickSphere.Transform.Position.Y;
                        MouseClickSphere.Transform.Position = hitPoint;
                        MouseClickSphere.Transform.Position.Y = mouseClickY;
                    }
                    if (ClickGuidanceEnabled)
                    {
                        RoverController.Mode = RoverController.RoverMode.Guided;
                        RoverController.TargetPosition = hitPoint.XZ();
                    }
                }
            }

            if (showMouseClickDelay > 0)
            {
                showMouseClickDelay -= (float)Game.UpdateTime.Elapsed.TotalSeconds;
                if (showMouseClickDelay <= 0 && MouseClickSphere != null)
                {
                    var modelComp = MouseClickSphere.Get<ModelComponent>();
                    if (modelComp != null) modelComp.Enabled = false;
                }
            }
        }

        private Ray ScreenToWorldRay(Vector2 screenPos, CameraComponent camera)
        {
            Matrix invViewProj = Matrix.Invert(camera.ViewProjectionMatrix);

            Vector3 sPos;
            sPos.X = screenPos.X * 2f - 1f;
            sPos.Y = 1f - screenPos.Y * 2f;

            // Near plane point (Z = 0)
            sPos.Z = 0f;
            Vector4 vectorNear = Vector3.Transform(sPos, invViewProj);
            vectorNear /= vectorNear.W;

            // Far plane point (Z = 1)
            sPos.Z = 1f;
            Vector4 vectorFar = Vector3.Transform(sPos, invViewProj);
            vectorFar /= vectorFar.W;

            Vector3 rayDirection = Vector3.Normalize(vectorFar.XYZ() - vectorNear.XYZ());
            return new Ray(vectorNear.XYZ(), rayDirection);
        }
    }
}