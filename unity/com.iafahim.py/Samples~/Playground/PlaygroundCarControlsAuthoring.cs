using Unity.Entities;
using UnityEngine;
using UnityEngine.InputSystem;

namespace PyPlayground
{
    [DisallowMultipleComponent]
    public sealed class PlaygroundCarControlsAuthoring : MonoBehaviour
    {
        [Tooltip("A Vector2 action: x steers, up is throttle, down is brake (and reverse once stopped). Rebind it in Settings/Controls.")]
        public InputActionReference Drive;
        [Tooltip("A button action for the handbrake.")]
        public InputActionReference Handbrake;

        public sealed class Baker : Baker<PlaygroundCarControlsAuthoring>
        {
            public override void Bake(PlaygroundCarControlsAuthoring authoring)
            {
                DependsOn(authoring.Drive);
                DependsOn(authoring.Handbrake);
                if (authoring.Drive == null || authoring.Handbrake == null)
                {
                    Debug.LogError("Playground Car Controls on '" + authoring.name + "' needs both Drive and Handbrake assigned from Settings/Controls.", authoring);
                    return;
                }
                AddComponent(GetEntity(TransformUsageFlags.Dynamic), new PlaygroundCarControls { Drive = authoring.Drive, Handbrake = authoring.Handbrake });
            }
        }
    }
}
