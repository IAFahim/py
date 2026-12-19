using Unity.Entities;
using UnityEngine;
using UnityEngine.InputSystem;

namespace PyPlayground
{
    [DisallowMultipleComponent]
    public sealed class PlaygroundCharacterControlsAuthoring : MonoBehaviour
    {
        [Tooltip("A Vector2 action: x moves along world X, y along world Z. Rebind it in Settings/Controls.")]
        public InputActionReference Move;
        [Tooltip("A button action that jumps while the character is on the ground.")]
        public InputActionReference Jump;

        public sealed class Baker : Baker<PlaygroundCharacterControlsAuthoring>
        {
            public override void Bake(PlaygroundCharacterControlsAuthoring authoring)
            {
                DependsOn(authoring.Move);
                DependsOn(authoring.Jump);
                if (authoring.Move == null || authoring.Jump == null)
                {
                    Debug.LogError("Playground Character Controls on '" + authoring.name + "' needs both Move and Jump assigned from Settings/Controls.", authoring);
                    return;
                }
                AddComponent(GetEntity(TransformUsageFlags.Dynamic), new PlaygroundCharacterControls { Move = authoring.Move, Jump = authoring.Jump });
            }
        }
    }
}
