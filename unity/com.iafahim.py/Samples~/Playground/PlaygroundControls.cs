using Py.Unity;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;
using UnityEngine;
using UnityEngine.InputSystem;

namespace PyPlayground
{
    public struct PlaygroundCharacterControls : IComponentData
    {
        public UnityObjectRef<InputActionReference> Move;
        public UnityObjectRef<InputActionReference> Jump;
    }

    public struct PlaygroundCarControls : IComponentData
    {
        public UnityObjectRef<InputActionReference> Drive;
        public UnityObjectRef<InputActionReference> Handbrake;
    }

    [UpdateInGroup(typeof(InitializationSystemGroup))]
    public partial struct PlaygroundInputSystem : ISystem
    {
        EntityQuery characters;
        EntityQuery cars;

        public void OnCreate(ref SystemState state)
        {
            characters = state.GetEntityQuery(ComponentType.ReadOnly<PlaygroundCharacterControls>(), ComponentType.ReadWrite<PyCharacterInput>());
            cars = state.GetEntityQuery(ComponentType.ReadOnly<PlaygroundCarControls>(), ComponentType.ReadWrite<PyVehicleInput>());
        }

        static InputAction Enabled(UnityObjectRef<InputActionReference> reference)
        {
            var asset = reference.Value;
            if (asset == null) return null;
            var action = asset.action;
            if (action != null && !action.enabled) action.Enable();
            return action;
        }

        public void OnUpdate(ref SystemState state)
        {
            var entities = state.EntityManager;
            if (!characters.IsEmptyIgnoreFilter)
            {
                var list = characters.ToEntityArray(Allocator.Temp);
                for (int i = 0; i < list.Length; i++)
                {
                    var e = list[i];
                    var controls = entities.GetComponentData<PlaygroundCharacterControls>(e);
                    var input = entities.GetComponentData<PyCharacterInput>(e);
                    var move = Enabled(controls.Move);
                    var stick = move == null ? Vector2.zero : move.ReadValue<Vector2>();
                    input.Move = new float3(stick.x, 0f, stick.y);
                    var jump = Enabled(controls.Jump);
                    if (jump != null && jump.WasPressedThisFrame()) input.Jump = true;
                    entities.SetComponentData(e, input);
                }
                list.Dispose();
            }
            if (!cars.IsEmptyIgnoreFilter)
            {
                var list = cars.ToEntityArray(Allocator.Temp);
                for (int i = 0; i < list.Length; i++)
                {
                    var e = list[i];
                    var controls = entities.GetComponentData<PlaygroundCarControls>(e);
                    var drive = Enabled(controls.Drive);
                    var pedals = drive == null ? Vector2.zero : drive.ReadValue<Vector2>();
                    var handbrake = Enabled(controls.Handbrake);
                    entities.SetComponentData(e, new PyVehicleInput
                    {
                        Steering = pedals.x,
                        Throttle = pedals.y > 0f ? pedals.y : 0f,
                        Brake = pedals.y < 0f ? -pedals.y : 0f,
                        Handbrake = handbrake != null && handbrake.IsPressed() ? 1f : 0f
                    });
                }
                list.Dispose();
            }
        }
    }
}
