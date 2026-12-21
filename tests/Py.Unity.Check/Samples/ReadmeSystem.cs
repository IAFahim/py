using Py.Unity;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;

namespace PyReadme
{
    [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
    [UpdateBefore(typeof(PyCharacterSystem))]
    public partial struct RunnerInputSystem : ISystem
    {
        EntityQuery runners;

        public void OnCreate(ref SystemState state)
        {
            runners = state.GetEntityQuery(ComponentType.ReadWrite<PyCharacterInput>(), ComponentType.ReadOnly<PyCharacterState>());
        }

        public void OnUpdate(ref SystemState state)
        {
            var entities = state.EntityManager;
            var list = runners.ToEntityArray(Allocator.Temp);
            for (int i = 0; i < list.Length; i++)
            {
                var landed = entities.GetComponentData<PyCharacterState>(list[i]).IsGrounded;
                var input = entities.GetComponentData<PyCharacterInput>(list[i]);
                input.Move = new float3(0f, 0f, 1f);
                input.Jump = landed;
                entities.SetComponentData(list[i], input);
            }
            list.Dispose();
        }
    }
}
