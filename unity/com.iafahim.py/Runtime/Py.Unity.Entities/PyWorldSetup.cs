#if PY_ENTITIES
using Unity.Entities;
using Unity.Transforms;

namespace Py.Unity
{
    public struct PyWorldSettings : IComponentData
    {
        public V3 Gravity;
        public int Capacity;
        public int SolverIterations;
        public int Substeps;
    }

    public static unsafe class PyWorldSetup
    {
        public static bool Differs(in World world, in PyWorldSettings settings, float fixedDelta) =>
            !world.Gravity.Equals(settings.Gravity) || world.SolverIterations != settings.SolverIterations || world.Substeps != settings.Substeps || world.FixedDelta != fixedDelta;

        public static void Apply(ref World world, in PyWorldSettings settings, float fixedDelta)
        {
            world.Gravity = settings.Gravity;
            world.SolverIterations = settings.SolverIterations;
            world.Substeps = settings.Substeps;
            world.FixedDelta = fixedDelta;
        }
    }

    [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
    [UpdateBefore(typeof(PyBodySpawnSystem))]
    public unsafe partial struct PyWorldBootstrapSystem : ISystem
    {
        EntityQuery settingsQuery;
        EntityQuery worldQuery;
        PyWorld owned;
        Entity holder;
        bool reportedCount;

        public void OnCreate(ref SystemState state)
        {
            settingsQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyWorldSettings>());
            worldQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyWorld>());
            state.RequireForUpdate(settingsQuery);
        }

        public void OnUpdate(ref SystemState state)
        {
            if (settingsQuery.CalculateEntityCount() != 1)
            {
                if (!reportedCount) UnityEngine.Debug.LogError("py: more than one py World Authoring is loaded. Keep one per Entities world; py uses none of them until the others are removed.");
                reportedCount = true;
                return;
            }
            reportedCount = false;
            var settings = settingsQuery.GetSingleton<PyWorldSettings>();
            float fixedDelta = state.WorldUnmanaged.Time.DeltaTime;
            if (owned.Value == null)
            {
                if (!worldQuery.IsEmptyIgnoreFilter) return;
                owned = PyWorld.Create(settings.Capacity);
                PyWorldSetup.Apply(ref *owned.Value, settings, fixedDelta);
                holder = state.EntityManager.CreateEntity();
                state.EntityManager.AddComponentData(holder, owned);
                return;
            }
            if (!PyWorldSetup.Differs(*owned.Value, settings, fixedDelta)) return;
            state.EntityManager.CompleteDependencyBeforeRW<LocalTransform>();
            PyWorldSetup.Apply(ref *owned.Value, settings, fixedDelta);
        }

        public void OnDestroy(ref SystemState state)
        {
            if (owned.Value == null) return;
            state.EntityManager.CompleteAllTrackedJobs();
            if (state.EntityManager.Exists(holder)) state.EntityManager.DestroyEntity(holder);
            owned.Dispose();
        }
    }
}
#endif
