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

    struct PyOwnedWorld : IComponentData
    {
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
        EntityQuery boundBodies;
        EntityQuery drivenBodies;
        PyWorld owned;
        Entity holder;
        Entity configuredBy;
        bool reportedCount;

        public void OnCreate(ref SystemState state)
        {
            settingsQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyWorldSettings>());
            worldQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyWorld>());
            state.RequireForUpdate(state.GetEntityQuery(new EntityQueryDesc
            {
                Any = new[] { ComponentType.ReadOnly<PyWorldSettings>(), ComponentType.ReadOnly<PyOwnedWorld>() }
            }));
            boundBodies = state.GetEntityQuery(new EntityQueryDesc
            {
                Any = new[] { ComponentType.ReadOnly<PyBody>(), ComponentType.ReadOnly<PyBodyCleanup>(), ComponentType.ReadOnly<PyCharacterCleanup>(), ComponentType.ReadOnly<PyVehicleCleanup>() },
                Options = EntityQueryOptions.IncludeDisabledEntities
            });
            drivenBodies = state.GetEntityQuery(new EntityQueryDesc
            {
                All = new[] { ComponentType.ReadOnly<PyBodyCleanup>(), ComponentType.ReadOnly<PyDriven>() },
                Options = EntityQueryOptions.IncludeDisabledEntities
            });
        }

        public void OnUpdate(ref SystemState state)
        {
            var entities = state.EntityManager;
            int count = settingsQuery.CalculateEntityCount();
            if (count != 1)
            {
                if (count > 1 && !reportedCount) UnityEngine.Debug.LogError("py: more than one py World Authoring is loaded. Keep one per Entities world; py uses none of them until the others are removed.");
                reportedCount = count > 1;
                ReleaseOwned(entities);
                return;
            }
            reportedCount = false;
            var config = settingsQuery.GetSingletonEntity();
            if (owned.Value != null && (!configuredBy.Equals(config) || !entities.Exists(holder))) ReleaseOwned(entities);
            var settings = settingsQuery.GetSingleton<PyWorldSettings>();
            float fixedDelta = state.WorldUnmanaged.Time.DeltaTime;
            if (owned.Value == null)
            {
                if (!worldQuery.IsEmptyIgnoreFilter) return;
                owned = PyWorld.Create(settings.Capacity);
                PyWorldSetup.Apply(ref *owned.Value, settings, fixedDelta);
                holder = entities.CreateEntity();
                entities.AddComponentData(holder, owned);
                entities.AddComponent<PyOwnedWorld>(holder);
                configuredBy = config;
                return;
            }
            if (!PyWorldSetup.Differs(*owned.Value, settings, fixedDelta)) return;
            entities.CompleteDependencyBeforeRW<LocalTransform>();
            PyWorldSetup.Apply(ref *owned.Value, settings, fixedDelta);
        }

        public void OnDestroy(ref SystemState state)
        {
            if (owned.Value == null) return;
            var entities = state.EntityManager;
            entities.CompleteAllTrackedJobs();
            DestroyOwned(entities);
        }

        void ReleaseOwned(EntityManager entities)
        {
            if (owned.Value == null) return;
            entities.CompleteAllTrackedJobs();
            entities.RemoveComponent<PyDriven>(drivenBodies);
            entities.RemoveComponent<PyBody>(boundBodies);
            entities.RemoveComponent<PyBodyCleanup>(boundBodies);
            entities.RemoveComponent<PyCharacterCleanup>(boundBodies);
            entities.RemoveComponent<PyVehicleCleanup>(boundBodies);
            DestroyOwned(entities);
        }

        void DestroyOwned(EntityManager entities)
        {
            if (entities.Exists(holder)) entities.DestroyEntity(holder);
            owned.Dispose();
        }
    }
}
#endif
