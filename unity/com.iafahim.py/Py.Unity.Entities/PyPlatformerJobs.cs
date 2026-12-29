#if PY_ENTITIES
using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Jobs;

namespace Py.Unity
{
    internal unsafe struct PyPlatformerJobs
    {
        [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
        struct Profiles : IJobChunk
        {
            [NativeDisableUnsafePtrRestriction] public World* World;
            [NativeDisableUnsafePtrRestriction] public PyCharacterHost* Host;
            [ReadOnly] public ComponentTypeHandle<PyBody> Bodies;
            [ReadOnly] public ComponentTypeHandle<PyPlatformerDefinition> Definitions;
            public ComponentTypeHandle<PyPlatformerInput> Inputs;
            public ComponentTypeHandle<PyPlatformerState> States;
            public bool Publish;

            public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
            {
                var bodies = chunk.GetComponentDataPtrRO(ref Bodies);
                var store = Host->Platformer;
                if (Publish)
                {
                    var states = chunk.GetComponentDataPtrRW(ref States);
                    for (int i = 0; i < chunk.Count; i++)
                        states[i] = store == null ? default : store->StateOf(Host->Characters.CharacterOf(bodies[i].Id));
                    return;
                }
                if (unfilteredChunkIndex == 0) store->Begin(Host->Count);
                var definitions = chunk.GetComponentDataPtrRO(ref Definitions);
                var inputs = chunk.GetComponentDataPtrRW(ref Inputs);
                for (int i = 0; i < chunk.Count; i++)
                {
                    store->Set(ref *World, ref Host->Characters, bodies[i].Id, definitions[i], inputs[i]);
                    inputs[i].Pressed = default;
                }
            }
        }

        [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
        struct Zones : IJobChunk
        {
            [NativeDisableUnsafePtrRestriction] public PyPlatformerHost* Store;
            [ReadOnly] public ComponentTypeHandle<PyPlatformerZone> ZonesHandle;

            public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
            {
                var entries = chunk.GetComponentDataPtrRO(ref ZonesHandle);
                for (int i = 0; i < chunk.Count; i++) Store->Environment.Add(entries[i]);
            }
        }

        [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
        struct Anchors : IJobChunk
        {
            [NativeDisableUnsafePtrRestriction] public PyPlatformerHost* Store;
            [NativeDisableUnsafePtrRestriction] public World* World;
            [ReadOnly] public ComponentTypeHandle<PyRopeAnchor> AnchorsHandle;
            [ReadOnly] public ComponentLookup<PyBody> Bodies;

            public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
            {
                var entries = chunk.GetComponentDataPtrRO(ref AnchorsHandle);
                for (int i = 0; i < chunk.Count; i++)
                {
                    ref var entry = ref entries[i];
                    int body = -1;
                    if (entry.Body.Index != 0 || entry.Body.Version != 0)
                    {
                        if (!Bodies.TryGetComponent(entry.Body, out var target)) continue;
                        body = target.Id;
                        if ((uint)body >= (uint)World->Bodies.Length || !World->Bodies.Ptr[body].IsAlive) continue;
                    }
                    else if (entry.RequiresBody) continue;
                    Store->Environment.Add(entry.Point, body);
                }
            }
        }

        EntityQuery profiles;
        EntityQuery outputs;
        EntityQuery zones;
        EntityQuery anchors;
        Profiles profileJob;
        ComponentTypeHandle<PyPlatformerZone> zonesHandle;
        ComponentTypeHandle<PyRopeAnchor> anchorsHandle;
        ComponentLookup<PyBody> bodies;

        internal void Create(ref SystemState state)
        {
            profiles = state.GetEntityQuery(ComponentType.ReadOnly<PyCharacterCleanup>(), ComponentType.ReadOnly<PyBody>(),
                ComponentType.ReadOnly<PyPlatformerDefinition>(), ComponentType.ReadWrite<PyPlatformerInput>(), ComponentType.ReadWrite<PyPlatformerState>());
            outputs = state.GetEntityQuery(ComponentType.ReadOnly<PyCharacterCleanup>(), ComponentType.ReadOnly<PyBody>(),
                ComponentType.ReadWrite<PyPlatformerState>());
            zones = state.GetEntityQuery(ComponentType.ReadOnly<PyPlatformerZone>());
            anchors = state.GetEntityQuery(ComponentType.ReadOnly<PyRopeAnchor>());
            profileJob.Bodies = state.GetComponentTypeHandle<PyBody>(true);
            profileJob.Definitions = state.GetComponentTypeHandle<PyPlatformerDefinition>(true);
            profileJob.Inputs = state.GetComponentTypeHandle<PyPlatformerInput>(false);
            profileJob.States = state.GetComponentTypeHandle<PyPlatformerState>(false);
            zonesHandle = state.GetComponentTypeHandle<PyPlatformerZone>(true);
            anchorsHandle = state.GetComponentTypeHandle<PyRopeAnchor>(true);
            bodies = state.GetComponentLookup<PyBody>(true);
        }

        internal JobHandle Gather(ref SystemState state, World* world, PyCharacterHost* host, JobHandle dependency)
        {
            bool active = !profiles.IsEmptyIgnoreFilter;
            if (!active && host->Platformer == null) return dependency;
            profileJob.World = world;
            profileJob.Host = host;
            profileJob.Bodies.Update(ref state);
            profileJob.Definitions.Update(ref state);
            profileJob.Inputs.Update(ref state);
            profileJob.States.Update(ref state);
            if (!active)
            {
                dependency.Complete();
                host->DisableProfiles(ref *world);
                return Publish(dependency);
            }
            if (host->Platformer == null)
            {
                dependency.Complete();
                host->EnableProfiles();
            }
            profileJob.Publish = false;
            dependency = profileJob.Schedule(profiles, dependency);
            if (!zones.IsEmptyIgnoreFilter)
            {
                zonesHandle.Update(ref state);
                dependency = new Zones { Store = host->Platformer, ZonesHandle = zonesHandle }.Schedule(zones, dependency);
            }
            if (!anchors.IsEmptyIgnoreFilter)
            {
                anchorsHandle.Update(ref state);
                bodies.Update(ref state);
                dependency = new Anchors { Store = host->Platformer, World = world, AnchorsHandle = anchorsHandle, Bodies = bodies }.Schedule(anchors, dependency);
            }
            return dependency;
        }

        internal JobHandle Publish(JobHandle dependency)
        {
            profileJob.Publish = true;
            return profileJob.Schedule(outputs, dependency);
        }
    }
}
#endif
