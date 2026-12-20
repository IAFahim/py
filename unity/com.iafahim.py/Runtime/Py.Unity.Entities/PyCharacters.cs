#if PY_ENTITIES
using System;
using Py.Character;
using Unity.Burst;
using Unity.Jobs;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Mathematics;
using Unity.Transforms;

namespace Py.Unity
{
    public struct PyCharacterDefinition : IComponentData
    {
        public CharacterProperties Properties;
        public Filter Filter;
        public float Radius;
        public float Height;
    }

    public struct PyCharacterControl : IComponentData
    {
        public BasicControlParams Control;
        public StepParams Steps;
        public V3 Gravity;
    }

    public struct PyCharacterInput : IComponentData
    {
        public float3 Move;
        public bool Jump;
    }

    public struct PyCharacterState : IComponentData
    {
        public float3 Velocity;
        public float3 GroundNormal;
        public bool IsGrounded;
    }

    public struct PyCharacterCleanup : ICleanupComponentData
    {
        public int Body;
    }

    [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
    public unsafe struct PyCharacterTickJob : IJob
    {
        [NativeDisableUnsafePtrRestriction] public World* World;
        [NativeDisableUnsafePtrRestriction] public PyCharacterHost* Host;
        public float DeltaTime;

        public void Execute() => Host->Tick(ref *World, DeltaTime);
    }

    public unsafe struct PyCharacterHost : IDisposable
    {
        public CharacterSystem Characters;
        public CharacterContext Context;
        public Buf<BasicInput> Inputs;
        public Buf<PyCharacterControl> Controls;

        public static PyCharacterHost Create() => new PyCharacterHost
        {
            Characters = CharacterSystem.Create(),
            Context = CharacterContext.Create(),
            Inputs = new Buf<BasicInput>(64),
            Controls = new Buf<PyCharacterControl>(64)
        };

        public readonly int Count => Characters.Count;

        public int Add(ref World world, in PyCharacterDefinition character, Pose pose) => Add(ref world, character, pose, default);

        internal int Add(ref World world, in PyCharacterDefinition character, Pose pose, PySuspendedShape saved)
        {
            var mid = new V3(0f, character.Height * 0.5f, 0f);
            var halfSegment = new V3(0f, M.Max(0f, character.Height * 0.5f - character.Radius), 0f);
            int shape = saved.Capsule(ref world.Shapes, mid - halfSegment, mid + halfSegment, character.Radius);
            int index = Characters.Add(ref world, shape, pose, character.Filter, character.Properties);
            return Characters.Bodies.Ptr[index];
        }

        public void Remove(ref World world, int body)
        {
            int index = Characters.CharacterOf(body);
            if (index >= 0) Characters.Remove(index);
            world.Remove(body);
        }

        public void BeginInputs()
        {
            Inputs.Resize(Characters.Count);
            Controls.Resize(Characters.Count);
        }

        public void SetInput(int body, in PyCharacterInput input, in PyCharacterControl control)
        {
            int index = Characters.CharacterOf(body);
            if (index < 0) return;
            Inputs.Ptr[index] = new BasicInput { Move = input.Move.ToPy(), Jump = input.Jump };
            Controls.Ptr[index] = control;
        }

        public void Tick(ref World world, float deltaTime)
        {
            int count = Characters.Count;
            if (count == 0) return;
            Characters.BeginTick(world);
            var rules = BasicRules.Create(Inputs);
            for (int i = 0; i < count; i++)
            {
                ref var control = ref Controls.Ptr[i];
                rules.Control = control.Control;
                rules.Base.StepAndSlope = control.Steps;
                rules.Base.GravityVector = control.Gravity;
                Characters.UpdateRange(ref world, ref rules, ref Context, i, i + 1, deltaTime);
            }
            fixed (CharacterContext* context = &Context) Characters.ApplyDeferredOrdered(ref world, context, 1);
            Characters.WriteBack(ref world);
        }

        public readonly PyCharacterState StateOf(int body)
        {
            int index = Characters.CharacterOf(body);
            if (index < 0) return default;
            ref var s = ref Characters.States.Ptr[index];
            return new PyCharacterState { Velocity = s.Velocity.ToUnity(), GroundNormal = s.GroundHit.Normal.ToUnity(), IsGrounded = s.IsGrounded };
        }

        public void Dispose()
        {
            Characters.Dispose();
            Context.Dispose();
            Inputs.Dispose();
            Controls.Dispose();
        }
    }

    [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
    [UpdateAfter(typeof(PyBodySpawnSystem))]
    [UpdateBefore(typeof(PyStepSystem))]
    public unsafe partial struct PyCharacterSystem : ISystem, ISystemStartStop
    {
        PyWorldBindings bindings;
        EntityQuery pendingQuery;
        EntityQuery liveQuery;
        EntityQuery removedQuery;
        EntityTypeHandle entityType;
        NativeList<ArchetypeChunk> liveChunks;
        PyCharacterHost* host;
        Entity hostBinding;

        public void OnCreate(ref SystemState state)
        {
            bindings.Create(ref state);
            pendingQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyCharacterDefinition>(), ComponentType.ReadOnly<LocalTransform>(), ComponentType.Exclude<PyBody>());
            liveQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyCharacterCleanup>(), ComponentType.ReadOnly<PyBody>(), ComponentType.ReadOnly<PyCharacterControl>(), ComponentType.ReadWrite<PyCharacterInput>(), ComponentType.ReadWrite<PyCharacterState>());
            removedQuery = PyBodies.RemovedQuery<PyCharacterCleanup, PyCharacterDefinition>(ref state);
            entityType = state.GetEntityTypeHandle();
            state.RequireForUpdate(bindings.Worlds);
        }

        public void OnUpdate(ref SystemState state)
        {
            var world = bindings.Resolve(state.EntityManager).Value;
            if (world == null) return;
            if (host != null && !hostBinding.Equals(bindings.Session)) ReleaseHost();
            if (pendingQuery.IsEmptyIgnoreFilter && liveQuery.IsEmptyIgnoreFilter && removedQuery.IsEmptyIgnoreFilter) return;
            var entities = state.EntityManager;
            entities.CompleteDependencyBeforeRW<LocalTransform>();
            if (host == null)
            {
                host = (PyCharacterHost*)UnsafeUtility.Malloc(sizeof(PyCharacterHost), 64, Allocator.Persistent);
                *host = PyCharacterHost.Create();
                hostBinding = bindings.Session;
            }
            if (!removedQuery.IsEmptyIgnoreFilter)
            {
                var removed = removedQuery.ToEntityArray(Allocator.Temp);
                for (int i = 0; i < removed.Length; i++)
                {
                    var e = removed[i];
                    int id = entities.GetComponentData<PyCharacterCleanup>(e).Body;
                    PySuspendedShape.Save(entities, e, *world, id);
                    host->Remove(ref *world, id);
                    entities.RemoveComponent<PyBody>(e);
                }
                removed.Dispose();
                entities.RemoveComponent<PyCharacterCleanup>(removedQuery);
            }
            if (!pendingQuery.IsEmptyIgnoreFilter)
            {
                var pending = pendingQuery.ToEntityArray(Allocator.Temp);
                for (int i = 0; i < pending.Length; i++)
                {
                    var e = pending[i];
                    int body = host->Add(ref *world, entities.GetComponentData<PyCharacterDefinition>(e), PyBodies.PoseOf(entities.GetComponentData<LocalTransform>(e)), PySuspendedShape.Take(entities, e));
                    entities.AddComponentData(e, new PyBody { Id = body });
                    entities.AddComponentData(e, new PyCharacterCleanup { Body = body });
                }
                pending.Dispose();
            }
            if (host->Count == 0) return;
            PyBodies.CollectLiveChunks(liveQuery, ref liveChunks);
            entityType.Update(ref state);
            host->BeginInputs();
            for (int chunkIndex = 0; chunkIndex < liveChunks.Length; chunkIndex++)
            {
                var live = liveChunks[chunkIndex].GetNativeArray(entityType);
                for (int i = 0; i < live.Length; i++)
                {
                    var e = live[i];
                    host->SetInput(entities.GetComponentData<PyBody>(e).Id, entities.GetComponentData<PyCharacterInput>(e), entities.GetComponentData<PyCharacterControl>(e));
                }
            }
            new PyCharacterTickJob { World = world, Host = host, DeltaTime = world->FixedDelta }.Run();
            for (int chunkIndex = 0; chunkIndex < liveChunks.Length; chunkIndex++)
            {
                var live = liveChunks[chunkIndex].GetNativeArray(entityType);
                for (int i = 0; i < live.Length; i++)
                {
                    var e = live[i];
                    entities.SetComponentData(e, host->StateOf(entities.GetComponentData<PyBody>(e).Id));
                    var input = entities.GetComponentData<PyCharacterInput>(e);
                    input.Jump = false;
                    entities.SetComponentData(e, input);
                }
            }
        }

        public void OnStartRunning(ref SystemState state)
        {
        }

        public void OnStopRunning(ref SystemState state)
        {
            if (host != null && !state.EntityManager.Exists(hostBinding)) ReleaseHost();
        }

        public void OnDestroy(ref SystemState state)
        {
            ReleaseHost();
            if (liveChunks.IsCreated) liveChunks.Dispose();
        }

        void ReleaseHost()
        {
            if (host == null) return;
            host->Dispose();
            UnsafeUtility.Free(host, Allocator.Persistent);
            host = null;
        }
    }
}
#endif
