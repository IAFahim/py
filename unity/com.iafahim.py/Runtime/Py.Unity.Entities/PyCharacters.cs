#if PY_ENTITIES
using System;
using Py.Character;
using Unity.Burst;
using Unity.Jobs;
using Unity.Burst.Intrinsics;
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
            Advance(ref world, ref Context, 0, count, deltaTime);
            fixed (CharacterContext* context = &Context) Finish(ref world, context, 1);
        }

        internal void Advance(ref World world, ref CharacterContext context, int start, int end, float deltaTime)
        {
            var rules = BasicRules.Create(Inputs);
            for (int i = start; i < end; i++)
            {
                ref var control = ref Controls.Ptr[i];
                rules.Control = control.Control;
                rules.Base.StepAndSlope = control.Steps;
                rules.Base.GravityVector = control.Gravity;
                Characters.UpdateRange(ref world, ref rules, ref context, i, i + 1, deltaTime);
            }
        }

        internal void Finish(ref World world, CharacterContext* contexts, int workers)
        {
            Characters.ApplyDeferredOrdered(ref world, contexts, workers);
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
        [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
        struct Advance : IJobParallelFor
        {
            [NativeDisableUnsafePtrRestriction] public World* World;
            [NativeDisableUnsafePtrRestriction] public PyCharacterHost* Host;
            [NativeDisableUnsafePtrRestriction] public CharacterContext* Contexts;
            public int Workers;

            public void Execute(int index)
            {
                long count = Host->Count;
                int start = (int)(index * count / Workers);
                int end = (int)((index + 1) * count / Workers);
                Host->Advance(ref *World, ref Contexts[index], start, end, World->FixedDelta);
            }
        }

        [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
        struct Control : IJobChunk
        {
            [NativeDisableUnsafePtrRestriction] public World* World;
            [NativeDisableUnsafePtrRestriction] public PyCharacterHost* Host;
            [ReadOnly] public ComponentTypeHandle<PyBody> Bodies;
            [ReadOnly] public ComponentTypeHandle<PyCharacterControl> Controls;
            public ComponentTypeHandle<PyCharacterInput> Inputs;
            public ComponentTypeHandle<PyCharacterState> States;
            public PyControllerPass Pass;
            [NativeDisableUnsafePtrRestriction] public CharacterContext* Contexts;
            public int Workers;

            public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
            {
                var bodies = chunk.GetComponentDataPtrRO(ref Bodies);
                if (Pass != PyControllerPass.Simulate)
                {
                    if (unfilteredChunkIndex == 0)
                    {
                        Host->BeginInputs();
                        if (Workers > 1) Host->Characters.BeginTick(*World);
                    }
                    var controls = chunk.GetComponentDataPtrRO(ref Controls);
                    var inputs = chunk.GetComponentDataPtrRW(ref Inputs);
                    for (int i = 0; i < chunk.Count; i++)
                    {
                        Host->SetInput(bodies[i].Id, inputs[i], controls[i]);
                        inputs[i].Jump = false;
                    }
                    if (Pass == PyControllerPass.Gather) return;
                }
                if (unfilteredChunkIndex == 0)
                {
                    if (Workers > 1) Host->Finish(ref *World, Contexts, Workers);
                    else Host->Tick(ref *World, World->FixedDelta);
                }
                var states = chunk.GetComponentDataPtrRW(ref States);
                for (int i = 0; i < chunk.Count; i++) states[i] = Host->StateOf(bodies[i].Id);
            }
        }

        PyWorldBindings bindings;
        EntityQuery pendingQuery;
        EntityQuery liveQuery;
        EntityQuery removedQuery;
        ComponentTypeHandle<PyBody> bodies;
        ComponentTypeHandle<PyCharacterControl> controls;
        ComponentTypeHandle<PyCharacterInput> inputs;
        ComponentTypeHandle<PyCharacterState> states;
        PyCharacterHost* host;
        CharacterContext* contexts;
        int contextCount;
        Entity hostBinding;

        public void OnCreate(ref SystemState state)
        {
            bindings.Create(ref state);
            PyBodies.ControllerQueries<PyCharacterCleanup, PyCharacterDefinition>(ref state, out pendingQuery, out removedQuery,
                ComponentType.ReadOnly<LocalTransform>(), ComponentType.ReadOnly<PyCharacterControl>(), ComponentType.ReadOnly<PyCharacterInput>(), ComponentType.ReadOnly<PyCharacterState>());
            liveQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyCharacterCleanup>(), ComponentType.ReadOnly<PyBody>(), ComponentType.ReadOnly<PyCharacterControl>(), ComponentType.ReadWrite<PyCharacterInput>(), ComponentType.ReadWrite<PyCharacterState>());
            bodies = state.GetComponentTypeHandle<PyBody>(true);
            controls = state.GetComponentTypeHandle<PyCharacterControl>(true);
            inputs = state.GetComponentTypeHandle<PyCharacterInput>(false);
            states = state.GetComponentTypeHandle<PyCharacterState>(false);
            state.RequireForUpdate(bindings.Worlds);
        }

        public void OnUpdate(ref SystemState state)
        {
            var py = bindings.Resolve(state.EntityManager);
            var world = py.Value;
            if (world == null) return;
            if (host != null && !hostBinding.Equals(bindings.Session)) ReleaseHost();
            if (pendingQuery.IsEmptyIgnoreFilter && liveQuery.IsEmptyIgnoreFilter && removedQuery.IsEmptyIgnoreFilter) return;
            var entities = state.EntityManager;
            if (!removedQuery.IsEmptyIgnoreFilter || !pendingQuery.IsEmptyIgnoreFilter) entities.CompleteDependencyBeforeRW<PyWorld>();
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
                    PySuspendedShape.Save(entities, e, *world, id, entities.HasComponent<PyCharacterDefinition>(e));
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
            if (host->Count == 0 || liveQuery.IsEmptyIgnoreFilter) return;
            bodies.Update(ref state);
            controls.Update(ref state);
            inputs.Update(ref state);
            states.Update(ref state);
            int workers = PyBodies.WorkersFor(py.Workers, host->Count, 64);
            if (workers > 1 && workers > contextCount)
            {
                if (contexts != null) state.CompleteDependency();
                contexts = (CharacterContext*)PyMemory.Realloc(contexts, contextCount * sizeof(CharacterContext), workers * sizeof(CharacterContext), 64);
                for (; contextCount < workers; contextCount++) contexts[contextCount] = CharacterContext.Create(0, contextCount);
            }
            var job = new Control
            {
                World = world, Host = host, Bodies = bodies, Controls = controls, Inputs = inputs, States = states,
                Workers = workers, Contexts = contexts
            };
            var dep = state.Dependency;
            if (workers > 1 || liveQuery.CalculateChunkCountWithoutFiltering() > 1)
            {
                job.Pass = PyControllerPass.Gather;
                dep = job.Schedule(liveQuery, dep);
                if (workers > 1)
                    dep = new Advance { World = world, Host = host, Contexts = contexts, Workers = workers }.Schedule(workers, 1, dep);
                job.Pass = PyControllerPass.Simulate;
            }
            state.Dependency = job.Schedule(liveQuery, dep);
        }

        public void OnStartRunning(ref SystemState state)
        {
        }

        public void OnStopRunning(ref SystemState state)
        {
            if (host != null && !state.EntityManager.Exists(hostBinding))
            {
                state.CompleteDependency();
                ReleaseHost();
            }
        }

        public void OnDestroy(ref SystemState state)
        {
            state.CompleteDependency();
            ReleaseHost();
        }

        void ReleaseHost()
        {
            if (host == null) return;
            for (int i = 0; i < contextCount; i++) contexts[i].Dispose();
            PyMemory.Free(contexts);
            contexts = null;
            contextCount = 0;
            host->Dispose();
            UnsafeUtility.Free(host, Allocator.Persistent);
            host = null;
        }
    }
}
#endif
