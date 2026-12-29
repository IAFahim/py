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

    public struct PyCharacterCapsuleRequest : IComponentData
    {
        public int Shape;
        public int Applied;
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
        internal PyPlatformerHost* Platformer;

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

        public bool TrySetCapsule(ref World world, int body, int shape) => Characters.TrySetCapsule(ref world, body, shape);

        internal void ReleaseBodyReferences(int body)
        {
            if (Platformer != null) Platformer->ReleaseBodyReferences(ref Characters, body);
            else Characters.ReleaseBodyReferences(body);
        }

        internal void ReleaseBodyReferences(ReadOnlySpan<byte> mask)
        {
            if (Platformer != null) Platformer->ReleaseBodyReferences(ref Characters, mask);
            else Characters.ReleaseBodyReferences(mask);
        }

        public void Remove(ref World world, int body)
        {
            ReleaseBodyReferences(body);
            RemoveRetired(ref world, body);
        }

        internal void RemoveRetired(ref World world, int body)
        {
            int index = Characters.CharacterOf(body);
            if (index >= 0)
            {
                if (Platformer != null) Platformer->Remove(index);
                Characters.Remove(index);
            }
            world.Remove(body);
        }

        internal void SyncPlatforms(ref World world, PyDrivenFrame* frame, bool refresh = true)
        {
            if (frame == null)
            {
                while (Characters.Platforms.Length > 0) Characters.RemovePlatform(Characters.PlatformBodies.Ptr[Characters.Platforms.Length - 1]);
                return;
            }
            if (refresh && frame->Changed) world.UpdateBroadphase();
            ref var seen = ref frame->Seen;
            seen.Resize(Characters.Platforms.Length + frame->Platforms.Length);
            seen.AsSpan().Clear();
            for (int i = 0; i < frame->Platforms.Length; i++)
            {
                int id = frame->Platforms.Ptr[i];
                Characters.AddPlatform(id, world.Bodies.Ptr[id].Pose);
                seen.Ptr[Characters.PlatformOf(id)] = 1;
            }
            for (int i = Characters.Platforms.Length - 1; i >= 0; i--)
                if (seen.Ptr[i] == 0) Characters.RemovePlatform(Characters.PlatformBodies.Ptr[i]);
            Characters.UpdatePlatforms(world);
        }

        internal void EnableProfiles()
        {
            Platformer = (PyPlatformerHost*)PyMemory.Alloc(sizeof(PyPlatformerHost), 64);
            *Platformer = default;
        }

        internal void DisableProfiles(ref World world)
        {
            for (int i = 0; i < Count; i++) Platformer->Deactivate(ref world, ref Characters, i);
            DisposeProfiles();
        }

        void DisposeProfiles()
        {
            if (Platformer == null) return;
            Platformer->Dispose();
            PyMemory.Free(Platformer);
            Platformer = null;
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
            if (Platformer != null)
            {
                Platformer->Advance(ref world, ref Characters, Inputs, Controls, ref context, start, end, deltaTime);
                return;
            }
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
            if (Platformer != null) Platformer->ApplyShapes(ref world, Characters);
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
            DisposeProfiles();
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
            public int Pieces;

            public void Execute(int index)
            {
                long count = Host->Count;
                int start = (int)(index * count / Pieces);
                int end = (int)((index + 1) * count / Pieces);
                Host->Advance(ref *World, ref Contexts[index], start, end, World->FixedDelta);
            }
        }

        struct PendingCapsule : IComparable<PendingCapsule>
        {
            public int Body;
            public PyCharacterCapsuleRequest* Request;

            public readonly int CompareTo(PendingCapsule other) => Body.CompareTo(other.Body);
        }

        [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
        struct Capsules : IJobChunk
        {
            [NativeDisableUnsafePtrRestriction] public World* World;
            [NativeDisableUnsafePtrRestriction] public PyCharacterHost* Host;
            [NativeDisableUnsafePtrRestriction] public Buf<PendingCapsule>* Pending;
            [NativeDisableUnsafePtrRestriction] public PyDrivenFrame* Driven;
            [ReadOnly] public ComponentTypeHandle<PyBody> Bodies;
            public ComponentTypeHandle<PyCharacterCapsuleRequest> Requests;
            public int ChunkCount;

            readonly bool NeedsClearance(int body, int shape)
            {
                if (shape == CharacterConstants.None) return true;
                var shapes = World->Shapes.Shapes;
                if ((uint)shape >= (uint)shapes.Length) return false;
                ref var current = ref shapes.Ptr[World->Bodies.Ptr[body].Shape];
                ref var target = ref shapes.Ptr[shape];
                return target.Type == ShapeType.Capsule &&
                    (target.Radius > current.Radius || target.B.y + target.Radius > current.B.y + current.Radius);
            }

            public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
            {
                if (unfilteredChunkIndex == 0) Pending->Clear();
                var bodies = chunk.GetComponentDataPtrRO(ref Bodies);
                var requests = chunk.GetComponentDataPtrRO(ref Requests);
                PyCharacterCapsuleRequest* writable = null;
                for (int i = 0; i < chunk.Count; i++)
                {
                    int body = bodies[i].Id;
                    int applied = Host->Characters.CapsuleOverride(body);
                    if (requests[i].Shape == applied && requests[i].Applied == applied) continue;
                    if (writable == null) writable = chunk.GetComponentDataPtrRW(ref Requests);
                    if (requests[i].Shape == applied) writable[i].Applied = applied;
                    else Pending->Add(new PendingCapsule { Body = body, Request = writable + i });
                }
                if (unfilteredChunkIndex + 1 != ChunkCount) return;
                if (Pending->Length > 1) NativeSortExtension.Sort(Pending->Ptr, Pending->Length);
                bool refreshed = (Driven != null && Driven->Changed) || !World->StaticTreeCurrent;
                if (refreshed) World->UpdateBroadphase();
                for (int i = 0; i < Pending->Length; i++)
                {
                    ref var change = ref Pending->Ptr[i];
                    int body = change.Body;
                    int shape = change.Request->Shape;
                    if (!refreshed && NeedsClearance(body, shape))
                    {
                        World->UpdateBroadphase();
                        refreshed = true;
                    }
                    Host->TrySetCapsule(ref *World, body, shape);
                    change.Request->Applied = Host->Characters.CapsuleOverride(body);
                }
            }
        }

        [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
        struct Control : IJobChunk
        {
            [NativeDisableUnsafePtrRestriction] public World* World;
            [NativeDisableUnsafePtrRestriction] public PyCharacterHost* Host;
            [NativeDisableUnsafePtrRestriction] public PyDrivenFrame* Driven;
            [ReadOnly] public ComponentTypeHandle<PyBody> Bodies;
            [ReadOnly] public ComponentTypeHandle<PyCharacterControl> Controls;
            public ComponentTypeHandle<PyCharacterInput> Inputs;
            public ComponentTypeHandle<PyCharacterState> States;
            public PyControllerPass Pass;
            [NativeDisableUnsafePtrRestriction] public CharacterContext* Contexts;
            public bool HasRequests;
            public int Workers;
            public int Pieces;

            public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
            {
                var bodies = chunk.GetComponentDataPtrRO(ref Bodies);
                if (Pass != PyControllerPass.Simulate)
                {
                    if (unfilteredChunkIndex == 0)
                    {
                        if (!HasRequests && (Driven == null || !Driven->Changed) && !World->StaticTreeCurrent)
                            World->UpdateBroadphase();
                        if (Host->Platformer != null) Host->Platformer->Prepare(ref *World, ref Host->Characters);
                        if (Driven != null || Host->Characters.Platforms.Length != 0) Host->SyncPlatforms(ref *World, Driven, !HasRequests);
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
                    if (Workers > 1) Host->Finish(ref *World, Contexts, Pieces);
                    else Host->Tick(ref *World, World->FixedDelta);
                }
                var states = chunk.GetComponentDataPtrRW(ref States);
                for (int i = 0; i < chunk.Count; i++) states[i] = Host->StateOf(bodies[i].Id);
            }
        }

        PyWorldBindings bindings;
        PyPlatformerJobs platformerJobs;
        EntityQuery pendingQuery;
        EntityQuery liveQuery;
        EntityQuery capsuleQuery;
        ComponentTypeHandle<PyCharacterCapsuleRequest> requests;
        EntityQuery removedQuery;
        ComponentTypeHandle<PyBody> bodies;
        ComponentTypeHandle<PyCharacterControl> controls;
        ComponentTypeHandle<PyCharacterInput> inputs;
        ComponentTypeHandle<PyCharacterState> states;
        struct HostStorage
        {
            internal PyCharacterHost Host;
            internal Buf<PendingCapsule> Pending;
        }

        HostStorage* storage;
        readonly PyCharacterHost* host => storage == null ? null : &storage->Host;
        CharacterContext* contexts;
        int contextCount;
        Entity hostBinding;

        public bool TrySetCapsule(EntityManager entities, int body, int shape)
        {
            if (host == null || !entities.Exists(hostBinding) || !entities.HasComponent<PyWorldBinding>(hostBinding)) return false;
            entities.CompleteDependencyBeforeRW<PyWorld>();
            var binding = entities.GetComponentData<PyWorldBinding>(hostBinding);
            if (binding.Characters != host || binding.Value == null || bindings.Worlds.CalculateEntityCount() != 1) return false;
            var current = bindings.Worlds.GetSingleton<PyWorld>();
            return current.Value == binding.Value && current.Lifetime == binding.Lifetime &&
                host->TrySetCapsule(ref *current.Value, body, shape);
        }

        public void OnCreate(ref SystemState state)
        {
            bindings.Create(ref state);
            platformerJobs.Create(ref state);
            PyBodies.ControllerQueries<PyCharacterCleanup, PyCharacterDefinition>(ref state, out pendingQuery, out removedQuery,
                ComponentType.ReadOnly<LocalTransform>(), ComponentType.ReadOnly<PyCharacterControl>(), ComponentType.ReadOnly<PyCharacterInput>(), ComponentType.ReadOnly<PyCharacterState>());
            liveQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyCharacterCleanup>(), ComponentType.ReadOnly<PyBody>(), ComponentType.ReadOnly<PyCharacterControl>(), ComponentType.ReadWrite<PyCharacterInput>(), ComponentType.ReadWrite<PyCharacterState>());
            capsuleQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyCharacterCleanup>(), ComponentType.ReadOnly<PyBody>(), ComponentType.ReadWrite<PyCharacterCapsuleRequest>());
            requests = state.GetComponentTypeHandle<PyCharacterCapsuleRequest>(false);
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
            if (host != null && !hostBinding.Equals(bindings.Session)) ReleaseHost(state.EntityManager);
            if (pendingQuery.IsEmptyIgnoreFilter && liveQuery.IsEmptyIgnoreFilter && removedQuery.IsEmptyIgnoreFilter) return;
            var entities = state.EntityManager;
            if (host == null || !removedQuery.IsEmptyIgnoreFilter || !pendingQuery.IsEmptyIgnoreFilter) entities.CompleteDependencyBeforeRW<PyWorld>();
            if (host == null)
            {
                storage = (HostStorage*)UnsafeUtility.Malloc(sizeof(HostStorage), 64, Allocator.Persistent);
                *storage = new HostStorage { Host = PyCharacterHost.Create() };
                hostBinding = bindings.Session;
                bindings.Binding.Characters = host;
                entities.SetComponentData(hostBinding, bindings.Binding);
            }
            if (!removedQuery.IsEmptyIgnoreFilter)
            {
                var removed = removedQuery.ToEntityArray(Allocator.Temp);
                PySpawnOrder.Sort(entities, removed);
                var retired = new PyBodyRetirements(host, world->Bodies.Length, removed.Length);
                for (int i = 0; i < removed.Length; i++)
                {
                    var e = removed[i];
                    int id = entities.GetComponentData<PyCharacterCleanup>(e).Body;
                    if (host->Platformer != null)
                        host->Platformer->Deactivate(ref *world, ref host->Characters, host->Characters.CharacterOf(id));
                    int stand = host->Characters.StandShapeOf(host->Characters.CharacterOf(id));
                    PySuspendedShape.Save(entities, e, *world, id, entities.HasComponent<PyCharacterDefinition>(e), stand + 1);
                    retired.Retire(id);
                    host->RemoveRetired(ref *world, id);
                    entities.RemoveComponent<PyBody>(e);
                }
                retired.Finish();
                removed.Dispose();
                entities.RemoveComponent<PyCharacterCleanup>(removedQuery);
            }
            if (!pendingQuery.IsEmptyIgnoreFilter)
            {
                var pending = pendingQuery.ToEntityArray(Allocator.Temp);
                PySpawnOrder.Sort(entities, pending);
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
            int pieces = PyBodies.PiecesFor(workers, host->Count, 16);
            if (workers > 1 && pieces > contextCount)
            {
                if (contexts != null) state.CompleteDependency();
                contexts = (CharacterContext*)PyMemory.Realloc(contexts, contextCount * sizeof(CharacterContext), pieces * sizeof(CharacterContext), 64);
                for (; contextCount < pieces; contextCount++) contexts[contextCount] = CharacterContext.Create(0, contextCount);
            }
            var frame = bindings.Binding.Driven;
            var job = new Control
            {
                World = world, Host = host, Bodies = bodies, Controls = controls, Inputs = inputs, States = states,
                Workers = workers, Pieces = pieces, Contexts = contexts, Driven = frame != null && frame->Prepared ? frame : null
            };
            var dep = platformerJobs.Gather(ref state, world, host, state.Dependency);
            if (!capsuleQuery.IsEmptyIgnoreFilter)
            {
                requests.Update(ref state);
                job.HasRequests = true;
                dep = new Capsules
                {
                    World = world, Host = host, Bodies = bodies, Requests = requests, Driven = job.Driven,
                    Pending = &storage->Pending, ChunkCount = capsuleQuery.CalculateChunkCountWithoutFiltering()
                }.Schedule(capsuleQuery, dep);
            }
            if (workers > 1 || liveQuery.CalculateChunkCountWithoutFiltering() > 1)
            {
                job.Pass = PyControllerPass.Gather;
                dep = job.Schedule(liveQuery, dep);
                if (workers > 1)
                    dep = new Advance { World = world, Host = host, Contexts = contexts, Pieces = pieces }.Schedule(pieces, 1, dep);
                job.Pass = PyControllerPass.Simulate;
            }
            dep = job.Schedule(liveQuery, dep);
            state.Dependency = host->Platformer != null ? platformerJobs.Publish(dep) : dep;
        }

        public void OnStartRunning(ref SystemState state)
        {
        }

        public void OnStopRunning(ref SystemState state)
        {
            if (host != null && !state.EntityManager.Exists(hostBinding))
            {
                state.CompleteDependency();
                ReleaseHost(state.EntityManager);
            }
        }

        public void OnDestroy(ref SystemState state)
        {
            state.CompleteDependency();
            ReleaseHost(state.EntityManager);
        }

        void ReleaseHost(EntityManager entities)
        {
            if (host == null) return;
            entities.CompleteDependencyBeforeRW<PyWorld>();
            if (entities.Exists(hostBinding) && entities.HasComponent<PyWorldBinding>(hostBinding))
            {
                var bound = entities.GetComponentData<PyWorldBinding>(hostBinding);
                if (bound.Characters == host)
                {
                    bound.Characters = null;
                    entities.SetComponentData(hostBinding, bound);
                }
            }
            for (int i = 0; i < contextCount; i++) contexts[i].Dispose();
            storage->Pending.Dispose();
            PyMemory.Free(contexts);
            contexts = null;
            contextCount = 0;
            host->Dispose();
            UnsafeUtility.Free(storage, Allocator.Persistent);
            storage = null;
        }
    }
}
#endif
