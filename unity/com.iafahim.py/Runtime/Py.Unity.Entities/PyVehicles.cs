#if PY_ENTITIES
using System;
using Py.Vehicles;
using Unity.Burst;
using Unity.Jobs;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Transforms;

namespace Py.Unity
{
    public struct PyVehicleDefinition : IComponentData
    {
        public VehicleSpec Spec;
        public V3 HalfExtents;
        public V3 CenterOfMass;
        public Filter Filter;
        public float Mass;
        public float LinearDamping;
        public float AngularDamping;
    }

    [InternalBufferCapacity(4)]
    public struct PyWheel : IBufferElementData
    {
        public WheelSpec Spec;
        public WheelState State;
        public WheelContact Contact;
    }

    [InternalBufferCapacity(16)]
    public struct PyVehicleTable : IBufferElementData
    {
        public float Value;
    }

    public struct PyVehicleInput : IComponentData
    {
        public float Steering;
        public float Throttle;
        public float Brake;
        public float Handbrake;
    }

    public struct PyVehicleState : IComponentData
    {
        public VehicleState State;
        public VehicleTelemetry Telemetry;
    }

    public struct PyVehicleCleanup : ICleanupComponentData
    {
        public int Body;
    }

    [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
    public unsafe struct PyVehicleTickJob : IJob
    {
        [NativeDisableUnsafePtrRestriction] public World* World;
        [NativeDisableUnsafePtrRestriction] public PyVehicleHost* Host;
        public float DeltaTime;

        public void Execute() => Host->Step(ref *World, DeltaTime);
    }

    public unsafe struct PyVehicleHost : IDisposable
    {
        public Buf<int> Bodies;
        public Buf<VehicleBody> Chassis;
        public Buf<VehicleSpec> Specs;
        public Buf<VehicleState> States;
        public Buf<VehicleInput> Inputs;
        public Buf<VehicleTelemetry> Telemetry;
        public Buf<WheelSpec> WheelSpecs;
        public Buf<WheelState> Wheels;
        public Buf<WheelContact> Contacts;
        public Buf<float> Table;
        Buf<ulong> pushOrder;

        public static PyVehicleHost Create() => new PyVehicleHost
        {
            Bodies = new Buf<int>(8),
            Chassis = new Buf<VehicleBody>(8),
            Specs = new Buf<VehicleSpec>(8),
            States = new Buf<VehicleState>(8),
            Inputs = new Buf<VehicleInput>(8),
            Telemetry = new Buf<VehicleTelemetry>(8),
            WheelSpecs = new Buf<WheelSpec>(32),
            Wheels = new Buf<WheelState>(32),
            Contacts = new Buf<WheelContact>(32),
            Table = new Buf<float>(128)
        };

        public readonly int Count => Bodies.Length;

        public static int AddChassis(ref World world, in PyVehicleDefinition vehicle, Pose pose) => AddChassis(ref world, vehicle, pose, default);

        internal static int AddChassis(ref World world, in PyVehicleDefinition vehicle, Pose pose, PySuspendedShape saved)
        {
            int shape = saved.Box(ref world.Shapes, V3.Zero, vehicle.HalfExtents);
            int body = world.AddDynamic(shape, pose, vehicle.Mass, vehicle.Filter);
            ref var motion = ref world.MotionRef(body);
            motion.CenterOfMass = new Pose(Q.Identity, vehicle.CenterOfMass);
            motion.LinearDamping = vehicle.LinearDamping;
            motion.AngularDamping = vehicle.AngularDamping;
            return body;
        }

        public void Clear()
        {
            Bodies.Clear();
            Chassis.Clear();
            Specs.Clear();
            States.Clear();
            Inputs.Clear();
            Telemetry.Clear();
            WheelSpecs.Clear();
            Wheels.Clear();
            Contacts.Clear();
            Table.Clear();
        }

        static bool Fits(int start, int count, int length) =>
            count == 0 || ((uint)start <= (uint)length && (uint)count <= (uint)(length - start));

        public int Gather(int body, in VehicleSpec spec, in PyVehicleState state, in PyVehicleInput input, PyWheel* wheels, int wheelCount, float* table, int tableCount)
        {
            var placed = spec;
            if (wheels == null || (uint)wheelCount > VehicleSimulation.MaxWheelsPerVehicle) wheelCount = 0;
            if (wheelCount == 0 || (spec.WheelCount != 0 && spec.WheelCount != wheelCount) ||
                tableCount < 0 || (tableCount != 0 && table == null) ||
                !Fits(spec.TorqueCurveStart, spec.TorqueCurveCount, tableCount) ||
                !Fits(spec.ForwardGearStart, spec.ForwardGearCount, tableCount) ||
                !Fits(spec.ReverseGearStart, spec.ReverseGearCount, tableCount))
            {
                placed.Disabled = 1;
                placed.TorqueCurveStart = placed.ForwardGearStart = placed.ReverseGearStart = 0;
                placed.TorqueCurveCount = placed.ForwardGearCount = placed.ReverseGearCount = 0;
                tableCount = 0;
            }
            int tableStart = Table.Length;
            placed.FirstWheel = WheelSpecs.Length;
            placed.WheelCount = wheelCount;
            placed.TorqueCurveStart += tableStart;
            placed.ForwardGearStart += tableStart;
            placed.ReverseGearStart += tableStart;
            int end = placed.FirstWheel + wheelCount;
            if (end > WheelSpecs.Capacity) WheelSpecs.Reserve(end);
            if (end > Wheels.Capacity) Wheels.Reserve(end);
            if (end > Contacts.Capacity) Contacts.Reserve(end);
            var specs = WheelSpecs.Ptr + placed.FirstWheel;
            var states = Wheels.Ptr + placed.FirstWheel;
            var contacts = Contacts.Ptr + placed.FirstWheel;
            for (int w = 0; w < wheelCount; w++)
            {
                specs[w] = wheels[w].Spec;
                states[w] = wheels[w].State;
                contacts[w] = wheels[w].Contact;
            }
            WheelSpecs.Length = Wheels.Length = Contacts.Length = end;
            Table.AddRange(table, tableCount);
            Chassis.Add(default);
            Specs.Add(placed);
            States.Add(state.State);
            Telemetry.Add(state.Telemetry);
            Inputs.Add(new VehicleInput { Steering = input.Steering, Throttle = input.Throttle, Brake = input.Brake, Handbrake = input.Handbrake });
            return Bodies.Add(body);
        }

        public void Step(ref World world, float deltaTime)
        {
            int count = Bodies.Length;
            if (count == 0) return;
            world.UpdateBroadphase();
            Advance(world, 0, count, deltaTime);
            Finish(ref world);
        }

        internal void Advance(in World world, int start, int end, float deltaTime)
        {
            VehicleWorld.Step(in world, Bodies.AsSpan(), Chassis.AsSpan(), Specs.AsSpan(), States.AsSpan(), Inputs.AsSpan(), Wheels.AsSpan(), WheelSpecs.AsSpan(), Contacts.AsSpan(), Telemetry.AsSpan(), Table.AsSpan(), deltaTime, start, end);
        }

        internal void Finish(ref World world)
        {
            VehicleWorld.StoreMotions(in world, Bodies.AsSpan(), Chassis.AsSpan(), Telemetry.AsSpan(), 0, Count);
            int previous = -1;
            bool wakes = false, reactions = false;
            for (int i = 0; i < Count; i++)
            {
                ref var status = ref Telemetry.Ptr[i];
                if (status.Reactions == 0 && status.Store != VehicleStore.WriteAndWake) continue;
                reactions |= status.Reactions != 0;
                wakes |= status.Store == VehicleStore.WriteAndWake;
                int body = Bodies.Ptr[i];
                if (body < previous)
                {
                    SubmitOrdered(ref world);
                    return;
                }
                previous = body;
            }
            if (wakes) VehicleWorld.Wake(ref world, Bodies.AsSpan(), Telemetry.AsSpan());
            if (reactions) VehicleWorld.ApplyReactions(ref world, Specs.AsSpan(), Telemetry.AsSpan(), Contacts.AsSpan());
        }

        void SubmitOrdered(ref World world)
        {
            pushOrder.Clear();
            for (int i = 0; i < Count; i++)
            {
                ref var status = ref Telemetry.Ptr[i];
                if (status.Reactions != 0 || status.Store == VehicleStore.WriteAndWake)
                    pushOrder.Add(((ulong)(uint)Bodies.Ptr[i] << 32) | (uint)i);
            }
            NativeSortExtension.Sort(pushOrder.Ptr, pushOrder.Length);
            for (int i = 0; i < pushOrder.Length; i++)
            {
                int index = (int)pushOrder.Ptr[i];
                if (Telemetry.Ptr[index].Store == VehicleStore.WriteAndWake)
                    world.AddPush(new Push { Body = Bodies.Ptr[index] });
            }
            for (int i = 0; i < pushOrder.Length; i++)
            {
                int index = (int)pushOrder.Ptr[i];
                if (Telemetry.Ptr[index].Reactions == 0) continue;
                ref var spec = ref Specs.Ptr[index];
                VehicleWorld.ApplyReactions(ref world, Contacts.AsSpan().Slice(spec.FirstWheel, spec.WheelCount));
            }
        }

        public readonly void Scatter(int index, ref PyVehicleState state, PyWheel* wheels)
        {
            state.State = States.Ptr[index];
            state.Telemetry = Telemetry.Ptr[index];
            ref var spec = ref Specs.Ptr[index];
            for (int w = 0; w < spec.WheelCount; w++)
            {
                wheels[w].State = Wheels.Ptr[spec.FirstWheel + w];
                wheels[w].Contact = Contacts.Ptr[spec.FirstWheel + w];
            }
        }

        public void Dispose()
        {
            Bodies.Dispose();
            Chassis.Dispose();
            Specs.Dispose();
            States.Dispose();
            Inputs.Dispose();
            Telemetry.Dispose();
            WheelSpecs.Dispose();
            Wheels.Dispose();
            Contacts.Dispose();
            Table.Dispose();
            pushOrder.Dispose();
        }
    }

    [UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
    [UpdateAfter(typeof(PyCharacterSystem))]
    [UpdateBefore(typeof(PyStepSystem))]
    public unsafe partial struct PyVehicleSystem : ISystem
    {
        [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
        struct Advance : IJobParallelFor
        {
            [NativeDisableUnsafePtrRestriction] public World* World;
            [NativeDisableUnsafePtrRestriction] public PyVehicleHost* Host;
            public int Pieces;

            public void Execute(int index)
            {
                long count = Host->Count;
                int start = (int)(index * count / Pieces);
                int end = (int)((index + 1) * count / Pieces);
                Host->Advance(*World, start, end, World->FixedDelta);
            }
        }

        [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
        struct Control : IJobChunk
        {
            [NativeDisableUnsafePtrRestriction] public World* World;
            [NativeDisableUnsafePtrRestriction] public PyVehicleHost* Host;
            [ReadOnly] public ComponentTypeHandle<PyBody> Bodies;
            [ReadOnly] public ComponentTypeHandle<PyVehicleDefinition> Definitions;
            [ReadOnly] public ComponentTypeHandle<PyVehicleInput> Inputs;
            [ReadOnly] public BufferTypeHandle<PyVehicleTable> Tables;
            public ComponentTypeHandle<PyVehicleState> States;
            public BufferTypeHandle<PyWheel> Wheels;
            public PyControllerPass Pass;
            public int Workers;
            int next;

            public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
            {
                var states = chunk.GetComponentDataPtrRW(ref States);
                var wheels = chunk.GetBufferAccessor(ref Wheels);
                if (Pass != PyControllerPass.Simulate)
                {
                    if (unfilteredChunkIndex == 0)
                    {
                        Host->Clear();
                        if (Workers > 1) World->UpdateBroadphase();
                    }
                    var bodies = chunk.GetComponentDataPtrRO(ref Bodies);
                    var definitions = chunk.GetComponentDataPtrRO(ref Definitions);
                    var inputs = chunk.GetComponentDataPtrRO(ref Inputs);
                    var tables = chunk.GetBufferAccessor(ref Tables);
                    for (int i = 0; i < chunk.Count; i++)
                    {
                        var car = wheels[i];
                        var table = tables[i];
                        Host->Gather(bodies[i].Id, definitions[i].Spec, states[i], inputs[i],
                            (PyWheel*)car.GetUnsafeReadOnlyPtr(), car.Length, (float*)table.GetUnsafeReadOnlyPtr(), table.Length);
                    }
                    if (Pass == PyControllerPass.Gather) return;
                }
                if (unfilteredChunkIndex == 0)
                {
                    if (Workers > 1) Host->Finish(ref *World);
                    else Host->Step(ref *World, World->FixedDelta);
                }
                for (int i = 0; i < chunk.Count; i++) Host->Scatter(next++, ref states[i], (PyWheel*)wheels[i].GetUnsafePtr());
            }
        }

        PyWorldBindings bindings;
        EntityQuery pendingQuery;
        EntityQuery liveQuery;
        EntityQuery removedQuery;
        ComponentTypeHandle<PyBody> bodies;
        ComponentTypeHandle<PyVehicleDefinition> definitions;
        ComponentTypeHandle<PyVehicleInput> inputs;
        BufferTypeHandle<PyVehicleTable> tables;
        ComponentTypeHandle<PyVehicleState> states;
        BufferTypeHandle<PyWheel> wheels;
        PyVehicleHost* host;

        public void OnCreate(ref SystemState state)
        {
            bindings.Create(ref state);
            PyBodies.ControllerQueries<PyVehicleCleanup, PyVehicleDefinition>(ref state, out pendingQuery, out removedQuery,
                ComponentType.ReadOnly<LocalTransform>(), ComponentType.ReadOnly<PyVehicleInput>(), ComponentType.ReadOnly<PyVehicleState>(),
                ComponentType.ReadOnly<PyWheel>(), ComponentType.ReadOnly<PyVehicleTable>());
            liveQuery = state.GetEntityQuery(ComponentType.ReadOnly<PyVehicleCleanup>(), ComponentType.ReadOnly<PyBody>(), ComponentType.ReadOnly<PyVehicleDefinition>(), ComponentType.ReadOnly<PyVehicleInput>(), ComponentType.ReadOnly<PyVehicleTable>(), ComponentType.ReadWrite<PyVehicleState>(), ComponentType.ReadWrite<PyWheel>());
            bodies = state.GetComponentTypeHandle<PyBody>(true);
            definitions = state.GetComponentTypeHandle<PyVehicleDefinition>(true);
            inputs = state.GetComponentTypeHandle<PyVehicleInput>(true);
            tables = state.GetBufferTypeHandle<PyVehicleTable>(true);
            states = state.GetComponentTypeHandle<PyVehicleState>(false);
            wheels = state.GetBufferTypeHandle<PyWheel>(false);
            state.RequireForUpdate(bindings.Worlds);
        }

        public void OnUpdate(ref SystemState state)
        {
            var py = bindings.Resolve(state.EntityManager);
            var world = py.Value;
            if (world == null) return;
            if (pendingQuery.IsEmptyIgnoreFilter && liveQuery.IsEmptyIgnoreFilter && removedQuery.IsEmptyIgnoreFilter) return;
            var entities = state.EntityManager;
            if (!removedQuery.IsEmptyIgnoreFilter || !pendingQuery.IsEmptyIgnoreFilter) entities.CompleteDependencyBeforeRW<PyWorld>();
            if (!removedQuery.IsEmptyIgnoreFilter)
            {
                var removed = removedQuery.ToEntityArray(Allocator.Temp);
                PySpawnOrder.Sort(entities, removed);
                var retired = new PyBodyRetirements(bindings.Binding.Characters, world->Bodies.Length, removed.Length);
                for (int i = 0; i < removed.Length; i++)
                {
                    var e = removed[i];
                    int id = entities.GetComponentData<PyVehicleCleanup>(e).Body;
                    PySuspendedShape.Save(entities, e, *world, id, entities.HasComponent<PyVehicleDefinition>(e));
                    retired.Retire(id);
                    world->Remove(id);
                    entities.RemoveComponent<PyBody>(e);
                }
                retired.Finish();
                removed.Dispose();
                entities.RemoveComponent<PyVehicleCleanup>(removedQuery);
            }
            if (!pendingQuery.IsEmptyIgnoreFilter)
            {
                var pending = pendingQuery.ToEntityArray(Allocator.Temp);
                PySpawnOrder.Sort(entities, pending);
                for (int i = 0; i < pending.Length; i++)
                {
                    var e = pending[i];
                    int body = PyVehicleHost.AddChassis(ref *world, entities.GetComponentData<PyVehicleDefinition>(e), PyBodies.PoseOf(entities.GetComponentData<LocalTransform>(e)), PySuspendedShape.Take(entities, e));
                    entities.AddComponentData(e, new PyBody { Id = body });
                    entities.AddComponentData(e, new PyVehicleCleanup { Body = body });
                }
                pending.Dispose();
            }
            if (liveQuery.IsEmptyIgnoreFilter) return;
            if (host == null)
            {
                host = (PyVehicleHost*)UnsafeUtility.Malloc(sizeof(PyVehicleHost), 64, Allocator.Persistent);
                *host = PyVehicleHost.Create();
            }
            bodies.Update(ref state);
            definitions.Update(ref state);
            inputs.Update(ref state);
            tables.Update(ref state);
            states.Update(ref state);
            wheels.Update(ref state);
            int count = liveQuery.CalculateEntityCount();
            int workers = py.Workers == 1 ? 1 : PyBodies.WorkersFor(py.Workers, count, 16);
            var job = new Control
            {
                World = world, Host = host, Bodies = bodies, Definitions = definitions, Inputs = inputs,
                States = states, Wheels = wheels, Tables = tables, Workers = workers
            };
            var dep = state.Dependency;
            if (workers > 1 || liveQuery.CalculateChunkCountWithoutFiltering() > 1)
            {
                job.Pass = PyControllerPass.Gather;
                dep = job.Schedule(liveQuery, dep);
                if (workers > 1)
                {
                    int pieces = PyBodies.PiecesFor(workers, count, 4);
                    dep = new Advance { World = world, Host = host, Pieces = pieces }.Schedule(pieces, 1, dep);
                }
                job.Pass = PyControllerPass.Simulate;
            }
            state.Dependency = job.Schedule(liveQuery, dep);
        }

        public void OnDestroy(ref SystemState state)
        {
            if (host == null) return;
            state.CompleteDependency();
            host->Dispose();
            UnsafeUtility.Free(host, Allocator.Persistent);
            host = null;
        }
    }
}
#endif
