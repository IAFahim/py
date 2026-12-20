#if PY_ENTITIES
using System;
using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Entities;
using Unity.Jobs;

namespace Py.Unity
{
    public struct PyJoint : IComponentData
    {
        public Entity BodyA;
        public Entity BodyB;
        public Joint Constraint;
        public int Order;
        Entity previousA;
        Entity previousB;
        int lifetime;
        long nextTick;

        static bool Same(Entity a, Entity b) => a.Index == b.Index && a.Version == b.Version;

        internal void ResetImpulses()
        {
            Constraint.LinearImpulse = default;
            Constraint.AngularImpulse = default;
            Constraint.AxialImpulse = 0f;
            Constraint.LowerImpulse = 0f;
            Constraint.UpperImpulse = 0f;
            Constraint.MotorImpulse = 0f;
            Constraint.StepImpulse = 0f;
            Constraint.BodyA = Constraint.BodyB = Joint.World;
            previousA = previousB = Entity.Null;
            lifetime = 0;
            nextTick = 0;
        }

        internal unsafe int Attach(ref World world, int session, int a, int b)
        {
            if (Constraint.Enabled == 0 || Constraint.Broken != 0 || a == b ||
                (uint)a >= (uint)world.BodyCount || (uint)b >= (uint)world.BodyCount ||
                !world.Bodies.Ptr[a].IsAlive || !world.Bodies.Ptr[b].IsAlive) return -1;
            if (lifetime != session || nextTick != world.Tick || !Same(previousA, BodyA) || !Same(previousB, BodyB) ||
                Constraint.BodyA != a || Constraint.BodyB != b) ResetImpulses();
            Constraint.BodyA = a;
            Constraint.BodyB = b;
            return world.AddJoint(Constraint);
        }

        internal unsafe void Detach(ref World world, int session, int slot)
        {
            if (slot < 0)
            {
                ResetImpulses();
                return;
            }
            Constraint = world.Joints.Ptr[slot];
            world.Joints.Length = slot;
            previousA = BodyA;
            previousB = BodyB;
            lifetime = session;
            nextTick = world.Tick;
        }
    }

    struct PyJointEntry : IComparable<PyJointEntry>
    {
        public Entity Owner;
        public int Order;
        public int Slot;

        public readonly int CompareTo(PyJointEntry other)
        {
            int order = Order.CompareTo(other.Order);
            if (order != 0) return order;
            int index = Owner.Index.CompareTo(other.Owner.Index);
            return index != 0 ? index : Owner.Version.CompareTo(other.Owner.Version);
        }
    }

    [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
    unsafe struct PyCollectJointsJob : IJobChunk
    {
        [ReadOnly] public EntityTypeHandle Entities;
        [ReadOnly] public ComponentTypeHandle<PyJoint> Joints;
        public NativeList<PyJointEntry> Entries;

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
        {
            var owners = chunk.GetNativeArray(Entities);
            var joints = chunk.GetComponentDataPtrRO(ref Joints);
            for (int i = 0; i < chunk.Count; i++)
                Entries.Add(new PyJointEntry { Owner = owners[i], Order = joints[i].Order, Slot = -1 });
        }
    }

    [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
    unsafe struct PyAttachJointsJob : IJob
    {
        [NativeDisableUnsafePtrRestriction] public World* World;
        public int Lifetime;
        [ReadOnly] public ComponentLookup<PyBody> Bodies;
        [ReadOnly] public ComponentLookup<Disabled> DisabledEntities;
        [ReadOnly] public ComponentLookup<PyJoint> Joints;
        public NativeList<PyJointEntry> Entries;

        public void Execute()
        {
            Entries.Sort();
            for (int i = 0; i < Entries.Length; i++)
            {
                var entry = Entries[i];
                if (DisabledEntities.HasComponent(entry.Owner)) continue;
                var joint = Joints[entry.Owner];
                if (!Bodies.TryGetComponent(joint.BodyA, out var a) || !Bodies.TryGetComponent(joint.BodyB, out var b) ||
                    DisabledEntities.HasComponent(joint.BodyA) || DisabledEntities.HasComponent(joint.BodyB)) continue;
                entry.Slot = joint.Attach(ref *World, Lifetime, a.Id, b.Id);
                Entries[i] = entry;
            }
        }
    }

    [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
    unsafe struct PyDetachJointsJob : IJob
    {
        [NativeDisableUnsafePtrRestriction] public World* World;
        public int Lifetime;
        public ComponentLookup<PyJoint> Joints;
        public NativeList<PyJointEntry> Entries;

        public void Execute()
        {
            for (int i = Entries.Length - 1; i >= 0; i--)
            {
                var entry = Entries[i];
                var joint = Joints[entry.Owner];
                joint.Detach(ref *World, Lifetime, entry.Slot);
                Joints[entry.Owner] = joint;
            }
            Entries.Clear();
        }
    }

    [BurstCompile(FloatPrecision.High, FloatMode.Strict)]
    unsafe struct PyResetJointsJob : IJobChunk
    {
        public ComponentTypeHandle<PyJoint> Joints;

        public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
        {
            var values = chunk.GetComponentDataPtrRW(ref Joints);
            for (int i = 0; i < chunk.Count; i++) values[i].ResetImpulses();
        }
    }

    unsafe struct PyJointStep
    {
        EntityQuery query;
        NativeList<PyJointEntry> entries;
        EntityTypeHandle owners;
        ComponentTypeHandle<PyJoint> read;
        ComponentTypeHandle<PyJoint> reset;
        ComponentLookup<PyBody> bodies;
        ComponentLookup<Disabled> disabled;
        ComponentLookup<PyJoint> constraints;
        ComponentLookup<PyJoint> solved;
        bool active;

        internal void Create(ref SystemState state)
        {
            query = state.GetEntityQuery(new EntityQueryDesc
            {
                All = new[] { ComponentType.ReadWrite<PyJoint>() },
                Options = EntityQueryOptions.IncludeDisabledEntities
            });
            owners = state.GetEntityTypeHandle();
            read = state.GetComponentTypeHandle<PyJoint>(true);
            reset = state.GetComponentTypeHandle<PyJoint>();
            bodies = state.GetComponentLookup<PyBody>(true);
            disabled = state.GetComponentLookup<Disabled>(true);
            constraints = state.GetComponentLookup<PyJoint>(true);
            solved = state.GetComponentLookup<PyJoint>();
        }

        internal JobHandle Attach(ref SystemState state, PyWorld py, JobHandle dependency)
        {
            active = !query.IsEmptyIgnoreFilter;
            if (!active) return dependency;
            if (!entries.IsCreated) entries = new NativeList<PyJointEntry>(query.CalculateEntityCount(), Allocator.Persistent);
            owners.Update(ref state);
            read.Update(ref state);
            bodies.Update(ref state);
            disabled.Update(ref state);
            constraints.Update(ref state);
            var gathered = new PyCollectJointsJob
            {
                Entities = owners,
                Joints = read,
                Entries = entries
            }.Schedule(query, dependency);
            return new PyAttachJointsJob
            {
                World = py.Value,
                Lifetime = py.Lifetime,
                Bodies = bodies,
                DisabledEntities = disabled,
                Joints = constraints,
                Entries = entries
            }.Schedule(gathered);
        }

        internal JobHandle Detach(ref SystemState state, PyWorld py, JobHandle dependency)
        {
            if (!active) return dependency;
            solved.Update(ref state);
            return new PyDetachJointsJob
            {
                World = py.Value,
                Lifetime = py.Lifetime,
                Joints = solved,
                Entries = entries
            }.Schedule(dependency);
        }

        internal void Stop(ref SystemState state)
        {
            if (!active) return;
            active = false;
            state.CompleteDependency();
            reset.Update(ref state);
            new PyResetJointsJob { Joints = reset }.Run(query);
        }

        internal void Dispose(ref SystemState state)
        {
            if (!entries.IsCreated) return;
            Stop(ref state);
            state.CompleteDependency();
            entries.Dispose();
        }
    }
}
#endif
