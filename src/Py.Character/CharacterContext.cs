using System;
using System.Runtime.InteropServices;

namespace Py.Character
{
    [StructLayout(LayoutKind.Sequential, Size = 256)]
    public unsafe struct CharacterContext : IDisposable
    {
        public Buf<CharacterHit> Hits;
        public Buf<ProjectionHit> ProjectionHits;
        public Buf<DeferredImpulse> Deferred;
        public int DeferredStart;
        public int Id;
        internal Buf<CastHit> CastHits;
        internal Buf<DistanceHit> DistanceHits;
        internal Buf<RayHit> RayHits;
        internal Buf<int> Processed;
        internal Buf<StatefulHit> StatefulScratch;
        internal Buf<int> Candidates;
        internal Buf<float> CandidateBounds;
        internal Aabb Region;
        internal bool HasRegion;
        public bool UseWorldQueries;
        public bool PlanarCast;
        public float QueryMargin;
        public long RegionGathers;
        public long Rests;
        public long Skips;

        public static CharacterContext Create(int capacity = 32, int id = 0)
        {
            var c = default(CharacterContext);
            c.Id = id;
            c.QueryMargin = 0.1f;
            if (capacity != 0) AllocateBuffers(ref c, capacity);
            return c;
        }

        static void AllocateBuffers(ref CharacterContext c, int capacity)
        {
            bool ready = false;
            try
            {
                c.Hits.Reserve(capacity);
                c.ProjectionHits.Reserve(capacity);
                c.Deferred.Reserve(capacity);
                c.CastHits.Reserve(capacity);
                c.DistanceHits.Reserve(capacity);
                c.RayHits.Reserve(capacity);
                c.Processed.Reserve(capacity);
                c.StatefulScratch.Reserve(capacity);
                c.Candidates.Reserve(capacity);
                c.CandidateBounds.Reserve(capacity * 6);
                ready = true;
            }
            finally
            {
                if (!ready) c.Dispose();
            }
        }

        public readonly int DeferredCount => Deferred.Length - DeferredStart;

        public void ClearDeferred()
        {
            Deferred.Clear();
            DeferredStart = 0;
        }

        public void Dispose()
        {
            Hits.Dispose();
            ProjectionHits.Dispose();
            Deferred.Dispose();
            CastHits.Dispose();
            DistanceHits.Dispose();
            RayHits.Dispose();
            Processed.Dispose();
            StatefulScratch.Dispose();
            Candidates.Dispose();
            CandidateBounds.Dispose();
        }
    }

    public unsafe struct CharacterStep
    {
        public World* World;
        public CharacterSystem* System;
        public CharacterContext* Context;
        public CharacterState* State;
        public CharacterProperties* Props;
        public Material* Materials;
        public int MaterialCount;
        public int Index;
        public int Self;
        public int SelfShape;
        public Filter SelfFilter;
        public float Dt;
        public float TickDt;

        public readonly ref CharacterState Body => ref *State;
        public readonly ref CharacterProperties Properties => ref *Props;
        public readonly ref CharacterContext Ctx => ref *Context;
        public readonly ref World Physics => ref *World;
        public readonly ref Py.Body SelfBody => ref World->Bodies.Ptr[Self];
        public readonly V3 Position => State->Pose.pos;
        public readonly Q Rotation => State->Pose.rot;
        public readonly V3 Up => State->GroundingUp;
    }

    public interface ICharacterRules
    {
        StepParams Steps { get; }
        void UpdateGroundingUp(ref CharacterStep s);
        bool CanCollideWithHit(ref CharacterStep s, in BasicHit hit);
        bool IsGroundedOnHit<W>(ref W world, ref CharacterStep s, in BasicHit hit, GroundingEvaluation evaluation) where W : struct, ICharacterWorld;
        void OnMovementHit<W>(ref W world, ref CharacterStep s, ref CharacterHit hit, ref V3 remainingDirection, ref float remainingDistance, V3 originalDirection, float hitDistance) where W : struct, ICharacterWorld;
        void OverrideDynamicHitMasses(ref CharacterStep s, ref BodyMass self, ref BodyMass other, in BasicHit hit);
        void ProjectVelocityOnHits(ref CharacterStep s, ref V3 velocity, ref bool grounded, ref BasicHit groundHit, in V3 originalDirection);
        void ControlVelocity<W>(ref W world, ref CharacterStep s) where W : struct, ICharacterWorld;
        V3 Gravity(ref CharacterStep s);
    }

    public struct DefaultRules : ICharacterRules
    {
        public StepParams StepAndSlope;
        public V3 GravityVector;

        public static DefaultRules Create() => new DefaultRules { StepAndSlope = StepParams.Default, GravityVector = new V3(0f, -30f, 0f) };

        public readonly StepParams Steps => StepAndSlope;
        public void UpdateGroundingUp(ref CharacterStep s) => CharacterDefaults.UpdateGroundingUp(ref s);
        public bool CanCollideWithHit(ref CharacterStep s, in BasicHit hit) => CharacterDefaults.CanCollideWithHit(ref s, hit);
        public bool IsGroundedOnHit<W>(ref W world, ref CharacterStep s, in BasicHit hit, GroundingEvaluation evaluation) where W : struct, ICharacterWorld => CharacterDefaults.IsGroundedOnHit(ref this, ref world, ref s, hit, evaluation, StepAndSlope);
        public void OnMovementHit<W>(ref W world, ref CharacterStep s, ref CharacterHit hit, ref V3 remainingDirection, ref float remainingDistance, V3 originalDirection, float hitDistance) where W : struct, ICharacterWorld => CharacterDefaults.OnMovementHit(ref this, ref world, ref s, ref hit, ref remainingDirection, ref remainingDistance, originalDirection, hitDistance, StepAndSlope);
        public void OverrideDynamicHitMasses(ref CharacterStep s, ref BodyMass self, ref BodyMass other, in BasicHit hit) { }
        public void ProjectVelocityOnHits(ref CharacterStep s, ref V3 velocity, ref bool grounded, ref BasicHit groundHit, in V3 originalDirection) => CharacterDefaults.ProjectVelocityOnHits(ref s, ref velocity, ref grounded, ref groundHit, originalDirection, StepAndSlope);
        public void ControlVelocity<W>(ref W world, ref CharacterStep s) where W : struct, ICharacterWorld { }
        public readonly V3 Gravity(ref CharacterStep s) => GravityVector;
    }
}
