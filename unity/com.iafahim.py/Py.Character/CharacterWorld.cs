using System.Runtime.CompilerServices;

namespace Py.Character
{
    public interface ICharacterWorld
    {
        void CastAll(ref CharacterStep s, in CastInput input, ref AllCollector<CastHit> collector);
        void DistanceAll(ref CharacterStep s, in DistanceInput input, ref AllCollector<DistanceHit> collector);
        void RayAll(ref CharacterStep s, in RayInput input, ref AllCollector<RayHit> collector);
        bool BodyDistance(ref CharacterStep s, int body, out float distance, out V3 normal);
        bool BodyComponents(int body, out Pose pose, out BodyVelocity velocity, out BodyMass mass);
        bool IsDynamic(int body);
        bool BodyPose(int body, out Pose pose);
        int CharacterOf(int body);
    }

    public interface IBodyQueries : IQueries
    {
        bool BodyComponents(int body, out Pose pose, out BodyVelocity velocity, out BodyMass mass);
        bool IsDynamic(int body);
        bool BodyPose(int body, out Pose pose);
        bool BodyDistance(int shape, in Pose pose, int body, float maxDistance, out float distance, out V3 normal);
    }

    public interface IBodyWriter
    {
        void ApplyImpulse(in DeferredImpulse impulse);
        void SetPose(int body, in Pose pose);
        void SetShape(int body, int shape);
    }

    [System.Serializable]
    public struct CharacterCollider
    {
        public int Shape;
        public Filter Filter;
    }

    public unsafe struct WorldBodyWriter : IBodyWriter
    {
        public World* World;

        public WorldBodyWriter(World* world) => World = world;

        public void ApplyImpulse(in DeferredImpulse impulse) => CharacterSystem.ApplyBody(ref *World, impulse);

        public void SetPose(int body, in Pose pose) => World->Bodies.Ptr[body].Pose = pose;

        public void SetShape(int body, int shape) => World->Bodies.Ptr[body].Shape = shape;
    }

    public unsafe struct PyCharacterWorld : ICharacterWorld
    {
        public World* World;
        public CharacterSystem* System;

        public PyCharacterWorld(World* world, CharacterSystem* system)
        {
            World = world;
            System = system;
        }

        public void CastAll(ref CharacterStep s, in CastInput input, ref AllCollector<CastHit> collector)
        {
            if (s.Context->UseWorldQueries) World->CastShape(input, ref collector);
            else CharacterQueries.CastCandidates(ref s, input, ref collector);
        }

        public void DistanceAll(ref CharacterStep s, in DistanceInput input, ref AllCollector<DistanceHit> collector)
        {
            if (s.Context->UseWorldQueries) World->Distance(input, ref collector);
            else CharacterQueries.DistanceCandidates(ref s, input, ref collector);
        }

        public void RayAll(ref CharacterStep s, in RayInput input, ref AllCollector<RayHit> collector)
        {
            if (s.Context->UseWorldQueries) World->CastRay(input, ref collector);
            else CharacterQueries.RayCandidates(ref s, input, ref collector);
        }

        public bool BodyDistance(ref CharacterStep s, int body, out float distance, out V3 normal)
        {
            ref var self = ref World->Bodies.Ptr[s.Self];
            return new WorldBodyQueries(World).BodyDistance(self.Shape, s.State->Pose, body, 1f, out distance, out normal);
        }

        public bool BodyComponents(int body, out Pose pose, out BodyVelocity velocity, out BodyMass mass) => BodyMath.GetBodyComponents(*World, body, out pose, out velocity, out mass);

        public bool IsDynamic(int body) => BodyMath.IsDynamic(*World, body);

        public bool BodyPose(int body, out Pose pose)
        {
            if ((uint)body >= (uint)World->Bodies.Length || !World->Bodies.Ptr[body].IsAlive)
            {
                pose = Pose.Identity;
                return false;
            }
            pose = World->Bodies.Ptr[body].Pose;
            return true;
        }

        public int CharacterOf(int body) => System->CharacterOf(body);
    }

    public unsafe struct QueriesCharacterWorld<T> : ICharacterWorld where T : unmanaged, IBodyQueries
    {
        public T Queries;
        public int* BodyOfCharacter;
        public int* CharacterOfBody;
        public int CharacterOfBodyCount;
        public CharacterSystem* System;

        public QueriesCharacterWorld(T queries)
        {
            Queries = queries;
            BodyOfCharacter = null;
            CharacterOfBody = null;
            CharacterOfBodyCount = 0;
            System = null;
        }

        public QueriesCharacterWorld(T queries, CharacterSystem* system)
        {
            Queries = queries;
            BodyOfCharacter = null;
            CharacterOfBody = null;
            CharacterOfBodyCount = 0;
            System = system;
        }

        public readonly int SelfBody(in CharacterStep s) => BodyOfCharacter == null ? s.Self : BodyOfCharacter[s.Index];

        public void CastAll(ref CharacterStep s, in CastInput input, ref AllCollector<CastHit> collector)
        {
            var q = input;
            q.IgnoreBody = SelfBody(s);
            Queries.CastShape(q, ref collector);
        }

        public void DistanceAll(ref CharacterStep s, in DistanceInput input, ref AllCollector<DistanceHit> collector)
        {
            var q = input;
            q.IgnoreBody = SelfBody(s);
            Queries.Distance(q, ref collector);
        }

        public void RayAll(ref CharacterStep s, in RayInput input, ref AllCollector<RayHit> collector)
        {
            var q = input;
            q.IgnoreBody = SelfBody(s);
            Queries.CastRay(q, ref collector);
        }

        public bool BodyDistance(ref CharacterStep s, int body, out float distance, out V3 normal) => Queries.BodyDistance(s.SelfShape, s.State->Pose, body, 1f, out distance, out normal);

        public bool BodyComponents(int body, out Pose pose, out BodyVelocity velocity, out BodyMass mass) => Queries.BodyComponents(body, out pose, out velocity, out mass);

        public bool IsDynamic(int body) => Queries.IsDynamic(body);

        public bool BodyPose(int body, out Pose pose) => Queries.BodyPose(body, out pose);

        public readonly int CharacterOf(int body)
        {
            if (CharacterOfBody == null) return System == null ? CharacterConstants.None : System->CharacterOf(body);
            return (uint)body < (uint)CharacterOfBodyCount ? CharacterOfBody[body] : CharacterConstants.None;
        }
    }

    public unsafe struct WorldBodyQueries : IBodyQueries
    {
        public World* World;

        public WorldBodyQueries(World* world) => World = world;

        public bool CastRay<C>(in RayInput input, ref C collector) where C : struct, ICollector<RayHit> => World->CastRay(input, ref collector);
        public bool CastShape<C>(in CastInput input, ref C collector) where C : struct, ICollector<CastHit> => World->CastShape(input, ref collector);
        public bool Distance<C>(in DistanceInput input, ref C collector) where C : struct, ICollector<DistanceHit> => World->Distance(input, ref collector);
        public void OverlapAabb<C>(in Aabb box, in Filter filter, ref C collector) where C : struct, IBodyCollector => World->OverlapAabb(box, filter, ref collector);
        public bool BodyComponents(int body, out Pose pose, out BodyVelocity velocity, out BodyMass mass) => BodyMath.GetBodyComponents(*World, body, out pose, out velocity, out mass);
        public bool IsDynamic(int body) => BodyMath.IsDynamic(*World, body);

        public bool BodyPose(int body, out Pose pose)
        {
            if ((uint)body >= (uint)World->Bodies.Length || !World->Bodies.Ptr[body].IsAlive)
            {
                pose = Pose.Identity;
                return false;
            }
            pose = World->Bodies.Ptr[body].Pose;
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool BodyDistance(int shape, in Pose pose, int body, float maxDistance, out float distance, out V3 normal)
        {
            if ((uint)body < (uint)World->Bodies.Length)
            {
                ref var other = ref World->Bodies.Ptr[body];
                if (other.IsAlive)
                    return Narrow.DistanceShape(World->Shapes, shape, pose, other.Shape, other.Pose, maxDistance, out distance, out _, out normal, out _);
            }
            distance = 0f;
            normal = default;
            return false;
        }
    }
}
