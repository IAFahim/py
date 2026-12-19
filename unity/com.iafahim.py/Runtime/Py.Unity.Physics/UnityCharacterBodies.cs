#if PY_UNITY_PHYSICS
using Py.Character;
using Unity.Physics;
using UDistanceHit = Unity.Physics.DistanceHit;

namespace Py.Unity
{
    public struct UnityCharacterBodies : IBodyQueries, IBodyWriter
    {
        public UnityPhysicsQueries Queries;
        public PhysicsWorld World;

        public UnityCharacterBodies(PhysicsWorld world, UnityPhysicsQueries queries)
        {
            World = world;
            Queries = queries;
        }

        public bool CastRay<C>(in RayInput input, ref C collector) where C : struct, ICollector<RayHit> => Queries.CastRay(input, ref collector);

        public bool CastShape<C>(in CastInput input, ref C collector) where C : struct, ICollector<CastHit> => Queries.CastShape(input, ref collector);

        public bool Distance<C>(in DistanceInput input, ref C collector) where C : struct, ICollector<DistanceHit> => Queries.Distance(input, ref collector);

        public void OverlapAabb<C>(in Aabb box, in Filter filter, ref C collector) where C : struct, IBodyCollector => Queries.OverlapAabb(box, filter, ref collector);

        public bool IsDynamic(int body) => (uint)body < (uint)World.NumDynamicBodies && World.MotionVelocities[body].InverseMass > 0f;

        public bool BodyPose(int body, out Pose pose)
        {
            if ((uint)body >= (uint)World.Bodies.Length)
            {
                pose = Pose.Identity;
                return false;
            }
            pose = World.Bodies[body].WorldFromBody.ToPy();
            return true;
        }

        public bool BodyDistance(int shape, in Pose pose, int body, float maxDistance, out float distance, out V3 normal)
        {
            distance = 0f;
            normal = default;
            if ((uint)shape >= (uint)Queries.Shapes.Length || !Queries.Shapes[shape].IsCreated || (uint)body >= (uint)World.Bodies.Length) return false;
            var input = new ColliderDistanceInput(Queries.Shapes[shape], maxDistance, pose.ToUnity());
            if (!World.Bodies[body].CalculateDistance(input, out UDistanceHit hit)) return false;
            distance = hit.Distance;
            normal = hit.SurfaceNormal.ToPy();
            return true;
        }

        public void ApplyImpulse(in DeferredImpulse impulse)
        {
            int body = impulse.Body;
            if ((uint)body < (uint)World.NumDynamicBodies)
            {
                var motions = World.MotionVelocities;
                var v = motions[body];
                if (v.InverseMass > 0f)
                {
                    v.LinearVelocity += impulse.LinearVelocityChange.ToUnity();
                    v.AngularVelocity += impulse.AngularVelocityChange.ToUnity();
                    motions[body] = v;
                }
            }
            var d = impulse.Displacement;
            if ((d.x == 0f && d.y == 0f && d.z == 0f) || (uint)body >= (uint)World.Bodies.Length) return;
            var bodies = World.Bodies;
            var b = bodies[body];
            b.WorldFromBody.pos += d.ToUnity();
            bodies[body] = b;
        }

        public void SetPose(int body, in Pose pose)
        {
            if ((uint)body >= (uint)World.Bodies.Length) return;
            var bodies = World.Bodies;
            var b = bodies[body];
            b.WorldFromBody = pose.ToUnity();
            bodies[body] = b;
        }

        public void SetShape(int body, int shape)
        {
            if ((uint)body >= (uint)World.Bodies.Length || (uint)shape >= (uint)Queries.Shapes.Length || !Queries.Shapes[shape].IsCreated) return;
            var bodies = World.Bodies;
            var b = bodies[body];
            b.Collider = Queries.Shapes[shape];
            bodies[body] = b;
        }

        public bool BodyComponents(int body, out Pose pose, out BodyVelocity velocity, out BodyMass mass)
        {
            pose = Pose.Identity;
            velocity = default;
            mass = default;
            mass.Frame = Pose.Identity;
            if ((uint)body >= (uint)World.NumDynamicBodies) return false;
            var v = World.MotionVelocities[body];
            pose = World.Bodies[body].WorldFromBody.ToPy();
            velocity.Linear = v.LinearVelocity.ToPy();
            velocity.Angular = v.AngularVelocity.ToPy();
            mass.Frame = World.MotionDatas[body].BodyFromMotion.ToPy();
            mass.InvMass = v.InverseMass;
            mass.InvInertia = v.InverseInertia.ToPy();
            return true;
        }
    }
}
#endif
