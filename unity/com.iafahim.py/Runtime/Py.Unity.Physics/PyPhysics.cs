#if PY_UNITY_PHYSICS
using System.Runtime.CompilerServices;
using Unity.Physics;
using UMaterial = Unity.Physics.Material;
using URayHit = Unity.Physics.RaycastHit;
using UCastHit = Unity.Physics.ColliderCastHit;
using UDistanceHit = Unity.Physics.DistanceHit;

namespace Py.Unity
{
    public static unsafe class PyPhysics
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static CollisionFilter ToUnity(this Filter f) => *(CollisionFilter*)&f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Filter ToPy(this CollisionFilter f) => *(Filter*)&f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static CollisionResponsePolicy ToUnity(this CollisionResponse r) =>
            r == CollisionResponse.Collide ? CollisionResponsePolicy.Collide :
            r == CollisionResponse.CollideRaiseEvents ? CollisionResponsePolicy.CollideRaiseCollisionEvents :
            r == CollisionResponse.RaiseTriggerEvents ? CollisionResponsePolicy.RaiseTriggerEvents :
            CollisionResponsePolicy.None;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static CollisionResponse ToPy(this CollisionResponsePolicy r) =>
            r == CollisionResponsePolicy.Collide ? CollisionResponse.Collide :
            r == CollisionResponsePolicy.CollideRaiseCollisionEvents ? CollisionResponse.CollideRaiseEvents :
            r == CollisionResponsePolicy.RaiseTriggerEvents ? CollisionResponse.RaiseTriggerEvents :
            CollisionResponse.None;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static UMaterial ToUnity(this Material m)
        {
            var u = default(UMaterial);
            u.Friction = m.Friction;
            u.Restitution = m.Restitution;
            u.FrictionCombinePolicy = (UMaterial.CombinePolicy)m.FrictionCombine;
            u.RestitutionCombinePolicy = (UMaterial.CombinePolicy)m.RestitutionCombine;
            u.CustomTags = m.CustomTags;
            u.CollisionResponse = m.Response.ToUnity();
            return u;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Material ToPy(this UMaterial u) => new Material
        {
            Friction = u.Friction,
            Restitution = u.Restitution,
            FrictionCombine = (CombinePolicy)u.FrictionCombinePolicy,
            RestitutionCombine = (CombinePolicy)u.RestitutionCombinePolicy,
            Response = u.CollisionResponse.ToPy(),
            CustomTags = u.CustomTags
        };

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static RayHit ToPy(in URayHit h, ushort material) => new RayHit
        {
            Fraction = h.Fraction,
            Position = h.Position.ToPy(),
            Normal = h.SurfaceNormal.ToPy(),
            Body = h.RigidBodyIndex,
            SubKey = (int)h.ColliderKey.Value,
            Material = material
        };

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static CastHit ToPy(in UCastHit h, ushort material) => new CastHit
        {
            Fraction = h.Fraction,
            Position = h.Position.ToPy(),
            Normal = h.SurfaceNormal.ToPy(),
            Body = h.RigidBodyIndex,
            SubKey = (int)h.ColliderKey.Value,
            Material = material
        };

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static DistanceHit ToPy(in UDistanceHit h, ushort material) => new DistanceHit
        {
            Distance = h.Fraction,
            Position = h.Position.ToPy(),
            Normal = h.SurfaceNormal.ToPy(),
            Body = h.RigidBodyIndex,
            SubKey = (int)h.ColliderKey.Value,
            Material = material
        };
    }
}
#endif
