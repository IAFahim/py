#if PY_UNITY_PHYSICS
using System.Runtime.CompilerServices;
using Unity.Physics;
using UAabb = Unity.Physics.Aabb;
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
        public static UAabb ToUnity(this Aabb a) => *(UAabb*)&a;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static Aabb ToPy(this UAabb a) => *(Aabb*)&a;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static OverlapAabbInput ToUnity(in Aabb box, in Filter filter)
        {
            OverlapAabbInput u;
            u.Aabb = box.ToUnity();
            u.Filter = filter.ToUnity();
            return u;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static RaycastInput ToUnity(in RayInput r)
        {
            var u = default(RaycastInput);
            u.Start = r.Start.ToUnity();
            u.End = r.End.ToUnity();
            u.Filter = r.Filter.ToUnity();
            return u;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static PointDistanceInput ToUnity(in PointInput p)
        {
            var u = default(PointDistanceInput);
            fixed (PointInput* s = &p) *(PointHead*)&u = *(PointHead*)s;
            return u;
        }

        struct PointHead
        {
            public fixed int Words[7];
        }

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

    public static unsafe class PyPhysicsLayout
    {
        public static int Check()
        {
            int bad = 0;
            var f = default(Filter);
            var cf = default(CollisionFilter);
            if (sizeof(Filter) != 12 || sizeof(CollisionFilter) != 12) bad |= 1;
            if ((byte*)&f.CollidesWith - (byte*)&f != (byte*)&cf.CollidesWith - (byte*)&cf || (byte*)&f.GroupIndex - (byte*)&f != (byte*)&cf.GroupIndex - (byte*)&cf) bad |= 2;
            var a = default(Aabb);
            var ua = default(UAabb);
            if (sizeof(Aabb) != 24 || sizeof(UAabb) != 24) bad |= 4;
            if ((byte*)&a.max - (byte*)&a != (byte*)&ua.Max - (byte*)&ua) bad |= 8;
            var p = default(PointInput);
            var up = default(PointDistanceInput);
            if ((byte*)&p.MaxDistance - (byte*)&p != (byte*)&up.MaxDistance - (byte*)&up || (byte*)&p.Filter - (byte*)&p != (byte*)&up.Filter - (byte*)&up || (byte*)&up.Filter - (byte*)&up + sizeof(CollisionFilter) != 28) bad |= 16;
            var o = default(OverlapAabbInput);
            if ((byte*)&o.Filter - (byte*)&o != sizeof(UAabb)) bad |= 32;
            return bad;
        }
    }
}
#endif
