using System;
using System.Runtime.CompilerServices;

namespace Py
{
    [Serializable]
    public struct WarmContact
    {
        public int BodyA;
        public int BodyB;
        public int KeyA;
        public int KeyB;
        public int Feature;
        public float Normal;
        public V3 Friction;
    }

    [Serializable]
    public struct CachedManifold
    {
        public int BodyA;
        public int BodyB;
        public int ShapeA;
        public int ShapeB;
        public Pose Rel;
        public V3 Normal;
        public ushort Count;
        public ushort Age;
        public ContactPoint P0;
        public ContactPoint P1;
        public ContactPoint P2;
        public ContactPoint P3;
    }

    [Serializable]
    public struct CachedGap
    {
        public int BodyA;
        public int BodyB;
        public int ShapeA;
        public int ShapeB;
        public Pose Rel;
        public float Gap;
        public float Reach;
        public int Age;
    }

    public struct SolverBody
    {
        public M3 InvI;
        public float InvMass;
        public V3 Com;
        public Q Rot;
        public Q Rot0;
        public Q InertiaRot;
        public V3 InvLocal;
        public float Gravity;
        public int Body;
        public byte Moves;
    }

    public struct PairInfo
    {
        public int A;
        public int B;
        public int FirstConstraint;
        public int ConstraintCount;
        public byte Trigger;
        public byte Report;
        public byte Touching;
        public ushort KeyA;
        public V3 Point;
        public V3 Normal;
        public float Impulse;
    }

    [Serializable]
    public struct TouchPair
    {
        public int A;
        public int B;
        public byte Trigger;
        internal byte Retired;
        public ushort KeyA;
        public V3 Point;
        public V3 Normal;
        public float Impulse;
    }

    struct ServoSeam
    {
        public float Sine;
        public float Cosine;
    }

    struct JointPrep
    {
        public int A;
        public int B;
        public V3 RA;
        public V3 RB;
        public V3 D0;
        public M3 AngMass;
        public V3 Axis;
        public V3 Perp1;
        public V3 Perp2;
        public V3 Align0;
        public float Angle0;
        public V3 Rot0;
        public V3 Drive0;
        public float DriveBeta;
        public float DriveGamma;
        public Q QA;
        public Q QB;
        public byte Active;
        public byte WriteA;
        public byte WriteB;
        public byte Lane;
        public byte Offset;
    }

    unsafe struct JointJob
    {
        public Joint* Joints;
        public JointPrep* Preps;
        public ServoSeam* Seams;
        public SolverBody* Bodies;
        public BodyState* States;
        public int* Order;
        public int* Groups;
        public float H;
        public Soft Soft;
        public bool Lanes;
        public bool FinalRelax;
    }

    struct Soft
    {
        public float BiasRate;
        public float MassScale;
        public float ImpulseScale;

        public static Soft Make(float hertz, float zeta, float h)
        {
            if (hertz <= 0f) return new Soft { BiasRate = 0f, MassScale = 1f, ImpulseScale = 0f };
            float omega = M.TwoPi * hertz;
            float a1 = 2f * zeta + h * omega;
            float a2 = h * omega * a1;
            float a3 = 1f / (1f + a2);
            return new Soft { BiasRate = omega / a1, MassScale = a2 * a3, ImpulseScale = a3 };
        }
    }

    static class Mat
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static M3 WorldInverseInertia(Q rot, V3 inv)
        {
            var r = M3.FromQ(rot);
            var a = new M3(r.c0 * inv.x, r.c1 * inv.y, r.c2 * inv.z);
            return a * r.Transpose();
        }

        public static M3 Inverse(in M3 m)
        {
            var c0 = m.c0;
            var c1 = m.c1;
            var c2 = m.c2;
            var r0 = M.Cross(c1, c2);
            var r1 = M.Cross(c2, c0);
            var r2 = M.Cross(c0, c1);
            float det = M.Dot(c0, r0);
            if (MathF.Abs(det) < 1e-30f) return default;
            float id = 1f / det;
            return new M3(r0 * id, r1 * id, r2 * id).Transpose();
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static M3 Add(in M3 a, in M3 b) => new M3(a.c0 + b.c0, a.c1 + b.c1, a.c2 + b.c2);
    }
}
