using System.Runtime.CompilerServices;
#if NET
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.Arm;
using System.Runtime.Intrinsics.X86;
#endif

namespace Py
{
    static unsafe class JointLanes
    {
        public const int Width = 4;

#if NET
        public static bool Supported => Vector128.IsHardwareAccelerated && (Sse.IsSupported || AdvSimd.Arm64.IsSupported);

        struct W3
        {
            public Vector128<float> X;
            public Vector128<float> Y;
            public Vector128<float> Z;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public W3(Vector128<float> x, Vector128<float> y, Vector128<float> z)
            {
                X = x;
                Y = y;
                Z = z;
            }

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public static W3 operator +(in W3 a, in W3 b) => new W3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public static W3 operator -(in W3 a, in W3 b) => new W3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public static W3 operator *(in W3 a, Vector128<float> s) => new W3(a.X * s, a.Y * s, a.Z * s);
        }

        struct WQ
        {
            public Vector128<float> X;
            public Vector128<float> Y;
            public Vector128<float> Z;
            public Vector128<float> W;
        }

        struct WM
        {
            public W3 C0;
            public W3 C1;
            public W3 C2;
        }

        struct Side
        {
            public WM InvI;
            public Vector128<float> InvMass;
            public WQ Rot;
            public WQ Rot0;
            public W3 V;
            public Vector128<float> VTail;
            public W3 W;
            public Vector128<float> WTail;
            public W3 Dp;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector128<float> L(float* p) => Vector128.Load(p);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector128<float> Neg(Vector128<float> v) => Vector128.Xor(v, Vector128.Create(-0f));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static W3 Neg(in W3 a) => new W3(Neg(a.X), Neg(a.Y), Neg(a.Z));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector128<float> Dot(in W3 a, in W3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static W3 Cross(in W3 a, in W3 b) => new W3(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static W3 Mul(in WM m, in W3 v) => m.C0 * v.X + m.C1 * v.Y + m.C2 * v.Z;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static WQ Mul(in WQ a, in WQ b) => new WQ
        {
            X = a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
            Y = a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
            Z = a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W,
            W = a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z
        };

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static WQ Conjugate(in WQ q) => new WQ { X = Neg(q.X), Y = Neg(q.Y), Z = Neg(q.Z), W = q.W };

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static W3 Rotate(in WQ q, in W3 v)
        {
            var u = new W3(q.X, q.Y, q.Z);
            var t = Cross(u, v) * Vector128.Create(2f);
            return v + t * q.W + Cross(u, t);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Transpose(Vector128<float> r0, Vector128<float> r1, Vector128<float> r2, Vector128<float> r3, out Vector128<float> c0, out Vector128<float> c1, out Vector128<float> c2, out Vector128<float> c3)
        {
            if (Sse.IsSupported)
            {
                var t0 = Sse.UnpackLow(r0, r1);
                var t1 = Sse.UnpackLow(r2, r3);
                var t2 = Sse.UnpackHigh(r0, r1);
                var t3 = Sse.UnpackHigh(r2, r3);
                c0 = Sse.MoveLowToHigh(t0, t1);
                c1 = Sse.MoveHighToLow(t1, t0);
                c2 = Sse.MoveLowToHigh(t2, t3);
                c3 = Sse.MoveHighToLow(t3, t2);
            }
            else
            {
                var t0 = AdvSimd.Arm64.ZipLow(r0, r1).AsDouble();
                var t1 = AdvSimd.Arm64.ZipLow(r2, r3).AsDouble();
                var t2 = AdvSimd.Arm64.ZipHigh(r0, r1).AsDouble();
                var t3 = AdvSimd.Arm64.ZipHigh(r2, r3).AsDouble();
                c0 = AdvSimd.Arm64.ZipLow(t0, t1).AsSingle();
                c1 = AdvSimd.Arm64.ZipHigh(t0, t1).AsSingle();
                c2 = AdvSimd.Arm64.ZipLow(t2, t3).AsSingle();
                c3 = AdvSimd.Arm64.ZipHigh(t2, t3).AsSingle();
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static W3 Gather(float* p0, float* p1, float* p2, float* p3, out Vector128<float> tail)
        {
            Transpose(L(p0), L(p1), L(p2), L(p3), out var x, out var y, out var z, out tail);
            return new W3(x, y, z);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static WQ GatherQ(Q* p0, Q* p1, Q* p2, Q* p3)
        {
            Transpose(L((float*)p0), L((float*)p1), L((float*)p2), L((float*)p3), out var x, out var y, out var z, out var w);
            return new WQ { X = x, Y = y, Z = z, W = w };
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Scatter(float* p0, float* p1, float* p2, float* p3, int mask, in W3 v, Vector128<float> tail)
        {
            Transpose(v.X, v.Y, v.Z, tail, out var r0, out var r1, out var r2, out var r3);
            if ((mask & 1) != 0) r0.Store(p0);
            if ((mask & 2) != 0) r1.Store(p1);
            if ((mask & 4) != 0) r2.Store(p2);
            if ((mask & 8) != 0) r3.Store(p3);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void LoadSide(SolverBody* sb, BodyState* st, int s0, int s1, int s2, int s3, bool dp, out Side side)
        {
            SolverBody* b0 = sb + s0, b1 = sb + s1, b2 = sb + s2, b3 = sb + s3;
            side.InvI.C0 = Gather((float*)&b0->InvI.c0, (float*)&b1->InvI.c0, (float*)&b2->InvI.c0, (float*)&b3->InvI.c0, out _);
            side.InvI.C1 = Gather((float*)&b0->InvI.c1, (float*)&b1->InvI.c1, (float*)&b2->InvI.c1, (float*)&b3->InvI.c1, out _);
            side.InvI.C2 = Gather((float*)&b0->InvI.c2, (float*)&b1->InvI.c2, (float*)&b2->InvI.c2, (float*)&b3->InvI.c2, out side.InvMass);
            side.Rot = GatherQ(&b0->Rot, &b1->Rot, &b2->Rot, &b3->Rot);
            side.Rot0 = GatherQ(&b0->Rot0, &b1->Rot0, &b2->Rot0, &b3->Rot0);
            BodyState* t0 = st + s0, t1 = st + s1, t2 = st + s2, t3 = st + s3;
            side.V = Gather((float*)&t0->V, (float*)&t1->V, (float*)&t2->V, (float*)&t3->V, out side.VTail);
            side.W = Gather((float*)&t0->W, (float*)&t1->W, (float*)&t2->W, (float*)&t3->W, out side.WTail);
            side.Dp = dp ? Gather((float*)&t0->Dp, (float*)&t1->Dp, (float*)&t2->Dp, (float*)&t3->Dp, out _) : default;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void StoreSide(BodyState* st, int s0, int s1, int s2, int s3, int mask, in Side side)
        {
            if (mask == 0) return;
            BodyState* t0 = st + s0, t1 = st + s1, t2 = st + s2, t3 = st + s3;
            Scatter((float*)&t0->V, (float*)&t1->V, (float*)&t2->V, (float*)&t3->V, mask, side.V, side.VTail);
            Scatter((float*)&t0->W, (float*)&t1->W, (float*)&t2->W, (float*)&t3->W, mask, side.W, side.WTail);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static W3 Arm(in Side side, in W3 local, Vector128<float> world) =>
            Select(world, Rotate(Mul(side.Rot, Conjugate(side.Rot0)), local));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static W3 Select(Vector128<float> zero, in W3 v) => new W3(
            Vector128.ConditionalSelect(zero, Vector128<float>.Zero, v.X),
            Vector128.ConditionalSelect(zero, Vector128<float>.Zero, v.Y),
            Vector128.ConditionalSelect(zero, Vector128<float>.Zero, v.Z));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ApplyPoint(ref Side a, ref Side b, in W3 ra, in W3 rb, in W3 p)
        {
            a.V = a.V - p * a.InvMass;
            a.W = a.W - Mul(a.InvI, Cross(ra, p));
            b.V = b.V + p * b.InvMass;
            b.W = b.W + Mul(b.InvI, Cross(rb, p));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static W3 Column(in Side a, in Side b, in W3 ra, in W3 rb, in W3 e, Vector128<float> m) =>
            e * m + Cross(Mul(a.InvI, Cross(ra, e)), ra) + Cross(Mul(b.InvI, Cross(rb, e)), rb);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static WM PointMass(in Side a, in Side b, in W3 ra, in W3 rb)
        {
            var one = Vector128.Create(1f);
            var zero = Vector128<float>.Zero;
            var m = a.InvMass + b.InvMass;
            var c0 = Column(a, b, ra, rb, new W3(one, zero, zero), m);
            var c1 = Column(a, b, ra, rb, new W3(zero, one, zero), m);
            var c2 = Column(a, b, ra, rb, new W3(zero, zero, one), m);
            var r0 = Cross(c1, c2);
            var r1 = Cross(c2, c0);
            var r2 = Cross(c0, c1);
            var det = Dot(c0, r0);
            var small = Vector128.LessThan(Vector128.Abs(det), Vector128.Create(1e-30f));
            var id = one / det;
            WM k;
            k.C0 = Select(small, new W3(r0.X * id, r1.X * id, r2.X * id));
            k.C1 = Select(small, new W3(r0.Y * id, r1.Y * id, r2.Y * id));
            k.C2 = Select(small, new W3(r0.Z * id, r1.Z * id, r2.Z * id));
            return k;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Slots(in JointJob job, int* idx, int* a, int* b, out int writeA, out int writeB, out Vector128<float> worldA, out Vector128<float> worldB)
        {
            writeA = writeB = 0;
            for (int l = 0; l < Width; l++)
            {
                ref var jp = ref job.Preps[idx[l]];
                a[l] = jp.A;
                b[l] = jp.B;
                writeA |= jp.WriteA << l;
                writeB |= jp.WriteB << l;
            }
            worldA = Vector128.Equals(Vector128.Create(a[0], a[1], a[2], a[3]), Vector128<int>.Zero).AsSingle();
            worldB = Vector128.Equals(Vector128.Create(b[0], b[1], b[2], b[3]), Vector128<int>.Zero).AsSingle();
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static W3 Prep(JointPrep* p0, JointPrep* p1, JointPrep* p2, JointPrep* p3, int field)
        {
            if (field == 0) return Gather((float*)&p0->RA, (float*)&p1->RA, (float*)&p2->RA, (float*)&p3->RA, out _);
            if (field == 1) return Gather((float*)&p0->RB, (float*)&p1->RB, (float*)&p2->RB, (float*)&p3->RB, out _);
            return Gather((float*)&p0->D0, (float*)&p1->D0, (float*)&p2->D0, (float*)&p3->D0, out _);
        }

        [SkipLocalsInit]
        static void WarmStart4(in JointJob job, int* idx)
        {
            int* sa = stackalloc int[Width];
            int* sb = stackalloc int[Width];
            Slots(job, idx, sa, sb, out int writeA, out int writeB, out var worldA, out var worldB);
            LoadSide(job.Bodies, job.States, sa[0], sa[1], sa[2], sa[3], false, out var a);
            LoadSide(job.Bodies, job.States, sb[0], sb[1], sb[2], sb[3], false, out var b);
            JointPrep* p0 = job.Preps + idx[0], p1 = job.Preps + idx[1], p2 = job.Preps + idx[2], p3 = job.Preps + idx[3];
            Joint* j0 = job.Joints + idx[0], j1 = job.Joints + idx[1], j2 = job.Joints + idx[2], j3 = job.Joints + idx[3];
            var ra = Arm(a, Prep(p0, p1, p2, p3, 0), worldA);
            var rb = Arm(b, Prep(p0, p1, p2, p3, 1), worldB);
            var lin = Gather((float*)&j0->LinearImpulse, (float*)&j1->LinearImpulse, (float*)&j2->LinearImpulse, (float*)&j3->LinearImpulse, out _);
            var ang = Gather((float*)&j0->AngularImpulse, (float*)&j1->AngularImpulse, (float*)&j2->AngularImpulse, (float*)&j3->AngularImpulse, out _);
            ApplyPoint(ref a, ref b, ra, rb, lin);
            a.W = a.W - Mul(a.InvI, ang);
            b.W = b.W + Mul(b.InvI, ang);
            StoreSide(job.States, sa[0], sa[1], sa[2], sa[3], writeA, a);
            StoreSide(job.States, sb[0], sb[1], sb[2], sb[3], writeB, b);
        }

        [SkipLocalsInit]
        static void Solve4(in JointJob job, int* idx, bool useBias)
        {
            int* sa = stackalloc int[Width];
            int* sb = stackalloc int[Width];
            Slots(job, idx, sa, sb, out int writeA, out int writeB, out var worldA, out var worldB);
            LoadSide(job.Bodies, job.States, sa[0], sa[1], sa[2], sa[3], true, out var a);
            LoadSide(job.Bodies, job.States, sb[0], sb[1], sb[2], sb[3], true, out var b);
            JointPrep* p0 = job.Preps + idx[0], p1 = job.Preps + idx[1], p2 = job.Preps + idx[2], p3 = job.Preps + idx[3];
            Joint* j0 = job.Joints + idx[0], j1 = job.Joints + idx[1], j2 = job.Joints + idx[2], j3 = job.Joints + idx[3];
            var localA = Prep(p0, p1, p2, p3, 0);
            var localB = Prep(p0, p1, p2, p3, 1);
            var ra = Arm(a, localA, worldA);
            var rb = Arm(b, localB, worldB);
            var d = Prep(p0, p1, p2, p3, 2) + (b.Dp + rb - localB) - (a.Dp + ra - localA);
            var mass = PointMass(a, b, ra, rb);
            var cdot = b.V + Cross(b.W, rb) - a.V - Cross(a.W, ra);
            var lin = Gather((float*)&j0->LinearImpulse, (float*)&j1->LinearImpulse, (float*)&j2->LinearImpulse, (float*)&j3->LinearImpulse, out _);
            W3 p;
            if (useBias)
            {
                var soft = job.Soft;
                p = Neg(Mul(mass, (cdot + d * Vector128.Create(soft.BiasRate)) * Vector128.Create(soft.MassScale))) - lin * Vector128.Create(soft.ImpulseScale);
            }
            else p = Neg(Mul(mass, cdot));
            lin = lin + p;
            ApplyPoint(ref a, ref b, ra, rb, p);
            StoreSide(job.States, sa[0], sa[1], sa[2], sa[3], writeA, a);
            StoreSide(job.States, sb[0], sb[1], sb[2], sb[3], writeB, b);
            Store(j0, 0, lin);
            Store(j1, 1, lin);
            Store(j2, 2, lin);
            Store(j3, 3, lin);
            if (!useBias)
            {
                var len = Vector128.Sqrt(lin.X * lin.X + lin.Y * lin.Y + lin.Z * lin.Z);
                j0->StepImpulse += len.GetElement(0);
                j1->StepImpulse += len.GetElement(1);
                j2->StepImpulse += len.GetElement(2);
                j3->StepImpulse += len.GetElement(3);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Store(Joint* j, int l, in W3 v) => j->LinearImpulse = new V3(v.X.GetElement(l), v.Y.GetElement(l), v.Z.GetElement(l));

        [SkipLocalsInit]
        public static void Groups(in JointJob job, int firstGroup, int endGroup, int phase)
        {
            int* pos = stackalloc int[Width];
            int* end = stackalloc int[Width];
            int* idx = stackalloc int[Width];
            var groups = job.Groups;
            var order = job.Order;
            var preps = job.Preps;
            int next = firstGroup;
            for (int l = 0; l < Width; l++) pos[l] = end[l] = 0;
            while (true)
            {
                int live = 0, wide = 0;
                for (int l = 0; l < Width; l++)
                {
                    if (pos[l] == end[l] && next < endGroup)
                    {
                        pos[l] = groups[next];
                        end[l] = groups[next + 1];
                        next++;
                    }
                    if (pos[l] < end[l])
                    {
                        int i = order[pos[l]];
                        idx[l] = i;
                        live++;
                        wide += preps[i].Lane;
                    }
                    else idx[l] = -1;
                }
                if (live == 0) return;
                if (wide == Width)
                {
                    if (phase == StepPhase.JointWarmStart) WarmStart4(job, idx);
                    else Solve4(job, idx, phase == StepPhase.JointSolve);
                }
                else
                {
                    for (int l = 0; l < Width; l++)
                    {
                        if (idx[l] < 0) continue;
                        if (phase == StepPhase.JointWarmStart) World.WarmStartJoint(job, idx[l]);
                        else World.SolveJoint(job, idx[l], phase == StepPhase.JointSolve);
                    }
                }
                for (int l = 0; l < Width; l++) if (pos[l] < end[l]) pos[l]++;
            }
        }
#else
        public static bool Supported => false;
#endif
    }
}
