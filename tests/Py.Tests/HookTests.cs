using System;
using System.Runtime.InteropServices;
using System.Threading.Tasks;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class HookTests
{
    struct Rng
    {
        public ulong S;

        public ulong Next()
        {
            S ^= S << 13;
            S ^= S >> 7;
            S ^= S << 17;
            return S;
        }

        public float F() => (Next() >> 40) * (1f / 16777216f);

        public float R(float lo, float hi) => lo + (hi - lo) * F();

        public int I(int n) => (int)(Next() % (ulong)n);

        public Q Rot() => M.Normalize(M.EulerXyz(new V3(R(-3f, 3f), R(-3f, 3f), R(-3f, 3f))));
    }

    static uint Bits(float f) => (uint)BitConverter.SingleToInt32Bits(f);

    [Fact]
    public void CapacityAndColumnsArePaddedTo64()
    {
        var w = World.Create(10);
        try
        {
            int s = w.Shapes.AddSphere(V3.Zero, 0.5f);
            for (int n = 0; n < 300; n++)
            {
                Assert.Equal(0, w.Bodies.Capacity % 64);
                Assert.Equal(w.Bodies.Capacity, w.Motions.Capacity);
                Assert.Equal(w.Bodies.Capacity, w.Bounds.Capacity);
                Assert.Equal(w.Bodies.Capacity, w.ForceX.Length);
                Assert.Equal(w.Bodies.Capacity, w.TorqueZ.Length);
                Assert.Equal(w.Bodies.Capacity / 64, w.MassDirty.Length);
                Assert.Equal(n, w.AddDynamic(s, new Pose(Q.Identity, new V3(n, 0f, 0f)), 1f, Filter.Default));
            }
        }
        finally
        {
            w.Dispose();
        }
    }

    static void CheckColumns(in World w, int capacity)
    {
        Assert.Equal(capacity, w.Bodies.Capacity);
        Assert.Equal(capacity, w.Motions.Capacity);
        Assert.Equal(capacity, w.Bounds.Capacity);
        Assert.Equal(capacity, w.ForceX.Capacity);
        Assert.Equal(capacity, w.ForceZ.Length);
        Assert.Equal(capacity, w.TorqueX.Capacity);
        Assert.Equal(capacity, w.TorqueZ.Length);
        Assert.Equal(capacity / 64, w.MassDirty.Capacity);
    }

    [Theory]
    [InlineData(129, 192)]
    [InlineData(257, 320)]
    [InlineData(576, 576)]
    public void ReservationPadsOnceAndRestoresAcrossGrowth(int requested, int padded)
    {
        var w = World.Create(requested);
        var restored = World.Create(requested);
        try
        {
            int s = w.Shapes.AddSphere(default, 0.5f);
            restored.Shapes.AddSphere(default, 0.5f);
            Assert.Equal(padded, w.StaticIds.Capacity);
            Assert.Equal(padded, w.DynamicIds.Capacity);
            var initial = w.Bodies.Ptr;
            for (int i = 0; i < padded; i++)
                w.AddDynamic(s, new Pose(Q.Identity, new V3(i * 2f, 0f, 0f)), 1f, Filter.Default);
            Assert.True(initial == w.Bodies.Ptr);
            w.ForceZ[padded - 1] = 123f;
            w.TorqueX[padded - 1] = -45f;
            w.SetMassDirty(padded - 1);
            CheckColumns(w, padded);
            w.AddDynamic(s, new Pose(Q.Identity, new V3(padded * 2f, 0f, 0f)), 1f, Filter.Default);
            CheckColumns(w, 2 * padded);
            Assert.Equal(123f, w.ForceZ[padded - 1]);
            Assert.Equal(-45f, w.TorqueX[padded - 1]);
            Assert.Equal(1UL << 63, w.MassDirty[padded / 64 - 1]);
            Assert.Equal(0f, w.ForceZ[padded]);
            Assert.Equal(0f, w.TorqueX[padded]);
            Assert.Equal(0UL, w.MassDirty[padded / 64]);
            var snapshot = new byte[w.SnapshotSize];
            fixed (byte* ptr = snapshot)
            {
                w.Capture(ptr);
                restored.Restore(ptr);
            }
            Assert.Equal(w.Digest(), restored.Digest());
            w.Step();
            restored.Step();
            Assert.Equal(w.Digest(), restored.Digest());
        }
        finally
        {
            w.Dispose();
            restored.Dispose();
        }
    }

    [Fact]
    public void RefreshMassesRecomputesInertiaForDirtyBodiesOnly()
    {
        var w = World.Create();
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f, 0.25f, 1f), Q.Identity);
            int a = w.AddDynamic(box, Pose.Identity, 2f, Filter.Default);
            int b = w.AddDynamic(box, Pose.Identity, 2f, Filter.Default);
            int c = w.AddDynamic(box, Pose.Identity, 2f, Filter.Default);
            int k = w.AddKinematic(box, Pose.Identity, Filter.Default);
            var before = w.Motions[b].InvInertia;
            w.MotionRef(a).InvMass = 1f / 8f;
            w.MotionRef(b).InvMass = 1f / 8f;
            w.MotionRef(c).InvMass = 0f;
            w.SetMassDirty(a);
            w.SetMassDirty(c);
            w.SetMassDirty(k);
            w.RefreshMasses();
            var expect = Motion.FromMass(w.Shapes[box].Mass, 1f / (1f / 8f));
            Assert.Equal(expect.InvInertia, w.Motions[a].InvInertia);
            Assert.Equal(1f / 8f, w.Motions[a].InvMass);
            Assert.Equal(before, w.Motions[b].InvInertia);
            Assert.Equal(V3.Zero, w.Motions[c].InvInertia);
            Assert.Equal(V3.Zero, w.Motions[k].InvInertia);
            for (int i = 0; i < w.MassDirty.Length; i++) Assert.Equal(0UL, w.MassDirty[i]);
            w.MotionRef(b).InvMass = 1f / 8f;
            w.SetMassDirty(b);
            w.Step();
            Assert.Equal(expect.InvInertia, w.Motions[b].InvInertia);
            Assert.Equal(0UL, w.MassDirty[0]);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void ForceColumnsMatchPushesAndClear()
    {
        var a = World.Create();
        var b = World.Create();
        try
        {
            OneBox(ref a);
            OneBox(ref b);
            var force = new V3(5f, 30f, -2f);
            var torque = new V3(1f, -2f, 0.5f);
            a.AddPush(new Push { Body = 0, Force = force, Torque = torque });
            a.Step();
            b.ForceX[0] = force.x;
            b.ForceY[0] = force.y;
            b.ForceZ[0] = force.z;
            b.TorqueX[0] = torque.x;
            b.TorqueY[0] = torque.y;
            b.TorqueZ[0] = torque.z;
            b.Step();
            Assert.InRange(M.Length(a.Motions[0].Linear - b.Motions[0].Linear), 0f, 1e-5f);
            Assert.InRange(M.Length(a.Motions[0].Angular - b.Motions[0].Angular), 0f, 1e-5f);
            Assert.True(M.LengthSq(b.Motions[0].Linear - new V3(0f, -9.81f / 60f, 0f)) > 1e-4f);
            Assert.Equal(0f, b.ForceY[0]);
            Assert.Equal(0f, b.TorqueX[0]);
        }
        finally
        {
            a.Dispose();
            b.Dispose();
        }
    }

    static void OneBox(ref World w)
    {
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f, 0.25f, 1f), Q.Identity);
        w.AddDynamic(box, new Pose(M.Normalize(M.EulerXyz(new V3(0.3f, 0.5f, 0.1f))), new V3(0f, 5f, 0f)), 3f, Filter.Default);
    }

    [Fact]
    public void ForceColumnHoldsBodyAgainstGravity()
    {
        var w = World.Create();
        try
        {
            int s = w.Shapes.AddSphere(V3.Zero, 0.5f);
            int id = w.AddDynamic(s, new Pose(Q.Identity, new V3(0f, 10f, 0f)), 2f, Filter.Default);
            for (int i = 0; i < 120; i++)
            {
                w.ForceY[id] = 2f * 9.81f;
                w.Step();
            }
            Assert.InRange(MathF.Abs(w.Motions[id].Linear.y), 0f, 1e-2f);
            Assert.InRange(w.Bodies[id].Pose.pos.y, 10f, 10.2f);
        }
        finally
        {
            w.Dispose();
        }
    }

    static void RandomBodies(Rng r, Body* bodies, Motion* motions, float* cols, int n)
    {
        for (int i = 0; i < n; i++)
        {
            var b = default(Body);
            b.Pose = new Pose(r.Rot(), new V3(r.R(-5f, 5f), r.R(-5f, 5f), r.R(-5f, 5f)));
            int kind = r.I(10);
            b.Flags = kind == 0 ? BodyFlags.None : kind == 1 ? BodyFlags.Alive : kind == 2 ? BodyFlags.Alive | BodyFlags.Dynamic | BodyFlags.Kinematic : BodyFlags.Alive | BodyFlags.Dynamic;
            if (r.I(10) == 0) b.Mode = Modes.Frozen;
            bodies[i] = b;
            var m = default(Motion);
            m.Linear = new V3(r.R(-3f, 3f), r.R(-3f, 3f), r.I(5) == 0 ? -0f : r.R(-3f, 3f));
            m.Angular = new V3(r.R(-3f, 3f), r.R(-3f, 3f), r.R(-3f, 3f));
            m.CenterOfMass = new Pose(r.Rot(), new V3(r.R(-1f, 1f), 0f, 0f));
            m.InvInertia = new V3(r.R(0f, 4f), r.R(0f, 4f), r.R(0f, 4f));
            m.InvMass = r.I(8) == 0 ? 0f : r.R(0.01f, 3f);
            motions[i] = m;
            for (int c = 0; c < 6; c++)
            {
                int z = r.I(4);
                cols[c * n + i] = z == 0 ? r.R(-100f, 100f) : z == 1 && r.I(8) == 0 ? -0f : 0f;
            }
            if (r.I(3) == 0)
                for (int c = 0; c < 6; c++) cols[c * n + i] = 0f;
        }
    }

#if !PY_NETSTANDARD
    [Fact]
    public void ForceKernelVectorAndScalarGiveSameBits()
    {
        Assert.True(WorldKernels.VectorAvailable || !System.Runtime.Intrinsics.Vector128.IsHardwareAccelerated);
        var r = new Rng { S = 0x1234567ul };
        for (int round = 0; round < 40; round++)
        {
            int n = 1 + r.I(300);
            int start = r.I(n);
            int count = r.I(n - start + 1);
            for (int path = 0; path < 2; path++)
            {
                var b0 = (Body*)NativeMemory.Alloc((nuint)(n * sizeof(Body)));
                var b1 = (Body*)NativeMemory.Alloc((nuint)(n * sizeof(Body)));
                var m0 = (Motion*)NativeMemory.Alloc((nuint)(n * sizeof(Motion)));
                var m1 = (Motion*)NativeMemory.Alloc((nuint)(n * sizeof(Motion)));
                var c0 = (float*)NativeMemory.Alloc((nuint)(6 * n * sizeof(float)));
                var c1 = (float*)NativeMemory.Alloc((nuint)(6 * n * sizeof(float)));
                var seed = r;
                RandomBodies(seed, b0, m0, c0, n);
                RandomBodies(seed, b1, m1, c1, n);
                r.Next();
                float dt = r.R(0.001f, 0.05f);
                WorldKernels.ApplyForcesScalar(b0, m0, c0, c0 + n, c0 + 2 * n, c0 + 3 * n, c0 + 4 * n, c0 + 5 * n, start, count, dt);
                if (path == 0) WorldKernels.ApplyForcesVector(b1, m1, c1, c1 + n, c1 + 2 * n, c1 + 3 * n, c1 + 4 * n, c1 + 5 * n, start, count, dt);
                else WorldKernels.ApplyForces128(b1, m1, c1, c1 + n, c1 + 2 * n, c1 + 3 * n, c1 + 4 * n, c1 + 5 * n, start, count, dt);
                Assert.True(new ReadOnlySpan<byte>(m0, n * sizeof(Motion)).SequenceEqual(new ReadOnlySpan<byte>(m1, n * sizeof(Motion))));
                Assert.True(new ReadOnlySpan<byte>(c0, 6 * n * sizeof(float)).SequenceEqual(new ReadOnlySpan<byte>(c1, 6 * n * sizeof(float))));
                for (int i = start; i < start + count; i++)
                    for (int c = 0; c < 6; c++) Assert.Equal(0u, Bits(c1[c * n + i]));
                NativeMemory.Free(b0);
                NativeMemory.Free(b1);
                NativeMemory.Free(m0);
                NativeMemory.Free(m1);
                NativeMemory.Free(c0);
                NativeMemory.Free(c1);
            }
        }
    }
#endif

    [Fact]
    public void ForceKernelChangesOnlyEligibleBodiesWithForces()
    {
        var r = new Rng { S = 0xBEEFul };
        int n = 200;
        var b = (Body*)NativeMemory.Alloc((nuint)(n * sizeof(Body)));
        var m = (Motion*)NativeMemory.Alloc((nuint)(n * sizeof(Motion)));
        var m0 = (Motion*)NativeMemory.Alloc((nuint)(n * sizeof(Motion)));
        var c = (float*)NativeMemory.Alloc((nuint)(6 * n * sizeof(float)));
        var c0 = (float*)NativeMemory.Alloc((nuint)(6 * n * sizeof(float)));
        RandomBodies(r, b, m, c, n);
        Buffer.MemoryCopy(m, m0, n * sizeof(Motion), n * sizeof(Motion));
        Buffer.MemoryCopy(c, c0, 6 * n * sizeof(float), 6 * n * sizeof(float));
        WorldKernels.ApplyForces(b, m, c, c + n, c + 2 * n, c + 3 * n, c + 4 * n, c + 5 * n, 0, n, 1f / 60f);
        int changed = 0;
        for (int i = 0; i < n; i++)
        {
            bool any = false;
            for (int k = 0; k < 6; k++) any |= Bits(c0[k * n + i]) != 0;
            bool eligible = (b[i].Flags & (BodyFlags.Alive | BodyFlags.Dynamic | BodyFlags.Kinematic)) == (BodyFlags.Alive | BodyFlags.Dynamic) && (b[i].Mode & Modes.Frozen) == 0;
            bool same = new ReadOnlySpan<byte>(m + i, sizeof(Motion)).SequenceEqual(new ReadOnlySpan<byte>(m0 + i, sizeof(Motion)));
            if (!(any && eligible)) Assert.True(same);
            else if (!same) changed++;
            var ex = m0[i].Linear.x + c0[i] * m0[i].InvMass * (1f / 60f);
            if (any && eligible) Assert.Equal(Bits(ex), Bits(m[i].Linear.x));
        }
        Assert.True(changed > 20);
        NativeMemory.Free(b);
        NativeMemory.Free(m);
        NativeMemory.Free(m0);
        NativeMemory.Free(c);
        NativeMemory.Free(c0);
    }

    static void ReferenceApplySpans(Body* bodies, int n, ModeSpan* spans, int sn, long tick)
    {
        for (int i = 0; i < n; i++)
        {
            bodies[i].Filter = bodies[i].BaseFilter;
            bodies[i].Mode = bodies[i].BaseMode;
        }
        for (int i = 0; i < sn; i++)
        {
            ref var s = ref spans[i];
            if (tick < s.StartTick || tick >= s.EndTick || (uint)s.Body >= (uint)n) continue;
            ref var b = ref bodies[s.Body];
            if (s.ReplaceFilter != 0) b.Filter = s.Filter;
            b.Mode = (b.Mode | s.SetMode) & ~s.ClearMode;
        }
    }

    [Fact]
    public void ApplySpansSkipMatchesFullWalk()
    {
        var r = new Rng { S = 0xC0FFEEul };
        var w = World.Create();
        var copy = (Body*)NativeMemory.Alloc((nuint)(512 * sizeof(Body)));
        try
        {
            int s = w.Shapes.AddSphere(V3.Zero, 0.5f);
            for (int i = 0; i < 40; i++)
            {
                int id = w.AddDynamic(s, Pose.Identity, 1f, new Filter((uint)(1 + i), 0xFFFFFFFFu));
                w.BodyRef(id).BaseMode = (uint)r.I(4) << 4;
            }
            long tick = 0;
            for (int step = 0; step < 4000; step++)
            {
                int op = r.I(20);
                if (op == 0)
                {
                    long a = tick + r.I(60) - 20;
                    w.AddSpan(new ModeSpan { Body = r.I(46), StartTick = a, EndTick = a + r.I(50), Filter = new Filter((uint)r.Next(), (uint)r.Next()), SetMode = (uint)r.I(16), ClearMode = (uint)r.I(16) << 2, ReplaceFilter = (byte)r.I(2) });
                }
                else if (op == 1) w.PruneSpans(tick - r.I(30));
                else if (op == 2) tick -= r.I(40);
                else if (op == 3) w.AddDynamic(s, Pose.Identity, 1f, Filter.Default);
                else if (op == 4 && w.Bodies.Length > 2) w.Remove(r.I(w.Bodies.Length));
                else tick += r.I(3);
                w.ApplySpans(tick);
                int n = w.Bodies.Length;
                Buffer.MemoryCopy(w.Bodies.Ptr, copy, n * sizeof(Body), n * sizeof(Body));
                ReferenceApplySpans(copy, n, w.Spans.Ptr, w.Spans.Length, tick);
                for (int i = 0; i < n; i++)
                {
                    Assert.Equal(copy[i].Filter, w.Bodies[i].Filter);
                    Assert.Equal(copy[i].Mode, w.Bodies[i].Mode);
                }
            }
        }
        finally
        {
            NativeMemory.Free(copy);
            w.Dispose();
        }
    }

    static World Pile(int count, ulong seed)
    {
        var r = new Rng { S = seed };
        var w = World.Create(count + 8);
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(30f, 0.5f, 30f), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.3f, 0.5f), Q.Identity);
        int ball = w.Shapes.AddSphere(V3.Zero, 0.4f);
        int cap = w.Shapes.AddCapsule(new V3(0f, -0.3f, 0f), new V3(0f, 0.3f, 0f), 0.25f);
        for (int i = 0; i < count; i++)
        {
            int shape = i % 3 == 0 ? box : i % 3 == 1 ? ball : cap;
            var pos = new V3(r.R(-3f, 3f), 0.5f + i * 0.35f, r.R(-3f, 3f));
            int id = w.AddDynamic(shape, new Pose(r.Rot(), pos), r.R(0.5f, 3f), Filter.Default);
            if (i % 5 == 0) w.BodyRef(id).Flags |= BodyFlags.ReportContacts;
            if (i > 0 && i % 7 == 0) w.AddJoint(Joint.Ball(id - 1, new V3(0.3f, 0f, 0f), id, new V3(-0.3f, 0f, 0f)));
            if (i % 11 == 0) w.AddJoint(Joint.Distance(id, V3.Zero, Joint.World, pos + new V3(0f, 2f, 0f), 0f, 3f));
            if (i % 13 == 0) w.AddSpan(new ModeSpan { Body = id, StartTick = 40 + i, EndTick = 90 + i, SetMode = Modes.NoGravity });
        }
        return w;
    }

    static void Inputs(ref World w, long tick)
    {
        var r = new Rng { S = 0x9E3779B97F4A7C15ul ^ (ulong)(tick * 7919 + 1) };
        int n = w.Bodies.Length;
        for (int k = 0; k < 3; k++)
        {
            int body = 1 + r.I(n - 1);
            w.AddPush(new Push { Body = body, Impulse = new V3(r.R(-2f, 2f), r.R(0f, 3f), r.R(-2f, 2f)), AngularImpulse = new V3(r.R(-0.2f, 0.2f), 0f, 0f) });
        }
        int f = 1 + r.I(n - 1);
        w.ForceX[f] = r.R(-20f, 20f);
        w.ForceY[f] = r.R(0f, 40f);
        w.TorqueZ[f] = r.R(-3f, 3f);
        if (tick % 17 == 0)
        {
            int m = 1 + r.I(n - 1);
            if (w.Bodies[m].IsAlive)
            {
                w.MotionRef(m).InvMass = 1f / r.R(0.5f, 4f);
                w.SetMassDirty(m);
            }
        }
        if (tick == 150) w.Remove(n / 2);
        if (tick == 200) w.AddDynamic(w.Bodies[1].Shape, new Pose(Q.Identity, new V3(0f, 8f, 0f)), 1f, Filter.Default);
        if (tick == 220) w.AddDynamic(w.Bodies[2].Shape, new Pose(Q.Identity, new V3(1f, 9f, 0f)), 1f, Filter.Default);
    }

    [Fact]
    public void RewindAndResimulateGivesSameDigestsEveryTick()
    {
        const int ticks = 300;
        var w = Pile(100, 0xDEADBEEFul);
        var snaps = new IntPtr[ticks];
        var digests = new ulong[ticks + 1];
        try
        {
            for (int t = 0; t < ticks; t++)
            {
                Inputs(ref w, w.Tick);
                int size = w.SnapshotSize;
                snaps[t] = (IntPtr)NativeMemory.Alloc((nuint)size);
                w.Capture((byte*)snaps[t]);
                digests[t] = w.Digest();
                Assert.Equal(digests[t], PyHash.Of((byte*)snaps[t], size));
                w.Step();
            }
            digests[ticks] = w.Digest();
            Assert.True(w.Events.Length > 0 || w.Touching.Length > 0);
            var r = new Rng { S = 0xABCDEFul };
            var other = Pile(3, 0x1ul);
            try
            {
                for (int round = 0; round < 8; round++)
                {
                    int from = round == 0 ? 0 : r.I(ticks);
                    ref var target = ref (round % 2 == 0 ? ref w : ref other);
                    target.Restore((byte*)snaps[from]);
                    Assert.Equal(digests[from], target.Digest());
                    for (int t = from; t < ticks; t++)
                    {
                        if (t > from) Inputs(ref target, target.Tick);
                        Assert.Equal(digests[t], target.Digest());
                        target.Step();
                    }
                    Assert.Equal(digests[ticks], target.Digest());
                }
            }
            finally
            {
                other.Dispose();
            }
        }
        finally
        {
            for (int t = 0; t < ticks; t++)
                if (snaps[t] != IntPtr.Zero) NativeMemory.Free((void*)snaps[t]);
            w.Dispose();
        }
    }

    [Fact]
    public void SnapshotAndRaysAllocateNothing()
    {
        var w = Pile(100, 0x77ul);
        for (int i = 0; i < 30; i++) w.Step();
        int size = w.SnapshotSize;
        var buf = (byte*)NativeMemory.Alloc((nuint)size);
        var inputs = stackalloc RayCastInput[16];
        var hits = stackalloc RayCastHit[16];
        try
        {
            for (int i = 0; i < 16; i++) inputs[i] = new RayCastInput { Origin = new V3(i * 0.3f - 2f, 20f, 0f), Direction = V3.Down, MaxDistance = 40f, Filter = Filter.Default, IgnoreBody = -1 };
            w.Capture(buf);
            w.Restore(buf);
            w.Digest();
            w.CastRays(inputs, hits, 0, 16);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 10; i++)
            {
                w.Capture(buf);
                w.Restore(buf);
                w.Digest();
                w.CastRays(inputs, hits, 0, 16);
                w.RefreshMasses();
                w.ApplySpans(w.Tick);
            }
            Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
            Assert.Equal(size, w.SnapshotSize);
        }
        finally
        {
            NativeMemory.Free(buf);
            w.Dispose();
        }
    }

    [Fact]
    public void CastRaysMatchesClosestSolidHitAndIsThreadSafe()
    {
        var w = Pile(100, 0x55ul);
        const int count = 512;
        var inputs = (RayCastInput*)NativeMemory.Alloc((nuint)(count * sizeof(RayCastInput)));
        var hits = (RayCastHit*)NativeMemory.Alloc((nuint)(count * sizeof(RayCastHit)));
        var par = (RayCastHit*)NativeMemory.Alloc((nuint)(count * sizeof(RayCastHit)));
        try
        {
            ushort trigger = w.AddMaterial(new Material { Response = CollisionResponse.RaiseTriggerEvents });
            ushort none = w.AddMaterial(new Material { Response = CollisionResponse.None });
            for (int i = 0; i < 60; i++) w.Step();
            for (int i = 1; i < w.Bodies.Length; i += 4) w.BodyRef(i).Material = trigger;
            for (int i = 2; i < w.Bodies.Length; i += 9) w.BodyRef(i).Material = none;
            var r = new Rng { S = 0x31337ul };
            for (int i = 0; i < count; i++)
            {
                var o = new V3(r.R(-5f, 5f), r.R(5f, 15f), r.R(-5f, 5f));
                var d = M.Normalize(new V3(r.R(-0.5f, 0.5f), -1f, r.R(-0.5f, 0.5f)));
                inputs[i] = new RayCastInput { Origin = o, Direction = d, MaxDistance = r.R(5f, 30f), Filter = Filter.Default, IgnoreBody = r.I(4) == 0 ? 1 + r.I(100) : -1 };
            }
            w.CastRays(inputs, hits, 0, count);
            Parallel.For(0, 4, k => w.CastRays(inputs, par, k * (count / 4), count / 4));
            for (int i = 0; i < count; i++)
            {
                Assert.Equal(hits[i].Body, par[i].Body);
                Assert.Equal(Bits(hits[i].Distance), Bits(par[i].Distance));
                Assert.Equal(hits[i].Point, par[i].Point);
                Assert.Equal(hits[i].Normal, par[i].Normal);
                Assert.Equal(hits[i].PointVelocity, par[i].PointVelocity);
                Assert.Equal(hits[i].Material, par[i].Material);
                Assert.Equal(hits[i].SubKey, par[i].SubKey);
            }
            int hitCount = 0, dynHits = 0;
            for (int i = 0; i < count; i++)
            {
                ref var input = ref inputs[i];
                var all = new AllCollector<RayHit>(1f, new Buf<RayHit>(64));
                w.CastRay(new RayInput(input.Origin, input.Origin + input.Direction * input.MaxDistance, input.Filter, input.IgnoreBody), ref all);
                int best = -1;
                float bf = 2f;
                for (int k = 0; k < all.Count; k++)
                {
                    var h = all.Hits[k];
                    var resp = w.Materials[w.Bodies[h.Body].Material].Response;
                    if (resp != CollisionResponse.Collide && resp != CollisionResponse.CollideRaiseEvents) continue;
                    if (h.Fraction < bf || (h.Fraction == bf && h.Body < best))
                    {
                        bf = h.Fraction;
                        best = h.Body;
                    }
                }
                all.Hits.Dispose();
                Assert.Equal(best, hits[i].Body);
                if (best < 0) continue;
                hitCount++;
                Assert.InRange(hits[i].Distance - bf * input.MaxDistance, -1e-4f, 1e-4f);
                var p = input.Origin + input.Direction * input.MaxDistance * bf;
                Assert.InRange(M.Distance(p, hits[i].Point), 0f, 1e-4f);
                Assert.InRange(M.Length(hits[i].Normal) - 1f, -1e-4f, 1e-4f);
                Assert.Equal(w.Bodies[best].Material, hits[i].Material);
                ref var b = ref w.Bodies.Ptr[best];
                if (b.IsDynamic)
                {
                    dynHits++;
                    ref var m = ref w.Motions.Ptr[best];
                    var wv = (b.Pose.rot * m.CenterOfMass.rot) * m.Angular;
                    var v = m.Linear + M.Cross(wv, hits[i].Point - b.Pose.Apply(m.CenterOfMass.pos));
                    Assert.Equal(v, hits[i].PointVelocity);
                }
                else Assert.Equal(V3.Zero, hits[i].PointVelocity);
            }
            Assert.True(hitCount > count / 2);
            Assert.True(dynHits > 10);
        }
        finally
        {
            NativeMemory.Free(inputs);
            NativeMemory.Free(hits);
            NativeMemory.Free(par);
            w.Dispose();
        }
    }

    [Fact]
    public void FaceHitsReturnExactFaceNormals()
    {
        var store = ShapeStore.Create();
        try
        {
            int sphere = store.AddSphere(V3.Zero, 0.3f);
            int cap = store.AddCapsule(new V3(0f, -0.3f, 0f), new V3(0f, 0.3f, 0f), 0.2f);
            int qbox = store.AddBox(V3.Zero, new V3(0.2f, 0.3f, 0.25f), Q.Identity);
            int cyl = store.AddCylinder(V3.Zero, Q.Identity, 0.3f, 0.3f);
            int box = store.AddBox(V3.Zero, new V3(1f, 0.5f, 2f), Q.Identity);
            int bevel = store.AddBox(V3.Zero, new V3(1f, 0.5f, 2f), Q.Identity, 0.05f);
            Span<V3> pts = stackalloc V3[8];
            for (int i = 0; i < 8; i++) pts[i] = new V3((i & 1) != 0 ? 1f : -1f, (i & 2) != 0 ? 0.5f : -0.5f, (i & 4) != 0 ? 2f : -2f);
            int hull = store.AddConvexHull(pts);
            var children = new ChildShape[] { new ChildShape { Shape = box, Local = Pose.Identity } };
            int compound = store.AddCompound(children);
            var r = new Rng { S = 0xFACEul };
            int checkedHits = 0;
            foreach (int target in new[] { box, hull, bevel, compound })
            {
                foreach (int q in new[] { sphere, cap, qbox, cyl })
                {
                    for (int k = 0; k < 400; k++)
                    {
                        var pose = new Pose(r.Rot(), new V3(r.R(-50f, 50f), r.R(-5f, 5f), r.R(-50f, 50f)));
                        var lp = new V3(r.R(-0.8f, 0.8f), r.R(1.3f, 2.5f), r.R(-1.8f, 1.8f));
                        var start = new Pose(r.Rot(), pose.Apply(lp));
                        var face = pose.Rotate(V3.Up);
                        if (Narrow.CastShape(store, q, start, pose.Rotate(new V3(0f, -5f, 0f)), target, pose, 1f, out _, out var pc, out var n, out _) && Interior(pose, pc))
                        {
                            Assert.InRange(M.Length(n - face), 0f, 1e-6f);
                            checkedHits++;
                        }
                        if (Narrow.DistanceShape(store, q, start, target, pose, 10f, out _, out var pd, out var n2, out _) && Interior(pose, pd))
                        {
                            Assert.InRange(M.Length(n2 - face), 0f, 1e-6f);
                            checkedHits++;
                        }
                    }
                }
            }
            Assert.True(checkedHits > 8000);
        }
        finally
        {
            store.Dispose();
        }
    }

    static bool Interior(Pose pose, V3 p)
    {
        var l = pose.InverseApply(p);
        return MathF.Abs(l.x) < 0.94f && MathF.Abs(l.z) < 1.94f && MathF.Abs(l.y - 0.5f) < 2e-3f;
    }
}
