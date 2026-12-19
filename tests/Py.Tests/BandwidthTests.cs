using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class BandwidthTests
{
    static ulong Next(ref ulong s)
    {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return s;
    }

    static float Unit(ref ulong s) => (Next(ref s) >> 40) * (1f / 16777216f);

    static float Range(ref ulong s, float r) => (Unit(ref s) * 2f - 1f) * r;

    static Q RandomRotation(ref ulong s)
    {
        Q q = new Q(Range(ref s, 1f), Range(ref s, 1f), Range(ref s, 1f), Range(ref s, 1f));
        return M.Normalize(q);
    }

    static QBody RandomBody(ref ulong s, in BodyQuant q, long tick)
    {
        var pose = new Pose(RandomRotation(ref s), new V3(Range(ref s, 500f), Range(ref s, 50f), Range(ref s, 500f)));
        return BodyStates.Quantise(in pose, new V3(Range(ref s, 40f), Range(ref s, 5f), Range(ref s, 40f)), new V3(Range(ref s, 6f), Range(ref s, 6f), Range(ref s, 6f)), in q, tick);
    }

    static bool SameInts(in QBody a, in QBody b) => BodyStates.Same(in a, in b);

    static void AssertBits(in QBody a, in QBody b)
    {
        Assert.True(SameInts(in a, in b));
        Assert.Equal(a.Tick, b.Tick);
    }

    static float AngleBetween(Q a, Q b)
    {
        double dx = (double)a.x - b.x, dy = (double)a.y - b.y, dz = (double)a.z - b.z, dw = (double)a.w - b.w;
        double sx = (double)a.x + b.x, sy = (double)a.y + b.y, sz = (double)a.z + b.z, sw = (double)a.w + b.w;
        double d = Math.Min(Math.Sqrt(dx * dx + dy * dy + dz * dz + dw * dw), Math.Sqrt(sx * sx + sy * sy + sz * sz + sw * sw));
        return (float)(4.0 * Math.Asin(Math.Min(1.0, d * 0.5)));
    }

    [Fact]
    public void QuantiseAndDequantiseStayWithinHalfAStepAndAreIdempotent()
    {
        var q = BodyQuant.Default(1f / 60f);
        float posStep = BodyStates.Pow2(-q.PositionShift);
        float linStep = BodyStates.Pow2(-q.LinearShift);
        float angStep = BodyStates.Pow2(-q.AngularShift);
        float rotStep = 1f / (((1 << (q.RotationBits - 1)) - 1) * 1.41421356f);
        ulong s = 0x5EEDul;
        float worstAngle = 0f;
        for (int i = 0; i < 20000; i++)
        {
            var pose = new Pose(RandomRotation(ref s), new V3(Range(ref s, 3000f), Range(ref s, 100f), Range(ref s, 3000f)));
            var lin = new V3(Range(ref s, 200f), Range(ref s, 20f), Range(ref s, 200f));
            var ang = new V3(Range(ref s, 30f), Range(ref s, 30f), Range(ref s, 30f));
            QBody b = BodyStates.Quantise(in pose, lin, ang, in q, 7);
            BodyStates.Dequantise(in b, in q, out Pose p2, out V3 l2, out V3 a2);
            Assert.True(MathF.Abs(p2.pos.x - pose.pos.x) <= posStep * 0.5f + 3000f * 1.2e-7f);
            Assert.True(MathF.Abs(p2.pos.z - pose.pos.z) <= posStep * 0.5f + 3000f * 1.2e-7f);
            Assert.True(MathF.Abs(l2.x - lin.x) <= linStep * 0.5f + 1e-5f);
            Assert.True(MathF.Abs(a2.y - ang.y) <= angStep * 0.5f + 1e-5f);
            float norm = M.Dot(p2.rot, p2.rot);
            Assert.True(MathF.Abs(norm - 1f) < 2e-6f, norm.ToString("R"));
            float angle = AngleBetween(pose.rot, p2.rot);
            if (angle > worstAngle) worstAngle = angle;
            QBody again = BodyStates.Quantise(in p2, l2, a2, in q, 7);
            AssertBits(in b, in again);
            var flipped = new Pose(new Q(-pose.rot.x, -pose.rot.y, -pose.rot.z, -pose.rot.w), pose.pos);
            AssertBits(in b, BodyStates.Quantise(in flipped, lin, ang, in q, 7));
        }

        Assert.True(worstAngle < 6f * rotStep, $"{worstAngle} vs step {rotStep}");
    }

    [Fact]
    public void NearTieRotationsAndEdgeValuesStillRoundTrip()
    {
        var q = BodyQuant.Default(1f / 60f);
        ulong s = 0x71Eul;
        for (int i = 0; i < 20000; i++)
        {
            float e = Range(ref s, 1e-4f);
            float a = 0.70710678f + e;
            Q r = M.Normalize(new Q(a, (i & 1) == 0 ? 0.70710678f : -0.70710678f, Range(ref s, 1e-4f), Range(ref s, 1e-4f)));
            if ((i & 2) != 0) r = M.Normalize(new Q(0.5f + e, 0.5f, -0.5f, 0.5f - e));
            int largest = BodyStates.QuantiseRotation(r, q.RotationBits, out int ra, out int rb, out int rc);
            Q d = BodyStates.DequantiseRotation(largest, ra, rb, rc, q.RotationBits);
            int l2 = BodyStates.QuantiseRotation(d, q.RotationBits, out int a2, out int b2, out int c2);
            Assert.Equal(largest, l2);
            Assert.Equal(ra, a2);
            Assert.Equal(rb, b2);
            Assert.Equal(rc, c2);
            Assert.True(AngleBetween(r, d) < 1e-3f);
        }

        var pose = new Pose(new Q(0f, 0f, 0f, 0f), new V3(float.NaN, 1e9f, -1e9f));
        QBody b = BodyStates.Quantise(in pose, new V3(float.PositiveInfinity, float.NegativeInfinity, float.NaN), default, in q, 1);
        int pl = (1 << (q.PositionBits - 1)) - 1;
        Assert.Equal(0, b.Px);
        Assert.Equal(pl, b.Py);
        Assert.Equal(-pl, b.Pz);
        Assert.Equal(3, b.Largest);
        BodyStates.Dequantise(in b, in q, out Pose back, out _, out _);
        Assert.Equal(1f, back.rot.w);
    }

    [Fact]
    public void RoundingIsHalfUpWithIntegerArithmetic()
    {
        Assert.Equal(1, BodyStates.Round(0.5f, 100));
        Assert.Equal(0, BodyStates.Round(-0.5f, 100));
        Assert.Equal(-1, BodyStates.Round(-0.50001f, 100));
        Assert.Equal(1, BodyStates.Round(1.4999999f, 100));
        Assert.Equal(2, BodyStates.Round(1.5f, 100));
        Assert.Equal(3, BodyStates.Round(2.5f, 100));
        Assert.Equal(-2, BodyStates.Round(-2.5f, 100));
        Assert.Equal(100, BodyStates.Round(1e30f, 100));
        Assert.Equal(-100, BodyStates.Round(-1e30f, 100));
        Assert.Equal(0, BodyStates.Round(float.NaN, 100));
        Assert.Equal(0, BodyStates.Round(-0f, 100));
    }

    [Fact]
    public void BitWriterAndReaderRoundTripRandomFields()
    {
        const int Cap = 4096;
        byte* buf = (byte*)NativeMemory.Alloc(Cap);
        uint* values = (uint*)NativeMemory.Alloc(4 * 2000);
        int* kinds = (int*)NativeMemory.Alloc(4 * 2000);
        int* widths = (int*)NativeMemory.Alloc(4 * 2000);
        try
        {
            ulong s = 0xB175ul;
            for (int round = 0; round < 300; round++)
            {
                var w = BitWriter.Create(buf, Cap);
                int count = 0;
                while (count < 2000)
                {
                    int kind = (int)(Next(ref s) % 4);
                    int width = (int)(Next(ref s) % 33);
                    uint v = (uint)Next(ref s);
                    if ((Next(ref s) & 3) == 0) v &= 0xFF;
                    if (kind == 0 && width < 32) v &= (1u << width) - 1u;
                    if (kind == 1) v &= 1u;
                    BitMark mark = w.Mark();
                    bool ok = kind switch
                    {
                        0 => w.Write(v, width),
                        1 => w.WriteBit(v != 0),
                        2 => w.WriteGamma(v),
                        _ => w.WriteSigned((int)v),
                    };
                    if (!ok)
                    {
                        Assert.True(w.Overflow);
                        Assert.Equal(-1, w.Flush());
                        w.Rewind(in mark);
                        break;
                    }

                    values[count] = v;
                    kinds[count] = kind;
                    widths[count] = width;
                    count++;
                }

                int bytes = w.Flush();
                Assert.True(bytes > 0 && bytes <= Cap);
                var r = BitReader.Create(buf, bytes);
                for (int i = 0; i < count; i++)
                {
                    switch (kinds[i])
                    {
                        case 0:
                            Assert.True(r.Read(widths[i], out uint a));
                            Assert.Equal(values[i], a);
                            break;
                        case 1:
                            Assert.True(r.ReadBit(out bool bit));
                            Assert.Equal(values[i] != 0, bit);
                            break;
                        case 2:
                            Assert.True(r.ReadGamma(out uint g));
                            Assert.Equal(values[i], g);
                            break;
                        default:
                            Assert.True(r.ReadSigned(out int z));
                            Assert.Equal((int)values[i], z);
                            break;
                    }
                }

                Assert.True(r.BitsLeft < 8);
            }
        }
        finally
        {
            NativeMemory.Free(buf);
            NativeMemory.Free(values);
            NativeMemory.Free(kinds);
            NativeMemory.Free(widths);
        }
    }

    [Fact]
    public void Log2MatchesTheScalarPathAndGammaLengthsAreExact()
    {
        ulong s = 0x106ul;
        for (int i = 0; i < 200000; i++)
        {
            ulong v = Next(ref s) >> (int)(Next(ref s) % 64);
            Assert.Equal(BitMath.Log2Scalar(v), BitMath.Log2(v));
        }

        for (int b = 0; b < 64; b++)
        {
            Assert.Equal(b, BitMath.Log2(1ul << b));
            Assert.Equal(b, BitMath.Log2Scalar(1ul << b));
        }

        byte* buf = stackalloc byte[16];
        for (uint v = 0; v < 70000; v += 7)
        {
            var w = BitWriter.Create(buf, 16);
            Assert.True(w.WriteGamma(v));
            Assert.Equal(BitMath.GammaBits(v), (int)w.BitCount);
        }
    }

    [Fact]
    public void OverflowAndShortReadsReturnFalseWithoutThrowing()
    {
        byte* buf = stackalloc byte[4];
        var w = BitWriter.Create(buf, 2);
        Assert.True(w.Write(0x3FFu, 10));
        Assert.False(w.Write(0x7Fu, 7));
        Assert.True(w.Overflow);
        Assert.False(w.WriteBit(true));
        Assert.Equal(-1, w.Flush());
        var w2 = BitWriter.Create(buf, 2);
        Assert.False(w2.Write(1u, 33));
        var w3 = BitWriter.Create(buf, 1);
        Assert.False(w3.WriteGamma(uint.MaxValue));
        var w4 = BitWriter.Create(null, 8);
        Assert.False(w4.WriteBit(true));
        buf[0] = 0;
        buf[1] = 0;
        var r = BitReader.Create(buf, 2);
        Assert.False(r.ReadGamma(out _));
        Assert.True(r.Failed);
        Assert.False(r.Read(1, out _));
        var r2 = BitReader.Create(buf, 1);
        Assert.False(r2.Read(9, out _));
        var r3 = BitReader.Create(buf, 2);
        Assert.False(r3.Read(40, out _));
        byte* big = stackalloc byte[24];
        var wg = BitWriter.Create(big, 24);
        Assert.True(wg.WriteGamma(uint.MaxValue));
        Assert.Equal(65L, wg.BitCount);
        Assert.True(wg.WriteSigned(int.MinValue));
        Assert.True(wg.Flush() > 0);
        var rg = BitReader.Create(big, 24);
        Assert.True(rg.ReadGamma(out uint g));
        Assert.Equal(uint.MaxValue, g);
        Assert.True(rg.ReadSigned(out int m));
        Assert.Equal(int.MinValue, m);
    }

    [Fact]
    public void PrioritySelectionIsDeterministicAndHonoursRadiusAndSelf()
    {
        var q = BodyQuant.Default(1f / 60f);
        const int N = 300;
        var bodies = new QBody[N];
        for (int i = 0; i < N; i++)
        {
            var pose = new Pose(Q.Identity, new V3((i % 30) * 4f, 0f, (i / 30) * 4f));
            V3 v = (i % 7) == 0 ? new V3(10f, 0f, 0f) : default;
            bodies[i] = BodyStates.Quantise(in pose, v, default, in q, 1);
        }

        bodies[17].Valid = 0;
        var view = StateView.Around(new V3(20f, 0f, 20f), 25f, 600);
        view.Self = 200;
        var accA = new float[N];
        var accB = new float[N];
        var keysA = new ulong[N];
        var keysB = new ulong[N];
        for (int tick = 0; tick < 5; tick++)
        {
            int a = StatePacket.Prioritise(bodies, in q, in view, accA, keysA);
            int b = StatePacket.Prioritise(bodies, in q, in view, accB, keysB);
            Assert.Equal(a, b);
            for (int k = 0; k < a; k++) Assert.Equal(keysA[k], keysB[k]);
            Assert.Equal(200, (int)(uint)keysA[0]);
            float prev = float.MaxValue;
            int prevId = -1;
            for (int k = 1; k < a; k++)
            {
                int id = (int)(uint)keysA[k];
                Assert.NotEqual(17, id);
                float acc = accA[id];
                Assert.True(acc < prev || (acc == prev && id > prevId));
                prev = acc;
                prevId = id;
                BodyStates.Dequantise(in bodies[id], in q, out Pose p, out _, out _);
                Assert.True(M.DistanceSq(p.pos, new V3(bodies[200].Px, bodies[200].Py, bodies[200].Pz) * BodyStates.Pow2(-q.PositionShift)) <= 25f * 25f);
            }

            for (int i = 0; i < N; i++)
            {
                BodyStates.Dequantise(in bodies[i], in q, out Pose p, out _, out _);
                bool inside = M.DistanceSq(p.pos, new V3(bodies[200].Px, bodies[200].Py, bodies[200].Pz) * BodyStates.Pow2(-q.PositionShift)) <= 625f;
                if (!inside && i != 200) Assert.Equal(0f, accA[i]);
            }

            for (int k = 0; k < a; k += 3) accA[(int)(uint)keysA[k]] = accB[(int)(uint)keysB[k]] = 0f;
        }

    }

    static void Mutate(QBody[] cur, ref ulong s, long tick, in BodyQuant q, int moving)
    {
        for (int i = 0; i < cur.Length; i++)
        {
            ref QBody b = ref cur[i];
            b.Tick = tick;
            if (i % moving != 0) continue;
            b.Px += b.Lx / 15 + (int)(Next(ref s) % 5) - 2;
            b.Pz += b.Lz / 15;
            b.Lx += (int)(Next(ref s) % 9) - 4;
            if ((Next(ref s) & 7) == 0)
            {
                b.Ra += (int)(Next(ref s) % 5) - 2;
                if (b.Ra > 100 || b.Ra < -100) b.Ra = 0;
            }

            if ((Next(ref s) & 15) == 0) b.Ay += 1;
        }
    }

    [Fact]
    public void DecodedClientTablesEqualTheServerViewBitForBitUnderLossAndBudget()
    {
        var q = BodyQuant.Default(1f / 60f);
        const int N = 200;
        const int H = 32;
        var cur = new QBody[N];
        ulong s = 0x7AB1Eul;
        for (int i = 0; i < N; i++) cur[i] = RandomBody(ref s, in q, 0);
        using var sender = StateSender.Create(N, H);
        using var receiver = StateReceiver.Create(N, H);
        int cap = StatePacket.MaxPacketBytes(N, in q);
        byte* packet = (byte*)NativeMemory.Alloc((nuint)cap);
        try
        {
            int[] budgets = { 0, 400, 120, 1200 };
            int received = 0;
            int partial = 0;
            for (long tick = 1; tick < 400; tick++)
            {
                Mutate(cur, ref s, tick, in q, 3);
                var view = StateView.All(budgets[(int)(tick / 100) % 4]);
                int n = sender.Write(cur, tick, in q, in view, packet, cap);
                Assert.True(n > 0);
                if (view.Budget > 0) Assert.True(n <= view.Budget, $"{n} > {view.Budget}");
                if ((Next(ref s) % 4) == 0) continue;
                int records = receiver.Receive(packet, n, in q, 0, out long got);
                Assert.True(records >= 0);
                Assert.Equal(tick, got);
                if (records < N) partial++;
                received++;
                ReadOnlySpan<QBody> client = receiver.Table(tick);
                ReadOnlySpan<QBody> server = sender.View(tick);
                Assert.Equal(N, client.Length);
                for (int i = 0; i < N; i++) AssertBits(in server[i], in client[i]);
                for (int i = 0; i < N; i++)
                {
                    if (client[i].Tick == tick) Assert.True(SameInts(in client[i], in cur[i]));
                }

                if ((Next(ref s) % 3) != 0) sender.Ack(tick);
            }

            Assert.True(received > 250);
            Assert.True(partial > 50);
        }
        finally
        {
            NativeMemory.Free(packet);
        }
    }

    [Fact]
    public void UnchangedBodiesCostOneBitAndAFullyIdleWorldIsTiny()
    {
        var q = BodyQuant.Default(1f / 60f);
        q.Extrapolation = 0f;
        const int N = 64;
        var cur = new QBody[N];
        ulong s = 0x1D1Eul;
        for (int i = 0; i < N; i++) cur[i] = RandomBody(ref s, in q, 0);
        using var sender = StateSender.Create(N, 16);
        int cap = StatePacket.MaxPacketBytes(N, in q);
        byte* packet = (byte*)NativeMemory.Alloc((nuint)cap);
        try
        {
            var view = StateView.All(0);
            int first = sender.Write(cur, 1, in q, in view, packet, cap);
            sender.Ack(1);
            for (int i = 0; i < N; i++) cur[i].Tick = 2;
            int idle = sender.Write(cur, 2, in q, in view, packet, cap);
            int idBits = BitMath.BitsFor(N);
            Assert.True(idle <= StatePacket.MaxHeaderBytes + (N * (1 + idBits + 1) + 8) / 8, idle.ToString());
            Assert.True(first > 10 * idle, $"{first} vs {idle}");
            sender.Ack(2);
            cur[5].Px += 3;
            cur[5].Tick = 3;
            int one = sender.Write(cur, 3, in q, in view, packet, cap);
            Assert.True(one - idle <= 3, $"{one} vs {idle}");
        }
        finally
        {
            NativeMemory.Free(packet);
        }
    }

    [Fact]
    public void MalformedPacketsAreRejectedAndNeverThrow()
    {
        var q = BodyQuant.Default(1f / 60f);
        const int N = 40;
        var cur = new QBody[N];
        ulong s = 0xBADul;
        for (int i = 0; i < N; i++) cur[i] = RandomBody(ref s, in q, 0);
        using var sender = StateSender.Create(N, 16);
        int cap = StatePacket.MaxPacketBytes(N, in q);
        byte* packet = (byte*)NativeMemory.Alloc((nuint)cap);
        byte* copy = (byte*)NativeMemory.Alloc((nuint)cap);
        var table = new QBody[N];
        try
        {
            int n = sender.Write(cur, 5, in q, StateView.All(0), packet, cap);
            Assert.Equal(N, StatePacket.Decode(packet, n, 0, default, in q, table));
            Assert.Equal(-1, StatePacket.Decode(packet, n - 3, 0, default, in q, table));
            Assert.Equal(-1, StatePacket.Decode(packet, 0, 0, default, in q, table));
            Assert.Equal(-1, StatePacket.Decode(null, n, 0, default, in q, table));
            for (int trial = 0; trial < 3000; trial++)
            {
                Buffer.MemoryCopy(packet, copy, cap, n);
                int flips = 1 + (int)(Next(ref s) % 4);
                for (int f = 0; f < flips; f++) copy[Next(ref s) % (ulong)n] ^= (byte)(1 << (int)(Next(ref s) % 8));
                int len = (Next(ref s) & 1) == 0 ? n : (int)(Next(ref s) % (ulong)(n + 1));
                int r = StatePacket.Decode(copy, len, 0, default, in q, table);
                Assert.True(r >= -1 && r <= N * 4);
            }

            sender.Ack(5);
            n = sender.Write(cur, 6, in q, StateView.All(0), packet, cap);
            Assert.Equal(-1, StatePacket.Decode(packet, n, 0, default, in q, table));
            using var receiver = StateReceiver.Create(N, 16);
            Assert.Equal(-1, receiver.Receive(packet, n, in q, 0, out _));
            Assert.Equal(1, receiver.Rejected);
        }
        finally
        {
            NativeMemory.Free(packet);
            NativeMemory.Free(copy);
        }
    }

    [Fact]
    public void TicksUnwrapAcrossThe32BitBoundary()
    {
        Assert.Equal(5L, StatePacket.Unwrap(5u, 0));
        Assert.Equal(0x100000005L, StatePacket.Unwrap(5u, 0xFFFFFFF0L));
        Assert.Equal(0xFFFFFFF0L, StatePacket.Unwrap(0xFFFFFFF0u, 0x100000005L));
        Assert.Equal(0x300000010L, StatePacket.Unwrap(0x10u, 0x300000000L));
        Assert.Equal(7L, StatePacket.Unwrap(7u, long.MinValue));
    }

    static World BoxWorld(int count, out int[] ids)
    {
        World w = World.Create(count + 8);
        int ground = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(500f, 0.5f, 500f), Q.Identity);
        w.AddStatic(ground, Pose.Identity, new Filter(1u, 0xffffffffu));
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f, 0.5f, 0.5f), Q.Identity);
        ids = new int[count];
        for (int i = 0; i < count; i++)
        {
            var pose = new Pose(M.AxisAngle(new V3(0f, 1f, 0f), i * 0.37f), new V3((i % 8) * 3f, 0.6f + (i / 8) * 1.3f, (i / 64) * 3f));
            ids[i] = w.AddDynamic(box, pose, 1f, new Filter(2u, 0xffffffffu));
            w.MotionRef(ids[i]).Linear = new V3((i % 5) - 2f, 0f, (i % 3) - 1f);
            w.MotionRef(ids[i]).Angular = new V3(0f, (i % 4) * 0.5f, 0f);
        }

        w.UpdateBroadphase();
        return w;
    }

    [Fact]
    public void QuantisingTheAuthorityLetsAClientPredictTheServerBitForBit()
    {
        var q = BodyQuant.Default(1f / 60f);
        const int N = 48;
        World server = BoxWorld(N, out int[] ids);
        World client = BoxWorld(N, out _);
        using var sender = StateSender.Create(N, 32);
        using var receiver = StateReceiver.Create(N, 32);
        var authority = new QBody[N];
        int cap = StatePacket.MaxPacketBytes(N, in q);
        byte* packet = (byte*)NativeMemory.Alloc((nuint)cap);
        byte* snap = (byte*)NativeMemory.Alloc((nuint)server.SnapshotSize + 64);
        try
        {
            BodyStates.QuantiseWorldBodies(ref server, ids, in q, authority);
            Assert.Equal(0, BodyStates.QuantiseWorldBodies(ref server, ids, in q, authority));
            server.Capture(snap);
            client.Restore(snap);
            receiver.Put(server.Tick, authority);
            sender.Put(server.Tick, authority);
            sender.Ack(server.Tick);
            int compared = 0;
            long bytes = 0;
            for (int t = 0; t < 240; t++)
            {
                server.Step();
                BodyStates.QuantiseWorldBodies(ref server, ids, in q, authority);
                int n = sender.Write(authority, server.Tick, in q, StateView.All(0), packet, cap);
                bytes += n;
                client.Step();
                BodyStates.QuantiseWorldBodies(ref client, ids, in q, default);
                Assert.True(receiver.Receive(packet, n, in q, client.Tick, out long tick) >= 0);
                Assert.Equal(server.Tick, tick);
                ulong predicted = client.Digest();
                Assert.Equal(CountFresh(receiver.Table(tick), tick), BodyStates.Apply(ref client, ids, receiver.Table(tick), tick, in q));
                Assert.Equal(predicted, client.Digest());
                Assert.Equal(server.Digest(), client.Digest());
                sender.Ack(tick);
                compared++;
            }

            Assert.Equal(240, compared);
            Assert.True(bytes / 240 < server.SnapshotSize / 4, $"{bytes / 240} vs {server.SnapshotSize}");
        }
        finally
        {
            NativeMemory.Free(packet);
            NativeMemory.Free(snap);
            server.Dispose();
            client.Dispose();
        }
    }

    static int CountFresh(ReadOnlySpan<QBody> table, long tick)
    {
        int c = 0;
        for (int i = 0; i < table.Length; i++) c += table[i].Valid != 0 && table[i].Tick == tick ? 1 : 0;
        return c;
    }

    [Fact]
    public void ADecodedPacketAppliedToAStaleClientRestoresTheServersQuantisedBodies()
    {
        var q = BodyQuant.Default(1f / 60f);
        const int N = 32;
        World server = BoxWorld(N, out int[] ids);
        World client = BoxWorld(N, out _);
        var authority = new QBody[N];
        var table = new QBody[N];
        int cap = StatePacket.MaxPacketBytes(N, in q);
        byte* packet = (byte*)NativeMemory.Alloc((nuint)cap);
        try
        {
            for (int t = 0; t < 30; t++) server.Step();
            BodyStates.QuantiseWorldBodies(ref server, ids, in q, authority);
            var acc = new float[N];
            var keys = new ulong[N];
            var sent = new QBody[N];
            int n = StatePacket.Encode(authority, default, server.Tick, long.MinValue, in q, StateView.All(0), acc, keys, sent, packet, cap);
            Assert.True(StatePacket.ReadHeader(packet, n, 0, out long tick, out long baseTick));
            Assert.Equal(server.Tick, tick);
            Assert.Equal(long.MinValue, baseTick);
            Assert.Equal(N, StatePacket.Decode(packet, n, 0, default, in q, table));
            Assert.Equal(N, BodyStates.Apply(ref client, ids, table, tick, in q));
            for (int i = 0; i < N; i++)
            {
                Body a = server.Bodies[ids[i]];
                Body b = client.Bodies[ids[i]];
                Assert.True(a.Pose.Equals(b.Pose));
                Assert.Equal(BitConverter.SingleToInt32Bits(server.Motions[ids[i]].Linear.x), BitConverter.SingleToInt32Bits(client.Motions[ids[i]].Linear.x));
                Assert.Equal(BitConverter.SingleToInt32Bits(server.Motions[ids[i]].Angular.y), BitConverter.SingleToInt32Bits(client.Motions[ids[i]].Angular.y));
            }
        }
        finally
        {
            NativeMemory.Free(packet);
            server.Dispose();
            client.Dispose();
        }
    }

    [Fact]
    public void WarmEncodeDecodeQuantiseAndApplyAllocateNothing()
    {
        var q = BodyQuant.Default(1f / 60f);
        const int N = 64;
        World world = BoxWorld(N, out int[] ids);
        var authority = new QBody[N];
        using var sender = StateSender.Create(N, 16);
        using var receiver = StateReceiver.Create(N, 16);
        int cap = StatePacket.MaxPacketBytes(N, in q);
        byte* packet = (byte*)NativeMemory.Alloc((nuint)cap);
        try
        {
            var view = StateView.Around(new V3(10f, 0f, 10f), 30f, 500);
            void Round()
            {
                world.Step();
                BodyStates.QuantiseWorldBodies(ref world, ids, in q, authority);
                int n = sender.Write(authority, world.Tick, in q, in view, packet, cap);
                receiver.Receive(packet, n, in q, world.Tick, out long tick);
                sender.Ack(tick);
                BodyStates.Apply(ref world, ids, receiver.Table(tick), tick, in q);
                BodyStates.Capture(in world, ids, in q, authority);
            }

            for (int i = 0; i < 8; i++) Round();
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 32; i++) Round();
            Assert.Equal(0, GC.GetAllocatedBytesForCurrentThread() - before);
        }
        finally
        {
            NativeMemory.Free(packet);
            world.Dispose();
        }
    }
}
