using System;
using System.Runtime.InteropServices;
using Py;
using Py.Tests.Reference;
using Xunit;

namespace Py.Tests;

public unsafe class NetPackTests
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

    static int Pick(ref ulong s, int lo, int hi) => lo + (int)(Next(ref s) % (ulong)(hi - lo + 1));

    static BodyQuant RandomQuant(ref ulong s)
    {
        if ((Next(ref s) & 3) == 0) return BodyQuant.Default(1f / 60f);
        var q = new BodyQuant
        {
            PositionShift = Pick(ref s, -4, 14),
            PositionBits = Pick(ref s, 2, 24),
            RotationBits = Pick(ref s, 4, 20),
            LinearShift = Pick(ref s, -4, 12),
            LinearBits = Pick(ref s, 2, 24),
            AngularShift = Pick(ref s, -4, 12),
            AngularBits = Pick(ref s, 2, 24),
            Extrapolation = (Next(ref s) % 3) switch { 0 => 0f, 1 => 1f / 60f, _ => 0.5f },
        };
        Assert.True(q.IsValid);
        return q;
    }

    static QBody RandomBody(ref ulong s, in BodyQuant q, long tick, float scale)
    {
        Q rot = M.Normalize(new Q(Range(ref s, 1f), Range(ref s, 1f), Range(ref s, 1f), Range(ref s, 1f)));
        var pose = new Pose(rot, new V3(Range(ref s, scale), Range(ref s, scale * 0.1f), Range(ref s, scale)));
        return BodyStates.Quantise(in pose, new V3(Range(ref s, 40f), Range(ref s, 5f), Range(ref s, 40f)), new V3(Range(ref s, 6f), Range(ref s, 6f), Range(ref s, 6f)), in q, tick);
    }

    static void Nudge(ref ulong s, ref int v)
    {
        switch (Next(ref s) % 6)
        {
            case 0: break;
            case 1: v += Pick(ref s, -2, 2); break;
            case 2: v += Pick(ref s, -300, 300); break;
            case 3: v += Pick(ref s, -100000, 100000); break;
            case 4: v = -v; break;
            default: v = (int)Next(ref s); break;
        }
    }

    static QBody Evolve(ref ulong s, in QBody b, long tick)
    {
        QBody c = b;
        c.Tick = tick;
        uint pick = (uint)Next(ref s);
        if ((pick & 7) == 0) return c;
        if ((pick & 8) != 0) { Nudge(ref s, ref c.Px); Nudge(ref s, ref c.Py); Nudge(ref s, ref c.Pz); }
        if ((pick & 16) != 0) { Nudge(ref s, ref c.Ra); Nudge(ref s, ref c.Rb); Nudge(ref s, ref c.Rc); }
        if ((pick & 32) != 0) c.Largest = (int)(Next(ref s) % 5);
        if ((pick & 64) != 0) { Nudge(ref s, ref c.Lx); Nudge(ref s, ref c.Ly); Nudge(ref s, ref c.Lz); }
        if ((pick & 128) != 0) { Nudge(ref s, ref c.Ax); Nudge(ref s, ref c.Ay); Nudge(ref s, ref c.Az); }
        if ((pick & 256) != 0 && (pick & 512) != 0) c.Valid = 2;
        return c;
    }

    static void World(ref ulong s, in BodyQuant q, QBody[] baseline, QBody[] current, long baseTick, long tick)
    {
        int n = current.Length;
        float scale = (Next(ref s) & 1) == 0 ? 30f : 5000f;
        for (int i = 0; i < n; i++)
        {
            baseline[i] = RandomBody(ref s, in q, baseTick - (long)(Next(ref s) % 3), scale);
            if ((Next(ref s) % 9) == 0) baseline[i] = default;
            current[i] = (Next(ref s) % 7) == 0 ? RandomBody(ref s, in q, tick, scale) : Evolve(ref s, in baseline[i], tick);
            if (baseline[i].Valid == 0) current[i].Valid = 1;
            if ((Next(ref s) % 11) == 0) current[i] = default;
        }
    }

    static StateView RandomView(ref ulong s, QBody[] current, in BodyQuant q, int capacity)
    {
        int n = current.Length;
        StateView view;
        switch (Next(ref s) % 4)
        {
            case 0: view = StateView.All(0); break;
            case 1: view = StateView.All(Pick(ref s, 1, capacity + 8)); break;
            default:
                view = StateView.Around(new V3(Range(ref s, 20f), 0f, Range(ref s, 20f)), Unit(ref s) * 60f + 1f, (Next(ref s) & 1) == 0 ? 0 : Pick(ref s, 1, capacity));
                if (n > 0 && (Next(ref s) & 1) == 0) view.Self = Pick(ref s, 0, n - 1);
                break;
        }

        return view;
    }

    static void SameBodies(ReadOnlySpan<QBody> a, ReadOnlySpan<QBody> b)
    {
        Assert.Equal(a.Length, b.Length);
        for (int i = 0; i < a.Length; i++)
        {
            Assert.True(BodyStates.Same(in a[i], in b[i]), $"body {i}");
            Assert.Equal(a[i].Tick, b[i].Tick);
        }
    }

    static void SameBytes(byte* a, byte* b, int n)
    {
        for (int i = 0; i < n; i++) Assert.True(a[i] == b[i], $"byte {i} of {n}: {a[i]} vs {b[i]}");
    }

    [Fact]
    public void EncodeAndDecodeMatchTheReferenceCodecByteForByteOverRandomWorlds()
    {
        ulong s = 0x5EEDF00Dul;
        int[] sizes = { 0, 1, 2, 3, 7, 64, 129, 600 };
        int packets = 0, partial = 0, tails = 0, decoded = 0;
        for (int round = 0; round < 260; round++)
        {
            int n = sizes[round % sizes.Length];
            var q = RandomQuant(ref s);
            long baseTick = 1000 + (long)(Next(ref s) % 100000);
            long tick = baseTick + 1 + (long)(Next(ref s) % 40);
            if ((Next(ref s) & 15) == 0) tick += 0x1_0000_0000L;
            var baseline = new QBody[n];
            var current = new QBody[n];
            World(ref s, in q, baseline, current, baseTick, tick);
            bool withBase = (Next(ref s) & 3) != 0;
            long bt = withBase ? baseTick : long.MinValue;
            int cap = StatePacket.MaxPacketBytes(n, in q);
            var view = RandomView(ref s, current, in q, cap);
            int capacity = (Next(ref s) % 5) == 0 ? Pick(ref s, 0, cap) : cap;
            var accumA = new float[n];
            var accumB = new float[n];
            for (int i = 0; i < n; i++) accumA[i] = accumB[i] = (Next(ref s) & 1) == 0 ? 0f : Unit(ref s) * 10f;
            var keysA = new ulong[n];
            var keysB = new ulong[n];
            var sentA = new QBody[n];
            var sentB = new QBody[n];
            byte* a = (byte*)NativeMemory.Alloc((nuint)cap + 16);
            byte* b = (byte*)NativeMemory.Alloc((nuint)cap + 16);
            try
            {
                int la = StatePacket.Encode(current, withBase ? baseline : default, tick, bt, in q, in view, accumA, keysA, sentA, a, capacity);
                int lb = RefPacket.Encode(current, withBase ? baseline : default, tick, bt, in q, in view, accumB, keysB, sentB, b, capacity);
                Assert.Equal(lb, la);
                if (la < 0) continue;
                packets++;
                if (capacity < cap || view.Budget > 0) tails++;
                SameBytes(a, b, la);
                SameBodies(sentA, sentB);
                for (int i = 0; i < n; i++) Assert.Equal(BitConverter.SingleToInt32Bits(accumB[i]), BitConverter.SingleToInt32Bits(accumA[i]));
                Assert.Equal(keysB, keysA);
                var tableA = new QBody[n];
                var tableB = new QBody[n];
                long reference = tick - (long)(Next(ref s) % 1000);
                int da = StatePacket.Decode(a, la, reference, withBase ? baseline : default, in q, tableA);
                int db = RefPacket.Decode(b, lb, reference, withBase ? baseline : default, in q, tableB);
                Assert.Equal(db, da);
                if (da >= 0) decoded++;
                if (da >= 0 && da < n) partial++;
                SameBodies(tableA, tableB);
                Assert.Equal(RefPacket.ReadHeader(b, lb, reference, out long t1, out long b1), StatePacket.ReadHeader(a, la, reference, out long t2, out long b2));
                Assert.Equal(t1, t2);
                Assert.Equal(b1, b2);
                for (int trial = 0; trial < 12; trial++)
                {
                    Buffer.MemoryCopy(b, a, cap + 16, lb);
                    int flips = (int)(Next(ref s) % 4);
                    for (int f = 0; f < flips && lb > 0; f++) a[Next(ref s) % (ulong)lb] ^= (byte)(1 << (int)(Next(ref s) % 8));
                    Buffer.MemoryCopy(a, b, cap + 16, lb);
                    int len = (Next(ref s) & 1) == 0 ? lb : (int)(Next(ref s) % (ulong)(lb + 1));
                    da = StatePacket.Decode(a, len, reference, withBase ? baseline : default, in q, tableA);
                    db = RefPacket.Decode(b, len, reference, withBase ? baseline : default, in q, tableB);
                    Assert.Equal(db, da);
                    SameBodies(tableA, tableB);
                    Assert.Equal(RefPacket.ReadHeader(b, len, reference, out t1, out b1), StatePacket.ReadHeader(a, len, reference, out t2, out b2));
                    Assert.Equal(t1, t2);
                    Assert.Equal(b1, b2);
                }
            }
            finally
            {
                NativeMemory.Free(a);
                NativeMemory.Free(b);
            }
        }

        Assert.True(packets > 150, packets.ToString());
        Assert.True(decoded > 100, decoded.ToString());
        Assert.True(partial > 30, partial.ToString());
        Assert.True(tails > 40, tails.ToString());
    }

    [Fact]
    public void EntityPacketsMatchTheReferenceCodecByteForByte()
    {
        ulong s = 0xE717E5ul;
        int[] sizes = { 0, 1, 5, 64, 300 };
        int[] extraCounts = { 0, 1, 3, 8 };
        int packets = 0;
        for (int round = 0; round < 200; round++)
        {
            int n = sizes[round % sizes.Length];
            int k = extraCounts[(round / sizes.Length) % extraCounts.Length];
            var q = RandomQuant(ref s);
            long baseTick = 50 + (long)(Next(ref s) % 1000);
            long tick = baseTick + 1 + (long)(Next(ref s) % 20);
            var baseline = new QBody[n];
            var current = new QBody[n];
            World(ref s, in q, baseline, current, baseTick, tick);
            var entities = new NetEntity[n];
            var baseEntities = new NetEntity[n];
            var extras = new int[n * k];
            var baseExtras = new int[n * k];
            for (int i = 0; i < n; i++)
            {
                baseEntities[i] = new NetEntity { Prefab = Pick(ref s, -3, 9), User = (uint)Next(ref s), Generation = Pick(ref s, 0, 4) };
                entities[i] = baseEntities[i];
                if ((Next(ref s) % 8) == 0) entities[i].Generation++;
                for (int j = 0; j < k; j++)
                {
                    baseExtras[i * k + j] = (Next(ref s) & 1) == 0 ? Pick(ref s, -50, 50) : (int)Next(ref s);
                    extras[i * k + j] = (Next(ref s) % 3) == 0 ? baseExtras[i * k + j] + Pick(ref s, -9, 9) : baseExtras[i * k + j];
                }
            }

            bool withBase = (Next(ref s) & 3) != 0;
            long bt = withBase ? baseTick : long.MinValue;
            int cap = StatePacket.MaxEntityPacketBytes(n, in q, k);
            var view = RandomView(ref s, current, in q, cap);
            if ((Next(ref s) & 1) == 0) view.Exit = view.Radius * (1f + Unit(ref s));
            var sync = new NetSync { Has = (int)(Next(ref s) % 4), Echo = (int)Next(ref s), Hold = Pick(ref s, -5, 2_000_000), Depth = Pick(ref s, -100000, 100000) };
            int capacity = (Next(ref s) % 5) == 0 ? Pick(ref s, 0, cap) : cap;
            var accumA = new float[n];
            var accumB = new float[n];
            var keysA = new ulong[n];
            var keysB = new ulong[n];
            var sentA = new QBody[n];
            var sentB = new QBody[n];
            var sentEA = new NetEntity[n];
            var sentEB = new NetEntity[n];
            var sentXA = new int[n * k];
            var sentXB = new int[n * k];
            byte* a = (byte*)NativeMemory.Alloc((nuint)cap + 16);
            byte* b = (byte*)NativeMemory.Alloc((nuint)cap + 16);
            try
            {
                int la = StatePacket.EncodeEntities(current, entities, extras, withBase ? baseline : default, withBase ? baseEntities : default, withBase ? baseExtras : default, tick, bt, k, in q, in view, in sync, accumA, keysA, sentA, sentEA, sentXA, a, capacity);
                int lb = RefPacket.EncodeEntities(current, entities, extras, withBase ? baseline : default, withBase ? baseEntities : default, withBase ? baseExtras : default, tick, bt, k, in q, in view, in sync, accumB, keysB, sentB, sentEB, sentXB, b, capacity);
                Assert.Equal(lb, la);
                if (la < 0) continue;
                packets++;
                SameBytes(a, b, la);
                SameBodies(sentA, sentB);
                Assert.Equal(sentXB, sentXA);
                Assert.Equal(keysB, keysA);
                for (int i = 0; i < n; i++)
                {
                    Assert.Equal(sentEB[i].Prefab, sentEA[i].Prefab);
                    Assert.Equal(sentEB[i].User, sentEA[i].User);
                    Assert.Equal(sentEB[i].Generation, sentEA[i].Generation);
                    Assert.Equal(BitConverter.SingleToInt32Bits(accumB[i]), BitConverter.SingleToInt32Bits(accumA[i]));
                }

                for (int trial = 0; trial < 8; trial++)
                {
                    int len = lb;
                    if (trial > 0)
                    {
                        int flips = (int)(Next(ref s) % 3);
                        for (int f = 0; f < flips && lb > 0; f++)
                        {
                            ulong at = Next(ref s) % (ulong)lb;
                            byte bit = (byte)(1 << (int)(Next(ref s) % 8));
                            a[at] ^= bit;
                            b[at] ^= bit;
                        }

                        if ((Next(ref s) & 1) == 0) len = (int)(Next(ref s) % (ulong)(lb + 1));
                    }

                    var tA = new QBody[n];
                    var tB = new QBody[n];
                    var eA = new NetEntity[n];
                    var eB = new NetEntity[n];
                    var xA = new int[n * k];
                    var xB = new int[n * k];
                    long reference = tick - (long)(Next(ref s) % 100);
                    int da = StatePacket.DecodeEntities(a, len, reference, withBase ? baseline : default, withBase ? baseEntities : default, withBase ? baseExtras : default, k, in q, tA, eA, xA, out NetSync ya);
                    int db = RefPacket.DecodeEntities(b, len, reference, withBase ? baseline : default, withBase ? baseEntities : default, withBase ? baseExtras : default, k, in q, tB, eB, xB, out NetSync yb);
                    Assert.Equal(db, da);
                    SameBodies(tA, tB);
                    Assert.Equal(xB, xA);
                    Assert.Equal(yb.Has, ya.Has);
                    Assert.Equal(yb.Echo, ya.Echo);
                    Assert.Equal(yb.Hold, ya.Hold);
                    Assert.Equal(yb.Depth, ya.Depth);
                    for (int i = 0; i < n; i++)
                    {
                        Assert.Equal(eB[i].Prefab, eA[i].Prefab);
                        Assert.Equal(eB[i].User, eA[i].User);
                        Assert.Equal(eB[i].Generation, eA[i].Generation);
                    }

                    Assert.Equal(RefPacket.ReadEntityHeader(b, len, reference, out long t1, out long b1, out NetSync h1), StatePacket.ReadEntityHeader(a, len, reference, out long t2, out long b2, out NetSync h2));
                    Assert.Equal(t1, t2);
                    Assert.Equal(b1, b2);
                    Assert.Equal(h1.Has, h2.Has);
                    Assert.Equal(h1.Depth, h2.Depth);
                }
            }
            finally
            {
                NativeMemory.Free(a);
                NativeMemory.Free(b);
            }
        }

        Assert.True(packets > 120, packets.ToString());
    }

    [Fact]
    public void PackWriterAndReaderMatchTheReferenceBitStream()
    {
        const int Cap = 2048;
        byte* a = (byte*)NativeMemory.Alloc(Cap + 16);
        byte* b = (byte*)NativeMemory.Alloc(Cap + 16);
        byte* pad = stackalloc byte[64];
        try
        {
            ulong s = 0xB175B175ul;
            for (int round = 0; round < 400; round++)
            {
                int cap = (round & 3) == 0 ? Pick(ref s, 0, 40) : Cap;
                var w = PackWriter.Create(a, cap);
                var r = RefWriter.Create(b, cap);
                for (int step = 0; step < 3000; step++)
                {
                    int kind = (int)(Next(ref s) % 3);
                    int width = Pick(ref s, 0, 32);
                    uint v = (uint)Next(ref s) >> (int)(Next(ref s) % 32);
                    if (width < 32) v &= (1u << width) - 1u;
                    bool ok;
                    if (kind == 0)
                    {
                        w.Put(v, width);
                        ok = r.Write(v, width);
                    }
                    else if (kind == 1)
                    {
                        w.Gamma(v);
                        ok = r.WriteGamma(v);
                    }
                    else
                    {
                        w.Signed((int)v);
                        ok = r.WriteSigned((int)v);
                    }

                    Assert.Equal(!ok, w.Overflow);
                    if (!ok) break;
                    Assert.Equal(r.BitCount, w.BitCount);
                }

                int fa = w.Flush();
                int fb = r.Flush();
                Assert.Equal(fb, fa);
                if (fa < 0)
                {
                    w.Rewind(w.Mark());
                    r.Rewind(r.Mark());
                    fa = w.Flush();
                    fb = r.Flush();
                    Assert.Equal(fb, fa);
                }

                SameBytes(a, b, fa);
                var pr = PackReader.Create(a, fa, pad, 64, 256);
                var rr = RefReader.Create(b, fb);
                for (int step = 0; step < 4000; step++)
                {
                    pr.Ensure(pad, 64, 256);
                    int kind = (int)(Next(ref s) % 4);
                    int width = Pick(ref s, 0, 32);
                    bool ok;
                    ulong x, y;
                    if (kind == 0)
                    {
                        x = pr.Read(width);
                        ok = rr.Read(width, out uint u);
                        y = u;
                    }
                    else if (kind == 1)
                    {
                        x = pr.Gamma();
                        ok = rr.ReadGamma(out uint u);
                        y = u;
                    }
                    else if (kind == 2)
                    {
                        x = (uint)pr.Signed();
                        ok = rr.ReadSigned(out int z);
                        y = (uint)z;
                    }
                    else
                    {
                        int wide = Pick(ref s, 0, 48);
                        x = pr.ReadWide(wide);
                        ok = rr.Read(wide / 2, out uint lo) & rr.Read(wide - wide / 2, out uint hi);
                        y = lo | ((ulong)hi << (wide / 2));
                    }

                    Assert.Equal(!ok, pr.Failed);
                    if (!ok) break;
                    Assert.Equal(y, x);
                }
            }

            for (int round = 0; round < 3000; round++)
            {
                int len = Pick(ref s, 0, 40);
                for (int i = 0; i < len; i++) a[i] = (byte)((Next(ref s) & 3) == 0 ? Next(ref s) : 0);
                var pr = PackReader.Create(a, len, pad, 64, 256);
                var rr = RefReader.Create(a, len);
                while (true)
                {
                    pr.Ensure(pad, 64, 256);
                    uint x = pr.Gamma();
                    bool ok = rr.ReadGamma(out uint y);
                    Assert.Equal(!ok, pr.Failed);
                    if (!ok) break;
                    Assert.Equal(y, x);
                }
            }
        }
        finally
        {
            NativeMemory.Free(a);
            NativeMemory.Free(b);
        }
    }

    [Fact]
    public void PublicBitStreamMatchesTheReferenceAtEveryStep()
    {
        const int Cap = 1024;
        byte* a = (byte*)NativeMemory.Alloc(Cap + 16);
        byte* b = (byte*)NativeMemory.Alloc(Cap + 16);
        try
        {
            ulong s = 0x0B17ul;
            for (int round = 0; round < 300; round++)
            {
                int cap = (round & 3) == 0 ? Pick(ref s, 0, 30) : Cap;
                var w = BitWriter.Create(a, cap);
                var r = RefWriter.Create(b, cap);
                for (int step = 0; step < 2000; step++)
                {
                    int kind = (int)(Next(ref s) % 4);
                    int width = Pick(ref s, 0, 34);
                    uint v = (uint)Next(ref s);
                    bool x, y;
                    switch (kind)
                    {
                        case 0: x = w.Write(v, width); y = r.Write(v, width); break;
                        case 1: x = w.WriteBit((v & 1) != 0); y = r.WriteBit((v & 1) != 0); break;
                        case 2: x = w.WriteGamma(v >> (int)(v % 32)); y = r.WriteGamma(v >> (int)(v % 32)); break;
                        default: x = w.WriteSigned((int)v); y = r.WriteSigned((int)v); break;
                    }

                    Assert.Equal(y, x);
                    Assert.Equal(r.Overflow, w.Overflow);
                    Assert.Equal(r.BitCount, w.BitCount);
                    Assert.Equal(r.ByteCount, w.ByteCount);
                    if ((Next(ref s) % 50) == 0)
                    {
                        BitMark m1 = w.Mark();
                        BitMark m2 = r.Mark();
                        w.Rewind(in m1);
                        r.Rewind(in m2);
                    }
                }

                int fa = w.Flush();
                int fb = r.Flush();
                Assert.Equal(fb, fa);
                if (fa < 0) continue;
                SameBytes(a, b, fa);
                var br = BitReader.Create(a, fa);
                var rr = RefReader.Create(b, fb);
                for (int step = 0; step < 3000; step++)
                {
                    int kind = (int)(Next(ref s) % 4);
                    int width = Pick(ref s, 0, 34);
                    bool x, y;
                    long vx, vy;
                    switch (kind)
                    {
                        case 0: x = br.Read(width, out uint u1); y = rr.Read(width, out uint u2); vx = u1; vy = u2; break;
                        case 1: x = br.ReadBit(out bool b1); y = rr.ReadBit(out bool b2); vx = b1 ? 1 : 0; vy = b2 ? 1 : 0; break;
                        case 2: x = br.ReadGamma(out uint g1); y = rr.ReadGamma(out uint g2); vx = g1; vy = g2; break;
                        default: x = br.ReadSigned(out int z1); y = rr.ReadSigned(out int z2); vx = z1; vy = z2; break;
                    }

                    Assert.Equal(y, x);
                    Assert.Equal(vy, vx);
                    Assert.Equal(rr.Failed, br.Failed);
                    Assert.Equal(rr.BitsLeft, br.BitsLeft);
                    if (!x) break;
                }
            }
        }
        finally
        {
            NativeMemory.Free(a);
            NativeMemory.Free(b);
        }
    }

    [Fact]
    public void SimdChangeMasksEqualTheScalarMasks()
    {
        ulong s = 0x3A5Cul;
        for (int i = 0; i < 20000; i++)
        {
            var a = new QBody { Px = (int)Next(ref s), Py = (int)Next(ref s), Pz = (int)Next(ref s), Ra = (int)Next(ref s), Rb = (int)Next(ref s), Rc = (int)Next(ref s), Lx = (int)Next(ref s), Ly = (int)Next(ref s), Lz = (int)Next(ref s), Ax = (int)Next(ref s), Ay = (int)Next(ref s), Az = (int)Next(ref s), Largest = (int)Next(ref s), Valid = (int)Next(ref s), Tick = (long)Next(ref s) };
            QBody b = a;
            int* pb = (int*)&b;
            uint expect = 0;
            for (int lane = 0; lane < 16; lane++)
            {
                if ((Next(ref s) & 1) == 0) continue;
                pb[lane] ^= 1 << (int)(Next(ref s) % 32);
                if (lane < 14) expect |= 1u << lane;
            }

            Assert.Equal(expect, QDiff.Scalar(in a, in b));
            Assert.Equal(expect, QDiff.Mask(in a, in b));
            Assert.Equal(expect == 0, BodyStates.Same(in a, in b));
        }
    }

    [Fact]
    public void WarmEntityEncodeAndDecodeAllocateNothing()
    {
        const int N = 64;
        const int K = 3;
        var q = BodyQuant.Default(1f / 60f);
        ulong s = 0xA110Cul;
        var baseline = new QBody[N];
        var current = new QBody[N];
        World(ref s, in q, baseline, current, 10, 14);
        var entities = new NetEntity[N];
        var extras = new int[N * K];
        var accum = new float[N];
        var keys = new ulong[N];
        var sent = new QBody[N];
        var sentE = new NetEntity[N];
        var sentX = new int[N * K];
        var table = new QBody[N];
        var tableE = new NetEntity[N];
        var tableX = new int[N * K];
        int cap = StatePacket.MaxEntityPacketBytes(N, in q, K);
        byte* p = (byte*)NativeMemory.Alloc((nuint)cap);
        try
        {
            var view = StateView.Around(V3.Zero, 40f, 0);
            var sync = new NetSync { Has = 3, Echo = 5, Hold = 1, Depth = -2 };
            int total = 0;
            for (int i = 0; i < 4; i++)
            {
                int n = StatePacket.EncodeEntities(current, entities, extras, default, default, default, 14, long.MinValue, K, in q, in view, in sync, accum, keys, sent, sentE, sentX, p, cap);
                total += StatePacket.DecodeEntities(p, n, 14, default, default, default, K, in q, table, tableE, tableX, out _);
            }

            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 32; i++)
            {
                int n = StatePacket.EncodeEntities(current, entities, extras, default, default, default, 14, long.MinValue, K, in q, in view, in sync, accum, keys, sent, sentE, sentX, p, cap);
                total += StatePacket.DecodeEntities(p, n, 14, default, default, default, K, in q, table, tableE, tableX, out _);
            }

            Assert.Equal(0, GC.GetAllocatedBytesForCurrentThread() - before);
            Assert.True(total > 0);
        }
        finally
        {
            NativeMemory.Free(p);
        }
    }

    [Fact]
    public void VectorLeadEqualsTheScalarLead()
    {
        ulong s = 0x1EADul;
        for (int i = 0; i < 200000; i++)
        {
            var q = RandomQuant(ref s);
            if (q.Extrapolation <= 0f) q.Extrapolation = 0.25f;
            var scales = QuantScales.From(in q);
            int big = scales.PositionLimit;
            var b = new QBody
            {
                Px = Pick(ref s, -big, big),
                Py = Pick(ref s, -big, big),
                Pz = Pick(ref s, -big, big),
                Lx = (Next(ref s) & 7) == 0 ? (int)Next(ref s) : Pick(ref s, -scales.LinearLimit, scales.LinearLimit),
                Ly = (Next(ref s) & 7) == 0 ? (int)Next(ref s) : Pick(ref s, -scales.LinearLimit, scales.LinearLimit),
                Lz = Pick(ref s, -scales.LinearLimit, scales.LinearLimit),
                Tick = 10,
            };
            long tick = 10 + (long)(Next(ref s) % 2000);
            StatePacket.Lead(in b, tick, in scales, out int x, out int y, out int z);
            int ex = b.Px, ey = b.Py, ez = b.Pz;
            if (tick > b.Tick)
            {
                long d = tick - b.Tick;
                StatePacket.LeadScalar(in b, d > 1024 ? 1024 : d, scales.PositionLimit, in scales, out ex, out ey, out ez);
            }

            Assert.Equal(ex, x);
            Assert.Equal(ey, y);
            Assert.Equal(ez, z);
        }
    }

    [Fact]
    public void PriorityOrderMatchesTheReferenceHeapSortIncludingTies()
    {
        ulong s = 0x50F7ul;
        int[] sizes = { 0, 1, 2, 47, 127, 128, 129, 700, 1024, 2048, 2049, 4097 };
        foreach (int n in sizes)
        {
            for (int round = 0; round < 3; round++)
            {
                var q = BodyQuant.Default(1f / 60f);
                var current = new QBody[n];
                var known = new QBody[n];
                for (int i = 0; i < n; i++)
                {
                    current[i] = (Next(ref s) % 3) == 0 ? new QBody { Valid = 1, Px = 1000, Lx = 40 } : RandomBody(ref s, in q, 5, 40f);
                    if ((Next(ref s) % 13) == 0) current[i].Valid = 0;
                    known[i] = (Next(ref s) & 1) == 0 ? current[i] : default;
                }

                StateView view = (round % 3) switch
                {
                    0 => StateView.All(0),
                    1 => StateView.Around(V3.Zero, 30f, 0),
                    _ => StateView.Around(new V3(3f, 0f, 3f), 1e6f, 0),
                };
                if (n > 0 && round == 2) view.Self = n / 2;
                var a1 = new float[n];
                var a2 = new float[n];
                for (int i = 0; i < n; i++) a1[i] = a2[i] = (Next(ref s) & 3) == 0 ? 0f : (Next(ref s) & 1) == 0 ? 2f : Unit(ref s) * 5f;
                var k1 = new ulong[n];
                var k2 = new ulong[n];
                for (int pass = 0; pass < 3; pass++)
                {
                    Assert.Equal(RefPacket.Prioritise(current, in q, in view, a2, k2), StatePacket.Prioritise(current, in q, in view, a1, k1));
                    Assert.Equal(k2, k1);
                    Assert.Equal(a2, a1);
                    Assert.Equal(RefPacket.PrioritiseEntities(current, known, in q, in view, a2, k2), StatePacket.PrioritiseEntities(current, known, in q, in view, a1, k1));
                    Assert.Equal(k2, k1);
                    Assert.Equal(a2, a1);
                }
            }
        }
    }
}
