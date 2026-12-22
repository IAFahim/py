using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class SnapshotDeltaTests
{
    static ulong Next(ref ulong s)
    {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return s;
    }

    static byte* Alloc(long n) => (byte*)NativeMemory.Alloc((nuint)(n + 16));

    static bool Same(byte* a, byte* b, int n) => new Span<byte>(a, n).SequenceEqual(new Span<byte>(b, n));

    static void Mutate(byte* cur, int curLen, byte* bas, int baseLen, int style, ref ulong seed)
    {
        for (int i = 0; i < curLen; i++) cur[i] = i < baseLen ? bas[i] : (byte)0;
        if (style == 0)
            for (int i = 0; i < curLen; i++) cur[i] = (byte)Next(ref seed);
        else if (style == 1)
        {
            int edits = (int)(Next(ref seed) % 40);
            for (int e = 0; e < edits && curLen > 0; e++) cur[(int)(Next(ref seed) % (ulong)curLen)] ^= (byte)(1 + Next(ref seed) % 255);
        }
        else if (style == 2)
        {
            for (int i = 0; i + 4 <= curLen; i += 4)
                if (Next(ref seed) % 5 == 0) *(float*)(cur + i) += 0.001f * (1 + (int)(Next(ref seed) % 7));
        }
        else if (style == 3)
        {
            int runs = (int)(Next(ref seed) % 6);
            for (int r = 0; r < runs && curLen > 0; r++)
            {
                int at = (int)(Next(ref seed) % (ulong)curLen), len = (int)(Next(ref seed) % 200);
                for (int i = at; i < at + len && i < curLen; i++) cur[i] = (byte)Next(ref seed);
            }
        }
        else if (style == 4)
            for (int i = 0; i < curLen; i++) cur[i] = (byte)((i & 9) == 0 ? Next(ref seed) : 0);
        else
        {
            int src = 0, o = 0;
            while (o < curLen)
            {
                ulong r = Next(ref seed) % 100;
                int len = 4 * (1 + (int)(Next(ref seed) % 24));
                if (r < 8)
                    for (int i = 0; i < len && o < curLen; i++) cur[o++] = (byte)Next(ref seed);
                else if (r < 16) src += len;
                else if (r < 20) src -= len;
                else
                    for (int i = 0; i < len && o < curLen; i++, src++) cur[o++] = src >= 0 && src < baseLen ? bas[src] : (byte)Next(ref seed);
            }
            int edits = (int)(Next(ref seed) % 10);
            for (int e = 0; e < edits && curLen > 0; e++) cur[(int)(Next(ref seed) % (ulong)curLen)] ^= 0x21;
        }
    }

    [Fact]
    public void RandomBuffersRoundTripBitForBitOnBothPaths()
    {
        const int Max = 3000;
        byte* bas = Alloc(Max), cur = Alloc(Max), back = Alloc(Max), back2 = Alloc(Max);
        int cap = SnapshotDelta.MaxEncodedSize(Max);
        byte* d1 = Alloc(cap), d2 = Alloc(cap);
        try
        {
            ulong seed = 0xC0FFEEul;
            for (int round = 0; round < 6000; round++)
            {
                int baseLen = round % 11 == 0 ? 0 : (int)(Next(ref seed) % Max);
                int curLen = round % 7 == 0 ? baseLen : round % 13 == 0 ? 0 : (int)(Next(ref seed) % Max);
                int ob = (int)(Next(ref seed) % 8), oc = (int)(Next(ref seed) % 8), od = (int)(Next(ref seed) % 8);
                byte* b = bas + ob, c = cur + oc;
                for (int i = 0; i < baseLen; i++) b[i] = (byte)(Next(ref seed) % 3 == 0 ? 0 : Next(ref seed));
                Mutate(c, curLen, b, baseLen, (int)(Next(ref seed) % 7), ref seed);
                int n1 = SnapshotDelta.Encode(baseLen == 0 && round % 2 == 0 ? null : b, baseLen, c, curLen, d1 + od);
                int n2 = SnapshotDelta.EncodeScalar(b, baseLen, c, curLen, d2);
                Assert.True(n1 >= SnapshotDelta.HeaderBytes && n1 <= SnapshotDelta.MaxEncodedSize(curLen), n1.ToString());
                Assert.Equal(n1, n2);
                Assert.True(Same(d1 + od, d2, n1));
                Assert.Equal(curLen, SnapshotDelta.DecodedLength(d1 + od, n1));
                new Span<byte>(back, Max).Fill(0xEE);
                new Span<byte>(back2, Max).Fill(0xEE);
                Assert.Equal(curLen, SnapshotDelta.Decode(b, baseLen, d1 + od, n1, back + oc, curLen));
                Assert.Equal(curLen, SnapshotDelta.DecodeScalar(b, baseLen, d2, n2, back2, curLen));
                Assert.True(Same(back + oc, c, curLen));
                Assert.True(Same(back2, c, curLen));
                for (int i = oc + curLen; i < Max; i++) Assert.Equal(0xEE, back[i]);
                for (int i = 0; i < oc; i++) Assert.Equal(0xEE, back[i]);
            }
        }
        finally
        {
            NativeMemory.Free(bas);
            NativeMemory.Free(cur);
            NativeMemory.Free(back);
            NativeMemory.Free(back2);
            NativeMemory.Free(d1);
            NativeMemory.Free(d2);
        }
    }

    [Fact]
    public void IdenticalBuffersGiveATinyDeltaAndAnEmptyBaselineWorks()
    {
        const int N = 1 << 16;
        byte* a = Alloc(N), b = Alloc(N), back = Alloc(N);
        byte* d = Alloc(SnapshotDelta.MaxEncodedSize(N));
        try
        {
            ulong seed = 0xABCDul;
            for (int i = 0; i < N; i++) a[i] = b[i] = (byte)Next(ref seed);
            int n = SnapshotDelta.Encode(a, N, b, N, d);
            Assert.True(n <= SnapshotDelta.HeaderBytes + 4, n.ToString());
            Assert.Equal(N, SnapshotDelta.Decode(a, N, d, n, back, N));
            Assert.True(Same(back, b, N));

            b[N / 2] ^= 0x40;
            n = SnapshotDelta.Encode(a, N, b, N, d);
            Assert.True(n <= SnapshotDelta.HeaderBytes + 12, n.ToString());
            Assert.Equal(N, SnapshotDelta.Decode(a, N, d, n, back, N));
            Assert.True(Same(back, b, N));

            n = SnapshotDelta.Encode(null, 0, b, N, d);
            Assert.True(n > N / 2);
            Assert.Equal(N, SnapshotDelta.Decode(null, 0, d, n, back, N));
            Assert.True(Same(back, b, N));

            new Span<byte>(a, N).Clear();
            n = SnapshotDelta.Encode(null, 0, a, N, d);
            Assert.True(n <= SnapshotDelta.HeaderBytes + 6, n.ToString());

            n = SnapshotDelta.Encode(b, N, b, 0, d);
            Assert.Equal(SnapshotDelta.HeaderBytes, n);
            Assert.Equal(0, SnapshotDelta.Decode(b, N, d, n, null, 0));
        }
        finally
        {
            NativeMemory.Free(a);
            NativeMemory.Free(b);
            NativeMemory.Free(back);
            NativeMemory.Free(d);
        }
    }

    [Fact]
    public void ShiftedRecordsAreFoundAgainAndOverlappingBuffersAreRejected()
    {
        const int Records = 2000, Size = 36;
        byte* a = Alloc(Records * Size + 4096), b = Alloc(Records * Size + 4096), back = Alloc(Records * Size + 4096);
        byte* d = Alloc(SnapshotDelta.MaxEncodedSize(Records * Size + 4096)), d2 = Alloc(SnapshotDelta.MaxEncodedSize(Records * Size + 4096));
        try
        {
            ulong seed = 0x99ul;
            for (int i = 0; i < Records * Size; i++) a[i] = (byte)Next(ref seed);
            int aLen = Records * Size, bLen = 0;
            for (int r = 0; r < Records; r++)
            {
                if (r % 97 == 13)
                {
                    for (int j = 0; j < Size; j++) b[bLen++] = (byte)Next(ref seed);
                    continue;
                }
                if (r % 89 == 7) continue;
                Buffer.MemoryCopy(a + r * Size, b + bLen, Size, Size);
                bLen += Size;
            }
            int n = SnapshotDelta.Encode(a, aLen, b, bLen, d);
            Assert.True(n * 8 < bLen, n + " of " + bLen);
            Assert.Equal(n, SnapshotDelta.EncodeScalar(a, aLen, b, bLen, d2));
            Assert.True(Same(d, d2, n));
            Assert.Equal(bLen, SnapshotDelta.Decode(a, aLen, d, n, back, bLen));
            Assert.True(Same(back, b, bLen));
            Assert.Equal(bLen, SnapshotDelta.DecodeScalar(a, aLen, d, n, back, bLen));
            Assert.True(Same(back, b, bLen));
            Assert.Equal(-1, SnapshotDelta.Decode(a, aLen, d, n, a, bLen));
            Assert.Equal(-1, SnapshotDelta.Decode(a, aLen, d, n, a + 100, bLen));
        }
        finally
        {
            NativeMemory.Free(a);
            NativeMemory.Free(b);
            NativeMemory.Free(back);
            NativeMemory.Free(d);
            NativeMemory.Free(d2);
        }
    }

    [Fact]
    public void CorruptTruncatedOrMismatchedDeltasAreRejected()
    {
        const int N = 1500;
        byte* a = Alloc(N), b = Alloc(N), back = Alloc(N + 64), other = Alloc(N);
        int cap = SnapshotDelta.MaxEncodedSize(N);
        byte* d = Alloc(cap), bad = Alloc(cap + 64);
        try
        {
            ulong seed = 0x5EEDul;
            for (int i = 0; i < N; i++) other[i] = a[i] = (byte)Next(ref seed);
            other[N - 1] ^= 1;
            Mutate(b, N, a, N, 3, ref seed);
            for (int i = 0; i < N; i += 37) b[i] ^= 0x11;
            int n = SnapshotDelta.Encode(a, N, b, N, d);
            Assert.True(n > 200 && n < N, n.ToString());
            for (int i = 0; i < n; i++)
                for (int bit = 0; bit < 8; bit++)
                {
                    Buffer.MemoryCopy(d, bad, n, n);
                    bad[i] ^= (byte)(1 << bit);
                    new Span<byte>(back, N + 64).Fill(0xEE);
                    Assert.Equal(-1, SnapshotDelta.Decode(a, N, bad, n, back, N));
                    Assert.Equal(-1, SnapshotDelta.DecodeScalar(a, N, bad, n, back, N));
                    for (int j = N; j < N + 64; j++) Assert.Equal(0xEE, back[j]);
                }
            for (int len = 0; len < n; len++)
            {
                Assert.Equal(-1, SnapshotDelta.Decode(a, N, d, len, back, N));
                Assert.Equal(-1, SnapshotDelta.DecodeScalar(a, N, d, len, back, N));
            }
            Buffer.MemoryCopy(d, bad, n, n);
            bad[n] = 0;
            Assert.Equal(-1, SnapshotDelta.Decode(a, N, bad, n + 1, back, N));
            Assert.Equal(-1, SnapshotDelta.Decode(other, N, d, n, back, N));
            Assert.Equal(-1, SnapshotDelta.Decode(a, N - 1, d, n, back, N));
            Assert.Equal(-1, SnapshotDelta.Decode(a, N, d, n, back, N - 1));
            Assert.Equal(-1, SnapshotDelta.Decode(a, N, null, n, back, N));
            Assert.Equal(-1, SnapshotDelta.Decode(a, N, d, n, null, N));
            Assert.Equal(-1, SnapshotDelta.Encode(a, N, b, -1, d));
            Assert.Equal(-1, SnapshotDelta.Encode(null, 5, b, N, d));
            Assert.Equal(-1, SnapshotDelta.MaxEncodedSize(-1));
            Assert.Equal(-1, SnapshotDelta.MaxEncodedSize(int.MaxValue));
            Assert.Equal(N, SnapshotDelta.Decode(a, N, d, n, back, N));
            Assert.True(Same(back, b, N));

            for (int round = 0; round < 4000; round++)
            {
                int len = SnapshotDelta.HeaderBytes + (int)(Next(ref seed) % 300);
                Buffer.MemoryCopy(d, bad, SnapshotDelta.HeaderBytes, SnapshotDelta.HeaderBytes);
                int claim = (int)(Next(ref seed) % (N + 1));
                *(int*)(bad + 4) = claim;
                for (int i = SnapshotDelta.HeaderBytes; i < len; i++) bad[i] = (byte)(Next(ref seed) % 4 == 0 ? Next(ref seed) : Next(ref seed) % 3);
                new Span<byte>(back, N + 64).Fill(0xEE);
                Assert.Equal(-1, SnapshotDelta.Decode(a, N, bad, len, back, claim));
                Assert.Equal(-1, SnapshotDelta.DecodeScalar(a, N, bad, len, back, claim));
                for (int j = claim; j < N + 64; j++) Assert.Equal(0xEE, back[j]);
            }
        }
        finally
        {
            NativeMemory.Free(a);
            NativeMemory.Free(b);
            NativeMemory.Free(back);
            NativeMemory.Free(other);
            NativeMemory.Free(d);
            NativeMemory.Free(bad);
        }
    }

    [Fact]
    public void WorldDeltasRestoreAndResimulateBitForBit()
    {
        var w = SnapshotTests.Pile(300, 4);
        var client = SnapshotTests.Pile(10, 4);
        byte* t0 = null, t1 = null, t10 = null, scratch = null, back = null, delta = null;
        try
        {
            for (int i = 0; i < 40; i++) w.Step();
            int room = 2 * w.SnapshotSize;
            int cap = SnapshotDelta.MaxEncodedSize(room);
            t0 = Alloc(room);
            t1 = Alloc(room);
            t10 = Alloc(room);
            scratch = Alloc(room);
            back = Alloc(room);
            delta = Alloc(cap);
            int s0 = w.SnapshotSize;
            w.Capture(t0);
            w.Step();
            int s1 = w.SnapshotSize;
            w.Capture(t1);
            ulong d1 = w.Digest();
            for (int i = 0; i < 9; i++) w.Step();
            int s10 = w.SnapshotSize;
            w.Capture(t10);
            ulong d10 = w.Digest();
            var future = new ulong[30];
            for (int i = 0; i < future.Length; i++)
            {
                w.Step();
                future[i] = w.Digest();
            }

            int n1 = SnapshotDelta.Encode(t0, s0, t1, s1, delta);
            Assert.True(n1 < s1 / 2, n1 + " of " + s1);
            Assert.Equal(s1, SnapshotDelta.Decode(t0, s0, delta, n1, back, room));
            Assert.True(Same(back, t1, s1));
            client.Restore(back);
            Assert.Equal(d1, client.Digest());

            int n10 = SnapshotDelta.Encode(t0, s0, t10, s10, delta);
            Assert.True(n10 < s10, n10 + " of " + s10);
            Assert.Equal(s10, SnapshotDelta.DecodeScalar(t0, s0, delta, n10, back, room));
            Assert.True(Same(back, t10, s10));

            client.Restore(t0);
            Assert.Equal(s10, client.RestoreDelta(t0, s0, delta, n10, scratch, room));
            Assert.Equal(d10, client.Digest());
            for (int i = 0; i < future.Length; i++)
            {
                client.Step(i % 2 == 0 ? 1 : 4);
                Assert.Equal(future[i], client.Digest());
            }

            int nFull = SnapshotDelta.Encode(null, 0, t10, s10, delta);
            Assert.True(nFull < SnapshotDelta.MaxEncodedSize(s10));
            Assert.Equal(s10, client.RestoreDelta(null, 0, delta, nFull, scratch, room));
            Assert.Equal(d10, client.Digest());

            w.Restore(t10);
            int nw = w.CaptureDelta(t0, s0, scratch, delta);
            Assert.Equal(n10, nw);
            Assert.Equal(-1, client.RestoreDelta(t1, s0, delta, nw, scratch, room));
            Assert.Equal(-1, client.RestoreDelta(t0, s0, delta, nw, scratch, s10 - 1));
            Assert.Equal(d10, client.Digest());
            delta[nw - 1] ^= 0x80;
            Assert.Equal(-1, client.RestoreDelta(t0, s0, delta, nw, scratch, room));
        }
        finally
        {
            NativeMemory.Free(t0);
            NativeMemory.Free(t1);
            NativeMemory.Free(t10);
            NativeMemory.Free(scratch);
            NativeMemory.Free(back);
            NativeMemory.Free(delta);
            client.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void SpawningAndRemovingBodiesStillGivesASmallExactDelta()
    {
        var w = SnapshotTests.Pile(200, 2);
        var client = SnapshotTests.Pile(3, 0);
        byte* a = null, b = null, back = null, d = null, d2 = null;
        try
        {
            for (int i = 0; i < 60; i++) w.Step();
            int room = 3 * w.SnapshotSize;
            a = Alloc(room);
            b = Alloc(room);
            back = Alloc(room);
            d = Alloc(SnapshotDelta.MaxEncodedSize(room));
            d2 = Alloc(SnapshotDelta.MaxEncodedSize(room));
            int sa = w.SnapshotSize;
            w.Capture(a);
            for (int i = 0; i < 5; i++) w.AddDynamic(2, new Pose(Q.Identity, new V3(i * 1.5f - 3f, 12f, 0f)), 1f, Filter.Default);
            w.Remove(40);
            w.AddJoint(Joint.Ball(w.BodyCount - 1, new V3(0.6f, 0f, 0f), w.BodyCount - 2, new V3(-0.6f, 0f, 0f)));
            w.Step();
            int sb = w.SnapshotSize;
            w.Capture(b);
            ulong digest = w.Digest();
            int n = SnapshotDelta.Encode(a, sa, b, sb, d);
            Assert.True(n * 5 < sb * 2, n + " of " + sb);
            Assert.Equal(n, SnapshotDelta.EncodeScalar(a, sa, b, sb, d2));
            Assert.True(Same(d, d2, n));
            Assert.Equal(sb, client.RestoreDelta(a, sa, d, n, back, room));
            Assert.True(Same(back, b, sb));
            Assert.Equal(digest, client.Digest());
            for (int i = 0; i < 20; i++)
            {
                w.Step();
                client.Step();
                Assert.Equal(w.Digest(), client.Digest());
            }
        }
        finally
        {
            NativeMemory.Free(a);
            NativeMemory.Free(b);
            NativeMemory.Free(back);
            NativeMemory.Free(d);
            NativeMemory.Free(d2);
            client.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void ASettledPileOneTickApartCompressesHard()
    {
        var w = SnapshotTests.Pile(144, 0);
        byte* a = null, b = null, d = null;
        try
        {
            for (int i = 0; i < 400; i++) w.Step();
            int room = 2 * w.SnapshotSize;
            a = Alloc(2 * room);
            b = Alloc(room);
            d = Alloc(SnapshotDelta.MaxEncodedSize(room));
            int sa = w.SnapshotSize;
            w.Capture(a);
            w.Step();
            int sb = w.SnapshotSize;
            w.Capture(b);
            int n = SnapshotDelta.Encode(a, sa, b, sb, d);
            Assert.True(n * 20 < sb, n + " of " + sb);
            Assert.Equal(-1, SnapshotDelta.Decode(a, sa, d, n, a, room));
            Assert.Equal(sb, SnapshotDelta.Decode(a, sa, d, n, a + room, room));
            Assert.True(Same(a + room, b, sb));
        }
        finally
        {
            NativeMemory.Free(a);
            NativeMemory.Free(b);
            NativeMemory.Free(d);
            w.Dispose();
        }
    }

    [Fact]
    public void BoundedCaptureDeltaRefusesBuffersSizedBeforeTheWorldGrew()
    {
        var w = SnapshotTests.Pile(120, 0);
        byte* a = null, scratch = null, d = null, exact = null;
        try
        {
            int fresh = w.SnapshotSize;
            a = Alloc(fresh);
            w.Capture(a);
            for (int i = 0; i < 60; i++) w.Step();
            int grown = w.SnapshotSize;
            Assert.True(grown > fresh, grown + " vs " + fresh);
            int small = fresh;
            int big = SnapshotDelta.MaxEncodedSize(grown);
            scratch = Alloc(grown + 64);
            d = Alloc(big + 64);
            exact = Alloc(big);
            for (int i = 0; i < grown + 64; i++) scratch[i] = 0xA5;
            for (int i = 0; i < big + 64; i++) d[i] = 0x5A;
            Assert.Equal(-1, w.CaptureDelta(a, fresh, scratch, small, d, big));
            Assert.Equal(-1, w.CaptureDelta(a, fresh, scratch, grown, d, big - 1));
            Assert.Equal(-1, w.CaptureDelta(a, fresh, null, grown, d, big));
            Assert.Equal(-1, w.CaptureDelta(a, fresh, scratch, grown, null, big));
            for (int i = 0; i < grown + 64; i++) Assert.Equal(0xA5, scratch[i]);
            for (int i = 0; i < big + 64; i++) Assert.Equal(0x5A, d[i]);
            int n = w.CaptureDelta(a, fresh, scratch, grown, d, big);
            int m = w.CaptureDelta(a, fresh, scratch, exact);
            Assert.True(n > 0);
            Assert.Equal(m, n);
            Assert.True(Same(d, exact, n));
            for (int i = grown; i < grown + 64; i++) Assert.Equal(0xA5, scratch[i]);
            for (int i = big; i < big + 64; i++) Assert.Equal(0x5A, d[i]);
            var client = SnapshotTests.Pile(120, 0);
            try
            {
                client.Restore(a);
                Assert.Equal(grown, client.RestoreDelta(a, fresh, d, n, scratch, grown));
                Assert.Equal(w.Digest(), client.Digest());
            }
            finally
            {
                client.Dispose();
            }
        }
        finally
        {
            NativeMemory.Free(a);
            NativeMemory.Free(scratch);
            NativeMemory.Free(d);
            NativeMemory.Free(exact);
            w.Dispose();
        }
    }

    [Fact]
    public void WarmDeltasAllocateNothing()
    {
        var w = SnapshotTests.Pile(120, 0);
        byte* a = null, scratch = null, d = null;
        try
        {
            for (int i = 0; i < 20; i++) w.Step();
            int room = 2 * w.SnapshotSize;
            a = Alloc(room);
            scratch = Alloc(room);
            d = Alloc(SnapshotDelta.MaxEncodedSize(room));
            int sa = w.SnapshotSize;
            w.Capture(a);
            w.Step();
            int size = w.SnapshotSize;
            int n = w.CaptureDelta(a, sa, scratch, d);
            SnapshotDelta.Decode(a, sa, d, n, scratch, room);
            SnapshotDelta.DecodeScalar(a, sa, d, n, scratch, room);
            SnapshotDelta.EncodeScalar(a, sa, scratch, size, d);
            w.RestoreDelta(a, sa, d, n, scratch, room);
            int bad = 0;
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 10; i++)
            {
                n = w.CaptureDelta(a, sa, scratch, d);
                if (w.CaptureDelta(a, sa, scratch, room, d, SnapshotDelta.MaxEncodedSize(room)) != n) bad++;
                if (SnapshotDelta.Decode(a, sa, d, n, scratch, room) != size) bad++;
                if (SnapshotDelta.DecodeScalar(a, sa, d, n, scratch, room) != size) bad++;
                if (SnapshotDelta.EncodeScalar(a, sa, scratch, size, d) != n) bad++;
                if (w.RestoreDelta(a, sa, d, n, scratch, room) != size) bad++;
                if (SnapshotDelta.DecodedLength(d, n) != size) bad++;
                if (SnapshotDelta.MaxEncodedSize(size) < n) bad++;
            }
            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            Assert.Equal(0, bad);
            Assert.Equal(0L, allocated);
        }
        finally
        {
            NativeMemory.Free(a);
            NativeMemory.Free(scratch);
            NativeMemory.Free(d);
            w.Dispose();
        }
    }
}
