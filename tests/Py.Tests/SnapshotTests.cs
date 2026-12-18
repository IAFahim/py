using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class SnapshotTests
{
    static ulong Next(ref ulong s)
    {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return s;
    }

    static void Fill(byte* p, long n, ulong seed)
    {
        for (long i = 0; i < n; i++) p[i] = (byte)(Next(ref seed) >> 32);
    }

    [Fact]
    public void HashHasAFixedDefinition()
    {
        var p = (byte*)NativeMemory.Alloc(1000);
        try
        {
            for (int i = 0; i < 1000; i++) p[i] = (byte)(i * 31 + 7);
            Assert.Equal(0x5BC8F03B2EAE8262UL, PyHash.Of(p, 1000));
            Assert.Equal(0x574866067B6489E1UL, PyHash.Of(p, 0));
            Assert.Equal(0xFF82A7BB136484CDUL, PyHash.Of(p, 63));
        }
        finally
        {
            NativeMemory.Free(p);
        }
    }

    [Fact]
    public void HashSeesEveryBitAndTheOrderOfBlocks()
    {
        var p = (byte*)NativeMemory.Alloc(256);
        try
        {
            Fill(p, 256, 0x1234ul);
            ulong h = PyHash.Of(p, 256);
            for (int bit = 0; bit < 256 * 8; bit++)
            {
                p[bit >> 3] ^= (byte)(1 << (bit & 7));
                Assert.NotEqual(h, PyHash.Of(p, 256));
                p[bit >> 3] ^= (byte)(1 << (bit & 7));
            }
            for (int i = 0; i < 64; i++) (p[i], p[64 + i]) = (p[64 + i], p[i]);
            Assert.NotEqual(h, PyHash.Of(p, 256));
            Assert.NotEqual(PyHash.Of(p, 200), PyHash.Of(p, 201));
        }
        finally
        {
            NativeMemory.Free(p);
        }
    }

#if !PY_NETSTANDARD
    [Fact]
    public void HashPathsMatchScalarBitForBit()
    {
        const int Max = 64 * 300;
        var p = (byte*)NativeMemory.Alloc(Max);
        var start = stackalloc ulong[8];
        var reference = stackalloc ulong[8];
        var got = stackalloc ulong[8];
        int checkedPaths = 0;
        try
        {
            ulong seed = 0xFEEDul;
            for (int round = 0; round < 200; round++)
            {
                long blocks = (long)(Next(ref seed) % 300);
                ulong first = round % 3 == 0 ? Next(ref seed) : Next(ref seed) % 100000;
                Fill(p, blocks * 64, Next(ref seed));
                for (int j = 0; j < 8; j++) start[j] = reference[j] = Next(ref seed);
                PyHash.BlocksScalar(reference, p, blocks, first);
                for (int path = 0; path < 4; path++)
                {
                    for (int j = 0; j < 8; j++) got[j] = start[j];
                    if (path == 0 && System.Runtime.Intrinsics.X86.Avx512F.IsSupported) PyHash.Blocks512(got, p, blocks, first);
                    else if (path == 1 && System.Runtime.Intrinsics.X86.Avx2.IsSupported) PyHash.Blocks256(got, p, blocks, first);
                    else if (path == 2 && System.Runtime.Intrinsics.X86.Sse2.IsSupported) PyHash.Blocks128(got, p, blocks, first);
                    else if (path == 3 && System.Runtime.Intrinsics.Arm.AdvSimd.IsSupported) PyHash.BlocksNeon(got, p, blocks, first);
                    else continue;
                    checkedPaths++;
                    for (int j = 0; j < 8; j++) Assert.Equal(reference[j], got[j]);
                }
            }
            Assert.True(checkedPaths > 0 || !System.Runtime.Intrinsics.Vector128.IsHardwareAccelerated);
        }
        finally
        {
            NativeMemory.Free(p);
        }
    }
#endif

    [Fact]
    public void BlocksSplitAnywhereSumToTheWhole()
    {
        var p = (byte*)NativeMemory.Alloc(64 * 100);
        var whole = stackalloc ulong[8];
        var parts = stackalloc ulong[8];
        var part = stackalloc ulong[8];
        try
        {
            Fill(p, 64 * 100, 0x5151ul);
            PyHash.Start(whole);
            PyHash.Blocks(whole, p, 100, 7);
            for (int cut = 0; cut <= 100; cut += 9)
            {
                PyHash.Start(parts);
                for (int j = 0; j < 8; j++) part[j] = 0;
                PyHash.Blocks(part, p, cut, 7);
                for (int j = 0; j < 8; j++) parts[j] += part[j];
                for (int j = 0; j < 8; j++) part[j] = 0;
                PyHash.Blocks(part, p + cut * 64, 100 - cut, 7 + (ulong)cut);
                for (int j = 0; j < 8; j++) parts[j] += part[j];
                for (int j = 0; j < 8; j++) Assert.Equal(whole[j], parts[j]);
            }
        }
        finally
        {
            NativeMemory.Free(p);
        }
    }

    internal static World Pile(int count, int extraStatics)
    {
        var w = World.Create(count + 16);
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(40f, 0.5f, 40f), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        w.Shapes.AddSphere(V3.Zero, 0.4f);
        int post = w.Shapes.AddBox(V3.Zero, new V3(0.3f, 2f, 0.3f), Q.Identity);
        for (int i = 0; i < extraStatics; i++) w.AddStatic(post, new Pose(Q.Identity, new V3(-20f + i * 1.5f, 2f, 15f)), Filter.Default);
        int side = 6;
        for (int i = 0; i < count; i++)
        {
            int layer = i / (side * side), cell = i % (side * side);
            var pos = new V3((cell % side) * 1.05f - 3f, 0.5f + layer * 1.0f, (cell / side) * 1.05f - 3f);
            int id = w.AddDynamic(box, new Pose(Q.Identity, pos), 1f, Filter.Default);
            if (i % 9 == 4) w.AddJoint(Joint.Ball(id - 1, new V3(0.525f, 0f, 0f), id, new V3(-0.525f, 0f, 0f)));
        }
        return w;
    }

    [Fact]
    public void ParallelCaptureAndDigestMatchSerialBitForBit()
    {
        var w = Pile(150, 7);
        int size = 0;
        byte* a = null, b = null;
        try
        {
            for (int i = 0; i < 40; i++) w.Step();
            size = w.SnapshotSize;
            Assert.Equal(0, size % 64);
            a = (byte*)NativeMemory.Alloc((nuint)size);
            b = (byte*)NativeMemory.Alloc((nuint)size);
            new Span<byte>(a, size).Fill(0xAB);
            w.Capture(a);
            ulong d = w.Digest();
            Assert.Equal(d, PyHash.Of(a, size));
            for (int workers = 1; workers <= 5; workers++)
            {
                new Span<byte>(b, size).Fill((byte)(0x10 + workers));
                w.Capture(b, workers);
                Assert.True(new Span<byte>(a, size).SequenceEqual(new Span<byte>(b, size)));
                Assert.Equal(d, w.Digest(workers));
            }
            w.Step(3);
            Assert.NotEqual(d, w.Digest(3));
            Assert.Equal(w.Digest(), w.Digest(3));
        }
        finally
        {
            NativeMemory.Free(a);
            NativeMemory.Free(b);
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void RestoreUndoesAnEditedStaticBodyAfterARebuild(bool move)
    {
        var w = World.Create(8);
        byte* snap = null;
        try
        {
            int wide = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(10f, 0.5f, 10f), Q.Identity);
            int narrow = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(1f, 0.5f, 1f), Q.Identity);
            int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
            int ground = w.AddStatic(wide, Pose.Identity, Filter.Default);
            int body = w.AddDynamic(ball, new Pose(Q.Identity, new V3(5f, 0.6f, 0f)), 1f, Filter.Default);
            for (int i = 0; i < 30; i++) w.Step();
            snap = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
            w.Capture(snap);
            var digests = new ulong[60];
            for (int i = 0; i < digests.Length; i++)
            {
                w.Step();
                digests[i] = w.Digest();
            }
            ulong before = w.StaticTreeStamp;
            if (move) w.BodyRef(ground).Pose.pos = new V3(-50f, 0f, 0f);
            else w.BodyRef(ground).Shape = narrow;
            w.Wake(body);
            w.RebuildBroadphase();
            ulong edited = w.StaticTreeStamp;
            for (int i = 0; i < 60; i++) w.Step();
            Assert.True(w.BodyRef(body).Pose.pos.y < -1f, "nothing holds the ball after the edit");
            w.Restore(snap);
            for (int i = 0; i < digests.Length; i++)
            {
                w.Step();
                Assert.Equal(digests[i], w.Digest());
            }
            Assert.Equal(before, w.StaticTreeStamp);
            Assert.NotEqual(before, edited);
        }
        finally
        {
            NativeMemory.Free(snap);
            w.Dispose();
        }
    }

    [Fact]
    public void RestoringASleepingPileIntoAnotherWorldResimulatesBitForBit()
    {
        const int settle = 400, run = 200;
        var w = Pile(144, 0);
        var other = Pile(5, 3);
        byte* snap = null;
        try
        {
            for (int i = 0; i < settle; i++) w.Step();
            int asleep = 0;
            for (int i = 0; i < w.Bodies.Length; i++)
                if (w.IsSleeping(i)) asleep++;
            Assert.True(asleep > 120, asleep.ToString());
            int ball = w.AddDynamic(2, new Pose(Q.Identity, new V3(-0.4f, 12f, -0.4f)), 1f, Filter.Default);
            w.Step();
            int size = w.SnapshotSize;
            snap = (byte*)NativeMemory.Alloc((nuint)size);
            w.Capture(snap);
            var digests = new ulong[run];
            for (int i = 0; i < run; i++)
            {
                w.Step();
                digests[i] = w.Digest();
            }
            Assert.True(w.BodyRef(ball).Pose.pos.y > 2f, w.BodyRef(ball).Pose.pos.y.ToString());
            other.Restore(snap);
            for (int i = 0; i < run; i++)
            {
                other.Step();
                Assert.Equal(digests[i], other.Digest());
            }
            w.Restore(snap);
            for (int i = 0; i < run; i++)
            {
                w.Step(2);
                Assert.Equal(digests[i], w.Digest());
            }
        }
        finally
        {
            NativeMemory.Free(snap);
            other.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void RestoreKeepsTheStaticTreeOnlyWhenStaticBodiesAreUnchanged()
    {
        var w = Pile(20, 30);
        var other = Pile(20, 31);
        byte* snap = null;
        try
        {
            w.Step();
            other.Step();
            int size = w.SnapshotSize;
            snap = (byte*)NativeMemory.Alloc((nuint)size);
            w.Capture(snap);
            var ray = new RayInput(new V3(-18.5f, 10f, 15f), new V3(-18.5f, -10f, 15f), Filter.Default);
            Assert.True(w.CastRay(ray, out var before));
            Assert.Equal(2, before.Body);

            w.StaticTree.Nodes.Ptr[0].First = 777;
            w.Restore(snap);
            Assert.Equal(777, w.StaticTree.Nodes.Ptr[0].First);
            w.StaticTree.Nodes.Ptr[0].First = 0;

            w.Remove(2);
            int shape = w.Bodies[3].Shape;
            int reused = w.AddDynamic(shape, new Pose(Q.Identity, new V3(30f, 30f, 30f)), 1f, Filter.Default);
            Assert.Equal(2, reused);
            w.Restore(snap);
            Assert.True(w.CastRay(ray, out var after));
            Assert.Equal(2, after.Body);
            Assert.Equal(before.Fraction, after.Fraction);

            other.StaticTree.Nodes.Ptr[0].First = 777;
            other.Restore(snap);
            Assert.NotEqual(777, other.StaticTree.Nodes.Ptr[0].First);
            var far = new RayInput(new V3(25f, 10f, 15f), new V3(25f, -10f, 15f), Filter.Default);
            Assert.True(other.CastRay(far, out var hit));
            Assert.Equal(0, hit.Body);
            Assert.Equal(w.Digest(), other.Digest());
        }
        finally
        {
            NativeMemory.Free(snap);
            other.Dispose();
            w.Dispose();
        }
    }
}

[Collection(nameof(Alone))]
public unsafe class SnapshotAllocationTests
{
    [Fact]
    public void ParallelSnapshotsAllocateNothing()
    {
        var w = SnapshotTests.Pile(100, 2);
        int size = w.SnapshotSize;
        var buf = (byte*)NativeMemory.Alloc((nuint)size);
        try
        {
            w.Capture(buf, 3);
            w.Digest(3);
            long least = long.MaxValue;
            for (int r = 0; r < 400 && least > 0; r++)
            {
                long before = GC.GetTotalAllocatedBytes(true);
                for (int i = 0; i < 2; i++)
                {
                    w.Capture(buf, 3);
                    w.Digest(3);
                    w.Restore(buf);
                    w.Restore(buf, 3);
                }
                least = Math.Min(least, GC.GetTotalAllocatedBytes(true) - before);
            }
            Assert.Equal(0L, least);
        }
        finally
        {
            NativeMemory.Free(buf);
            w.Dispose();
        }
    }
}

public unsafe class BvhBuildTests
{
    static ulong TreeHash(int n, ulong seed, int mode)
    {
        var bounds = (Aabb*)NativeMemory.Alloc((nuint)(n * sizeof(Aabb)));
        var ids = (int*)NativeMemory.Alloc((nuint)(n * sizeof(int)));
        var t = Bvh.Create(n);
        try
        {
            for (int i = 0; i < n; i++)
            {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                float x = (seed >> 40) * (1f / 16777216f) * 100f - 50f;
                float y = ((seed >> 20) & 0xFFFFF) * (1f / 1048576f) * (mode == 1 ? 0f : 20f);
                float z = (seed & 0xFFFFF) * (1f / 1048576f) * 100f - 50f;
                var c = mode == 2 && i % 3 == 0 ? new V3(1f, 2f, 3f) : new V3(x, y, z);
                var h = new V3(0.2f + (i % 7) * 0.1f, 0.3f, 0.2f + (i % 5) * 0.1f);
                if (mode == 3) h = V3.Zero;
                bounds[i] = new Aabb(c - h, c + h);
                ids[i] = i * 3 + 1;
            }
            t.Build(bounds, ids, n);
            ulong a = PyHash.Of((byte*)t.Nodes.Ptr, (long)t.Nodes.Length * sizeof(TreeNode));
            ulong b = PyHash.Of((byte*)t.Items.Ptr, (long)t.Items.Length * sizeof(int));
            for (int i = 0; i < t.Nodes.Length; i++)
            {
                ref var node = ref t.Nodes.Ptr[i];
                if (node.Count > 0)
                {
                    for (int k = 0; k < node.Count; k++)
                    {
                        int item = (t.Items.Ptr[node.First + k] - 1) / 3;
                        Assert.True(node.Bounds.min.x <= bounds[item].min.x && node.Bounds.max.z >= bounds[item].max.z);
                    }
                }
                else
                {
                    var l = t.Nodes.Ptr[node.Left].Bounds;
                    var r = t.Nodes.Ptr[node.Right].Bounds;
                    Assert.Equal(M.Min(l.min.x, r.min.x), node.Bounds.min.x);
                    Assert.Equal(M.Max(l.max.y, r.max.y), node.Bounds.max.y);
                }
            }
            return PyHash.Mix(a ^ PyHash.Mix(b ^ (ulong)t.Nodes.Length));
        }
        finally
        {
            t.Dispose();
            NativeMemory.Free(bounds);
            NativeMemory.Free(ids);
        }
    }

    [Fact]
    public void TreesHaveTheSameShapeOnEveryPath()
    {
        var got = new ulong[5];
        got[0] = TreeHash(4096, 0x1234ul, 0);
        got[1] = TreeHash(1000, 0x99ul, 1);
        got[2] = TreeHash(777, 0x5ul, 2);
        got[3] = TreeHash(300, 0x77ul, 3);
        got[4] = TreeHash(5, 0x3ul, 0);
        Assert.Equal(new ulong[] { 10431227283573329695UL, 1506844711631480819UL, 15756026153219487565UL, 2905235078270661778UL, 5984160746630007600UL }, got);
    }
}
