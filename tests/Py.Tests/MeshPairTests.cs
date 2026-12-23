using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using Py;
using Xunit;

public unsafe class MeshPairTests
{
    static void Quad(List<V3> v, List<int> idx, V3 a, V3 b, V3 c, V3 d, V3 outward)
    {
        int i = v.Count;
        v.Add(a);
        v.Add(b);
        v.Add(c);
        v.Add(d);
        if (M.Dot(M.Cross(b - a, c - a), outward) >= 0f) idx.AddRange(new[] { i, i + 1, i + 2, i, i + 2, i + 3 });
        else idx.AddRange(new[] { i, i + 2, i + 1, i, i + 3, i + 2 });
    }

    internal static void Box(List<V3> v, List<int> idx, V3 c, V3 h, int split = 1)
    {
        for (int axis = 0; axis < 3; axis++)
        {
            for (int sg = -1; sg <= 1; sg += 2)
            {
                int u = (axis + 1) % 3, w = (axis + 2) % 3;
                var n = default(V3);
                n[axis] = sg;
                for (int i = 0; i < split; i++)
                {
                    for (int j = 0; j < split; j++)
                    {
                        float u0 = -1f + 2f * i / split, u1 = -1f + 2f * (i + 1) / split, w0 = -1f + 2f * j / split, w1 = -1f + 2f * (j + 1) / split;
                        Quad(v, idx, P(c, h, axis, sg, u, u0, w, w0), P(c, h, axis, sg, u, u1, w, w0), P(c, h, axis, sg, u, u1, w, w1), P(c, h, axis, sg, u, u0, w, w1), n);
                    }
                }
            }
        }
    }

    static V3 P(V3 c, V3 h, int axis, float sg, int u, float fu, int w, float fw)
    {
        var p = default(V3);
        p[axis] = sg * h[axis];
        p[u] = fu * h[u];
        p[w] = fw * h[w];
        return c + p;
    }

    internal static int BoxMesh(ref World w, V3 h, int split = 1)
    {
        var v = new List<V3>();
        var idx = new List<int>();
        Box(v, idx, V3.Zero, h, split);
        return w.Shapes.AddClosedMesh(v.ToArray(), idx.ToArray());
    }

    internal static int Floor(ref World w, int cells, float size)
    {
        var v = new List<V3>();
        var idx = new List<int>();
        for (int z = 0; z <= cells; z++)
            for (int x = 0; x <= cells; x++) v.Add(new V3(x * size - cells * size * 0.5f, 0f, z * size - cells * size * 0.5f));
        for (int z = 0; z < cells; z++)
        {
            for (int x = 0; x < cells; x++)
            {
                int a = z * (cells + 1) + x, b = a + 1, c = a + cells + 1, d = c + 1;
                idx.AddRange(new[] { a, c, d, a, d, b });
            }
        }
        return w.Shapes.AddMesh(v.ToArray(), idx.ToArray());
    }

    static int Pi(ref World w)
    {
        var v = new List<V3>();
        var idx = new List<int>();
        Box(v, idx, new V3(0f, 0.9f, 0f), new V3(1f, 0.1f, 0.3f));
        Box(v, idx, new V3(-0.8f, 0.4f, 0f), new V3(0.1f, 0.4f, 0.3f));
        Box(v, idx, new V3(0.8f, 0.4f, 0f), new V3(0.1f, 0.4f, 0.3f));
        return w.Shapes.AddClosedMesh(v.ToArray(), idx.ToArray());
    }

    static float Run(ref World w, int body, int ticks, float floorY)
    {
        float lowest = float.MaxValue;
        for (int i = 0; i < ticks; i++)
        {
            w.Step();
            lowest = MathF.Min(lowest, w.Bodies[body].Pose.pos.y);
            Assert.True(float.IsFinite(w.Bodies[body].Pose.pos.y));
            Assert.True(w.Bodies[body].Pose.pos.y > floorY, $"tick {i} y {w.Bodies[body].Pose.pos.y}");
        }
        return lowest;
    }

    [Fact]
    public void ClosedMeshMassMatchesTheBox()
    {
        var w = World.Create();
        try
        {
            var h = new V3(0.5f, 0.3f, 0.4f);
            int mesh = BoxMesh(ref w, h);
            int box = w.Shapes.AddBox(V3.Zero, h, Q.Identity);
            var mm = w.Shapes[mesh].Mass;
            var bm = w.Shapes[box].Mass;
            Assert.Equal(bm.Volume, mm.Volume, 4);
            Assert.True(M.Length(mm.InertiaFrame.pos) < 1e-5f);
            var a = mm.InertiaFrame.rot * new V3(1f, 0f, 0f);
            Assert.True(MathF.Abs(a.x) > 0.9999f);
            Assert.Equal(bm.InertiaTensor.x, mm.InertiaTensor.x, 4);
            Assert.Equal(bm.InertiaTensor.y, mm.InertiaTensor.y, 4);
            Assert.Equal(bm.InertiaTensor.z, mm.InertiaTensor.z, 4);
            Assert.True(MathF.Abs(mm.AngularExpansion - M.Length(h)) < 1e-4f);
            var same = w.Shapes.MeshMass(mesh);
            Assert.Equal(mm.Volume, same.Volume);
            Assert.Equal(mm.InertiaTensor, same.InertiaTensor);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void InwardWoundClosedMeshIsTurnedOutward()
    {
        var w = World.Create();
        try
        {
            var v = new List<V3>();
            var idx = new List<int>();
            Box(v, idx, new V3(1f, 2f, 3f), new V3(0.5f));
            var flipped = new int[idx.Count];
            for (int i = 0; i < idx.Count; i += 3)
            {
                flipped[i] = idx[i];
                flipped[i + 1] = idx[i + 2];
                flipped[i + 2] = idx[i + 1];
            }
            var surfaces = new ushort[flipped.Length / 3];
            for (int i = 0; i < surfaces.Length; i++) surfaces[i] = w.AddMaterial(Material.Default);
            int mesh = w.Shapes.AddClosedMesh(v.ToArray(), flipped, surfaces);
            ref var s = ref w.Shapes[mesh];
            Assert.Equal(1f, s.Mass.Volume, 4);
            Assert.True(M.Distance(s.Mass.InertiaFrame.pos, new V3(1f, 2f, 3f)) < 1e-5f);
            for (int t = 0; t < s.Count2; t++)
            {
                var tri = w.Shapes.Triangles[s.Data2 + t];
                Assert.Equal(surfaces[t], tri.Material);
                var a = w.Shapes.Vertices[tri.I0];
                var n = M.Cross(w.Shapes.Vertices[tri.I1] - a, w.Shapes.Vertices[tri.I2] - a);
                Assert.True(M.Dot(n, (a + w.Shapes.Vertices[tri.I1] + w.Shapes.Vertices[tri.I2]) / 3f - new V3(1f, 2f, 3f)) > 0f);
            }
            var open = w.Shapes.AddMesh(new[] { V3.Zero, new V3(1f, 0f, 0f), new V3(0f, 0f, 1f) }, new[] { 0, 2, 1 });
            Assert.Equal(0f, w.Shapes.MeshMass(open).Volume);
        }
        finally
        {
            w.Dispose();
        }
    }

    static float RestHeight(bool mesh, bool persist, Q rot)
    {
        var w = World.Create();
        try
        {
            w.Solver.PersistentContacts = persist;
            int floor = Floor(ref w, 32, 1f);
            w.AddStatic(floor, Pose.Identity, Filter.Default);
            int shape = mesh ? BoxMesh(ref w, new V3(0.5f)) : w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int b = w.AddDynamic(shape, new Pose(rot, new V3(0.3f, 1.2f, -0.2f)), 1f, Filter.Default);
            Run(ref w, b, 240, 0.4f);
            Assert.True(M.Length(w.Motions[b].Linear) < 0.02f);
            Assert.True(M.Length(w.Motions[b].Angular) < 0.05f);
            return w.Bodies[b].Pose.pos.y;
        }
        finally
        {
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void MeshBoxRestsOnMeshFloorLikeTheConvexBox(bool persist)
    {
        float convex = RestHeight(false, persist, Q.Identity);
        float mesh = RestHeight(true, persist, Q.Identity);
        Assert.True(MathF.Abs(mesh - convex) < 0.002f, $"mesh {mesh} convex {convex}");
        Assert.True(MathF.Abs(mesh - 0.5f) < 0.01f);
    }

    [Fact]
    public void TumblingMeshBoxSettlesOnAFace()
    {
        float y = RestHeight(true, false, M.Normalize(M.EulerXyz(new V3(0.7f, 0.3f, 1.1f))));
        Assert.True(MathF.Abs(y - 0.5f) < 0.01f, $"y {y}");
    }

    [Fact]
    public void FineMeshBoxRestsOnACoarseMesh()
    {
        var w = World.Create();
        try
        {
            int floor = Floor(ref w, 1, 20f);
            w.AddStatic(floor, Pose.Identity, Filter.Default);
            int shape = BoxMesh(ref w, new V3(0.5f), 4);
            Assert.True(w.Shapes[shape].Count2 > w.Shapes[floor].Count2);
            int b = w.AddDynamic(shape, new Pose(Q.Identity, new V3(0f, 1f, 0f)), 1f, Filter.Default);
            Run(ref w, b, 240, 0.4f);
            Assert.True(MathF.Abs(w.Bodies[b].Pose.pos.y - 0.5f) < 0.01f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void ConcaveMeshStraddlesABumpOnAHeightfield()
    {
        var w = World.Create();
        try
        {
            const int n = 33;
            const float cell = 0.25f;
            var h = new float[n * n];
            for (int z = 0; z < n; z++)
            {
                for (int x = 0; x < n; x++)
                {
                    float px = x * cell - 4f, pz = z * cell - 4f;
                    float r = MathF.Sqrt(px * px + pz * pz * 0.1f);
                    h[z * n + x] = MathF.Max(0f, 0.5f * (1f - r / 0.5f));
                }
            }
            int field = w.Shapes.AddHeightfield(h, n, n, new V3(cell, 1f, cell));
            w.AddStatic(field, new Pose(Q.Identity, new V3(-4f, 0f, -4f)), Filter.Default);
            int pi = Pi(ref w);
            int b = w.AddDynamic(pi, new Pose(Q.Identity, new V3(0f, 0.3f, 0f)), 2f, Filter.Default);
            Run(ref w, b, 300, -0.05f);
            var p = w.Bodies[b].Pose;
            Assert.True(MathF.Abs(p.pos.y) < 0.01f, $"y {p.pos.y}");
            Assert.True(MathF.Abs(p.pos.x) < 0.05f);
            Assert.True((p.rot * V3.Up).y > 0.999f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void TwoMeshBoxesStack()
    {
        var w = World.Create();
        try
        {
            int floor = Floor(ref w, 32, 1f);
            w.AddStatic(floor, Pose.Identity, Filter.Default);
            int shape = BoxMesh(ref w, new V3(0.5f));
            int a = w.AddDynamic(shape, new Pose(Q.Identity, new V3(0.2f, 0.55f, 0.1f)), 1f, Filter.Default);
            int b = w.AddDynamic(shape, new Pose(Q.Identity, new V3(0.3f, 1.65f, 0.15f)), 1f, Filter.Default);
            for (int i = 0; i < 300; i++) w.Step();
            Assert.True(MathF.Abs(w.Bodies[a].Pose.pos.y - 0.5f) < 0.01f, $"a {w.Bodies[a].Pose.pos.y}");
            Assert.True(MathF.Abs(w.Bodies[b].Pose.pos.y - 1.5f) < 0.02f, $"b {w.Bodies[b].Pose.pos.y}");
            Assert.True(MathF.Abs(w.Bodies[b].Pose.pos.x - 0.3f) < 0.05f);
            Assert.True(M.Length(w.Motions[b].Linear) < 0.02f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CompoundOfMeshesRests(bool meshFloor)
    {
        var w = World.Create();
        try
        {
            int floor = meshFloor ? Floor(ref w, 32, 1f) : w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(20f, 0.5f, 20f), Q.Identity);
            w.AddStatic(floor, Pose.Identity, Filter.Default);
            int cube = BoxMesh(ref w, new V3(0.5f));
            var kids = new[]
            {
                new ChildShape { Local = new Pose(Q.Identity, new V3(-0.6f, 0f, 0f)), Shape = cube },
                new ChildShape { Local = new Pose(Q.Identity, new V3(0.6f, 0f, 0f)), Shape = cube }
            };
            int pair = w.Shapes.AddCompound(kids);
            Assert.Equal(2f, w.Shapes[pair].Mass.Volume, 4);
            int b = w.AddDynamic(pair, new Pose(Q.Identity, new V3(0f, 1.2f, 0f)), 2f, Filter.Default);
            Run(ref w, b, 240, 0.4f);
            Assert.True(MathF.Abs(w.Bodies[b].Pose.pos.y - 0.5f) < 0.01f, $"y {w.Bodies[b].Pose.pos.y}");
            Assert.True(M.Length(w.Motions[b].Linear) < 0.02f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void ConvexRestsOnACompoundWithAMeshChild()
    {
        var w = World.Create();
        try
        {
            int floor = Floor(ref w, 16, 1f);
            var kids = new[] { new ChildShape { Local = new Pose(Q.Identity, new V3(0f, 1f, 0f)), Shape = floor } };
            int stage = w.Shapes.AddCompound(kids);
            w.AddStatic(stage, Pose.Identity, Filter.Default);
            int ball = w.Shapes.AddSphere(V3.Zero, 0.4f);
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.3f), Q.Identity);
            int s = w.AddDynamic(ball, new Pose(Q.Identity, new V3(0.2f, 2.5f, 0.3f)), 1f, Filter.Default);
            int c = w.AddDynamic(box, new Pose(Q.Identity, new V3(-2.2f, 2.5f, 1.3f)), 1f, Filter.Default);
            for (int i = 0; i < 240; i++) w.Step();
            Assert.True(MathF.Abs(w.Bodies[s].Pose.pos.y - 1.4f) < 0.01f, $"ball {w.Bodies[s].Pose.pos.y}");
            Assert.True(MathF.Abs(w.Bodies[c].Pose.pos.y - 1.3f) < 0.01f, $"box {w.Bodies[c].Pose.pos.y}");
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void MeshPairIsSymmetricAndEmptyWhenApart()
    {
        var w = World.Create();
        var output = new Buf<Manifold>(16);
        var scratch = new Buf<V3>(16);
        try
        {
            int floor = Floor(ref w, 8, 1f);
            int cube = BoxMesh(ref w, new V3(0.5f));
            var pf = Pose.Identity;
            var pc = new Pose(M.Normalize(M.EulerXyz(new V3(0.02f, 0.3f, 0.01f))), new V3(0.25f, 0.49f, 0.1f));
            Contacts.MeshPair(w.Shapes, cube, pc, floor, pf, 0.02f, ref output, ref scratch);
            Assert.True(output.Length >= 1);
            int count = output.Length;
            var ab = new Manifold[count];
            for (int i = 0; i < count; i++) ab[i] = output[i];
            Assert.True(ab[0].Normal.y > 0.99f);
            Assert.True(ab[0].Count >= 3);
            output.Clear();
            Contacts.MeshPair(w.Shapes, floor, pf, cube, pc, 0.02f, ref output, ref scratch);
            Assert.Equal(count, output.Length);
            for (int i = 0; i < count; i++)
            {
                Assert.Equal(-ab[i].Normal.y, output[i].Normal.y, 5);
                Assert.Equal(ab[i].Count, output[i].Count);
            }
            output.Clear();
            Contacts.Collide(w.Shapes, cube, pc, floor, pf, 0.02f, ref output, ref scratch);
            Assert.Equal(count, output.Length);
            output.Clear();
            Contacts.MeshPair(w.Shapes, cube, new Pose(Q.Identity, new V3(0f, 0.6f, 0f)), floor, pf, 0.02f, ref output, ref scratch);
            Assert.Equal(0, output.Length);
            Assert.Equal(0, scratch.Length);
        }
        finally
        {
            output.Dispose();
            scratch.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void HeightfieldAgainstMeshFlipsWithTheOrder()
    {
        var w = World.Create();
        var output = new Buf<Manifold>(16);
        var scratch = new Buf<V3>(16);
        try
        {
            var h = new float[9 * 9];
            for (int i = 0; i < h.Length; i++) h[i] = 0.02f * (i % 3);
            int field = w.Shapes.AddHeightfield(h, 9, 9, new V3(0.5f, 1f, 0.5f));
            int cube = BoxMesh(ref w, new V3(0.4f));
            var pf = new Pose(Q.Identity, new V3(-2f, 0f, -2f));
            var pc = new Pose(M.Normalize(M.EulerXyz(new V3(0f, 0.5f, 0f))), new V3(0.1f, 0.43f, 0.2f));
            Contacts.Collide(w.Shapes, cube, pc, field, pf, 0.03f, ref output, ref scratch);
            int count = output.Length;
            Assert.True(count >= 1);
            var ab = new Manifold[count];
            for (int i = 0; i < count; i++) ab[i] = output[i];
            Assert.True(ab[0].Normal.y > 0.95f);
            output.Clear();
            Contacts.Collide(w.Shapes, field, pf, cube, pc, 0.03f, ref output, ref scratch);
            Assert.Equal(count, output.Length);
            for (int i = 0; i < count; i++)
            {
                Assert.Equal(-ab[i].Normal.x, output[i].Normal.x);
                Assert.Equal(-ab[i].Normal.y, output[i].Normal.y);
                Assert.Equal(ab[i].KeyA, output[i].KeyB);
                Assert.Equal(ab[i].KeyB, output[i].KeyA);
            }
            output.Clear();
            Contacts.Collide(w.Shapes, field, pf, field, pf, 0.03f, ref output, ref scratch);
            Assert.Equal(0, output.Length);
        }
        finally
        {
            output.Dispose();
            scratch.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void LargeFineMeshRestsFlatAndRepeats()
    {
        var w = World.Create();
        var output = new Buf<Manifold>(16);
        var scratch = new Buf<V3>(16);
        try
        {
            int floor = Floor(ref w, 40, 0.1f);
            w.AddStatic(floor, Pose.Identity, Filter.Default);
            int slab = BoxMesh(ref w, new V3(1f, 0.1f, 1f), 12);
            var pose = new Pose(Q.Identity, new V3(0.03f, 0.099f, -0.02f));
            Contacts.MeshPair(w.Shapes, slab, pose, floor, Pose.Identity, 0.02f, ref output, ref scratch);
            int count = output.Length;
            Assert.True(count >= 1 && count <= Contacts.MeshPairBatch);
            var first = new Manifold[count];
            for (int i = 0; i < count; i++) first[i] = output[i];
            output.Clear();
            Contacts.MeshPair(w.Shapes, slab, pose, floor, Pose.Identity, 0.02f, ref output, ref scratch);
            Assert.Equal(count, output.Length);
            for (int i = 0; i < count; i++)
            {
                Assert.Equal(first[i].Normal, output[i].Normal);
                Assert.Equal(first[i].Count, output[i].Count);
                for (int k = 0; k < first[i].Count; k++)
                {
                    Assert.Equal(Contacts.Get(first[i], k).Position, Contacts.Get(output[i], k).Position);
                    Assert.Equal(Contacts.Get(first[i], k).Distance, Contacts.Get(output[i], k).Distance);
                    Assert.Equal(Contacts.Get(first[i], k).Feature, Contacts.Get(output[i], k).Feature);
                }
            }
            var spread = Aabb.Empty;
            for (int i = 0; i < count; i++)
                for (int k = 0; k < first[i].Count; k++) spread.Include(Contacts.Get(first[i], k).Position);
            Assert.True(spread.Extents.x > 1.8f && spread.Extents.z > 1.8f);
            int b = w.AddDynamic(slab, new Pose(Q.Identity, new V3(0.03f, 0.3f, -0.02f)), 5f, Filter.Default);
            Run(ref w, b, 180, 0.05f);
            Assert.True(MathF.Abs(w.Bodies[b].Pose.pos.y - 0.1f) < 0.005f, $"y {w.Bodies[b].Pose.pos.y}");
            Assert.True((w.Bodies[b].Pose.rot * V3.Up).y > 0.9999f);
        }
        finally
        {
            output.Dispose();
            scratch.Dispose();
            w.Dispose();
        }
    }

    static World Scene()
    {
        var w = World.Create(512);
        int floor = Floor(ref w, 32, 1f);
        w.AddStatic(floor, Pose.Identity, Filter.Default);
        int cube = BoxMesh(ref w, new V3(0.4f));
        int ball = w.Shapes.AddSphere(V3.Zero, 0.3f);
        var kids = new[]
        {
            new ChildShape { Local = new Pose(Q.Identity, new V3(-0.45f, 0f, 0f)), Shape = cube },
            new ChildShape { Local = new Pose(Q.Identity, new V3(0.45f, 0f, 0f)), Shape = cube }
        };
        int pair = w.Shapes.AddCompound(kids);
        var shapes = new[] { cube, cube, ball, pair };
        ulong s = 0x1234567ul;
        for (int i = 0; i < 60; i++)
        {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            float j = (s >> 40) * (1f / 16777216f);
            var pos = new V3((i % 6) * 1.1f - 3f + j * 0.2f, 0.6f + (i / 6) * 1.0f, ((i / 3) % 2) * 1.1f - 0.5f);
            w.AddDynamic(shapes[i % shapes.Length], new Pose(M.Normalize(M.EulerXyz(new V3(j, j * 2f, -j))), pos), 1f, Filter.Default);
        }
        return w;
    }

    [Fact]
    public void OneAndFourWorkersGiveTheSameDigest()
    {
        var a = Scene();
        var b = Scene();
        try
        {
            for (int i = 0; i < 120; i++)
            {
                a.Step(1);
                b.Step(4);
                Assert.Equal(a.Digest(), b.Digest());
            }
        }
        finally
        {
            a.Dispose();
            b.Dispose();
        }
    }

    [Fact]
    public void CaptureRestoreResimulatesBitForBit()
    {
        var w = Scene();
        var fresh = Scene();
        byte* snap = null;
        try
        {
            for (int i = 0; i < 40; i++) w.Step();
            snap = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
            w.Capture(snap);
            for (int i = 0; i < 60; i++) w.Step();
            ulong expect = w.Digest();
            w.Restore(snap);
            for (int i = 0; i < 60; i++) w.Step();
            Assert.Equal(expect, w.Digest());
            fresh.Restore(snap);
            for (int i = 0; i < 60; i++) fresh.Step();
            Assert.Equal(expect, fresh.Digest());
        }
        finally
        {
            if (snap != null) NativeMemory.Free(snap);
            w.Dispose();
            fresh.Dispose();
        }
    }

    [Fact]
    public void WarmMeshStepsAllocateNothing()
    {
        var w = Scene();
        try
        {
            for (int i = 0; i < 60; i++) w.Step();
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 30; i++) w.Step();
            long after = GC.GetAllocatedBytesForCurrentThread();
            Assert.Equal(0L, after - before);
            w.Solver.PersistentContacts = true;
            for (int i = 0; i < 10; i++) w.Step();
            before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 30; i++) w.Step();
            after = GC.GetAllocatedBytesForCurrentThread();
            Assert.Equal(0L, after - before);
        }
        finally
        {
            w.Dispose();
        }
    }
}
