using System;
using System.Collections.Generic;
using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    public unsafe class MeshPairBench
    {
        World w;
        World crowd;
        World boxes;
        Buf<Manifold> output;
        Buf<V3> scratch;
        V3[] cubeVerts = Array.Empty<V3>();
        int[] cubeIdx = Array.Empty<int>();
        ShapeStore spare;
        int cube;
        int floor;
        int field;
        int slab;
        int fine;
        Pose onFloor;
        Pose onField;

        static void Quad(List<V3> v, List<int> idx, V3 a, V3 b, V3 c, V3 d)
        {
            int i = v.Count;
            v.Add(a);
            v.Add(b);
            v.Add(c);
            v.Add(d);
            idx.AddRange(new[] { i, i + 1, i + 2, i, i + 2, i + 3 });
        }

        static void Cube(float h, out V3[] verts, out int[] indices)
        {
            var v = new List<V3>();
            var idx = new List<int>();
            for (int axis = 0; axis < 3; axis++)
            {
                for (int sg = -1; sg <= 1; sg += 2)
                {
                    int u = (axis + 1) % 3, t = (axis + 2) % 3;
                    var p = new V3[4];
                    for (int k = 0; k < 4; k++)
                    {
                        var q = default(V3);
                        q[axis] = sg * h;
                        q[u] = (k == 1 || k == 2 ? 1f : -1f) * h;
                        q[t] = (k >= 2 ? 1f : -1f) * h;
                        p[k] = q;
                    }
                    if (sg < 0) Quad(v, idx, p[0], p[3], p[2], p[1]);
                    else Quad(v, idx, p[0], p[1], p[2], p[3]);
                }
            }
            verts = v.ToArray();
            indices = idx.ToArray();
        }

        static void Slab(out V3[] verts, out int[] indices)
        {
            var v = new List<V3>();
            var idx = new List<int>();
            const int n = 12;
            for (int z = 0; z <= n; z++)
                for (int x = 0; x <= n; x++) v.Add(new V3(x * 2f / n - 1f, -0.1f, z * 2f / n - 1f));
            for (int z = 0; z < n; z++)
            {
                for (int x = 0; x < n; x++)
                {
                    int a = z * (n + 1) + x, b = a + 1, c = a + n + 1, d = c + 1;
                    idx.AddRange(new[] { a, d, c, a, b, d });
                }
            }
            int top = v.Count;
            v.Add(new V3(-1f, 0.1f, -1f));
            v.Add(new V3(1f, 0.1f, -1f));
            v.Add(new V3(1f, 0.1f, 1f));
            v.Add(new V3(-1f, 0.1f, 1f));
            idx.AddRange(new[] { top, top + 2, top + 1, top, top + 3, top + 2 });
            verts = v.ToArray();
            indices = idx.ToArray();
        }

        static int Floor(ref ShapeStore s, int cells, float size)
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
            return s.AddMesh(v.ToArray(), idx.ToArray());
        }

        [GlobalSetup]
        public void Setup()
        {
            w = World.Create();
            Cube(0.5f, out cubeVerts, out cubeIdx);
            cube = w.Shapes.AddClosedMesh(cubeVerts, cubeIdx);
            floor = Floor(ref w.Shapes, 32, 1f);
            var h = new float[33 * 33];
            for (int i = 0; i < h.Length; i++) h[i] = M.Sin(i * 0.37f) * 0.05f;
            field = w.Shapes.AddHeightfield(h, 33, 33, new V3(0.5f, 1f, 0.5f));
            onFloor = new Pose(M.Normalize(M.EulerXyz(new V3(0.01f, 0.4f, 0.02f))), new V3(0.3f, 0.495f, 0.2f));
            onField = new Pose(M.Normalize(M.EulerXyz(new V3(0.01f, 0.4f, 0.02f))), new V3(8.1f, 0.5f, 7.9f));
            Slab(out var sv, out var si);
            slab = w.Shapes.AddMesh(sv, si);
            fine = Floor(ref w.Shapes, 40, 0.1f);
            output = new Buf<Manifold>(64);
            scratch = new Buf<V3>(256);
            spare = ShapeStore.Create();
            crowd = Crowd(true);
            boxes = Crowd(false);
        }

        World Crowd(bool mesh)
        {
            var c = World.Create(256);
            c.Solver.SleepVelocity = -1f;
            int g = Floor(ref c.Shapes, 32, 1f);
            c.AddStatic(g, Pose.Identity, Filter.Default);
            int shape = mesh ? c.Shapes.AddClosedMesh(cubeVerts, cubeIdx) : c.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            for (int i = 0; i < 100; i++)
                c.AddDynamic(shape, new Pose(Q.Identity, new V3((i % 10) * 1.5f - 7.5f, 0.55f + (i / 50) * 1.2f, ((i / 10) % 5) * 1.5f - 3.5f)), 1f, Filter.Default);
            for (int i = 0; i < 180; i++) c.Step();
            return c;
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            w.Dispose();
            crowd.Dispose();
            boxes.Dispose();
            output.Dispose();
            scratch.Dispose();
            spare.Dispose();
        }

        [Benchmark]
        public int CubeOnFloor()
        {
            output.Clear();
            Contacts.MeshPair(w.Shapes, cube, onFloor, floor, Pose.Identity, 0.02f, ref output, ref scratch);
            return output.Length;
        }

        [Benchmark]
        public int CubeOnFloorCollide()
        {
            output.Clear();
            Contacts.Collide(w.Shapes, cube, onFloor, floor, Pose.Identity, 0.02f, ref output, ref scratch);
            return output.Length;
        }

        [Benchmark]
        public int CubeOnHeightfield()
        {
            output.Clear();
            Contacts.MeshPair(w.Shapes, cube, onField, field, Pose.Identity, 0.02f, ref output, ref scratch);
            return output.Length;
        }

        [Benchmark]
        public int SlabOnFineFloor()
        {
            output.Clear();
            Contacts.MeshPair(w.Shapes, slab, new Pose(Q.Identity, new V3(0.03f, 0.099f, -0.02f)), fine, Pose.Identity, 0.02f, ref output, ref scratch);
            return output.Length;
        }

        [Benchmark]
        public void Step100MeshCubes() => crowd.Step();

        [Benchmark]
        public void Step100ConvexCubes() => boxes.Step();

        [Benchmark]
        public float MeshMass() => w.Shapes.MeshMass(cube).Volume;

        [Benchmark]
        public float ClosedMeshMass()
        {
            ref var s = ref w.Shapes[cube];
            var t = w.Shapes.Triangles.Ptr + s.Data2;
            return ShapeStore.ClosedMeshMass(w.Shapes.Vertices.Ptr + t[0].I0, 24, t, s.Count2, t[0].I0, s.LocalBounds, out _).Volume;
        }

        [Benchmark]
        public int AddClosedMesh()
        {
            if (spare.Shapes.Length > 4096)
            {
                spare.Dispose();
                spare = ShapeStore.Create();
            }
            return spare.AddClosedMesh(cubeVerts, cubeIdx);
        }
    }
}
