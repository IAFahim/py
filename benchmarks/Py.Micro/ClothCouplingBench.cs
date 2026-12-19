using System;
using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class ClothCouplingBench
    {
        const float Dt = 1f / 60f;

        World w;
        VolumeSet volumes;
        Cloth sheet;
        Cloth plain;
        byte* sheetSnap;
        byte* plainSnap;
        ClothJob job;
        ClothCandidate boxCandidate;
        ClothCandidate meshCandidate;
        Buf<ClothBatch> batches;
        int* stamps;
        Push* pushes;
        Push* source;

        [GlobalSetup]
        public void Setup()
        {
            w = World.Create(256);
            int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(100f, 0.5f, 100f), Q.Identity);
            w.AddStatic(g, Pose.Identity, Filter.Default);
            int crate = w.Shapes.AddBox(V3.Zero, new V3(0.4f), Q.Identity);
            for (int i = 0; i < 9; i++) w.AddDynamic(crate, new Pose(M.AxisAngle(V3.Up, i * 0.2f), new V3(-2f + (i % 3) * 2f, 0.4f, -2f + (i / 3) * 2f)), 2f, Filter.Default);
            V3[] verts = { new V3(-1f, 0f, -1f), new V3(1f, 0f, -1f), new V3(1f, 0f, 1f), new V3(-1f, 0f, 1f) };
            int[] idx = { 0, 2, 1, 0, 3, 2 };
            int mesh = w.Shapes.AddMesh(verts, idx);
            int meshBody = w.AddStatic(mesh, new Pose(Q.Identity, new V3(10f, 1f, 0f)), Filter.Default);
            w.UpdateBroadphase();
            volumes = VolumeSet.Create();
            volumes.Wind.Add(new WindVolume { Region = new Aabb(new V3(-10f, 0f, -10f), new V3(0f, 10f, 10f)), Velocity = new V3(3f, 0f, 1f), Drag = 1f, Filter = Filter.Default });
            sheet = Cloth.Create(4096, 32768);
            plain = Cloth.Create(4096, 32768);
            for (int k = 0; k < 2; k++)
            {
                ref var c = ref k == 0 ? ref sheet : ref plain;
                c.Flags = k == 0 ? ClothFlags.Couple : ClothFlags.None;
                c.Sheet(new V3(-3f, 1.5f, -3f), V3.Right, V3.Forward, 6f, 6f, 64, 64, 4f, 0f, 0.001f, 0.03f);
            }
            for (int t = 0; t < 120; t++)
            {
                Cloth.Step(ref sheet, w, Dt, 4);
                sheet.ApplyPushes(ref w);
                Cloth.Step(ref plain, w, Dt, 4);
                w.Step();
            }
            sheetSnap = Data.Alloc<byte>(sheet.SnapshotSize);
            plainSnap = Data.Alloc<byte>(plain.SnapshotSize);
            sheet.Capture(sheetSnap);
            plain.Capture(plainSnap);
            sheet.Color();
            job = sheet.Begin(w, Dt, 4, new V3(1f, 0f, 0f));
            ClothKernels.Gather(job, w, 0, job.Chunks);
            sheet.Couple(ref job, w);
            var bp = w.BodyRef(1).Pose;
            boxCandidate = new ClothCandidate { Shape = Convex.FromShape(w.Shapes, w.Shapes.Shapes.Ptr[crate], bp), Pose = bp, Bounds = w.Bounds.Ptr[1], IsConvex = 1, Body = 1, ShapeId = crate };
            meshCandidate = new ClothCandidate { Pose = w.BodyRef(meshBody).Pose, Bounds = w.Bounds.Ptr[meshBody], IsConvex = 0, Body = meshBody, ShapeId = mesh };
            batches = new Buf<ClothBatch>(64);
            stamps = Data.Alloc<int>(sheet.Length);
            pushes = Data.Alloc<Push>(64);
            source = Data.Alloc<Push>(64);
            for (int i = 0; i < 64; i++) source[i] = new Push { Body = 63 - i, Impulse = new V3(i, 0f, 0f) };
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            sheet.Dispose();
            plain.Dispose();
            volumes.Dispose();
            batches.Dispose();
            Data.Free(sheetSnap);
            Data.Free(plainSnap);
            Data.Free(stamps);
            Data.Free(pushes);
            Data.Free(source);
            w.Dispose();
        }

        [Benchmark(Baseline = true)]
        public void StepSheetPlain()
        {
            plain.Restore(plainSnap);
            Cloth.Step(ref plain, w, Dt, 4);
        }

        [Benchmark]
        public void StepSheetCoupled()
        {
            sheet.Restore(sheetSnap);
            Cloth.Step(ref sheet, w, Dt, 4);
        }

        [Benchmark]
        public void StepSheetCoupledRanges4()
        {
            sheet.Restore(sheetSnap);
            Cloth.Step(ref sheet, w, Dt, 4, default, 4);
        }

        [Benchmark]
        public void StepSheetSwept()
        {
            plain.Restore(plainSnap);
            plain.Flags = ClothFlags.Swept | ClothFlags.OneSided;
            Cloth.Step(ref plain, w, Dt, 4);
        }

        [Benchmark]
        public void StepSheetVolumes()
        {
            plain.Restore(plainSnap);
            Cloth.Step(ref plain, w, volumes, Dt, 4, default, 1);
        }

        [Benchmark]
        public int BeginVolumes()
        {
            var j = plain.Begin(w, Dt, 4, default, volumes);
            plain.End(j);
            return j.WindVolumeCount;
        }

        [Benchmark]
        public int Couple()
        {
            var j = job;
            sheet.Couple(ref j, w);
            return j.Coupled;
        }

        [Benchmark]
        public void CollideCoupled() => ClothKernels.CollideCoupled(job, w);

        [Benchmark]
        public void SolveColored() => ClothKernels.SolveColored(job, 4);

        [Benchmark]
        public void SolveLinks() => ClothKernels.SolveLinks(job, 0, job.LinkCount);

        [Benchmark]
        public void SolveWeldLinks() => ClothKernels.SolveWeldLinks(job, 0, job.LinkCount);

        [Benchmark]
        public void SolveRest() => ClothKernels.SolveRest(job);

        [Benchmark]
        public int Color() => sheet.Color();

        [Benchmark]
        public int Recolor() => sheet.Recolor();

        [Benchmark]
        public int ColorLinks()
        {
            batches.Clear();
            Cloth.ColorLinks(sheet.Links.Ptr, sheet.Links.Length, stamps, sheet.Length, ref batches);
            return batches.Length;
        }

        [Benchmark]
        public int Batches()
        {
            int s = 0;
            for (int k = 0, n = sheet.BatchCount; k < n; k++) s += sheet.Batch(k).Count;
            return s;
        }

        [Benchmark]
        public int SortPushes()
        {
            Buffer.MemoryCopy(source, pushes, 64 * sizeof(Push), 64 * sizeof(Push));
            Cloth.SortPushes(pushes, 64);
            return pushes[0].Body;
        }

        [Benchmark(OperationsPerInvoke = 1024)]
        public float SampleWind()
        {
            float s = 0f;
            for (int i = 0; i < 1024; i++) s += ClothKernels.SampleWind(volumes.Wind.Ptr, volumes.Wind.Length, Filter.Default, new V3((i & 31) * 0.5f - 8f, 1f, (i >> 5) * 0.5f - 8f), default).x;
            return s;
        }

        [Benchmark(OperationsPerInvoke = 1024)]
        public int SweepBox()
        {
            int n = 0;
            for (int i = 0; i < 1024; i++)
                if (ClothKernels.Sweep(w.Shapes, boxCandidate, new V3((i & 31) * 0.04f - 2.6f, 1.2f, (i >> 5) * 0.04f - 2.6f), new V3(0f, -1f, 0f), 0.03f, false, 1f, out _, out _)) n++;
            return n;
        }

        [Benchmark(OperationsPerInvoke = 1024)]
        public int SweepMeshOneSided()
        {
            int n = 0;
            for (int i = 0; i < 1024; i++)
                if (ClothKernels.Sweep(w.Shapes, meshCandidate, new V3(9f + (i & 31) * 0.06f, 1.5f, (i >> 5) * 0.06f - 1f), new V3(0f, -1f, 0f), 0.03f, true, 1f, out _, out _)) n++;
            return n;
        }

        [Benchmark(OperationsPerInvoke = 1024)]
        public int ContactMeshOneSided()
        {
            int n = 0;
            for (int i = 0; i < 1024; i++)
                if (ClothKernels.Contact(w.Shapes, meshCandidate, new V3(9f + (i & 31) * 0.06f, 1.02f, (i >> 5) * 0.06f - 1f), 0.03f, true, out _, out _)) n++;
            return n;
        }
    }
}
