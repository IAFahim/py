using System;
using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    static class ClothScenes
    {
        public static World Yard()
        {
            var w = World.Create(256);
            int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(100f, 0.5f, 100f), Q.Identity);
            w.AddStatic(g, Pose.Identity, Filter.Default);
            int ball = w.Shapes.AddSphere(V3.Zero, 1.5f);
            w.AddStatic(ball, new Pose(Q.Identity, new V3(0f, 1.5f, 0f)), Filter.Default);
            int post = w.Shapes.AddBox(V3.Zero, new V3(0.3f, 1f, 0.3f), Q.Identity);
            for (int i = 0; i < 40; i++) w.AddStatic(post, new Pose(M.AxisAngle(V3.Up, i * 0.3f), new V3(-20f + (i % 10) * 4.2f, 1f, 8f + (i / 10) * 4f)), Filter.Default);
            int crate = w.Shapes.AddBox(V3.Zero, new V3(0.3f), Q.Identity);
            for (int i = 0; i < 10; i++) w.AddDynamic(crate, new Pose(Q.Identity, new V3(-20f + i * 4.2f, 3.2f, 4f)), 2f, Filter.Default);
            w.UpdateBroadphase();
            return w;
        }

        public static void Ropes(ref Cloth c, int ropes, int particles)
        {
            for (int i = 0; i < ropes; i++)
            {
                float x = -20f + (i % 10) * 4.2f, z = 4f + (i / 10) * 4f;
                var r = c.Rope(new V3(x, 6f, z), new V3(x + 2.5f, 5.5f, z + 1f), particles - 1, 0.5f, 1e-7f, 0.03f);
                c.Pin(r.First, c.Position(r.First));
                if (i < 10) c.Attach(r.Last, 1 + 1 + 40 + i, new V3(0f, 0.3f, 0f));
            }
        }
    }

    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class ClothBench
    {
        const float Dt = 1f / 60f;

        World w;
        Cloth ropes;
        Cloth sheet;
        Cloth scratch;
        ClothRange flag;
        byte* ropeSnap;
        byte* sheetSnap;
        ClothJob job;
        ClothCandidate ballCandidate;

        [GlobalSetup]
        public void Setup()
        {
            w = ClothScenes.Yard();
            ropes = Cloth.Create(3200, 3200);
            ClothScenes.Ropes(ref ropes, 100, 32);
            sheet = Cloth.Create(4096, 32768);
            flag = sheet.Sheet(new V3(-3f, 3.5f, -3f), V3.Right, V3.Forward, 6f, 6f, 64, 64, 4f, 0f, 0.001f, 0.03f);
            sheet.Pin(flag.At(0, 0), sheet.Position(flag.At(0, 0)));
            sheet.Pin(flag.At(63, 0), sheet.Position(flag.At(63, 0)));
            scratch = Cloth.Create(4096, 32768);
            for (int t = 0; t < 120; t++)
            {
                Cloth.Step(ref ropes, w, Dt, 4);
                ropes.ApplyPushes(ref w);
                Cloth.Step(ref sheet, w, Dt, 4);
                w.Step();
            }
            ropeSnap = Data.Alloc<byte>(ropes.SnapshotSize);
            sheetSnap = Data.Alloc<byte>(sheet.SnapshotSize);
            ropes.Capture(ropeSnap);
            sheet.Capture(sheetSnap);
            job = sheet.Begin(w, Dt, 4, new V3(2f, 0f, 0f));
            ClothKernels.Gather(job, w, 0, job.Chunks);
            ballCandidate = new ClothCandidate { Shape = Convex.Point(new V3(0f, 1.5f, 0f), 1.5f), Pose = new Pose(Q.Identity, new V3(0f, 1.5f, 0f)), IsConvex = 1, Body = 1, ShapeId = 1 };
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            ropes.Dispose();
            sheet.Dispose();
            scratch.Dispose();
            Data.Free(ropeSnap);
            Data.Free(sheetSnap);
            w.Dispose();
        }

        [Benchmark]
        public void StepRopes()
        {
            ropes.Restore(ropeSnap);
            Cloth.Step(ref ropes, w, Dt, 4);
        }

        [Benchmark]
        public void StepRopesRanges4()
        {
            ropes.Restore(ropeSnap);
            Cloth.Step(ref ropes, w, Dt, 4, new V3(1f, 0f, 0f), 4);
        }

        [Benchmark]
        public void StepSheet()
        {
            sheet.Restore(sheetSnap);
            Cloth.Step(ref sheet, w, Dt, 4, new V3(2f, 0f, 0f));
        }

        [Benchmark]
        public void RestoreRopes() => ropes.Restore(ropeSnap);

        [Benchmark]
        public void RestoreSheet() => sheet.Restore(sheetSnap);

        [Benchmark]
        public void CaptureSheet() => sheet.Capture(sheetSnap);

        [Benchmark]
        public ulong DigestSheet() => sheet.Digest();

        [Benchmark]
        public int SnapshotSize() => sheet.SnapshotSize;

        [Benchmark]
        public int ApplyPushes()
        {
            ropes.ApplyPushes(ref w);
            int n = w.Pushes.Length;
            w.Pushes.Clear();
            return n;
        }

        [Benchmark]
        public int BeginEnd()
        {
            var j = ropes.Begin(w, Dt, 4, default);
            ropes.End(j);
            return j.WeldCount;
        }

        [Benchmark]
        public void Gather() => ClothKernels.Gather(job, w, 0, job.Chunks);

        [Benchmark]
        public void IntegrateSheet() => ClothKernels.Integrate(job, 0, job.Length);

        [Benchmark]
        public void SolveSheet() => ClothKernels.Solve(job);

        [Benchmark]
        public void CollideSheet() => ClothKernels.Collide(job, w, 0, job.Length);

        [Benchmark]
        public void VelocitiesSheet() => ClothKernels.Velocities(job, 0, job.Length);

        [Benchmark]
        public void DriveSettle()
        {
            ClothKernels.Drive(job);
            ClothKernels.Settle(job);
        }

        [Benchmark(OperationsPerInvoke = 1024)]
        public int Contact()
        {
            int n = 0;
            for (int i = 0; i < 1024; i++)
                if (ClothKernels.Contact(w.Shapes, ballCandidate, new V3((i & 31) * 0.1f - 1.6f, 2.9f, (i >> 5) * 0.1f - 1.6f), 0.03f, out _, out _)) n++;
            return n;
        }

        [Benchmark]
        public int BuildRopes()
        {
            scratch.Clear();
            for (int i = 0; i < 100; i++)
            {
                var r = scratch.Rope(new V3(i, 6f, 0f), new V3(i, 3f, 1f), 31, 0.5f, 0f);
                scratch.AddTether(r.First, r.Last, 3.2f);
                int p = scratch.Pin(r.First, scratch.Position(r.First));
                scratch.Attach(r.Last, 2, V3.Zero, 0f, false);
                scratch.Unpin(p);
            }
            return scratch.Length + scratch.Chunks;
        }

        [Benchmark]
        public int BuildSheet()
        {
            scratch.Clear();
            var r = scratch.Sheet(V3.Zero, V3.Right, V3.Forward, 6f, 6f, 64, 64, 4f, 0f, 0.001f);
            return r.LinkCount + r.At(3, 3) + r.Last;
        }

        [Benchmark]
        public int BuildParticles()
        {
            scratch.Clear();
            for (int i = 0; i < 1024; i++)
            {
                int a = scratch.AddParticle(new V3(i, 0f, 0f), 1f, 0.05f);
                scratch.SetPosition(a, new V3(i, 1f, 0f));
                if (a > 0)
                {
                    scratch.AddLink(a - 1, a, 0f);
                    scratch.AddLink(a - 1, a, 1f, 0f);
                }
            }
            return scratch.Links.Length;
        }

        [Benchmark]
        public float Read()
        {
            float s = 0f;
            for (int i = 0, n = sheet.Length; i < n; i++) s += sheet.Position(i).y + sheet.Velocity(i).x;
            return s;
        }

        [Benchmark]
        public void CreateDispose()
        {
            var c = Cloth.Create(4096, 32768);
            c.Dispose();
        }
    }

    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class ClothIntegrateBench
    {
        [Params(4096, 65536)]
        public int N;

        float* px, py, pz, qx, qy, qz, vx, vy, vz, iw;

        [GlobalSetup]
        public void Setup()
        {
            ulong s = 5;
            px = Fill(ref s, 10f, 0f);
            py = Fill(ref s, 10f, 0f);
            pz = Fill(ref s, 10f, 0f);
            qx = Fill(ref s, 0f, 0f);
            qy = Fill(ref s, 0f, 0f);
            qz = Fill(ref s, 0f, 0f);
            vx = Fill(ref s, 3f, 0f);
            vy = Fill(ref s, 3f, 0f);
            vz = Fill(ref s, 3f, 0f);
            iw = Fill(ref s, 1f, 1.5f);
        }

        float* Fill(ref ulong s, float scale, float bias)
        {
            var f = Data.Alloc<float>(N);
            for (int i = 0; i < N; i++) f[i] = bias + Data.Next(ref s) * scale;
            return f;
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            Data.Free(px);
            Data.Free(py);
            Data.Free(pz);
            Data.Free(qx);
            Data.Free(qy);
            Data.Free(qz);
            Data.Free(vx);
            Data.Free(vy);
            Data.Free(vz);
            Data.Free(iw);
        }

        [Benchmark(Baseline = true)]
        public void Scalar() => ClothKernels.IntegrateScalar(px, py, pz, qx, qy, qz, vx, vy, vz, iw, new V3(0f, -9.81f, 0f), new V3(2f, 0f, 1f), 0.2f, 1f, 1f / 240f, N);

        [Benchmark]
        public void Simd() => ClothKernels.Integrate(px, py, pz, qx, qy, qz, vx, vy, vz, iw, new V3(0f, -9.81f, 0f), new V3(2f, 0f, 1f), 0.2f, 1f, 1f / 240f, N);
    }
}
