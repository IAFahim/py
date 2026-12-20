using System;
using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class ShapeBuildBench
    {
        ShapeStore store;
        V3* hullPoints;
        float* heights;
        ChildShape* children;

        [GlobalSetup]
        public void Setup()
        {
            store = ShapeStore.Create();
            hullPoints = Data.Alloc<V3>(32);
            ulong s = 0x9E3779B97F4A7C15ul;
            for (int i = 0; i < 32; i++) hullPoints[i] = Data.Vector(ref s, 1f);
            heights = Data.Alloc<float>((Grid.Side + 1) * (Grid.Side + 1));
            Grid.Heights(new Span<float>(heights, (Grid.Side + 1) * (Grid.Side + 1)));
            children = Data.Alloc<ChildShape>(4);
            Reset();
            int box = store.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int ball = store.AddSphere(V3.Zero, 0.4f);
            for (int i = 0; i < 4; i++) children[i] = new ChildShape { Local = new Pose(Q.Identity, new V3(i - 1.5f, 0f, 0f)), Shape = (i & 1) == 0 ? box : ball };
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            store.Dispose();
            Data.Free(hullPoints);
            Data.Free(heights);
            Data.Free(children);
        }

        void Reset()
        {
            store.Shapes.Length = 2;
            store.Vertices.Clear();
            store.Faces.Clear();
            store.FaceIndices.Clear();
            store.Triangles.Clear();
            store.Nodes.Clear();
            store.NodeItems.Clear();
            store.Heights.Clear();
            store.Children.Clear();
            if (store.Shapes.Capacity < 2) store.Shapes.Resize(2);
        }

        [Benchmark]
        public int CreateDispose()
        {
            var s = ShapeStore.Create();
            int c = s.Shapes.Capacity;
            s.Dispose();
            return c;
        }

        [Benchmark]
        public int AddSphere()
        {
            Reset();
            return store.AddSphere(new V3(0.1f, 0.2f, 0.3f), 0.5f);
        }

        [Benchmark]
        public int AddCapsule()
        {
            Reset();
            return store.AddCapsule(new V3(0f, -0.5f, 0f), new V3(0f, 0.5f, 0f), 0.3f);
        }

        [Benchmark]
        public int AddBox()
        {
            Reset();
            return store.AddBox(V3.Zero, new V3(1f, 0.5f, 2f), M.Normalize(M.EulerXyz(new V3(0.1f, 0.2f, 0.3f))), 0.02f);
        }

        [Benchmark]
        public int AddCylinder()
        {
            Reset();
            return store.AddCylinder(V3.Zero, Q.Identity, 0.5f, 1f);
        }

        [Benchmark]
        public int AddTriangle()
        {
            Reset();
            return store.AddTriangle(new V3(-1f, 0f, -1f), new V3(-1f, 0f, 1f), new V3(1f, 0f, 0f));
        }

        [Benchmark]
        public int AddConvexHull32()
        {
            Reset();
            return store.AddConvexHull(new ReadOnlySpan<V3>(hullPoints, 32));
        }

        [Benchmark]
        public int AddHeightfield16()
        {
            Reset();
            return store.AddHeightfield(new ReadOnlySpan<float>(heights, (Grid.Side + 1) * (Grid.Side + 1)), Grid.Side + 1, Grid.Side + 1, new V3(0.5f, 1f, 0.5f));
        }

        [Benchmark]
        public int AddCompound4()
        {
            Reset();
            return store.AddCompound(new ReadOnlySpan<ChildShape>(children, 4));
        }
    }

    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class WorldQueryBench
    {
        const int Queries = 256;
        World w;
        int sphere, box, point;
        V3* origins;
        Buf<RayHit> rayHits;
        Buf<int> bodies;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(1024, false);
            for (int i = 0; i < 60; i++) w.Step();
            sphere = w.Shapes.AddSphere(V3.Zero, 0.3f);
            point = w.Shapes.AddSphere(V3.Zero, 0f);
            box = w.Shapes.AddBox(V3.Zero, new V3(0.3f), Q.Identity);
            origins = Data.Alloc<V3>(Queries);
            ulong s = 0x2545F4914F6CDD1Dul;
            for (int i = 0; i < Queries; i++) origins[i] = new V3(Data.Next(ref s) * 18f, 12f, Data.Next(ref s) * 18f);
            rayHits = new Buf<RayHit>(64);
            bodies = new Buf<int>(256);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            w.Dispose();
            rayHits.Dispose();
            bodies.Dispose();
            Data.Free(origins);
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public int CastRayAll()
        {
            int s = 0;
            for (int i = 0; i < Queries; i++)
            {
                var c = new AllCollector<RayHit>(1f, rayHits);
                w.CastRay(new RayInput(origins[i], origins[i] + new V3(0f, -20f, 0f), Filter.Default), ref c);
                rayHits = c.Hits;
                s += c.Count;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public float CastShapeClosest()
        {
            float s = 0f;
            for (int i = 0; i < Queries; i++)
                if (w.CastShape(new CastInput(sphere, new Pose(Q.Identity, origins[i]), new V3(0f, -20f, 0f), Filter.Default), out var hit)) s += hit.Fraction;
            return s;
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public float CastShapeBoxAny()
        {
            float s = 0f;
            for (int i = 0; i < Queries; i++)
            {
                var c = new AnyCollector<CastHit>(1f);
                if (w.CastShape(new CastInput(box, new Pose(Q.Identity, origins[i]), new V3(0f, -20f, 0f), Filter.Default), ref c)) s += c.Hit.Fraction;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public float PointViaSphere()
        {
            float s = 0;
            for (int i = 0; i < Queries; i++)
            {
                var p = new V3(origins[i].x, 1.5f, origins[i].z);
                if (w.Distance(new DistanceInput(point, new Pose(Q.Identity, p), 1f, Filter.Default), out var hit)) s += hit.Distance;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public float PointClosest()
        {
            float s = 0;
            for (int i = 0; i < Queries; i++)
            {
                var p = new V3(origins[i].x, 1.5f, origins[i].z);
                if (w.PointDistance(new PointInput(p, 1f, Filter.Default), out var hit)) s += hit.Distance;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public float PointCollector()
        {
            float s = 0;
            for (int i = 0; i < Queries; i++)
            {
                var p = new V3(origins[i].x, 1.5f, origins[i].z);
                var c = new ClosestCollector<DistanceHit>(1f);
                if (w.PointDistance(new PointInput(p, 1f, Filter.Default), ref c)) s += c.Hit.Distance;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public float DistanceClosest()
        {
            float s = 0f;
            for (int i = 0; i < Queries; i++)
                if (w.Distance(new DistanceInput(sphere, new Pose(Q.Identity, new V3(origins[i].x, 1.5f, origins[i].z)), 1f, Filter.Default), out var hit)) s += hit.Distance;
            return s;
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public int DistanceAll()
        {
            int s = 0;
            for (int i = 0; i < Queries; i++)
            {
                var c = new ClosestCollector<DistanceHit>(1f);
                w.Distance(new DistanceInput(box, new Pose(Q.Identity, new V3(origins[i].x, 1.5f, origins[i].z)), 1f, Filter.Default), ref c);
                s += c.Count;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public int OverlapAabb()
        {
            int s = 0;
            for (int i = 0; i < Queries; i++)
            {
                var c = new BodyListCollector(bodies);
                var p = new V3(origins[i].x, 1f, origins[i].z);
                w.OverlapAabb(new Aabb(p - new V3(1.5f), p + new V3(1.5f)), Filter.Default, ref c);
                bodies = c.Bodies;
                s += bodies.Length;
            }
            return s;
        }
    }

    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class WorldEditBench
    {
        World w;
        int box;
        ushort material;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(255, true);
            for (int i = 0; i < 30; i++) w.Step();
            box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            material = w.AddMaterial(Material.Default);
        }

        [GlobalCleanup]
        public void Cleanup() => w.Dispose();

        [Benchmark]
        public int AddDynamicRemove()
        {
            int id = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 40f, 0f)), 1f, Filter.Default, material);
            w.Remove(id);
            return id;
        }

        [Benchmark]
        public int AddKinematicRemove()
        {
            int id = w.AddKinematic(box, new Pose(Q.Identity, new V3(0f, 40f, 0f)), Filter.Default, material);
            w.Remove(id);
            return id;
        }

        [Benchmark]
        public int AddMaterial()
        {
            w.Materials.Length = material + 1;
            return w.AddMaterial(Material.Default);
        }

        [Benchmark]
        public int AddJoint()
        {
            w.Joints.Length = 0;
            return w.AddJoint(Joint.Ball(1, new V3(0.6f, 0f, 0f), 2, new V3(-0.6f, 0f, 0f)));
        }

        [Benchmark]
        public void SetStaticPose() => w.SetStaticPose(0, Pose.Identity);

        [Benchmark]
        public float SetMass()
        {
            w.SetMass(5, 2f);
            return w.MotionRef(5).InvMass;
        }

        [Benchmark]
        public int AddPush()
        {
            w.Pushes.Clear();
            w.AddPush(new Push { Body = 7, Force = new V3(0f, 10f, 0f) });
            return w.Pushes.Length;
        }

        [Benchmark]
        public int AddPruneSpan()
        {
            w.AddSpan(new ModeSpan { Body = 3, StartTick = 0, EndTick = 1, SetMode = Modes.NoGravity });
            w.PruneSpans(2);
            return w.Spans.Length;
        }

        [Benchmark]
        public bool WakeIsSleeping()
        {
            w.Wake(9);
            return w.IsSleeping(9);
        }

        [Benchmark]
        public void WakeAll() => w.WakeAll();

        [Benchmark]
        public int ColorLaneCount() => w.ColorLaneCount(0);

        [Benchmark]
        public float GetManifold() => w.ManifoldCount > 0 ? w.GetManifold(w.ManifoldCount >> 1).Normal.y : 0f;

        [Benchmark]
        public void UpdateBounds() => w.UpdateBounds(0, w.Bodies.Length);

        [Benchmark]
        public void BroadphaseStages()
        {
            w.UpdateStaticBroadphase();
            w.UpdateBounds(0, w.Bodies.Length);
            w.FinishBroadphase();
        }

        [Benchmark]
        public void RebuildBroadphase() => w.RebuildBroadphase();

        [Benchmark]
        public void DynamicBoundsKernel() => Broadphase.DynamicBounds(w.Bodies.Ptr, w.Shapes.Shapes.Ptr, w.Bounds.Ptr, 0, w.Bodies.Length);

        [Benchmark]
        public void RefreshMassesKernel() => WorldKernels.RefreshMasses(w.MassDirty.Ptr, w.MassDirty.Length, w.Bodies.Ptr, w.Motions.Ptr, w.Bodies.Length, w.Shapes.Shapes.Ptr);

        [Benchmark]
        public long ApplySpansKernel()
        {
            WorldKernels.ApplySpans(w.Bodies.Ptr, w.Bodies.Length, w.Spans.Ptr, w.Spans.Length, 5, out long prev, out long next);
            return prev ^ next;
        }

        [Benchmark]
        public void ApplyForcesKernel() => WorldKernels.ApplyForces(w.Bodies.Ptr, w.Motions.Ptr, w.ForceX.Ptr, w.ForceY.Ptr, w.ForceZ.Ptr, w.TorqueX.Ptr, w.TorqueY.Ptr, w.TorqueZ.Ptr, 0, w.Bodies.Length, 1f / 60f);
    }

    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class StepBench
    {
        [Params(16, 64, 256)]
        public int Bodies;

        World w;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(Bodies, true);
            for (int i = 0; i < 120; i++) w.Step();
        }

        [GlobalCleanup]
        public void Cleanup() => w.Dispose();

        [Benchmark]
        public void Step() => w.Step();

        [Benchmark]
        public void StepAwake()
        {
            w.WakeAll();
            w.Step();
        }

        [Benchmark]
        public void StepWorkers2() => w.Step(2);

        [Benchmark]
        public void CreateFillDispose()
        {
            var fresh = Scenes.Pile(Bodies, false);
            fresh.Dispose();
        }
    }

    [MemoryDiagnoser]
    public unsafe class JointStepBench
    {
        const int Rigs = 256;

        [Params(JointType.BallSocket, JointType.Hinge, JointType.Fixed, JointType.Prismatic, JointType.Dof)]
        public JointType Type;

        [Params(false, true)]
        public bool Servo;

        World w;

        [GlobalSetup]
        public void Setup()
        {
            w = World.Create(2 * Rigs + 4);
            w.Solver.SleepVelocity = -1f;
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity);
            var none = new Filter(1u, 0u, 0);
            for (int i = 0; i < Rigs; i++)
            {
                var origin = new V3((i % 16) * 2f, 5f, (i / 16) * 2f);
                var frame = new Pose(M.AxisAngle(V3.Forward, 0.5f + 0.01f * i), origin);
                int a = w.AddDynamic(box, new Pose(Q.Identity, origin), 1f, none);
                int b = w.AddDynamic(box, new Pose(Q.Identity, origin + new V3(0f, -0.5f, 0f)), 1f, none);
                var hang = Joint.Ball(Joint.World, origin + new V3(0f, 0.3f, 0f), a, new V3(0f, 0.3f, 0f));
                w.AddJoint(hang);
                var fa = new Pose(frame.rot, new V3(0f, -0.25f, 0f));
                var fb = new Pose(frame.rot, new V3(0f, 0.25f, 0f));
                Joint j = Type switch
                {
                    JointType.Hinge => Joint.Hinge(a, fa, b, fb, -0.5f, 0.5f),
                    JointType.Fixed => Joint.Fixed(a, fa, b, fb),
                    JointType.Prismatic => Joint.Prismatic(a, fa, b, fb, -0.2f, 0.2f),
                    JointType.Dof => Joint.Dof(a, fa, b, fb, (byte)(JointLocks.Linear | JointLocks.AngularX | JointLocks.AngularZ)),
                    _ => Joint.Ball(a, fa.pos, b, fb.pos)
                };
                if (Servo && Type == JointType.Hinge) j = Joint.Servo(a, fa, b, fb, 0.3f, 50f, 5f, 20f);
                j.EnableMotor = 1;
                j.MotorSpeed = 0.5f;
                j.MaxMotorTorque = 5f;
                w.AddJoint(j);
            }
            for (int i = 0; i < 30; i++) w.Step();
        }

        [GlobalCleanup]
        public void Cleanup() => w.Dispose();

        [Benchmark(OperationsPerInvoke = Rigs)]
        public void Step() => w.Step();
    }

    [MemoryDiagnoser]
    public unsafe class TreeRebuildBench
    {
        World w;

        [GlobalSetup]
        public void Setup()
        {
            w = World.Create(20008);
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.3f, 0.9f, 0.3f), Q.Identity);
            uint h = 12345u;
            for (int i = 0; i < 20000; i++)
            {
                h = h * 1664525u + 1013904223u;
                float x = (h >> 8) / 16777216f * 260f - 130f;
                h = h * 1664525u + 1013904223u;
                float z = (h >> 8) / 16777216f * 260f - 130f;
                w.AddDynamic(box, new Pose(Q.Identity, new V3(x, 1f, z)), 1f, Filter.Default);
            }
            w.UpdateBroadphase();
        }

        [GlobalCleanup]
        public void Cleanup() => w.Dispose();

        [Benchmark]
        public bool RefitBroadphase() => w.RefitBroadphase(0);

        [Benchmark]
        public void FinishBroadphase() => w.FinishBroadphase(0);

        [Benchmark]
        public void SerialRebuild() => w.FinishRebuild();

        [Benchmark]
        public int StagedRebuild()
        {
            int stages = 0;
            for (int n = w.PlanRebuild(16); n > 0; n = w.ContinueRebuild())
            {
                for (int k = 0; k < n; k++) w.RebuildPiece(k);
                stages++;
            }
            w.FinishRebuild();
            return stages;
        }
    }
}
