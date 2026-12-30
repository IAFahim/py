#if UNITY_5_3_OR_NEWER
using System;
using NUnit.Framework;
using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Unity.Jobs.LowLevel.Unsafe;

namespace Py.Unity
{
    public unsafe class PyStepJobTests
    {
        const int Ticks = 90;
        const int HelperIndices = 16;
        const int LongBudget = 1_000_000;

        [BurstCompile(CompileSynchronously = true)]
        struct FollowJob : IJobParallelFor
        {
            [NativeDisableUnsafePtrRestriction] public StepShared* Shared;
            [NativeDisableUnsafePtrRestriction] public int* Started;

            public void Execute(int index)
            {
                System.Threading.Volatile.Write(ref *Started, 1);
                StepTeam.Follow(Shared, 1);
            }
        }

        [BurstCompile(CompileSynchronously = true)]
        struct UnrelatedJob : IJob
        {
            public void Execute()
            {
            }
        }

        static double Until(Func<bool> done)
        {
            var clock = System.Diagnostics.Stopwatch.StartNew();
            while (!done())
            {
                Assert.Less(clock.Elapsed.TotalSeconds, 60d);
                System.Threading.Thread.Yield();
            }
            return clock.Elapsed.TotalMilliseconds;
        }

        static double UnrelatedDelay(StepShared* shared, int indices)
        {
            StepTeam.Open(shared);
            int started = 0;
            int* flag = &started;
            var follow = new FollowJob { Shared = shared, Started = flag }.Schedule(indices, 1);
            var unrelated = default(JobHandle);
            try
            {
                JobHandle.ScheduleBatchedJobs();
                Until(() => System.Threading.Volatile.Read(ref *flag) != 0);
                unrelated = new UnrelatedJob().Schedule();
                JobHandle.ScheduleBatchedJobs();
                return Until(() => unrelated.IsCompleted);
            }
            finally
            {
                StepTeam.Close(shared);
                follow.Complete();
                unrelated.Complete();
            }
        }

        [Test]
        public void AHelperThatLeftAStepLetsAnUnrelatedJobRunBeforeItsNextIndices()
        {
            int workers = JobsUtility.JobWorkerCount;
            int idle = StepHelpers.IdleSpins;
            StepShared shared = default;
            shared.Workers = 2;
            try
            {
                Assert.LessOrEqual(UnsafeUtility.SizeOf<JobHandle>(), 3 * sizeof(long));
                JobsUtility.JobWorkerCount = 1;
                StepHelpers.IdleSpins = LongBudget;
                double one = double.MaxValue;
                double many = double.MaxValue;
                for (int sample = 0; sample < 3; sample++)
                {
                    one = Math.Min(one, UnrelatedDelay(&shared, 1));
                    many = Math.Min(many, UnrelatedDelay(&shared, HelperIndices));
                }
                Assert.Less(many, 5d * one);
                Assert.Greater(many, one / 2d);
            }
            finally
            {
                StepHelpers.IdleSpins = idle;
                JobsUtility.JobWorkerCount = workers;
            }
        }

#if PY_ENTITIES
        [Test]
        public void BurstWheelReactionsOnADynamicRaftAreIndependentOfGatherOrder()
        {
            var car = UnityEngine.ScriptableObject.CreateInstance<PyVehicleAsset>();
            try
            {
                CollectionAssert.AreEqual(Raft(car, false), Raft(car, true));
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(car);
            }
        }

        static ulong[] Raft(PyVehicleAsset car, bool reorder)
        {
            var world = World.Create(16);
            var host = PyVehicleHost.Create();
            try
            {
                int deck = world.Shapes.AddBox(V3.Zero, new V3(9f, 0.35f, 17f), Q.Identity);
                int raft = world.AddDynamic(deck, new Pose(Q.Identity, new V3(0, -0.35f, 0)), 9600f, Filter.Default);
                world.MotionRef(raft).GravityFactor = 0;
                var definition = car.ToDefinition();
                int first = PyVehicleHost.AddChassis(ref world, definition, new Pose(Q.Identity, new V3(-2.55f, 0.722f, -1.13f)));
                int second = PyVehicleHost.AddChassis(ref world, definition, new Pose(Q.Identity, new V3(2.17f, 0.741f, 0.62f)));
                int count = car.Wheels.Length;
                PyWheel* wheels = stackalloc PyWheel[2 * count];
                for (int i = 0; i < 2 * count; i++) wheels[i] = new PyWheel { Spec = car.ToWheel(i % count) };
                float* table = stackalloc float[car.TableLength];
                for (int i = 0; i < car.TableLength; i++) table[i] = car.TableValue(i);
                var states = new PyVehicleState[2];
                var hashes = new ulong[Ticks];
                var job = new PyVehicleTickJob { World = &world, Host = &host, DeltaTime = world.FixedDelta };
                for (int tick = 0; tick < Ticks; tick++)
                {
                    int flip = reorder && tick % 3 != 2 ? 1 : 0;
                    host.Clear();
                    for (int j = 0; j < 2; j++)
                    {
                        int index = j ^ flip;
                        var input = new PyVehicleInput { Throttle = 1, Steering = index == 0 ? -0.25f : 0.16f };
                        host.Gather(index == 0 ? first : second, definition.Spec, states[index], input,
                            wheels + index * count, count, table, car.TableLength);
                    }
                    world.UpdateBroadphase();
                    job.Schedule().Complete();
                    if (tick == 0) Assert.AreEqual(2 * count, world.Pushes.Length);
                    for (int j = 0; j < 2; j++)
                    {
                        int index = j ^ flip;
                        host.Scatter(j, ref states[index], wheels + index * count);
                    }
                    world.Step();
                    hashes[tick] = world.Digest();
                }
                return hashes;
            }
            finally
            {
                host.Dispose();
                world.Dispose();
            }
        }

        [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
        struct ControlProbe : IJob
        {
            public PyCharacterTickJob Characters;
            public PyVehicleTickJob Vehicles;
            public NativeReference<int> Managed;

            [BurstDiscard]
            static void Mark(ref int managed) => managed++;

            public void Execute()
            {
                int managed = 0;
                Mark(ref managed);
                Managed.Value = managed;
                Characters.Execute();
                Vehicles.Execute();
            }
        }

        [Test]
        public void CharacterAndVehicleControllersRunUnderBurst()
        {
            var world = World.Create(16);
            var characters = PyCharacterHost.Create();
            var cars = PyVehicleHost.Create();
            var player = UnityEngine.ScriptableObject.CreateInstance<PyCharacterAsset>();
            var car = UnityEngine.ScriptableObject.CreateInstance<PyVehicleAsset>();
            var managed = new NativeReference<int>(Allocator.TempJob);
            try
            {
                int ground = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(30f, 0.5f, 30f), Q.Identity);
                world.AddStatic(ground, Pose.Identity, Filter.Default);
                int body = characters.Add(ref world, player.ToDefinition(), new Pose(Q.Identity, new V3(0f, 0.01f, 0f)));
                characters.BeginInputs();
                var move = new PyCharacterInput { Move = new global::Unity.Mathematics.float3(1f, 0f, 0f) };
                characters.SetInput(body, move, player.ToControl());
                var spec = car.ToDefinition();
                int chassis = PyVehicleHost.AddChassis(ref world, spec, new Pose(Q.Identity, new V3(5f, 0.65f, 0f)));
                PyWheel* wheels = stackalloc PyWheel[car.Wheels.Length];
                for (int i = 0; i < car.Wheels.Length; i++) wheels[i] = new PyWheel { Spec = car.ToWheel(i) };
                float* table = stackalloc float[car.TableLength];
                for (int i = 0; i < car.TableLength; i++) table[i] = car.TableValue(i);
                cars.Gather(chassis, spec.Spec, default, new PyVehicleInput { Throttle = 1f }, wheels, car.Wheels.Length, table, car.TableLength);
                world.UpdateBroadphase();
                var runner = new PyCharacterTickJob { World = &world, Host = &characters, DeltaTime = world.FixedDelta };
                var driver = new PyVehicleTickJob { World = &world, Host = &cars, DeltaTime = world.FixedDelta };
                new ControlProbe { Characters = runner, Vehicles = driver, Managed = managed }.Schedule().Complete();
                Assert.AreEqual(0, managed.Value);
                world.Step();
                driver.Schedule(runner.Schedule()).Complete();
                Assert.Greater(characters.StateOf(body).Velocity.x, 0f);
                Assert.Greater(cars.Telemetry.Length, 0);
                Assert.Greater(M.LengthSq(world.MotionRef(chassis).Linear), 0f);
            }
            finally
            {
                UnityEngine.Object.DestroyImmediate(player);
                UnityEngine.Object.DestroyImmediate(car);
                managed.Dispose();
                cars.Dispose();
                characters.Dispose();
                world.Dispose();
            }
        }
#endif

        [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
        struct SampleSurface : IJobParallelFor
        {
            [NativeDisableUnsafePtrRestriction] public World* World;
            [WriteOnly] public NativeArray<float> Distance;

            [BurstDiscard]
            static void Mark(ref bool managed) => managed = true;

            public void Execute(int index)
            {
                bool managed = false;
                Mark(ref managed);
                var input = new PointInput(new V3(index * 0.125f, 1f, 0f), 2f, Filter.Default);
                Distance[index] = !managed && World->PointDistance(input, out var hit) ? hit.Distance : -1f;
            }
        }

        [Test]
        public void PointDistanceRunsInParallelUnderBurst()
        {
            var world = World.Create(8);
            var distances = new NativeArray<float>(64, Allocator.TempJob);
            try
            {
                int slab = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(10f, 0.5f, 10f), Q.Identity);
                world.AddStatic(slab, Pose.Identity, Filter.Default);
                world.UpdateBroadphase();
                new SampleSurface { World = &world, Distance = distances }.Schedule(distances.Length, 4).Complete();
                for (int i = 0; i < distances.Length; i++) Assert.AreEqual(1f, distances[i], 1e-5f);
            }
            finally
            {
                distances.Dispose();
                world.Dispose();
            }
        }

        struct CapacityMaterialAnswer
        {
            public int Managed;
            public int Hit;
            public RayHit Ray;
            public int Pair;
            public float Friction;
            public float Restitution;
        }

        [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
        struct CapacityMaterialProbe : IJob
        {
            [NativeDisableUnsafePtrRestriction] public World* World;
            public NativeReference<CapacityMaterialAnswer> Result;

            [BurstDiscard]
            static void Mark(ref int managed) => managed = 1;

            public void Execute()
            {
                var answer = default(CapacityMaterialAnswer);
                Mark(ref answer.Managed);
                var input = new RayInput(new V3(0f, 2f, 0f), new V3(0f, -2f, 0f), Filter.Default);
                answer.Hit = World->CastRay(input, out answer.Ray) ? 1 : 0;
                answer.Pair = World->TryGetMaterialPair(ushort.MaxValue, 0, out answer.Friction,
                    out answer.Restitution) ? 1 : 0;
                Result.Value = answer;
            }
        }

        static void CheckCapacityMaterial(CapacityMaterialAnswer answer, int body)
        {
            Assert.AreEqual(0, answer.Managed);
            Assert.AreEqual(1, answer.Hit);
            Assert.AreEqual(body, answer.Ray.Body);
            Assert.AreEqual(ushort.MaxValue, answer.Ray.Material);
            Assert.AreEqual(0.375f, answer.Ray.Fraction, 1e-6f);
            Assert.AreEqual(1, answer.Pair);
            Assert.AreEqual(0.125f, answer.Friction);
            Assert.AreEqual(0.375f, answer.Restitution);
        }

        [TestCase(false, false)]
        [TestCase(false, true)]
        [TestCase(true, false)]
        [TestCase(true, true)]
        public void MaterialExhaustionIsTransactionalAndMaxIdRemainsUsableUnderBurst(bool spare, bool duplicate)
        {
            const int full = ushort.MaxValue + 1;
            var world = World.Create(64);
            using var result = new NativeReference<CapacityMaterialAnswer>(Allocator.TempJob);
            try
            {
                for (int i = 1; i < ushort.MaxValue; i++)
                    if (world.AddMaterial(Material.Default) != i)
                        Assert.Fail("Unexpected valid material id at " + i);
                var last = Material.Default;
                last.Friction = 0.875f;
                last.Restitution = 0.25f;
                last.CustomTags = 255;
                Assert.AreEqual(ushort.MaxValue, world.AddMaterial(last));
                Assert.AreEqual(full, world.Materials.Length);
                Assert.IsTrue(world.Materials[ushort.MaxValue].Equals(last));
                if (spare) world.Materials.Reserve(full + 1);
                Assert.IsTrue(spare ? world.Materials.Capacity > full : world.Materials.Capacity == full);

                int shape = world.Shapes.AddSphere(V3.Zero, 0.5f);
                int body = world.AddStatic(shape, Pose.Identity, Filter.Default, ushort.MaxValue);
                world.SetMaterialPair(0, ushort.MaxValue, 0.125f, 0.375f);
                world.UpdateBroadphase();
                var probe = new CapacityMaterialProbe { World = &world, Result = result };
                probe.Schedule().Complete();
                CheckCapacityMaterial(result.Value, body);

                var request = duplicate ? Material.Default : last;
                if (!duplicate)
                {
                    request.Friction = 0.1234567f;
                    request.CustomTags = 17;
                }
                var saved = world.Materials.AsSpan().ToArray();
                int capacity = world.Materials.Capacity;
                var pointer = (IntPtr)world.Materials.Ptr;
                for (int attempt = 0; attempt < 2; attempt++)
                {
                    bool rejected = false;
                    try
                    {
                        world.AddMaterial(request);
                    }
                    catch (InvalidOperationException)
                    {
                        rejected = true;
                    }
                    Assert.IsTrue(rejected);
                    Assert.AreEqual(full, world.Materials.Length);
                    Assert.AreEqual(capacity, world.Materials.Capacity);
                    Assert.AreEqual(pointer, (IntPtr)world.Materials.Ptr);
                    Assert.IsTrue(world.Materials.AsSpan().SequenceEqual(saved));

                    probe.Schedule().Complete();
                    CheckCapacityMaterial(result.Value, body);
                }
            }
            finally
            {
                world.Dispose();
            }
        }

        [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
        struct WitnessStep : IJob
        {
            [NativeDisableUnsafePtrRestriction] public World* World;
            public NativeReference<int> Managed;

            [BurstDiscard]
            static void Mark(ref int managed) => managed++;

            public void Execute()
            {
                int managed = 0;
                Mark(ref managed);
                Managed.Value += managed;
                World->Step();
            }
        }

        [TestCase(ShapeType.Mesh)]
        [TestCase(ShapeType.Heightfield)]
        [TestCase(ShapeType.Compound)]
        public void BurstStepsAndReplaysWithSurfaceAndPairMaterials(ShapeType shapeType)
        {
            var w = World.Create();
            using var managed = new NativeReference<int>(Allocator.TempJob);
            try
            {
                ushort ice = w.AddMaterial(Material.Default);
                ushort rubber = w.AddMaterial(Material.Default);
                int ground;
                var pose = Pose.Identity;
                if (shapeType == ShapeType.Heightfield)
                {
                    ground = w.Shapes.AddHeightfield(new float[4], 2, 2, new V3(10, 1, 10), new ushort[] { ice });
                    pose.pos = new V3(-5, 0, -5);
                }
                else if (shapeType == ShapeType.Compound)
                {
                    int slab = w.Shapes.AddBox(new V3(0, -0.5f, 0), new V3(5, 0.5f, 5), Q.Identity);
                    ground = w.Shapes.AddCompound(new ChildShape[] { new ChildShape { Shape = slab, Local = Pose.Identity } },
                        new ushort[] { ice });
                }
                else
                {
                    ground = w.Shapes.AddMesh(new V3[] { new V3(-5, 0, -5), new V3(0, 0, 5), new V3(5, 0, -5) },
                        new int[] { 0, 1, 2 }, new ushort[] { ice });
                }
                int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
                w.AddStatic(ground, pose, Filter.Default);
                int body = w.AddDynamic(ball, new Pose(Q.Identity, new V3(0, 0.6f, 0)), 1f, Filter.Default, rubber);
                w.MotionRef(body).Linear = new V3(0, -8, 0);
                w.SetMaterialPair(rubber, ice, 0.25f, 0.8f);
                var image = new byte[w.SnapshotSize];
                fixed (byte* saved = image)
                {
                    w.Capture(saved);
                    float peak = 0f;
                    for (int i = 0; i < 8; i++)
                    {
                        w.Step();
                        peak = Math.Max(peak, w.MotionRef(body).Linear.y);
                    }
                    Assert.Greater(peak, 5f);
                    ulong expected = w.Digest();
                    w.RemoveMaterialPair(ice, rubber);
                    w.Restore(saved);
                    for (int i = 0; i < 8; i++)
                        new WitnessStep { World = &w, Managed = managed }.Schedule().Complete();
                    Assert.AreEqual(0, managed.Value);
                    Assert.AreEqual(expected, w.Digest());
                }
            }
            finally
            {
                w.Dispose();
            }
        }

        [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
        struct PoweredRagdollTick : IJob
        {
            [NativeDisableUnsafePtrRestriction] public World* World;
            [NativeDisableUnsafePtrRestriction] public int* Joints;
            public int Root;
            public Pose Pelvis;
            public NativeReference<int> Managed;

            [BurstDiscard]
            static void Mark(ref int managed) => managed++;

            public void Execute()
            {
                int managed = 0;
                Mark(ref managed);
                Managed.Value += managed;
                const int count = Ragdoll.HumanoidBones;
                Span<RagdollBone> bones = stackalloc RagdollBone[count];
                Span<Q> targets = stackalloc Q[count];
                Span<BoneGains> gains = stackalloc BoneGains[count];
                Span<float> thresholds = stackalloc float[count];
                thresholds.Clear();
                Ragdoll.Humanoid(1.8f, 70f, bones);
                for (int i = 0; i < count; i++)
                {
                    float mass = bones[i].Mass;
                    targets[i] = bones[i].Local.rot;
                    gains[i] = new BoneGains { Stiffness = 140f * mass, Damping = 15f * mass, MaxTorque = 60f * mass };
                }
                const int elbow = Ragdoll.LowerArmR;
                targets[elbow] = bones[elbow].Local.rot * bones[elbow].Cone * M.AxisAngle(V3.Up, 0.4f * M.Cos(World->Tick * 0.1f));
                thresholds[elbow] = 0.75f;
                var joints = new ReadOnlySpan<int>(Joints, count);
                Ragdoll.Drive(ref *World, joints, targets, gains);
                Ragdoll.Snap(ref *World, joints, targets, thresholds, 1);
                Ragdoll.PullRoot(ref *World, Root, Pelvis, World->FixedDelta, 800f, 120f, 1600f);
                World->Step();
            }
        }

        static void BuildPoweredRagdoll(ref World world, Span<int> joints, out int root, out Pose pelvis)
        {
            const int count = Ragdoll.HumanoidBones;
            Span<RagdollBone> bones = stackalloc RagdollBone[count];
            Span<int> shapes = stackalloc int[count];
            Span<Pose> poses = stackalloc Pose[count];
            Span<int> bodies = stackalloc int[count];
            Ragdoll.Humanoid(1.8f, 70f, bones);
            Ragdoll.AddShapes(ref world.Shapes, bones, shapes);
            Ragdoll.BindPose(bones, new Pose(Q.Identity, V3.Up), poses);
            Ragdoll.Create(ref world, bones, shapes, poses, new Filter(~0u, ~0u, -1), bodies, joints);
            root = bodies[0];
            pelvis = poses[0];
        }

        [Test]
        public void PoweredRagdollTicksGiveTheManagedBitsUnderBurst()
        {
            var managed = World.Create(16);
            var burst = World.Create(16);
            var fallbacks = new NativeReference<int>(Allocator.TempJob);
            try
            {
                const int count = Ragdoll.HumanoidBones;
                int* managedJoints = stackalloc int[count];
                int* burstJoints = stackalloc int[count];
                BuildPoweredRagdoll(ref managed, new Span<int>(managedJoints, count), out int managedRoot, out var managedPelvis);
                BuildPoweredRagdoll(ref burst, new Span<int>(burstJoints, count), out int burstRoot, out var burstPelvis);
                var managedTick = new PoweredRagdollTick { World = &managed, Joints = managedJoints, Root = managedRoot, Pelvis = managedPelvis, Managed = fallbacks };
                var burstTick = new PoweredRagdollTick { World = &burst, Joints = burstJoints, Root = burstRoot, Pelvis = burstPelvis, Managed = fallbacks };
                for (int i = 0; i < Ticks; i++)
                {
                    managedTick.Execute();
                    burstTick.Schedule().Complete();
                    Assert.AreEqual(managed.Digest(), burst.Digest());
                }
                Assert.AreEqual(Ticks, fallbacks.Value);
            }
            finally
            {
                fallbacks.Dispose();
                burst.Dispose();
                managed.Dispose();
            }
        }

        [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
        struct WitnessJoin : IJobParallelFor
        {
            [NativeDisableUnsafePtrRestriction] public World* World;
            [NativeDisableUnsafePtrRestriction] public int* Managed;

            [BurstDiscard]
            static void Mark(int* managed) => System.Threading.Interlocked.Increment(ref *managed);

            public void Execute(int index)
            {
                Mark(Managed);
                Py.World.Join(World);
            }
        }

        [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
        struct SmallFloats : IJob
        {
            public NativeArray<float> Values;

            public void Execute()
            {
                for (int i = 0; i < Values.Length; i++) Values[i] *= 0.5f;
            }
        }

        static World Pile(int count)
        {
            var w = World.Create(count + 16);
            w.AddStatic(w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(30f, 0.5f, 30f), Q.Identity), Pose.Identity, Filter.Default);
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f, 0.5f, 0.5f), Q.Identity);
            int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
            for (int i = 0; i < count; i++)
                w.AddDynamic(i % 3 == 0 ? ball : box, new Pose(Q.Identity, new V3(i % 11 * 1.03f - 5f, 1f + i / 121 * 1.05f, i / 11 % 11 * 1.03f - 5f)), 1f, Filter.Default);
            return w;
        }

        static ulong[] Expected(int count)
        {
            var digests = new ulong[Ticks];
            var w = Pile(count);
            for (int t = 0; t < Ticks; t++)
            {
                w.Step();
                digests[t] = w.Digest();
            }
            w.Dispose();
            return digests;
        }

        [Test]
        public void BurstStepGivesTheManagedBits()
        {
            var expected = Expected(500);
            var w = Pile(500);
            var managed = new NativeReference<int>(Allocator.TempJob);
            var actual = new ulong[Ticks];
            for (int t = 0; t < Ticks; t++)
            {
                new WitnessStep { World = &w, Managed = managed }.Schedule().Complete();
                actual[t] = w.Digest();
            }
            int fallbacks = managed.Value;
            managed.Dispose();
            w.Dispose();
            Assert.AreEqual(expected, actual);
            Assert.AreEqual(0, fallbacks);
        }

        [TestCase(2)]
        [TestCase(4)]
        [TestCase(12)]
        [TestCase(64)]
        public void BurstWorkersGiveTheManagedBits(int workers)
        {
            var expected = Expected(500);
            var w = Pile(500);
            int managed = 0;
            var actual = new ulong[Ticks];
            for (int t = 0; t < Ticks; t++)
            {
                var open = new PyOpenJob { World = &w, Workers = workers }.Schedule();
                new WitnessJoin { World = &w, Managed = &managed }.Schedule(workers, 1, open).Complete();
                actual[t] = w.Digest();
            }
            w.Dispose();
            Assert.AreEqual(expected, actual);
            Assert.AreEqual(0, managed);
        }

        [Test]
        public void BurstGrabMatchesManagedAcrossWorkerGroups()
        {
            var serial = World.Create(80);
            var parallel = World.Create(80);
            int managed = 0;
            var drive = new JointDrive { Target = Q.Identity, Stiffness = 70f, Damping = 8f, MaxTorque = 20f };
            try
            {
                int shape = serial.Shapes.AddSphere(default, 0.2f);
                parallel.Shapes.AddSphere(default, 0.2f);
                for (int i = 0; i < 80; i++)
                {
                    var pose = new Pose(Q.Identity, V3.Right * i);
                    int a = serial.AddDynamic(shape, pose, 1f, Filter.Zero);
                    int b = parallel.AddDynamic(shape, pose, 1f, Filter.Zero);
                    var anchor = new V3(0.1f, 0.1f, 0f);
                    serial.AddJoint(Joint.Grab(a, anchor, Joint.World, pose.pos, 400f, 35f, 60f, drive));
                    parallel.AddJoint(Joint.Grab(b, anchor, Joint.World, pose.pos, 400f, 35f, 60f, drive));
                }
                for (int tick = 0; tick < 60; tick++)
                {
                    for (int i = 0; i < 80; i++)
                    {
                        var target = new V3(i, 1f, M.Sin(tick * 0.05f));
                        serial.SetGrabTarget(i, target);
                        parallel.SetGrabTarget(i, target);
                    }
                    serial.Step();
                    var open = new PyOpenJob { World = &parallel, Workers = 4 }.Schedule();
                    new WitnessJoin { World = &parallel, Managed = &managed }.Schedule(4, 1, open).Complete();
                    Assert.AreEqual(serial.Digest(), parallel.Digest());
                }
                Assert.AreEqual(0, managed);
                Assert.Greater(parallel.Bodies[0].Pose.pos.y, 0.8f);
            }
            finally
            {
                serial.Dispose();
                parallel.Dispose();
            }
        }

        [TestCase(0)]
        [TestCase(1)]
        [TestCase(4)]
        public void ScheduledStepsChain(int workers)
        {
            var expected = Expected(300);
            var w = Pile(300);
            var handle = default(JobHandle);
            for (int t = 0; t < Ticks; t++) handle = PyJobs.ScheduleStep(&w, workers, handle);
            handle.Complete();
            ulong actual = w.Digest();
            w.Dispose();
            Assert.AreEqual(expected[Ticks - 1], actual);
        }

        [TestCase(4)]
        [TestCase(12)]
        public void StepAndSnapshotsBorrowUnityWorkers(int workers)
        {
            var expected = Expected(500);
            var w = Pile(500);
            var actual = new ulong[Ticks];
            for (int t = 0; t < Ticks; t++)
            {
                w.Step(workers);
                actual[t] = w.Digest(workers);
            }
            w.Dispose();
            Assert.AreEqual(expected, actual);
        }

        [BurstCompile(FloatPrecision.High, FloatMode.Strict, CompileSynchronously = true)]
        struct StepInsideJob : IJob
        {
            [NativeDisableUnsafePtrRestriction] public World* World;

            public void Execute() => World->Step(4);
        }

        [Test]
        public void ParallelStepInsideAJobRunsAlone()
        {
            var expected = Expected(300);
            var w = Pile(300);
            for (int t = 0; t < Ticks; t++) new StepInsideJob { World = &w }.Schedule().Complete();
            ulong actual = w.Digest();
            w.Dispose();
            Assert.AreEqual(expected[Ticks - 1], actual);
        }

        [Test]
        public void ScheduledStepsMakeNoGarbage()
        {
            var w = Pile(300);
            for (int t = 0; t < 200; t++) PyJobs.ScheduleStep(&w, 4).Complete();
            long live = PyMemory.Live, before = GC.GetAllocatedBytesForCurrentThread();
            for (int t = 0; t < 20; t++) PyJobs.ScheduleStep(&w, 4).Complete();
            long bytes = GC.GetAllocatedBytesForCurrentThread() - before;
            long grown = PyMemory.Live - live;
            w.Dispose();
            Assert.AreEqual(0L, bytes);
            Assert.AreEqual(0L, grown);
        }

        [Test]
        public void DisposedWorldsGiveBackEveryBlock()
        {
            long live = PyMemory.Live;
            var w = Pile(300);
            for (int t = 0; t < 30; t++) PyJobs.ScheduleStep(&w, 4).Complete();
            Assert.Greater(PyMemory.Live, live);
            w.Dispose();
            Assert.AreEqual(live, PyMemory.Live);
        }

        [Test]
        public void JobsKeepNumbersTooSmallForNormalFloats()
        {
            var values = new NativeArray<float>(64, Allocator.TempJob);
            for (int i = 0; i < values.Length; i++) values[i] = 1.17549435e-38f;
            new SmallFloats { Values = values }.Schedule().Complete();
            float first = values[0], last = values[63];
            values.Dispose();
            Assert.AreEqual(5.877472e-39f, first);
            Assert.AreEqual(5.877472e-39f, last);
        }

        [Test]
        public void JobHandleFitsTheSharedSlot() => Assert.LessOrEqual(sizeof(JobHandle), 32);
    }
}
#endif
