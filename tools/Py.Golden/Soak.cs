using System;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Threading.Tasks;
using Py;
using Py.Character;
using Py.Vehicles;

namespace Py.Golden
{
    public enum SoakPart
    {
        Inputs,
        Characters,
        Vehicles,
        Volumes,
        Cloth,
        Projectiles,
        Step,
        Destruction,
        Net,
        Digest,
        Count
    }

    public unsafe sealed class Soak : IDisposable
    {
        public const float Dt = 1f / 60f;
        public const uint Terrain = 1u;
        public const uint Solid = 2u;
        public const uint Prop = 4u;
        public const uint CarLayer = 8u;
        public const uint CharLayer = 16u;
        public const uint RagLayer = 32u;
        public const uint RoundLayer = 64u;
        public const int Ragdolls = 4;
        public const int Characters = 4;
        public const int Cars = 4;
        public const int BulletCount = 20;
        public const int FieldX = 65;
        public const int FieldZ = 33;
        public const float FieldScale = 3f;
        public const float Half = 96f;
        public const int MeshX = 33;
        public const int MeshZ = 17;
        public const long BreakTick = 600;
        public static readonly V3 BasinCenter = new V3(-50f, 0f, -50f);
        public const float BasinRadius = 24f;
        public static readonly V3 PlanetCenter = new V3(60f, 30f, -60f);
        public const float PlanetRadius = 6f;
        public static readonly V3 WindVelocity = new V3(8f, 0f, 3f);
        public static readonly V3 TurretA = new V3(-20f, 3.2f, 2f);
        public static readonly V3 TurretB = new V3(0f, 12f, -40f);
        public static readonly V3 BlastCenter = new V3(0f, 2.5f, 17.5f);

        public World* W;
        public CharacterSystem* Sys;
        public CharacterContext* Ctx;
        public VolumeSet Volumes;
        public Destructibles Walls;
        public Projectiles Shots;
        public Buf<ProjectileHit> Hits;
        public Buf<ProjectileHit> RangeHits;
        public Cloth Cloth;
        public PlatformerSystem Plat;
        public Buf<JumpPad> Pads;
        public Buf<V3> Anchors;
        public Buf<RopeAnchor> BodyAnchors;
        public Buf<int> CarIds;
        public Buf<VehicleBody> Chassis;
        public Buf<VehicleSpec> Specs;
        public Buf<VehicleState> CarStates;
        public Buf<VehicleInput> CarInputs;
        public Buf<WheelState> Wheels;
        public Buf<WheelSpec> WheelSpecs;
        public Buf<WheelContact> WheelContacts;
        public Buf<VehicleTelemetry> Telemetry;
        public Buf<float> Table;
        public Buf<int> RagdollBodies;
        public Buf<int> BulletIds;
        public Buf<int> DoorIds;
        public Buf<int> PlateIds;
        public Buf<int> PyramidIds;
        public Buf<int> NetIds;
        public Buf<int> CharBodies;
        public Buf<int> Rocks;
        public Buf<int> PlanetProps;
        public PoseHistory History;
        public Buf<RayInput> LagRays;
        public Buf<RayHit> LagHits;
        public Buf<QBody> NetTable;
        public StateSender Sender;
        public StateReceiver Receiver;
        public BodyQuant Quant;
        public byte* Packet;
        public int PacketCapacity;
        public byte* DeltaBase;
        public byte* DeltaCur;
        public byte* DeltaOut;
        public byte* DeltaBack;
        public int DeltaCapacity;
        public int DeltaBaseLength;
        public long DeltaBytes;
        public long DeltaRaw;
        public int DeltaChecks;
        public int NetPackets;
        public long NetBytes;
        public int NetMismatch;
        public int LagHitCount;
        public int Workers;
        public bool Threads;
        public int Heightfield;
        public int MeshTerrain;
        public int Boat;
        public int Door;
        public int HangingCrate;
        public int WallA;
        public int WallB;
        public int StandShape;
        public int CrouchShape;
        public long[] Cost = new long[(int)SoakPart.Count];
        public int[] ModesSeen = new int[16];
        public int MaxSleeping;
        public int SleepingBeforeBlast;
        public int AwakeAfterBlast;
        public int BulletsThrough;
        public int ProjectileHitCount;
        public int DestructibleHits;
        public float MaxJointError;
        public float MaxSpeed;
        public float MaxSpin;
        public float MaxBulletEnergy;
        public long BreakTickA = -1;
        public long BreakTickB = -1;
        public float MaxClothSpeed;
        public int MaxProjectiles;
        public long Breaks;

        public Soak(int workers, bool threads = false)
        {
            Workers = workers < 1 ? 1 : workers;
            Threads = threads;
            W = (World*)NativeMemory.AllocZeroed((nuint)sizeof(World));
            Sys = (CharacterSystem*)NativeMemory.AllocZeroed((nuint)sizeof(CharacterSystem));
            Ctx = (CharacterContext*)NativeMemory.AlignedAlloc((nuint)(sizeof(CharacterContext) * Workers), 64);
            NativeMemory.Clear(Ctx, (nuint)(sizeof(CharacterContext) * Workers));
            *W = World.Create(4096);
            *Sys = CharacterSystem.Create(Characters);
            for (int i = 0; i < Workers; i++) Ctx[i] = CharacterContext.Create(32, i);
            W->FixedDelta = Dt;
            Volumes = VolumeSet.Create(4);
            Walls = Destructibles.Create(4, 64);
            Shots = Projectiles.Create(1024);
            Hits = new Buf<ProjectileHit>(4096);
            RangeHits = new Buf<ProjectileHit>(4096);
            Cloth = Cloth.Create(512, 1024);
            Plat = PlatformerSystem.Create(Characters);
            Pads = new Buf<JumpPad>(1);
            Anchors = new Buf<V3>(Characters);
            BodyAnchors = new Buf<RopeAnchor>(1);
            CarIds = new Buf<int>(Cars);
            Chassis = new Buf<VehicleBody>(Cars);
            Specs = new Buf<VehicleSpec>(Cars);
            CarStates = new Buf<VehicleState>(Cars);
            CarInputs = new Buf<VehicleInput>(Cars);
            Wheels = new Buf<WheelState>(Cars * VehiclePresets.CarWheelCount);
            WheelSpecs = new Buf<WheelSpec>(Cars * VehiclePresets.CarWheelCount);
            WheelContacts = new Buf<WheelContact>(Cars * VehiclePresets.CarWheelCount);
            Telemetry = new Buf<VehicleTelemetry>(Cars);
            Table = new Buf<float>(VehiclePresets.CarTableLength);
            RagdollBodies = new Buf<int>(Ragdolls * Ragdoll.HumanoidBones);
            BulletIds = new Buf<int>(BulletCount);
            DoorIds = new Buf<int>(2);
            PlateIds = new Buf<int>(16);
            PyramidIds = new Buf<int>(16);
            NetIds = new Buf<int>(256);
            CharBodies = new Buf<int>(Characters);
            Rocks = new Buf<int>(4);
            PlanetProps = new Buf<int>(8);
            Build();
            History = PoseHistory.Create(64, 16);
            for (int i = 0; i < CharBodies.Length; i++) History.Track(CharBodies.Ptr[i]);
            for (int r = 0; r < Ragdolls; r++) History.Track(RagdollBodies.Ptr[r * Ragdoll.HumanoidBones + Ragdoll.Chest]);
            LagRays = new Buf<RayInput>(16);
            LagHits = new Buf<RayHit>(16);
            Quant = BodyQuant.Default(Dt);
            NetTable = new Buf<QBody>(NetIds.Length);
            NetTable.Length = NetIds.Length;
            Sender = StateSender.Create(NetIds.Length, 32);
            Receiver = StateReceiver.Create(NetIds.Length, 32);
            PacketCapacity = StatePacket.MaxPacketBytes(NetIds.Length, Quant);
            Packet = (byte*)NativeMemory.Alloc((nuint)PacketCapacity);
            EnsureDelta(W->SnapshotSize * 3);
        }

        public ref World World => ref *W;

        static float FieldHeight(float x, float z)
        {
            float h = 1.5f * M.Sin(0.13f * x) * M.Sin(0.21f * z);
            float dx = x - BasinCenter.x, dz = z - BasinCenter.z;
            float r2 = (dx * dx + dz * dz) / (BasinRadius * BasinRadius);
            if (r2 < 1f) h -= 7f * (1f - r2);
            return h;
        }

        static float MeshHeight(float x, float z) => 1.2f * M.Sin(0.11f * x + 0.3f) * M.Sin(0.17f * z);

        public static float TerrainGuess(float x, float z) => z < 0f ? FieldHeight(x, z) : MeshHeight(x, z);

        static Filter Layer(uint layer) => new Filter(layer, ~0u);

        int Static(V3 center, V3 half, uint layer = Solid, ushort material = 0)
        {
            int s = W->Shapes.AddBox(V3.Zero, half, Q.Identity);
            return W->AddStatic(s, new Pose(Q.Identity, center), Layer(layer), material);
        }

        int Dynamic(int shape, V3 at, Q rot, float mass, uint layer = Prop)
        {
            int b = W->AddDynamic(shape, new Pose(rot, at), mass, Layer(layer));
            NetIds.Add(b);
            return b;
        }

        void Build()
        {
            ref var w = ref *W;
            Span<float> field = stackalloc float[FieldX * FieldZ];
            for (int j = 0; j < FieldZ; j++)
                for (int i = 0; i < FieldX; i++)
                    field[i + j * FieldX] = FieldHeight(-Half + i * FieldScale, -Half + j * FieldScale);
            int fs = w.Shapes.AddHeightfield(field, FieldX, FieldZ, new V3(FieldScale, 1f, FieldScale));
            Heightfield = w.AddStatic(fs, new Pose(Q.Identity, new V3(-Half, 0f, -Half)), Layer(Terrain | Solid));
            Span<V3> mv = stackalloc V3[MeshX * MeshZ];
            Span<int> mi = stackalloc int[(MeshX - 1) * (MeshZ - 1) * 6];
            float cell = 2f * Half / (MeshX - 1);
            for (int j = 0; j < MeshZ; j++)
                for (int i = 0; i < MeshX; i++)
                {
                    float x = -Half + i * cell, z = j * cell;
                    mv[i + j * MeshX] = new V3(x, MeshHeight(x, z), z);
                }
            int k = 0;
            for (int j = 0; j < MeshZ - 1; j++)
                for (int i = 0; i < MeshX - 1; i++)
                {
                    int a = i + j * MeshX, b = a + MeshX, c = a + 1, d = b + 1;
                    mi[k++] = a; mi[k++] = b; mi[k++] = c;
                    mi[k++] = c; mi[k++] = b; mi[k++] = d;
                }
            int ms = w.Shapes.AddMesh(mv, mi);
            MeshTerrain = w.AddStatic(ms, Pose.Identity, Layer(Terrain | Solid));

            Static(new V3(0f, 3f, -Half - 1f), new V3(Half + 2f, 6f, 1f));
            Static(new V3(0f, 3f, Half + 1f), new V3(Half + 2f, 6f, 1f));
            Static(new V3(-Half - 1f, 3f, 0f), new V3(1f, 6f, Half + 2f));
            Static(new V3(Half + 1f, 3f, 0f), new V3(1f, 6f, Half + 2f));

            Volumes.Water.Add(new WaterVolume
            {
                Region = new Aabb(new V3(BasinCenter.x - BasinRadius, -12f, BasinCenter.z - BasinRadius), new V3(BasinCenter.x + BasinRadius, 6f, BasinCenter.z + BasinRadius)),
                Up = V3.Up,
                Surface = -0.5f,
                Density = 1000f,
                LinearDrag = 1f,
                AngularDrag = 1f,
                Current = new V3(0.3f, 0f, 0.2f),
                Filter = Filter.Default
            });
            Volumes.Water.Add(new WaterVolume
            {
                Region = new Aabb(new V3(64f, 0f, 52f), new V3(76f, 5f, 86f)),
                Up = V3.Up,
                Surface = 2.6f,
                Density = 1000f,
                LinearDrag = 1f,
                AngularDrag = 1f,
                Filter = Filter.Default
            });
            Volumes.Wind.Add(new WindVolume
            {
                Region = new Aabb(new V3(50f, -10f, 0f), new V3(96f, 60f, 40f)),
                Velocity = WindVelocity,
                Drag = 1.2f,
                Filter = Filter.Default
            });
            Volumes.Gravity.Add(new GravityZone
            {
                Region = new Aabb(PlanetCenter - new V3(20f), PlanetCenter + new V3(20f)),
                Kind = GravityKind.Point,
                Center = PlanetCenter,
                Strength = 9.81f,
                Radius = 20f,
                InnerRadius = PlanetRadius,
                Falloff = Falloff.Constant,
                Filter = Filter.Default
            });
            int planet = w.Shapes.AddSphere(V3.Zero, PlanetRadius);
            w.AddStatic(planet, new Pose(Q.Identity, PlanetCenter), Layer(Solid));

            int crate = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int small = w.Shapes.AddBox(V3.Zero, new V3(0.4f), Q.Identity);
            int ball = w.Shapes.AddSphere(V3.Zero, 0.45f);
            int capsule = w.Shapes.AddCapsule(new V3(0f, -0.4f, 0f), new V3(0f, 0.4f, 0f), 0.25f);
            for (int i = 0; i < 12; i++)
            {
                float a = i * 0.52f, r = 3f + (i % 4) * 3.2f;
                var at = new V3(BasinCenter.x + r * M.Cos(a), 1f + (i % 3), BasinCenter.z + r * M.Sin(a));
                Dynamic(crate, at, M.AxisAngle(V3.Up, a), 500f);
            }

            Span<V3> hull = stackalloc V3[8];
            hull[0] = new V3(-1.2f, 0.5f, -3f); hull[1] = new V3(1.2f, 0.5f, -3f); hull[2] = new V3(1.2f, 0.5f, 3f); hull[3] = new V3(-1.2f, 0.5f, 3f);
            hull[4] = new V3(-0.6f, -0.5f, -2.5f); hull[5] = new V3(0.6f, -0.5f, -2.5f); hull[6] = new V3(0.6f, -0.5f, 2.5f); hull[7] = new V3(-0.6f, -0.5f, 2.5f);
            Span<int> hi = stackalloc int[36];
            int[] tris = { 0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7 };
            for (int i = 0; i < 36; i++) hi[i] = tris[i];
            int boatShape = w.Shapes.AddClosedMesh(hull, hi);
            Boat = Dynamic(boatShape, new V3(-50f, 0.2f, -34f), Q.Identity, 400f * w.Shapes[boatShape].Mass.Volume);

            Span<V3> rock = stackalloc V3[6];
            rock[0] = new V3(0.9f, 0f, 0f); rock[1] = new V3(-0.9f, 0f, 0f); rock[2] = new V3(0f, 0.7f, 0f);
            rock[3] = new V3(0f, -0.7f, 0f); rock[4] = new V3(0f, 0f, 0.8f); rock[5] = new V3(0f, 0f, -0.8f);
            Span<int> ri = stackalloc int[24];
            int[] rt = { 0, 2, 4, 2, 1, 4, 1, 3, 4, 3, 0, 4, 2, 0, 5, 1, 2, 5, 3, 1, 5, 0, 3, 5 };
            for (int i = 0; i < 24; i++) ri[i] = rt[i];
            int rockShape = w.Shapes.AddClosedMesh(rock, ri);
            Rocks.Add(Dynamic(rockShape, new V3(10f, MeshHeight(10f, 30f) + 3f, 30f), M.AxisAngle(V3.Forward, 0.3f), 600f));
            Rocks.Add(Dynamic(rockShape, new V3(-10f, FieldHeight(-10f, -20f) + 3f, -20f), M.AxisAngle(V3.Right, 0.5f), 600f));
            Rocks.Add(Dynamic(rockShape, new V3(-10.4f, FieldHeight(-10f, -20f) + 5f, -20.2f), M.AxisAngle(V3.Up, 0.9f), 600f));

            int post = Static(new V3(-50f, 0f, -21f), new V3(0.3f, 4f, 0.3f));
            var ropeA = Cloth.Rope(new V3(-50f, 3.5f, -21.5f), new V3(-50f, 0.7f, -31f), 16, 2f, 1e-6f, 0.05f);
            Cloth.Pin(ropeA.First, new V3(-50f, 3.5f, -21.5f));
            Cloth.Attach(ropeA.Last, Boat, new V3(0f, 0.5f, 3f));

            Span<RagdollBone> bones = stackalloc RagdollBone[Ragdoll.HumanoidBones];
            Span<int> rshapes = stackalloc int[Ragdoll.HumanoidBones];
            Span<int> rbodies = stackalloc int[Ragdoll.HumanoidBones];
            Span<int> rjoints = stackalloc int[Ragdoll.HumanoidBones];
            Span<Pose> rpose = stackalloc Pose[Ragdoll.HumanoidBones];
            Ragdoll.Humanoid(1.8f, 70f, bones);
            Ragdoll.AddShapes(ref w.Shapes, bones, rshapes);
            for (int r = 0; r < Ragdolls; r++)
            {
                var root = r switch
                {
                    0 => new Pose(M.AxisAngle(V3.Right, 0.4f), new V3(-55f, 3f, -45f)),
                    1 => new Pose(M.AxisAngle(V3.Forward, 1.2f), new V3(-45f, 4f, -55f)),
                    2 => new Pose(M.AxisAngle(V3.Up, 0.7f), new V3(20f, 6f, 50f)),
                    _ => new Pose(M.AxisAngle(V3.Right, 1.5f), new V3(25f, 9f, 55f))
                };
                Ragdoll.BindPose(bones, root, rpose);
                Ragdoll.Create(ref w, bones, rshapes, rpose, new Filter(RagLayer, ~0u, -1 - r), rbodies, rjoints);
                for (int b = 0; b < Ragdoll.HumanoidBones; b++)
                {
                    RagdollBodies.Add(rbodies[b]);
                    NetIds.Add(rbodies[b]);
                }
            }

            for (int i = 0; i < 6; i++)
            {
                float a = i * 1.047f;
                var at = PlanetCenter + new V3(M.Cos(a) * 11f, (i % 3 - 1) * 5f, M.Sin(a) * 11f);
                PlanetProps.Add(Dynamic(i % 2 == 0 ? small : ball, at, Q.Identity, 40f));
            }

            for (int i = 0; i < 6; i++)
            {
                var at = new V3(60f + i * 4f, 3f + (i % 2), 12f + (i % 3) * 6f);
                Dynamic(small, at, M.AxisAngle(V3.Up, i * 0.3f), 4f);
            }

            for (int i = 0; i < 8; i++)
            {
                float x = -80f + i * 19f, z = -85f + (i % 3) * 10f;
                Dynamic(i % 3 == 0 ? ball : i % 3 == 1 ? crate : capsule, new V3(x, FieldHeight(x, z) + 4f, z), M.AxisAngle(V3.Forward, i * 0.4f), 30f);
            }

            Static(new V3(-10f, 0.5f, 20f), new V3(16f, 1f, 6f));
            var desc = DestructibleDesc.Default(2000f);
            desc.Absorb = 4f;
            desc.Anchored = 1;
            desc.AnchorStrength = 400f;
            desc.Reach = 2f;
            desc.Scatter = 0.3f;
            desc.Filter = Layer(Solid);
            var fa = Fracture.Bricks(ref w.Shapes, new V3(3f, 1.5f, 0.25f), 6, 3, 1, 600f);
            WallA = Walls.Add(ref w, fa, new Pose(Q.Identity, new V3(-20f, 3f, 20f)), desc);
            fa.Dispose();
            var descB = DestructibleDesc.Default(1500f);
            descB.Bonded = 1;
            descB.BondStrength = 200f;
            descB.Reach = 3f;
            descB.Scatter = 0.4f;
            descB.Filter = Layer(Solid);
            var fb = Fracture.Voronoi(ref w.Shapes, new V3(3f, 1.5f, 0.25f), 16, 0xB0A7ul, 600f);
            WallB = Walls.Add(ref w, fb, new Pose(Q.Identity, new V3(0f, 3f, 20f)), descB);
            fb.Dispose();
            Walls.Reserve(4, 64, 1024);

            int brick = w.Shapes.AddBox(V3.Zero, new V3(0.4f), Q.Identity);
            for (int row = 0; row < 4; row++)
                for (int c = 0; c < 4 - row; c++)
                    PyramidIds.Add(Dynamic(brick, new V3(3f + c * 0.82f + row * 0.41f, 1.9f + row * 0.8f, 24f), Q.Identity, 20f));

            Static(new V3(0f, 0.5f, 70f), new V3(20f, 1f, 10f));
            int plate = w.Shapes.AddBox(V3.Zero, new V3(1f, 1f, 0.005f), Q.Identity);
            for (int i = 0; i < 10; i++) PlateIds.Add(w.AddStatic(plate, new Pose(Q.Identity, new V3(-13.5f + i * 3f, 3f, 76f)), Layer(Solid)));
            int door = w.Shapes.AddBox(V3.Zero, new V3(1.5f, 1.5f, 0.01f), Q.Identity);
            for (int i = 0; i < 2; i++) DoorIds.Add(w.AddKinematic(door, new Pose(Q.Identity, new V3(-6f + i * 12f, 3f, 72f)), Layer(Solid)));
            int round = w.Shapes.AddBox(V3.Zero, new V3(0.02f, 0.02f, 0.06f), Q.Identity);
            for (int i = 0; i < BulletCount; i++)
            {
                int b = w.AddDynamic(round, new Pose(Q.Identity, Muzzle(i)), 0.05f, Layer(RoundLayer));
                w.SetBullet(b, true);
                BulletIds.Add(b);
            }

            Static(new V3(30f, 1f, -15f), new V3(8f, 1f, 8f));
            int postShape = w.Shapes.AddBox(V3.Zero, new V3(0.1f, 1.2f, 0.1f), Q.Identity);
            int hingePost = w.AddStatic(postShape, new Pose(Q.Identity, new V3(26f, 3.2f, -15f)), Layer(Solid));
            int leaf = w.Shapes.AddBox(V3.Zero, new V3(0.8f, 1f, 0.05f), Q.Identity);
            Door = Dynamic(leaf, new V3(26.9f, 3.2f, -15f), Q.Identity, 30f);
            var vertical = M.AxisAngle(new V3(0f, 0f, 1f), M.Pi * 0.5f);
            w.AddJoint(Joint.Hinge(hingePost, new Pose(vertical, new V3(0.1f, 0f, 0f)), Door, new Pose(vertical, new V3(-0.8f, 0f, 0f)), -1.5f, 1.5f));
            w.MotionRef(Door).Angular = new V3(0f, 2f, 0f);
            int weldA = Dynamic(crate, new V3(30f, 2.6f, -12f), Q.Identity, 20f);
            int weldB = Dynamic(crate, new V3(31f, 2.6f, -12f), Q.Identity, 20f);
            w.AddJoint(Joint.Fixed(weldA, new Pose(Q.Identity, new V3(0.5f, 0f, 0f)), weldB, new Pose(Q.Identity, new V3(-0.5f, 0f, 0f))));
            int prev = Joint.World;
            var top = new V3(34f, 8f, -15f);
            for (int i = 0; i < 3; i++)
            {
                var at = top - new V3(0f, 0.65f + i * 1.3f, 0f);
                int link = Dynamic(capsule, at, Q.Identity, 5f);
                var frameA = prev == Joint.World ? new Pose(Q.Identity, top) : new Pose(Q.Identity, new V3(0f, -0.65f, 0f));
                var bend = M.AxisAngle(new V3(0f, 0f, 1f), -M.Pi * 0.5f);
                w.AddJoint(Joint.ConeTwist(prev, new Pose(bend, frameA.pos), link, new Pose(bend, new V3(0f, 0.65f, 0f)), 0.6f, -0.3f, 0.3f));
                if (i == 0) w.MotionRef(link).Linear = new V3(3f, 0f, 1f);
                prev = link;
            }

            HangingCrate = Dynamic(crate, new V3(30f, 7.5f, -30f), Q.Identity, 20f);
            var ropeB = Cloth.Rope(new V3(30f, 14f, -30f), new V3(30f, 8f, -30f), 12, 1f, 1e-6f, 0.05f);
            Cloth.Pin(ropeB.First, new V3(30f, 14f, -30f));
            Cloth.Attach(ropeB.Last, HangingCrate, new V3(0f, 0.5f, 0f));
            w.MotionRef(HangingCrate).Linear = new V3(4f, 0f, 0f);

            Static(new V3(52f, 1f, 69f), new V3(12f, 2f, 17f));
            Static(new V3(70f, -0.5f, 69f), new V3(6f, 1f, 17f));
            Static(new V3(83f, 1f, 69f), new V3(7f, 2f, 17f));
            Static(new V3(89.5f, 4f, 69f), new V3(0.5f, 3f, 17f));
            Dynamic(crate, new V3(70f, 3f, 60f), Q.Identity, 300f);
            StandShape = w.Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
            CrouchShape = w.Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 0.7f, 0f), 0.5f);
            Plat.Params.StandShape = StandShape;
            Plat.Params.CrouchShape = CrouchShape;
            for (int i = 0; i < Characters; i++)
            {
                float z = 56f + i * 8f;
                int c = Sys->Add(ref w, StandShape, new Pose(Q.Identity, new V3(44f, 3.01f, z)), Layer(CharLayer), CharacterProperties.Default);
                Sys->Props.Ptr[c].Mass = 70f;
                Plat.Add(V3.Up);
                CharBodies.Add(Sys->Bodies.Ptr[c]);
                Anchors.Add(new V3(52f, 9f, z));
            }

            Static(new V3(-60f, 0.5f, 60f), new V3(28f, 1f, 28f));
            int chassisShape = w.Shapes.AddBox(V3.Zero, VehiclePresets.CarSize * 0.5f, Q.Identity);
            Table.Length = VehiclePresets.CarTableLength;
            VehiclePresets.WriteCarTable(new Span<float>(Table.Ptr, Table.Length), 0);
            Span<WheelSpec> ws = stackalloc WheelSpec[VehiclePresets.CarWheelCount];
            for (int v = 0; v < Cars; v++)
            {
                var at = new V3(-66f + (v % 2) * 12f, 2.3f, 54f + (v / 2) * 12f);
                int id = w.AddDynamic(chassisShape, new Pose(M.AxisAngle(V3.Up, v * 1.3f), at), VehiclePresets.CarMass, Layer(CarLayer));
                w.MotionRef(id).CenterOfMass = new Pose(Q.Identity, VehiclePresets.CarCenterOfMass);
                w.MotionRef(id).LinearDamping = 0f;
                w.MotionRef(id).AngularDamping = 0f;
                NetIds.Add(id);
                int first = v * VehiclePresets.CarWheelCount;
                var spec = VehiclePresets.Car(first, 0);
                VehiclePresets.WriteCarWheels(ws, 0, true, v % 2 == 1);
                for (int k2 = 0; k2 < ws.Length; k2++)
                {
                    ws[k2].Shape = WheelShapes.Ray;
                    ws[k2].Filter = new Filter(CarLayer, Terrain | Solid);
                    WheelSpecs.Add(ws[k2]);
                    Wheels.Add(default);
                    WheelContacts.Add(default);
                }
                spec.FirstWheel = first;
                spec.WheelCount = ws.Length;
                Specs.Add(spec);
                Chassis.Add(VehicleBody.Load(w.Bodies[id].Pose, w.MotionRef(id)));
                CarStates.Add(default);
                CarInputs.Add(default);
                Telemetry.Add(default);
                CarIds.Add(id);
            }

            var carPose = w.Bodies[CarIds.Ptr[0]].Pose;
            var mastTop = new V3(-0.6f, 2f, -1.5f);
            var flag = Cloth.Sheet(carPose.Apply(mastTop), carPose.rot * new V3(0f, 0f, -1f), new V3(0f, -1f, 0f), 1.6f, 1f, 12, 8, 0.6f, 1e-6f, 1e-3f, 0.03f);
            int rows = flag.Count / flag.Columns;
            Cloth.Attach(flag.At(0, 0), CarIds.Ptr[0], mastTop, 0f, false);
            Cloth.Attach(flag.At(0, rows - 1), CarIds.Ptr[0], mastTop - new V3(0f, 1f, 0f), 0f, false);
            Cloth.Damping = 0.5f;
            Cloth.Drag = 0.6f;
            Cloth.Friction = 0.4f;

            w.UpdateBroadphase();
            Sys->EnsureMaps(w);
            Sys->WriteBack(ref w);
            w.UpdateBroadphase();
        }

        public static V3 Muzzle(int i) => new V3(-13.5f + (i % 10) * 3f + (i >= 10 ? 0.4f : 0f), 3f + (i >= 10 ? 0.5f : 0f), 62f);

        static uint Hash(uint h)
        {
            h ^= h >> 16;
            h *= 0x7feb352du;
            h ^= h >> 15;
            h *= 0x846ca68bu;
            h ^= h >> 16;
            return h;
        }

        static float Unit(uint h) => (h & 0xffffff) * (1f / 16777216f);

        public void Inputs()
        {
            ref var w = ref *W;
            long t = w.Tick;
            for (int i = 0; i < DoorIds.Length; i++)
            {
                ref var m = ref w.Motions.Ptr[DoorIds.Ptr[i]];
                m.Linear = new V3(4f * M.Cos(t * 0.05f + i * 1.7f), 0f, 0f);
            }

            if (t == 60 || t == 660)
            {
                for (int i = 0; i < BulletIds.Length; i++)
                {
                    int b = BulletIds.Ptr[i];
                    ref var body = ref w.Bodies.Ptr[b];
                    body.Pose = new Pose(M.AxisAngle(V3.Up, i * 0.37f), Muzzle(i));
                    ref var m = ref w.Motions.Ptr[b];
                    m.Linear = new V3(0f, 0.5f, 200f);
                    m.Angular = new V3(40f + i, 70f, 10f);
                    w.Wake(b);
                    LaunchEnergy = M.Max(LaunchEnergy, Energy(m));
                }
            }

            if (t % 3 == 0)
            {
                for (int s = 0; s < 10; s++)
                {
                    uint h = Hash((uint)t * 0x9E3779B9u ^ (uint)s * 0x85EBCA6Bu);
                    ProjectileDesc d;
                    if (s < 5)
                    {
                        var dir = M.Normalize(new V3((Unit(h) - 0.5f) * 0.25f, 0.03f + Unit(Hash(h)) * 0.05f, 1f));
                        d = new ProjectileDesc(TurretA + new V3((s - 2) * 0.6f, 0f, 0f), dir * 60f, Filter.Default, -1, 120);
                        d.Mass = 0.2f;
                        d.Radius = s % 2 == 0 ? 0.05f : 0f;
                    }
                    else
                    {
                        float a = Unit(h) * M.Pi * 2f;
                        var dir = M.Normalize(new V3(M.Cos(a), -0.35f - Unit(Hash(h)) * 0.3f, M.Sin(a)));
                        d = new ProjectileDesc(TurretB, dir * 40f, Filter.Default, -1, 180);
                        d.Mass = 0.1f;
                        d.Restitution = 0.5f;
                        d.Bounces = 3;
                        d.LinearDrag = 0.05f;
                        d.QuadraticDrag = 0.002f;
                        d.Radius = s % 2 == 0 ? 0.04f : 0f;
                    }
                    d.User = (ulong)(t * 16 + s);
                    Shots.Spawn(d);
                }
            }

            int n = Characters;
            for (int i = 0; i < n; i++)
            {
                long lt = (t + i * 7) % 600;
                ref var input = ref Plat.Inputs.Ptr[i];
                var b = PlatformerButtons.None;
                var move = V3.Zero;
                if (lt >= 40 && lt < 140) move = new V3(1f, 0f, 0f);
                else if (lt >= 160 && lt < 300) move = new V3(1f, 0f, 0.05f * (i - 1.5f));
                else if (lt >= 300 && lt < 380) move = new V3(1f, 0f, 0f);
                else if (lt >= 400 && lt < 560) move = new V3(-1f, 0f, 0f);
                if (lt == 62 || lt == 400 || lt == 470) b |= PlatformerButtons.Jump;
                if (lt >= 64 && lt < 90) b |= PlatformerButtons.Interact;
                if (lt >= 120 && lt < 124) b |= PlatformerButtons.Jump;
                if (lt == 150 || lt == 430) b |= PlatformerButtons.Dash;
                if (lt >= 260 && lt < 300 && lt % 12 < 6) b |= PlatformerButtons.Jump;
                if (lt >= 470 && lt < 520) b |= PlatformerButtons.Jump;
                if (lt >= 540 && lt < 548) b |= PlatformerButtons.Crouch;
                input.Move = move;
                input.Look = move;
                input.Buttons = b;
            }

            for (int v = 0; v < Cars; v++)
            {
                ref var ci = ref CarInputs.Ptr[v];
                long phase = (t / 90 + v) & 3;
                ci.Throttle = phase == 3 ? 0f : 0.55f;
                ci.Brake = phase == 3 ? 0.5f : 0f;
                ci.Steering = 0.6f * M.Sin(t * 0.013f + v * 1.1f);
            }
        }

        public void CharacterRange(int k)
        {
            int per = (Characters + Workers - 1) / Workers;
            int s0 = Math.Min(Characters, k * per), s1 = Math.Min(Characters, s0 + per);
            if (s0 < s1) Plat.UpdateRange(ref *W, ref *Sys, ref Ctx[k], Env, s0, s1, Dt);
        }

        public PlatformerEnv Env => PlatformerEnv.From(Volumes, Pads, Anchors, BodyAnchors);

        public void CharactersTick()
        {
            ref var w = ref *W;
            ref var sys = ref *Sys;
            sys.UpdatePlatforms(w);
            sys.EnsureMaps(w);
            sys.BeginTick(w);
            if (Threads && Workers > 1)
            {
                var self = this;
                Parallel.For(0, Workers, k => self.CharacterRange(k));
            }
            else for (int k = 0; k < Workers; k++) CharacterRange(k);
            sys.ApplyDeferredOrdered(ref w, Ctx, Workers);
            Plat.ApplyShapes(ref w, sys, 0, Characters);
            sys.WriteBack(ref w);
            for (int i = 0; i < Characters; i++) ModesSeen[(int)Plat.States.Ptr[i].Mode]++;
        }

        public void VehicleRange(int k)
        {
            int per = (Cars + Workers - 1) / Workers;
            int a0 = Math.Min(Cars, k * per), a1 = Math.Min(Cars, a0 + per);
            if (a0 >= a1) return;
            VehicleWorld.Step(in *W,
                new ReadOnlySpan<int>(CarIds.Ptr, Cars),
                new Span<VehicleBody>(Chassis.Ptr, Cars),
                new ReadOnlySpan<VehicleSpec>(Specs.Ptr, Cars),
                new Span<VehicleState>(CarStates.Ptr, Cars),
                new ReadOnlySpan<VehicleInput>(CarInputs.Ptr, Cars),
                new Span<WheelState>(Wheels.Ptr, Wheels.Length),
                new ReadOnlySpan<WheelSpec>(WheelSpecs.Ptr, WheelSpecs.Length),
                new Span<WheelContact>(WheelContacts.Ptr, WheelContacts.Length),
                new Span<VehicleTelemetry>(Telemetry.Ptr, Cars),
                new ReadOnlySpan<float>(Table.Ptr, Table.Length),
                Dt, a0, a1);
        }

        public void VehiclesTick()
        {
            ref var w = ref *W;
            if (Threads && Workers > 1)
            {
                var self = this;
                Parallel.For(0, Workers, k => self.VehicleRange(k));
            }
            else for (int k = 0; k < Workers; k++) VehicleRange(k);
            var ids = new ReadOnlySpan<int>(CarIds.Ptr, Cars);
            var tel = new ReadOnlySpan<VehicleTelemetry>(Telemetry.Ptr, Cars);
            VehicleWorld.StoreMotions(in w, ids, new ReadOnlySpan<VehicleBody>(Chassis.Ptr, Cars), tel, 0, Cars);
            VehicleWorld.Wake(ref w, ids, tel);
            VehicleWorld.ApplyReactions(ref w, new ReadOnlySpan<VehicleSpec>(Specs.Ptr, Cars), tel, new ReadOnlySpan<WheelContact>(WheelContacts.Ptr, WheelContacts.Length));
        }

        int rangeKilled0, rangeKilled1, rangeKilled2, rangeKilled3;

        public void ProjectileRange(int k)
        {
            int n = Shots.Length;
            int s0 = (int)((long)n * k / Workers), s1 = (int)((long)n * (k + 1) / Workers);
            var job = Shots.Job(W->Gravity, Dt);
            int killed = 0;
            int count = s0 < s1 ? ProjectileKernels.StepRange(job, *W, s0, s1, RangeHits.Ptr + (long)s0 * Projectiles.MaxHitsPerTick, out killed) : 0;
            RangeCount(k) = count;
            RangeKilled(k) = killed;
        }

        int rangeCount0, rangeCount1, rangeCount2, rangeCount3;

        ref int RangeCount(int k)
        {
            switch (k & 3)
            {
                case 0: return ref rangeCount0;
                case 1: return ref rangeCount1;
                case 2: return ref rangeCount2;
                default: return ref rangeCount3;
            }
        }

        ref int RangeKilled(int k)
        {
            switch (k & 3)
            {
                case 0: return ref rangeKilled0;
                case 1: return ref rangeKilled1;
                case 2: return ref rangeKilled2;
                default: return ref rangeKilled3;
            }
        }

        public void ProjectilesTick()
        {
            ref var w = ref *W;
            Hits.Clear();
            int n = Shots.Length;
            if (n > 0)
            {
                RangeHits.Reserve(n * Projectiles.MaxHitsPerTick);
                Hits.Reserve(n * Projectiles.MaxHitsPerTick);
                int killed = 0;
                for (int k0 = 0; k0 < Workers; k0 += 4)
                {
                    int span = Math.Min(4, Workers - k0);
                    if (Threads && span > 1)
                    {
                        var self = this;
                        int baseK = k0;
                        Parallel.For(0, span, k => self.ProjectileRange(baseK + k));
                    }
                    else for (int k = 0; k < span; k++) ProjectileRange(k0 + k);
                    for (int k = 0; k < span; k++)
                    {
                        int kk = k0 + k;
                        int s0 = (int)((long)n * kk / Workers);
                        int c = RangeCount(kk);
                        if (c > 0) Buffer.MemoryCopy(RangeHits.Ptr + (long)s0 * Projectiles.MaxHitsPerTick, Hits.Ptr + Hits.Length, (long)c * sizeof(ProjectileHit), (long)c * sizeof(ProjectileHit));
                        Hits.Length += c;
                        killed += RangeKilled(kk);
                    }
                }
                Shots.Finish(killed);
            }
            if (Shots.Count > MaxProjectiles) MaxProjectiles = Shots.Count;
            ProjectileHitCount += Hits.Length;
            Projectiles.ApplyImpacts(ref w, Hits, 1f);
            for (int i = 0; i < Hits.Length; i++)
            {
                ref var h = ref Hits.Ptr[i];
                if (Walls.Find(h.Body) < 0) continue;
                Walls.Hit(new DestructionHit { Body = h.Body, Point = h.Position, Impulse = h.Mass * M.Length(h.Velocity) });
                DestructibleHits++;
            }
        }

        public void Blast()
        {
            ref var w = ref *W;
            if (w.Tick != BreakTick) return;
            var push = new Explosion { Center = BlastCenter, Radius = 12f, InnerRadius = 1f, Impulse = 120f, Up = V3.Up, UpwardBias = 0.3f, Falloff = Falloff.Linear, Filter = new Filter(~0u, ~RoundLayer) };
            Volumes.Explode(ref w, push);
            var crack = push;
            crack.Impulse = 4000f;
            Walls.Explode(w, crack);
        }

        public void Frame()
        {
            ref var w = ref *W;
            long c0 = Stopwatch.GetTimestamp();
            Inputs();
            Blast();
            long c1 = Stopwatch.GetTimestamp();
            CharactersTick();
            long c2 = Stopwatch.GetTimestamp();
            VehiclesTick();
            long c3 = Stopwatch.GetTimestamp();
            Volumes.Apply(ref w);
            long c4 = Stopwatch.GetTimestamp();
            Cloth.Step(ref Cloth, w, Dt, 4, WindVelocity * 0.5f, Workers);
            Cloth.ApplyPushes(ref w);
            long c5 = Stopwatch.GetTimestamp();
            ProjectilesTick();
            long c6 = Stopwatch.GetTimestamp();
            if (w.Tick == BreakTick - 10) SleepingBeforeBlast = CountSleeping(PyramidIds);
            w.Step(Workers);
            if (w.Tick == BreakTick + 10) AwakeAfterBlast = PyramidIds.Length - CountSleeping(PyramidIds);
            long c7 = Stopwatch.GetTimestamp();
            Walls.Update(ref w);
            Breaks += Walls.Breaks.Length;
            for (int i = 0; i < Walls.Breaks.Length; i++)
            {
                if (Walls.Breaks.Ptr[i].Destructible == WallA) BreakTickA = w.Tick;
                if (Walls.Breaks.Ptr[i].Destructible == WallB) BreakTickB = w.Tick;
            }
            long c8 = Stopwatch.GetTimestamp();
            Net();
            long c9 = Stopwatch.GetTimestamp();
            Cost[(int)SoakPart.Inputs] += c1 - c0;
            Cost[(int)SoakPart.Characters] += c2 - c1;
            Cost[(int)SoakPart.Vehicles] += c3 - c2;
            Cost[(int)SoakPart.Volumes] += c4 - c3;
            Cost[(int)SoakPart.Cloth] += c5 - c4;
            Cost[(int)SoakPart.Projectiles] += c6 - c5;
            Cost[(int)SoakPart.Step] += c7 - c6;
            Cost[(int)SoakPart.Destruction] += c8 - c7;
            Cost[(int)SoakPart.Net] += c9 - c8;
        }

        int CountSleeping(in Buf<int> ids)
        {
            int n = 0;
            for (int i = 0; i < ids.Length; i++)
                if (W->IsSleeping(ids.Ptr[i])) n++;
            return n;
        }

        void EnsureDelta(int bytes)
        {
            if (bytes <= DeltaCapacity) return;
            int cap = bytes * 2;
            byte* nb = (byte*)NativeMemory.AlignedAlloc((nuint)cap, 64);
            if (DeltaBase != null)
            {
                Buffer.MemoryCopy(DeltaBase, nb, cap, DeltaBaseLength);
                NativeMemory.AlignedFree(DeltaBase);
                NativeMemory.AlignedFree(DeltaCur);
                NativeMemory.AlignedFree(DeltaBack);
                NativeMemory.Free(DeltaOut);
            }
            DeltaBase = nb;
            DeltaCur = (byte*)NativeMemory.AlignedAlloc((nuint)cap, 64);
            DeltaBack = (byte*)NativeMemory.AlignedAlloc((nuint)cap, 64);
            DeltaOut = (byte*)NativeMemory.Alloc((nuint)SnapshotDelta.MaxEncodedSize(cap));
            DeltaCapacity = cap;
        }

        public void Net()
        {
            ref var w = ref *W;
            History.Record(w);
            long t = w.Tick;
            if (t > 8 && History.HasTick(t - 6))
            {
                LagRays.Clear();
                for (int i = 0; i < History.TrackedCount; i++)
                {
                    History.TryGetPose(t - 6, 0.5f, History.Tracked.Ptr[i], out var target);
                    var from = i < Characters ? new V3(60f, 12f, 40f) : TurretB;
                    LagRays.Add(new RayInput(from, target.pos + (target.pos - from) * 0.1f, Filter.Default));
                }
                LagHits.Reserve(LagRays.Length);
                LagHitCount += History.CastRays(w, t - 6, 0.5f, LagRays.Ptr, LagHits.Ptr, LagRays.Length);
            }
            if ((t & 1) == 0)
            {
                BodyStates.Capture(w, new ReadOnlySpan<int>(NetIds.Ptr, NetIds.Length), Quant, new Span<QBody>(NetTable.Ptr, NetTable.Length));
                var view = StateView.Around(w.Bodies.Ptr[CarIds.Ptr[0]].Pose.pos, 80f, 1400);
                int bytes = Sender.Write(new ReadOnlySpan<QBody>(NetTable.Ptr, NetTable.Length), t, Quant, view, Packet, PacketCapacity);
                if (bytes > 0)
                {
                    NetPackets++;
                    NetBytes += bytes;
                    if (Receiver.Receive(Packet, bytes, Quant, 0, out long got) < 0 || got != t) NetMismatch++;
                    else
                    {
                        var a = Sender.View(t);
                        var b = Receiver.Table(t);
                        for (int i = 0; i < a.Length; i++)
                            if (!BodyStates.Same(a[i], b[i])) NetMismatch++;
                        Sender.Ack(t);
                    }
                }
                else NetMismatch++;
            }
            if (t % 60 == 0)
            {
                int size = w.SnapshotSize;
                if (size > DeltaCapacity) EnsureDelta(size);
                w.Capture(DeltaCur);
                int n = SnapshotDelta.Encode(DeltaBase, DeltaBaseLength, DeltaCur, size, DeltaOut);
                int back = n > 0 ? SnapshotDelta.Decode(DeltaBase, DeltaBaseLength, DeltaOut, n, DeltaBack, DeltaCapacity) : -1;
                if (back != size || new ReadOnlySpan<byte>(DeltaBack, size).SequenceEqual(new ReadOnlySpan<byte>(DeltaCur, size)) == false) NetMismatch++;
                DeltaChecks++;
                DeltaBytes += n;
                DeltaRaw += size;
                var swap = DeltaBase;
                DeltaBase = DeltaCur;
                DeltaCur = swap;
                DeltaBaseLength = size;
            }
        }

        public ulong WorldDigest() => W->Digest(Workers);

        public ulong VehicleHash()
        {
            ulong q = VehicleDigest.Start;
            for (int v = 0; v < Cars; v++) q = VehicleDigest.Mix(q, in CarStates.Ptr[v]);
            for (int k = 0; k < Wheels.Length; k++) q = VehicleDigest.Mix(q, in Wheels.Ptr[k]);
            return VehicleDigest.Finish(q);
        }

        public ulong CharacterHash()
        {
            ulong h = Plat.Digest();
            for (int i = 0; i < Sys->Count; i++)
            {
                ref var b = ref Sys->States.Ptr[i];
                h = Bits(h, b.Pose.pos);
                h = Bits(h, b.Pose.rot);
                h = Bits(h, b.RelativeVelocity);
                h = Bits(h, b.ParentVelocity);
                h = PyHash.Mix(h ^ (uint)b.GroundHit.Body);
                h = PyHash.Mix(h ^ (b.IsGrounded ? 1u : 0u));
            }
            return h;
        }

        static ulong Bits(ulong h, float f) => PyHash.Mix(h ^ *(uint*)&f);

        static ulong Bits(ulong h, V3 v) => Bits(Bits(Bits(h, v.x), v.y), v.z);

        static ulong Bits(ulong h, Q q) => Bits(Bits(Bits(Bits(h, q.x), q.y), q.z), q.w);

        public ulong PartsDigest()
        {
            ulong h = PyHash.Mix(Walls.Digest());
            h = PyHash.Mix(h ^ Shots.Digest());
            h = PyHash.Mix(h ^ Cloth.Digest());
            h = PyHash.Mix(h ^ CharacterHash());
            h = PyHash.Mix(h ^ VehicleHash());
            return h;
        }

        public void Digests(out ulong world, out ulong parts)
        {
            long c0 = Stopwatch.GetTimestamp();
            world = WorldDigest();
            parts = PartsDigest();
            Cost[(int)SoakPart.Digest] += Stopwatch.GetTimestamp() - c0;
        }

        public static ulong[] Run(int ticks, int workers)
        {
            using var s = new Soak(workers);
            var outp = new ulong[ticks * 2];
            for (int t = 0; t < ticks; t++)
            {
                s.Frame();
                s.Digests(out outp[2 * t], out outp[2 * t + 1]);
            }
            return outp;
        }

        public int CheckInvariants(out int which, out float value)
        {
            ref var w = ref *W;
            which = -1;
            value = 0f;
            for (int b = 0; b < w.Bodies.Length; b++)
            {
                ref var body = ref w.Bodies.Ptr[b];
                if (!body.IsAlive) continue;
                ref var m = ref w.Motions.Ptr[b];
                var p = body.Pose.pos;
                if (!Finite(p) || !Finite(body.Pose.rot) || !Finite(m.Linear) || !Finite(m.Angular)) { which = b; return 1; }
                if (!body.IsDynamic) continue;
                if (MathF.Abs(p.x) > 200f || MathF.Abs(p.z) > 200f || p.y < -30f || p.y > 150f) { which = b; value = p.y; return 2; }
                float speed = M.Length(m.Linear);
                bool bullet = (body.Flags & BodyFlags.Bullet) != 0;
                if (bullet)
                {
                    float energy = Energy(m);
                    if (energy > MaxBulletEnergy) MaxBulletEnergy = energy;
                    if (speed > 201f || energy > LaunchEnergy * 1.01f + 2f) { which = b; value = energy; return 3; }
                }
                else
                {
                    float reach = 0.5f * M.Length(w.Shapes[body.Shape].LocalBounds.Extents);
                    float spin = M.Length(m.Angular) * reach;
                    if (spin > MaxSpin) MaxSpin = spin;
                    if (speed > MaxSpeed) MaxSpeed = speed;
                    if (speed > 90f || spin > 90f) { which = b; value = M.Max(speed, spin); return 3; }
                }
                var com = body.Pose.Apply(m.CenterOfMass.pos);
                if (MathF.Abs(com.x) < Half - 3f && MathF.Abs(com.z) < Half - 3f)
                {
                    float floor = TerrainBelow(com.x, com.z);
                    if (com.y < floor - 0.3f) { which = b; value = com.y - floor; return 4; }
                }
            }
            for (int j = 0; j < w.Joints.Length; j++)
            {
                ref var jt = ref w.Joints.Ptr[j];
                if (jt.Enabled == 0 || jt.Broken != 0) continue;
                if (jt.Type != JointType.BallSocket && jt.Type != JointType.Hinge && jt.Type != JointType.Fixed) continue;
                var pa = jt.BodyA >= 0 ? w.Bodies.Ptr[jt.BodyA].Pose.Apply(jt.FrameA.pos) : jt.FrameA.pos;
                var pb = jt.BodyB >= 0 ? w.Bodies.Ptr[jt.BodyB].Pose.Apply(jt.FrameB.pos) : jt.FrameB.pos;
                float e = M.Distance(pa, pb);
                if (e > MaxJointError) MaxJointError = e;
                if (!(e < 0.5f)) { which = j; value = e; return 5; }
            }
            for (int i = 0; i < Cloth.Length; i++)
            {
                var p = Cloth.Position(i);
                var v = Cloth.Velocity(i);
                if (!Finite(p) || !Finite(v)) { which = i; return 6; }
                float sp = M.Length(v);
                if (sp > MaxClothSpeed) MaxClothSpeed = sp;
                if (sp > 150f || MathF.Abs(p.x) > 200f || p.y < -30f || p.y > 150f) { which = i; value = sp; return 7; }
            }
            for (int i = 0; i < Shots.Length; i++)
            {
                if (!Shots.IsAlive(i)) continue;
                var p = Shots.Position(i);
                var v = Shots.Velocity(i);
                if (!Finite(p) || !Finite(v)) { which = i; return 8; }
                if (M.Length(v) > 200f) { which = i; value = M.Length(v); return 9; }
            }
            for (int i = 0; i < Hits.Length; i++)
                if (!Finite(Hits.Ptr[i].Position) || !Finite(Hits.Ptr[i].Normal)) { which = i; return 10; }
            for (int i = 0; i < Characters; i++)
            {
                var p = Sys->States.Ptr[i].Pose.pos;
                if (!Finite(p) || p.y < -5f || p.y > 60f || MathF.Abs(p.x) > 200f || MathF.Abs(p.z) > 200f) { which = i; value = p.y; return 11; }
                if (p.y < TerrainBelow(p.x, p.z) - 0.3f) { which = i; value = p.y; return 12; }
            }
            for (int i = 0; i < LagHits.Length && i < LagRays.Length; i++)
                if (!Finite(LagHits.Ptr[i].Position)) { which = i; return 13; }
            int sleeping = 0;
            for (int b = 0; b < w.Bodies.Length; b++)
                if (w.Bodies.Ptr[b].IsAlive && w.Bodies.Ptr[b].IsDynamic && w.IsSleeping(b)) sleeping++;
            if (sleeping > MaxSleeping) MaxSleeping = sleeping;
            for (int i = 0; i < BulletIds.Length; i++)
            {
                var p = w.Bodies.Ptr[BulletIds.Ptr[i]].Pose.pos;
                if (p.z > 76.5f && MathF.Abs(p.x) < 15f && p.y > 2f && p.y < 4f && i < 10) { which = i; value = p.z; BulletsThrough++; return 14; }
            }
            return NetMismatch > 0 ? 15 : 0;
        }

        public float LaunchEnergy;

        static float Energy(in Motion m)
        {
            float lin = m.InvMass > 0f ? 0.5f * M.Dot(m.Linear, m.Linear) / m.InvMass : 0f;
            var a = m.Angular;
            var ii = m.InvInertia;
            float rot = 0.5f * ((ii.x > 0f ? a.x * a.x / ii.x : 0f) + (ii.y > 0f ? a.y * a.y / ii.y : 0f) + (ii.z > 0f ? a.z * a.z / ii.z : 0f));
            return lin + rot;
        }

        public float TerrainBelow(float x, float z)
        {
            if (z < 0f)
            {
                float fx = (x + Half) / FieldScale, fz = (z + Half) / FieldScale;
                int i = (int)fx, j = (int)fz;
                if (i < 0 || j < 0 || i >= FieldX - 1 || j >= FieldZ - 1) return float.MinValue;
                var hp = W->Shapes.Heights.Ptr + W->Shapes[W->Bodies.Ptr[Heightfield].Shape].Data;
                float a = hp[i + j * FieldX], b = hp[i + 1 + j * FieldX], c = hp[i + (j + 1) * FieldX], d = hp[i + 1 + (j + 1) * FieldX];
                return M.Min(M.Min(a, b), M.Min(c, d));
            }
            var ray = new RayInput(new V3(x, 60f, z), new V3(x, -60f, z), new Filter(~0u, Terrain));
            return W->CastRay(ray, out var hit) ? hit.Position.y : float.MinValue;
        }

        static bool Finite(float f) => !float.IsNaN(f) && !float.IsInfinity(f);

        static bool Finite(V3 v) => Finite(v.x) && Finite(v.y) && Finite(v.z);

        static bool Finite(Q q) => Finite(q.x) && Finite(q.y) && Finite(q.z) && Finite(q.w);

        public sealed class Snapshot : IDisposable
        {
            public byte* World;
            public byte* Walls;
            public byte* Shots;
            public byte* Cloth;
            public CharacterSnapshot Chars;
            public Buf<PlatformerState> Plat;
            public Buf<VehicleState> CarStates;
            public Buf<WheelState> Wheels;
            public Buf<VehicleBody> Chassis;
            public long Tick;

            public void Dispose()
            {
                NativeMemory.AlignedFree(World);
                NativeMemory.AlignedFree(Walls);
                NativeMemory.AlignedFree(Shots);
                NativeMemory.AlignedFree(Cloth);
                Chars.Dispose();
                Plat.Dispose();
                CarStates.Dispose();
                Wheels.Dispose();
                Chassis.Dispose();
            }
        }

        public Snapshot Capture()
        {
            var s = new Snapshot
            {
                World = (byte*)NativeMemory.AlignedAlloc((nuint)W->SnapshotSize, 64),
                Walls = (byte*)NativeMemory.AlignedAlloc((nuint)Math.Max(64, Walls.SnapshotSize), 64),
                Shots = (byte*)NativeMemory.AlignedAlloc((nuint)Math.Max(64, Shots.SnapshotSize), 64),
                Cloth = (byte*)NativeMemory.AlignedAlloc((nuint)Math.Max(64, Cloth.SnapshotSize), 64),
                Chars = new CharacterSnapshot { States = new Buf<CharacterState>(8), Props = new Buf<CharacterProperties>(8), Stateful = new Buf<StatefulHit>(64), StatefulCounts = new Buf<int>(8), Platforms = new Buf<TrackedTransform>(1), RestStates = new Buf<CharacterRestState>(8) },
                Plat = new Buf<PlatformerState>(8),
                CarStates = new Buf<VehicleState>(Cars),
                Wheels = new Buf<WheelState>(Wheels.Length),
                Chassis = new Buf<VehicleBody>(Cars),
                Tick = W->Tick
            };
            W->Capture(s.World);
            Walls.Capture(s.Walls);
            Shots.Capture(s.Shots);
            Cloth.Capture(s.Cloth);
            Sys->Save(ref s.Chars);
            Plat.Save(ref s.Plat);
            s.CarStates.CopyFrom(CarStates);
            s.Wheels.CopyFrom(Wheels);
            s.Chassis.CopyFrom(Chassis);
            return s;
        }

        public void Restore(Snapshot s)
        {
            W->Restore(s.World);
            Walls.Restore(s.Walls);
            Shots.Restore(s.Shots);
            Cloth.Restore(s.Cloth);
            Sys->Restore(s.Chars);
            Plat.Restore(s.Plat);
            CarStates.CopyFrom(s.CarStates);
            Wheels.CopyFrom(s.Wheels);
            Chassis.CopyFrom(s.Chassis);
            Sys->EnsureMaps(*W);
            W->UpdateBroadphase();
        }

        public void Dispose()
        {
            for (int i = 0; i < Workers; i++) Ctx[i].Dispose();
            NativeMemory.AlignedFree(Ctx);
            Sys->Dispose();
            NativeMemory.Free(Sys);
            W->Dispose();
            NativeMemory.Free(W);
            Volumes.Dispose();
            Walls.Dispose();
            Shots.Dispose();
            Hits.Dispose();
            RangeHits.Dispose();
            Cloth.Dispose();
            Plat.Dispose();
            Pads.Dispose();
            Anchors.Dispose();
            BodyAnchors.Dispose();
            CarIds.Dispose();
            Chassis.Dispose();
            Specs.Dispose();
            CarStates.Dispose();
            CarInputs.Dispose();
            Wheels.Dispose();
            WheelSpecs.Dispose();
            WheelContacts.Dispose();
            Telemetry.Dispose();
            Table.Dispose();
            RagdollBodies.Dispose();
            BulletIds.Dispose();
            DoorIds.Dispose();
            PlateIds.Dispose();
            PyramidIds.Dispose();
            NetIds.Dispose();
            CharBodies.Dispose();
            Rocks.Dispose();
            PlanetProps.Dispose();
            History.Dispose();
            LagRays.Dispose();
            LagHits.Dispose();
            NetTable.Dispose();
            Sender.Dispose();
            Receiver.Dispose();
            NativeMemory.Free(Packet);
            NativeMemory.AlignedFree(DeltaBase);
            NativeMemory.AlignedFree(DeltaCur);
            NativeMemory.AlignedFree(DeltaBack);
            NativeMemory.Free(DeltaOut);
        }
    }
}
