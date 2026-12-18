using System;
using Py.Vehicles;

namespace Py.Vehicles.Testing
{
    public sealed class WorldFleet : IDisposable
    {
        public const uint GroundLayer = 1u;
        public const uint CarLayer = 2u;
        public World World;
        public readonly int Count;
        public readonly int Ground;
        public readonly int[] BodyIds;
        public readonly VehicleBody[] Chassis;
        public readonly VehicleSpec[] Specs;
        public readonly VehicleState[] States;
        public readonly VehicleInput[] Inputs;
        public readonly WheelState[] Wheels;
        public readonly WheelSpec[] WheelSpecs;
        public readonly WheelContact[] Contacts;
        public readonly VehicleTelemetry[] Telemetry;
        public readonly float[] Table;
        public float[] SurfaceGrip = Array.Empty<float>();
        public const int ParallelStoreMin = 8192;
        public bool UseWorldStep;

        public WorldFleet(int count, bool shapeWheels = false, bool cylinderWheels = false, float spacing = 6f, float height = 0.75f, bool addGround = true, bool wheelsHitGroundOnly = false)
        {
            World = World.Create(count + 16);
            World.DynamicTree.Layered = true;
            Count = count;
            Ground = -1;
            if (addGround)
            {
                int plane = World.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(2000f, 0.5f, 2000f), Q.Identity);
                Ground = World.AddStatic(plane, Pose.Identity, new Filter(GroundLayer, 0xffffffffu));
            }

            int chassisShape = World.Shapes.AddBox(V3.Zero, VehiclePresets.CarSize * 0.5f, Q.Identity);
            int wheelShape = cylinderWheels ? WheelShapes.AddWheel(ref World.Shapes, 0.35f, 0.25f) : shapeWheels ? WheelShapes.AddRoundWheel(ref World.Shapes, 0.35f) : WheelShapes.Ray;
            BodyIds = new int[count];
            Chassis = new VehicleBody[count];
            Specs = new VehicleSpec[count];
            States = new VehicleState[count];
            Inputs = new VehicleInput[count];
            Wheels = new WheelState[count * VehiclePresets.CarWheelCount];
            WheelSpecs = new WheelSpec[count * VehiclePresets.CarWheelCount];
            Contacts = new WheelContact[count * VehiclePresets.CarWheelCount];
            Telemetry = new VehicleTelemetry[count];
            Table = new float[VehiclePresets.CarTableLength];
            VehiclePresets.WriteCarTable(Table, 0);
            int side = Math.Max(1, (int)MathF.Ceiling(MathF.Sqrt(count)));
            for (int v = 0; v < count; v++)
            {
                int first = v * VehiclePresets.CarWheelCount;
                Specs[v] = VehiclePresets.Car(first, 0);
                VehiclePresets.WriteCarWheels(WheelSpecs, first, true, false);
                for (int w = 0; w < VehiclePresets.CarWheelCount; w++)
                {
                    WheelSpecs[first + w].Shape = wheelShape;
                    if (wheelsHitGroundOnly)
                    {
                        WheelSpecs[first + w].Filter = new Filter(GroundLayer, GroundLayer);
                    }
                }

                V3 position = new V3((v % side) * spacing, height, (v / side) * spacing * 2f);
                int id = World.AddDynamic(chassisShape, new Pose(Q.Identity, position), VehiclePresets.CarMass, new Filter(CarLayer, 0xffffffffu));
                World.MotionRef(id).CenterOfMass = new Pose(Q.Identity, VehiclePresets.CarCenterOfMass);
                World.MotionRef(id).LinearDamping = 0f;
                World.MotionRef(id).AngularDamping = 0f;
                BodyIds[v] = id;
            }
        }

        public ref Body Body(int v) => ref World.BodyRef(BodyIds[v]);

        public ref Motion Motion(int v) => ref World.MotionRef(BodyIds[v]);

        public void Step(float deltaTime, bool parallel = false)
        {
            World.UpdateBroadphase();
            if (parallel)
            {
                StepParallel(deltaTime);
            }
            else
            {
                VehicleWorld.Step(in World, BodyIds, Chassis, Specs, States, Inputs, Wheels, WheelSpecs, Contacts, Telemetry, Table, SurfaceGrip, deltaTime, 0, Count);
            }

            if (!parallel || Count < ParallelStoreMin)
            {
                VehicleWorld.StoreMotions(in World, BodyIds, Chassis, Telemetry, 0, Count);
            }

            VehicleWorld.Wake(ref World, BodyIds, Telemetry);
            VehicleWorld.ApplyReactions(ref World, Specs, Telemetry, Contacts);
            if (UseWorldStep)
            {
                World.FixedDelta = deltaTime;
                World.Step(parallel ? System.Environment.ProcessorCount : 1);
            }
            else
            {
                IntegrateAll(ref World, deltaTime);
            }
        }

        void StepParallel(float deltaTime)
        {
            int chunks = Environment.ProcessorCount * 4;
            int size = (Count + chunks - 1) / chunks;
            World world = World;
            float[] grip = SurfaceGrip;
            System.Threading.Tasks.Parallel.For(0, chunks, c =>
            {
                int start = c * size;
                int end = Math.Min(Count, start + size);
                if (start < end)
                {
                    VehicleWorld.Step(in world, BodyIds, Chassis, Specs, States, Inputs, Wheels, WheelSpecs, Contacts, Telemetry, Table, grip, deltaTime, start, end);
                }
            });
            if (Count < ParallelStoreMin)
            {
                return;
            }

            System.Threading.Tasks.Parallel.For(0, chunks, c =>
            {
                int start = c * size;
                int end = Math.Min(Count, start + size);
                if (start < end)
                {
                    VehicleWorld.StoreMotions(in world, BodyIds, Chassis, Telemetry, start, end);
                }
            });
        }

        public static void IntegrateAll(ref World world, float deltaTime)
        {
            for (int i = 0; i < world.Pushes.Length; i++)
            {
                ref Push push = ref world.Pushes[i];
                ref Body body = ref world.BodyRef(push.Body);
                ref Motion motion = ref world.MotionRef(push.Body);
                motion.Linear += push.Impulse * motion.InvMass;
                Q frame = body.Pose.rot * motion.CenterOfMass.rot;
                motion.Angular += (M.Conjugate(frame) * push.AngularImpulse) * motion.InvInertia;
            }

            world.Pushes.Clear();
            for (int i = 0; i < world.BodyCount; i++)
            {
                ref Body body = ref world.BodyRef(i);
                if (!body.IsAlive || !body.IsDynamic)
                {
                    continue;
                }

                ref Motion motion = ref world.MotionRef(i);
                bool kinematic = (body.Flags & BodyFlags.Kinematic) != 0;
                if (!kinematic && (body.Mode & Modes.NoGravity) == 0)
                {
                    motion.Linear += world.Gravity * (motion.GravityFactor * deltaTime);
                }

                Q frame = body.Pose.rot * motion.CenterOfMass.rot;
                V3 omega = frame * motion.Angular;
                V3 com = body.Pose.Apply(motion.CenterOfMass.pos) + motion.Linear * deltaTime;
                Q rotation = M.Integrate(body.Pose.rot, omega, deltaTime);
                motion.Angular = M.Conjugate(rotation * motion.CenterOfMass.rot) * omega;
                body.Pose.rot = rotation;
                body.Pose.pos = com - rotation * motion.CenterOfMass.pos;
            }
        }

        public ulong Digest()
        {
            ulong hash = VehicleDigest.Start;
            for (int v = 0; v < Count; v++)
            {
                hash = VehicleDigest.Mix(hash, VehicleBody.Load(Body(v).Pose, Motion(v)));
                hash = VehicleDigest.Mix(hash, in States[v]);
            }

            for (int w = 0; w < Wheels.Length; w++)
            {
                hash = VehicleDigest.Mix(hash, in Wheels[w]);
            }

            return hash;
        }

        public void Dispose() => World.Dispose();
    }
}
