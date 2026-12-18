using System;
using Py.Vehicles.Testing;

namespace Py.Vehicles.Bench
{
    public static unsafe partial class Methods
    {
        static ulong hashSink;

        sealed class WorldScene : IDisposable
        {
            public readonly WorldFleet Fleet;
            public readonly VehicleBody[] Chassis;
            public readonly VehicleState[] States;
            public readonly WheelState[] WheelStates;
            public readonly WheelContact[] Contacts;
            public readonly WheelCast[] Casts = new WheelCast[Wheels];
            public readonly V3[] Points = new V3[Wheels];
            public readonly RayHit[] RayHits = new RayHit[Wheels];
            public readonly CastHit[] CastHits = new CastHit[Wheels];

            public WorldScene(bool shapeWheels, bool mesh = false)
            {
                Fleet = new WorldFleet(Cars, shapeWheels: shapeWheels, spacing: 5f, addGround: !mesh, wheelsHitGroundOnly: true);
                if (mesh)
                {
                    AddTerrain(ref Fleet.World);
                }

                Fleet.UseWorldStep = true;
                for (int v = 0; v < Cars; v++)
                {
                    Fleet.Specs[v].Substeps = 2;
                }

                for (int frame = 0; frame < 30; frame++)
                {
                    for (int v = 0; v < Cars; v++)
                    {
                        ref VehicleInput input = ref Fleet.Inputs[v];
                        input.Throttle = ((frame + v) % 120) < 80 ? 1f : 0f;
                        input.Steering = ((v & 3) - 1.5f) * 0.4f;
                    }

                    Fleet.Step(Dt);
                }

                Chassis = (VehicleBody[])Fleet.Chassis.Clone();
                States = (VehicleState[])Fleet.States.Clone();
                WheelStates = (WheelState[])Fleet.Wheels.Clone();
                Contacts = (WheelContact[])Fleet.Contacts.Clone();
                ulong s = 0xD1B54A32D192ED03ul;
                for (int v = 0; v < Cars; v++)
                {
                    ref Body body = ref Fleet.Body(v);
                    for (int w = 0; w < VehiclePresets.CarWheelCount; w++)
                    {
                        int i = v * VehiclePresets.CarWheelCount + w;
                        ref WheelSpec spec = ref Fleet.WheelSpecs[i];
                        Q rotation = body.Pose.rot * spec.SuspensionRotation;
                        WheelCast cast;
                        cast.Origin = body.Pose.Apply(spec.SuspensionPosition);
                        cast.Direction = rotation * V3.Down;
                        cast.Rotation = rotation;
                        cast.Length = spec.SuspensionMaxLength;
                        cast.Radius = spec.Radius;
                        cast.Width = spec.Width;
                        cast.Filter = spec.Filter;
                        cast.Shape = spec.Shape;
                        cast.IgnoreBody = Fleet.BodyIds[v];
                        Casts[i] = cast;
                        Points[i] = cast.Origin + cast.Direction * spec.Radius;
                        float fraction = Next(ref s);
                        RayHits[i] = new RayHit { Fraction = fraction, Body = i & 63, Material = 0 };
                        CastHits[i] = new CastHit { Fraction = fraction, Body = i & 63, Material = 0 };
                    }
                }
            }

            static void AddTerrain(ref World world)
            {
                const int Columns = 340;
                const int Rows = 660;
                const float Cell = 0.5f;
                V3[] vertices = new V3[(Columns + 1) * (Rows + 1)];
                int[] indices = new int[Columns * Rows * 6];
                for (int z = 0; z <= Rows; z++)
                {
                    for (int x = 0; x <= Columns; x++)
                    {
                        vertices[z * (Columns + 1) + x] = new V3(x * Cell - 5f, 0f, z * Cell - 5f);
                    }
                }

                int n = 0;
                for (int z = 0; z < Rows; z++)
                {
                    for (int x = 0; x < Columns; x++)
                    {
                        int a = z * (Columns + 1) + x;
                        int b = a + 1;
                        int c = a + Columns + 1;
                        int d = c + 1;
                        indices[n++] = a;
                        indices[n++] = c;
                        indices[n++] = b;
                        indices[n++] = b;
                        indices[n++] = c;
                        indices[n++] = d;
                    }
                }

                int shape = world.Shapes.AddMesh(vertices, indices);
                world.AddStatic(shape, Pose.Identity, new Filter(WorldFleet.GroundLayer, 0xffffffffu));
            }

            public void Restore()
            {
                Chassis.CopyTo(Fleet.Chassis, 0);
                States.CopyTo(Fleet.States, 0);
                WheelStates.CopyTo(Fleet.Wheels, 0);
                Contacts.CopyTo(Fleet.Contacts, 0);
            }

            public void Dispose() => Fleet.Dispose();
        }

        static void RunApi(string filter, Scene s)
        {
            Report(filter, "FrictionCurve.MaximumGrip", "call", new GripOp { S = s });
            Report(filter, "VehicleSpec.VirtualScaleForLength", "call", new ScaleOp { S = s });
            Report(filter, "VehicleMath.InverseRotate", "call", new InverseRotateOp { S = s });
            Report(filter, "VehicleMath.AroundY", "call", new AroundOp { S = s });
            Report(filter, "VehicleMath.TurnY", "call", new TurnOp { S = s });
            Report(filter, "VehicleMath.Basis", "call", new BasisOp { S = s });
            Report(filter, "VehicleMath.StepTowards", "call", new TowardsOp { S = s });
            Report(filter, "VehicleBody.PointVelocity", "call", new BodyVelocityOp { S = s });
            Report(filter, "VehicleBody.MultiplyInverseInertia", "call", new InertiaOp { S = s });
            Report(filter, "VehicleBody.MultiplyInverseInertia frame", "call", new InertiaFrameOp { S = s });
            Report(filter, "VehicleBody.ApplyLinearImpulse", "call", new LinearImpulseOp { S = s });
            Report(filter, "VehicleBody.ApplyAngularImpulse", "call", new AngularImpulseOp { S = s });
            Report(filter, "VehicleBody.ApplyAngularImpulse frame", "call", new AngularFrameOp { S = s });
            Report(filter, "VehicleBody.EffectiveMass frame", "call", new MassFrameOp { S = s });
            Report(filter, "VehicleBody.FromBox", "call", new FromBoxOp { S = s });
            Report(filter, "VehicleDigest.Mix uint", "call", new MixUintOp { S = s });
            Report(filter, "VehicleDigest.Mix float", "call", new MixFloatOp { S = s });
            Report(filter, "VehicleDigest.Mix V3", "call", new MixV3Op { S = s });
            Report(filter, "VehicleDigest.Mix Q", "call", new MixQOp { S = s });
            Report(filter, "VehicleDigest.Mix VehicleBody", "vehicle", new MixBodyOp { S = s });
            Report(filter, "VehicleDigest.Mix VehicleState", "vehicle", new MixStateOp { S = s });
            Report(filter, "VehicleDigest.Mix WheelState", "wheel", new MixWheelOp { S = s });
            Report(filter, "VehicleDigest.Finish", "call", new FinishOp { S = s });
            Report(filter, "VehiclePresets.WriteCarTable", "call", new TableOp());
            Report(filter, "VehiclePresets.Car", "call", new CarOp());
            Report(filter, "VehiclePresets.WriteCarWheels", "vehicle", new CarWheelsOp { S = s });
            Report(filter, "VehiclePresets.CarBody", "call", new CarBodyOp { S = s });
            Report(filter, "WheelShapes.AddWheel", "call", new AddWheelOp());
            Report(filter, "WheelShapes.AddRoundWheel", "call", new AddRoundOp());
            Report(filter, "VehicleWorld.IsSolid", "call", new SolidOp { S = s });

            if (!Wanted(filter, "VehicleBody.Load") && !Wanted(filter, "VehicleBody.Store") && !Wanted(filter, "VehicleWorld.Load")
                && !Wanted(filter, "VehicleWorld.PointVelocity") && !Wanted(filter, "VehicleWorld.Step rays") && !Wanted(filter, "VehicleWorld.Step round") && !Wanted(filter, "VehicleWorld.Step mesh") && !Wanted(filter, "WorldGround.CastWheel mesh")
                && !Wanted(filter, "WorldGround.CastWheel ray") && !Wanted(filter, "WorldGround.CastWheel round") && !Wanted(filter, "World.CastRays wheels") && !Wanted(filter, "World.CastRays wheels mesh")
                && !Wanted(filter, "SolidRayCollector.Add") && !Wanted(filter, "SolidCastCollector.Add") && !Wanted(filter, "VehicleWorld.ApplyReactions")
                && !Wanted(filter, "VehicleWorld.Store") && !Wanted(filter, "VehicleWorld.Wake"))
            {
                return;
            }

            using WorldScene rays = new WorldScene(false);
            using WorldScene round = new WorldScene(true);
            using WorldScene mesh = new WorldScene(false, true);
            Report(filter, "VehicleBody.Load", "vehicle", new BodyLoadOp { W = rays });
            Report(filter, "VehicleBody.Store", "vehicle", new BodyStoreOp { W = rays, Motions = new Motion[Cars] });
            Report(filter, "VehicleWorld.Load", "vehicle", new WorldLoadOp { W = rays });
            Report(filter, "VehicleWorld.PointVelocity", "wheel", new WorldVelocityOp { W = rays });
            Report(filter, "VehicleWorld.ApplyReactions contacts", "wheel", new ReactionsOp { W = rays });
            Report(filter, "VehicleWorld.ApplyReactions skip", "vehicle", new ReactionsSkipOp { W = rays });
            Report(filter, "VehicleWorld.Store serial", "vehicle", new WorldStoreOp { W = rays });
            Report(filter, "VehicleWorld.StoreMotions", "vehicle", new StoreMotionsOp { W = rays });
            Report(filter, "VehicleWorld.Wake", "vehicle", new WakeOp { W = rays });
            Report(filter, "VehicleWorld.Step rays", "vehicle", new WorldStepOp { W = rays });
            Report(filter, "VehicleWorld.Step round", "vehicle", new WorldStepOp { W = round });
            Report(filter, "VehicleWorld.Step mesh", "vehicle", new WorldStepOp { W = mesh });
            Report(filter, "WorldGround.CastWheel ray", "wheel", new GroundCastOp { W = rays });
            Report(filter, "WorldGround.CastWheel round", "wheel", new GroundCastOp { W = round });
            Report(filter, "WorldGround.CastWheel mesh", "wheel", new GroundCastOp { W = mesh });
            Report(filter, "World.CastRays wheels", "wheel", new BatchCastOp { W = rays, Rays = new RayCastInput[Wheels], Hits = new RayCastHit[Wheels] });
            Report(filter, "World.CastRays wheels mesh", "wheel", new BatchCastOp { W = mesh, Rays = new RayCastInput[Wheels], Hits = new RayCastHit[Wheels] });
            Report(filter, "SolidRayCollector.Add", "call", new RayCollectOp { W = rays });
            Report(filter, "SolidCastCollector.Add", "call", new CastCollectOp { W = rays });
        }

        static bool Wanted(string filter, string name) =>
            filter.Length == 0 || name.IndexOf(filter, StringComparison.OrdinalIgnoreCase) >= 0;

        struct GripOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                FrictionCurve curve = FrictionCurve.Road;
                float[] inputs = S.Inputs;
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    total += curve.MaximumGrip(inputs[i]);
                }

                sink += total;
                return Wheels;
            }
        }

        struct ScaleOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                float[] inputs = S.Inputs;
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    total += VehicleSpec.VirtualScaleForLength(inputs[i] * 8f);
                }

                sink += total;
                return Wheels;
            }
        }

        struct InverseRotateOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    total += VehicleMath.InverseRotate(f.Bodies[i >> 2].Rotation, S.Frames[i].Forward).x;
                }

                sink += total;
                return Wheels;
            }
        }

        struct AroundOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                float[] inputs = S.Inputs;
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    total += VehicleMath.AroundY(inputs[i]).w;
                }

                sink += total;
                return Wheels;
            }
        }

        struct TurnOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                float[] inputs = S.Inputs;
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    total += VehicleMath.TurnY(f.Bodies[i >> 2].Rotation, inputs[i]).w;
                }

                sink += total;
                return Wheels;
            }
        }

        struct BasisOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                float total = 0f;
                for (int v = 0; v < Cars; v++)
                {
                    VehicleMath.Basis(f.Bodies[v].Rotation, out V3 right, out V3 up, out V3 forward);
                    total += right.x + up.y + forward.z;
                }

                sink += total;
                return Cars;
            }
        }

        struct TowardsOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                float[] inputs = S.Inputs;
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    total += VehicleMath.StepTowards(inputs[i], inputs[(i + 1) & (Wheels - 1)], 0.1f);
                }

                sink += total;
                return Wheels;
            }
        }

        struct BodyVelocityOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    ref VehicleBody body = ref f.Bodies[i >> 2];
                    total += body.PointVelocity(S.Frames[i].Tread, body.Position).z;
                }

                sink += total;
                return Wheels;
            }
        }

        struct InertiaOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    total += f.Bodies[i >> 2].MultiplyInverseInertia(S.Frames[i].Forward).y;
                }

                sink += total;
                return Wheels;
            }
        }

        struct InertiaFrameOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    ref VehicleBody body = ref f.Bodies[i >> 2];
                    total += body.MultiplyInverseInertia(body.Rotation, S.Frames[i].Forward).y;
                }

                sink += total;
                return Wheels;
            }
        }

        struct LinearImpulseOp : IOp
        {
            public Scene S;

            public void Reset() => S.Restore();

            public int Run()
            {
                Fleet f = S.Fleet;
                for (int i = 0; i < Wheels; i++)
                {
                    f.Bodies[i >> 2].ApplyLinearImpulse(S.Frames[i].Forward * 0.001f);
                }

                return Wheels;
            }
        }

        struct AngularImpulseOp : IOp
        {
            public Scene S;

            public void Reset() => S.Restore();

            public int Run()
            {
                Fleet f = S.Fleet;
                for (int i = 0; i < Wheels; i++)
                {
                    f.Bodies[i >> 2].ApplyAngularImpulse(S.Frames[i].Forward * 0.001f);
                }

                return Wheels;
            }
        }

        struct AngularFrameOp : IOp
        {
            public Scene S;

            public void Reset() => S.Restore();

            public int Run()
            {
                Fleet f = S.Fleet;
                for (int i = 0; i < Wheels; i++)
                {
                    ref VehicleBody body = ref f.Bodies[i >> 2];
                    body.ApplyAngularImpulse(body.Rotation, S.Frames[i].Forward * 0.001f);
                }

                return Wheels;
            }
        }

        struct MassFrameOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    ref VehicleBody body = ref f.Bodies[i >> 2];
                    total += body.EffectiveMass(body.Rotation, S.Frames[i].Forward, S.Frames[i].Tread, body.Position);
                }

                sink += total;
                return Wheels;
            }
        }

        struct FromBoxOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                float total = 0f;
                for (int v = 0; v < Cars; v++)
                {
                    ref VehicleBody body = ref f.Bodies[v];
                    float scale = 1f + S.Inputs[v];
                    total += VehicleBody.FromBox(body.Position, body.Rotation, VehiclePresets.CarMass * scale, VehiclePresets.CarSize * scale, VehiclePresets.CarCenterOfMass).InverseInertia.x;
                }

                sink += total;
                return Cars;
            }
        }

        struct MixUintOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                ulong h = VehicleDigest.Start;
                for (int i = 0; i < Wheels; i++)
                {
                    h = VehicleDigest.Mix(h, (uint)i);
                }

                hashSink ^= h;
                return Wheels;
            }
        }

        struct MixFloatOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                float[] inputs = S.Inputs;
                ulong h = VehicleDigest.Start;
                for (int i = 0; i < Wheels; i++)
                {
                    h = VehicleDigest.Mix(h, inputs[i]);
                }

                hashSink ^= h;
                return Wheels;
            }
        }

        struct MixV3Op : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                ulong h = VehicleDigest.Start;
                for (int i = 0; i < Wheels; i++)
                {
                    h = VehicleDigest.Mix(h, S.Frames[i].Forward);
                }

                hashSink ^= h;
                return Wheels;
            }
        }

        struct MixQOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                ulong h = VehicleDigest.Start;
                for (int v = 0; v < Cars; v++)
                {
                    h = VehicleDigest.Mix(h, f.Bodies[v].Rotation);
                }

                hashSink ^= h;
                return Cars;
            }
        }

        struct MixBodyOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                ulong h = VehicleDigest.Start;
                for (int v = 0; v < Cars; v++)
                {
                    h = VehicleDigest.Mix(h, in f.Bodies[v]);
                }

                hashSink ^= h;
                return Cars;
            }
        }

        struct MixStateOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                ulong h = VehicleDigest.Start;
                for (int v = 0; v < Cars; v++)
                {
                    h = VehicleDigest.Mix(h, in f.States[v]);
                }

                hashSink ^= h;
                return Cars;
            }
        }

        struct MixWheelOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                ulong h = VehicleDigest.Start;
                for (int i = 0; i < Wheels; i++)
                {
                    h = VehicleDigest.Mix(h, in f.Wheels[i]);
                }

                hashSink ^= h;
                return Wheels;
            }
        }

        struct FinishOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                ulong h = 0;
                for (int i = 0; i < Wheels; i++)
                {
                    h += VehicleDigest.Finish((ulong)i * 0x9E3779B97F4A7C15ul);
                }

                hashSink ^= h;
                return Wheels;
            }
        }

        struct TableOp : IOp
        {
            public void Reset()
            {
            }

            public int Run()
            {
                Span<float> table = stackalloc float[VehiclePresets.CarTableLength * 8];
                for (int i = 0; i < 64; i++)
                {
                    VehiclePresets.WriteCarTable(table, (i & 7) * VehiclePresets.CarTableLength);
                }

                sink += table[3];
                return 64;
            }
        }

        struct CarOp : IOp
        {
            public void Reset()
            {
            }

            public int Run()
            {
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    total += VehiclePresets.Car(i * VehiclePresets.CarWheelCount, 0).VirtualScale;
                }

                sink += total;
                return Wheels;
            }
        }

        struct CarWheelsOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                WheelSpec[] specs = S.Fleet.WheelSpecs;
                for (int v = 0; v < Cars; v++)
                {
                    VehiclePresets.WriteCarWheels(specs, v * VehiclePresets.CarWheelCount, true, (v & 1) != 0);
                }

                return Cars;
            }
        }

        struct CarBodyOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Fleet f = S.Fleet;
                float total = 0f;
                for (int v = 0; v < Cars; v++)
                {
                    total += VehiclePresets.CarBody(f.Bodies[v].Position, f.Bodies[v].Rotation).InverseMass;
                }

                sink += total;
                return Cars;
            }
        }

        struct AddWheelOp : IOp
        {
            ShapeStore shapes;

            public void Reset()
            {
                shapes.Dispose();
                shapes = ShapeStore.Create();
            }

            public int Run()
            {
                int last = 0;
                for (int i = 0; i < 64; i++)
                {
                    last = WheelShapes.AddWheel(ref shapes, 0.3f + (i & 3) * 0.02f, 0.25f);
                }

                sink += last;
                return 64;
            }
        }

        struct AddRoundOp : IOp
        {
            ShapeStore shapes;

            public void Reset()
            {
                shapes.Dispose();
                shapes = ShapeStore.Create();
            }

            public int Run()
            {
                int last = 0;
                for (int i = 0; i < 64; i++)
                {
                    last = WheelShapes.AddRoundWheel(ref shapes, 0.3f + (i & 3) * 0.02f);
                }

                sink += last;
                return 64;
            }
        }

        struct SolidOp : IOp
        {
            public Scene S;

            public void Reset()
            {
            }

            public int Run()
            {
                float[] inputs = S.Inputs;
                int solid = 0;
                for (int i = 0; i < Wheels; i++)
                {
                    solid += VehicleWorld.IsSolid((CollisionResponse)(inputs[i] * 4f)) ? 1 : 0;
                }

                sink += solid;
                return Wheels;
            }
        }

        struct BodyLoadOp : IOp
        {
            public WorldScene W;

            public void Reset()
            {
            }

            public int Run()
            {
                WorldFleet f = W.Fleet;
                VehicleBody[] chassis = f.Chassis;
                for (int v = 0; v < Cars; v++)
                {
                    int id = f.BodyIds[v];
                    chassis[v] = VehicleBody.Load(f.World.BodyRef(id).Pose, f.World.MotionRef(id));
                }

                return Cars;
            }
        }

        struct BodyStoreOp : IOp
        {
            public WorldScene W;
            public Motion[] Motions;

            public void Reset()
            {
            }

            public int Run()
            {
                VehicleBody[] chassis = W.Chassis;
                Motion[] motions = Motions;
                for (int v = 0; v < Cars; v++)
                {
                    chassis[v].Store(ref motions[v]);
                }

                return Cars;
            }
        }

        struct WorldLoadOp : IOp
        {
            public WorldScene W;

            public void Reset()
            {
            }

            public int Run()
            {
                WorldFleet f = W.Fleet;
                VehicleWorld.Load(in f.World, f.BodyIds, f.Chassis, 0, Cars);
                return Cars;
            }
        }

        struct ReactionsOp : IOp
        {
            public WorldScene W;

            public void Reset()
            {
            }

            public int Run()
            {
                VehicleWorld.ApplyReactions(ref W.Fleet.World, W.Contacts);
                return Wheels;
            }
        }

        struct ReactionsSkipOp : IOp
        {
            public WorldScene W;

            public void Reset()
            {
            }

            public int Run()
            {
                WorldFleet f = W.Fleet;
                VehicleWorld.ApplyReactions(ref f.World, f.Specs, f.Telemetry, W.Contacts);
                return Cars;
            }
        }

        struct WorldStoreOp : IOp
        {
            public WorldScene W;

            public void Reset()
            {
            }

            public int Run()
            {
                WorldFleet f = W.Fleet;
                VehicleWorld.Store(ref f.World, f.BodyIds, f.Chassis, f.Specs, f.Telemetry, 0, Cars);
                f.World.Pushes.Clear();
                return Cars;
            }
        }

        struct StoreMotionsOp : IOp
        {
            public WorldScene W;

            public void Reset()
            {
            }

            public int Run()
            {
                WorldFleet f = W.Fleet;
                VehicleWorld.StoreMotions(in f.World, f.BodyIds, f.Chassis, f.Telemetry, 0, Cars);
                return Cars;
            }
        }

        struct WakeOp : IOp
        {
            public WorldScene W;

            public void Reset()
            {
            }

            public int Run()
            {
                WorldFleet f = W.Fleet;
                VehicleWorld.Wake(ref f.World, f.BodyIds, f.Telemetry);
                f.World.Pushes.Clear();
                return Cars;
            }
        }

        struct WorldVelocityOp : IOp
        {
            public WorldScene W;

            public void Reset()
            {
            }

            public int Run()
            {
                WorldFleet f = W.Fleet;
                V3[] points = W.Points;
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    total += VehicleWorld.PointVelocity(in f.World, f.BodyIds[i >> 2], points[i]).z;
                }

                sink += total;
                return Wheels;
            }
        }

        struct WorldStepOp : IOp
        {
            public WorldScene W;

            public void Reset() => W.Restore();

            public int Run()
            {
                WorldFleet f = W.Fleet;
                VehicleWorld.Step(in f.World, f.BodyIds, f.Chassis, f.Specs, f.States, f.Inputs, f.Wheels, f.WheelSpecs, f.Contacts, f.Telemetry, f.Table, Dt, 0, Cars);
                return Cars;
            }
        }

        struct BatchCastOp : IOp
        {
            public WorldScene W;
            public RayCastInput[] Rays;
            public RayCastHit[] Hits;

            public void Reset()
            {
                WheelCast[] casts = W.Casts;
                for (int i = 0; i < Wheels; i++)
                {
                    ref WheelCast cast = ref casts[i];
                    float reach = cast.Length + cast.Radius;
                    Rays[i] = new RayCastInput { Origin = cast.Origin, Direction = cast.Direction, MaxDistance = reach, Filter = cast.Filter, IgnoreBody = cast.IgnoreBody };
                }
            }

            public int Run()
            {
                fixed (RayCastInput* rays = Rays)
                fixed (RayCastHit* hits = Hits)
                {
                    W.Fleet.World.CastRays(rays, hits, 0, Wheels);
                }

                sink += Hits[Wheels - 1].Distance;
                return Wheels;
            }
        }

        struct GroundCastOp : IOp
        {
            public WorldScene W;

            public void Reset()
            {
            }

            public int Run()
            {
                WorldGround ground = new WorldGround(in W.Fleet.World);
                WheelCast[] casts = W.Casts;
                int hits = 0;
                float total = 0f;
                for (int i = 0; i < Wheels; i++)
                {
                    if (ground.CastWheel(in casts[i], out WheelGroundHit hit))
                    {
                        hits++;
                        total += hit.Distance;
                    }
                }

                sink += total + hits;
                return Wheels;
            }
        }

        struct RayCollectOp : IOp
        {
            public WorldScene W;

            public void Reset()
            {
            }

            public int Run()
            {
                RayHit[] hits = W.RayHits;
                Material* materials = W.Fleet.World.Materials.Ptr;
                int kept = 0;
                for (int i = 0; i < Wheels; i += 4)
                {
                    SolidRayCollector collector = new SolidRayCollector(materials);
                    kept += collector.Add(in hits[i]) ? 1 : 0;
                    kept += collector.Add(in hits[i + 1]) ? 1 : 0;
                    kept += collector.Add(in hits[i + 2]) ? 1 : 0;
                    kept += collector.Add(in hits[i + 3]) ? 1 : 0;
                }

                sink += kept;
                return Wheels;
            }
        }

        struct CastCollectOp : IOp
        {
            public WorldScene W;

            public void Reset()
            {
            }

            public int Run()
            {
                CastHit[] hits = W.CastHits;
                Material* materials = W.Fleet.World.Materials.Ptr;
                int kept = 0;
                for (int i = 0; i < Wheels; i += 4)
                {
                    SolidCastCollector collector = new SolidCastCollector(materials);
                    kept += collector.Add(in hits[i]) ? 1 : 0;
                    kept += collector.Add(in hits[i + 1]) ? 1 : 0;
                    kept += collector.Add(in hits[i + 2]) ? 1 : 0;
                    kept += collector.Add(in hits[i + 3]) ? 1 : 0;
                }

                sink += kept;
                return Wheels;
            }
        }
    }
}
