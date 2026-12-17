using System;
using Py.Vehicles.Testing;
using Xunit;

namespace Py.Vehicles.Tests
{
    public unsafe class AllocationTests
    {
        const float Dt = 1f / 60f;

        static float Kernels(Fleet fleet, Span<float> table, Span<WheelSpec> wheels, ref ShapeStore shapes, int round)
        {
            float total = 0f;
            ulong hash = VehicleDigest.Start;
            FrictionCurve curve = FrictionCurve.Road;
            for (int v = 0; v < fleet.Count; v++)
            {
                ref VehicleBody body = ref fleet.Bodies[v];
                float x = (v + round) * 0.01f;
                Q frame = body.Rotation * body.InertiaRotation;
                V3 point = body.Position + new V3(x, -0.3f, 1f);
                total += curve.MaximumGrip(x) + curve.Evaluate(x);
                total += VehicleSpec.VirtualScaleForLength(4f + x);
                total += VehicleMath.InverseRotate(body.Rotation, V3.Forward).x;
                total += VehicleMath.AroundY(x).w + VehicleMath.TurnY(body.Rotation, x).w;
                VehicleMath.Basis(body.Rotation, out V3 right, out V3 up, out V3 forward);
                total += right.x + up.y + forward.z + VehicleMath.StepTowards(x, 1f, 0.1f);
                total += body.PointVelocity(point, body.Position).z;
                total += body.MultiplyInverseInertia(V3.Up).y + body.MultiplyInverseInertia(frame, V3.Up).y;
                total += body.EffectiveMass(V3.Forward, point, body.Position) + body.EffectiveMass(frame, V3.Forward, point, body.Position);
                VehicleBody copy = body;
                copy.ApplyLinearImpulse(V3.Forward);
                copy.ApplyAngularImpulse(V3.Up);
                copy.ApplyAngularImpulse(frame, V3.Up);
                copy.ApplyImpulse(V3.Forward, point, body.Position);
                Motion motion = default;
                copy.Store(ref motion);
                VehicleBody loaded = VehicleBody.Load(new Pose(body.Rotation, body.Position), motion);
                total += loaded.LinearVelocity.z + VehicleBody.FromBox(body.Position, body.Rotation, 1000f + x, VehiclePresets.CarSize, V3.Zero).InverseMass;
                total += VehiclePresets.CarBody(body.Position, body.Rotation).InverseMass + VehiclePresets.Car(0, 0).VirtualScale;
                VehiclePresets.WriteCarTable(table, 0);
                VehiclePresets.WriteCarWheels(wheels, 0, true, (v & 1) != 0);
                total += VehicleWorld.IsSolid((CollisionResponse)(v & 3)) ? 1f : 0f;
                hash = VehicleDigest.Mix(hash, (uint)v);
                hash = VehicleDigest.Mix(hash, x);
                hash = VehicleDigest.Mix(hash, point);
                hash = VehicleDigest.Mix(hash, body.Rotation);
                hash = VehicleDigest.Mix(hash, in body);
                hash = VehicleDigest.Mix(hash, in fleet.States[v]);
                hash = VehicleDigest.Mix(hash, in fleet.Wheels[v * VehiclePresets.CarWheelCount]);
                VehicleSimulation.WheelPose(in body, in fleet.WheelSpecs[v * VehiclePresets.CarWheelCount], in fleet.Wheels[v * VehiclePresets.CarWheelCount], out V3 position, out Q rotation);
                total += position.y + rotation.w;
            }

            total += WheelShapes.AddWheel(ref shapes, 0.35f, 0.25f) + WheelShapes.AddRoundWheel(ref shapes, 0.35f);
            ImpulseTotal sink = default;
            VehicleBatch.ApplyReactions(fleet.Contacts, ref sink);
            hash ^= VehicleDigest.Of(fleet.Bodies, fleet.States, fleet.Wheels);
            return total + sink.Linear.y + (VehicleDigest.Finish(hash) & 1);
        }

        [Fact]
        public void EveryVehicleKernelAllocatesNothing()
        {
            Fleet fleet = new Fleet(32);
            PlaneGround ground = PlaneGround.Flat;
            for (int f = 0; f < 30; f++)
            {
                fleet.Inputs[f & 31].Throttle = 1f;
                fleet.Step(ref ground, Dt);
            }

            Span<float> table = stackalloc float[VehiclePresets.CarTableLength];
            Span<WheelSpec> wheels = stackalloc WheelSpec[VehiclePresets.CarWheelCount];
            ShapeStore shapes = ShapeStore.Create();
            float total = 0f;
            for (int round = 0; round < 4; round++)
            {
                total += Kernels(fleet, table, wheels, ref shapes, round);
            }

            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int round = 4; round < 40; round++)
            {
                total += Kernels(fleet, table, wheels, ref shapes, round);
            }

            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            shapes.Dispose();
            Assert.Equal(0L, allocated);
            Assert.True(float.IsFinite(total));
        }

        static float WorldQueries(WorldFleet fleet, Span<VehicleBody> chassis)
        {
            float total = 0f;
            WorldGround ground = new WorldGround(in fleet.World);
            VehicleWorld.Load(in fleet.World, fleet.BodyIds, chassis, 0, fleet.Count);
            for (int v = 0; v < fleet.Count; v++)
            {
                int id = fleet.BodyIds[v];
                V3 origin = chassis[v].Position;
                total += VehicleWorld.PointVelocity(in fleet.World, id, origin + V3.Forward).x;
                WheelCast ray = new WheelCast { Origin = origin, Direction = V3.Down, Rotation = Q.Identity, Length = 1f, Radius = 0.35f, Filter = Filter.Default, Shape = WheelShapes.Ray, IgnoreBody = id };
                if (ground.CastWheel(in ray, out WheelGroundHit hit))
                {
                    total += hit.Distance;
                }

                SolidRayCollector rays = new SolidRayCollector(fleet.World.Materials.Ptr);
                total += rays.Add(new RayHit { Fraction = 0.5f, Body = id }) ? 1f : 0f;
                SolidCastCollector casts = new SolidCastCollector(fleet.World.Materials.Ptr);
                total += casts.Add(new CastHit { Fraction = 0.5f, Body = id }) ? 1f : 0f;
            }

            return total;
        }

        [Fact]
        public void AWarmWorldFrameAllocatesNothing()
        {
            using WorldFleet fleet = new WorldFleet(16, spacing: 6f);
            fleet.UseWorldStep = true;
            VehicleBody[] chassis = new VehicleBody[fleet.Count];
            float total = 0f;
            for (int f = 0; f < 30; f++)
            {
                fleet.Inputs[f & 15].Throttle = 1f;
                fleet.Step(Dt);
                total += WorldQueries(fleet, chassis);
            }

            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int f = 30; f < 120; f++)
            {
                fleet.Step(Dt);
                VehicleWorld.Step(in fleet.World, fleet.BodyIds, chassis, fleet.Specs, fleet.States, fleet.Inputs, fleet.Wheels, fleet.WheelSpecs, fleet.Contacts, fleet.Telemetry, fleet.Table, Dt, 0, fleet.Count);
                total += WorldQueries(fleet, chassis);
            }

            Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
            Assert.True(float.IsFinite(total));
        }
    }
}
