using System;
using System.Runtime.CompilerServices;

namespace Py.Vehicles
{
    public static class WheelShapes
    {
        public const int Ray = -1;
        public const int DefaultSides = 6;
        public const float DefaultBevel = 0.05f;

        public static int AddWheel(ref ShapeStore shapes, float radius, float width, int sides = DefaultSides, float bevel = DefaultBevel)
        {
            float half = width * 0.5f;
            float rounding = M.Min(bevel, M.Min(radius, half) * 0.5f);
            return shapes.AddCylinder(V3.Zero, M.AxisAngle(V3.Forward, M.HalfPi), radius, half, sides, rounding);
        }

        public static int AddRoundWheel(ref ShapeStore shapes, float radius) => shapes.AddSphere(V3.Zero, radius);
    }

    public unsafe struct WorldGround : IWheelGround
    {
        public World World;
        public float* SurfaceGrip;
        public int SurfaceCount;

        public WorldGround(in World world)
        {
            World = world;
            SurfaceGrip = null;
            SurfaceCount = 0;
        }

        public WorldGround(in World world, float* surfaceGrip, int surfaceCount)
        {
            World = world;
            SurfaceGrip = surfaceGrip;
            SurfaceCount = surfaceGrip == null ? 0 : surfaceCount;
        }

        public bool CastWheel(in WheelCast cast, out WheelGroundHit hit)
        {
            hit = default;
            V3 point;
            V3 normal;
            int body;
            ushort surface;
            float distance;
            if (cast.Shape < 0)
            {
                float reach = cast.Length + cast.Radius;
                var input = new RayInput(cast.Origin, cast.Origin + cast.Direction * reach, cast.Filter, cast.IgnoreBody);
                var collector = new SolidRayCollector(World.Materials.Ptr);
                if (!World.CastRay(input, ref collector))
                {
                    return false;
                }

                point = collector.Hit.Position;
                normal = collector.Hit.Normal;
                body = collector.Hit.Body;
                surface = collector.Hit.Material;
                distance = collector.Hit.Fraction * reach - cast.Radius;
                if (distance < 0f)
                {
                    distance = 0f;
                }
            }
            else
            {
                var input = new CastInput(cast.Shape, new Pose(cast.Rotation, cast.Origin), cast.Direction * cast.Length, cast.Filter, cast.IgnoreBody);
                var collector = new SolidCastCollector(World.Materials.Ptr);
                if (!World.CastShape(input, ref collector))
                {
                    return false;
                }

                point = collector.Hit.Position;
                normal = collector.Hit.Normal;
                body = collector.Hit.Body;
                surface = collector.Hit.Material;
                distance = collector.Hit.Fraction * cast.Length;
            }

            hit.Point = point;
            hit.Normal = normal;
            hit.Body = body;
            hit.Distance = distance;
            hit.BodyVelocity = VehicleWorld.PointVelocity(in World, body, point);
            hit.Surface = surface;
            hit.GripLoss = GripLoss(hit.Surface);
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal readonly float GripLoss(uint surface)
        {
            if (surface >= (uint)SurfaceCount) return 0f;
            float grip = SurfaceGrip[surface];
            return grip >= 1f ? 0f : grip <= 0f ? 1f : 1f - grip;
        }
    }

    internal unsafe struct BatchedGround : IWheelGround
    {
        public WorldGround Inner;
        public RayCastHit* Hits;
        public float* Reach;
        public int Next;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static void Ray(in WheelCast cast, out RayCastInput ray, out float reach)
        {
            reach = cast.Length + cast.Radius;
            ray.Origin = cast.Origin;
            ray.Direction = cast.Origin + cast.Direction * reach - cast.Origin;
            ray.MaxDistance = 1f;
            ray.Filter = cast.Filter;
            ray.IgnoreBody = cast.IgnoreBody;
        }

        public bool CastWheel(in WheelCast cast, out WheelGroundHit hit)
        {
            if (cast.Shape >= 0)
            {
                return Inner.CastWheel(in cast, out hit);
            }

            int i = Next++;
            ref RayCastHit ray = ref Hits[i];
            if (ray.Body < 0)
            {
                hit = default;
                return false;
            }

            float distance = ray.Distance * Reach[i] - cast.Radius;
            hit.Point = ray.Point;
            hit.Normal = ray.Normal;
            hit.BodyVelocity = ray.PointVelocity;
            hit.Distance = distance < 0f ? 0f : distance;
            hit.Body = ray.Body;
            hit.Surface = ray.Material;
            hit.GripLoss = Inner.GripLoss(ray.Material);
            return true;
        }
    }

    public unsafe struct SolidRayCollector : ICollector<RayHit>
    {
        public RayHit Hit;
        readonly Material* materials;
        float max;
        int count;

        public SolidRayCollector(Material* materials)
        {
            Hit = default;
            this.materials = materials;
            max = 1f;
            count = 0;
        }

        public readonly bool EarlyOutOnFirstHit => false;
        public readonly float MaxFraction => max;
        public readonly int Count => count;

        public bool Add(in RayHit hit)
        {
            if (hit.Fraction > max || (count > 0 && hit.Fraction == max && hit.Body >= Hit.Body)) return false;
            if (!VehicleWorld.IsSolid(materials[hit.Material].Response)) return false;
            max = hit.Fraction;
            Hit = hit;
            count = 1;
            return true;
        }
    }

    public unsafe struct SolidCastCollector : ICollector<CastHit>
    {
        public CastHit Hit;
        readonly Material* materials;
        float max;
        int count;

        public SolidCastCollector(Material* materials)
        {
            Hit = default;
            this.materials = materials;
            max = 1f;
            count = 0;
        }

        public readonly bool EarlyOutOnFirstHit => false;
        public readonly float MaxFraction => max;
        public readonly int Count => count;

        public bool Add(in CastHit hit)
        {
            if (hit.Fraction > max || (count > 0 && hit.Fraction == max && hit.Body >= Hit.Body)) return false;
            if (!VehicleWorld.IsSolid(materials[hit.Material].Response)) return false;
            max = hit.Fraction;
            Hit = hit;
            count = 1;
            return true;
        }
    }

    public static class VehicleWorld
    {
        public const float RestSpeedFraction = 0.25f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static bool IsSolid(CollisionResponse response) =>
            response == CollisionResponse.Collide || response == CollisionResponse.CollideRaiseEvents;

        public static V3 PointVelocity(in World world, int body, V3 point)
        {
            if ((uint)body >= (uint)world.BodyCount) return V3.Zero;
            ref Body b = ref world.Bodies[body];
            if (!b.IsAlive || !b.IsDynamic) return V3.Zero;
            ref Motion m = ref world.MotionRef(body);
            Q inertia = b.Pose.rot * m.CenterOfMass.rot;
            V3 com = b.Pose.Apply(m.CenterOfMass.pos);
            return m.Linear + M.Cross(inertia * m.Angular, point - com);
        }

        public static void Load(in World world, ReadOnlySpan<int> bodies, Span<VehicleBody> chassis, int start, int end)
        {
            for (int v = start; v < end; v++)
            {
                int id = bodies[v];
                chassis[v].LoadFrom(world.Bodies[id].Pose, world.MotionRef(id));
            }
        }

        public static void Store(ref World world, ReadOnlySpan<int> bodies, ReadOnlySpan<VehicleBody> chassis, ReadOnlySpan<VehicleSpec> specs, ReadOnlySpan<VehicleTelemetry> telemetry, int start, int end)
        {
            for (int v = start; v < end; v++)
            {
                if (specs[v].Disabled != 0)
                {
                    continue;
                }

                int id = bodies[v];
                if (world.IsSleeping(id))
                {
                    if (telemetry[v].Asleep != 0)
                    {
                        continue;
                    }

                    world.AddPush(new Push { Body = id });
                }

                chassis[v].Store(ref world.MotionRef(id));
            }
        }

        public static void StoreMotions(in World world, ReadOnlySpan<int> bodies, ReadOnlySpan<VehicleBody> chassis, ReadOnlySpan<VehicleTelemetry> telemetry, int start, int end)
        {
            for (int v = start; v < end; v++)
            {
                if (telemetry[v].Store != VehicleStore.Skip)
                {
                    chassis[v].Store(ref world.MotionRef(bodies[v]));
                }
            }
        }

        public static void Wake(ref World world, ReadOnlySpan<int> bodies, ReadOnlySpan<VehicleTelemetry> telemetry)
        {
            for (int v = 0; v < telemetry.Length; v++)
            {
                if (telemetry[v].Store == VehicleStore.WriteAndWake)
                {
                    world.AddPush(new Push { Body = bodies[v] });
                }
            }
        }

        public static void Step(
            in World world,
            ReadOnlySpan<int> bodies,
            Span<VehicleBody> chassis,
            ReadOnlySpan<VehicleSpec> specs,
            Span<VehicleState> states,
            ReadOnlySpan<VehicleInput> inputs,
            Span<WheelState> wheels,
            ReadOnlySpan<WheelSpec> wheelSpecs,
            Span<WheelContact> contacts,
            Span<VehicleTelemetry> telemetry,
            ReadOnlySpan<float> table,
            float deltaTime,
            int start,
            int end)
        {
            Step(in world, bodies, chassis, specs, states, inputs, wheels, wheelSpecs, contacts, telemetry, table, default, deltaTime, start, end);
        }

        public static unsafe void Step(
            in World world,
            ReadOnlySpan<int> bodies,
            Span<VehicleBody> chassis,
            ReadOnlySpan<VehicleSpec> specs,
            Span<VehicleState> states,
            ReadOnlySpan<VehicleInput> inputs,
            Span<WheelState> wheels,
            ReadOnlySpan<WheelSpec> wheelSpecs,
            Span<WheelContact> contacts,
            Span<VehicleTelemetry> telemetry,
            ReadOnlySpan<float> table,
            ReadOnlySpan<float> surfaceGrip,
            float deltaTime,
            int start,
            int end)
        {
            fixed (float* grip = surfaceGrip)
            {
                var ground = new WorldGround(in world, grip, surfaceGrip.Length);
                StepRange(in world, bodies, chassis, specs, states, inputs, wheels, wheelSpecs, contacts, telemetry, table, ref ground, deltaTime, start, end);
            }
        }

        const int RayBatch = 32;

        [SkipLocalsInit]
        static unsafe void StepRange(
            in World world,
            ReadOnlySpan<int> bodies,
            Span<VehicleBody> chassis,
            ReadOnlySpan<VehicleSpec> specs,
            Span<VehicleState> states,
            ReadOnlySpan<VehicleInput> inputs,
            Span<WheelState> wheels,
            ReadOnlySpan<WheelSpec> wheelSpecs,
            Span<WheelContact> contacts,
            Span<VehicleTelemetry> telemetry,
            ReadOnlySpan<float> table,
            ref WorldGround ground,
            float deltaTime,
            int start,
            int end)
        {
            Load(in world, bodies, chassis, start, end);
            float restSpeed = world.Solver.SleepVelocityOr * RestSpeedFraction;
            RayCastInput* rays = stackalloc RayCastInput[RayBatch];
            RayCastHit* hits = stackalloc RayCastHit[RayBatch];
            float* reach = stackalloc float[RayBatch];
            BatchedGround batched;
            batched.Inner = ground;
            batched.Hits = hits;
            batched.Reach = reach;
            batched.Next = 0;
            VehicleSimulation.WheelFrame frame = default;
            int v = start;
            while (v < end)
            {
                int blockEnd = v;
                int count = 0;
                while (blockEnd < end)
                {
                    ref readonly VehicleSpec spec = ref specs[blockEnd];
                    int wheelCount = Casts(in spec);
                    if (count + wheelCount > RayBatch)
                    {
                        break;
                    }

                    ref readonly VehicleBody body = ref chassis[blockEnd];
                    int id = bodies[blockEnd];
                    for (int w = spec.FirstWheel; w < spec.FirstWheel + wheelCount; w++)
                    {
                        ref readonly WheelSpec wheelSpec = ref wheelSpecs[w];
                        if (wheelSpec.Shape >= 0)
                        {
                            continue;
                        }

                        VehicleSimulation.MakeCast(in body, id, in wheels[w], in wheelSpec, ref frame, out WheelCast cast);
                        BatchedGround.Ray(in cast, out rays[count], out reach[count]);
                        count++;
                    }

                    blockEnd++;
                }

                world.CastRays(rays, hits, 0, count);
                int offset = 0;
                for (; v < blockEnd; v++)
                {
                    ref readonly VehicleSpec spec = ref specs[v];
                    Span<WheelContact> wheelContacts = contacts.Slice(spec.FirstWheel, spec.WheelCount);
                    batched.Next = offset;
                    bool sleeping = world.IsSleeping(bodies[v]);
                    if (sleeping
                        && VehicleSimulation.Rest(
                            ref chassis[v],
                            bodies[v],
                            ref states[v],
                            in spec,
                            in inputs[v],
                            wheels.Slice(spec.FirstWheel, spec.WheelCount),
                            wheelSpecs.Slice(spec.FirstWheel, spec.WheelCount),
                            wheelContacts,
                            table,
                            ref batched,
                            restSpeed,
                            deltaTime,
                            out telemetry[v]))
                    {
                        telemetry[v].Reactions = Reactions(in world, wheelContacts);
                        offset += Rays(in spec, wheelSpecs);
                        continue;
                    }

                    batched.Next = offset;
                    telemetry[v] = VehicleSimulation.Step(
                        ref chassis[v],
                        bodies[v],
                        ref states[v],
                        in spec,
                        in inputs[v],
                        wheels.Slice(spec.FirstWheel, spec.WheelCount),
                        wheelSpecs.Slice(spec.FirstWheel, spec.WheelCount),
                        wheelContacts,
                        table,
                        ref batched,
                        world.Gravity,
                        deltaTime);
                    telemetry[v].Reactions = Reactions(in world, wheelContacts);
                    telemetry[v].Store = spec.Disabled != 0 ? VehicleStore.Skip : sleeping ? VehicleStore.WriteAndWake : VehicleStore.Write;
                    offset += Rays(in spec, wheelSpecs);
                }
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int Casts(in VehicleSpec spec) =>
            spec.Disabled != 0 ? 0 : spec.WheelCount < VehicleSimulation.MaxWheelsPerVehicle ? spec.WheelCount : VehicleSimulation.MaxWheelsPerVehicle;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int Rays(in VehicleSpec spec, ReadOnlySpan<WheelSpec> wheelSpecs)
        {
            int count = Casts(in spec);
            int rays = 0;
            for (int w = spec.FirstWheel; w < spec.FirstWheel + count; w++)
            {
                rays += wheelSpecs[w].Shape < 0 ? 1 : 0;
            }

            return rays;
        }

        public static void ApplyReactions(ref World world, ReadOnlySpan<VehicleSpec> specs, ReadOnlySpan<VehicleTelemetry> telemetry, ReadOnlySpan<WheelContact> contacts)
        {
            for (int v = 0; v < specs.Length; v++)
            {
                if (telemetry[v].Reactions == 0) continue;
                ref readonly VehicleSpec spec = ref specs[v];
                ApplyReactions(ref world, contacts.Slice(spec.FirstWheel, spec.WheelCount));
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static byte Reactions(in World world, ReadOnlySpan<WheelContact> contacts)
        {
            int count = 0;
            for (int i = 0; i < contacts.Length; i++)
            {
                if (Reacts(in world, in contacts[i])) count++;
            }

            return (byte)count;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Reacts(in World world, in WheelContact contact)
        {
            if (contact.Grounded == 0 || (uint)contact.Body >= (uint)world.BodyCount) return false;
            ref readonly Body b = ref world.Bodies[contact.Body];
            return b.IsAlive && b.IsDynamic && (b.Flags & BodyFlags.Kinematic) == 0 && !(world.MotionRef(contact.Body).InvMass <= 0f);
        }

        public static void ApplyReactions(ref World world, ReadOnlySpan<WheelContact> contacts)
        {
            for (int i = 0; i < contacts.Length; i++)
            {
                ref readonly WheelContact contact = ref contacts[i];
                if (!Reacts(in world, in contact)) continue;
                ref Body b = ref world.Bodies[contact.Body];
                ref Motion m = ref world.MotionRef(contact.Body);
                V3 impulse = -(contact.SuspensionImpulse + contact.FrictionImpulse);
                if (impulse.x == 0f && impulse.y == 0f && impulse.z == 0f) continue;
                V3 com = b.Pose.Apply(m.CenterOfMass.pos);
                world.AddPush(new Push { Body = contact.Body, Impulse = impulse, AngularImpulse = M.Cross(contact.Point - com, impulse) });
            }
        }
    }
}
