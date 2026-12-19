using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public enum Falloff : byte
    {
        Constant,
        Linear,
        InverseSquare
    }

    public enum GravityKind : byte
    {
        Directional,
        Point
    }

    [Serializable]
    public struct WaterVolume
    {
        public Aabb Region;
        public V3 Up;
        public float Surface;
        public float Density;
        public float LinearDrag;
        public float AngularDrag;
        public V3 Current;
        public Filter Filter;
    }

    [Serializable]
    public struct WindVolume
    {
        public Aabb Region;
        public V3 Velocity;
        public float Drag;
        public Filter Filter;
    }

    [Serializable]
    public struct GravityZone
    {
        public Aabb Region;
        public V3 Gravity;
        public V3 Center;
        public float Strength;
        public float Radius;
        public float InnerRadius;
        public GravityKind Kind;
        public Falloff Falloff;
        public byte Additive;
        public Filter Filter;
    }

    [Serializable]
    public struct Explosion
    {
        public V3 Center;
        public float Radius;
        public float InnerRadius;
        public float Impulse;
        public V3 Up;
        public float UpwardBias;
        public Falloff Falloff;
        public byte Occlusion;
        public Filter Filter;
    }

    public unsafe struct VolumeJob
    {
        public Body* Bodies;
        public Motion* Motions;
        public Aabb* Bounds;
        public Shape* Shapes;
        public ChildShape* Children;
        public float* ForceX;
        public float* ForceY;
        public float* ForceZ;
        public float* TorqueX;
        public float* TorqueY;
        public float* TorqueZ;
        public WaterVolume* Water;
        public WindVolume* Wind;
        public GravityZone* Gravity;
        public int WaterCount;
        public int WindCount;
        public int GravityCount;
        public V3 WorldGravity;
        public float Dt;
        public float GravityLag;
        public byte WakeSleeping;
    }

    public unsafe struct VolumeSet : IDisposable
    {
        public Buf<WaterVolume> Water;
        public Buf<WindVolume> Wind;
        public Buf<GravityZone> Gravity;
        public byte WakeSleeping;
        Buf<ulong> marks;
        byte zoned;

        const int ScanBelow = 64;

        public static VolumeSet Create(int capacity = 4)
        {
            var s = default(VolumeSet);
            s.Water = new Buf<WaterVolume>(capacity);
            s.Wind = new Buf<WindVolume>(capacity);
            s.Gravity = new Buf<GravityZone>(capacity);
            s.marks = new Buf<ulong>(16);
            return s;
        }

        public readonly VolumeJob Job(in World world) => new VolumeJob
        {
            Bodies = world.Bodies.Ptr,
            Motions = world.Motions.Ptr,
            Bounds = world.Bounds.Ptr,
            Shapes = world.Shapes.Shapes.Ptr,
            Children = world.Shapes.Children.Ptr,
            ForceX = world.ForceX.Ptr,
            ForceY = world.ForceY.Ptr,
            ForceZ = world.ForceZ.Ptr,
            TorqueX = world.TorqueX.Ptr,
            TorqueY = world.TorqueY.Ptr,
            TorqueZ = world.TorqueZ.Ptr,
            Water = Water.Ptr,
            Wind = Wind.Ptr,
            Gravity = Gravity.Ptr,
            WaterCount = Water.Length,
            WindCount = Wind.Length,
            GravityCount = Gravity.Length,
            WorldGravity = world.Gravity,
            Dt = world.FixedDelta,
            GravityLag = Lag(world),
            WakeSleeping = WakeSleeping
        };

        static float Lag(in World world)
        {
            int s = (world.Substeps < 1 ? 1 : world.Substeps) * (world.SolverIterations < 1 ? 1 : world.SolverIterations);
            return world.FixedDelta * (s - 1) / (2f * s);
        }

        public void Apply(ref World world)
        {
            int n = world.Bodies.Length;
            for (int k = 0; k < Gravity.Length && zoned == 0; k++)
                if (Gravity.Ptr[k].Additive == 0) zoned = 1;
            if (n == 0 || (Water.Length | Wind.Length | Gravity.Length | zoned) == 0) return;
            if (zoned != 0) world.ApplySpans(world.Tick);
            var job = Job(world);
            if (n < ScanBelow || !world.DynamicTreeCurrent)
            {
                VolumeKernels.ApplyRange(job, 0, n);
                return;
            }
            var root = world.DynamicTree.RootBounds;
            int words = ClearMarks(n);
            bool scan = false;
            for (int k = 0; k < Water.Length && !scan; k++) scan = Mark(ref world, Water.Ptr[k].Region, root);
            for (int k = 0; k < Wind.Length && !scan; k++) scan = Mark(ref world, Wind.Ptr[k].Region, root);
            for (int k = 0; k < Gravity.Length && !scan; k++) scan = Mark(ref world, VolumeKernels.ZoneBox(Gravity.Ptr[k]), root);
            if (scan)
            {
                VolumeKernels.ApplyRange(job, 0, n);
                return;
            }
            if (zoned != 0) VolumeKernels.MarkZoned(world.Bodies.Ptr, n, marks.Ptr);
            VolumeKernels.ApplyMarked(job, marks.Ptr, words, n);
        }

        public void Explode(ref World world, in Explosion explosion)
        {
            int n = world.Bodies.Length;
            if (n == 0) return;
            var box = new Aabb(explosion.Center - new V3(explosion.Radius), explosion.Center + new V3(explosion.Radius));
            if (n < ScanBelow || !world.DynamicTreeCurrent)
            {
                for (int i = 0; i < n; i++)
                    if (VolumeKernels.ExplodeOne(world, explosion, i, out var p)) world.Pushes.Add(p);
                return;
            }
            int words = ClearMarks(n);
            world.MarkDynamic(box, marks.Ptr);
            var m = marks.Ptr;
            for (int w = 0; w < words; w++)
            {
                ulong bits = m[w];
                while (bits != 0)
                {
                    int i = (w << 6) + WorldKernels.TrailingZeros(bits);
                    bits &= bits - 1;
                    if (i >= n) break;
                    if (VolumeKernels.ExplodeOne(world, explosion, i, out var p)) world.Pushes.Add(p);
                }
            }
        }

        int ClearMarks(int n)
        {
            int words = (n + 63) >> 6;
            marks.Resize(words);
            new Span<ulong>(marks.Ptr, words).Clear();
            return words;
        }

        bool Mark(ref World world, in Aabb region, in Aabb root)
        {
            if (region.min.x <= root.min.x && region.min.y <= root.min.y && region.min.z <= root.min.z && region.max.x >= root.max.x && region.max.y >= root.max.y && region.max.z >= root.max.z) return true;
            world.MarkDynamic(region, marks.Ptr);
            return false;
        }

        public void Dispose()
        {
            Water.Dispose();
            Wind.Dispose();
            Gravity.Dispose();
            marks.Dispose();
        }
    }

    public static unsafe class VolumeKernels
    {
        const BodyFlags TakeMask = BodyFlags.Alive | BodyFlags.Dynamic | BodyFlags.Kinematic | BodyFlags.Sleeping;
        const BodyFlags Taken = BodyFlags.Alive | BodyFlags.Dynamic;
        const int CapsuleSlices = 16;

        [SkipLocalsInit]
        public static void ApplyRange(in VolumeJob job, int start, int end)
        {
            var j = job;
            for (int i = start; i < end; i++) ApplyBody(j, i);
        }

        [SkipLocalsInit]
        public static void ApplyMarked(in VolumeJob job, ulong* marks, int words, int count)
        {
            var j = job;
            for (int w = 0; w < words; w++)
            {
                ulong bits = marks[w];
                while (bits != 0)
                {
                    int i = (w << 6) + WorldKernels.TrailingZeros(bits);
                    bits &= bits - 1;
                    if (i >= count) return;
                    ApplyBody(j, i);
                }
            }
        }

        [SkipLocalsInit]
        public static int Explode(in World world, in Explosion explosion, int start, int end, Push* dst)
        {
            int c = 0;
            for (int i = start; i < end; i++)
                if (ExplodeOne(world, explosion, i, out var p)) dst[c++] = p;
            return c;
        }

        internal static void MarkZoned(Body* bodies, int n, ulong* marks)
        {
            for (int i = 0; i < n; i++)
                if ((bodies[i].Mode & Modes.ZoneGravity) != 0) marks[i >> 6] |= 1UL << (i & 63);
        }

        internal static Aabb ZoneBox(in GravityZone z) => z.Kind == GravityKind.Point ? new Aabb(z.Center - new V3(z.Radius), z.Center + new V3(z.Radius)) : z.Region;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ApplyBody(in VolumeJob job, int i)
        {
            ref var b = ref job.Bodies[i];
            if ((b.Flags & (job.WakeSleeping != 0 ? TakeMask & ~BodyFlags.Sleeping : TakeMask)) != Taken || (b.Mode & Modes.Frozen) != 0) return;
            ref var m = ref job.Motions[i];
            if (m.InvMass <= 0f) return;
            var box = job.Bounds[i];
            float mass = 1f / m.InvMass;
            var com = b.Pose.Apply(m.CenterOfMass.pos);
            var f = default(V3);
            var t = default(V3);
            bool zoned = (b.Mode & Modes.ZoneGravity) != 0;
            bool gravity = zoned || (b.Mode & Modes.NoGravity) == 0;
            var vel = (b.Mode & Modes.NoGravity) == 0 ? m.Linear - job.WorldGravity * (m.GravityFactor * job.GravityLag) : m.Linear;
            for (int k = 0; k < job.WaterCount; k++)
            {
                ref var w = ref job.Water[k];
                if (!box.Overlaps(w.Region) || !Filter.IsEnabled(w.Filter, b.Filter)) continue;
                WaterOne(job, w, b, m, box, vel, com, mass, gravity, ref f, ref t);
            }
            for (int k = 0; k < job.WindCount; k++)
            {
                ref var w = ref job.Wind[k];
                if (!box.Overlaps(w.Region) || !Filter.IsEnabled(w.Filter, b.Filter)) continue;
                var rel = w.Velocity - vel;
                float l2 = M.LengthSq(rel);
                if (l2 <= 0f) continue;
                float inv = 1f / MathF.Sqrt(l2);
                var e = box.max - box.min;
                float area = MathF.Abs(rel.x) * inv * e.y * e.z + MathF.Abs(rel.y) * inv * e.x * e.z + MathF.Abs(rel.z) * inv * e.x * e.y;
                f += rel * Limit(w.Drag * area, mass, job.Dt);
            }
            if (gravity && (job.GravityCount > 0 || zoned))
            {
                var g = default(V3);
                bool replaced = false;
                for (int k = 0; k < job.GravityCount; k++)
                {
                    ref var z = ref job.Gravity[k];
                    if (!Filter.IsEnabled(z.Filter, b.Filter) || !ZoneGravity(z, com, out var gz)) continue;
                    if (z.Additive != 0) g += gz;
                    else if (!replaced)
                    {
                        g += gz;
                        replaced = true;
                    }
                }
                if (replaced != zoned) b.Mode ^= Modes.ZoneGravity | Modes.NoGravity;
                f += g * (mass * m.GravityFactor);
            }
            if ((Bits(f.x) | Bits(f.y) | Bits(f.z)) != 0)
            {
                job.ForceX[i] += f.x;
                job.ForceY[i] += f.y;
                job.ForceZ[i] += f.z;
            }
            if ((Bits(t.x) | Bits(t.y) | Bits(t.z)) != 0)
            {
                job.TorqueX[i] += t.x;
                job.TorqueY[i] += t.y;
                job.TorqueZ[i] += t.z;
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static uint Bits(float v) => *(uint*)&v & 0x7fffffffu;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float Limit(float c, float mass, float dt) => dt > 0f && c * dt > mass ? mass / dt : c;

        static void WaterOne(in VolumeJob job, in WaterVolume w, in Body b, in Motion m, in Aabb box, V3 vel, V3 com, float mass, bool gravity, ref V3 f, ref V3 t)
        {
            ref var s = ref job.Shapes[b.Shape];
            float total = s.Mass.Volume;
            if (total <= 0f) return;
            var bc = (box.min + box.max) * 0.5f;
            var he = (box.max - box.min) * 0.5f;
            float dc = w.Surface - M.Dot(w.Up, bc);
            float ext = MathF.Abs(w.Up.x) * he.x + MathF.Abs(w.Up.y) * he.y + MathF.Abs(w.Up.z) * he.z;
            if (dc <= -ext) return;
            float vol;
            V3 centre;
            if (dc >= ext)
            {
                vol = total;
                centre = com;
            }
            else
            {
                vol = Submerged(job.Shapes, job.Children, b.Shape, b.Pose, w.Up, w.Surface, out centre);
                if (vol <= 0f) return;
            }
            float frac = vol < total ? vol / total : 1f;
            if (gravity)
            {
                var buoy = job.WorldGravity * (-w.Density * vol);
                f += buoy;
                t += M.Cross(centre - com, buoy);
            }
            f += (w.Current - vel) * Limit(w.LinearDrag * frac * mass, mass, job.Dt);
            float ca = w.AngularDrag * frac;
            if (job.Dt > 0f && ca * job.Dt > 1f) ca = 1f / job.Dt;
            if (ca > 0f)
            {
                var ii = m.InvInertia;
                var local = new V3(ii.x > 0f ? m.Angular.x / ii.x : 0f, ii.y > 0f ? m.Angular.y / ii.y : 0f, ii.z > 0f ? m.Angular.z / ii.z : 0f);
                t += (b.Pose.rot * m.CenterOfMass.rot) * (local * -ca);
            }
        }

        static bool ZoneGravity(in GravityZone z, V3 com, out V3 g)
        {
            if (z.Kind == GravityKind.Directional)
            {
                g = z.Gravity;
                return z.Region.Contains(com);
            }
            var d = z.Center - com;
            float d2 = M.LengthSq(d);
            g = default;
            if (d2 > z.Radius * z.Radius) return false;
            if (d2 <= 1e-12f) return true;
            float dist = MathF.Sqrt(d2);
            float s;
            if (z.Falloff == Falloff.Linear) s = dist <= z.InnerRadius ? 1f : M.Max(0f, 1f - (dist - z.InnerRadius) / M.Max(z.Radius - z.InnerRadius, 1e-6f));
            else if (z.Falloff == Falloff.InverseSquare)
            {
                float r0 = M.Max(z.InnerRadius, 1e-3f);
                s = dist < r0 ? dist / r0 : r0 * r0 / d2;
            }
            else s = 1f;
            g = d * (z.Strength * s / dist);
            return true;
        }

        internal static bool ExplodeOne(in World world, in Explosion e, int i, out Push push)
        {
            push = default;
            ref var b = ref world.Bodies.Ptr[i];
            if ((b.Flags & (BodyFlags.Alive | BodyFlags.Dynamic | BodyFlags.Kinematic)) != (BodyFlags.Alive | BodyFlags.Dynamic) || (b.Mode & Modes.Frozen) != 0) return false;
            if (!Filter.IsEnabled(e.Filter, b.Filter)) return false;
            ref var box = ref world.Bounds.Ptr[i];
            var q = M.Min(M.Max(e.Center, box.min), box.max) - e.Center;
            float d2 = M.LengthSq(q);
            if (d2 > e.Radius * e.Radius) return false;
            float dist = MathF.Sqrt(d2);
            float s;
            if (e.Falloff == Falloff.Linear) s = dist <= e.InnerRadius ? 1f : M.Max(0f, 1f - (dist - e.InnerRadius) / M.Max(e.Radius - e.InnerRadius, 1e-6f));
            else if (e.Falloff == Falloff.InverseSquare)
            {
                float r0 = M.Max(e.InnerRadius, 1e-3f);
                s = dist <= r0 ? 1f : r0 * r0 / d2;
            }
            else s = 1f;
            if (s <= 0f) return false;
            var com = b.Pose.Apply(world.Motions.Ptr[i].CenterOfMass.pos);
            if (e.Occlusion != 0 && Occluded(world, e, com, i)) return false;
            var dir = M.NormalizeSafe(com - e.Center, e.Up);
            if (e.UpwardBias != 0f) dir = M.NormalizeSafe(dir + e.Up * e.UpwardBias, e.Up);
            push = new Push { Body = i, Impulse = dir * (e.Impulse * s) };
            return true;
        }

        static bool Occluded(in World world, in Explosion e, V3 target, int body)
        {
            if (!world.CastRay(new RayInput(e.Center, target, e.Filter), out var hit)) return false;
            return hit.Body != body;
        }

        internal static float Submerged(Shape* shapes, ChildShape* children, int id, in Pose pose, V3 up, float surface, out V3 centre)
        {
            ref var s = ref shapes[id];
            if (s.Type != ShapeType.Compound) return Convex(shapes, id, pose, up, surface, out centre);
            float vol = 0f;
            var mom = default(V3);
            int end = s.Data2 + s.Count2;
            for (int k = s.Data2; k < end; k++)
            {
                var cp = pose * children[k].Local;
                float v = Convex(shapes, children[k].Shape, cp, up, surface, out var c);
                vol += v;
                mom += c * v;
            }
            centre = vol > 0f ? mom / vol : pose.Apply(s.Mass.InertiaFrame.pos);
            return vol;
        }

        static float Convex(Shape* shapes, int id, in Pose pose, V3 up, float surface, out V3 centre)
        {
            ref var s = ref shapes[id];
            switch (s.Type)
            {
                case ShapeType.Sphere:
                    return Sphere(pose.Apply(s.A), s.Radius, up, surface, out centre);
                case ShapeType.Box:
                    return Box(pose * new Pose(s.Orientation, s.A), s.B, up, surface, 1f, out centre);
                case ShapeType.Capsule:
                    return Capsule(pose.Apply(s.A), pose.Apply(s.B), s.Radius, s.Mass.Volume, up, surface, out centre);
                case ShapeType.Cylinder:
                {
                    var h = new V3(s.C.x, s.C.y, s.C.x);
                    float bv = 8f * h.x * h.y * h.z;
                    return Box(pose * new Pose(s.Orientation, s.A), h, up, surface, bv > 0f ? s.Mass.Volume / bv : 0f, out centre);
                }
                default:
                {
                    var lb = s.LocalBounds;
                    var h = lb.Extents * 0.5f;
                    float bv = 8f * h.x * h.y * h.z;
                    if (s.Mass.Volume <= 0f || bv <= 0f)
                    {
                        centre = pose.Apply(lb.Center);
                        return 0f;
                    }
                    return Box(pose * new Pose(Q.Identity, lb.Center), h, up, surface, s.Mass.Volume / bv, out centre);
                }
            }
        }

        internal static float Sphere(V3 c, float r, V3 up, float surface, out V3 centre)
        {
            float d = surface - M.Dot(up, c);
            centre = c;
            if (d <= -r) return 0f;
            float full = 4f / 3f * M.Pi * r * r * r;
            if (d >= r) return full;
            float h = r + d;
            float k = 3f * r - h;
            float vol = M.Pi * h * h * k / 3f;
            float z = 3f * (2f * r - h) * (2f * r - h) / (4f * k);
            centre = c - up * z;
            return vol;
        }

        [SkipLocalsInit]
        internal static float Box(in Pose p, V3 h, V3 up, float surface, float scale, out V3 centre)
        {
            centre = p.pos;
            var ax = p.rot * new V3(h.x, 0f, 0f);
            var ay = p.rot * new V3(0f, h.y, 0f);
            var az = p.rot * new V3(0f, 0f, h.z);
            float ux = M.Dot(up, ax), uy = M.Dot(up, ay), uz = M.Dot(up, az);
            float dc = surface - M.Dot(up, p.pos);
            float ext = MathF.Abs(ux) + MathF.Abs(uy) + MathF.Abs(uz);
            if (dc <= -ext) return 0f;
            if (dc >= ext) return 8f * h.x * h.y * h.z * scale;
            V3* v = stackalloc V3[8];
            float* d = stackalloc float[8];
            for (int k = 0; k < 8; k++)
            {
                bool x = (k & 1) != 0, y = (k & 2) != 0, z = (k & 4) != 0;
                v[k] = p.pos + (x ? ax : -ax) + (y ? ay : -ay) + (z ? az : -az);
                d[k] = dc - (x ? ux : -ux) - (y ? uy : -uy) - (z ? uz : -uz);
            }
            float vol = 0f;
            var mom = default(V3);
            Tet(v, d, 0, 1, 3, 7, ref vol, ref mom);
            Tet(v, d, 0, 1, 5, 7, ref vol, ref mom);
            Tet(v, d, 0, 2, 3, 7, ref vol, ref mom);
            Tet(v, d, 0, 2, 6, 7, ref vol, ref mom);
            Tet(v, d, 0, 4, 5, 7, ref vol, ref mom);
            Tet(v, d, 0, 4, 6, 7, ref vol, ref mom);
            if (vol <= 0f) return 0f;
            centre = mom / vol;
            return vol * scale;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Tet(V3* v, float* d, int i0, int i1, int i2, int i3, ref float vol, ref V3 mom) => Clip(v[i0], v[i1], v[i2], v[i3], d[i0], d[i1], d[i2], d[i3], ref vol, ref mom);

        static void Clip(V3 a, V3 b, V3 c, V3 e, float da, float db, float dc, float de, ref float vol, ref V3 mom)
        {
            int below = (da > 0f ? 1 : 0) + (db > 0f ? 1 : 0) + (dc > 0f ? 1 : 0) + (de > 0f ? 1 : 0);
            if (below == 0) return;
            if (below == 4)
            {
                Add(a, b, c, e, 1f, ref vol, ref mom);
                return;
            }
            bool flip = below == 3;
            if (flip)
            {
                Add(a, b, c, e, 1f, ref vol, ref mom);
                da = -da;
                db = -db;
                dc = -dc;
                de = -de;
                below = 1;
            }
            Sort(ref a, ref da, ref b, ref db);
            Sort(ref a, ref da, ref c, ref dc);
            Sort(ref a, ref da, ref e, ref de);
            if (below == 1)
            {
                Add(a, Cut(a, b, da, db), Cut(a, c, da, dc), Cut(a, e, da, de), flip ? -1f : 1f, ref vol, ref mom);
                return;
            }
            Sort(ref b, ref db, ref c, ref dc);
            Sort(ref b, ref db, ref e, ref de);
            var ac = Cut(a, c, da, dc);
            var ae = Cut(a, e, da, de);
            var bc = Cut(b, c, db, dc);
            var be = Cut(b, e, db, de);
            Add(a, ac, ae, b, 1f, ref vol, ref mom);
            Add(ac, ae, b, bc, 1f, ref vol, ref mom);
            Add(ae, b, bc, be, 1f, ref vol, ref mom);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Sort(ref V3 a, ref float da, ref V3 b, ref float db)
        {
            if (da > 0f || db <= 0f) return;
            (a, b) = (b, a);
            (da, db) = (db, da);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static V3 Cut(V3 a, V3 b, float da, float db) => a + (b - a) * (da / (da - db));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Add(V3 a, V3 b, V3 c, V3 e, float sign, ref float vol, ref V3 mom)
        {
            float v = MathF.Abs(M.Dot(b - a, M.Cross(c - a, e - a))) * (1f / 6f) * sign;
            vol += v;
            mom += (a + b + c + e) * (v * 0.25f);
        }

        internal static float Capsule(V3 a, V3 b, float r, float total, V3 up, float surface, out V3 centre)
        {
            float da = surface - M.Dot(up, a), db = surface - M.Dot(up, b);
            centre = (a + b) * 0.5f;
            if (da <= -r && db <= -r) return 0f;
            if (da >= r && db >= r) return total;
            var axis = b - a;
            float len = M.Length(axis);
            if (len <= 1e-6f)
            {
                float sv = Sphere(a, r, up, surface, out centre);
                return sv * total / (4f / 3f * M.Pi * r * r * r);
            }
            var u = axis / len;
            float nu = M.Dot(up, u);
            float k = MathF.Sqrt(M.Max(0f, 1f - nu * nu));
            var side = k > 1e-6f ? (up - u * nu) / k : default;
            float dz = (len + 2f * r) / CapsuleSlices;
            float vol = 0f, full = 0f;
            var mom = default(V3);
            for (int s = 0; s < CapsuleSlices; s++)
            {
                float z = -r + (s + 0.5f) * dz;
                float o = z < 0f ? z : z > len ? z - len : 0f;
                float rho2 = r * r - o * o;
                if (rho2 <= 0f) continue;
                float rho = MathF.Sqrt(rho2);
                var pc = a + u * z;
                float dc = surface - M.Dot(up, pc);
                float keff = M.Max(k, MathF.Abs(nu) * dz / (2f * rho));
                float cc = M.Clamp(dc / keff, -rho, rho);
                float root = MathF.Sqrt(M.Max(0f, rho2 - cc * cc));
                float area = rho2 * M.Acos(-cc / rho) + cc * root;
                full += M.Pi * rho2 * dz;
                if (area <= 0f) continue;
                float xbar = -(2f / 3f) * root * root * root / area;
                float sv = area * dz;
                vol += sv;
                mom += (pc + side * xbar) * sv;
            }
            if (vol <= 0f || full <= 0f) return 0f;
            centre = mom / vol;
            return vol * (total / full);
        }
    }
}
