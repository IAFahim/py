using System;
using System.Numerics;
using System.Runtime.CompilerServices;
#if NET
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;
#endif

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
            if ((Gravity.Length | zoned) != 0) world.ApplySpans(world.Tick);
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

        const int Batch = 64;

        const int Columns = 16;

        struct Lanes
        {
            public int* Body;
            public int* Gravity;
            public int* Zoned;
            public float* ComX;
            public float* ComY;
            public float* ComZ;
            public float* VelX;
            public float* VelY;
            public float* VelZ;
            public float* Mass;
            public float* FX;
            public float* FY;
            public float* FZ;
            public float* TX;
            public float* TY;
            public float* TZ;

            public Lanes(float* p)
            {
                Body = (int*)p;
                Gravity = (int*)(p + Batch);
                Zoned = (int*)(p + 2 * Batch);
                ComX = p + 3 * Batch;
                ComY = p + 4 * Batch;
                ComZ = p + 5 * Batch;
                VelX = p + 6 * Batch;
                VelY = p + 7 * Batch;
                VelZ = p + 8 * Batch;
                Mass = p + 9 * Batch;
                FX = p + 10 * Batch;
                FY = p + 11 * Batch;
                FZ = p + 12 * Batch;
                TX = p + 13 * Batch;
                TY = p + 14 * Batch;
                TZ = p + 15 * Batch;
            }
        }

        public static void ApplyRange(in VolumeJob job, int start, int end) => Range(job, start, end, Wide);

        public static void ApplyMarked(in VolumeJob job, ulong* marks, int words, int count) => Marked(job, marks, words, count, Wide);

        internal static bool Wide
        {
            [MethodImpl(MethodImplOptions.AggressiveInlining)]
#if NET
            get => Avx2.IsSupported;
#else
            get => false;
#endif
        }

        [SkipLocalsInit]
        internal static void Range(in VolumeJob job, int start, int end, bool wide)
        {
            var j = job;
            int* idx = stackalloc int[Batch];
            float* block = stackalloc float[Batch * Columns];
            var lanes = new Lanes(block);
            for (int c0 = start; c0 < end; c0 += Batch)
            {
                int n = end - c0 < Batch ? end - c0 : Batch;
                for (int k = 0; k < n; k++) idx[k] = c0 + k;
                Run(&j, idx, n, &lanes, wide);
            }
        }

        [SkipLocalsInit]
        internal static void Marked(in VolumeJob job, ulong* marks, int words, int count, bool wide)
        {
            var j = job;
            int* idx = stackalloc int[Batch];
            float* block = stackalloc float[Batch * Columns];
            var lanes = new Lanes(block);
            int n = 0;
            for (int w = 0; w < words; w++)
            {
                ulong bits = marks[w];
                while (bits != 0)
                {
                    int i = (w << 6) + WorldKernels.TrailingZeros(bits);
                    bits &= bits - 1;
                    if (i >= count)
                    {
                        if (n > 0) Run(&j, idx, n, &lanes, wide);
                        return;
                    }
                    idx[n++] = i;
                    if (n == Batch)
                    {
                        Run(&j, idx, n, &lanes, wide);
                        n = 0;
                    }
                }
            }
            if (n > 0) Run(&j, idx, n, &lanes, wide);
        }

        static void Run(VolumeJob* j, int* idx, int n, Lanes* l, bool wide)
        {
            int c = wide ? Select(j, idx, n) : SelectScalar(j, idx, 0, n, 0);
            if (c == 0) return;
#if NET
            if (wide)
            {
                PrepareWide(j, idx, c, l);
                for (int k = 0; k < j->WaterCount; k++) WaterWide(j, j->Water + k, l, c);
                for (int k = 0; k < j->WindCount; k++) WindWide(j, j->Wind + k, l, c);
                if (j->GravityCount > 0) GravityWide(j, l, c);
                else GravityPass(j, l, c);
                Write(j, l, c, true);
                return;
            }
#endif
            Prepare(j, idx, c, l);
            for (int k = 0; k < j->WaterCount; k++) WaterPass(j, j->Water + k, l, 0, c);
            for (int k = 0; k < j->WindCount; k++) WindPass(j, j->Wind + k, l, c);
            GravityPass(j, l, c);
            Write(j, l, c, false);
        }

        internal static int Select(VolumeJob* j, int* idx, int n)
        {
            int q = 0, c = 0;
#if NET
            if (Avx2.IsSupported) SelectWide(j, idx, n, ref q, ref c);
#endif
            return SelectScalar(j, idx, q, n, c);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static BodyFlags Mask(VolumeJob* j) => j->WakeSleeping != 0 ? TakeMask & ~BodyFlags.Sleeping : TakeMask;

        internal static int SelectScalar(VolumeJob* j, int* idx, int from, int n, int c)
        {
            var mask = Mask(j);
            bool zones = j->GravityCount > 0;
            for (int q = from; q < n; q++)
            {
                int i = idx[q];
                ref var b = ref j->Bodies[i];
                if ((b.Flags & mask) != Taken || (b.Mode & Modes.Frozen) != 0 || j->Motions[i].InvMass <= 0f) continue;
                if (Wanted(j, i, b.Mode, zones) || Touches(j, i, b.Filter)) idx[c++] = i;
            }
            return c;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Wanted(VolumeJob* j, int i, uint mode, bool zones) => (mode & Modes.ZoneGravity) != 0 || (zones && (mode & Modes.NoGravity) == 0);

        static bool Touches(VolumeJob* j, int i, in Filter filter)
        {
            var box = j->Bounds[i];
            for (int k = 0; k < j->WaterCount; k++)
            {
                ref var w = ref j->Water[k];
                if (box.Overlaps(w.Region) && !Dry(w, box) && Filter.IsEnabled(w.Filter, filter)) return true;
            }
            for (int k = 0; k < j->WindCount; k++)
            {
                ref var w = ref j->Wind[k];
                if (box.Overlaps(w.Region) && Filter.IsEnabled(w.Filter, filter)) return true;
            }
            return false;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Dry(in WaterVolume w, in Aabb box)
        {
            var bc = (box.min + box.max) * 0.5f;
            var he = (box.max - box.min) * 0.5f;
            float dc = w.Surface - M.Dot(w.Up, bc);
            float ext = MathF.Abs(w.Up.x) * he.x + MathF.Abs(w.Up.y) * he.y + MathF.Abs(w.Up.z) * he.z;
            return dc <= -ext;
        }

#if NET
        [SkipLocalsInit]
        static void SelectWide(VolumeJob* j, int* idx, int n, ref int q, ref int c)
        {
            var bodies = j->Bodies;
            int flagsAt = (int)((byte*)&bodies->Flags - (byte*)bodies);
            int modeAt = (int)((byte*)&bodies->Mode - (byte*)bodies);
            int massAt = (int)((byte*)&j->Motions->InvMass - (byte*)j->Motions);
            int* flagsBase = (int*)((byte*)bodies + (flagsAt & ~3));
            int* modeBase = (int*)((byte*)bodies + modeAt);
            float* massBase = (float*)((byte*)j->Motions + massAt);
            float* bounds = (float*)j->Bounds;
            int shift = (flagsAt & 3) * 8;
            var bodySize = Vector256.Create(sizeof(Body));
            var motionSize = Vector256.Create(sizeof(Motion));
            var boxSize = Vector256.Create(sizeof(Aabb));
            var mask = Vector256.Create((int)(ushort)Mask(j));
            var taken = Vector256.Create((int)(ushort)Taken);
            var low = Vector256.Create(0xffff);
            var frozen = Vector256.Create((int)Modes.Frozen);
            var zoned = Vector256.Create((int)Modes.ZoneGravity);
            var noGravity = Vector256.Create((int)Modes.NoGravity);
            var zones = j->GravityCount > 0 ? Vector256<int>.AllBitsSet : Vector256<int>.Zero;
            var half = Vector256.Create(0.5f);
            for (; q + 8 <= n; q += 8)
            {
                var vi = Vector256.Load(idx + q);
                var bo = Avx2.MultiplyLow(vi, bodySize);
                var flags = Vector256.ShiftRightLogical(Avx2.GatherVector256(flagsBase, bo, 1), shift) & low;
                var mode = Avx2.GatherVector256(modeBase, bo, 1);
                var inv = Avx2.GatherVector256(massBase, Avx2.MultiplyLow(vi, motionSize), 1);
                var ok = Vector256.Equals(flags & mask, taken) & Vector256.Equals(mode & frozen, Vector256<int>.Zero) & Not(Vector256.LessThanOrEqual(inv, Vector256<float>.Zero).AsInt32());
                uint live = ok.ExtractMostSignificantBits();
                if (live == 0) continue;
                var want = Not(Vector256.Equals(mode & zoned, Vector256<int>.Zero)) | (zones & Vector256.Equals(mode & noGravity, Vector256<int>.Zero));
                uint keep = live & want.ExtractMostSignificantBits();
                uint open = live & ~keep;
                if (open != 0)
                {
                    var xo = Avx2.MultiplyLow(vi, boxSize);
                    var minX = Avx2.GatherVector256(bounds, xo, 1);
                    var minY = Avx2.GatherVector256(bounds + 1, xo, 1);
                    var minZ = Avx2.GatherVector256(bounds + 2, xo, 1);
                    var maxX = Avx2.GatherVector256(bounds + 3, xo, 1);
                    var maxY = Avx2.GatherVector256(bounds + 4, xo, 1);
                    var maxZ = Avx2.GatherVector256(bounds + 5, xo, 1);
                    var bcX = (minX + maxX) * half;
                    var bcY = (minY + maxY) * half;
                    var bcZ = (minZ + maxZ) * half;
                    var heX = (maxX - minX) * half;
                    var heY = (maxY - minY) * half;
                    var heZ = (maxZ - minZ) * half;
                    for (int k = 0; k < j->WaterCount && open != 0; k++)
                    {
                        ref var w = ref j->Water[k];
                        var dc = Vector256.Create(w.Surface) - (Vector256.Create(w.Up.x) * bcX + Vector256.Create(w.Up.y) * bcY + Vector256.Create(w.Up.z) * bcZ);
                        var ext = Vector256.Create(MathF.Abs(w.Up.x)) * heX + Vector256.Create(MathF.Abs(w.Up.y)) * heY + Vector256.Create(MathF.Abs(w.Up.z)) * heZ;
                        var hit = Overlap(minX, minY, minZ, maxX, maxY, maxZ, w.Region) & Not(Vector256.LessThanOrEqual(dc, -ext));
                        Admit(j, idx + q, hit.ExtractMostSignificantBits() & open, w.Filter, ref keep, ref open);
                    }
                    for (int k = 0; k < j->WindCount && open != 0; k++)
                    {
                        ref var w = ref j->Wind[k];
                        Admit(j, idx + q, Overlap(minX, minY, minZ, maxX, maxY, maxZ, w.Region).ExtractMostSignificantBits() & open, w.Filter, ref keep, ref open);
                    }
                }
                while (keep != 0)
                {
                    int b = BitOperations.TrailingZeroCount(keep);
                    keep &= keep - 1;
                    idx[c++] = idx[q + b];
                }
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector256<float> Overlap(Vector256<float> minX, Vector256<float> minY, Vector256<float> minZ, Vector256<float> maxX, Vector256<float> maxY, Vector256<float> maxZ, in Aabb r) =>
            Vector256.LessThanOrEqual(minX, Vector256.Create(r.max.x)) & Vector256.GreaterThanOrEqual(maxX, Vector256.Create(r.min.x)) &
            Vector256.LessThanOrEqual(minY, Vector256.Create(r.max.y)) & Vector256.GreaterThanOrEqual(maxY, Vector256.Create(r.min.y)) &
            Vector256.LessThanOrEqual(minZ, Vector256.Create(r.max.z)) & Vector256.GreaterThanOrEqual(maxZ, Vector256.Create(r.min.z));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Admit(VolumeJob* j, int* idx, uint bits, in Filter filter, ref uint keep, ref uint open)
        {
            while (bits != 0)
            {
                int b = BitOperations.TrailingZeroCount(bits);
                bits &= bits - 1;
                if (!Filter.IsEnabled(filter, j->Bodies[idx[b]].Filter)) continue;
                keep |= 1u << b;
                open &= ~(1u << b);
            }
        }
#endif

        [SkipLocalsInit]
        static void Prepare(VolumeJob* j, int* idx, int c, Lanes* l)
        {
            var g = j->WorldGravity;
            float lag = j->GravityLag;
            for (int q = 0; q < c; q++)
            {
                int i = idx[q];
                ref var b = ref j->Bodies[i];
                ref var m = ref j->Motions[i];
                l->Body[q] = i;
                l->Mass[q] = 1f / m.InvMass;
                var com = b.Pose.Apply(m.CenterOfMass.pos);
                l->ComX[q] = com.x;
                l->ComY[q] = com.y;
                l->ComZ[q] = com.z;
                bool zoned = (b.Mode & Modes.ZoneGravity) != 0;
                l->Zoned[q] = zoned ? -1 : 0;
                l->Gravity[q] = zoned || (b.Mode & Modes.NoGravity) == 0 ? -1 : 0;
                var vel = (b.Mode & Modes.NoGravity) == 0 ? m.Linear - g * (m.GravityFactor * lag) : m.Linear;
                l->VelX[q] = vel.x;
                l->VelY[q] = vel.y;
                l->VelZ[q] = vel.z;
                l->FX[q] = 0f;
                l->FY[q] = 0f;
                l->FZ[q] = 0f;
                l->TX[q] = 0f;
                l->TY[q] = 0f;
                l->TZ[q] = 0f;
            }
            float* p = (float*)l->Body;
            int pad = (c + 7) & ~7;
            for (int q = c; q < pad; q++)
                for (int col = 0; col < Columns; col++) p[col * Batch + q] = p[col * Batch];
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void WaterLane(VolumeJob* j, in WaterVolume w, Lanes* l, int q)
        {
            int i = l->Body[q];
            ref var b = ref j->Bodies[i];
            var box = j->Bounds[i];
            if (!box.Overlaps(w.Region) || !Filter.IsEnabled(w.Filter, b.Filter) || Dry(w, box)) return;
            var f = new V3(l->FX[q], l->FY[q], l->FZ[q]);
            var t = new V3(l->TX[q], l->TY[q], l->TZ[q]);
            WaterOne(j, w, b, j->Motions[i], box, new V3(l->VelX[q], l->VelY[q], l->VelZ[q]), new V3(l->ComX[q], l->ComY[q], l->ComZ[q]), l->Mass[q], l->Gravity[q] != 0, ref f, ref t);
            l->FX[q] = f.x;
            l->FY[q] = f.y;
            l->FZ[q] = f.z;
            l->TX[q] = t.x;
            l->TY[q] = t.y;
            l->TZ[q] = t.z;
        }

        [SkipLocalsInit]
        static void WaterPass(VolumeJob* j, WaterVolume* wp, Lanes* l, int from, int c)
        {
            var w = *wp;
            for (int q = from; q < c; q++) WaterLane(j, w, l, q);
        }

        [SkipLocalsInit]
        static void WindPass(VolumeJob* j, WindVolume* wp, Lanes* l, int c)
        {
            var w = *wp;
            float dt = j->Dt;
            for (int q = 0; q < c; q++)
            {
                int i = l->Body[q];
                var box = j->Bounds[i];
                if (!box.Overlaps(w.Region) || !Filter.IsEnabled(w.Filter, j->Bodies[i].Filter)) continue;
                var rel = w.Velocity - new V3(l->VelX[q], l->VelY[q], l->VelZ[q]);
                float l2 = M.LengthSq(rel);
                if (l2 <= 0f) continue;
                float inv = 1f / MathF.Sqrt(l2);
                var e = box.max - box.min;
                float area = MathF.Abs(rel.x) * inv * e.y * e.z + MathF.Abs(rel.y) * inv * e.x * e.z + MathF.Abs(rel.z) * inv * e.x * e.y;
                var add = rel * Limit(w.Drag * area, l->Mass[q], dt);
                l->FX[q] += add.x;
                l->FY[q] += add.y;
                l->FZ[q] += add.z;
            }
        }

        [SkipLocalsInit]
        static void GravityPass(VolumeJob* j, Lanes* l, int c)
        {
            int zones = j->GravityCount;
            for (int q = 0; q < c; q++)
            {
                bool zoned = l->Zoned[q] != 0;
                if (l->Gravity[q] == 0 || (zones == 0 && !zoned)) continue;
                int i = l->Body[q];
                ref var b = ref j->Bodies[i];
                var com = new V3(l->ComX[q], l->ComY[q], l->ComZ[q]);
                var g = default(V3);
                bool replaced = false;
                for (int k = 0; k < zones; k++)
                {
                    ref var z = ref j->Gravity[k];
                    if (!Filter.IsEnabled(z.Filter, b.Filter) || !ZoneGravity(z, com, out var gz)) continue;
                    if (z.Additive != 0) g += gz;
                    else if (!replaced)
                    {
                        g += gz;
                        replaced = true;
                    }
                }
                if (replaced != zoned) b.Mode ^= Modes.ZoneGravity | Modes.NoGravity;
                var add = g * (l->Mass[q] * j->Motions[i].GravityFactor);
                l->FX[q] += add.x;
                l->FY[q] += add.y;
                l->FZ[q] += add.z;
            }
        }

        [SkipLocalsInit]
        static void Write(VolumeJob* j, Lanes* l, int c, bool wide)
        {
            int q = 0;
#if NET
            if (wide)
            {
                var sign = Vector256.Create(0x7fffffff);
                for (; q + 8 <= c; q += 8)
                {
                    int i = l->Body[q];
                    if (l->Body[q + 7] - i != 7)
                    {
                        for (int k = q; k < q + 8; k++) WriteOne(j, l, k);
                        continue;
                    }
                    var fx = Vector256.Load(l->FX + q);
                    var fy = Vector256.Load(l->FY + q);
                    var fz = Vector256.Load(l->FZ + q);
                    var on = Not(Vector256.Equals((fx.AsInt32() | fy.AsInt32() | fz.AsInt32()) & sign, Vector256<int>.Zero));
                    Add(j->ForceX + i, fx, on);
                    Add(j->ForceY + i, fy, on);
                    Add(j->ForceZ + i, fz, on);
                    var tx = Vector256.Load(l->TX + q);
                    var ty = Vector256.Load(l->TY + q);
                    var tz = Vector256.Load(l->TZ + q);
                    on = Not(Vector256.Equals((tx.AsInt32() | ty.AsInt32() | tz.AsInt32()) & sign, Vector256<int>.Zero));
                    Add(j->TorqueX + i, tx, on);
                    Add(j->TorqueY + i, ty, on);
                    Add(j->TorqueZ + i, tz, on);
                }
            }
#endif
            for (; q < c; q++) WriteOne(j, l, q);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void WriteOne(VolumeJob* j, Lanes* l, int q)
        {
            int i = l->Body[q];
            float fx = l->FX[q], fy = l->FY[q], fz = l->FZ[q];
            if ((Bits(fx) | Bits(fy) | Bits(fz)) != 0)
            {
                j->ForceX[i] += fx;
                j->ForceY[i] += fy;
                j->ForceZ[i] += fz;
            }
            float tx = l->TX[q], ty = l->TY[q], tz = l->TZ[q];
            if ((Bits(tx) | Bits(ty) | Bits(tz)) != 0)
            {
                j->TorqueX[i] += tx;
                j->TorqueY[i] += ty;
                j->TorqueZ[i] += tz;
            }
        }

#if NET
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector256<int> Not(Vector256<int> v) => Vector256.Xor(v, Vector256<int>.AllBitsSet);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector256<float> Not(Vector256<float> v) => Vector256.Xor(v, Vector256<float>.AllBitsSet);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int At(void* owner, void* field) => (int)((byte*)field - (byte*)owner);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector256<float> Gather(void* owner, int at, Vector256<int> offsets) => Avx2.GatherVector256((float*)((byte*)owner + at), offsets, 1);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector256<int> GatherInt(void* owner, int at, Vector256<int> offsets) => Avx2.GatherVector256((int*)((byte*)owner + at), offsets, 1);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector256<float> Pick(Vector256<int> mask, Vector256<float> yes, Vector256<float> no) => Vector256.ConditionalSelect(mask.AsSingle(), yes, no);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector256<int> Valid(int q, int c) => Vector256.LessThan(Vector256.Create(0, 1, 2, 3, 4, 5, 6, 7) + Vector256.Create(q), Vector256.Create(c));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector256<int> Allowed(VolumeJob* j, Vector256<int> bo, in Filter a)
        {
            var bodies = j->Bodies;
            var belongs = GatherInt(bodies, At(bodies, &bodies->Filter.BelongsTo), bo);
            var collides = GatherInt(bodies, At(bodies, &bodies->Filter.CollidesWith), bo);
            var rest = Not(Vector256.Equals(Vector256.Create((int)a.BelongsTo) & collides, Vector256<int>.Zero)) & Not(Vector256.Equals(belongs & Vector256.Create((int)a.CollidesWith), Vector256<int>.Zero));
            if (a.GroupIndex == 0) return rest;
            var same = Vector256.Equals(GatherInt(bodies, At(bodies, &bodies->Filter.GroupIndex), bo), Vector256.Create(a.GroupIndex));
            return a.GroupIndex > 0 ? same | rest : Not(same) & rest;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector256<float> Limit(Vector256<float> c, Vector256<float> mass, float dt)
        {
            if (!(dt > 0f)) return c;
            var vdt = Vector256.Create(dt);
            return Vector256.ConditionalSelect(Vector256.GreaterThan(c * vdt, mass), mass / vdt, c);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Add(float* dst, Vector256<float> v, Vector256<int> on)
        {
            var old = Vector256.Load(dst);
            Pick(on, old + v, old).Store(dst);
        }

        [SkipLocalsInit]
        static void PrepareWide(VolumeJob* j, int* idx, int c, Lanes* l)
        {
            var bodies = j->Bodies;
            var motions = j->Motions;
            int rxAt = At(bodies, &bodies->Pose.rot.x), ryAt = At(bodies, &bodies->Pose.rot.y), rzAt = At(bodies, &bodies->Pose.rot.z), rwAt = At(bodies, &bodies->Pose.rot.w);
            int pxAt = At(bodies, &bodies->Pose.pos.x), pyAt = At(bodies, &bodies->Pose.pos.y), pzAt = At(bodies, &bodies->Pose.pos.z);
            int modeAt = At(bodies, &bodies->Mode);
            int oxAt = At(motions, &motions->CenterOfMass.pos.x), oyAt = At(motions, &motions->CenterOfMass.pos.y), ozAt = At(motions, &motions->CenterOfMass.pos.z);
            int lxAt = At(motions, &motions->Linear.x), lyAt = At(motions, &motions->Linear.y), lzAt = At(motions, &motions->Linear.z);
            int massAt = At(motions, &motions->InvMass), factorAt = At(motions, &motions->GravityFactor);
            var bodySize = Vector256.Create(sizeof(Body));
            var motionSize = Vector256.Create(sizeof(Motion));
            var one = Vector256.Create(1f);
            var two = Vector256.Create(2f);
            var zoneBit = Vector256.Create((int)Modes.ZoneGravity);
            var noGravity = Vector256.Create((int)Modes.NoGravity);
            var g = j->WorldGravity;
            var gx = Vector256.Create(g.x);
            var gy = Vector256.Create(g.y);
            var gz = Vector256.Create(g.z);
            var lag = Vector256.Create(j->GravityLag);
            bool centres = j->WaterCount > 0 || j->GravityCount > 0;
            int pad = (c + 7) & ~7;
            for (int q = c; q < pad; q++) idx[q] = idx[0];
            for (int q = 0; q < pad; q += 8)
            {
                var bi = Vector256.Load(idx + q);
                bi.Store(l->Body + q);
                var bo = Avx2.MultiplyLow(bi, bodySize);
                var mo = Avx2.MultiplyLow(bi, motionSize);
                (one / Gather(motions, massAt, mo)).Store(l->Mass + q);
                if (centres)
                {
                    var ux = Gather(bodies, rxAt, bo);
                    var uy = Gather(bodies, ryAt, bo);
                    var uz = Gather(bodies, rzAt, bo);
                    var uw = Gather(bodies, rwAt, bo);
                    var vx = Gather(motions, oxAt, mo);
                    var vy = Gather(motions, oyAt, mo);
                    var vz = Gather(motions, ozAt, mo);
                    var sx = (uy * vz - uz * vy) * two;
                    var sy = (uz * vx - ux * vz) * two;
                    var sz = (ux * vy - uy * vx) * two;
                    (vx + sx * uw + (uy * sz - uz * sy) + Gather(bodies, pxAt, bo)).Store(l->ComX + q);
                    (vy + sy * uw + (uz * sx - ux * sz) + Gather(bodies, pyAt, bo)).Store(l->ComY + q);
                    (vz + sz * uw + (ux * sy - uy * sx) + Gather(bodies, pzAt, bo)).Store(l->ComZ + q);
                }
                var mode = GatherInt(bodies, modeAt, bo);
                var zoned = Not(Vector256.Equals(mode & zoneBit, Vector256<int>.Zero));
                var falls = Vector256.Equals(mode & noGravity, Vector256<int>.Zero);
                zoned.Store(l->Zoned + q);
                (zoned | falls).Store(l->Gravity + q);
                var s = Gather(motions, factorAt, mo) * lag;
                var linX = Gather(motions, lxAt, mo);
                var linY = Gather(motions, lyAt, mo);
                var linZ = Gather(motions, lzAt, mo);
                Pick(falls, linX - gx * s, linX).Store(l->VelX + q);
                Pick(falls, linY - gy * s, linY).Store(l->VelY + q);
                Pick(falls, linZ - gz * s, linZ).Store(l->VelZ + q);
                Vector256<float>.Zero.Store(l->FX + q);
                Vector256<float>.Zero.Store(l->FY + q);
                Vector256<float>.Zero.Store(l->FZ + q);
                Vector256<float>.Zero.Store(l->TX + q);
                Vector256<float>.Zero.Store(l->TY + q);
                Vector256<float>.Zero.Store(l->TZ + q);
            }
        }

        [SkipLocalsInit]
        static void WaterWide(VolumeJob* j, WaterVolume* wp, Lanes* l, int c)
        {
            var w = *wp;
            var bodies = j->Bodies;
            var motions = j->Motions;
            var shapes = j->Shapes;
            var bounds = (float*)j->Bounds;
            int shapeAt = At(bodies, &bodies->Shape);
            int volumeAt = At(shapes, &shapes->Mass.Volume);
            int rxAt = At(bodies, &bodies->Pose.rot.x), ryAt = At(bodies, &bodies->Pose.rot.y), rzAt = At(bodies, &bodies->Pose.rot.z), rwAt = At(bodies, &bodies->Pose.rot.w);
            int cxAt = At(motions, &motions->CenterOfMass.rot.x), cyAt = At(motions, &motions->CenterOfMass.rot.y), czAt = At(motions, &motions->CenterOfMass.rot.z), cwAt = At(motions, &motions->CenterOfMass.rot.w);
            int axAt = At(motions, &motions->Angular.x), ayAt = At(motions, &motions->Angular.y), azAt = At(motions, &motions->Angular.z);
            int ixAt = At(motions, &motions->InvInertia.x), iyAt = At(motions, &motions->InvInertia.y), izAt = At(motions, &motions->InvInertia.z);
            var bodySize = Vector256.Create(sizeof(Body));
            var motionSize = Vector256.Create(sizeof(Motion));
            var shapeSize = Vector256.Create(sizeof(Shape));
            var boxSize = Vector256.Create(sizeof(Aabb));
            var half = Vector256.Create(0.5f);
            var zero = Vector256<float>.Zero;
            var two = Vector256.Create(2f);
            var surface = Vector256.Create(w.Surface);
            var ux = Vector256.Create(w.Up.x);
            var uy = Vector256.Create(w.Up.y);
            var uz = Vector256.Create(w.Up.z);
            var ax = Vector256.Create(MathF.Abs(w.Up.x));
            var ay = Vector256.Create(MathF.Abs(w.Up.y));
            var az = Vector256.Create(MathF.Abs(w.Up.z));
            var density = Vector256.Create(-w.Density);
            var wg = j->WorldGravity;
            var gx = Vector256.Create(wg.x);
            var gy = Vector256.Create(wg.y);
            var gz = Vector256.Create(wg.z);
            var drag = Vector256.Create(w.LinearDrag * 1f);
            var curX = Vector256.Create(w.Current.x);
            var curY = Vector256.Create(w.Current.y);
            var curZ = Vector256.Create(w.Current.z);
            float dt = j->Dt;
            float ca = w.AngularDrag * 1f;
            if (dt > 0f && ca * dt > 1f) ca = 1f / dt;
            bool spin = ca > 0f;
            var nca = Vector256.Create(-ca);
            for (int q = 0; q < c; q += 8)
            {
                var bi = Vector256.Load(l->Body + q);
                var xo = Avx2.MultiplyLow(bi, boxSize);
                var minX = Avx2.GatherVector256(bounds, xo, 1);
                var minY = Avx2.GatherVector256(bounds + 1, xo, 1);
                var minZ = Avx2.GatherVector256(bounds + 2, xo, 1);
                var maxX = Avx2.GatherVector256(bounds + 3, xo, 1);
                var maxY = Avx2.GatherVector256(bounds + 4, xo, 1);
                var maxZ = Avx2.GatherVector256(bounds + 5, xo, 1);
                var live = Overlap(minX, minY, minZ, maxX, maxY, maxZ, w.Region).AsInt32() & Valid(q, c);
                if (live == Vector256<int>.Zero) continue;
                var bo = Avx2.MultiplyLow(bi, bodySize);
                live &= Allowed(j, bo, w.Filter);
                var bcX = (minX + maxX) * half;
                var bcY = (minY + maxY) * half;
                var bcZ = (minZ + maxZ) * half;
                var heX = (maxX - minX) * half;
                var heY = (maxY - minY) * half;
                var heZ = (maxZ - minZ) * half;
                var dc = surface - (ux * bcX + uy * bcY + uz * bcZ);
                var ext = ax * heX + ay * heY + az * heZ;
                live &= Not(Vector256.LessThanOrEqual(dc, -ext).AsInt32());
                var total = Gather(shapes, volumeAt, Avx2.MultiplyLow(GatherInt(bodies, shapeAt, bo), shapeSize));
                live &= Not(Vector256.LessThanOrEqual(total, zero).AsInt32());
                uint liveBits = live.ExtractMostSignificantBits();
                if (liveBits == 0) continue;
                var full = live & Vector256.GreaterThanOrEqual(dc, ext).AsInt32();
                uint fullBits = full.ExtractMostSignificantBits();
                if (fullBits != 0)
                {
                    var comX = Vector256.Load(l->ComX + q);
                    var comY = Vector256.Load(l->ComY + q);
                    var comZ = Vector256.Load(l->ComZ + q);
                    var mass = Vector256.Load(l->Mass + q);
                    var fx = Vector256.Load(l->FX + q);
                    var fy = Vector256.Load(l->FY + q);
                    var fz = Vector256.Load(l->FZ + q);
                    var tx = Vector256.Load(l->TX + q);
                    var ty = Vector256.Load(l->TY + q);
                    var tz = Vector256.Load(l->TZ + q);
                    var lifted = full & Vector256.Load(l->Gravity + q);
                    var bs = density * total;
                    var bx = gx * bs;
                    var by = gy * bs;
                    var bz = gz * bs;
                    fx = Pick(lifted, fx + bx, fx);
                    fy = Pick(lifted, fy + by, fy);
                    fz = Pick(lifted, fz + bz, fz);
                    var dx = comX - comX;
                    var dy = comY - comY;
                    var dz = comZ - comZ;
                    tx = Pick(lifted, tx + (dy * bz - dz * by), tx);
                    ty = Pick(lifted, ty + (dz * bx - dx * bz), ty);
                    tz = Pick(lifted, tz + (dx * by - dy * bx), tz);
                    var lim = Limit(drag * mass, mass, dt);
                    fx = Pick(full, fx + (curX - Vector256.Load(l->VelX + q)) * lim, fx);
                    fy = Pick(full, fy + (curY - Vector256.Load(l->VelY + q)) * lim, fy);
                    fz = Pick(full, fz + (curZ - Vector256.Load(l->VelZ + q)) * lim, fz);
                    if (spin)
                    {
                        var mo = Avx2.MultiplyLow(bi, motionSize);
                        var iix = Gather(motions, ixAt, mo);
                        var iiy = Gather(motions, iyAt, mo);
                        var iiz = Gather(motions, izAt, mo);
                        var vx = Vector256.ConditionalSelect(Vector256.GreaterThan(iix, zero), Gather(motions, axAt, mo) / iix, zero) * nca;
                        var vy = Vector256.ConditionalSelect(Vector256.GreaterThan(iiy, zero), Gather(motions, ayAt, mo) / iiy, zero) * nca;
                        var vz = Vector256.ConditionalSelect(Vector256.GreaterThan(iiz, zero), Gather(motions, azAt, mo) / iiz, zero) * nca;
                        var pX = Gather(bodies, rxAt, bo);
                        var pY = Gather(bodies, ryAt, bo);
                        var pZ = Gather(bodies, rzAt, bo);
                        var pW = Gather(bodies, rwAt, bo);
                        var cX = Gather(motions, cxAt, mo);
                        var cY = Gather(motions, cyAt, mo);
                        var cZ = Gather(motions, czAt, mo);
                        var cW = Gather(motions, cwAt, mo);
                        var qx = pW * cX + pX * cW + pY * cZ - pZ * cY;
                        var qy = pW * cY - pX * cZ + pY * cW + pZ * cX;
                        var qz = pW * cZ + pX * cY - pY * cX + pZ * cW;
                        var qw = pW * cW - pX * cX - pY * cY - pZ * cZ;
                        var sx = (qy * vz - qz * vy) * two;
                        var sy = (qz * vx - qx * vz) * two;
                        var sz = (qx * vy - qy * vx) * two;
                        tx = Pick(full, tx + (vx + sx * qw + (qy * sz - qz * sy)), tx);
                        ty = Pick(full, ty + (vy + sy * qw + (qz * sx - qx * sz)), ty);
                        tz = Pick(full, tz + (vz + sz * qw + (qx * sy - qy * sx)), tz);
                    }
                    fx.Store(l->FX + q);
                    fy.Store(l->FY + q);
                    fz.Store(l->FZ + q);
                    tx.Store(l->TX + q);
                    ty.Store(l->TY + q);
                    tz.Store(l->TZ + q);
                }
                uint part = liveBits & ~fullBits;
                while (part != 0)
                {
                    int b = BitOperations.TrailingZeroCount(part);
                    part &= part - 1;
                    WaterLane(j, w, l, q + b);
                }
            }
        }

        [SkipLocalsInit]
        static void WindWide(VolumeJob* j, WindVolume* wp, Lanes* l, int c)
        {
            var w = *wp;
            var bounds = (float*)j->Bounds;
            var bodySize = Vector256.Create(sizeof(Body));
            var boxSize = Vector256.Create(sizeof(Aabb));
            var wx = Vector256.Create(w.Velocity.x);
            var wy = Vector256.Create(w.Velocity.y);
            var wz = Vector256.Create(w.Velocity.z);
            var drag = Vector256.Create(w.Drag);
            var one = Vector256.Create(1f);
            float dt = j->Dt;
            for (int q = 0; q < c; q += 8)
            {
                var bi = Vector256.Load(l->Body + q);
                var xo = Avx2.MultiplyLow(bi, boxSize);
                var minX = Avx2.GatherVector256(bounds, xo, 1);
                var minY = Avx2.GatherVector256(bounds + 1, xo, 1);
                var minZ = Avx2.GatherVector256(bounds + 2, xo, 1);
                var maxX = Avx2.GatherVector256(bounds + 3, xo, 1);
                var maxY = Avx2.GatherVector256(bounds + 4, xo, 1);
                var maxZ = Avx2.GatherVector256(bounds + 5, xo, 1);
                var live = Overlap(minX, minY, minZ, maxX, maxY, maxZ, w.Region).AsInt32() & Valid(q, c);
                if (live == Vector256<int>.Zero) continue;
                live &= Allowed(j, Avx2.MultiplyLow(bi, bodySize), w.Filter);
                var rx = wx - Vector256.Load(l->VelX + q);
                var ry = wy - Vector256.Load(l->VelY + q);
                var rz = wz - Vector256.Load(l->VelZ + q);
                var l2 = rx * rx + ry * ry + rz * rz;
                live &= Not(Vector256.LessThanOrEqual(l2, Vector256<float>.Zero).AsInt32());
                if (live == Vector256<int>.Zero) continue;
                var inv = one / Vector256.Sqrt(l2);
                var ex = maxX - minX;
                var ey = maxY - minY;
                var ez = maxZ - minZ;
                var area = Vector256.Abs(rx) * inv * ey * ez + Vector256.Abs(ry) * inv * ex * ez + Vector256.Abs(rz) * inv * ex * ey;
                var lim = Limit(drag * area, Vector256.Load(l->Mass + q), dt);
                var fx = Vector256.Load(l->FX + q);
                var fy = Vector256.Load(l->FY + q);
                var fz = Vector256.Load(l->FZ + q);
                Pick(live, fx + rx * lim, fx).Store(l->FX + q);
                Pick(live, fy + ry * lim, fy).Store(l->FY + q);
                Pick(live, fz + rz * lim, fz).Store(l->FZ + q);
            }
        }

        [SkipLocalsInit]
        static void GravityWide(VolumeJob* j, Lanes* l, int c)
        {
            var bodies = j->Bodies;
            var motions = j->Motions;
            int factorAt = At(motions, &motions->GravityFactor);
            var bodySize = Vector256.Create(sizeof(Body));
            var motionSize = Vector256.Create(sizeof(Motion));
            var zero = Vector256<float>.Zero;
            var one = Vector256.Create(1f);
            var tiny = Vector256.Create(1e-12f);
            int zones = j->GravityCount;
            for (int q = 0; q < c; q += 8)
            {
                var work = Vector256.Load(l->Gravity + q) & Valid(q, c);
                if (work == Vector256<int>.Zero) continue;
                var bi = Vector256.Load(l->Body + q);
                var bo = Avx2.MultiplyLow(bi, bodySize);
                var comX = Vector256.Load(l->ComX + q);
                var comY = Vector256.Load(l->ComY + q);
                var comZ = Vector256.Load(l->ComZ + q);
                var gx = zero;
                var gy = zero;
                var gz = zero;
                var replaced = Vector256<int>.Zero;
                for (int k = 0; k < zones; k++)
                {
                    ref var z = ref j->Gravity[k];
                    Vector256<int> hit;
                    Vector256<float> ox, oy, oz;
                    if (z.Kind == GravityKind.Directional)
                    {
                        var r = z.Region;
                        hit = (Vector256.GreaterThanOrEqual(comX, Vector256.Create(r.min.x)) & Vector256.LessThanOrEqual(comX, Vector256.Create(r.max.x)) &
                            Vector256.GreaterThanOrEqual(comY, Vector256.Create(r.min.y)) & Vector256.LessThanOrEqual(comY, Vector256.Create(r.max.y)) &
                            Vector256.GreaterThanOrEqual(comZ, Vector256.Create(r.min.z)) & Vector256.LessThanOrEqual(comZ, Vector256.Create(r.max.z))).AsInt32();
                        ox = Vector256.Create(z.Gravity.x);
                        oy = Vector256.Create(z.Gravity.y);
                        oz = Vector256.Create(z.Gravity.z);
                    }
                    else
                    {
                        var dx = Vector256.Create(z.Center.x) - comX;
                        var dy = Vector256.Create(z.Center.y) - comY;
                        var dz = Vector256.Create(z.Center.z) - comZ;
                        var d2 = dx * dx + dy * dy + dz * dz;
                        hit = Not(Vector256.GreaterThan(d2, Vector256.Create(z.Radius * z.Radius)).AsInt32());
                        var dist = Vector256.Sqrt(d2);
                        Vector256<float> s;
                        if (z.Falloff == Falloff.Linear)
                        {
                            var inner = Vector256.Create(z.InnerRadius);
                            var v = one - (dist - inner) / Vector256.Create(M.Max(z.Radius - z.InnerRadius, 1e-6f));
                            s = Vector256.ConditionalSelect(Vector256.LessThanOrEqual(dist, inner), one, Vector256.ConditionalSelect(Vector256.GreaterThan(zero, v), zero, v));
                        }
                        else if (z.Falloff == Falloff.InverseSquare)
                        {
                            float r0 = M.Max(z.InnerRadius, 1e-3f);
                            var vr0 = Vector256.Create(r0);
                            s = Vector256.ConditionalSelect(Vector256.LessThan(dist, vr0), dist / vr0, Vector256.Create(r0 * r0) / d2);
                        }
                        else s = one;
                        var f = Vector256.Create(z.Strength) * s / dist;
                        var near = Vector256.LessThanOrEqual(d2, tiny);
                        ox = Vector256.ConditionalSelect(near, zero, dx * f);
                        oy = Vector256.ConditionalSelect(near, zero, dy * f);
                        oz = Vector256.ConditionalSelect(near, zero, dz * f);
                    }
                    hit &= work & Allowed(j, bo, z.Filter);
                    if (z.Additive == 0)
                    {
                        hit &= Not(replaced);
                        replaced |= hit;
                    }
                    gx = Pick(hit, gx + ox, gx);
                    gy = Pick(hit, gy + oy, gy);
                    gz = Pick(hit, gz + oz, gz);
                }
                uint flip = ((replaced ^ Vector256.Load(l->Zoned + q)) & work).ExtractMostSignificantBits();
                while (flip != 0)
                {
                    int b = BitOperations.TrailingZeroCount(flip);
                    flip &= flip - 1;
                    bodies[l->Body[q + b]].Mode ^= Modes.ZoneGravity | Modes.NoGravity;
                }
                var sc = Vector256.Load(l->Mass + q) * Gather(motions, factorAt, Avx2.MultiplyLow(bi, motionSize));
                var fx = Vector256.Load(l->FX + q);
                var fy = Vector256.Load(l->FY + q);
                var fz = Vector256.Load(l->FZ + q);
                Pick(work, fx + gx * sc, fx).Store(l->FX + q);
                Pick(work, fy + gy * sc, fy).Store(l->FY + q);
                Pick(work, fz + gz * sc, fz).Store(l->FZ + q);
            }
        }
#endif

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
        static uint Bits(float v) => *(uint*)&v & 0x7fffffffu;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float Limit(float c, float mass, float dt) => dt > 0f && c * dt > mass ? mass / dt : c;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void WaterOne(VolumeJob* job, in WaterVolume w, in Body b, in Motion m, in Aabb box, V3 vel, V3 com, float mass, bool gravity, ref V3 f, ref V3 t)
        {
            ref var s = ref job->Shapes[b.Shape];
            float total = s.Mass.Volume;
            if (total <= 0f) return;
            var bc = (box.min + box.max) * 0.5f;
            var he = (box.max - box.min) * 0.5f;
            float dc = w.Surface - M.Dot(w.Up, bc);
            float ext = MathF.Abs(w.Up.x) * he.x + MathF.Abs(w.Up.y) * he.y + MathF.Abs(w.Up.z) * he.z;
            float vol;
            V3 centre;
            if (dc >= ext)
            {
                vol = total;
                centre = com;
            }
            else
            {
                vol = Submerged(job->Shapes, job->Children, b.Shape, b.Pose, w.Up, w.Surface, out centre);
                if (vol <= 0f) return;
            }
            float frac = vol < total ? vol / total : 1f;
            if (gravity)
            {
                var buoy = job->WorldGravity * (-w.Density * vol);
                f += buoy;
                t += M.Cross(centre - com, buoy);
            }
            f += (w.Current - vel) * Limit(w.LinearDrag * frac * mass, mass, job->Dt);
            float ca = w.AngularDrag * frac;
            if (job->Dt > 0f && ca * job->Dt > 1f) ca = 1f / job->Dt;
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

        [MethodImpl(MethodImplOptions.NoInlining)]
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
