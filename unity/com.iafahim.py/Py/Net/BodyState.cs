using System;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace Py
{
    public struct BodyQuant
    {
        public int PositionShift;
        public int PositionBits;
        public int RotationBits;
        public int LinearShift;
        public int LinearBits;
        public int AngularShift;
        public int AngularBits;
        public float Extrapolation;

        public static BodyQuant Default(float deltaTime) => new BodyQuant
        {
            PositionShift = 10,
            PositionBits = 24,
            RotationBits = 15,
            LinearShift = 8,
            LinearBits = 18,
            AngularShift = 8,
            AngularBits = 16,
            Extrapolation = deltaTime,
        };

        public readonly bool IsValid =>
            Shift(PositionShift) && Shift(LinearShift) && Shift(AngularShift)
            && Width(PositionBits) && Width(LinearBits) && Width(AngularBits)
            && RotationBits >= 4 && RotationBits <= 20
            && Extrapolation >= 0f && Extrapolation < 1f;

        static bool Shift(int s) => s >= -16 && s <= 24;

        static bool Width(int b) => b >= 2 && b <= 24;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct QBody
    {
        public int Px;
        public int Py;
        public int Pz;
        public int Ra;
        public int Rb;
        public int Rc;
        public int Lx;
        public int Ly;
        public int Lz;
        public int Ax;
        public int Ay;
        public int Az;
        public int Largest;
        public int Valid;
        public long Tick;
    }

    internal struct QuantScales
    {
        public float Position;
        public float PositionInv;
        public float Linear;
        public float LinearInv;
        public float Angular;
        public float AngularInv;
        public float Rotation;
        public float RotationInv;
        public float Lead;
        public int PositionLimit;
        public int RotationLimit;
        public int LinearLimit;
        public int AngularLimit;

        public static QuantScales From(in BodyQuant q)
        {
            var s = default(QuantScales);
            s.Position = BodyStates.Pow2(q.PositionShift);
            s.PositionInv = BodyStates.Pow2(-q.PositionShift);
            s.Linear = BodyStates.Pow2(q.LinearShift);
            s.LinearInv = BodyStates.Pow2(-q.LinearShift);
            s.Angular = BodyStates.Pow2(q.AngularShift);
            s.AngularInv = BodyStates.Pow2(-q.AngularShift);
            s.PositionLimit = (1 << (q.PositionBits - 1)) - 1;
            s.LinearLimit = (1 << (q.LinearBits - 1)) - 1;
            s.AngularLimit = (1 << (q.AngularBits - 1)) - 1;
            s.RotationLimit = (1 << (q.RotationBits - 1)) - 1;
            s.Rotation = s.RotationLimit * 1.41421356f;
            s.RotationInv = 1f / s.Rotation;
            s.Lead = s.LinearInv * q.Extrapolation * s.Position;
            return s;
        }
    }

    public static unsafe class BodyStates
    {
        public static float Pow2(int e)
        {
            float v = 1f;
            if (e >= 0)
            {
                for (int i = 0; i < e; i++) v *= 2f;
            }
            else
            {
                for (int i = 0; i < -e; i++) v *= 0.5f;
            }

            return v;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static int Round(float v, int limit)
        {
            if (!(v > -limit)) return float.IsNaN(v) ? 0 : -limit;
            if (v >= limit) return limit;
            float f = MathF.Floor(v);
            return (int)f + (v - f >= 0.5f ? 1 : 0);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Small(int largest, out int i0, out int i1, out int i2)
        {
            i0 = largest == 0 ? 1 : 0;
            i1 = largest <= 1 ? 2 : 1;
            i2 = largest <= 2 ? 3 : 2;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float Rebuild(int a, int b, int c, float inv, out float fa, out float fb, out float fc)
        {
            fa = a * inv;
            fb = b * inv;
            fc = c * inv;
            float sum = fa * fa + fb * fb + fc * fc;
            return sum < 1f ? MathF.Sqrt(1f - sum) : 0f;
        }

        public static int QuantiseRotation(Q rot, int bits, out int a, out int b, out int c)
        {
            int limit = (1 << (bits - 1)) - 1;
            float scale = limit * 1.41421356f;
            return QuantiseRotation(rot, limit, scale, 1f / scale, out a, out b, out c);
        }

        static int QuantiseRotation(Q rot, int limit, float scale, float inv, out int a, out int b, out int c)
        {
            float x = rot.x, y = rot.y, z = rot.z, w = rot.w;
            float len = x * x + y * y + z * z + w * w;
            if (!(len > 0f) || len == float.PositiveInfinity)
            {
                a = b = c = 0;
                return 3;
            }

            if (len < 0.99999f || len > 1.00001f)
            {
                float n = 1f / MathF.Sqrt(len);
                x *= n;
                y *= n;
                z *= n;
                w *= n;
            }

            float ax = MathF.Abs(x), ay = MathF.Abs(y), az = MathF.Abs(z), aw = MathF.Abs(w);
            int largest = 0;
            float best = ax;
            if (ay > best) { best = ay; largest = 1; }
            if (az > best) { best = az; largest = 2; }
            if (aw > best) largest = 3;
            float s0, s1, s2, top;
            switch (largest)
            {
                case 0: s0 = y; s1 = z; s2 = w; top = x; break;
                case 1: s0 = x; s1 = z; s2 = w; top = y; break;
                case 2: s0 = x; s1 = y; s2 = w; top = z; break;
                default: s0 = x; s1 = y; s2 = z; top = w; break;
            }

            float k = top < 0f ? -scale : scale;
            a = Round(s0 * k, limit);
            b = Round(s1 * k, limit);
            c = Round(s2 * k, limit);
            int most = Abs(a) > Abs(b) ? Abs(a) : Abs(b);
            if (Abs(c) > most) most = Abs(c);
            if ((most + 1) * inv < 0.49f) return largest;
            for (int guard = 0; guard < 3 * limit + 3; guard++)
            {
                float r = Rebuild(a, b, c, inv, out _, out _, out _);
                if ((Abs(a) + 1) * inv > r) a -= a > 0 ? 1 : -1;
                else if ((Abs(b) + 1) * inv > r) b -= b > 0 ? 1 : -1;
                else if ((Abs(c) + 1) * inv > r) c -= c > 0 ? 1 : -1;
                else break;
            }

            return largest;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int Abs(int v) => v < 0 ? -v : v;

        public static Q DequantiseRotation(int largest, int a, int b, int c, int bits)
        {
            int limit = (1 << (bits - 1)) - 1;
            return DequantiseRotation(largest, a, b, c, 1f / (limit * 1.41421356f));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Q DequantiseRotation(int largest, int a, int b, int c, float inv)
        {
            float w = Rebuild(a, b, c, inv, out float fa, out float fb, out float fc);
            switch (largest & 3)
            {
                case 0: return new Q(w, fa, fb, fc);
                case 1: return new Q(fa, w, fb, fc);
                case 2: return new Q(fa, fb, w, fc);
                default: return new Q(fa, fb, fc, w);
            }
        }

        public static QBody Quantise(in Pose pose, V3 linear, V3 angular, in BodyQuant q, long tick)
        {
            var s = QuantScales.From(in q);
            return Quantise(in pose, linear, angular, in s, tick);
        }

        internal static QBody Quantise(in Pose pose, V3 linear, V3 angular, in QuantScales s, long tick)
        {
            QBody r;
            Quantise(in pose, linear, angular, in s, tick, out r);
            return r;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static void Quantise(in Pose pose, V3 linear, V3 angular, in QuantScales s, long tick, out QBody r)
        {
            r.Px = Round(pose.pos.x * s.Position, s.PositionLimit);
            r.Py = Round(pose.pos.y * s.Position, s.PositionLimit);
            r.Pz = Round(pose.pos.z * s.Position, s.PositionLimit);
            r.Largest = QuantiseRotation(pose.rot, s.RotationLimit, s.Rotation, s.RotationInv, out r.Ra, out r.Rb, out r.Rc);
            r.Lx = Round(linear.x * s.Linear, s.LinearLimit);
            r.Ly = Round(linear.y * s.Linear, s.LinearLimit);
            r.Lz = Round(linear.z * s.Linear, s.LinearLimit);
            r.Ax = Round(angular.x * s.Angular, s.AngularLimit);
            r.Ay = Round(angular.y * s.Angular, s.AngularLimit);
            r.Az = Round(angular.z * s.Angular, s.AngularLimit);
            r.Valid = 1;
            r.Tick = tick;
        }

        public static void Dequantise(in QBody b, in BodyQuant q, out Pose pose, out V3 linear, out V3 angular)
        {
            var s = QuantScales.From(in q);
            Dequantise(in b, in s, out pose, out linear, out angular);
        }

        internal static void Dequantise(in QBody b, in QuantScales s, out Pose pose, out V3 linear, out V3 angular)
        {
            pose = new Pose(DequantiseRotation(b.Largest, b.Ra, b.Rb, b.Rc, s.RotationInv), new V3(b.Px * s.PositionInv, b.Py * s.PositionInv, b.Pz * s.PositionInv));
            linear = new V3(b.Lx * s.LinearInv, b.Ly * s.LinearInv, b.Lz * s.LinearInv);
            angular = new V3(b.Ax * s.AngularInv, b.Ay * s.AngularInv, b.Az * s.AngularInv);
        }

        public static bool Same(in QBody a, in QBody b) =>
            a.Px == b.Px && a.Py == b.Py && a.Pz == b.Pz
            && a.Ra == b.Ra && a.Rb == b.Rb && a.Rc == b.Rc && a.Largest == b.Largest
            && a.Lx == b.Lx && a.Ly == b.Ly && a.Lz == b.Lz
            && a.Ax == b.Ax && a.Ay == b.Ay && a.Az == b.Az
            && a.Valid == b.Valid;

        public static void Capture(in World world, ReadOnlySpan<int> ids, in BodyQuant q, Span<QBody> dst)
        {
            var s = QuantScales.From(in q);
            int n = ids.Length < dst.Length ? ids.Length : dst.Length;
            for (int i = 0; i < n; i++)
            {
                int id = ids[i];
                if ((uint)id >= (uint)world.Bodies.Length || !world.Bodies.Ptr[id].IsAlive)
                {
                    dst[i] = new QBody { Tick = world.Tick };
                    continue;
                }

                ref readonly Motion m = ref world.Motions.Ptr[id];
                Quantise(in world.Bodies.Ptr[id].Pose, m.Linear, m.Angular, in s, world.Tick, out dst[i]);
            }
        }

        public static int QuantiseWorldBodies(ref World world, ReadOnlySpan<int> ids, in BodyQuant q, Span<QBody> table)
        {
            var s = QuantScales.From(in q);
            int changed = 0;
            bool keep = table.Length >= ids.Length;
            for (int i = 0; i < ids.Length; i++)
            {
                int id = ids[i];
                if ((uint)id >= (uint)world.Bodies.Length || !world.Bodies.Ptr[id].IsAlive)
                {
                    if (keep) table[i] = new QBody { Tick = world.Tick };
                    continue;
                }

                ref Motion m = ref world.Motions.Ptr[id];
                Quantise(in world.Bodies.Ptr[id].Pose, m.Linear, m.Angular, in s, world.Tick, out QBody qb);
                if (keep) table[i] = qb;
                if (Store(ref world, id, in qb, in s)) changed++;
            }

            return changed;
        }

        public static int Apply(ref World world, ReadOnlySpan<int> ids, ReadOnlySpan<QBody> table, long tick, in BodyQuant q)
        {
            var s = QuantScales.From(in q);
            int applied = 0;
            int n = ids.Length < table.Length ? ids.Length : table.Length;
            for (int i = 0; i < n; i++)
            {
                ref readonly QBody b = ref table[i];
                int id = ids[i];
                if (b.Valid == 0 || b.Tick != tick || (uint)id >= (uint)world.Bodies.Length || !world.Bodies.Ptr[id].IsAlive) continue;
                applied++;
                if (Store(ref world, id, in b, in s) && world.IsSleeping(id)) world.Wake(id);
            }

            return applied;
        }

        static bool Store(ref World world, int id, in QBody b, in QuantScales s)
        {
            Dequantise(in b, in s, out Pose pose, out V3 linear, out V3 angular);
            Body* body = world.Bodies.Ptr + id;
            Motion* m = world.Motions.Ptr + id;
            if (Bits(in body->Pose, in pose) && Bits(m->Linear, linear) && Bits(m->Angular, angular)) return false;
            world.BodyRef(id).Pose = pose;
            m->Linear = linear;
            m->Angular = angular;
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Bits(float a, float b) => *(int*)&a == *(int*)&b;

        static bool Bits(V3 a, V3 b) => Bits(a.x, b.x) && Bits(a.y, b.y) && Bits(a.z, b.z);

        static bool Bits(in Pose a, in Pose b) => Bits(a.pos, b.pos) && Bits(a.rot.x, b.rot.x) && Bits(a.rot.y, b.rot.y) && Bits(a.rot.z, b.rot.z) && Bits(a.rot.w, b.rot.w);
    }
}
