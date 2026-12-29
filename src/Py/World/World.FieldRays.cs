using System;
using System.Runtime.CompilerServices;
#if NET
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;
#endif

namespace Py
{
    public unsafe partial struct World
    {
        [SkipLocalsInit]
        readonly void FieldRays(RaySlot* slots, RayDeferred* list, int count)
        {
            int i = 0;
#if NET
            if (Vector128.IsHardwareAccelerated)
                for (; i < count; i += 4) FieldLanes(slots, list + i, count - i < 4 ? count - i : 4);
#endif
            for (; i < count; i++) FieldScalar(slots, list[i]);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        readonly void FieldScalar(RaySlot* slots, RayDeferred e)
        {
            ref var slot = ref slots[e.Slot];
            ref var b = ref Bodies.Ptr[e.Body];
            if (!Narrow.RayShape(Shapes, b.Shape, b.Pose, slot.Start, slot.Delta, slot.Best, out float f, out var n, out int sk)) return;
            Take(ref slot, e.Body, f, n, sk);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Take(ref RaySlot slot, int body, float f, in V3 n, int sk)
        {
            if (f > slot.Best || (f == slot.Best && slot.Body >= 0 && body >= slot.Body)) return;
            slot.Best = f;
            slot.Normal.x = n.x;
            slot.Normal.y = n.y;
            slot.Normal.z = n.z;
            slot.Body = body;
            slot.SubKey = sk;
        }

#if NET
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector128<float> VMin(Vector128<float> a, Vector128<float> b) => Sse.IsSupported ? Sse.Min(a, b) : Vector128.ConditionalSelect(Vector128.LessThan(a, b), a, b);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector128<float> VMax(Vector128<float> a, Vector128<float> b) => Sse.IsSupported ? Sse.Max(a, b) : Vector128.ConditionalSelect(Vector128.GreaterThan(a, b), a, b);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Rotate(Vector128<float> qx, Vector128<float> qy, Vector128<float> qz, Vector128<float> qw, ref Vector128<float> x, ref Vector128<float> y, ref Vector128<float> z)
        {
            var two = Vector128.Create(2f);
            var tx = (qy * z - qz * y) * two;
            var ty = (qz * x - qx * z) * two;
            var tz = (qx * y - qy * x) * two;
            var rx = x + tx * qw + (qy * tz - qz * ty);
            var ry = y + ty * qw + (qz * tx - qx * tz);
            var rz = z + tz * qw + (qx * ty - qy * tx);
            x = rx;
            y = ry;
            z = rz;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector128<float> Span(Vector128<float> lo, Vector128<float> hi, Vector128<float> cell, Vector128<float> last, out Vector128<float> c0, out Vector128<float> c1, out Vector128<float> valid)
        {
            var zero = Vector128<float>.Zero;
            var f0 = Vector128.Floor(lo / cell);
            var f1 = Vector128.Floor(hi / cell);
            var withinLast = Vector128.LessThanOrEqual(f0, last);
            if (Vector128.ExtractMostSignificantBits(withinLast) != 0b1111u)
            {
                var onEdge = Vector128.GreaterThan(f0, last) & Vector128.GreaterThan(cell, zero) &
                    Vector128.LessThanOrEqual(lo, (last + Vector128.Create(1f)) * cell);
                f0 = Vector128.ConditionalSelect(onEdge, last, f0);
                withinLast |= onEdge;
            }
            c0 = Vector128.ConditionalSelect(Vector128.LessThan(f0, zero), zero, f0);
            c1 = Vector128.ConditionalSelect(Vector128.GreaterThan(f1, last), last, f1);
            valid = Vector128.GreaterThanOrEqual(f1, zero) & withinLast & Vector128.LessThanOrEqual(c0, c1);
            return Vector128.Equals(c0, c1);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector128<float> Triangle(Vector128<float> ox, Vector128<float> oy, Vector128<float> oz, Vector128<float> dx, Vector128<float> dy, Vector128<float> dz,
            Vector128<float> ax, Vector128<float> ay, Vector128<float> az, Vector128<float> bx, Vector128<float> by, Vector128<float> bz, Vector128<float> cx, Vector128<float> cy, Vector128<float> cz,
            Vector128<float> max, out Vector128<float> t, out Vector128<float> nx, out Vector128<float> ny, out Vector128<float> nz, out Vector128<float> den)
        {
            var zero = Vector128<float>.Zero;
            var e1x = bx - ax;
            var e1y = by - ay;
            var e1z = bz - az;
            var e2x = cx - ax;
            var e2y = cy - ay;
            var e2z = cz - az;
            nx = e1y * e2z - e1z * e2y;
            ny = e1z * e2x - e1x * e2z;
            nz = e1x * e2y - e1y * e2x;
            den = -(dx * nx + dy * ny + dz * nz);
            var ok = Wide.Not(Vector128.LessThan(Vector128.Abs(den), Vector128.Create(1e-20f)));
            var aox = ox - ax;
            var aoy = oy - ay;
            var aoz = oz - az;
            t = (aox * nx + aoy * ny + aoz * nz) / den;
            ok &= Wide.Not(Vector128.LessThan(t, zero) | Vector128.GreaterThan(t, max));
            var ex = dy * aoz - dz * aoy;
            var ey = dz * aox - dx * aoz;
            var ez = dx * aoy - dy * aox;
            var v = -(e2x * ex + e2y * ey + e2z * ez) / den;
            var w = (e1x * ex + e1y * ey + e1z * ez) / den;
            ok &= Wide.Not(Vector128.LessThan(v, zero) | Vector128.LessThan(w, zero) | Vector128.GreaterThan(v + w, Vector128.Create(1f)));
            return ok;
        }

        [SkipLocalsInit]
        readonly void FieldLanes(RaySlot* slots, RayDeferred* list, int n)
        {
            float* g = stackalloc float[24 * 4];
            float** h = stackalloc float*[4];
            int* sx = stackalloc int[4];
            for (int j = 0; j < 4; j++)
            {
                var e = list[j < n ? j : 0];
                ref var slot = ref slots[e.Slot];
                ref var b = ref Bodies.Ptr[e.Body];
                ref var s = ref Shapes.Shapes.Ptr[b.Shape];
                g[j] = slot.Start.x;
                g[4 + j] = slot.Start.y;
                g[8 + j] = slot.Start.z;
                g[12 + j] = slot.Delta.x;
                g[16 + j] = slot.Delta.y;
                g[20 + j] = slot.Delta.z;
                g[24 + j] = slot.Best;
                g[28 + j] = b.Pose.rot.x;
                g[32 + j] = b.Pose.rot.y;
                g[36 + j] = b.Pose.rot.z;
                g[40 + j] = b.Pose.rot.w;
                g[44 + j] = b.Pose.pos.x;
                g[48 + j] = b.Pose.pos.y;
                g[52 + j] = b.Pose.pos.z;
                g[56 + j] = s.A.x;
                g[60 + j] = s.A.y;
                g[64 + j] = s.A.z;
                g[68 + j] = s.Count - 2;
                g[72 + j] = s.Count2 - 2;
                g[76 + j] = s.Radius;
                h[j] = Shapes.Heights.Ptr + s.Data;
                sx[j] = s.Count;
            }
            var zero = Vector128<float>.Zero;
            var qx = -Vector128.Load(g + 28);
            var qy = -Vector128.Load(g + 32);
            var qz = -Vector128.Load(g + 36);
            var qw = Vector128.Load(g + 40);
            var ox = Vector128.Load(g) - Vector128.Load(g + 44);
            var oy = Vector128.Load(g + 4) - Vector128.Load(g + 48);
            var oz = Vector128.Load(g + 8) - Vector128.Load(g + 52);
            Rotate(qx, qy, qz, qw, ref ox, ref oy, ref oz);
            var dx = Vector128.Load(g + 12);
            var dy = Vector128.Load(g + 16);
            var dz = Vector128.Load(g + 20);
            Rotate(qx, qy, qz, qw, ref dx, ref dy, ref dz);
            var max = Vector128.Load(g + 24);
            var scx = Vector128.Load(g + 56);
            var scy = Vector128.Load(g + 60);
            var scz = Vector128.Load(g + 64);
            var lastX = Vector128.Load(g + 68);
            var lastZ = Vector128.Load(g + 72);
            var rad = Vector128.Load(g + 76);
            var fast = Vector128.Equals(dx, zero) & Vector128.Equals(dz, zero) & Vector128.GreaterThanOrEqual(Vector128.Abs(dx) * scz, Vector128.Abs(dz) * scx);
            var endU = ox + dx * max;
            var singleX = Span(VMin(ox, endU) - zero, VMax(ox, endU) + zero, scx, lastX, out var colRaw, out _, out var validX);
            var ci = Vector128.ConvertToInt32(colRaw);
            var col = Vector128.ConvertToSingle(ci);
            var x0 = col * scx;
            var x1 = (col + Vector128.Create(1f)) * scx;
            var inside = Wide.Not(Vector128.LessThan(ox, x0 - zero) | Vector128.GreaterThan(ox, x1 + zero));
            var va = oz + dz * zero;
            var vb = oz + dz * max;
            var ya = oy + dy * zero;
            var yb = oy + dy * max;
            var ylo = VMin(ya, yb) - zero;
            var yhi = VMax(ya, yb) + zero;
            var singleZ = Span(VMin(va, vb) - zero, VMax(va, vb) + zero, scz, lastZ, out var rowRaw, out _, out var validZ);
            var ri = Vector128.ConvertToInt32(rowRaw);
            var row = Vector128.ConvertToSingle(ri);
            var live = fast & validX & singleX & inside & validZ & singleZ;
            var fallback = Wide.Not(fast) | (fast & validX & Wide.Not(singleX)) | (fast & validX & singleX & inside & validZ & Wide.Not(singleZ));
            int liveMask = (int)Vector128.ExtractMostSignificantBits(live);
            int fallMask = (int)Vector128.ExtractMostSignificantBits(fallback);
            if (n < 4)
            {
                liveMask &= (1 << n) - 1;
                fallMask &= (1 << n) - 1;
            }
            if (liveMask != 0)
            {
                int* key = stackalloc int[4];
                for (int j = 0; j < 4; j++)
                {
                    if ((liveMask & (1 << j)) == 0)
                    {
                        g[j] = g[4 + j] = g[8 + j] = g[12 + j] = 0f;
                        key[j] = 0;
                        continue;
                    }
                    int c = ci.GetElement(j), r = ri.GetElement(j), w = sx[j];
                    var hp = h[j] + r * w + c;
                    g[j] = hp[0];
                    g[4 + j] = hp[1];
                    g[8 + j] = hp[w];
                    g[12 + j] = hp[w + 1];
                    key[j] = (r * (w - 1) + c) * 2;
                }
                var h00 = Vector128.Load(g);
                var h10 = Vector128.Load(g + 4);
                var h01 = Vector128.Load(g + 8);
                var h11 = Vector128.Load(g + 12);
                var lo = VMin(VMin(h00, h10), VMin(h01, h11)) * scy - rad;
                var hi = VMax(VMax(h00, h10), VMax(h01, h11)) * scy + rad;
                live &= Wide.Not(Vector128.LessThan(hi, ylo) | Vector128.GreaterThan(lo, yhi));
                var y00 = h00 * scy;
                var y10 = h10 * scy;
                var y01 = h01 * scy;
                var y11 = h11 * scy;
                var z0 = row * scz;
                var z1 = (row + Vector128.Create(1f)) * scz;
                var hit1 = live & Triangle(ox, oy, oz, dx, dy, dz, x0, y00, z0, x0, y01, z1, x1, y11, z1, max, out var t1, out var n1x, out var n1y, out var n1z, out var den1);
                var max2 = Vector128.ConditionalSelect(hit1, t1, max);
                var hit2 = live & Triangle(ox, oy, oz, dx, dy, dz, x0, y00, z0, x1, y11, z1, x1, y10, z0, max2, out var t2, out var n2x, out var n2y, out var n2z, out var den2);
                var take2 = hit2 & (Wide.Not(hit1) | Vector128.LessThan(t2, t1));
                var any = hit1 | take2;
                int hitMask = (int)Vector128.ExtractMostSignificantBits(any) & liveMask;
                if (hitMask != 0)
                {
                    var t = Vector128.ConditionalSelect(take2, t2, t1);
                    var nx = Vector128.ConditionalSelect(take2, n2x, n1x);
                    var ny = Vector128.ConditionalSelect(take2, n2y, n1y);
                    var nz = Vector128.ConditionalSelect(take2, n2z, n1z);
                    var den = Vector128.ConditionalSelect(take2, den2, den1);
                    var flip = Vector128.GreaterThan(den, zero);
                    nx = Vector128.ConditionalSelect(flip, nx, -nx);
                    ny = Vector128.ConditionalSelect(flip, ny, -ny);
                    nz = Vector128.ConditionalSelect(flip, nz, -nz);
                    var inv = Vector128.Create(1f) / Vector128.Sqrt(nx * nx + ny * ny + nz * nz);
                    nx *= inv;
                    ny *= inv;
                    nz *= inv;
                    Rotate(-qx, -qy, -qz, qw, ref nx, ref ny, ref nz);
                    nx.Store(g);
                    ny.Store(g + 4);
                    nz.Store(g + 8);
                    t.Store(g + 12);
                    int sel = (int)Vector128.ExtractMostSignificantBits(take2);
                    for (int j = 0; j < n; j++)
                    {
                        if ((hitMask & (1 << j)) == 0) continue;
                        var e = list[j];
                        Take(ref slots[e.Slot], e.Body, g[12 + j], new V3(g[j], g[4 + j], g[8 + j]), key[j] + ((sel >> j) & 1));
                    }
                }
            }
            for (int j = 0; j < n; j++)
                if ((fallMask & (1 << j)) != 0) FieldScalar(slots, list[j]);
        }
#endif
    }
}
