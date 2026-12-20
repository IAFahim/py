using System;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
#if NET
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;
#endif

namespace Py
{
    [StructLayout(LayoutKind.Sequential)]
    public unsafe struct WideNode
    {
        public fixed float MinX[4];
        public fixed float MinY[4];
        public fixed float MinZ[4];
        public fixed float MaxX[4];
        public fixed float MaxY[4];
        public fixed float MaxZ[4];
        public fixed int Child[4];
        public fixed int Count[4];
    }

    public static unsafe class Wide
    {
        public const int StackSize = 256;

#if NET
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static Vector128<float> Not(Vector128<float> mask) => mask ^ Vector128<float>.AllBitsSet;
#endif

        [SkipLocalsInit]
        public static int Collapse(TreeNode* nodes, int count, ref AlignedBuf<WideNode> wide, ref Buf<int> source, int itemOffset)
        {
            if (count == 0) return 0;
            int baseIndex = wide.Length;
            int* slot = stackalloc int[4];
            int* child = stackalloc int[4];
            Append(ref wide, ref source);
            int pending = -1;
            PushPending(ref source, baseIndex, 0, 0, ref pending);
            while (pending >= 0)
            {
                int w = pending;
                int* task = source.Ptr + 4 * (baseIndex + w);
                int b = task[0];
                pending = task[1];
                int n;
                ref var bn = ref nodes[b];
                if (bn.IsLeaf)
                {
                    slot[0] = b;
                    n = 1;
                }
                else
                {
                    slot[0] = bn.Left;
                    slot[1] = bn.Right;
                    n = 2;
                    while (n < 4)
                    {
                        int best = -1;
                        float area = -1f;
                        for (int k = 0; k < n; k++)
                        {
                            ref var c = ref nodes[slot[k]];
                            if (c.IsLeaf) continue;
                            float a = c.Bounds.SurfaceArea;
                            if (a > area)
                            {
                                area = a;
                                best = k;
                            }
                        }
                        if (best < 0) break;
                        int s = slot[best];
                        for (int k = n; k > best + 1; k--) slot[k] = slot[k - 1];
                        slot[best] = nodes[s].Left;
                        slot[best + 1] = nodes[s].Right;
                        n++;
                    }
                }
                for (int k = 0; k < n; k++) child[k] = nodes[slot[k]].IsLeaf ? -1 : Append(ref wide, ref source) - baseIndex;
                for (int k = n - 1; k >= 0; k--)
                {
                    if (child[k] < 0) continue;
                    PushPending(ref source, baseIndex, child[k], slot[k], ref pending);
                }
                var wn = wide.Ptr + baseIndex + w;
                int* src = source.Ptr + 4 * (baseIndex + w);
                for (int k = 0; k < 4; k++)
                {
                    if (k >= n)
                    {
                        wn->MinX[k] = wn->MinY[k] = wn->MinZ[k] = 0f;
                        wn->MaxX[k] = wn->MaxY[k] = wn->MaxZ[k] = 0f;
                        wn->Child[k] = 0;
                        wn->Count[k] = -1;
                        src[k] = -1;
                        continue;
                    }
                    ref var c = ref nodes[slot[k]];
                    Set(wn, k, c.Bounds);
                    src[k] = slot[k];
                    if (c.IsLeaf)
                    {
                        wn->Child[k] = c.First + itemOffset;
                        wn->Count[k] = c.Count;
                    }
                    else
                    {
                        wn->Child[k] = child[k];
                        wn->Count[k] = 0;
                    }
                }
            }
            return wide.Length - baseIndex;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void PushPending(ref Buf<int> source, int baseIndex, int output, int input, ref int pending)
        {
            int* task = source.Ptr + 4 * (baseIndex + output);
            task[0] = input;
            task[1] = pending;
            pending = output;
        }

        static int Append(ref AlignedBuf<WideNode> wide, ref Buf<int> source)
        {
            int i = wide.Length;
            if (i == wide.Capacity) wide.Reserve(i + 1);
            wide.Length = i + 1;
            source.Resize(4 * (i + 1));
            return i;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Set(WideNode* n, int k, in Aabb b)
        {
            n->MinX[k] = b.min.x;
            n->MinY[k] = b.min.y;
            n->MinZ[k] = b.min.z;
            n->MaxX[k] = b.max.x;
            n->MaxY[k] = b.max.y;
            n->MaxZ[k] = b.max.z;
        }

        public static void Refresh(TreeNode* nodes, WideNode* wide, int* source, int count)
        {
            for (int i = 0; i < count; i++)
            {
                var wn = wide + i;
                int* src = source + 4 * i;
                for (int k = 0; k < 4; k++)
                    if (src[k] >= 0) Set(wn, k, nodes[src[k]].Bounds);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int RayMask(WideNode* n, V3 origin, V3 inv, V3 inflate, float max, float* enter)
        {
            var above = Aabb.RayAbove(origin, inv);
            var below = Aabb.RayBelow(origin, inv);
            return RayMask(n, above, below, inv, inflate, max, enter);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int RayMask(WideNode* n, V3 above, V3 below, V3 inv, V3 inflate, float max, float* enter)
        {
#if NET
            if (Sse2.IsSupported)
            {
                var ax = Vector128.Create(above.x);
                var ay = Vector128.Create(above.y);
                var az = Vector128.Create(above.z);
                var bx = Vector128.Create(below.x);
                var by = Vector128.Create(below.y);
                var bz = Vector128.Create(below.z);
                var ix = Vector128.Create(inv.x);
                var iy = Vector128.Create(inv.y);
                var iz = Vector128.Create(inv.z);
                var fx = Vector128.Create(inflate.x);
                var fy = Vector128.Create(inflate.y);
                var fz = Vector128.Create(inflate.z);
                var t1 = Sse.Multiply(Sse.Subtract(Sse.Subtract(Sse.LoadVector128(n->MinX), fx), ax), ix);
                var t2 = Sse.Multiply(Sse.Subtract(Sse.Add(Sse.LoadVector128(n->MaxX), fx), bx), ix);
                var lo = Sse.Min(t1, t2);
                var hi = Sse.Max(t1, t2);
                t1 = Sse.Multiply(Sse.Subtract(Sse.Subtract(Sse.LoadVector128(n->MinY), fy), ay), iy);
                t2 = Sse.Multiply(Sse.Subtract(Sse.Add(Sse.LoadVector128(n->MaxY), fy), by), iy);
                lo = Sse.Max(lo, Sse.Min(t1, t2));
                hi = Sse.Min(hi, Sse.Max(t1, t2));
                t1 = Sse.Multiply(Sse.Subtract(Sse.Subtract(Sse.LoadVector128(n->MinZ), fz), az), iz);
                t2 = Sse.Multiply(Sse.Subtract(Sse.Add(Sse.LoadVector128(n->MaxZ), fz), bz), iz);
                lo = Sse.Max(lo, Sse.Min(t1, t2));
                hi = Sse.Min(hi, Sse.Max(t1, t2));
                var ok = Sse.And(Sse.CompareGreaterThanOrEqual(hi, Sse.Max(lo, Vector128<float>.Zero)), Sse.CompareLessThanOrEqual(lo, Vector128.Create(max)));
                var valid = Sse2.CompareGreaterThan(Sse2.LoadVector128(n->Count), Vector128.Create(-1)).AsSingle();
                Sse.Store(enter, lo);
                return Sse.MoveMask(Sse.And(ok, valid));
            }
#endif
            int mask = 0;
            for (int k = 0; k < 4; k++)
            {
                if (n->Count[k] < 0) continue;
                var b = new Aabb(new V3(n->MinX[k], n->MinY[k], n->MinZ[k]) - inflate, new V3(n->MaxX[k], n->MaxY[k], n->MaxZ[k]) + inflate);
                if (b.RayHit(above, below, inv, max, out float t)) mask |= 1 << k;
                enter[k] = t;
            }
            return mask;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int OverlapMask(WideNode* n, in Aabb box)
        {
#if NET
            if (Sse2.IsSupported)
            {
                var ok = Sse.And(Sse.CompareLessThanOrEqual(Sse.LoadVector128(n->MinX), Vector128.Create(box.max.x)), Sse.CompareGreaterThanOrEqual(Sse.LoadVector128(n->MaxX), Vector128.Create(box.min.x)));
                ok = Sse.And(ok, Sse.And(Sse.CompareLessThanOrEqual(Sse.LoadVector128(n->MinY), Vector128.Create(box.max.y)), Sse.CompareGreaterThanOrEqual(Sse.LoadVector128(n->MaxY), Vector128.Create(box.min.y))));
                ok = Sse.And(ok, Sse.And(Sse.CompareLessThanOrEqual(Sse.LoadVector128(n->MinZ), Vector128.Create(box.max.z)), Sse.CompareGreaterThanOrEqual(Sse.LoadVector128(n->MaxZ), Vector128.Create(box.min.z))));
                var valid = Sse2.CompareGreaterThan(Sse2.LoadVector128(n->Count), Vector128.Create(-1)).AsSingle();
                return Sse.MoveMask(Sse.And(ok, valid));
            }
#endif
            int mask = 0;
            for (int k = 0; k < 4; k++)
            {
                if (n->Count[k] < 0) continue;
                var b = new Aabb(new V3(n->MinX[k], n->MinY[k], n->MinZ[k]), new V3(n->MaxX[k], n->MaxY[k], n->MaxZ[k]));
                if (b.Overlaps(box)) mask |= 1 << k;
            }
            return mask;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int GapMask(WideNode* n, in Aabb box, float limitSq, float* gapSq)
        {
#if NET
            if (Sse2.IsSupported)
            {
                var z = Vector128<float>.Zero;
                var gx = Sse.Max(Sse.Max(Sse.Subtract(Sse.LoadVector128(n->MinX), Vector128.Create(box.max.x)), Sse.Subtract(Vector128.Create(box.min.x), Sse.LoadVector128(n->MaxX))), z);
                var gy = Sse.Max(Sse.Max(Sse.Subtract(Sse.LoadVector128(n->MinY), Vector128.Create(box.max.y)), Sse.Subtract(Vector128.Create(box.min.y), Sse.LoadVector128(n->MaxY))), z);
                var gz = Sse.Max(Sse.Max(Sse.Subtract(Sse.LoadVector128(n->MinZ), Vector128.Create(box.max.z)), Sse.Subtract(Vector128.Create(box.min.z), Sse.LoadVector128(n->MaxZ))), z);
                var g = Sse.Add(Sse.Add(Sse.Multiply(gx, gx), Sse.Multiply(gy, gy)), Sse.Multiply(gz, gz));
                Sse.Store(gapSq, g);
                var valid = Sse2.CompareGreaterThan(Sse2.LoadVector128(n->Count), Vector128.Create(-1)).AsSingle();
                return Sse.MoveMask(Sse.And(Sse.CompareLessThanOrEqual(g, Vector128.Create(limitSq)), valid));
            }
#endif
            int mask = 0;
            for (int k = 0; k < 4; k++)
            {
                float gx = M.Max(M.Max(n->MinX[k] - box.max.x, box.min.x - n->MaxX[k]), 0f);
                float gy = M.Max(M.Max(n->MinY[k] - box.max.y, box.min.y - n->MaxY[k]), 0f);
                float gz = M.Max(M.Max(n->MinZ[k] - box.max.z, box.min.z - n->MaxZ[k]), 0f);
                float g = gx * gx + gy * gy + gz * gz;
                gapSq[k] = g;
                if (n->Count[k] >= 0 && g <= limitSq) mask |= 1 << k;
            }
            return mask;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int Code(WideNode* n, int k) => n->Count[k] > 0 ? ~(n->Child[k] << 3 | n->Count[k]) : n->Child[k];

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int PushNear(WideNode* n, int mask, float* key, int* order, int* st, float* sd, int sp)
        {
            int c = 0;
            for (int k = 0; k < 4; k++)
            {
                if ((mask & (1 << k)) == 0) continue;
                int j = c++;
                while (j > 0 && key[order[j - 1]] > key[k])
                {
                    order[j] = order[j - 1];
                    j--;
                }
                order[j] = k;
            }
            for (int j = c - 1; j >= 0; j--)
            {
                int k = order[j];
                st[sp] = Code(n, k);
                sd[sp++] = key[k];
            }
            return sp;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static int PushOrdered(WideNode* n, int mask, float* key, int* st, float* sd, int sp)
        {
            for (int k = 3; k >= 0; k--)
            {
                if ((mask & (1 << k)) == 0) continue;
                st[sp] = Code(n, k);
                sd[sp++] = key[k];
            }
            return sp;
        }
    }
}
