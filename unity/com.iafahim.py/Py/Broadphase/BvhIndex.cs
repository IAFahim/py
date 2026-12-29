using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct Bvh
    {
        const int MaxHuge = 8;
        const int MinIndexed = 16;
        const int MaxCellsPerSide = 512;
        const float HugeShare = 0.25f;
        const float SweepPad = 1f / 65536f;

        internal readonly int HugeItems => hugeCount;
        internal readonly int GridCells => cells.Length;

        void ClearIndex()
        {
            hugeCount = 0;
            cells.Clear();
            huge.Clear();
            cellHuge.Clear();
            hugePos.Clear();
        }

        [SkipLocalsInit]
        void BuildIndex(int count)
        {
            ClearIndex();
            if (!Indexed || count < MinIndexed || Wide.Length == 0) return;
            var bx = boxes.Ptr;
            var root = Nodes.Ptr[0].Bounds;
            var ext = root.Extents;
            int u = ext.x >= ext.y && ext.x >= ext.z ? 0 : ext.y >= ext.z ? 1 : 2;
            int a1 = u == 0 ? 1 : 0, a2 = u == 2 ? 1 : 2;
            int v = ext[a1] >= ext[a2] ? a1 : a2;
            float limU = ext[u] * HugeShare, limV = ext[v] * HugeShare;
            int* pick = stackalloc int[MaxHuge];
            float* size = stackalloc float[MaxHuge];
            int picked = 0;
            for (int i = 0; i < count; i++)
            {
                float eu = ((float*)&bx[i].Max)[u] - ((float*)&bx[i].Min)[u];
                float ev = ((float*)&bx[i].Max)[v] - ((float*)&bx[i].Min)[v];
                if (!(eu >= limU && limU > 0f) && !(ev >= limV && limV > 0f)) continue;
                float s = eu + ev;
                if (picked == MaxHuge)
                {
                    if (!(s > size[MaxHuge - 1])) continue;
                    picked--;
                }
                int j = picked++;
                while (j > 0 && s > size[j - 1])
                {
                    pick[j] = pick[j - 1];
                    size[j] = size[j - 1];
                    j--;
                }
                pick[j] = i;
                size[j] = s;
            }
            if (picked == count) return;
            for (int i = 1; i < picked; i++)
            {
                int p = pick[i], j = i;
                while (j > 0 && pick[j - 1] > p)
                {
                    pick[j] = pick[j - 1];
                    j--;
                }
                pick[j] = p;
            }
            hugeCount = picked;
            if (picked > 0)
            {
                huge.Resize((picked + 3) >> 2);
                hugePos.Resize(picked);
                for (int h = 0; h < picked; h++) hugePos.Ptr[h] = pick[h];
                for (int h = 0; h < huge.Length * 4; h++)
                {
                    var n = huge.Ptr + (h >> 2);
                    int k = h & 3;
                    if (h < picked)
                    {
                        var b = bx + pick[h];
                        SetSlot(n, k, new Aabb(b->Min, b->Max), pick[h], 1);
                    }
                    else SetSlot(n, k, default, 0, -1);
                }
            }
            LeanBounds(pick, picked);
            var lb = Aabb.Empty;
            for (int k = 0; k < 4; k++)
                if (leanFull.Ptr[k] != 0) lb = Aabb.Union(lb, lean.Ptr[k]);
            if (!lb.IsValid) return;
            BuildGrid(lb, u, v);
        }

        [SkipLocalsInit]
        void LeanBounds(int* pick, int picked)
        {
            int nw = Wide.Length;
            lean.Resize(nw * 4);
            leanFull.Resize(nw * 4);
            var bx = boxes.Ptr;
            for (int w = nw - 1; w >= 0; w--)
            {
                var n = Wide.Ptr + w;
                for (int k = 0; k < 4; k++)
                {
                    var acc = Aabb.Empty;
                    byte full = 0;
                    int c = n->Count[k];
                    if (c > 0)
                    {
                        int first = n->Child[k];
                        for (int p = first; p < first + c; p++)
                        {
                            bool skip = false;
                            for (int h = 0; h < picked; h++) skip |= pick[h] == p;
                            if (skip) continue;
                            acc = Aabb.Union(acc, new Aabb(bx[p].Min, bx[p].Max));
                            full = 1;
                        }
                    }
                    else if (c == 0)
                    {
                        int child = n->Child[k] * 4;
                        for (int j = 0; j < 4; j++)
                        {
                            if (leanFull.Ptr[child + j] == 0) continue;
                            acc = Aabb.Union(acc, lean.Ptr[child + j]);
                            full = 1;
                        }
                    }
                    lean.Ptr[w * 4 + k] = acc;
                    leanFull.Ptr[w * 4 + k] = full;
                }
            }
        }

        [SkipLocalsInit]
        void BuildGrid(in Aabb lb, int u, int v)
        {
            int leaves = 0;
            for (int i = 0; i < Wide.Length * 4; i++)
                if (leanFull.Ptr[i] != 0 && Wide.Ptr[i >> 2].Count[i & 3] > 0) leaves++;
            float eu = lb.max[u] - lb.min[u], ev = lb.max[v] - lb.min[v];
            float side = MathF.Sqrt(M.Max(eu, 1e-6f) * M.Max(ev, 1e-6f) / leaves);
            if (!(side > 0f) || !float.IsFinite(side)) return;
            int nu = (int)M.Min(M.Max(MathF.Ceiling(eu / side), 1f), MaxCellsPerSide);
            int nv = (int)M.Min(M.Max(MathF.Ceiling(ev / side), 1f), MaxCellsPerSide);
            gridU = u;
            gridV = v;
            cellsU = nu;
            cellsV = nv;
            gridMinU = lb.min[u];
            gridMinV = lb.min[v];
            cellU = M.Max(eu / nu, 1e-6f);
            cellV = M.Max(ev / nv, 1e-6f);
            invCellU = 1f / cellU;
            invCellV = 1f / cellV;
            marginU = cellU * 0.5f;
            marginV = cellV * 0.5f;
            cells.Resize(nu * nv);
            cellHuge.Resize(nu * nv);
            int* code = stackalloc int[8];
            Aabb* box = stackalloc Aabb[8];
            byte* stuck = stackalloc byte[8];
            int* kids = stackalloc int[4];
            for (int cv = 0; cv < nv; cv++)
            {
                float v0 = CellStart(cv, gridMinV, cellV), v1 = CellEnd(cv, nv, gridMinV, cellV, marginV);
                for (int cu = 0; cu < nu; cu++)
                {
                    float u0 = CellStart(cu, gridMinU, cellU), u1 = CellEnd(cu, nu, gridMinU, cellU, marginU);
                    int n = 0;
                    var root = Wide.Ptr;
                    for (int k = 0; k < 4; k++)
                    {
                        if (leanFull.Ptr[k] == 0 || !Touches(lean.Ptr[k], u, v, u0, u1, v0, v1)) continue;
                        code[n] = Py.Wide.Code(root, k);
                        box[n] = lean.Ptr[k];
                        stuck[n] = 0;
                        n++;
                    }
                    while (true)
                    {
                        int best = -1;
                        float area = -1f;
                        for (int e = 0; e < n; e++)
                        {
                            if (code[e] < 0 || stuck[e] != 0) continue;
                            float a = box[e].SurfaceArea;
                            if (a > area)
                            {
                                area = a;
                                best = e;
                            }
                        }
                        if (best < 0) break;
                        int w = code[best];
                        var wn = Wide.Ptr + w;
                        int m = 0;
                        for (int k = 0; k < 4; k++)
                            if (leanFull.Ptr[w * 4 + k] != 0 && Touches(lean.Ptr[w * 4 + k], u, v, u0, u1, v0, v1)) kids[m++] = k;
                        if (n - 1 + m > 4)
                        {
                            stuck[best] = 1;
                            continue;
                        }
                        int shift = m - 1;
                        if (shift > 0)
                            for (int e = n - 1; e > best; e--)
                            {
                                code[e + shift] = code[e];
                                box[e + shift] = box[e];
                                stuck[e + shift] = stuck[e];
                            }
                        else if (shift < 0)
                            for (int e = best + 1; e < n; e++)
                            {
                                code[e + shift] = code[e];
                                box[e + shift] = box[e];
                                stuck[e + shift] = stuck[e];
                            }
                        for (int j = 0; j < m; j++)
                        {
                            code[best + j] = Py.Wide.Code(wn, kids[j]);
                            box[best + j] = lean.Ptr[w * 4 + kids[j]];
                            stuck[best + j] = 0;
                        }
                        n += shift;
                    }
                    var cell = cells.Ptr + cv * nu + cu;
                    int hm = 0;
                    for (int h = 0; h < hugeCount; h++)
                    {
                        var hb = huge.Ptr + (h >> 2);
                        int hk = h & 3;
                        var hbox = new Aabb(new V3(hb->MinX[hk], hb->MinY[hk], hb->MinZ[hk]), new V3(hb->MaxX[hk], hb->MaxY[hk], hb->MaxZ[hk]));
                        if (Touches(hbox, u, v, u0, u1, v0, v1)) hm |= 1 << h;
                    }
                    cellHuge.Ptr[cv * nu + cu] = (byte)hm;
                    for (int k = 0; k < 4; k++)
                    {
                        if (k >= n) SetSlot(cell, k, default, 0, -1);
                        else if (code[k] < 0)
                        {
                            int leaf = ~code[k];
                            SetSlot(cell, k, box[k], leaf >> 3, leaf & 7);
                        }
                        else SetSlot(cell, k, box[k], code[k], 0);
                    }
                }
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Touches(in Aabb b, int u, int v, float u0, float u1, float v0, float v1) => b.min[u] <= u1 && b.max[u] >= u0 && b.min[v] <= v1 && b.max[v] >= v0;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float CellStart(int c, float origin, float cell) => c == 0 ? float.NegativeInfinity : origin + c * cell;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float CellEnd(int c, int n, float origin, float cell, float margin) => c == n - 1 ? float.PositiveInfinity : origin + (c + 1) * cell + margin;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int CellOf(float lo, float hi, float origin, float inv, float cell, float margin, int n)
        {
            float f = MathF.Floor((lo - origin) * inv);
            int c = f < 0f ? 0 : f >= n - 1 ? n - 1 : (int)f;
            if (!(lo >= CellStart(c, origin, cell)) || !(hi <= CellEnd(c, n, origin, cell, margin))) return -1;
            return c;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        readonly int Cell(float lu, float hu, float lv, float hv)
        {
            int cu = CellOf(lu, hu, gridMinU, invCellU, cellU, marginU, cellsU);
            if (cu < 0) return -1;
            int cv = CellOf(lv, hv, gridMinV, invCellV, cellV, marginV, cellsV);
            if (cv < 0) return -1;
            return cv * cellsU + cu;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void SetSlot(WideNode* n, int k, in Aabb b, int child, int count)
        {
            n->MinX[k] = b.min.x;
            n->MinY[k] = b.min.y;
            n->MinZ[k] = b.min.z;
            n->MaxX[k] = b.max.x;
            n->MaxY[k] = b.max.y;
            n->MaxZ[k] = b.max.z;
            n->Child[k] = child;
            n->Count[k] = count;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        readonly int SweepCell(in V3 origin, in V3 delta, in V3 inflate, float max)
        {
            if (cells.Length == 0) return -1;
            float ou = origin[gridU], du = delta[gridU] * max, fu = inflate[gridU];
            float ov = origin[gridV], dv = delta[gridV] * max, fv = inflate[gridV];
            float lu = M.Min(ou, ou + du) - fu, hu = M.Max(ou, ou + du) + fu;
            float lv = M.Min(ov, ov + dv) - fv, hv = M.Max(ov, ov + dv) + fv;
            float pu = (MathF.Abs(ou) + MathF.Abs(du) + MathF.Abs(fu) + 1f) * SweepPad;
            float pv = (MathF.Abs(ov) + MathF.Abs(dv) + MathF.Abs(fv) + 1f) * SweepPad;
            lu -= pu;
            hu += pu;
            lv -= pv;
            hv += pv;
            if (!(lu >= -float.MaxValue && hu <= float.MaxValue && lv >= -float.MaxValue && hv <= float.MaxValue)) return -1;
            return Cell(lu, hu, lv, hv);
        }

        [SkipLocalsInit]
        public readonly void SweepPruned<C>(in V3 origin, in V3 delta, in V3 inflate, float maxFraction, ref C visitor) where C : struct, ISweepVisitor
        {
            if (hugeCount == 0 && cells.Length == 0)
            {
                Sweep(origin, delta, inflate, maxFraction, ref visitor);
                return;
            }
            var inv = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
            var above = Aabb.RayAbove(origin, inv);
            var below = Aabb.RayBelow(origin, inv);
            float max = maxFraction;
            var wide = Wide.Ptr;
            var items = Items.Ptr;
            int* st = stackalloc int[Py.Wide.StackSize];
            float* sd = stackalloc float[Py.Wide.StackSize];
            float* enter = stackalloc float[4];
            int hn = hugeCount;
            var pos = hugePos.Ptr;
            int hugeMask;
            int sp;
            int ci = SweepCell(origin, delta, inflate, max);
            if (ci >= 0)
            {
                hugeMask = cellHuge.Ptr[ci];
                var cell = cells.Ptr + ci;
                int mask = Py.Wide.RayMask(cell, above, below, inv, inflate, max, enter);
                sp = Py.Wide.PushOrdered(cell, mask, enter, st, sd, 0);
            }
            else
            {
                hugeMask = 0;
                for (int j = 0; j < huge.Length; j++)
                    hugeMask |= Py.Wide.RayMask(huge.Ptr + j, above, below, inv, inflate, max, enter) << (j * 4);
                st[0] = 0;
                sd[0] = float.NegativeInfinity;
                sp = 1;
            }
            int h = 0;
            int next = hn > 0 ? pos[0] : int.MaxValue;
            while (sp > 0)
            {
                --sp;
                if (sd[sp] > max) continue;
                int code = st[sp];
                if (code < 0)
                {
                    int leaf = ~code;
                    int first = leaf >> 3, end = first + (leaf & 7);
                    for (int i = first; i < end; i++)
                    {
                        if (i >= next)
                        {
                            bool self = false;
                            while (h < hn && pos[h] <= i)
                            {
                                self |= pos[h] == i;
                                if ((hugeMask & (1 << h)) != 0 && !visitor.Visit(items[pos[h]], ref max)) return;
                                h++;
                            }
                            next = h < hn ? pos[h] : int.MaxValue;
                            if (self) continue;
                        }
                        if (!visitor.Visit(items[i], ref max)) return;
                    }
                    continue;
                }
                var n = wide + code;
                int m = Py.Wide.RayMask(n, above, below, inv, inflate, max, enter);
                sp = Py.Wide.PushOrdered(n, m, enter, st, sd, sp);
            }
            for (; h < hn; h++)
                if ((hugeMask & (1 << h)) != 0 && !visitor.Visit(items[pos[h]], ref max)) return;
        }

        [SkipLocalsInit]
        public readonly void OverlapPruned<C>(in Aabb box, ref C collector) where C : struct, IBodyCollector
        {
            if (hugeCount == 0 && cells.Length == 0)
            {
                Overlap(box, ref collector);
                return;
            }
            var wide = Wide.Ptr;
            var items = Items.Ptr;
            int* st = stackalloc int[Py.Wide.StackSize];
            int hn = hugeCount;
            var pos = hugePos.Ptr;
            int hugeMask;
            int sp = 0;
            int ci = -1;
            if (cells.Length != 0 && box.min[gridU] >= -float.MaxValue && box.max[gridU] <= float.MaxValue && box.min[gridV] >= -float.MaxValue && box.max[gridV] <= float.MaxValue)
                ci = Cell(box.min[gridU], box.max[gridU], box.min[gridV], box.max[gridV]);
            if (ci >= 0)
            {
                hugeMask = cellHuge.Ptr[ci];
                var cell = cells.Ptr + ci;
                int mask = Py.Wide.OverlapMask(cell, box);
                for (int k = 3; k >= 0; k--)
                    if ((mask & (1 << k)) != 0) st[sp++] = Py.Wide.Code(cell, k);
            }
            else
            {
                hugeMask = 0;
                for (int j = 0; j < huge.Length; j++)
                    hugeMask |= Py.Wide.OverlapMask(huge.Ptr + j, box) << (j * 4);
                st[sp++] = 0;
            }
            int h = 0;
            int next = hn > 0 ? pos[0] : int.MaxValue;
            while (sp > 0)
            {
                int code = st[--sp];
                if (code < 0)
                {
                    int leaf = ~code;
                    int first = leaf >> 3, end = first + (leaf & 7);
                    for (int i = first; i < end; i++)
                    {
                        if (i >= next)
                        {
                            bool self = false;
                            while (h < hn && pos[h] <= i)
                            {
                                self |= pos[h] == i;
                                if ((hugeMask & (1 << h)) != 0 && !collector.Add(items[pos[h]])) return;
                                h++;
                            }
                            next = h < hn ? pos[h] : int.MaxValue;
                            if (self) continue;
                        }
                        if (!collector.Add(items[i])) return;
                    }
                    continue;
                }
                var n = wide + code;
                int mask = Py.Wide.OverlapMask(n, box);
                for (int k = 3; k >= 0; k--)
                    if ((mask & (1 << k)) != 0) st[sp++] = Py.Wide.Code(n, k);
            }
            for (; h < hn; h++)
                if ((hugeMask & (1 << h)) != 0 && !collector.Add(items[pos[h]])) return;
        }

        void DisposeIndex()
        {
            cells.Dispose();
            huge.Dispose();
            hugePos.Dispose();
            cellHuge.Dispose();
            lean.Dispose();
            leanFull.Dispose();
            hugeCount = 0;
        }
    }
}
