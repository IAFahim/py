using System;
using System.Runtime.CompilerServices;
#if NET
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;
#endif

namespace Py
{
    public struct BuildBox
    {
        public V3 Min;
        public float Pad0;
        public V3 Max;
        public float Pad1;
    }

    public unsafe partial struct Bvh : IDisposable
    {
        public Buf<TreeNode> Nodes;
        public Buf<int> Items;
        public AlignedBuf<WideNode> Wide;
        public float BuiltCost;
        public float Cost;
        public int Builds;
        Buf<BuildBox> boxes;
        Buf<byte> bins;
        Buf<int> wideSource;
        public bool Indexed;
        bool layered;
        Buf<Filter> layers;
        int layerBuilds;
        AlignedBuf<WideNode> cells;
        AlignedBuf<WideNode> huge;
        Buf<Aabb> lean;
        Buf<byte> leanFull;
        Buf<int> hugePos;
        Buf<byte> cellHuge;
        int hugeCount;
        int gridU;
        int gridV;
        int cellsU;
        int cellsV;
        float gridMinU;
        float gridMinV;
        float cellU;
        float cellV;
        float invCellU;
        float invCellV;
        float marginU;
        float marginV;
        Buf<int> refitPieces;
        Buf<int> refitTop;
        int refitBuilds;
        int refitTarget;
        Buf<TreeNode> buildTop;
        Buf<BuildTask> buildCuts;
        Buf<BuildTask> buildWork;
        Buf<BuildTask> buildHalves;
        Buf<int> buildLengths;
        Buf<int> buildPlace;
        Buf<Aabb> buildChunks;
        Aabb* buildBounds;
        int* buildIds;
        int buildSlack;
        int buildCount;
        int buildCut;
        int buildStage;

        const int LeafSize = 4;
        const int Bins = 12;

        struct BuildTask
        {
            public Aabb Bounds;
            public Aabb Centers;
            public int Node;
            public int Start;
            public int End;
            public int Depth;
        }

        public static Bvh Create(int capacity)
        {
            var b = default(Bvh);
            b.Nodes = new Buf<TreeNode>(capacity * 2 + 1);
            b.Items = new Buf<int>(capacity + 1);
            b.boxes = new Buf<BuildBox>(capacity + 1);
            b.bins = new Buf<byte>(capacity + 1);
            b.Wide = new AlignedBuf<WideNode>(capacity / 2 + 1);
            b.wideSource = new Buf<int>(capacity * 2 + 4);
            return b;
        }

        public readonly int NodeCount => Nodes.Length;

        public readonly Aabb RootBounds => Nodes.Length > 0 ? Nodes.Ptr[0].Bounds : Aabb.Empty;

        public void Build(Aabb* bounds, int* ids, int count)
        {
            Prepare(count);
            var bx = boxes.Ptr;
            for (int i = 0; i < count; i++)
            {
                Items.Ptr[i] = ids[i];
                bx[i] = new BuildBox { Min = bounds[i].min, Max = bounds[i].max };
            }
            BuildPrepared(count);
        }

        public void BuildIndexed(Aabb* boundsById, int* ids, int count)
        {
            Load(boundsById, ids, count);
            BuildPrepared(count);
        }

        void Load(Aabb* boundsById, int* ids, int count)
        {
            Prepare(count);
            var bx = boxes.Ptr;
            for (int i = 0; i < count; i++)
            {
                int id = ids[i];
                Items.Ptr[i] = id;
                bx[i] = new BuildBox { Min = boundsById[id].min, Max = boundsById[id].max };
            }
        }

        void Prepare(int count)
        {
            Nodes.Clear();
            Wide.Clear();
            wideSource.Clear();
            Items.Resize(count);
            boxes.Resize(count);
            bins.Resize(count);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float CenterOf(BuildBox* b, int axis) => (((float*)&b->Min)[axis] + ((float*)&b->Max)[axis]) * 0.5f;

        [SkipLocalsInit]
        static void RangeBounds(BuildBox* bx, int start, int end, out Aabb bounds, out Aabb centers)
        {
#if NET
            if (Vector128.IsHardwareAccelerated)
            {
                var lo = Vector128.Create(float.MaxValue);
                var hi = Vector128.Create(-float.MaxValue);
                var clo = lo;
                var chi = hi;
                var half = Vector128.Create(0.5f);
                for (int i = start; i < end; i++)
                {
                    var mn = Vector128.Load((float*)(bx + i));
                    var mx = Vector128.Load((float*)(bx + i) + 4);
                    var c = (mn + mx) * half;
                    lo = Min(lo, mn);
                    hi = Max(hi, mx);
                    clo = Min(clo, c);
                    chi = Max(chi, c);
                }
                bounds = new Aabb(V(lo), V(hi));
                centers = new Aabb(V(clo), V(chi));
                return;
            }
#endif
            var nb = Aabb.Empty;
            var cb = Aabb.Empty;
            for (int i = start; i < end; i++)
            {
                var b = new Aabb(bx[i].Min, bx[i].Max);
                nb = Aabb.Union(nb, b);
                cb.Include(b.Center);
            }
            bounds = nb;
            centers = cb;
        }

#if NET
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static V3 V(Vector128<float> v) => *(V3*)&v;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector128<float> Min(Vector128<float> a, Vector128<float> b) => Sse.IsSupported ? Sse.Min(a, b) : Vector128.ConditionalSelect(Vector128.LessThan(a, b), a, b);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Vector128<float> Max(Vector128<float> a, Vector128<float> b) => Sse.IsSupported ? Sse.Max(a, b) : Vector128.ConditionalSelect(Vector128.GreaterThan(a, b), a, b);
#endif

        [SkipLocalsInit]
        void BuildPrepared(int count)
        {
            StartBuild();
            if (count == 0) return;
            Nodes.Reserve(count * 2 - 1);
            Nodes.Length = Grow(Items.Ptr, boxes.Ptr, bins.Ptr, Nodes.Ptr, RootTask(count));
            EndBuild(count);
        }

        void StartBuild()
        {
            ClearIndex();
            BuiltCost = 0f;
            Cost = 0f;
            Builds++;
        }

        const int BuildChunk = 4096;

        readonly BuildTask RootTask(int count)
        {
            var bounds = Aabb.Empty;
            var centers = Aabb.Empty;
            for (int s = 0; s < count; s += BuildChunk)
            {
                RangeBounds(boxes.Ptr, s, count - s < BuildChunk ? count : s + BuildChunk, out var b, out var c);
                bounds = Aabb.Union(bounds, b);
                centers = Aabb.Union(centers, c);
            }
            return new BuildTask { Bounds = bounds, Centers = centers, Node = 0, Start = 0, End = count, Depth = 0 };
        }

        void EndBuild(int count)
        {
            BuiltCost = Cost = InternalCost(Nodes.Ptr, Nodes.Length);
            if (Wide.Capacity == 0 && count < 16) Wide = AlignedBuf<WideNode>.Exact(count <= LeafSize ? 1 : 4);
            Py.Wide.Collapse(Nodes.Ptr, Nodes.Length, ref Wide, ref wideSource, 0);
            BuildIndex(count);
        }

        const int StackLimit = 128;

        [SkipLocalsInit]
        static int Grow(int* items, BuildBox* bx, byte* bin, TreeNode* nodes, in BuildTask root)
        {
            var stack = stackalloc BuildTask[StackLimit];
            int top = 0;
            int length = 1;
            stack[top++] = root;
            while (top > 0)
            {
                var t = stack[--top];
                int n = t.End - t.Start;
                if (n <= LeafSize)
                {
                    nodes[t.Node] = new TreeNode { Bounds = t.Bounds, Left = -1, Right = -1, First = t.Start, Count = n };
                    continue;
                }
                Divide(items, bx, bin, t, out int mid, out var lb, out var lc, out var rb, out var rc);
                int left = length;
                int right = length + 1;
                length += 2;
                nodes[t.Node] = new TreeNode { Bounds = t.Bounds, Left = left, Right = right, First = t.Start, Count = 0 };
                stack[top++] = new BuildTask { Bounds = rb, Centers = rc, Node = right, Start = mid, End = t.End, Depth = t.Depth + 1 };
                stack[top++] = new BuildTask { Bounds = lb, Centers = lc, Node = left, Start = t.Start, End = mid, Depth = t.Depth + 1 };
            }
            return length;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Divide(int* items, BuildBox* bx, byte* bin, in BuildTask t, out int mid, out Aabb lb, out Aabb lc, out Aabb rb, out Aabb rc)
        {
            if (t.Depth >= 40)
            {
                mid = MedianSplit(items, bx, bin, t.Start, t.End, t.Centers);
                RangeBounds(bx, t.Start, mid, out lb, out lc);
                RangeBounds(bx, mid, t.End, out rb, out rc);
            }
            else if (!Split(items, bx, bin, t.Start, t.End, t.Centers, out mid, out lb, out lc, out rb, out rc))
            {
                RangeBounds(bx, t.Start, mid, out lb, out lc);
                RangeBounds(bx, mid, t.End, out rb, out rc);
            }
        }

        public void Refit(Aabb* bounds)
        {
            Cost = Refit(Nodes.Ptr, Nodes.Length, Items.Ptr, bounds);
            Py.Wide.Refresh(Nodes.Ptr, Wide.Ptr, wideSource.Ptr, Wide.Length);
            RefreshIndex(bounds);
        }

        [SkipLocalsInit]
        public static float Refit(TreeNode* nodes, int count, int* items, Aabb* bounds)
        {
            float cost = 0f;
            for (int i = count - 1; i >= 0; i--)
            {
                RefitNode(nodes, i, items, bounds);
                if (nodes[i].Count == 0) cost += nodes[i].Bounds.SurfaceArea;
            }
            return cost;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void RefitNode(TreeNode* nodes, int i, int* items, Aabb* bounds)
        {
            ref var n = ref nodes[i];
            if (n.Count > 0)
            {
                int* it = items + n.First;
                var lo = bounds[it[0]].min;
                var hi = bounds[it[0]].max;
                for (int k = 1; k < n.Count; k++)
                {
                    ref var b = ref bounds[it[k]];
                    lo = M.Min(lo, b.min);
                    hi = M.Max(hi, b.max);
                }
                n.Bounds = new Aabb(lo, hi);
            }
            else
            {
                ref var l = ref nodes[n.Left];
                ref var r = ref nodes[n.Right];
                n.Bounds = new Aabb(M.Min(l.Bounds.min, r.Bounds.min), M.Max(l.Bounds.max, r.Bounds.max));
            }
        }

        static float InternalCost(TreeNode* nodes, int count)
        {
            float cost = 0f;
            for (int i = count - 1; i >= 0; i--)
                if (nodes[i].Count == 0) cost += nodes[i].Bounds.SurfaceArea;
            return cost;
        }

        [SkipLocalsInit]
        static bool Split(int* items, BuildBox* boxes, byte* bins, int start, int end, Aabb cb, out int mid, out Aabb lb, out Aabb lc, out Aabb rb, out Aabb rc)
        {
            lb = lc = rb = rc = default;
            var ext = cb.Extents;
            int axis = ext.x >= ext.y && ext.x >= ext.z ? 0 : ext.y >= ext.z ? 1 : 2;
            float lo = cb.min[axis];
            float span = ext[axis];
            mid = (start + end) >> 1;
            if (span <= 1e-12f) return false;
            float scale = Bins / span;
#if NET
            if (Vector128.IsHardwareAccelerated)
            {
                int split = SplitVector(boxes, bins, start, end, axis, lo, scale, out lb, out lc, out rb, out rc);
                if (split < 0) return false;
                int at = Partition(items, boxes, bins, start, end - 1, split);
                if (at == start || at == end) return false;
                mid = at;
                return true;
            }
#endif
            var binBounds = stackalloc Aabb[Bins];
            var binCenters = stackalloc Aabb[Bins];
            var binCount = stackalloc int[Bins];
            Bin(boxes, bins, start, end, axis, lo, scale, binBounds, binCenters, binCount);
            var rightArea = stackalloc float[Bins];
            var acc = Aabb.Empty;
            int accN = 0;
            for (int b = Bins - 1; b > 0; b--)
            {
                acc = Aabb.Union(acc, binBounds[b]);
                accN += binCount[b];
                rightArea[b] = accN > 0 ? acc.SurfaceArea * accN : 0f;
            }
            float best = float.MaxValue;
            int bestSplit = -1;
            acc = Aabb.Empty;
            accN = 0;
            for (int b = 0; b < Bins - 1; b++)
            {
                acc = Aabb.Union(acc, binBounds[b]);
                accN += binCount[b];
                if (accN == 0 || accN == end - start) continue;
                float cost = acc.SurfaceArea * accN + rightArea[b + 1];
                if (cost < best)
                {
                    best = cost;
                    bestSplit = b;
                }
            }
            if (bestSplit < 0) return false;
            int l = Partition(items, boxes, bins, start, end - 1, bestSplit);
            if (l == start || l == end) return false;
            mid = l;
            lb = lc = rb = rc = Aabb.Empty;
            for (int b = 0; b <= bestSplit; b++)
            {
                lb = Aabb.Union(lb, binBounds[b]);
                lc = Aabb.Union(lc, binCenters[b]);
            }
            for (int b = bestSplit + 1; b < Bins; b++)
            {
                rb = Aabb.Union(rb, binBounds[b]);
                rc = Aabb.Union(rc, binCenters[b]);
            }
            return true;
        }

#if NET
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float Area(Vector128<float> mn, Vector128<float> mx)
        {
            var d = mx - mn;
            float x = d.ToScalar(), y = d.GetElement(1), z = d.GetElement(2);
            return 2f * (x * y + y * z + z * x);
        }

        [SkipLocalsInit]
        static int SplitVector(BuildBox* bx, byte* bin, int start, int end, int axis, float lo, float scale, out Aabb lb, out Aabb lc, out Aabb rb, out Aabb rc)
        {
            var v = stackalloc Vector128<float>[Bins * 4];
            var cnt = stackalloc int[Bins];
            var rightArea = stackalloc float[Bins];
            var empty = Vector128.Create(float.MaxValue);
            var nempty = Vector128.Create(-float.MaxValue);
            for (int b = 0; b < Bins; b++)
            {
                v[4 * b] = empty;
                v[4 * b + 1] = nempty;
                v[4 * b + 2] = empty;
                v[4 * b + 3] = nempty;
                cnt[b] = 0;
            }
            var half = Vector128.Create(0.5f);
            for (int i = start; i < end; i++)
            {
                float* f = (float*)(bx + i);
                var mn = Vector128.Load(f);
                var mx = Vector128.Load(f + 4);
                var c = (mn + mx) * half;
                int b = BinOf((f[axis] + f[4 + axis]) * 0.5f, lo, scale);
                bin[i] = (byte)b;
                cnt[b]++;
                var q = v + 4 * b;
                q[0] = Min(q[0], mn);
                q[1] = Max(q[1], mx);
                q[2] = Min(q[2], c);
                q[3] = Max(q[3], c);
            }
            var amin = empty;
            var amax = nempty;
            int accN = 0;
            for (int b = Bins - 1; b > 0; b--)
            {
                amin = Min(amin, v[4 * b]);
                amax = Max(amax, v[4 * b + 1]);
                accN += cnt[b];
                rightArea[b] = accN > 0 ? Area(amin, amax) * accN : 0f;
            }
            float best = float.MaxValue;
            int bestSplit = -1;
            int n = end - start;
            amin = empty;
            amax = nempty;
            accN = 0;
            for (int b = 0; b < Bins - 1; b++)
            {
                amin = Min(amin, v[4 * b]);
                amax = Max(amax, v[4 * b + 1]);
                accN += cnt[b];
                if (accN == 0 || accN == n) continue;
                float cost = Area(amin, amax) * accN + rightArea[b + 1];
                if (cost < best)
                {
                    best = cost;
                    bestSplit = b;
                }
            }
            var l0 = empty;
            var l1 = nempty;
            var l2 = empty;
            var l3 = nempty;
            var r0 = empty;
            var r1 = nempty;
            var r2 = empty;
            var r3 = nempty;
            for (int b = 0; b <= bestSplit; b++)
            {
                l0 = Min(l0, v[4 * b]);
                l1 = Max(l1, v[4 * b + 1]);
                l2 = Min(l2, v[4 * b + 2]);
                l3 = Max(l3, v[4 * b + 3]);
            }
            for (int b = bestSplit + 1; b < Bins; b++)
            {
                r0 = Min(r0, v[4 * b]);
                r1 = Max(r1, v[4 * b + 1]);
                r2 = Min(r2, v[4 * b + 2]);
                r3 = Max(r3, v[4 * b + 3]);
            }
            lb = new Aabb(V(l0), V(l1));
            lc = new Aabb(V(l2), V(l3));
            rb = new Aabb(V(r0), V(r1));
            rc = new Aabb(V(r2), V(r3));
            return bestSplit;
        }
#endif

        [SkipLocalsInit]
        static int Partition(int* items, BuildBox* bx, byte* bin, int l, int r, int split)
        {
            while (l <= r)
            {
                int keep = bin[l] <= split ? 1 : 0;
                int j = r + ((l - r) & -keep);
                int ti = items[l];
                items[l] = items[j];
                items[j] = ti;
                var tb = bx[l];
                bx[l] = bx[j];
                bx[j] = tb;
                byte tn = bin[l];
                bin[l] = bin[j];
                bin[j] = tn;
                l += keep;
                r -= keep ^ 1;
            }
            return l;
        }

        [SkipLocalsInit]
        static void Bin(BuildBox* bx, byte* bin, int start, int end, int axis, float lo, float scale, Aabb* binBounds, Aabb* binCenters, int* binCount)
        {
            for (int b = 0; b < Bins; b++) binCount[b] = 0;
            for (int b = 0; b < Bins; b++)
            {
                binBounds[b] = Aabb.Empty;
                binCenters[b] = Aabb.Empty;
            }
            for (int i = start; i < end; i++)
            {
                var box = new Aabb(bx[i].Min, bx[i].Max);
                var c = box.Center;
                int b = BinOf(c[axis], lo, scale);
                bin[i] = (byte)b;
                binCount[b]++;
                binBounds[b] = Aabb.Union(binBounds[b], box);
                binCenters[b].Include(c);
            }
        }

        static int MedianSplit(int* items, BuildBox* sb, byte* bins, int start, int end, Aabb cb)
        {
            var ext = cb.Extents;
            int axis = ext.x >= ext.y && ext.x >= ext.z ? 0 : ext.y >= ext.z ? 1 : 2;
            int mid = (start + end) >> 1;
            int lo = start, hi = end - 1;
            while (lo < hi)
            {
                float pivot = CenterOf(sb + ((lo + hi) >> 1), axis);
                int i = lo, j = hi;
                while (i <= j)
                {
                    while (CenterOf(sb + i, axis) < pivot) i++;
                    while (CenterOf(sb + j, axis) > pivot) j--;
                    if (i <= j)
                    {
                        Swap(items, sb, bins, i, j);
                        i++;
                        j--;
                    }
                }
                if (mid <= j) hi = j;
                else if (mid >= i) lo = i;
                else break;
            }
            return mid;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int BinOf(float c, float lo, float scale)
        {
            int b = (int)((c - lo) * scale);
            return b < 0 ? 0 : b >= Bins ? Bins - 1 : b;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Swap(int* items, BuildBox* boxes, byte* bins, int a, int b)
        {
            (items[a], items[b]) = (items[b], items[a]);
            (boxes[a], boxes[b]) = (boxes[b], boxes[a]);
            (bins[a], bins[b]) = (bins[b], bins[a]);
        }

        [SkipLocalsInit]
        public readonly void Overlap<C>(in Aabb box, ref C collector) where C : struct, IBodyCollector
        {
            if (Wide.Length == 0) return;
            var wide = Wide.Ptr;
            var items = Items.Ptr;
            int* st = stackalloc int[Py.Wide.StackSize];
            int sp = 0;
            st[sp++] = 0;
            while (sp > 0)
            {
                int code = st[--sp];
                if (code < 0)
                {
                    int leaf = ~code;
                    int first = leaf >> 3, end = first + (leaf & 7);
                    for (int i = first; i < end; i++)
                        if (!collector.Add(items[i])) return;
                    continue;
                }
                var n = wide + code;
                int mask = Py.Wide.OverlapMask(n, box);
                for (int k = 3; k >= 0; k--)
                    if ((mask & (1 << k)) != 0) st[sp++] = Py.Wide.Code(n, k);
            }
        }

        [SkipLocalsInit]
        public readonly void Sweep<C>(in V3 origin, in V3 delta, in V3 inflate, float maxFraction, ref C visitor) where C : struct, ISweepVisitor
        {
            var inv = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
            float max = maxFraction;
            if (Wide.Length == 0) return;
            var above = Aabb.RayAbove(origin, inv);
            var below = Aabb.RayBelow(origin, inv);
            var wide = Wide.Ptr;
            var items = Items.Ptr;
            int* st = stackalloc int[Py.Wide.StackSize];
            float* sd = stackalloc float[Py.Wide.StackSize];
            float* enter = stackalloc float[4];
            int sp = 0;
            st[sp] = 0;
            sd[sp++] = float.NegativeInfinity;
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
                        if (!visitor.Visit(items[i], ref max)) return;
                    continue;
                }
                var n = wide + code;
                int mask = Py.Wide.RayMask(n, above, below, inv, inflate, max, enter);
                sp = Py.Wide.PushOrdered(n, mask, enter, st, sd, sp);
            }
        }

        public void Dispose()
        {
            Nodes.Dispose();
            Items.Dispose();
            boxes.Dispose();
            bins.Dispose();
            Wide.Dispose();
            wideSource.Dispose();
            refitPieces.Dispose();
            refitTop.Dispose();
            DisposeBuild();
            DisposeIndex();
            layers.Dispose();
        }
    }

    public interface ISweepVisitor
    {
        bool Visit(int item, ref float maxFraction);
    }
}
