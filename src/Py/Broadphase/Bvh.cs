using System;

namespace Py
{
    public unsafe struct Bvh : IDisposable
    {
        public Buf<TreeNode> Nodes;
        public Buf<int> Items;
        Buf<Aabb> scratchBounds;
        Buf<V3> scratchCenters;
        Buf<int> stack;

        const int LeafSize = 4;
        const int Bins = 12;

        public static Bvh Create(int capacity)
        {
            var b = default(Bvh);
            b.Nodes = new Buf<TreeNode>(capacity * 2 + 1);
            b.Items = new Buf<int>(capacity + 1);
            b.scratchBounds = new Buf<Aabb>(capacity + 1);
            b.scratchCenters = new Buf<V3>(capacity + 1);
            b.stack = new Buf<int>(128);
            return b;
        }

        public readonly int NodeCount => Nodes.Length;

        public readonly Aabb RootBounds => Nodes.Length > 0 ? Nodes.Ptr[0].Bounds : Aabb.Empty;

        public void Build(Aabb* bounds, int* ids, int count)
        {
            Nodes.Clear();
            Items.Resize(count);
            scratchBounds.Resize(count);
            scratchCenters.Resize(count);
            for (int i = 0; i < count; i++)
            {
                Items.Ptr[i] = ids[i];
                scratchBounds.Ptr[i] = bounds[i];
                scratchCenters.Ptr[i] = bounds[i].Center;
            }
            if (count == 0) return;
            Nodes.Reserve(count * 2 + 1);
            Nodes.Add(default);
            stack.Clear();
            stack.Add(0);
            stack.Add(0);
            stack.Add(count);
            stack.Add(0);
            while (stack.Length > 0)
            {
                int depth = stack.Ptr[--stack.Length];
                int end = stack.Ptr[--stack.Length];
                int start = stack.Ptr[--stack.Length];
                int node = stack.Ptr[--stack.Length];
                var nb = Aabb.Empty;
                var cb = Aabb.Empty;
                for (int i = start; i < end; i++)
                {
                    nb = Aabb.Union(nb, scratchBounds.Ptr[i]);
                    cb.Include(scratchCenters.Ptr[i]);
                }
                int n = end - start;
                if (n <= LeafSize)
                {
                    Nodes.Ptr[node] = new TreeNode { Bounds = nb, Left = -1, Right = -1, First = start, Count = n };
                    continue;
                }
                int mid = depth >= 40 ? MedianSplit(start, end, cb) : Split(start, end, cb);
                int left = Nodes.Add(default);
                int right = Nodes.Add(default);
                Nodes.Ptr[node] = new TreeNode { Bounds = nb, Left = left, Right = right, First = start, Count = 0 };
                stack.Add(right);
                stack.Add(mid);
                stack.Add(end);
                stack.Add(depth + 1);
                stack.Add(left);
                stack.Add(start);
                stack.Add(mid);
                stack.Add(depth + 1);
            }
        }

        int Split(int start, int end, Aabb cb)
        {
            var ext = cb.Extents;
            int axis = ext.x >= ext.y && ext.x >= ext.z ? 0 : ext.y >= ext.z ? 1 : 2;
            float lo = cb.min[axis];
            float span = ext[axis];
            int mid = (start + end) >> 1;
            if (span <= 1e-12f) return mid;
            var binBounds = stackalloc Aabb[Bins];
            var binCount = stackalloc int[Bins];
            for (int b = 0; b < Bins; b++)
            {
                binBounds[b] = Aabb.Empty;
                binCount[b] = 0;
            }
            float scale = Bins / span;
            for (int i = start; i < end; i++)
            {
                int b = BinOf(scratchCenters.Ptr[i][axis], lo, scale);
                binCount[b]++;
                binBounds[b] = Aabb.Union(binBounds[b], scratchBounds.Ptr[i]);
            }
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
            if (bestSplit < 0) return mid;
            int l = start, r = end - 1;
            while (l <= r)
            {
                if (BinOf(scratchCenters.Ptr[l][axis], lo, scale) <= bestSplit) l++;
                else
                {
                    Swap(l, r);
                    r--;
                }
            }
            if (l == start || l == end) return mid;
            return l;
        }

        int MedianSplit(int start, int end, Aabb cb)
        {
            var ext = cb.Extents;
            int axis = ext.x >= ext.y && ext.x >= ext.z ? 0 : ext.y >= ext.z ? 1 : 2;
            int mid = (start + end) >> 1;
            int lo = start, hi = end - 1;
            while (lo < hi)
            {
                float pivot = scratchCenters.Ptr[(lo + hi) >> 1][axis];
                int i = lo, j = hi;
                while (i <= j)
                {
                    while (scratchCenters.Ptr[i][axis] < pivot) i++;
                    while (scratchCenters.Ptr[j][axis] > pivot) j--;
                    if (i <= j)
                    {
                        Swap(i, j);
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

        static int BinOf(float c, float lo, float scale)
        {
            int b = (int)((c - lo) * scale);
            return b < 0 ? 0 : b >= Bins ? Bins - 1 : b;
        }

        void Swap(int a, int b)
        {
            (Items.Ptr[a], Items.Ptr[b]) = (Items.Ptr[b], Items.Ptr[a]);
            (scratchBounds.Ptr[a], scratchBounds.Ptr[b]) = (scratchBounds.Ptr[b], scratchBounds.Ptr[a]);
            (scratchCenters.Ptr[a], scratchCenters.Ptr[b]) = (scratchCenters.Ptr[b], scratchCenters.Ptr[a]);
        }

        public readonly void Overlap<C>(in Aabb box, ref C collector) where C : struct, IBodyCollector
        {
            if (Nodes.Length == 0) return;
            int* st = stackalloc int[64];
            int sp = 0;
            st[sp++] = 0;
            while (sp > 0)
            {
                ref var n = ref Nodes.Ptr[st[--sp]];
                if (!n.Bounds.Overlaps(box)) continue;
                if (n.IsLeaf)
                {
                    for (int i = 0; i < n.Count; i++)
                        if (!collector.Add(Items.Ptr[n.First + i])) return;
                }
                else
                {
                    st[sp++] = n.Right;
                    st[sp++] = n.Left;
                }
            }
        }

        public readonly void Sweep<C>(V3 origin, V3 delta, V3 inflate, float maxFraction, ref C visitor) where C : struct, ISweepVisitor
        {
            if (Nodes.Length == 0) return;
            var inv = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
            int* st = stackalloc int[64];
            int sp = 0;
            st[sp++] = 0;
            float max = maxFraction;
            while (sp > 0)
            {
                ref var n = ref Nodes.Ptr[st[--sp]];
                var b = new Aabb(n.Bounds.min - inflate, n.Bounds.max + inflate);
                if (!b.RayHit(origin, inv, max, out _)) continue;
                if (n.IsLeaf)
                {
                    for (int i = 0; i < n.Count; i++)
                    {
                        if (!visitor.Visit(Items.Ptr[n.First + i], ref max)) return;
                    }
                }
                else
                {
                    st[sp++] = n.Right;
                    st[sp++] = n.Left;
                }
            }
        }

        public void Dispose()
        {
            Nodes.Dispose();
            Items.Dispose();
            scratchBounds.Dispose();
            scratchCenters.Dispose();
            stack.Dispose();
        }
    }

    public interface ISweepVisitor
    {
        bool Visit(int item, ref float maxFraction);
    }
}
