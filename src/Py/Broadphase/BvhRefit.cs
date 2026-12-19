namespace Py
{
    public unsafe partial struct Bvh
    {
        internal const int MinParallelRefit = 4096;

        internal int PlanRefit(int target)
        {
            if (refitBuilds == Builds + 1 && refitTarget == target) return refitPieces.Length >> 1;
            refitBuilds = 0;
            CutRefit(target);
            refitBuilds = Builds + 1;
            refitTarget = target;
            return refitPieces.Length >> 1;
        }

        void CutRefit(int target)
        {
            refitPieces.Clear();
            refitTop.Clear();
            int n = Nodes.Length;
            var nodes = Nodes.Ptr;
            if (n < MinParallelRefit || nodes[0].Count > 0) return;
            for (int i = 0; i < n; i++)
                if (nodes[i].Count == 0 && nodes[i].Right != nodes[i].Left + 1) return;
            refitPieces.Add(0);
            refitPieces.Add(DescendantEnd(nodes, 0));
            while ((refitPieces.Length >> 1) < target)
            {
                int best = -1, span = 0;
                for (int k = 0; k < refitPieces.Length; k += 2)
                {
                    int root = refitPieces.Ptr[k];
                    if (nodes[root].Count > 0) continue;
                    int size = refitPieces.Ptr[k + 1] - nodes[root].Left;
                    if (size > span)
                    {
                        span = size;
                        best = k;
                    }
                }
                if (best < 0) break;
                int top = refitPieces.Ptr[best];
                refitTop.Add(top);
                int l = nodes[top].Left, r = l + 1;
                refitPieces.Ptr[best] = l;
                refitPieces.Ptr[best + 1] = nodes[l].Count > 0 ? l + 1 : DescendantEnd(nodes, l);
                refitPieces.Add(r);
                refitPieces.Add(nodes[r].Count > 0 ? r + 1 : DescendantEnd(nodes, r));
            }
            long covered = refitTop.Length;
            for (int k = 0; k < refitPieces.Length; k += 2)
            {
                int root = refitPieces.Ptr[k];
                covered += 1 + (nodes[root].Count > 0 ? 0 : refitPieces.Ptr[k + 1] - nodes[root].Left);
            }
            if (covered != n)
            {
                refitPieces.Clear();
                refitTop.Clear();
            }
        }

        static int DescendantEnd(TreeNode* nodes, int r)
        {
            while (true)
            {
                int l = nodes[r].Left;
                if (nodes[l + 1].Count == 0) r = l + 1;
                else if (nodes[l].Count == 0) r = l;
                else return l + 2;
            }
        }

        internal readonly bool IsPlanned(int pieces) => refitBuilds == Builds + 1 && pieces == refitPieces.Length >> 1;

        internal readonly void RefitPiece(Aabb* bounds, int piece)
        {
            var nodes = Nodes.Ptr;
            int* items = Items.Ptr;
            int root = refitPieces.Ptr[2 * piece];
            if (nodes[root].Count == 0)
                for (int i = refitPieces.Ptr[2 * piece + 1] - 1; i >= nodes[root].Left; i--) RefitNode(nodes, i, items, bounds);
            RefitNode(nodes, root, items, bounds);
        }

        internal void FinishRefit(Aabb* bounds)
        {
            var nodes = Nodes.Ptr;
            int* items = Items.Ptr;
            for (int k = refitTop.Length - 1; k >= 0; k--) RefitNode(nodes, refitTop.Ptr[k], items, bounds);
            Cost = InternalCost(nodes, Nodes.Length);
            Py.Wide.Refresh(nodes, Wide.Ptr, wideSource.Ptr, Wide.Length);
            RefreshIndex(bounds);
        }

        internal void RefreshIndex(Aabb* bounds)
        {
            if (!Indexed || Items.Length < MinIndexed) return;
            for (int i = 0; i < Items.Length; i++)
            {
                ref var b = ref bounds[Items.Ptr[i]];
                boxes.Ptr[i] = new BuildBox { Min = b.min, Max = b.max };
            }
            BuildIndex(Items.Length);
        }
    }
}
