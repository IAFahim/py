using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct Bvh
    {
        internal const int MinParallelBuild = 8192;
        const int StageLoad = 1;
        const int StageSplit = 2;
        const int StageGrow = 3;

        internal int PlanBuild(Aabb* boundsById, int* ids, int count, int target)
        {
            buildStage = 0;
            if (count < MinParallelBuild || target < 2) return 0;
            Prepare(count);
            StartBuild();
            buildBounds = boundsById;
            buildIds = ids;
            buildCount = count;
            buildCut = count / target;
            buildStage = StageLoad;
            int chunks = (count + BuildChunk - 1) / BuildChunk;
            buildChunks.Resize(2 * chunks);
            return chunks;
        }

        internal readonly bool BuildOpen => buildStage != 0;

        internal readonly void BuildPiece(int piece)
        {
            if (buildStage == StageGrow) GrowPiece(piece);
            else if (buildStage == StageSplit) SplitPiece(piece);
            else LoadPiece(piece);
        }

        readonly void LoadPiece(int piece)
        {
            int s = piece * BuildChunk;
            int e = buildCount - s < BuildChunk ? buildCount : s + BuildChunk;
            var bx = boxes.Ptr;
            int* items = Items.Ptr;
            int* ids = buildIds;
            var bounds = buildBounds;
            for (int i = s; i < e; i++)
            {
                int id = ids[i];
                items[i] = id;
                bx[i] = new BuildBox { Min = bounds[id].min, Max = bounds[id].max };
            }
            RangeBounds(bx, s, e, out buildChunks.Ptr[2 * piece], out buildChunks.Ptr[2 * piece + 1]);
        }

        readonly void SplitPiece(int piece)
        {
            var t = buildWork.Ptr[piece];
            Divide(Items.Ptr, boxes.Ptr, bins.Ptr, t, out int mid, out var lb, out var lc, out var rb, out var rc);
            buildHalves.Ptr[2 * piece] = new BuildTask { Bounds = lb, Centers = lc, Start = t.Start, End = mid, Depth = t.Depth + 1 };
            buildHalves.Ptr[2 * piece + 1] = new BuildTask { Bounds = rb, Centers = rc, Start = mid, End = t.End, Depth = t.Depth + 1 };
        }

        readonly void GrowPiece(int piece)
        {
            var t = buildCuts.Ptr[piece];
            int origin = 2 * t.Start + buildSlack;
            t.Node = 0;
            buildLengths.Ptr[piece] = Grow(Items.Ptr, boxes.Ptr, bins.Ptr, Nodes.Ptr + origin, t);
        }

        internal int ContinueBuild()
        {
            if (buildStage == StageLoad)
            {
                var bounds = Aabb.Empty;
                var centers = Aabb.Empty;
                for (int k = 0; k < buildChunks.Length; k += 2)
                {
                    bounds = Aabb.Union(bounds, buildChunks.Ptr[k]);
                    centers = Aabb.Union(centers, buildChunks.Ptr[k + 1]);
                }
                buildTop.Clear();
                buildTop.Add(default);
                buildCuts.Clear();
                buildHalves.Clear();
                buildHalves.Add(new BuildTask { Bounds = bounds, Centers = centers, Node = 0, Start = 0, End = buildCount, Depth = 0 });
                return Sort(1);
            }
            if (buildStage == StageSplit)
            {
                int n = buildWork.Length;
                for (int k = 0; k < n; k++)
                {
                    ref var t = ref buildWork.Ptr[k];
                    int left = buildTop.Add(default);
                    int right = buildTop.Add(default);
                    buildTop.Ptr[t.Node] = new TreeNode { Bounds = t.Bounds, Left = left, Right = right, First = t.Start, Count = 0 };
                    buildHalves.Ptr[2 * k].Node = left;
                    buildHalves.Ptr[2 * k + 1].Node = right;
                }
                return Sort(2 * n);
            }
            return 0;
        }

        int Sort(int halves)
        {
            buildWork.Clear();
            for (int k = 0; k < halves; k++)
            {
                var t = buildHalves.Ptr[k];
                int n = t.End - t.Start;
                if (n <= LeafSize) buildTop.Ptr[t.Node] = new TreeNode { Bounds = t.Bounds, Left = -1, Right = -1, First = t.Start, Count = n };
                else if (n <= buildCut)
                {
                    buildTop.Ptr[t.Node] = new TreeNode { Left = -1, Right = -1, First = buildCuts.Length, Count = -1 };
                    buildCuts.Add(t);
                }
                else buildWork.Add(t);
            }
            if (buildWork.Length > 0)
            {
                buildHalves.Resize(2 * buildWork.Length);
                buildStage = StageSplit;
                return buildWork.Length;
            }
            var cuts = buildCuts.Ptr;
            int deepest = 0;
            for (int k = 0; k < buildCuts.Length; k++)
            {
                var t = cuts[k];
                if (t.Depth > deepest) deepest = t.Depth;
                int j = k;
                while (j > 0 && Larger(t, cuts[j - 1]))
                {
                    cuts[j] = cuts[j - 1];
                    j--;
                }
                cuts[j] = t;
            }
            for (int k = 0; k < buildCuts.Length; k++) buildTop.Ptr[cuts[k].Node].First = k;
            buildSlack = 2 * deepest + 2;
            Nodes.Reserve(2 * buildCount + buildSlack + 1);
            buildLengths.Resize(buildCuts.Length);
            buildStage = StageGrow;
            return buildCuts.Length;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Larger(in BuildTask a, in BuildTask b)
        {
            int na = a.End - a.Start, nb = b.End - b.Start;
            return na > nb || (na == nb && a.Start < b.Start);
        }

        [SkipLocalsInit]
        internal void FinishBuild()
        {
            int tops = buildTop.Length;
            int cuts = buildCuts.Length;
            buildPlace.Resize(tops + 2 * cuts);
            int* place = buildPlace.Ptr;
            int* starts = place + tops;
            int* order = starts + cuts;
            int* lengths = buildLengths.Ptr;
            var top = buildTop.Ptr;
            var stack = stackalloc int[StackLimit];
            int depth = 0;
            int length = 1;
            int seen = 0;
            place[0] = 0;
            stack[depth++] = 0;
            while (depth > 0)
            {
                int x = stack[--depth];
                ref var node = ref top[x];
                if (node.Count > 0) continue;
                if (node.Count < 0)
                {
                    order[seen++] = node.First;
                    starts[node.First] = length;
                    length += lengths[node.First] - 1;
                    continue;
                }
                int left = node.Left, right = node.Right;
                place[left] = length;
                place[right] = length + 1;
                node.Left = length;
                node.Right = length + 1;
                length += 2;
                stack[depth++] = right;
                stack[depth++] = left;
            }
            var nodes = Nodes.Ptr;
            for (int j = 0; j < seen; j++)
            {
                int k = order[j];
                ref var cut = ref buildCuts.Ptr[k];
                int origin = 2 * cut.Start + buildSlack;
                int shift = starts[k] - 1;
                var root = nodes[origin];
                root.Left += shift;
                root.Right += shift;
                top[cut.Node] = root;
                Move(nodes, origin + 1, origin + lengths[k], shift - origin, shift);
            }
            for (int x = 0; x < tops; x++) nodes[place[x]] = top[x];
            Nodes.Length = length;
            buildStage = 0;
            EndBuild(buildCount);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Move(TreeNode* nodes, int from, int end, int delta, int shift)
        {
            for (int i = from; i < end; i++)
            {
                var n = nodes[i];
                if (n.Count == 0)
                {
                    n.Left += shift;
                    n.Right += shift;
                }
                nodes[i + delta] = n;
            }
        }

        void DisposeBuild()
        {
            buildTop.Dispose();
            buildCuts.Dispose();
            buildWork.Dispose();
            buildHalves.Dispose();
            buildLengths.Dispose();
            buildPlace.Dispose();
            buildChunks.Dispose();
        }
    }
}
