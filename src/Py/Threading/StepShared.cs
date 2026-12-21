using System;
using System.Runtime.InteropServices;
using System.Threading;

namespace Py
{
    [StructLayout(LayoutKind.Sequential, Size = 256)]
    public struct WorkerScratch : IDisposable
    {
        public Buf<ulong> Keys;
        public Buf<ulong> KeyScratch;
        public Buf<int> Candidates;
        public Buf<Manifold> Manifolds;
        public Buf<PairInfo> Infos;
        public Buf<CachedManifold> Cache;
        public Buf<CachedGap> Gaps;
        public Buf<V3> Scratch;
        public Buf<WarmContact> Kept;
        public Buf<PairTask> Stack;
        public V3 Grow;
        public int Points;
        public int Count;
        public int ManifoldCount;
        public int InfoCount;
        public int CacheCount;
        public int GapCount;
        public int Sleeping;
        public bool Wake;
        public bool Bouncy;
        public bool Reports;
        public bool Moved;

        public void Dispose()
        {
            Keys.Dispose();
            KeyScratch.Dispose();
            Candidates.Dispose();
            Manifolds.Dispose();
            Infos.Dispose();
            Cache.Dispose();
            Gaps.Dispose();
            Scratch.Dispose();
            Kept.Dispose();
            Stack.Dispose();
        }
    }

    public static class StepPhase
    {
        public const int Done = 0;
        public const int Bounds = 1;
        public const int Pairs = 2;
        public const int Narrow = 3;
        public const int Prepare = 4;
        public const int Gravity = 5;
        public const int Integrate = 6;
        public const int WarmStart = 7;
        public const int Solve = 8;
        public const int Relax = 9;
        public const int WriteBack = 10;
        public const int Capture = 11;
        public const int Digest = 12;
        public const int StoreWarm = 13;
        public const int KeepWarm = 14;
        public const int MergeWarm = 15;
        public const int Sweep = 16;
        public const int MergeKeys = 17;
        public const int GatherCount = 18;
        public const int GatherFill = 19;
        public const int NarrowCopy = 20;
        public const int SleepTicks = 22;
        public const int SleepUnion = 23;
        public const int SleepMin = 24;
        public const int SleepBlock = 25;
        public const int SleepApply = 26;
        public const int Restore = 27;
        public const int RestBounds = 28;
        public const int TreeGather = 29;
        public const int TreePairs = 30;
        public const int RefitTree = 31;
        public const int RebuildTree = 32;
        public const int DampMovedBounds = 33;
        public const int Bullets = 34;
        public const int JointWarmStart = 35;
        public const int JointSolve = 36;
        public const int JointRelax = 37;
    }

    [StructLayout(LayoutKind.Explicit, Size = 128)]
    internal struct Line
    {
        [FieldOffset(64)] public int Value;
    }

    public unsafe struct StepShared
    {
        public StepTeam Team;
        internal fixed long Host[4];
        public int Phase;
        public int Workers;
        public WorkerScratch* Scratch;
        public int Count;
        public Body* Bodies;
        public Shape* Shapes;
        public Aabb* Bounds;
        public Motion* Motions;
        public PairJob Pairs;
        public TreePairJob Tree;
        public byte* Roles;
        internal Line TaskNext;
        public SweepJob Sweep;
        public GatherJob Gather;
        public SleepJob Sleep;
        public ulong* KeysOut;
        public Manifold* ManifoldsOut;
        public PairInfo* InfosOut;
        public CachedManifold* CacheOut;
        public CachedGap* GapsOut;
        public NarrowJob Narrow;
        public PrepareJob Prepare;
        public WarmJob Warm;
        public SolverBody* SolverBodies;
        public BodyState* States;
        public V3 Gravity;
        public float H;
        public bool Inertia;
        public ContactBlock* Blocks;
        public ContactImpulses* Impulses;
        public int* ColorStart;
        public int* ColorLanes;
        public int ColorCount;
        public int Tail;
        public int ColorAt;
        public int* ColorSplit;
        public int SplitWidth;
        public int Track;
        public SoftParams Soft;
        public bool Simd;
        public bool Wide;
        public World.SnapshotLayout* Snapshot;
        public byte* SnapshotDst;
        public byte* SnapshotSrc;
        public ulong* DigestParts;
        public int* Ids;
        public int IdCount;
        public World* Owner;
        public BulletJob Bullet;
        internal JointJob Joint;
        internal int* JointSplit;

        public static void Run(StepShared* s, int phase, int id)
        {
            int w = s->Workers;
            int lo = (int)((long)s->Count * id / w), hi = (int)((long)s->Count * (id + 1) / w);
            ref var ws = ref s->Scratch[id];
            switch (phase)
            {
                case StepPhase.SleepTicks:
                    StepKernels.SleepTicks(s->Sleep, lo, hi);
                    break;
                case StepPhase.SleepUnion:
                    StepKernels.SleepUnion(s->Sleep, lo, hi);
                    break;
                case StepPhase.SleepMin:
                    StepKernels.SleepMin(s->Sleep, lo, hi);
                    break;
                case StepPhase.SleepBlock:
                    StepKernels.SleepBlock(s->Sleep, lo, hi);
                    break;
                case StepPhase.SleepApply:
                    StepKernels.SleepApply(s->Sleep, lo, hi);
                    break;
                case StepPhase.DampMovedBounds:
                    ws.Moved = StepKernels.DampMovedBounds(s->Bodies, s->Motions, s->Shapes, s->Bounds, s->H, lo, hi);
                    break;
                case StepPhase.Bounds:
                    Broadphase.DynamicBounds(s->Bodies, s->Shapes, s->Bounds, lo, hi);
                    break;
                case StepPhase.RefitTree:
                    for (int k = Interlocked.Increment(ref s->TaskNext.Value) - 1; k < s->Count; k = Interlocked.Increment(ref s->TaskNext.Value) - 1)
                        s->Owner->RefitPiece(k);
                    break;
                case StepPhase.Bullets:
                    for (int k = Interlocked.Increment(ref s->TaskNext.Value) - 1; k < s->Count; k = Interlocked.Increment(ref s->TaskNext.Value) - 1)
                        Py.Bullets.SweepChunk(s->Bullet, k);
                    break;
                case StepPhase.RebuildTree:
                    for (int k = Interlocked.Increment(ref s->TaskNext.Value) - 1; k < s->Count; k = Interlocked.Increment(ref s->TaskNext.Value) - 1)
                        s->Owner->RebuildPiece(k);
                    break;
                case StepPhase.Sweep:
                    ws.Grow = s->Sweep.Grow;
                    ws.Sleeping = StepKernels.Sweep(s->Sweep, lo, hi, ref ws.Grow);
                    break;
                case StepPhase.Pairs:
                    ws.Keys.Clear();
                    ws.Wake = StepKernels.Pairs(s->Pairs, lo, hi, ref ws.Keys, ref ws.Candidates);
                    StepKernels.SortKeys(ref ws.Keys, ref ws.KeyScratch);
                    break;
                case StepPhase.TreeGather:
                    Py.TreePairs.Gather(s->Tree, lo, hi);
                    break;
                case StepPhase.TreePairs:
                    ws.Keys.Clear();
                    ws.Wake = Py.TreePairs.Run(s->Tree, ref ws.Keys, ref ws.Stack);
                    ws.Wake |= StepKernels.WakeKinematic(s->Pairs, s->Roles, lo, hi, ref ws.Candidates);
                    StepKernels.SortKeys(ref ws.Keys, ref ws.KeyScratch);
                    break;
                case StepPhase.MergeKeys:
                    {
                        ulong klo = (ulong)lo << 32, khi = id == w - 1 ? ulong.MaxValue : (ulong)hi << 32;
                        long at = 0;
                        for (int k = 0; k < w; k++) at += StepKernels.LowerBound(s->Scratch[k].Keys.Ptr, s->Scratch[k].Keys.Length, klo);
                        StepKernels.MergeKeys(s->Scratch, w, klo, khi, id == w - 1, s->KeysOut + at);
                    }
                    break;
                case StepPhase.GatherCount:
                    ws.Count = StepKernels.GatherCount(s->Gather, lo, hi);
                    break;
                case StepPhase.GatherFill:
                    {
                        int at = 1;
                        for (int k = 0; k < id; k++) at += s->Scratch[k].Count;
                        StepKernels.GatherFill(s->Gather, lo, hi, at);
                    }
                    break;
                case StepPhase.NarrowCopy:
                    if (id > 0)
                    {
                        int mAt = 0, iAt = 0, cAt = 0, gAt = 0;
                        for (int k = 0; k < id; k++)
                        {
                            mAt += s->Scratch[k].ManifoldCount;
                            iAt += s->Scratch[k].InfoCount;
                            cAt += s->Scratch[k].CacheCount;
                            gAt += s->Scratch[k].GapCount;
                        }
                        StepKernels.CopyNarrow(ws.Manifolds.Ptr, ws.Manifolds.Length, ws.Infos.Ptr, ws.Infos.Length, s->ManifoldsOut + mAt, s->InfosOut + iAt, mAt);
                        if (s->Narrow.Persist)
                        {
                            Buffer.MemoryCopy(ws.Cache.Ptr, s->CacheOut + cAt, (long)ws.CacheCount * sizeof(CachedManifold), (long)ws.CacheCount * sizeof(CachedManifold));
                            Buffer.MemoryCopy(ws.Gaps.Ptr, s->GapsOut + gAt, (long)ws.GapCount * sizeof(CachedGap), (long)ws.GapCount * sizeof(CachedGap));
                        }
                    }
                    break;
                case StepPhase.Narrow:
                    ws.Manifolds.Clear();
                    ws.Infos.Clear();
                    if (s->Narrow.Persist)
                    {
                        ws.Cache.Clear();
                        ws.Gaps.Clear();
                        StepKernels.NarrowCached(s->Narrow, lo, hi, ref ws.Manifolds, ref ws.Infos, ref ws.Scratch, ref ws.Cache, ref ws.Gaps);
                        ws.CacheCount = ws.Cache.Length;
                        ws.GapCount = ws.Gaps.Length;
                    }
                    else StepKernels.Narrow(s->Narrow, lo, hi, ref ws.Manifolds, ref ws.Infos, ref ws.Scratch);
                    ws.ManifoldCount = ws.Manifolds.Length;
                    ws.InfoCount = ws.Infos.Length;
                    break;
                case StepPhase.Prepare:
                    ws.Points = StepKernels.Prepare(s->Prepare, lo, hi, out ws.Bouncy, out ws.Reports);
                    break;
                case StepPhase.StoreWarm:
                    {
                        int at = 0;
                        for (int k = 0; k < id; k++) at += s->Scratch[k].Points;
                        StepKernels.StoreWarm(s->Warm, lo, hi, s->Warm.Next + at);
                    }
                    break;
                case StepPhase.KeepWarm:
                    ws.Kept.Clear();
                    StepKernels.KeepSleepingWarm(s->Warm, lo, hi, ref ws.Kept);
                    break;
                case StepPhase.MergeWarm:
                    StepKernels.MergeWarm(s->Warm, lo, hi, id == 0, id == w - 1);
                    break;
                case StepPhase.Gravity:
                    StepKernels.Gravity(s->SolverBodies, s->States, s->Gravity, s->H, 1 + lo, 1 + hi);
                    break;
                case StepPhase.Integrate:
                    StepKernels.Integrate(s->SolverBodies, s->States, s->H, 1 + lo, 1 + hi, s->Inertia);
                    break;
                case StepPhase.WriteBack:
                    StepKernels.WriteBack(s->Bodies, s->Motions, s->SolverBodies, s->States, 1 + lo, 1 + hi);
                    break;
                case StepPhase.Capture:
                    World.CaptureRange(s->Snapshot, s->SnapshotDst, (long)lo << 6, (long)hi << 6);
                    break;
                case StepPhase.Restore:
                    World.RestoreRange(s->Snapshot, s->SnapshotSrc, (long)lo << 6, (long)hi << 6);
                    break;
                case StepPhase.RestBounds:
                    ws.Moved = !Broadphase.RestBounds(s->Bodies, s->Shapes, s->Bounds, lo, hi, s->Ids, s->IdCount);
                    break;
                case StepPhase.Digest:
                    {
                        ulong* acc = s->DigestParts + id * PyHash.Lanes;
                        for (int j = 0; j < PyHash.Lanes; j++) acc[j] = 0;
                        World.HashRange(s->Snapshot, lo, hi, acc);
                    }
                    break;
                case StepPhase.JointWarmStart:
                    World.WarmStartJointRange(s->Joint, s->JointSplit[id], s->JointSplit[id + 1]);
                    break;
                case StepPhase.JointSolve:
                case StepPhase.JointRelax:
                    World.SolveJointRange(s->Joint, s->JointSplit[id], s->JointSplit[id + 1], phase == StepPhase.JointSolve);
                    break;
                case StepPhase.WarmStart:
                case StepPhase.Solve:
                case StepPhase.Relax:
                    if (w == 1) Colors(s, phase);
                    else Color(s, phase, s->ColorAt, id, w, phase == StepPhase.Solve);
                    break;
            }
        }

        public static void Colors(StepShared* s, int phase)
        {
            var blocks = s->Blocks;
            var impulses = s->Impulses;
            var st = s->States;
            var start = s->ColorStart;
            var lanes = s->ColorLanes;
            bool bias = phase == StepPhase.Solve;
            int tail = s->Workers > 1 ? s->Tail : 0;
            for (int c = 0; c < tail; c++)
            {
                s->ColorAt = c;
                StepTeam.Phase(s, phase);
            }
            for (int c = tail; c < s->ColorCount; c++) Color(s, phase, c, 0, 1, bias);
            if (phase == StepPhase.WarmStart) ContactSolver.WarmStartLanes(blocks + start[World.MaxColors], impulses + start[World.MaxColors], 0, lanes[World.MaxColors], st, 0);
            else ContactSolver.SolveLanes(blocks + start[World.MaxColors], impulses + start[World.MaxColors], 0, lanes[World.MaxColors], st, s->Soft, bias, s->Track);
        }

        static void Color(StepShared* s, int phase, int c, int id, int w, bool bias)
        {
            var blocks = s->Blocks;
            var impulses = s->Impulses;
            var st = s->States;
            var start = s->ColorStart;
#if NET
            if (s->Simd)
            {
                int bl, bh;
                if (w == 1)
                {
                    bl = start[c];
                    bh = start[c + 1];
                }
                else if (w == s->SplitWidth)
                {
                    bl = s->ColorSplit[c * (w + 1) + id];
                    bh = s->ColorSplit[c * (w + 1) + id + 1];
                }
                else
                {
                    int b0 = start[c], nb = start[c + 1] - b0;
                    bl = b0 + (int)((long)nb * id / w);
                    bh = b0 + (int)((long)nb * (id + 1) / w);
                }
                if (s->Wide)
                {
                    if (phase == StepPhase.WarmStart) ContactSolver.WarmStartWide(blocks, impulses, bl, bh, st, 0);
                    else ContactSolver.SolveWide(blocks, impulses, bl, bh, st, s->Soft, bias, s->Track);
                }
                else if (phase == StepPhase.WarmStart) ContactSolver.WarmStartNarrow(blocks, impulses, bl, bh, st, 0);
                else ContactSolver.SolveNarrow(blocks, impulses, bl, bh, st, s->Soft, bias, s->Track);
                return;
            }
#endif
            int nl = s->ColorLanes[c];
            int ll = (int)((long)nl * id / w), lh = (int)((long)nl * (id + 1) / w);
            if (phase == StepPhase.WarmStart) ContactSolver.WarmStartLanes(blocks + start[c], impulses + start[c], ll, lh, st, 0);
            else ContactSolver.SolveLanes(blocks + start[c], impulses + start[c], ll, lh, st, s->Soft, bias, s->Track);
        }
    }
}
