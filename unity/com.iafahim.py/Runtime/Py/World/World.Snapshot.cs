using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct World
    {
        const uint SnapshotMagic = 0x32535950u;

        internal struct SnapshotHeader
        {
            public long Tick;
            public ulong StaticStamp;
            public uint Magic;
            public int BodyCount;
            public int SpanCount;
            public int PushCount;
            public int JointCount;
            public int WarmCount;
            public int TouchCount;
            public int MaterialCount;
            public int FreeCount;
            public int ShapeCount;
            public V3 Gravity;
            public float FixedDelta;
            public float CollisionTolerance;
            public int SolverIterations;
            public int Substeps;
            public float ContactHertz;
            public float ContactDampingRatio;
            public float JointHertz;
            public float JointDampingRatio;
            public float MaxPushoutVelocity;
            public float RestitutionThreshold;
            public float TouchDistance;
            public float SleepVelocity;
            public float SleepTime;
            public ushort Persistent;
            public ushort ServoSeams;
            public int MaterialPairCount;
        }

        internal struct PersistentState
        {
            public float Distance;
            public float Angle;
            public int Frames;
            public int Enabled;
            public int Manifolds;
            public int Gaps;
        }

        public unsafe struct SnapshotLayout
        {
            public const int Segments = 22;
            internal SnapshotHeader Header;
            internal PersistentState Persist;
            public fixed long Ptr[Segments];
            public fixed long Bytes[Segments];
            public fixed long Offset[Segments];
            public long Total;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static long Pad(long bytes) => (bytes + 63) & ~63L;

        readonly SnapshotHeader Header()
        {
            var h = default(SnapshotHeader);
            h.Tick = Tick;
            h.StaticStamp = staticStamp;
            h.Magic = SnapshotMagic;
            h.BodyCount = Bodies.Length;
            h.SpanCount = Spans.Length;
            h.PushCount = Pushes.Length;
            h.JointCount = Joints.Length;
            h.WarmCount = WarmContacts.Length;
            h.TouchCount = Touching.Length;
            h.MaterialCount = Materials.Length;
            h.MaterialPairCount = materialPairs.Length;
            h.FreeCount = freeList.Length;
            h.ShapeCount = Shapes.Shapes.Length;
            h.Gravity = Gravity;
            h.FixedDelta = FixedDelta;
            h.CollisionTolerance = CollisionTolerance;
            h.SolverIterations = SolverIterations;
            h.Substeps = Substeps;
            h.ContactHertz = Solver.ContactHertz;
            h.ContactDampingRatio = Solver.ContactDampingRatio;
            h.JointHertz = Solver.JointHertz;
            h.JointDampingRatio = Solver.JointDampingRatio;
            h.MaxPushoutVelocity = Solver.MaxPushoutVelocity;
            h.RestitutionThreshold = Solver.RestitutionThreshold;
            h.TouchDistance = Solver.TouchDistance;
            h.SleepVelocity = Solver.SleepVelocity;
            h.SleepTime = Solver.SleepTime;
            return h;
        }

        readonly int SnapshotSeamCount()
        {
            if (servoSeams.Length == 0) return 0;
            for (int i = 0; i < Joints.Length; i++)
            {
                ref readonly var j = ref Joints.Ptr[i];
                if (j.Arc == WrappedArc || (j.Type == JointType.Hinge && j.EnableDrive != 0 && BoundedServo(j)))
                {
                    if (servoSeams.Length < Joints.Length) throw new InvalidOperationException("Add constraints with World.AddJoint before capturing servo state.");
                    return Joints.Length;
                }
            }
            return 0;
        }

        public readonly int SnapshotSize
        {
            get
            {
                long n = Bodies.Length;
                return (int)(Pad(sizeof(SnapshotHeader))
                    + (Persistent ? Pad(sizeof(PersistentState)) : 0)
                    + Pad(n * sizeof(Body))
                    + Pad(n * sizeof(Motion))
                    + 6 * Pad(n * sizeof(float))
                    + Pad(((n + 63) >> 6) * sizeof(ulong))
                    + Pad((long)Spans.Length * sizeof(ModeSpan))
                    + Pad((long)Pushes.Length * sizeof(Push))
                    + Pad((long)Joints.Length * sizeof(Joint))
                    + Pad((long)WarmContacts.Length * sizeof(WarmContact))
                    + Pad((long)Touching.Length * sizeof(TouchPair))
                    + Pad((long)Materials.Length * sizeof(Material))
                    + Pad((long)freeList.Length * sizeof(int))
                    + Pad((long)ContactCache.Length * sizeof(CachedManifold))
                    + Pad((long)GapCache.Length * sizeof(CachedGap))
                    + Pad((long)materialPairs.Length * sizeof(MaterialPair))
                    + Pad((long)SnapshotSeamCount() * sizeof(ServoSeam)));
            }
        }

        readonly bool Persistent => Solver.PersistentSet || ContactCache.Length > 0 || GapCache.Length > 0;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Segment(SnapshotLayout* l, ref int k, void* p, long bytes)
        {
            l->Ptr[k] = (long)p;
            l->Bytes[k] = bytes;
            l->Offset[k] = l->Total;
            l->Total += Pad(bytes);
            k++;
        }

        public readonly void Layout(SnapshotLayout* l) => Layout(l, Persistent, SnapshotSeamCount());

        readonly void Layout(SnapshotLayout* l, bool persistent, int seamCount)
        {
            l->Header = Header();
            l->Header.Persistent = (ushort)(persistent ? 1 : 0);
            l->Header.ServoSeams = (ushort)(seamCount > 0 ? 1 : 0);
            l->Persist.Distance = Solver.PersistentDistance;
            l->Persist.Angle = Solver.PersistentAngle;
            l->Persist.Frames = Solver.PersistentFrames;
            l->Persist.Enabled = Solver.PersistentContacts ? 1 : 0;
            l->Persist.Manifolds = ContactCache.Length;
            l->Persist.Gaps = GapCache.Length;
            l->Total = 0;
            int k = 0;
            long n = Bodies.Length;
            Segment(l, ref k, &l->Header, sizeof(SnapshotHeader));
            Segment(l, ref k, &l->Persist, persistent ? sizeof(PersistentState) : 0);
            Segment(l, ref k, Bodies.Ptr, n * sizeof(Body));
            Segment(l, ref k, Motions.Ptr, n * sizeof(Motion));
            Segment(l, ref k, ForceX.Ptr, n * sizeof(float));
            Segment(l, ref k, ForceY.Ptr, n * sizeof(float));
            Segment(l, ref k, ForceZ.Ptr, n * sizeof(float));
            Segment(l, ref k, TorqueX.Ptr, n * sizeof(float));
            Segment(l, ref k, TorqueY.Ptr, n * sizeof(float));
            Segment(l, ref k, TorqueZ.Ptr, n * sizeof(float));
            Segment(l, ref k, MassDirty.Ptr, ((n + 63) >> 6) * sizeof(ulong));
            Segment(l, ref k, Spans.Ptr, (long)Spans.Length * sizeof(ModeSpan));
            Segment(l, ref k, Pushes.Ptr, (long)Pushes.Length * sizeof(Push));
            Segment(l, ref k, Joints.Ptr, (long)Joints.Length * sizeof(Joint));
            Segment(l, ref k, WarmContacts.Ptr, (long)WarmContacts.Length * sizeof(WarmContact));
            Segment(l, ref k, Touching.Ptr, (long)Touching.Length * sizeof(TouchPair));
            Segment(l, ref k, Materials.Ptr, (long)Materials.Length * sizeof(Material));
            Segment(l, ref k, freeList.Ptr, (long)freeList.Length * sizeof(int));
            Segment(l, ref k, ContactCache.Ptr, (long)ContactCache.Length * sizeof(CachedManifold));
            Segment(l, ref k, GapCache.Ptr, (long)GapCache.Length * sizeof(CachedGap));
            Segment(l, ref k, materialPairs.Ptr, (long)materialPairs.Length * sizeof(MaterialPair));
            Segment(l, ref k, servoSeams.Ptr, (long)seamCount * sizeof(ServoSeam));
        }

        public static void CaptureRange(SnapshotLayout* l, byte* dst, long lo, long hi)
        {
            for (int s = 0; s < SnapshotLayout.Segments; s++)
            {
                long a = l->Offset[s], len = l->Bytes[s], e = a + Pad(len);
                if (e <= lo) continue;
                if (a >= hi) return;
                long from = a > lo ? a : lo, to = e < hi ? e : hi, data = a + len;
                if (from < data)
                {
                    long c = (to < data ? to : data) - from;
                    Buffer.MemoryCopy((byte*)l->Ptr[s] + (from - a), dst + from, c, c);
                }
                if (to > data)
                {
                    long z = from > data ? from : data;
                    for (byte* p = dst + z, q = dst + to; p < q; p++) *p = 0;
                }
            }
        }

        public static void HashRange(SnapshotLayout* l, long blockLo, long blockHi, ulong* acc)
        {
            for (int s = 0; s < SnapshotLayout.Segments; s++)
            {
                long fb = l->Offset[s] >> 6, len = l->Bytes[s], full = len >> 6, nb = Pad(len) >> 6;
                if (fb >= blockHi) return;
                long x = fb > blockLo ? fb : blockLo, y = fb + nb < blockHi ? fb + nb : blockHi;
                if (x >= y) continue;
                byte* p = (byte*)l->Ptr[s];
                long fy = y < fb + full ? y : fb + full;
                if (x < fy) PyHash.Blocks(acc, p + ((x - fb) << 6), fy - x, (ulong)x);
                if (y > fb + full) PyHash.Tail(acc, p + (full << 6), len - (full << 6), (ulong)(fb + full));
            }
        }

        [SkipLocalsInit]
        public readonly void Capture(byte* dst)
        {
            SnapshotLayout l;
            Layout(&l);
            CaptureRange(&l, dst, 0, l.Total);
        }

        [SkipLocalsInit]
        public readonly ulong Digest()
        {
            SnapshotLayout l;
            Layout(&l);
            ulong* acc = stackalloc ulong[PyHash.Lanes];
            PyHash.Start(acc);
            HashRange(&l, 0, l.Total >> 6, acc);
            return PyHash.Finish(acc, l.Total);
        }

        [SkipLocalsInit]
        public void Capture(byte* dst, int workers)
        {
            workers = workers < 1 ? 1 : workers > MaxWorkers ? MaxWorkers : workers;
            if (workers == 1)
            {
                Capture(dst);
                return;
            }
            SnapshotLayout l;
            Layout(&l);
            var s = EnsureShared(workers);
            s->Snapshot = &l;
            s->SnapshotDst = dst;
            s->Count = (int)(l.Total >> 6);
            StepPool.Begin(s, workers);
            try
            {
                StepTeam.Phase(s, StepPhase.Capture);
            }
            finally
            {
                StepPool.End(s);
                s->Snapshot = null;
            }
        }

        [SkipLocalsInit]
        public ulong Digest(int workers)
        {
            workers = workers < 1 ? 1 : workers > MaxWorkers ? MaxWorkers : workers;
            if (workers == 1) return Digest();
            SnapshotLayout l;
            Layout(&l);
            ulong* raw = stackalloc ulong[(workers + 1) * PyHash.Lanes];
            ulong* parts = (ulong*)(((long)raw + 63) & ~63L);
            var s = EnsureShared(workers);
            s->Snapshot = &l;
            s->DigestParts = parts;
            s->Count = (int)(l.Total >> 6);
            StepPool.Begin(s, workers);
            try
            {
                StepTeam.Phase(s, StepPhase.Digest);
            }
            finally
            {
                StepPool.End(s);
                s->Snapshot = null;
            }
            ulong* acc = stackalloc ulong[PyHash.Lanes];
            PyHash.Start(acc);
            for (int w = 0; w < workers; w++)
                for (int j = 0; j < PyHash.Lanes; j++) acc[j] += parts[w * PyHash.Lanes + j];
            return PyHash.Finish(acc, l.Total);
        }

        public static void RestoreRange(SnapshotLayout* l, byte* src, long lo, long hi)
        {
            for (int s = 0; s < SnapshotLayout.Segments; s++)
            {
                long a = l->Offset[s], data = a + l->Bytes[s];
                if (data <= lo) continue;
                if (a >= hi) return;
                long from = a > lo ? a : lo, to = data < hi ? data : hi;
                if (from < to) Buffer.MemoryCopy(src + from, (byte*)l->Ptr[s] + (from - a), to - from, to - from);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Size<T>(ref Buf<T> buf, int count) where T : unmanaged
        {
            if (count > buf.Capacity) buf.Reserve(count);
            buf.Length = count;
        }

        public void Restore(byte* src) => Restore(src, 1);

        [SkipLocalsInit]
        public void Restore(byte* src, int workers)
        {
            workers = workers < 1 ? 1 : workers > MaxWorkers ? MaxWorkers : workers;
            var h = (SnapshotHeader*)src;
            int old = Bodies.Length;
            int n = h->BodyCount;
            Tick = h->Tick;
            Gravity = h->Gravity;
            FixedDelta = h->FixedDelta;
            CollisionTolerance = h->CollisionTolerance;
            SolverIterations = h->SolverIterations;
            Substeps = h->Substeps;
            Solver.ContactHertz = h->ContactHertz;
            Solver.ContactDampingRatio = h->ContactDampingRatio;
            Solver.JointHertz = h->JointHertz;
            Solver.JointDampingRatio = h->JointDampingRatio;
            Solver.MaxPushoutVelocity = h->MaxPushoutVelocity;
            Solver.RestitutionThreshold = h->RestitutionThreshold;
            Solver.TouchDistance = h->TouchDistance;
            Solver.SleepVelocity = h->SleepVelocity;
            Solver.SleepTime = h->SleepTime;
            bool persistent = h->Persistent != 0;
            Size(ref Bodies, n);
            Size(ref Motions, n);
            Size(ref Bounds, n);
            if (ForceX.Length != Bodies.Capacity) SyncColumns();
            else
            {
                stamps.Ptr[LayersValid] = 0;
                stamps.Ptr[WatchCount] = 0;
                if (old > n) new Span<byte>((byte*)(stamps.Ptr + WatchStart) + n, old - n).Clear();
            }
            if (old > n)
            {
                int tail = old - n;
                new Span<float>(ForceX.Ptr + n, tail).Clear();
                new Span<float>(ForceY.Ptr + n, tail).Clear();
                new Span<float>(ForceZ.Ptr + n, tail).Clear();
                new Span<float>(TorqueX.Ptr + n, tail).Clear();
                new Span<float>(TorqueY.Ptr + n, tail).Clear();
                new Span<float>(TorqueZ.Ptr + n, tail).Clear();
                int words = (n + 63) >> 6, oldWords = (old + 63) >> 6;
                if (oldWords > words) new Span<ulong>(MassDirty.Ptr + words, oldWords - words).Clear();
            }
            Size(ref Spans, h->SpanCount);
            Size(ref Pushes, h->PushCount);
            Size(ref Joints, h->JointCount);
            Size(ref servoSeams, h->ServoSeams != 0 ? h->JointCount : 0);
            Size(ref WarmContacts, h->WarmCount);
            Size(ref Touching, h->TouchCount);
            Size(ref Materials, h->MaterialCount);
            Size(ref materialPairs, h->MaterialPairCount);
            Size(ref freeList, h->FreeCount);
            var persist = persistent ? *(PersistentState*)(src + Pad(sizeof(SnapshotHeader))) : default;
            Size(ref ContactCache, persist.Manifolds);
            Size(ref GapCache, persist.Gaps);
            staticStamp = h->StaticStamp;
            SnapshotLayout l;
            Layout(&l, persistent, servoSeams.Length);
            Events.Clear();
            Transitions.Clear();
            spansClean = 0;
            bool same;
            if (workers == 1)
            {
                RestoreRange(&l, src, 0, l.Total);
                RestoreStatic();
                same = Broadphase.RestBounds(Bodies.Ptr, Shapes.Shapes.Ptr, Bounds.Ptr, 0, n, DynamicIds.Ptr, DynamicIds.Length);
            }
            else
            {
                var s = EnsureShared(workers);
                s->Snapshot = &l;
                s->SnapshotSrc = src;
                s->Count = (int)(l.Total >> 6);
                StepPool.Begin(s, workers);
                try
                {
                    StepTeam.Phase(s, StepPhase.Restore);
                    RestoreStatic();
                    s->Bodies = Bodies.Ptr;
                    s->Shapes = Shapes.Shapes.Ptr;
                    s->Bounds = Bounds.Ptr;
                    s->Ids = DynamicIds.Ptr;
                    s->IdCount = DynamicIds.Length;
                    s->Count = n;
                    StepTeam.Phase(s, StepPhase.RestBounds);
                }
                finally
                {
                    StepPool.End(s);
                    s->Snapshot = null;
                    s->SnapshotSrc = null;
                }
                same = true;
                for (int k = 0; k < workers; k++) same &= !s->Scratch[k].Moved;
            }
            Solver.PersistentDistance = persist.Distance;
            Solver.PersistentAngle = persist.Angle;
            Solver.PersistentFrames = persist.Frames;
            Solver.PersistentContacts = persist.Enabled != 0;
            if (same && treeOpen == 0 && (DynamicIds.Length == 0 || DynamicIds.Ptr[DynamicIds.Length - 1] < n)) builtDynamicVersion = dynamicVersion;
            else dynamicVersion++;
            FinishBroadphase();
            dyn.Fresh = true;
            dyn.FreshTick = Tick;
            RecountBullets();
        }

        void RestoreStatic()
        {
            if (staticDirty == 0 && builtStaticStamp == staticStamp)
            {
                int* ids = StaticIds.Ptr;
                Aabb* bb = scratchAabb.Ptr;
                for (int i = 0, c = StaticIds.Length; i < c; i++) Bounds.Ptr[ids[i]] = bb[i];
            }
            else UpdateStaticBroadphase();
        }
    }
}
