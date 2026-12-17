using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct World
    {
        const uint SnapshotMagic = 0x31535950u;

        struct SnapshotHeader
        {
            public long Tick;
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
            public SolverSettings Solver;
        }

        interface ISnapshotSink
        {
            void Write(void* p, long bytes);
        }

        struct CopySink : ISnapshotSink
        {
            public byte* Dst;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void Write(void* p, long bytes)
            {
                Buffer.MemoryCopy(p, Dst, bytes, bytes);
                Dst += bytes;
            }
        }

        struct HashSink : ISnapshotSink
        {
            public ulong Hash;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public void Write(void* p, long bytes) => Hash = Fnv1a(Hash, (byte*)p, bytes);
        }

        public const ulong FnvOffset = 14695981039346656037UL;
        public const ulong FnvPrime = 1099511628211UL;

        [SkipLocalsInit]
        public static ulong Fnv1a(ulong h, byte* p, long bytes)
        {
            long i = 0;
            for (; i + 8 <= bytes; i += 8)
            {
                ulong v = *(ulong*)(p + i);
                h = (h ^ (v & 0xFF)) * FnvPrime;
                h = (h ^ ((v >> 8) & 0xFF)) * FnvPrime;
                h = (h ^ ((v >> 16) & 0xFF)) * FnvPrime;
                h = (h ^ ((v >> 24) & 0xFF)) * FnvPrime;
                h = (h ^ ((v >> 32) & 0xFF)) * FnvPrime;
                h = (h ^ ((v >> 40) & 0xFF)) * FnvPrime;
                h = (h ^ ((v >> 48) & 0xFF)) * FnvPrime;
                h = (h ^ (v >> 56)) * FnvPrime;
            }
            for (; i < bytes; i++) h = (h ^ p[i]) * FnvPrime;
            return h;
        }

        readonly SnapshotHeader Header()
        {
            var h = default(SnapshotHeader);
            h.Tick = Tick;
            h.Magic = SnapshotMagic;
            h.BodyCount = Bodies.Length;
            h.SpanCount = Spans.Length;
            h.PushCount = Pushes.Length;
            h.JointCount = Joints.Length;
            h.WarmCount = WarmContacts.Length;
            h.TouchCount = Touching.Length;
            h.MaterialCount = Materials.Length;
            h.FreeCount = freeList.Length;
            h.ShapeCount = Shapes.Shapes.Length;
            h.Gravity = Gravity;
            h.FixedDelta = FixedDelta;
            h.CollisionTolerance = CollisionTolerance;
            h.SolverIterations = SolverIterations;
            h.Substeps = Substeps;
            h.Solver = Solver;
            return h;
        }

        public readonly int SnapshotSize
        {
            get
            {
                long n = Bodies.Length;
                long size = sizeof(SnapshotHeader)
                    + n * (sizeof(Body) + sizeof(Motion) + 6 * sizeof(float))
                    + (long)((n + 63) >> 6) * sizeof(ulong)
                    + (long)Spans.Length * sizeof(ModeSpan)
                    + (long)Pushes.Length * sizeof(Push)
                    + (long)Joints.Length * sizeof(Joint)
                    + (long)WarmContacts.Length * sizeof(WarmContact)
                    + (long)Touching.Length * sizeof(TouchPair)
                    + (long)Materials.Length * sizeof(Material)
                    + (long)freeList.Length * sizeof(int);
                return (int)size;
            }
        }

        readonly void Walk<S>(ref S sink) where S : struct, ISnapshotSink
        {
            var h = Header();
            sink.Write(&h, sizeof(SnapshotHeader));
            long n = Bodies.Length;
            sink.Write(Bodies.Ptr, n * sizeof(Body));
            sink.Write(Motions.Ptr, n * sizeof(Motion));
            sink.Write(ForceX.Ptr, n * sizeof(float));
            sink.Write(ForceY.Ptr, n * sizeof(float));
            sink.Write(ForceZ.Ptr, n * sizeof(float));
            sink.Write(TorqueX.Ptr, n * sizeof(float));
            sink.Write(TorqueY.Ptr, n * sizeof(float));
            sink.Write(TorqueZ.Ptr, n * sizeof(float));
            sink.Write(MassDirty.Ptr, ((n + 63) >> 6) * sizeof(ulong));
            sink.Write(Spans.Ptr, (long)Spans.Length * sizeof(ModeSpan));
            sink.Write(Pushes.Ptr, (long)Pushes.Length * sizeof(Push));
            sink.Write(Joints.Ptr, (long)Joints.Length * sizeof(Joint));
            sink.Write(WarmContacts.Ptr, (long)WarmContacts.Length * sizeof(WarmContact));
            sink.Write(Touching.Ptr, (long)Touching.Length * sizeof(TouchPair));
            sink.Write(Materials.Ptr, (long)Materials.Length * sizeof(Material));
            sink.Write(freeList.Ptr, (long)freeList.Length * sizeof(int));
        }

        public readonly void Capture(byte* dst)
        {
            var s = new CopySink { Dst = dst };
            Walk(ref s);
        }

        public readonly ulong Digest()
        {
            var s = new HashSink { Hash = FnvOffset };
            Walk(ref s);
            return s.Hash;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Load<T>(ref Buf<T> buf, ref byte* src, int count) where T : unmanaged
        {
            if (count > buf.Capacity) buf.Reserve(count);
            buf.Length = count;
            long bytes = (long)count * sizeof(T);
            Buffer.MemoryCopy(src, buf.Ptr, bytes, bytes);
            src += bytes;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void LoadColumn(float* col, ref byte* src, int count, int clearTo)
        {
            long bytes = (long)count * sizeof(float);
            Buffer.MemoryCopy(src, col, bytes, bytes);
            src += bytes;
            if (clearTo > count) new Span<float>(col + count, clearTo - count).Clear();
        }

        public void Restore(byte* src)
        {
            var h = *(SnapshotHeader*)src;
            src += sizeof(SnapshotHeader);
            int old = Bodies.Length;
            int n = h.BodyCount;
            Tick = h.Tick;
            Gravity = h.Gravity;
            FixedDelta = h.FixedDelta;
            CollisionTolerance = h.CollisionTolerance;
            SolverIterations = h.SolverIterations;
            Substeps = h.Substeps;
            Solver = h.Solver;
            Load(ref Bodies, ref src, n);
            Load(ref Motions, ref src, n);
            if (Bounds.Capacity < n) Bounds.Reserve(n);
            Bounds.Length = n;
            if (ForceX.Length != Bodies.Capacity) SyncColumns();
            LoadColumn(ForceX.Ptr, ref src, n, old);
            LoadColumn(ForceY.Ptr, ref src, n, old);
            LoadColumn(ForceZ.Ptr, ref src, n, old);
            LoadColumn(TorqueX.Ptr, ref src, n, old);
            LoadColumn(TorqueY.Ptr, ref src, n, old);
            LoadColumn(TorqueZ.Ptr, ref src, n, old);
            int words = (n + 63) >> 6, oldWords = (old + 63) >> 6;
            Buffer.MemoryCopy(src, MassDirty.Ptr, (long)words * sizeof(ulong), (long)words * sizeof(ulong));
            src += (long)words * sizeof(ulong);
            if (oldWords > words) new Span<ulong>(MassDirty.Ptr + words, oldWords - words).Clear();
            Load(ref Spans, ref src, h.SpanCount);
            Load(ref Pushes, ref src, h.PushCount);
            Load(ref Joints, ref src, h.JointCount);
            Load(ref WarmContacts, ref src, h.WarmCount);
            Load(ref Touching, ref src, h.TouchCount);
            Load(ref Materials, ref src, h.MaterialCount);
            Load(ref freeList, ref src, h.FreeCount);
            Events.Clear();
            spansClean = 0;
            staticVersion++;
            dynamicVersion++;
            UpdateBroadphase();
        }
    }
}
