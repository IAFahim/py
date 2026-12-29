using System;
using System.Runtime.CompilerServices;
#if NET
using System.Runtime.Intrinsics;
#endif

namespace Py
{
    [Serializable]
    public struct ClothLink
    {
        public int A;
        public int B;
        public float Rest;
        public float Compliance;

        public ClothLink(int a, int b, float rest, float compliance)
        {
            A = a;
            B = b;
            Rest = rest;
            Compliance = compliance;
        }
    }

    [Serializable]
    public struct ClothBend
    {
        public int A;
        public int B;
        public int C;
        public float Rest;
        public float Compliance;
    }

    public struct ClothPin
    {
        public int Particle;
        public int Body;
        public V3 Local;
        public float Compliance;
        public int React;
    }

    [Serializable]
    public struct ClothRange
    {
        public int First;
        public int Count;
        public int FirstLink;
        public int LinkCount;
        public int Columns;

        public readonly int Last => First + Count - 1;

        public readonly int At(int column, int row) => First + row * Columns + column;
    }

    public struct ClothTarget
    {
        public int Particle;
        public float Compliance;
        public V3 Start;
        public V3 End;
    }

    public struct ClothBody
    {
        public int Body;
        public float InvMass;
        public float Gravity;
        public V3 Com;
        public V3 PrevCom;
        public V3 Linear;
        public V3 Angular;
        public Q Rot;
        public Q PrevRot;
        public Q InertiaRot;
        public V3 InvInertia;
        public V3 Impulse;
        public V3 AngularImpulse;
        public V3 Start;
    }

    public struct ClothWeld
    {
        public int Particle;
        public int Proxy;
        public V3 Arm;
    }

    public unsafe struct ClothCandidate
    {
        public Convex Shape;
        public Pose Pose;
        public Aabb Bounds;
        public V3 Linear;
        public V3 Angular;
        public V3 Com;
        public int Body;
        public int ShapeId;
        public int IsConvex;
    }

    public unsafe struct ClothJob
    {
        public float* PosX;
        public float* PosY;
        public float* PosZ;
        public float* PrevX;
        public float* PrevY;
        public float* PrevZ;
        public float* VelX;
        public float* VelY;
        public float* VelZ;
        public float* W;
        public float* Radius;
        public ClothLink* Links;
        public ClothLink* Tethers;
        public ClothBend* Bends;
        public ClothTarget* Targets;
        public ClothBody* Bodies;
        public ClothWeld* Welds;
        public ClothCandidate* Candidates;
        public int* CandidateCount;
        public int Length;
        public int LinkCount;
        public int TetherCount;
        public int BendCount;
        public int TargetCount;
        public int BodyCount;
        public int WeldCount;
        public int Chunks;
        public int Substeps;
        public V3 Gravity;
        public V3 WorldGravity;
        public V3 Wind;
        public Filter Filter;
        public float Drag;
        public float Damp;
        public float Friction;
        public float H;
        public float InvH;
        public float InvH2;
        public float Dt;
        public float Fraction;
        public ClothBatch* Batches;
        public int BatchCount;
        public int Coupled;
        public int* Couples;
        public ClothFlags Flags;
        public V3* ChunkWind;
        public WindVolume* WindVolumes;
        public int WindVolumeCount;
    }

    public unsafe partial struct Cloth : IDisposable
    {
        public const int Chunk = 64;
        public const int MaxCandidates = 16;
        const uint SnapshotMagic = 0x48544C43u;
        const uint FlagsMagic = 0x46544C43u;

        struct Extra
        {
            public ClothFlags Flags;
            public int Reserved;
        }

        struct Header
        {
            public uint Magic;
            public int Length;
            public int Links;
            public int Tethers;
            public int Pins;
            public float Damping;
            public float Drag;
            public float Friction;
            public float GravityScale;
            public Filter Filter;
        }

        public AlignedBuf<float> PosX;
        public AlignedBuf<float> PosY;
        public AlignedBuf<float> PosZ;
        public AlignedBuf<float> PrevX;
        public AlignedBuf<float> PrevY;
        public AlignedBuf<float> PrevZ;
        public AlignedBuf<float> VelX;
        public AlignedBuf<float> VelY;
        public AlignedBuf<float> VelZ;
        public AlignedBuf<float> InvMass;
        public AlignedBuf<float> Radius;
        public Buf<ClothLink> Links;
        public Buf<ClothLink> Tethers;
        public Buf<ClothPin> Pins;
        public Buf<ClothBend> Bends;
        public Buf<Push> Pushes;
        public float Damping;
        public float Drag;
        public float Friction;
        public float GravityScale;
        public Filter Filter;
        public ClothFlags Flags;
        AlignedBuf<float> w;
        Buf<ClothTarget> targets;
        Buf<ClothBody> bodies;
        Buf<ClothWeld> welds;
        Buf<ClothCandidate> candidates;
        Buf<int> counts;
        Buf<int> couples;
        Buf<ClothBatch> batches;
        Buf<int> stamps;
        Buf<V3> chunkWind;
        int colored;
        int coloredLength;
        int length;

        public static Cloth Create(int capacity = 256, int links = 512)
        {
            var c = default(Cloth);
            capacity = capacity < 64 ? 64 : (capacity + 63) & ~63;
            c.Size(capacity);
            c.Size(0);
            c.Links = new Buf<ClothLink>(links < 16 ? 16 : links);
            c.Tethers = new Buf<ClothLink>(16);
            c.Pins = new Buf<ClothPin>(16);
            c.Bends = new Buf<ClothBend>(16);
            c.Pushes = new Buf<Push>(16);
            c.targets = new Buf<ClothTarget>(16);
            c.bodies = new Buf<ClothBody>(16);
            c.welds = new Buf<ClothWeld>(16);
            int chunks = capacity / Chunk;
            c.candidates = new Buf<ClothCandidate>(chunks * MaxCandidates);
            c.counts = new Buf<int>(chunks);
            c.couples = new Buf<int>(chunks * MaxCandidates);
            c.batches = new Buf<ClothBatch>(16);
            c.stamps = new Buf<int>(capacity);
            c.chunkWind = new Buf<V3>(chunks);
            c.colored = -1;
            c.Damping = 0f;
            c.Drag = 0.2f;
            c.Friction = 0.5f;
            c.GravityScale = 1f;
            c.Filter = Filter.Default;
            return c;
        }

        public readonly int Length => length;

        public readonly int Chunks => (length + Chunk - 1) / Chunk;

        public readonly V3 Position(int i) => new V3(PosX.Ptr[i], PosY.Ptr[i], PosZ.Ptr[i]);

        public readonly V3 Velocity(int i) => new V3(VelX.Ptr[i], VelY.Ptr[i], VelZ.Ptr[i]);

        void Size(int n)
        {
            PosX.Resize(n);
            PosY.Resize(n);
            PosZ.Resize(n);
            PrevX.Resize(n);
            PrevY.Resize(n);
            PrevZ.Resize(n);
            VelX.Resize(n);
            VelY.Resize(n);
            VelZ.Resize(n);
            InvMass.Resize(n);
            Radius.Resize(n);
            w.Resize(n);
            length = n;
        }

        public void SetPosition(int i, V3 p)
        {
            PosX.Ptr[i] = p.x;
            PosY.Ptr[i] = p.y;
            PosZ.Ptr[i] = p.z;
            PrevX.Ptr[i] = p.x;
            PrevY.Ptr[i] = p.y;
            PrevZ.Ptr[i] = p.z;
            VelX.Ptr[i] = 0f;
            VelY.Ptr[i] = 0f;
            VelZ.Ptr[i] = 0f;
        }

        public int AddParticle(V3 p, float mass, float radius)
        {
            int i = length;
            Size(length + 1);
            SetPosition(i, p);
            InvMass.Ptr[i] = mass > 0f ? 1f / mass : 0f;
            Radius.Ptr[i] = radius > 0f ? radius : 0f;
            return i;
        }

        public int AddLink(int a, int b, float compliance) => Links.Add(new ClothLink(a, b, M.Distance(Position(a), Position(b)), compliance));

        public int AddLink(int a, int b, float rest, float compliance) => Links.Add(new ClothLink(a, b, rest, compliance));

        public int AddTether(int a, int b, float maxLength) => Tethers.Add(new ClothLink(a, b, maxLength, 0f));

        public int Pin(int particle, V3 point, float compliance = 0f) => Pins.Add(new ClothPin { Particle = particle, Body = -1, Local = point, Compliance = compliance, React = 0 });

        public int Attach(int particle, int body, V3 local, float compliance = 0f, bool react = true) => Pins.Add(new ClothPin { Particle = particle, Body = body, Local = local, Compliance = compliance, React = react ? 1 : 0 });

        public void Unpin(int pin)
        {
            if ((uint)pin >= (uint)Pins.Length) return;
            for (int i = pin + 1; i < Pins.Length; i++) Pins.Ptr[i - 1] = Pins.Ptr[i];
            Pins.Length--;
        }

        public void Clear()
        {
            Size(0);
            Links.Clear();
            Tethers.Clear();
            Pins.Clear();
            Bends.Clear();
            Pushes.Clear();
            colored = -1;
        }

        public ClothRange Rope(V3 start, V3 end, int segments, float mass, float compliance, float radius = 0.05f)
        {
            if (segments < 1) segments = 1;
            int n = segments + 1;
            float m = mass / n;
            var r = new ClothRange { First = length, Count = n, FirstLink = Links.Length, LinkCount = segments, Columns = n };
            var d = end - start;
            for (int k = 0; k < n; k++) AddParticle(start + d * ((float)k / segments), m, radius);
            for (int parity = 0; parity < 2; parity++)
                for (int k = parity; k < segments; k += 2) AddLink(r.First + k, r.First + k + 1, compliance);
            return r;
        }

        public int AddBend(int a, int b, int c, float compliance)
        {
            var m = (Position(a) + Position(c)) * 0.5f;
            return Bends.Add(new ClothBend { A = a, B = b, C = c, Rest = M.Distance(Position(b), m), Compliance = compliance });
        }

        public int Bend(in ClothRange range, float compliance)
        {
            int columns = range.Columns > 0 ? range.Columns : range.Count;
            int rows = columns > 0 ? range.Count / columns : 0;
            int first = Bends.Length;
            for (int parity = 0; parity < 3; parity++)
                for (int j = 0; j < rows; j++)
                    for (int i = parity; i + 2 < columns; i += 3) AddBend(range.At(i, j), range.At(i + 1, j), range.At(i + 2, j), compliance);
            return Bends.Length - first;
        }

        public ClothRange Sheet(V3 origin, V3 axisU, V3 axisV, float width, float height, int nx, int ny, float mass, float stretchCompliance, float bendCompliance, float radius = 0.05f)
        {
            if (nx < 2) nx = 2;
            if (ny < 2) ny = 2;
            var u = M.NormalizeSafe(axisU, V3.Right);
            var v = M.NormalizeSafe(axisV, V3.Forward);
            float dx = width / (nx - 1), dy = height / (ny - 1);
            float m = mass / (nx * ny);
            var r = new ClothRange { First = length, Count = nx * ny, FirstLink = Links.Length, Columns = nx };
            for (int j = 0; j < ny; j++)
                for (int i = 0; i < nx; i++)
                    AddParticle(origin + u * (i * dx) + v * (j * dy), m, radius);
            for (int parity = 0; parity < 2; parity++)
                for (int j = 0; j < ny; j++)
                    for (int i = parity; i + 1 < nx; i += 2) AddLink(r.At(i, j), r.At(i + 1, j), stretchCompliance);
            for (int parity = 0; parity < 2; parity++)
                for (int j = parity; j + 1 < ny; j += 2)
                    for (int i = 0; i < nx; i++) AddLink(r.At(i, j), r.At(i, j + 1), stretchCompliance);
            for (int parity = 0; parity < 2; parity++)
                for (int j = parity; j + 1 < ny; j += 2)
                    for (int i = 0; i + 1 < nx; i++) AddLink(r.At(i, j), r.At(i + 1, j + 1), stretchCompliance);
            for (int parity = 0; parity < 2; parity++)
                for (int j = parity; j + 1 < ny; j += 2)
                    for (int i = 0; i + 1 < nx; i++) AddLink(r.At(i + 1, j), r.At(i, j + 1), stretchCompliance);
            if (bendCompliance >= 0f)
            {
                for (int parity = 0; parity < 2; parity++)
                    for (int j = 0; j < ny; j++)
                        for (int i = 0; i + 2 < nx; i++)
                            if (((i >> 1) & 1) == parity) AddLink(r.At(i, j), r.At(i + 2, j), bendCompliance);
                for (int parity = 0; parity < 2; parity++)
                    for (int j = 0; j + 2 < ny; j++)
                        if (((j >> 1) & 1) == parity)
                            for (int i = 0; i < nx; i++) AddLink(r.At(i, j), r.At(i, j + 2), bendCompliance);
            }
            r.LinkCount = Links.Length - r.FirstLink;
            return r;
        }

        public ClothJob Begin(in World world, float dt, int substeps, V3 wind)
        {
            if (substeps < 1) substeps = 1;
            float h = dt / substeps;
            int n = length;
            w.Resize(n);
            if (n > 0) Buffer.MemoryCopy(InvMass.Ptr, w.Ptr, (long)n * 4, (long)n * 4);
            targets.Clear();
            bodies.Clear();
            welds.Clear();
            Pushes.Clear();
            for (int k = 0; k < Pins.Length; k++) Classify(world, Pins.Ptr[k]);
            int chunks = Chunks;
            counts.Resize(chunks);
            candidates.Resize(chunks * MaxCandidates);
            return new ClothJob
            {
                PosX = PosX.Ptr,
                PosY = PosY.Ptr,
                PosZ = PosZ.Ptr,
                PrevX = PrevX.Ptr,
                PrevY = PrevY.Ptr,
                PrevZ = PrevZ.Ptr,
                VelX = VelX.Ptr,
                VelY = VelY.Ptr,
                VelZ = VelZ.Ptr,
                W = w.Ptr,
                Radius = Radius.Ptr,
                Links = Links.Ptr,
                Tethers = Tethers.Ptr,
                Bends = Bends.Ptr,
                Targets = targets.Ptr,
                Bodies = bodies.Ptr,
                Welds = welds.Ptr,
                Candidates = candidates.Ptr,
                CandidateCount = counts.Ptr,
                Length = n,
                LinkCount = Links.Length,
                TetherCount = Tethers.Length,
                BendCount = Bends.Length,
                TargetCount = targets.Length,
                BodyCount = bodies.Length,
                WeldCount = welds.Length,
                Chunks = chunks,
                Substeps = substeps,
                Gravity = world.Gravity * GravityScale,
                WorldGravity = world.Gravity,
                Wind = wind,
                Filter = Filter,
                Drag = Drag,
                Damp = 1f / (1f + h * Damping),
                Friction = Friction,
                H = h,
                InvH = 1f / h,
                InvH2 = 1f / (h * h),
                Dt = dt,
                Fraction = 1f,
                Batches = batches.Ptr,
                BatchCount = colored == Links.Length && coloredLength == n ? batches.Length : 0,
                Flags = Flags
            };
        }

        void Classify(in World world, in ClothPin p)
        {
            int i = p.Particle;
            if ((uint)i >= (uint)length) return;
            if (p.Body < 0)
            {
                Target(i, p.Compliance, p.Local);
                return;
            }
            if ((uint)p.Body >= (uint)world.Bodies.Length) return;
            ref var b = ref world.Bodies.Ptr[p.Body];
            if (!b.IsAlive) return;
            var point = b.Pose.Apply(p.Local);
            ref var m = ref world.Motions.Ptr[p.Body];
            if (p.React == 0 || !b.IsDynamic || (b.Flags & BodyFlags.Kinematic) != 0 || (b.Mode & Modes.Frozen) != 0 || !(m.InvMass > 0f))
            {
                Target(i, p.Compliance, point);
                return;
            }
            int proxy = Proxy(world, p.Body);
            ref var pb = ref bodies.Ptr[proxy];
            var arm = point - pb.Com;
            w.Ptr[i] = -(welds.Length + 1);
            welds.Add(new ClothWeld { Particle = i, Proxy = proxy, Arm = arm });
            SetPosition(i, point);
            var v = pb.Linear + M.Cross(pb.Angular, arm);
            VelX.Ptr[i] = v.x;
            VelY.Ptr[i] = v.y;
            VelZ.Ptr[i] = v.z;
        }

        int Proxy(in World world, int body)
        {
            for (int k = 0; k < bodies.Length; k++)
                if (bodies.Ptr[k].Body == body) return k;
            ref var b = ref world.Bodies.Ptr[body];
            ref var m = ref world.Motions.Ptr[body];
            var rw = b.Pose.rot * m.CenterOfMass.rot;
            var com = b.Pose.Apply(m.CenterOfMass.pos);
            return bodies.Add(new ClothBody
            {
                Body = body,
                InvMass = m.InvMass,
                Gravity = (b.Mode & Modes.NoGravity) != 0 ? 0f : m.GravityFactor,
                Com = com,
                PrevCom = com,
                Linear = m.Linear,
                Angular = rw * m.Angular,
                Rot = Q.Identity,
                PrevRot = Q.Identity,
                InertiaRot = rw,
                InvInertia = m.InvInertia,
                Start = com
            });
        }

        void Target(int i, float compliance, V3 end)
        {
            if (!(compliance > 0f))
            {
                compliance = 0f;
                w.Ptr[i] = 0f;
            }
            targets.Add(new ClothTarget { Particle = i, Compliance = compliance, Start = Position(i), End = end });
        }

        public void End(in ClothJob job)
        {
            for (int k = 0; k < job.BodyCount; k++)
            {
                ref var pb = ref job.Bodies[k];
                if (M.LengthSq(pb.Impulse) == 0f && M.LengthSq(pb.AngularImpulse) == 0f) continue;
                Pushes.Add(new Push { Body = pb.Body, Impulse = pb.Impulse, AngularImpulse = pb.AngularImpulse });
            }
            if ((Flags & ClothFlags.Couple) != 0) SortPushes(Pushes.Ptr, Pushes.Length);
        }

        public readonly void ApplyPushes(ref World world)
        {
            for (int i = 0; i < Pushes.Length; i++) world.AddPush(Pushes.Ptr[i]);
        }

        public static void Step(ref Cloth c, in World world, float dt, int substeps) => Step(ref c, world, dt, substeps, default, 1);

        public static void Step(ref Cloth c, in World world, float dt, int substeps, V3 wind) => Step(ref c, world, dt, substeps, wind, 1);

        public static void Step(ref Cloth c, in World world, float dt, int substeps, V3 wind, int ranges)
        {
            if (c.length == 0)
            {
                c.Pushes.Clear();
                return;
            }
            if (ranges < 1) ranges = 1;
            var job = c.Begin(world, dt, substeps, wind);
            Run(ref c, world, ref job, ranges);
        }

        public static void Step(ref Cloth c, in World world, in VolumeSet volumes, float dt, int substeps, V3 wind, int ranges)
        {
            if (c.length == 0)
            {
                c.Pushes.Clear();
                return;
            }
            if (ranges < 1) ranges = 1;
            var job = c.Begin(world, dt, substeps, wind, volumes);
            Run(ref c, world, ref job, ranges);
        }

        static void Run(ref Cloth c, in World world, ref ClothJob job, int ranges)
        {
            int n = job.Length, chunks = job.Chunks;
            for (int r = 0; r < ranges; r++) ClothKernels.Gather(job, world, chunks * r / ranges, chunks * (r + 1) / ranges);
            if ((c.Flags & ClothFlags.Couple) != 0) c.Couple(ref job, world);
            for (int s = 0; s < job.Substeps; s++)
            {
                job.Fraction = s + 1 == job.Substeps ? 1f : (float)(s + 1) / job.Substeps;
                for (int r = 0; r < ranges; r++) ClothKernels.Integrate(job, (int)((long)n * r / ranges), (int)((long)n * (r + 1) / ranges));
                ClothKernels.Drive(job);
                ClothKernels.SolveColored(job, ranges);
                for (int r = 0; r < ranges; r++) ClothKernels.Collide(job, world, (int)((long)n * r / ranges), (int)((long)n * (r + 1) / ranges));
                if (job.Coupled > 0) ClothKernels.CollideCoupled(job, world);
                for (int r = 0; r < ranges; r++) ClothKernels.Velocities(job, (int)((long)n * r / ranges), (int)((long)n * (r + 1) / ranges));
                ClothKernels.Settle(job);
            }
            c.End(job);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static long Pad(long bytes) => (bytes + 63) & ~63L;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Segment(World.SnapshotLayout* l, ref int k, void* p, long bytes)
        {
            l->Ptr[k] = (long)p;
            l->Bytes[k] = bytes;
            l->Offset[k] = l->Total;
            l->Total += Pad(bytes);
            k++;
        }

        readonly void Layout(World.SnapshotLayout* l, Header* h, Extra* e)
        {
            long n = h->Length;
            l->Total = 0;
            int k = 0;
            Segment(l, ref k, h, sizeof(Header));
            Segment(l, ref k, PosX.Ptr, n * 4);
            Segment(l, ref k, PosY.Ptr, n * 4);
            Segment(l, ref k, PosZ.Ptr, n * 4);
            Segment(l, ref k, PrevX.Ptr, n * 4);
            Segment(l, ref k, PrevY.Ptr, n * 4);
            Segment(l, ref k, PrevZ.Ptr, n * 4);
            Segment(l, ref k, VelX.Ptr, n * 4);
            Segment(l, ref k, VelY.Ptr, n * 4);
            Segment(l, ref k, VelZ.Ptr, n * 4);
            Segment(l, ref k, InvMass.Ptr, n * 4);
            Segment(l, ref k, Radius.Ptr, n * 4);
            Segment(l, ref k, Links.Ptr, (long)h->Links * sizeof(ClothLink));
            Segment(l, ref k, Tethers.Ptr, (long)h->Tethers * sizeof(ClothLink));
            Segment(l, ref k, Pins.Ptr, (long)h->Pins * sizeof(ClothPin));
            if (h->Magic == FlagsMagic)
            {
                Segment(l, ref k, e, sizeof(Extra));
                Segment(l, ref k, Bends.Ptr, (long)e->Reserved * sizeof(ClothBend));
            }
            for (; k < World.SnapshotLayout.Segments; k++)
            {
                l->Ptr[k] = 0;
                l->Bytes[k] = 0;
                l->Offset[k] = l->Total;
            }
        }

        readonly Header Head() => new Header
        {
            Magic = Flags != 0 || Bends.Length > 0 ? FlagsMagic : SnapshotMagic,
            Length = length,
            Links = Links.Length,
            Tethers = Tethers.Length,
            Pins = Pins.Length,
            Damping = Damping,
            Drag = Drag,
            Friction = Friction,
            GravityScale = GravityScale,
            Filter = Filter
        };

        public readonly int SnapshotSize => (int)(Pad(sizeof(Header)) + 11 * Pad(length * 4L) + Pad((long)Links.Length * sizeof(ClothLink)) + Pad((long)Tethers.Length * sizeof(ClothLink)) + Pad((long)Pins.Length * sizeof(ClothPin)) + (Flags != 0 || Bends.Length > 0 ? Pad(sizeof(Extra)) + Pad((long)Bends.Length * sizeof(ClothBend)) : 0));

        [SkipLocalsInit]
        public readonly void Capture(byte* dst)
        {
            var h = Head();
            var e = new Extra { Flags = Flags, Reserved = Bends.Length };
            World.SnapshotLayout l;
            Layout(&l, &h, &e);
            World.CaptureRange(&l, dst, 0, l.Total);
        }

        [SkipLocalsInit]
        public readonly ulong Digest()
        {
            var h = Head();
            var e = new Extra { Flags = Flags, Reserved = Bends.Length };
            World.SnapshotLayout l;
            Layout(&l, &h, &e);
            ulong* acc = stackalloc ulong[PyHash.Lanes];
            PyHash.Start(acc);
            World.HashRange(&l, 0, l.Total >> 6, acc);
            return PyHash.Finish(acc, l.Total);
        }

        [SkipLocalsInit]
        public void Restore(byte* src)
        {
            var h = *(Header*)src;
            Size(h.Length);
            Links.Resize(h.Links);
            Tethers.Resize(h.Tethers);
            Pins.Resize(h.Pins);
            var e = default(Extra);
            World.SnapshotLayout l;
            Layout(&l, &h, &e);
            if (h.Magic == FlagsMagic)
            {
                e = *(Extra*)(src + l.Offset[15]);
                Bends.Resize(e.Reserved);
                Layout(&l, &h, &e);
            }
            else Bends.Clear();
            World.RestoreRange(&l, src, 0, l.Total);
            Flags = e.Flags;
            colored = -1;
            Damping = h.Damping;
            Drag = h.Drag;
            Friction = h.Friction;
            GravityScale = h.GravityScale;
            Filter = h.Filter;
            Pushes.Clear();
        }

        public void Dispose()
        {
            PosX.Dispose();
            PosY.Dispose();
            PosZ.Dispose();
            PrevX.Dispose();
            PrevY.Dispose();
            PrevZ.Dispose();
            VelX.Dispose();
            VelY.Dispose();
            VelZ.Dispose();
            InvMass.Dispose();
            Radius.Dispose();
            Links.Dispose();
            Tethers.Dispose();
            Pins.Dispose();
            Bends.Dispose();
            Pushes.Dispose();
            w.Dispose();
            targets.Dispose();
            bodies.Dispose();
            welds.Dispose();
            candidates.Dispose();
            counts.Dispose();
            couples.Dispose();
            batches.Dispose();
            stamps.Dispose();
            chunkWind.Dispose();
            colored = -1;
            length = 0;
        }
    }

    public static unsafe partial class ClothKernels
    {
        public const float Margin = 0.05f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void One(float* px, float* py, float* pz, float* qx, float* qy, float* qz, float* vx, float* vy, float* vz, float* w, V3 g, V3 wind, float drag, float damp, float h, int i)
        {
            float x = px[i], y = py[i], z = pz[i];
            qx[i] = x;
            qy[i] = y;
            qz[i] = z;
            if (!(w[i] > 0f)) return;
            float ux = vx[i], uy = vy[i], uz = vz[i];
            float ax = g.x + (wind.x - ux) * drag;
            float ay = g.y + (wind.y - uy) * drag;
            float az = g.z + (wind.z - uz) * drag;
            ux = (ux + ax * h) * damp;
            uy = (uy + ay * h) * damp;
            uz = (uz + az * h) * damp;
            vx[i] = ux;
            vy[i] = uy;
            vz[i] = uz;
            px[i] = x + ux * h;
            py[i] = y + uy * h;
            pz[i] = z + uz * h;
        }

        [SkipLocalsInit]
        public static void IntegrateScalar(float* px, float* py, float* pz, float* qx, float* qy, float* qz, float* vx, float* vy, float* vz, float* w, V3 g, V3 wind, float drag, float damp, float h, int count)
        {
            for (int i = 0; i < count; i++) One(px, py, pz, qx, qy, qz, vx, vy, vz, w, g, wind, drag, damp, h, i);
        }

        [SkipLocalsInit]
        public static void Integrate(float* px, float* py, float* pz, float* qx, float* qy, float* qz, float* vx, float* vy, float* vz, float* w, V3 g, V3 wind, float drag, float damp, float h, int count)
        {
            int i = 0;
#if NET
            if (Vector256.IsHardwareAccelerated)
            {
                var gx = Vector256.Create(g.x);
                var gy = Vector256.Create(g.y);
                var gz = Vector256.Create(g.z);
                var wx = Vector256.Create(wind.x);
                var wy = Vector256.Create(wind.y);
                var wz = Vector256.Create(wind.z);
                var kd = Vector256.Create(drag);
                var kp = Vector256.Create(damp);
                var vh = Vector256.Create(h);
                var zero = Vector256<float>.Zero;
                for (; i + 8 <= count; i += 8)
                {
                    var mask = Vector256.GreaterThan(Vector256.Load(w + i), zero);
                    var x = Vector256.Load(px + i);
                    var y = Vector256.Load(py + i);
                    var z = Vector256.Load(pz + i);
                    x.Store(qx + i);
                    y.Store(qy + i);
                    z.Store(qz + i);
                    var ux = Vector256.Load(vx + i);
                    var uy = Vector256.Load(vy + i);
                    var uz = Vector256.Load(vz + i);
                    var nx = (ux + (gx + (wx - ux) * kd) * vh) * kp;
                    var ny = (uy + (gy + (wy - uy) * kd) * vh) * kp;
                    var nz = (uz + (gz + (wz - uz) * kd) * vh) * kp;
                    Vector256.ConditionalSelect(mask, nx, ux).Store(vx + i);
                    Vector256.ConditionalSelect(mask, ny, uy).Store(vy + i);
                    Vector256.ConditionalSelect(mask, nz, uz).Store(vz + i);
                    Vector256.ConditionalSelect(mask, x + nx * vh, x).Store(px + i);
                    Vector256.ConditionalSelect(mask, y + ny * vh, y).Store(py + i);
                    Vector256.ConditionalSelect(mask, z + nz * vh, z).Store(pz + i);
                }
            }
            else if (Vector128.IsHardwareAccelerated)
            {
                var gx = Vector128.Create(g.x);
                var gy = Vector128.Create(g.y);
                var gz = Vector128.Create(g.z);
                var wx = Vector128.Create(wind.x);
                var wy = Vector128.Create(wind.y);
                var wz = Vector128.Create(wind.z);
                var kd = Vector128.Create(drag);
                var kp = Vector128.Create(damp);
                var vh = Vector128.Create(h);
                var zero = Vector128<float>.Zero;
                for (; i + 4 <= count; i += 4)
                {
                    var mask = Vector128.GreaterThan(Vector128.Load(w + i), zero);
                    var x = Vector128.Load(px + i);
                    var y = Vector128.Load(py + i);
                    var z = Vector128.Load(pz + i);
                    x.Store(qx + i);
                    y.Store(qy + i);
                    z.Store(qz + i);
                    var ux = Vector128.Load(vx + i);
                    var uy = Vector128.Load(vy + i);
                    var uz = Vector128.Load(vz + i);
                    var nx = (ux + (gx + (wx - ux) * kd) * vh) * kp;
                    var ny = (uy + (gy + (wy - uy) * kd) * vh) * kp;
                    var nz = (uz + (gz + (wz - uz) * kd) * vh) * kp;
                    Vector128.ConditionalSelect(mask, nx, ux).Store(vx + i);
                    Vector128.ConditionalSelect(mask, ny, uy).Store(vy + i);
                    Vector128.ConditionalSelect(mask, nz, uz).Store(vz + i);
                    Vector128.ConditionalSelect(mask, x + nx * vh, x).Store(px + i);
                    Vector128.ConditionalSelect(mask, y + ny * vh, y).Store(py + i);
                    Vector128.ConditionalSelect(mask, z + nz * vh, z).Store(pz + i);
                }
            }
#endif
            for (; i < count; i++) One(px, py, pz, qx, qy, qz, vx, vy, vz, w, g, wind, drag, damp, h, i);
        }

        public static void Integrate(in ClothJob j, int start, int end)
        {
            if (end <= start) return;
            if (j.ChunkWind != null)
            {
                IntegrateWind(j, start, end);
                return;
            }
            Integrate(j.PosX + start, j.PosY + start, j.PosZ + start, j.PrevX + start, j.PrevY + start, j.PrevZ + start, j.VelX + start, j.VelY + start, j.VelZ + start, j.W + start, j.Gravity, j.Wind, j.Drag, j.Damp, j.H, end - start);
        }

        [SkipLocalsInit]
        public static void Velocities(in ClothJob j, int start, int end)
        {
            float ih = j.InvH;
            int i = start;
#if NET
            if (Vector256.IsHardwareAccelerated)
            {
                var vi = Vector256.Create(ih);
                for (; i + 8 <= end; i += 8)
                {
                    ((Vector256.Load(j.PosX + i) - Vector256.Load(j.PrevX + i)) * vi).Store(j.VelX + i);
                    ((Vector256.Load(j.PosY + i) - Vector256.Load(j.PrevY + i)) * vi).Store(j.VelY + i);
                    ((Vector256.Load(j.PosZ + i) - Vector256.Load(j.PrevZ + i)) * vi).Store(j.VelZ + i);
                }
            }
#endif
            for (; i < end; i++)
            {
                j.VelX[i] = (j.PosX[i] - j.PrevX[i]) * ih;
                j.VelY[i] = (j.PosY[i] - j.PrevY[i]) * ih;
                j.VelZ[i] = (j.PosZ[i] - j.PrevZ[i]) * ih;
            }
        }

        public static void Drive(in ClothJob j)
        {
            float f = j.Fraction, h = j.H;
            for (int k = 0; k < j.TargetCount; k++)
            {
                ref var t = ref j.Targets[k];
                if (t.Compliance > 0f) continue;
                int i = t.Particle;
                var p = t.Start + (t.End - t.Start) * f;
                j.PosX[i] = p.x;
                j.PosY[i] = p.y;
                j.PosZ[i] = p.z;
            }
            for (int k = 0; k < j.BodyCount; k++)
            {
                ref var b = ref j.Bodies[k];
                b.PrevCom = b.Com;
                b.PrevRot = b.Rot;
                b.Linear += j.WorldGravity * (b.Gravity * h);
                b.Com += b.Linear * h;
                b.Rot = M.Integrate(b.Rot, b.Angular, h);
            }
        }

        public static void Settle(in ClothJob j)
        {
            float ih = j.InvH;
            for (int k = 0; k < j.BodyCount; k++)
            {
                ref var b = ref j.Bodies[k];
                b.Linear = (b.Com - b.PrevCom) * ih;
                b.Angular = M.AngularDelta(b.PrevRot, b.Rot) * ih;
            }
        }

        public static void Solve(in ClothJob j)
        {
            Links(j, j.PosX, j.PosY, j.PosZ, j.W, j.Links, j.LinkCount, j.InvH2, false);
            SolveRest(j);
        }

        public static void SolveRest(in ClothJob j)
        {
            float ih2 = j.InvH2;
            Links(j, j.PosX, j.PosY, j.PosZ, j.W, j.Tethers, j.TetherCount, ih2, true);
            if (j.BendCount > 0) Bends(j, j.Bends, j.BendCount, ih2);
            for (int k = 0; k < j.TargetCount; k++)
            {
                ref var t = ref j.Targets[k];
                if (!(t.Compliance > 0f)) continue;
                int i = t.Particle;
                var d = Pos(j, i) - t.End;
                float d2 = M.LengthSq(d);
                if (!(d2 > 1e-18f)) continue;
                float len = MathF.Sqrt(d2);
                var n = d * (1f / len);
                float wi = Inv(j, i, n);
                float den = wi + t.Compliance * ih2;
                if (!(den > 0f)) continue;
                Apply(j, i, n * (-len / den));
            }
            for (int k = 0; k < j.WeldCount; k++)
            {
                ref var wd = ref j.Welds[k];
                ref var b = ref j.Bodies[wd.Proxy];
                var p = b.Com + b.Rot * wd.Arm;
                j.PosX[wd.Particle] = p.x;
                j.PosY[wd.Particle] = p.y;
                j.PosZ[wd.Particle] = p.z;
            }
        }

        [SkipLocalsInit]
        static void Links(in ClothJob j, float* px, float* py, float* pz, float* w, ClothLink* links, int count, float ih2, bool tether)
        {
            for (int k = 0; k < count; k++)
            {
                var l = links + k;
                int a = l->A, b = l->B;
                float wa = w[a], wb = w[b];
                if (wa < 0f || wb < 0f)
                {
                    LinkWeld(j, *l, ih2, tether);
                    continue;
                }
                float dx = px[a] - px[b];
                float dy = py[a] - py[b];
                float dz = pz[a] - pz[b];
                float d2 = dx * dx + dy * dy + dz * dz;
                if (!(d2 > 1e-18f)) continue;
                float len = MathF.Sqrt(d2);
                float c = len - l->Rest;
                if (tether && c <= 0f) continue;
                float den = wa + wb + l->Compliance * ih2;
                if (!(den > 0f)) continue;
                float s = -c / (den * len);
                float sa = wa * s, sb = wb * s;
                px[a] += dx * sa;
                py[a] += dy * sa;
                pz[a] += dz * sa;
                px[b] -= dx * sb;
                py[b] -= dy * sb;
                pz[b] -= dz * sb;
            }
        }

        public static void Bends(in ClothJob j, ClothBend* bends, int count, float ih2)
        {
            for (int k = 0; k < count; k++)
            {
                ref var bd = ref bends[k];
                var e = Pos(j, bd.B) - (Pos(j, bd.A) + Pos(j, bd.C)) * 0.5f;
                float d2 = M.LengthSq(e);
                if (!(d2 > 1e-18f)) continue;
                float len = MathF.Sqrt(d2);
                float c = len - bd.Rest;
                var n = e * (1f / len);
                float den = Inv(j, bd.B, n) + 0.25f * (Inv(j, bd.A, n) + Inv(j, bd.C, n)) + bd.Compliance * ih2;
                if (!(den > 0f)) continue;
                var p = n * (-c / den);
                Apply(j, bd.B, p);
                Apply(j, bd.A, p * -0.5f);
                Apply(j, bd.C, p * -0.5f);
            }
        }

        static void LinkWeld(in ClothJob j, in ClothLink l, float ih2, bool tether)
        {
            var d = Pos(j, l.A) - Pos(j, l.B);
            float d2 = M.LengthSq(d);
            if (!(d2 > 1e-18f)) return;
            float len = MathF.Sqrt(d2);
            float c = len - l.Rest;
            if (tether && c <= 0f) return;
            var n = d * (1f / len);
            float den = Inv(j, l.A, n) + Inv(j, l.B, n) + l.Compliance * ih2;
            if (!(den > 0f)) return;
            var p = n * (-c / den);
            Apply(j, l.A, p);
            Apply(j, l.B, -p);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static V3 Pos(in ClothJob j, int i)
        {
            float w = j.W[i];
            if (w >= 0f) return new V3(j.PosX[i], j.PosY[i], j.PosZ[i]);
            ref var wd = ref j.Welds[(int)(-w) - 1];
            ref var b = ref j.Bodies[wd.Proxy];
            return b.Com + b.Rot * wd.Arm;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float Inv(in ClothJob j, int i, V3 n)
        {
            float w = j.W[i];
            if (w >= 0f) return w;
            ref var wd = ref j.Welds[(int)(-w) - 1];
            ref var b = ref j.Bodies[wd.Proxy];
            var rn = M.Cross(b.Rot * wd.Arm, n);
            var ia = b.InertiaRot * (b.InvInertia * (M.Conjugate(b.InertiaRot) * rn));
            return b.InvMass + M.Dot(rn, ia);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void Apply(in ClothJob j, int i, V3 p)
        {
            float w = j.W[i];
            if (w >= 0f)
            {
                j.PosX[i] += p.x * w;
                j.PosY[i] += p.y * w;
                j.PosZ[i] += p.z * w;
                return;
            }
            ref var wd = ref j.Welds[(int)(-w) - 1];
            ref var b = ref j.Bodies[wd.Proxy];
            var rp = M.Cross(b.Rot * wd.Arm, p);
            b.Com += p * b.InvMass;
            b.Rot = M.Integrate(b.Rot, b.InertiaRot * (b.InvInertia * (M.Conjugate(b.InertiaRot) * rp)), 1f);
            b.Impulse += p * j.InvH;
            b.AngularImpulse += rp * j.InvH;
        }

        struct Collector : IBodyCollector
        {
            public int* Ids;
            public int Count;

            public bool Add(int body)
            {
                int n = Count;
                if (n == Cloth.MaxCandidates && body >= Ids[n - 1]) return true;
                if (n < Cloth.MaxCandidates) Count = ++n;
                int k = n - 1;
                for (; k > 0 && Ids[k - 1] > body; k--) Ids[k] = Ids[k - 1];
                Ids[k] = body;
                return true;
            }
        }

        [SkipLocalsInit]
        public static void Gather(in ClothJob j, in World world, int chunkStart, int chunkEnd)
        {
            int* ids = stackalloc int[Cloth.MaxCandidates];
            float g2 = M.Length(j.Gravity) * j.Dt * j.Dt;
            for (int c = chunkStart; c < chunkEnd; c++)
            {
                j.CandidateCount[c] = 0;
                if (j.ChunkWind != null) j.ChunkWind[c] = j.Wind;
                int i0 = c * Cloth.Chunk, i1 = M.Min(i0 + Cloth.Chunk, j.Length);
                var lo = new V3(float.MaxValue);
                var hi = new V3(-float.MaxValue);
                float reach = 0f;
                bool any = false;
                for (int i = i0; i < i1; i++)
                {
                    if (!(j.W[i] > 0f)) continue;
                    any = true;
                    var p = new V3(j.PosX[i], j.PosY[i], j.PosZ[i]);
                    lo = M.Min(lo, p);
                    hi = M.Max(hi, p);
                    var v = new V3(j.VelX[i], j.VelY[i], j.VelZ[i]);
                    reach = M.Max(reach, j.Radius[i] + MathF.Sqrt(M.LengthSq(v)) * j.Dt);
                }
                if (!any) continue;
                if (j.ChunkWind != null) j.ChunkWind[c] = SampleWind(j.WindVolumes, j.WindVolumeCount, j.Filter, (lo + hi) * 0.5f, j.Wind);
                reach += g2 + Margin;
                var box = new Aabb(lo - new V3(reach), hi + new V3(reach));
                var col = new Collector { Ids = ids, Count = 0 };
                world.OverlapAabb(box, j.Filter, ref col);
                var dst = j.Candidates + c * Cloth.MaxCandidates;
                int n = 0;
                for (int k = 0; k < col.Count; k++)
                {
                    int body = ids[k];
                    ref var b = ref world.Bodies.Ptr[body];
                    if ((b.Mode & Modes.NoCollide) != 0) continue;
                    var resp = world.Materials.Ptr[b.Material].Response;
                    if (resp != CollisionResponse.Collide && resp != CollisionResponse.CollideRaiseEvents) continue;
                    ref var cd = ref dst[n++];
                    ref var s = ref world.Shapes.Shapes.Ptr[b.Shape];
                    cd.Body = body;
                    cd.ShapeId = b.Shape;
                    cd.Pose = b.Pose;
                    cd.Bounds = world.Bounds.Ptr[body];
                    cd.IsConvex = s.IsConvex ? 1 : 0;
                    cd.Shape = s.IsConvex ? Convex.FromShape(world.Shapes, s, b.Pose) : default;
                    if (b.IsDynamic || (b.Flags & BodyFlags.Kinematic) != 0)
                    {
                        ref var m = ref world.Motions.Ptr[body];
                        cd.Linear = m.Linear;
                        cd.Angular = (b.Pose.rot * m.CenterOfMass.rot) * m.Angular;
                        cd.Com = b.Pose.Apply(m.CenterOfMass.pos);
                    }
                    else
                    {
                        cd.Linear = default;
                        cd.Angular = default;
                        cd.Com = b.Pose.pos;
                    }
                }
                j.CandidateCount[c] = n;
            }
        }

        [SkipLocalsInit]
        public static void Collide(in ClothJob j, in World world, int start, int end)
        {
            if (j.Flags != 0 || j.Coupled != 0)
            {
                CollideFlagged(j, world, start, end);
                return;
            }
            float h = j.H, mu = j.Friction;
            for (int i = start; i < end; i++)
            {
                if (!(j.W[i] > 0f)) continue;
                int c = i / Cloth.Chunk;
                int n = j.CandidateCount[c];
                if (n == 0) continue;
                var cand = j.Candidates + c * Cloth.MaxCandidates;
                float r = j.Radius[i];
                var x = new V3(j.PosX[i], j.PosY[i], j.PosZ[i]);
                var prev = new V3(j.PrevX[i], j.PrevY[i], j.PrevZ[i]);
                bool moved = false;
                for (int k = 0; k < n; k++)
                {
                    ref var cd = ref cand[k];
                    if (x.x + r < cd.Bounds.min.x || x.x - r > cd.Bounds.max.x || x.y + r < cd.Bounds.min.y || x.y - r > cd.Bounds.max.y || x.z + r < cd.Bounds.min.z || x.z - r > cd.Bounds.max.z) continue;
                    if (!Contact(world.Shapes, cd, x, r, out float d, out var nrm)) continue;
                    x += nrm * -d;
                    var dp = x - prev - (cd.Linear + M.Cross(cd.Angular, x - cd.Com)) * h;
                    var tan = dp - nrm * M.Dot(dp, nrm);
                    float lt2 = M.LengthSq(tan);
                    float lim = mu * -d;
                    if (lt2 <= lim * lim) x -= tan;
                    else x -= tan * (lim / MathF.Sqrt(lt2));
                    moved = true;
                }
                if (!moved) continue;
                j.PosX[i] = x.x;
                j.PosY[i] = x.y;
                j.PosZ[i] = x.z;
            }
        }

        [SkipLocalsInit]
        static void CollideFlagged(in ClothJob j, in World world, int start, int end)
        {
            float h = j.H, mu = j.Friction;
            bool one = (j.Flags & ClothFlags.OneSided) != 0;
            bool swept = (j.Flags & ClothFlags.Swept) != 0;
            for (int i = start; i < end; i++)
            {
                if (!(j.W[i] > 0f)) continue;
                int c = i / Cloth.Chunk;
                int n = j.CandidateCount[c];
                if (n == 0) continue;
                var cand = j.Candidates + c * Cloth.MaxCandidates;
                float r = j.Radius[i];
                var x = new V3(j.PosX[i], j.PosY[i], j.PosZ[i]);
                var prev = new V3(j.PrevX[i], j.PrevY[i], j.PrevZ[i]);
                int* couples = j.Couples == null ? null : j.Couples + c * Cloth.MaxCandidates;
                bool moved = swept && SweepParticle(world.Shapes, cand, couples, n, prev, r, one, ref x);
                for (int k = 0; k < n; k++)
                {
                    ref var cd = ref cand[k];
                    if (couples != null && couples[k] != 0) continue;
                    if (x.x + r < cd.Bounds.min.x || x.x - r > cd.Bounds.max.x || x.y + r < cd.Bounds.min.y || x.y - r > cd.Bounds.max.y || x.z + r < cd.Bounds.min.z || x.z - r > cd.Bounds.max.z) continue;
                    if (!Contact(world.Shapes, cd, x, r, one, out float d, out var nrm)) continue;
                    x += nrm * -d;
                    var dp = x - prev - (cd.Linear + M.Cross(cd.Angular, x - cd.Com)) * h;
                    var tan = dp - nrm * M.Dot(dp, nrm);
                    float lt2 = M.LengthSq(tan);
                    float lim = mu * -d;
                    if (lt2 <= lim * lim) x -= tan;
                    else x -= tan * (lim / MathF.Sqrt(lt2));
                    moved = true;
                }
                if (!moved) continue;
                j.PosX[i] = x.x;
                j.PosY[i] = x.y;
                j.PosZ[i] = x.z;
            }
        }

        public static bool Contact(in ShapeStore store, in ClothCandidate cd, V3 x, float r, out float depth, out V3 normal)
        {
            if (cd.IsConvex != 0)
            {
                var res = Gjk.Distance(Convex.Point(x, r), cd.Shape);
                depth = res.Distance;
                normal = res.Normal;
                return depth < 0f && M.LengthSq(normal) > 0f;
            }
            var lp = cd.Pose.InverseApply(x);
            var v = new Leaf { Store = store, Query = Convex.Point(lp, r) };
            ShapeTraverse.Nearest(store, store.Shapes.Ptr[cd.ShapeId], new Aabb(lp - new V3(r), lp + new V3(r)), 0f, ref v);
            depth = v.Best;
            normal = cd.Pose.Rotate(v.Normal);
            return v.Hit && M.LengthSq(normal) > 0f;
        }

        public static bool Contact(in ShapeStore store, in ClothCandidate cd, V3 x, float r, bool oneSided, out float depth, out V3 normal)
        {
            if (cd.IsConvex != 0)
            {
                var res = Gjk.Distance(Convex.Point(x, r), cd.Shape);
                depth = res.Distance;
                normal = res.Normal;
                return depth < 0f && M.LengthSq(normal) > 0f;
            }
            var lp = cd.Pose.InverseApply(x);
            var v = new Leaf { Store = store, Query = Convex.Point(lp, r), OneSided = oneSided };
            ShapeTraverse.Nearest(store, store.Shapes.Ptr[cd.ShapeId], new Aabb(lp - new V3(r), lp + new V3(r)), 0f, ref v);
            depth = v.Best;
            normal = cd.Pose.Rotate(v.Normal);
            return v.Hit && M.LengthSq(normal) > 0f;
        }

        [SkipLocalsInit]
        struct Leaf : ILeafVisitor
        {
            public ShapeStore Store;
            public Convex Query;
            public float Best;
            public V3 Normal;
            public int SubKey;
            public bool Hit;
            public bool OneSided;

            public bool Visit(in Convex leaf, int subKey, ref float maxFraction)
            {
                if (OneSided && Behind(leaf, Query.P0)) return true;
                Take(Gjk.Distance(Query, leaf), subKey);
                return true;
            }

            public bool VisitChild(int childShape, in Pose childPose, int subKey, ref float maxFraction)
            {
                ref var s = ref Store.Shapes.Ptr[childShape];
                if (s.IsConvex) Take(Gjk.Distance(Query, Convex.FromShape(Store, s, childPose)), subKey);
                return true;
            }

            void Take(in ConvexDistance d, int subKey)
            {
                if (!(d.Distance < 0f)) return;
                if (Hit && (d.Distance > Best || (d.Distance == Best && subKey >= SubKey))) return;
                Best = d.Distance;
                Normal = d.Normal;
                SubKey = subKey;
                Hit = true;
            }
        }
    }
}
