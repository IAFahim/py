using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public enum DestructibleState : byte
    {
        Intact,
        Broken
    }

    [Serializable]
    public struct DestructibleDesc
    {
        public float Threshold;
        public float Absorb;
        public float Scatter;
        public float PassThrough;
        public float BondStrength;
        public float Reach;
        public float AnchorStrength;
        public Filter Filter;
        public ulong User;
        public ushort Material;
        public byte Dynamic;
        public byte Bonded;
        public byte Anchored;

        public static DestructibleDesc Default(float threshold) => new DestructibleDesc
        {
            Threshold = threshold,
            Absorb = threshold * 0.1f,
            Scatter = 0.25f,
            PassThrough = 0.5f,
            BondStrength = threshold,
            Reach = 0.5f,
            AnchorStrength = threshold,
            Filter = Filter.Default
        };
    }

    [Serializable]
    public struct Destructible
    {
        public V3 HalfExtents;
        public int Body;
        public int Shape;
        public int FirstPiece;
        public int PieceCount;
        public int FirstBond;
        public int BondCount;
        public float Mass;
        public float Damage;
        public float Threshold;
        public float Absorb;
        public float Scatter;
        public float PassThrough;
        public float BondStrength;
        public float Reach;
        public float AnchorStrength;
        public long BrokenTick;
        public ulong User;
        public Filter Filter;
        public ushort Material;
        public DestructibleState State;
        public byte Flags;

        public const byte DynamicFlag = 1;
        public const byte BondedFlag = 2;
        public const byte AnchoredFlag = 4;

        public readonly bool IsIntact => State == DestructibleState.Intact;
    }

    [Serializable]
    public struct DestructionHit
    {
        public V3 Point;
        public int Body;
        public float Impulse;
    }

    [Serializable]
    public struct DestructionEvent
    {
        public V3 Point;
        public int Destructible;
        public int Body;
        public int FirstPiece;
        public int PieceCount;
        public float Impulse;
    }

    public unsafe struct Destructibles : IDisposable
    {
        const uint Magic = 0x54534450u;

        struct Header
        {
            public uint Magic;
            public int Count;
            public int Pieces;
            public int Bonds;
            public int Hits;
            public int Reserved0;
            public int Reserved1;
            public int Reserved2;
        }

        internal struct Pending
        {
            public V3 Point;
            public V3 PassDir;
            public float Sum;
            public float Peak;
            public int Other;
            public int OtherShape;
            public int Touched;
        }

        public Buf<Destructible> Items;
        public Buf<FracturePiece> Pieces;
        public Buf<FractureBond> Bonds;
        public Buf<int> PieceBodies;
        public Buf<DestructionHit> Hits;
        public Buf<DestructionEvent> Breaks;
        Buf<int> owner;
        Buf<Pending> pending;
        Buf<int> touched;
        byte ownerDirty;

        public static Destructibles Create(int capacity = 64, int pieceCapacity = 1024)
        {
            var d = default(Destructibles);
            capacity = capacity < 1 ? 1 : capacity;
            pieceCapacity = pieceCapacity < 1 ? 1 : pieceCapacity;
            d.Items = new Buf<Destructible>(capacity);
            d.Pieces = new Buf<FracturePiece>(pieceCapacity);
            d.Bonds = new Buf<FractureBond>(pieceCapacity);
            d.PieceBodies = new Buf<int>(pieceCapacity);
            d.Hits = new Buf<DestructionHit>(16);
            d.Breaks = new Buf<DestructionEvent>(16);
            d.owner = new Buf<int>(capacity);
            d.pending = new Buf<Pending>(capacity);
            d.touched = new Buf<int>(16);
            return d;
        }

        public readonly int Count => Items.Length;

        public readonly ref Destructible this[int id] => ref Items.Ptr[id];

        public void Reserve(int destructibles, int pieces, int hits)
        {
            Items.Reserve(destructibles);
            pending.Reserve(destructibles);
            touched.Reserve(destructibles);
            Breaks.Reserve(destructibles);
            Pieces.Reserve(pieces);
            PieceBodies.Reserve(pieces);
            Bonds.Reserve(pieces * 3);
            Hits.Reserve(hits);
        }

        public int Add(ref World world, in Fracture fracture, Pose pose, in DestructibleDesc desc)
        {
            var d = new Destructible
            {
                HalfExtents = fracture.HalfExtents,
                Shape = fracture.IntactShape,
                FirstPiece = Pieces.Length,
                PieceCount = fracture.Pieces.Length,
                FirstBond = Bonds.Length,
                BondCount = fracture.Bonds.Length,
                Mass = fracture.Mass,
                Threshold = desc.Threshold,
                Absorb = desc.Absorb,
                Scatter = desc.Scatter,
                PassThrough = desc.PassThrough,
                BondStrength = desc.BondStrength,
                Reach = desc.Reach,
                AnchorStrength = desc.AnchorStrength,
                User = desc.User,
                Filter = desc.Filter,
                Material = desc.Material,
                Flags = (byte)((desc.Dynamic != 0 ? Destructible.DynamicFlag : 0) | (desc.Bonded != 0 ? Destructible.BondedFlag : 0) | (desc.Anchored != 0 ? Destructible.AnchoredFlag : 0))
            };
            Pieces.AddRange(fracture.Pieces.Ptr, fracture.Pieces.Length);
            Bonds.AddRange(fracture.Bonds.Ptr, fracture.Bonds.Length);
            for (int i = 0; i < fracture.Pieces.Length; i++) PieceBodies.Add(-1);
            d.Body = Spawn(ref world, d, pose);
            int id = Items.Add(d);
            pending.Resize(Items.Length);
            SetOwner(d.Body, id + 1);
            return id;
        }

        static int Spawn(ref World world, in Destructible d, Pose pose)
        {
            int body = (d.Flags & Destructible.DynamicFlag) != 0
                ? world.AddDynamic(d.Shape, pose, d.Mass, d.Filter, d.Material, d.User)
                : world.AddStatic(d.Shape, pose, d.Filter, d.Material, d.User);
            world.Bodies.Ptr[body].Flags |= BodyFlags.ReportContacts;
            return body;
        }

        void SetOwner(int body, int value)
        {
            if (owner.Length <= body) owner.Resize(body + 1);
            owner.Ptr[body] = value;
        }

        public readonly int Find(int body)
        {
            if ((uint)body >= (uint)owner.Length || ownerDirty != 0) return FindSlow(body);
            int d = owner.Ptr[body] - 1;
            return d >= 0 && Items.Ptr[d].Body == body && Items.Ptr[d].State == DestructibleState.Intact ? d : -1;
        }

        readonly int FindSlow(int body)
        {
            for (int i = 0; i < Items.Length; i++)
                if (Items.Ptr[i].Body == body && Items.Ptr[i].State == DestructibleState.Intact) return i;
            return -1;
        }

        public void Hit(in DestructionHit hit) => Hits.Add(hit);

        public void Explode(in World world, in Explosion e)
        {
            float r2 = e.Radius * e.Radius;
            for (int i = 0; i < Items.Length; i++)
            {
                ref var d = ref Items.Ptr[i];
                if (d.State != DestructibleState.Intact || !Filter.IsEnabled(e.Filter, d.Filter)) continue;
                ref var box = ref world.Bounds.Ptr[d.Body];
                var p = M.Min(M.Max(e.Center, box.min), box.max);
                float d2 = M.DistanceSq(p, e.Center);
                if (d2 > r2) continue;
                float s = DestructionKernels.Falloff(e, d2);
                if (s > 0f) Hits.Add(new DestructionHit { Body = d.Body, Point = p, Impulse = e.Impulse * s });
            }
        }

        public void Update(ref World world)
        {
            Breaks.Clear();
            if (Items.Length == 0 || (world.Events.Length == 0 && Hits.Length == 0))
            {
                Hits.Clear();
                return;
            }
            if (ownerDirty != 0) RebuildOwner();
            int n = world.Bodies.Length;
            if (owner.Length < n) owner.Resize(n);
            if (pending.Length < Items.Length) pending.Resize(Items.Length);
            touched.Clear();
            DestructionKernels.Gather(world.Bodies.Ptr, world.Bodies.Length, world.Events.Ptr, world.Events.Length, Hits.Ptr, Hits.Length, owner.Ptr, owner.Length, Items.Ptr, pending.Ptr, ref touched);
            Hits.Clear();
            if (touched.Length == 0) return;
            DestructionKernels.SortInts(touched.Ptr, touched.Length);
            for (int t = 0; t < touched.Length; t++)
            {
                int id = touched.Ptr[t];
                ref var p = ref pending.Ptr[id];
                ref var d = ref Items.Ptr[id];
                float hit = p.Sum - d.Absorb;
                if (hit > 0f) d.Damage += hit;
                var info = p;
                p = default;
                if (d.Damage >= d.Threshold) Break(ref world, id, info);
            }
        }

        void Break(ref World world, int id, in Pending info)
        {
            ref var d = ref Items.Ptr[id];
            int body = d.Body;
            var pose = world.Bodies.Ptr[body].Pose;
            var mo = world.Motions.Ptr[body];
            bool dyn = world.Bodies.Ptr[body].IsDynamic;
            var v = dyn ? mo.Linear : default;
            var w = dyn ? mo.Angular : default;
            var com = pose.Apply(mo.CenterOfMass.pos);
            if (info.Other >= 0 && d.PassThrough > 0f) DestructionKernels.PassThrough(ref world, info.Other, info.OtherShape, info.PassDir, d.PassThrough * info.Peak);
            world.Remove(body);
            if ((uint)body < (uint)owner.Length) owner.Ptr[body] = 0;
            float kick = d.Mass > 0f ? d.Scatter / d.Mass : 0f;
            var pieces = Pieces.Ptr + d.FirstPiece;
            var bodies = PieceBodies.Ptr + d.FirstPiece;
            bool anchor = !dyn && (d.Flags & Destructible.AnchoredFlag) != 0;
            float floor = -d.HalfExtents.y + d.HalfExtents.y * 1e-3f;
            for (int k = 0; k < d.PieceCount; k++)
            {
                ref var pc = ref pieces[k];
                var pp = pose * pc.Local;
                if (anchor && Aabb.Transform(pc.Local, world.Shapes[pc.Shape].LocalBounds).min.y <= floor && DestructionKernels.Load(info.Peak, d.Reach, M.Distance(pp.pos, info.Point)) < d.AnchorStrength)
                {
                    bodies[k] = world.AddStatic(pc.Shape, pp, d.Filter, d.Material, d.User);
                    continue;
                }
                int pb = world.AddDynamic(pc.Shape, pp, pc.Mass, d.Filter, d.Material, d.User);
                ref var m = ref world.Motions.Ptr[pb];
                var c = pp.Apply(m.CenterOfMass.pos);
                var dir = M.NormalizeSafe(c - info.Point, V3.Up);
                m.Linear = v + M.Cross(w, c - com) + dir * (kick * DestructionKernels.Load(info.Peak, d.Reach, M.Distance(c, info.Point)));
                m.Angular = w;
                bodies[k] = pb;
            }
            if ((d.Flags & Destructible.BondedFlag) != 0) Bond(ref world, d, pose, info);
            d.State = DestructibleState.Broken;
            d.Body = -1;
            d.BrokenTick = world.Tick;
            Breaks.Add(new DestructionEvent { Destructible = id, Body = body, FirstPiece = d.FirstPiece, PieceCount = d.PieceCount, Point = info.Point, Impulse = info.Peak });
        }

        void Bond(ref World world, in Destructible d, Pose pose, in Pending info)
        {
            var pieces = Pieces.Ptr + d.FirstPiece;
            var bodies = PieceBodies.Ptr + d.FirstPiece;
            var bonds = Bonds.Ptr + d.FirstBond;
            for (int b = 0; b < d.BondCount; b++)
            {
                ref var bond = ref bonds[b];
                int ba = bodies[bond.A], bb = bodies[bond.B];
                if (!world.Bodies.Ptr[ba].IsDynamic || !world.Bodies.Ptr[bb].IsDynamic) continue;
                float strength = d.BondStrength * bond.Area;
                if (DestructionKernels.Load(info.Peak, d.Reach, M.Distance(pose.Apply(bond.Point), info.Point)) >= strength) continue;
                var at = new Pose(Q.Identity, bond.Point);
                var j = Joint.Fixed(ba, pieces[bond.A].Local.Inverse() * at, bb, pieces[bond.B].Local.Inverse() * at);
                j.BreakImpulse = strength;
                world.AddJoint(j);
            }
        }

        public void RemovePieces(ref World world, int id)
        {
            ref var d = ref Items.Ptr[id];
            if (d.State != DestructibleState.Broken) return;
            var bodies = PieceBodies.Ptr + d.FirstPiece;
            for (int k = 0; k < d.PieceCount; k++)
            {
                if (bodies[k] >= 0) world.Remove(bodies[k]);
                bodies[k] = -1;
            }
        }

        public void Repair(ref World world, int id, Pose pose)
        {
            ref var d = ref Items.Ptr[id];
            if (d.State != DestructibleState.Broken) return;
            RemovePieces(ref world, id);
            d.State = DestructibleState.Intact;
            d.Damage = 0f;
            d.BrokenTick = 0;
            d.Body = Spawn(ref world, d, pose);
            SetOwner(d.Body, id + 1);
        }

        void RebuildOwner()
        {
            new Span<int>(owner.Ptr, owner.Length).Clear();
            for (int i = 0; i < Items.Length; i++)
            {
                ref var d = ref Items.Ptr[i];
                if (d.State == DestructibleState.Intact && d.Body >= 0) SetOwner(d.Body, i + 1);
            }
            ownerDirty = 0;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static long Pad(long bytes) => (bytes + 63) & ~63L;

        public readonly int SnapshotSize => (int)(Pad(sizeof(Header)) + Pad((long)Items.Length * sizeof(Destructible)) + Pad((long)PieceBodies.Length * sizeof(int)) + Pad((long)Hits.Length * sizeof(DestructionHit)));

        public readonly void Capture(byte* dst)
        {
            var h = new Header { Magic = Magic, Count = Items.Length, Pieces = Pieces.Length, Bonds = Bonds.Length, Hits = Hits.Length };
            long o = 0;
            Put(dst, ref o, &h, sizeof(Header));
            Put(dst, ref o, Items.Ptr, (long)Items.Length * sizeof(Destructible));
            Put(dst, ref o, PieceBodies.Ptr, (long)PieceBodies.Length * sizeof(int));
            Put(dst, ref o, Hits.Ptr, (long)Hits.Length * sizeof(DestructionHit));
        }

        static void Put(byte* dst, ref long o, void* src, long bytes)
        {
            if (bytes > 0) Buffer.MemoryCopy(src, dst + o, bytes, bytes);
            long e = o + Pad(bytes);
            for (long i = o + bytes; i < e; i++) dst[i] = 0;
            o = e;
        }

        public void Restore(byte* src)
        {
            var h = *(Header*)src;
            if (h.Magic != Magic) throw new ArgumentException("Not a destructibles snapshot.");
            long o = Pad(sizeof(Header));
            Items.Resize(h.Count);
            Get(src, ref o, Items.Ptr, (long)h.Count * sizeof(Destructible));
            if (h.Pieces <= Pieces.Length) Pieces.Length = h.Pieces;
            if (h.Bonds <= Bonds.Length) Bonds.Length = h.Bonds;
            PieceBodies.Resize(h.Pieces);
            Get(src, ref o, PieceBodies.Ptr, (long)h.Pieces * sizeof(int));
            Hits.Resize(h.Hits);
            Get(src, ref o, Hits.Ptr, (long)h.Hits * sizeof(DestructionHit));
            pending.Resize(h.Count);
            new Span<Pending>(pending.Ptr, pending.Length).Clear();
            touched.Clear();
            Breaks.Clear();
            ownerDirty = 1;
        }

        static void Get(byte* src, ref long o, void* dst, long bytes)
        {
            if (bytes > 0) Buffer.MemoryCopy(src + o, dst, bytes, bytes);
            o += Pad(bytes);
        }

        public readonly ulong Digest()
        {
            ulong h = PyHash.Mix(((ulong)(uint)Items.Length << 32 | (uint)PieceBodies.Length) ^ ((ulong)(uint)Hits.Length * 0x9E3779B97F4A7C15ul));
            h = PyHash.Mix(h ^ PyHash.Of((byte*)Items.Ptr, (long)Items.Length * sizeof(Destructible)));
            h = PyHash.Mix(h ^ PyHash.Of((byte*)PieceBodies.Ptr, (long)PieceBodies.Length * sizeof(int)));
            return PyHash.Mix(h ^ PyHash.Of((byte*)Hits.Ptr, (long)Hits.Length * sizeof(DestructionHit)));
        }

        public void Dispose()
        {
            Items.Dispose();
            Pieces.Dispose();
            Bonds.Dispose();
            PieceBodies.Dispose();
            Hits.Dispose();
            Breaks.Dispose();
            owner.Dispose();
            pending.Dispose();
            touched.Dispose();
        }
    }

    public static unsafe class DestructionKernels
    {
        [SkipLocalsInit]
        internal static void Gather(Body* bodies, int bodyCount, ContactEvent* events, int eventCount, DestructionHit* hits, int hitCount, int* owner, int ownerCount, Destructible* items, Destructibles.Pending* pending, ref Buf<int> touched)
        {
            for (int i = 0; i < eventCount; i++)
            {
                ref var e = ref events[i];
                if (e.IsTrigger != 0 || !(e.Impulse > 0f)) continue;
                int da = Owned(owner, ownerCount, items, e.BodyA);
                int db = Owned(owner, ownerCount, items, e.BodyB);
                if (da >= 0) Add(pending, ref touched, da, e.Impulse, e.Point, e.BodyB, (uint)e.BodyB < (uint)bodyCount ? bodies[e.BodyB].Shape : -1, e.Normal);
                if (db >= 0) Add(pending, ref touched, db, e.Impulse, e.Point, e.BodyA, (uint)e.BodyA < (uint)bodyCount ? bodies[e.BodyA].Shape : -1, -e.Normal);
            }
            for (int i = 0; i < hitCount; i++)
            {
                ref var h = ref hits[i];
                if (!(h.Impulse > 0f)) continue;
                int d = Owned(owner, ownerCount, items, h.Body);
                if (d >= 0) Add(pending, ref touched, d, h.Impulse, h.Point, -1, -1, default);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static int Owned(int* owner, int ownerCount, Destructible* items, int body)
        {
            if ((uint)body >= (uint)ownerCount) return -1;
            int d = owner[body] - 1;
            return d >= 0 && items[d].Body == body && items[d].State == DestructibleState.Intact ? d : -1;
        }

        static void Add(Destructibles.Pending* pending, ref Buf<int> touched, int d, float impulse, V3 point, int other, int otherShape, V3 dir)
        {
            ref var p = ref pending[d];
            if (p.Touched == 0)
            {
                p.Touched = 1;
                p.Other = -1;
                touched.Add(d);
            }
            p.Sum += impulse;
            if (impulse > p.Peak)
            {
                p.Peak = impulse;
                p.Point = point;
                p.Other = other;
                p.OtherShape = otherShape;
                p.PassDir = dir;
            }
        }

        public static void SortInts(int* a, int n)
        {
            for (int i = 1; i < n; i++)
            {
                int v = a[i];
                int j = i - 1;
                for (; j >= 0 && a[j] > v; j--) a[j + 1] = a[j];
                a[j + 1] = v;
            }
        }

        public static float Load(float impulse, float reach, float distance) => reach > 0f ? impulse * reach / (reach + distance) : impulse;

        public static float Falloff(in Explosion e, float d2)
        {
            if (e.Falloff == Py.Falloff.Linear)
            {
                float dist = MathF.Sqrt(d2);
                return dist <= e.InnerRadius ? 1f : M.Max(0f, 1f - (dist - e.InnerRadius) / M.Max(e.Radius - e.InnerRadius, 1e-6f));
            }
            if (e.Falloff == Py.Falloff.InverseSquare)
            {
                float r0 = M.Max(e.InnerRadius, 1e-3f);
                return d2 <= r0 * r0 ? 1f : r0 * r0 / d2;
            }
            return 1f;
        }

        internal static void PassThrough(ref World world, int body, int shape, V3 dir, float impulse)
        {
            if ((uint)body >= (uint)world.Bodies.Length) return;
            ref var b = ref world.Bodies.Ptr[body];
            if (b.Shape != shape || (b.Flags & (BodyFlags.Alive | BodyFlags.Dynamic | BodyFlags.Kinematic)) != (BodyFlags.Alive | BodyFlags.Dynamic)) return;
            ref var m = ref world.Motions.Ptr[body];
            m.Linear += dir * (impulse * m.InvMass);
        }
    }
}
