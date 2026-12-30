using System;
using System.Runtime.CompilerServices;
using System.Threading;

namespace Py
{
    [Serializable]
    public struct Push
    {
        public int Body;
        public V3 Force;
        public V3 Torque;
        public V3 Impulse;
        public V3 AngularImpulse;
        public V3 VelocityChange;
    }

    public unsafe partial struct World : IDisposable
    {
        public ShapeStore Shapes;
        public Buf<Body> Bodies;
        public Buf<Motion> Motions;
        public Buf<Aabb> Bounds;
        public Buf<Material> Materials;
        Buf<MaterialPair> materialPairs;
        public Buf<ModeSpan> Spans;
        public Buf<Push> Pushes;
        public Buf<int> StaticIds;
        public Buf<int> DynamicIds;
        public Bvh StaticTree;
        public Bvh DynamicTree;
        public V3 Gravity;
        public long Tick;
        public float FixedDelta;
        public float CollisionTolerance;
        public int SolverIterations;
        public int Substeps;
        public Buf<Joint> Joints;
        Buf<ServoSeam> servoSeams;
        public Buf<ContactEvent> Events;
        public Buf<int> Transitions;
        public Buf<WarmContact> WarmContacts;
        public Buf<TouchPair> Touching;
        public Buf<CachedManifold> ContactCache;
        public Buf<CachedGap> GapCache;
        public SolverSettings Solver;
        public Buf<ulong> MassDirty;
        public Buf<float> ForceX;
        public Buf<float> ForceY;
        public Buf<float> ForceZ;
        public Buf<float> TorqueX;
        public Buf<float> TorqueY;
        public Buf<float> TorqueZ;
        DynamicsScratch dyn;
        long spanTick;
        long spanPrev;
        long spanNext;
        byte spansClean;
        Buf<int> freeList;
        Buf<Aabb> scratchAabb;
        const int WatchLimit = 512;
        const int LayersValid = 0;
        const int WatchCount = 1;
        const int WatchStart = 2;
        Buf<int> stamps;
        ulong staticStamp;
        ulong builtStaticStamp;
        byte staticDirty;
        byte treeOpen;
        int dynamicVersion;
        int broadphaseStamp;
        int builtDynamicVersion;
        int bulletCount;
        Buf<BulletPath> bulletPaths;
        Buf<BulletHit> bulletHits;
        Buf<int> scopeRefresh;

        public static World Create(int capacity = 1024)
        {
            var w = default(World);
            capacity = capacity < 64 ? 64 : (capacity + 63) & ~63;
            w.Shapes = ShapeStore.Create();
            w.Bodies = Buf<Body>.Exact(capacity);
            w.Motions = Buf<Motion>.Exact(capacity);
            w.Bounds = Buf<Aabb>.Exact(capacity);
            w.Materials = new Buf<Material>(8);
            w.Materials.Add(Material.Default);
            w.Spans = Buf<ModeSpan>.Exact(2);
            w.Pushes = Buf<Push>.Exact(4);
            w.StaticIds = Buf<int>.Exact(capacity);
            w.DynamicIds = Buf<int>.Exact(capacity);
            w.StaticTree.Indexed = true;
            w.freeList = new Buf<int>(16);
            w.Gravity = new V3(0f, -9.81f, 0f);
            w.FixedDelta = 1f / 60f;
            w.CollisionTolerance = 0.1f;
            w.SolverIterations = 4;
            w.Substeps = 1;
            w.staticDirty = 1;
            w.dynamicVersion = 1;
            w.SyncColumns();
            return w;
        }

        public readonly int BodyCount => Bodies.Length;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly ref Body BodyRef(int id)
        {
            var state = stamps.Ptr;
            ref byte exposed = ref ((byte*)(state + WatchStart))[id];
            if (exposed == 0)
            {
                exposed = 1;
                if (Volatile.Read(ref state[LayersValid]) != 0) Interlocked.Exchange(ref state[LayersValid], 0);
            }
            return ref Bodies.Ptr[id];
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public readonly ref Motion MotionRef(int id) => ref Motions.Ptr[id];

        static ulong StaticKey(int id, in Body b)
        {
            fixed (Pose* p = &b.Pose)
            {
                uint* f = (uint*)p;
                ulong h = PyHash.Mix(((ulong)(uint)id << 32 | (uint)b.Shape) ^ PyHash.Step);
                h = PyHash.Mix(h ^ (f[0] | (ulong)f[1] << 32));
                h = PyHash.Mix(h ^ (f[2] | (ulong)f[3] << 32));
                h = PyHash.Mix(h ^ (f[4] | (ulong)f[5] << 32));
                return PyHash.Mix(h ^ f[6]);
            }
        }

        public ushort AddMaterial(in Material m)
        {
            if (Materials.Length > ushort.MaxValue) throw new InvalidOperationException("Material table is full.");
            return (ushort)Materials.Add(m);
        }

        public int AddStatic(int shape, Pose pose, Filter filter, ushort material = 0, ulong user = 0)
        {
            var b = new Body
            {
                Pose = pose,
                Shape = shape,
                Filter = filter,
                BaseFilter = filter,
                Material = material,
                Flags = BodyFlags.Alive,
                User = user
            };
            int id = Alloc(b, default);
            staticStamp ^= StaticKey(id, b);
            return id;
        }

        public int AddDynamic(int shape, Pose pose, float mass, Filter filter, ushort material = 0, ulong user = 0)
        {
            var b = new Body
            {
                Pose = pose,
                Shape = shape,
                Filter = filter,
                BaseFilter = filter,
                Material = material,
                Flags = BodyFlags.Alive | BodyFlags.Dynamic,
                User = user
            };
            int id = Alloc(b, Py.Motion.FromMass(Shapes[shape].Mass, mass));
            dynamicVersion++;
            return id;
        }

        public int AddKinematic(int shape, Pose pose, Filter filter, ushort material = 0, ulong user = 0)
        {
            var b = new Body
            {
                Pose = pose,
                Shape = shape,
                Filter = filter,
                BaseFilter = filter,
                Material = material,
                Flags = BodyFlags.Alive | BodyFlags.Dynamic | BodyFlags.Kinematic,
                User = user
            };
            int id = Alloc(b, Py.Motion.Kinematic);
            dynamicVersion++;
            return id;
        }

        int Alloc(in Body b, in Motion m)
        {
            int id;
            if (freeList.Length > 0)
            {
                id = freeList.Ptr[--freeList.Length];
                Bodies.Ptr[id] = b;
                Motions.Ptr[id] = m;
            }
            else
            {
                id = Bodies.Add(b);
                Motions.Add(m);
                Bounds.Add(default);
                if (ForceX.Length != Bodies.Capacity) SyncColumns();
            }
            if (Spans.Length > 0) spansClean = 0;
            Bounds.Ptr[id] = Aabb.Transform(b.Pose, Shapes[b.Shape].LocalBounds);
            return id;
        }

        public void Remove(int id)
        {
            ref var b = ref Bodies.Ptr[id];
            if (!b.IsAlive) return;
            WakeAround(id);
            if (Joints.Length != 0) RetireJoints(id);
            if ((Pushes.Length | Spans.Length) != 0) RetireInputs(id);
            if ((WarmContacts.Length | ContactCache.Length | GapCache.Length) != 0)
                ForgetContacts(id, ref WarmContacts, ref ContactCache, ref GapCache);
            for (int i = 0; i < Touching.Length; i++)
            {
                ref var pair = ref Touching.Ptr[i];
                if (pair.A == id || pair.B == id) pair.Retired = 1;
            }
            ForceX.Ptr[id] = ForceY.Ptr[id] = ForceZ.Ptr[id] = 0f;
            TorqueX.Ptr[id] = TorqueY.Ptr[id] = TorqueZ.Ptr[id] = 0f;
            MassDirty.Ptr[id >> 6] &= ~(1UL << (id & 63));
            if (b.IsDynamic) dynamicVersion++;
            else staticStamp ^= StaticKey(id, b);
            if ((b.Flags & BodyFlags.Bullet) != 0) bulletCount--;
            ((byte*)(stamps.Ptr + WatchStart))[id] = 0;
            b = default;
            Motions.Ptr[id] = default;
            freeList.Add(id);
            for (int i = freeList.Length - 1; i > 0 && freeList.Ptr[i] > freeList.Ptr[i - 1]; i--)
                (freeList.Ptr[i], freeList.Ptr[i - 1]) = (freeList.Ptr[i - 1], freeList.Ptr[i]);
        }

        void RetireInputs(int id)
        {
            int kept = 0;
            for (int i = 0; i < Pushes.Length; i++)
            {
                if (Pushes.Ptr[i].Body == id) continue;
                if (kept != i) Pushes.Ptr[kept] = Pushes.Ptr[i];
                kept++;
            }
            Pushes.Length = kept;
            kept = 0;
            for (int i = 0; i < Spans.Length; i++)
            {
                if (Spans.Ptr[i].Body == id) continue;
                if (kept != i) Spans.Ptr[kept] = Spans.Ptr[i];
                kept++;
            }
            if (kept != Spans.Length) spansClean = 0;
            Spans.Length = kept;
        }

        public void SetStaticPose(int id, Pose pose)
        {
            WakeAround(id);
            ref var b = ref Bodies.Ptr[id];
            if (b.IsAlive && !b.IsDynamic)
            {
                staticStamp ^= StaticKey(id, b);
                if (DynamicTree.Nodes.Length > 0 && !b.Pose.Equals(pose))
                    WakeOverlapping(Aabb.Transform(pose, Shapes[b.Shape].LocalBounds));
                b.Pose = pose;
                staticStamp ^= StaticKey(id, b);
            }
            else b.Pose = pose;
        }

        public void SetMass(int id, float mass)
        {
            ref var b = ref Bodies.Ptr[id];
            var fresh = Py.Motion.FromMass(Shapes[b.Shape].Mass, mass);
            ref var m = ref Motions.Ptr[id];
            m.InvMass = fresh.InvMass;
            m.InvInertia = fresh.InvInertia;
        }

        public void AddPush(in Push push) => Pushes.Add(push);

        public void AddSpan(in ModeSpan span)
        {
            Spans.Add(span);
            spansClean = 0;
        }

        public void MarkSpansDirty() => spansClean = 0;

        public void ApplySpans(long tick)
        {
            if (spansClean != 0 && (tick >= spanTick ? tick < spanNext : tick >= spanPrev)) return;
            stamps.Ptr[LayersValid] = 0;
            WorldKernels.ApplySpans(Bodies.Ptr, Bodies.Length, Spans.Ptr, Spans.Length, tick, out spanPrev, out spanNext);
            spanTick = tick;
            spansClean = 1;
        }

        public void PruneSpans(long beforeTick)
        {
            int w = 0;
            for (int i = 0; i < Spans.Length; i++)
                if (Spans.Ptr[i].EndTick > beforeTick)
                    Spans.Ptr[w++] = Spans.Ptr[i];
            if (w != Spans.Length) spansClean = 0;
            Spans.Length = w;
        }

        public void UpdateBroadphase()
        {
            UpdateStaticBroadphase();
            UpdateBounds(0, Bodies.Length);
            FinishBroadphase();
        }

        public void UpdateStaticBroadphase()
        {
            if (staticDirty == 0 && builtStaticStamp == staticStamp) return;
            staticDirty = 1;
            int n = Bodies.Length;
            var bodies = Bodies.Ptr;
            StaticIds.Clear();
            scratchAabb.Clear();
            ulong stamp = 0;
            for (int i = 0; i < n; i++)
            {
                if (!bodies[i].IsAlive || bodies[i].IsDynamic) continue;
                var bb = Aabb.Transform(bodies[i].Pose, Shapes[bodies[i].Shape].LocalBounds);
                Bounds.Ptr[i] = bb;
                StaticIds.Add(i);
                scratchAabb.Add(bb);
                stamp ^= StaticKey(i, bodies[i]);
            }
            StaticTree.Build(scratchAabb.Ptr, StaticIds.Ptr, StaticIds.Length);
            builtStaticStamp = staticStamp = stamp;
            staticDirty = 0;
        }

        public readonly void UpdateBounds(int start, int end) => Broadphase.DynamicBounds(Bodies.Ptr, Shapes.Shapes.Ptr, Bounds.Ptr, start, end);

        public void FinishBroadphase() => FinishBroadphase(0);

        public void FinishBroadphase(int pieces)
        {
            if (RefitBroadphase(pieces)) RebuildDynamicTree();
        }

        public bool RefitBroadphase(int pieces)
        {
            if (builtDynamicVersion != dynamicVersion) return true;
            if (pieces > 0 && DynamicTree.IsPlanned(pieces)) DynamicTree.FinishRefit(Bounds.Ptr);
            else DynamicTree.Refit(Bounds.Ptr);
            broadphaseStamp++;
            bool rebuild = DynamicTree.Cost > DynamicTree.BuiltCost * RebuildRatio + 1e-3f;
            if (!rebuild) RefreshLayers();
            return rebuild;
        }

        internal void RefreshLayers()
        {
            var state = stamps.Ptr;
            if (!DynamicTree.Layered)
            {
                state[LayersValid] = 0;
                return;
            }
            var exposed = (byte*)(state + WatchStart);
            int limit = Math.Min(DynamicIds.Length, WatchLimit);
            var checks = DynamicTree.PrepareLayers(limit);
            int count = 0;
            for (int first = 0; first < Bodies.Length; first += 8)
            {
                if (*(ulong*)(exposed + first) == 0) continue;
                for (int id = first; id < first + 8; id++)
                {
                    if (exposed[id] == 0) continue;
                    ref var body = ref Bodies.Ptr[id];
                    if (!body.IsAlive || !body.IsDynamic) continue;
                    if (count < limit)
                    {
                        checks[count].Body = id;
                        checks[count].Filter = body.Filter;
                    }
                    count++;
                }
            }
            if (count > limit && limit < WatchLimit)
            {
                state[LayersValid] = 0;
                return;
            }
            state[WatchCount] = count;
            if (count > limit && count * 2 >= DynamicIds.Length) DynamicTree.OpenLayers();
            else DynamicTree.RefreshLayers(Bodies.Ptr, count > limit ? exposed : null);
            state[LayersValid] = 1;
        }

        internal readonly int WatchedDynamics => stamps.Ptr[WatchCount];

        readonly bool CurrentLayers => DynamicTree.LayersReady && stamps.Ptr[LayersValid] != 0 && builtDynamicVersion == dynamicVersion;

        internal readonly bool LayeredRaysReady => CurrentLayers && (WatchedDynamics != 1 || FiltersMatch(1));

        internal readonly bool UseRayLayers => CanPruneRays(WatchLimit);

        readonly bool CanPruneRays(int rays)
        {
            if (!CurrentLayers) return false;
            int count = WatchedDynamics;
            if (count == 0) return true;
            if (count > WatchLimit) return count * 2 < DynamicIds.Length;
            return ((uint)(count - 1) / 8 < (uint)rays) && FiltersMatch(count);
        }

        readonly bool FiltersMatch(int count)
        {
            var checks = DynamicTree.LayerChecks;
            for (int i = 0; i < count; i++)
                if (!checks[i].Filter.Equals(Bodies.Ptr[checks[i].Body].Filter)) return false;
            return true;
        }

        public int PlanRebuild(int target)
        {
            treeOpen = 1;
            GatherDynamicIds();
            return DynamicTree.PlanBuild(Bounds.Ptr, DynamicIds.Ptr, DynamicIds.Length, target);
        }

        public readonly void RebuildPiece(int piece) => DynamicTree.BuildPiece(piece);

        public int ContinueRebuild() => DynamicTree.ContinueBuild();

        public void FinishRebuild()
        {
            if (!DynamicTree.BuildOpen)
            {
                RebuildDynamicTree();
                return;
            }
            DynamicTree.FinishBuild();
            treeOpen = 0;
            builtDynamicVersion = dynamicVersion;
            broadphaseStamp++;
            RefreshLayers();
        }

        public int PlanRefit(int target) => builtDynamicVersion != dynamicVersion ? 0 : DynamicTree.PlanRefit(target);

        public readonly void RefitPiece(int piece) => DynamicTree.RefitPiece(Bounds.Ptr, piece);

        public readonly int BroadphaseStamp => broadphaseStamp;

        public readonly ulong StaticTreeStamp => builtStaticStamp;

        public void RebuildBroadphase()
        {
            staticDirty = 1;
            UpdateStaticBroadphase();
            UpdateBounds(0, Bodies.Length);
            RebuildDynamicTree();
        }

        const float RebuildRatio = 1.2f;

        void GatherDynamicIds()
        {
            int n = Bodies.Length;
            var bodies = Bodies.Ptr;
            DynamicIds.Clear();
            for (int i = 0; i < n; i++)
                if ((bodies[i].Flags & (BodyFlags.Alive | BodyFlags.Dynamic)) == (BodyFlags.Alive | BodyFlags.Dynamic)) DynamicIds.Add(i);
        }

        void RebuildDynamicTree()
        {
            treeOpen = 1;
            GatherDynamicIds();
            DynamicTree.BuildIndexed(Bounds.Ptr, DynamicIds.Ptr, DynamicIds.Length);
            treeOpen = 0;
            builtDynamicVersion = dynamicVersion;
            broadphaseStamp++;
            RefreshLayers();
        }

        public void Dispose()
        {
            Shapes.Dispose();
            Bodies.Dispose();
            stamps.Dispose();
            Motions.Dispose();
            Bounds.Dispose();
            Materials.Dispose();
            materialPairs.Dispose();
            Spans.Dispose();
            Pushes.Dispose();
            StaticIds.Dispose();
            DynamicIds.Dispose();
            StaticTree.Dispose();
            DynamicTree.Dispose();
            freeList.Dispose();
            scratchAabb.Dispose();
            MassDirty.Dispose();
            ForceX.Dispose();
            ForceY.Dispose();
            ForceZ.Dispose();
            TorqueX.Dispose();
            TorqueY.Dispose();
            TorqueZ.Dispose();
            bulletPaths.Dispose();
            bulletHits.Dispose();
            scopeRefresh.Dispose();
            DisposeDynamics();
        }
    }
}
