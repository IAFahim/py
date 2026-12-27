using System;
using System.Threading;
using System.Runtime.CompilerServices;

namespace Py.Character
{
    public unsafe partial struct CharacterSystem : IDisposable
    {
        public Buf<CharacterState> States;
        public Buf<CharacterProperties> Props;
        public Buf<int> Bodies;
        public Buf<CharacterCollider> Colliders;
        public Buf<StoredCharacterData> Stored;
        public Buf<CharacterRestState> RestStates;
        public Buf<CharacterLod> Lods;
        public Buf<StatefulHit> Stateful;
        public Buf<int> StatefulCounts;
        public Buf<int> PlatformBodies;
        public Buf<TrackedTransform> Platforms;
        public Buf<DeferredRange> DeferredRanges;
        public int StatefulCapacity;
        public DynamicGrid Neighbors;
        public Buf<StaticRegion> StaticRegions;
        public Buf<int> StaticRegionIds;
        public int StaticEpoch;
        public CharacterRest Rest;
        public bool PlanarGround;
        bool selectionsEnabled;
        public ulong StaticKey;
        public Aabb* StaticSource;
        public const int StaticRegionCapacity = 8;
        public const int MaxUpdateEvery = 64;
        internal Buf<CapsuleSelection> Capsules;
        Buf<int> writerUsed;
        Buf<int> characterOfBody;
        Buf<int> platformOfBody;

        public static CharacterSystem Create(int capacity = 64, int statefulCapacity = 8)
        {
            var s = default(CharacterSystem);
            s.States = new Buf<CharacterState>(capacity);
            s.Props = new Buf<CharacterProperties>(capacity);
            s.Bodies = new Buf<int>(capacity);
            s.Colliders = new Buf<CharacterCollider>(capacity);
            s.Stored = new Buf<StoredCharacterData>(capacity);
            s.RestStates = new Buf<CharacterRestState>(capacity);
            s.Stateful = new Buf<StatefulHit>(M.Max(1, capacity * statefulCapacity));
            s.StatefulCounts = new Buf<int>(capacity);
            s.PlatformBodies = new Buf<int>(16);
            s.Platforms = new Buf<TrackedTransform>(16);
            s.DeferredRanges = new Buf<DeferredRange>(capacity);
            s.StatefulCapacity = statefulCapacity;
            s.characterOfBody = new Buf<int>(capacity);
            s.platformOfBody = new Buf<int>(capacity);
            s.Neighbors = DynamicGrid.Create(capacity);
            s.StaticRegions = new Buf<StaticRegion>(capacity);
            s.StaticRegionIds = new Buf<int>(M.Max(1, capacity * StaticRegionCapacity));
            s.Capsules = new Buf<CapsuleSelection>(capacity);
            s.InitializeWriterFlag();
            s.StaticEpoch = 1;
            s.Rest = CharacterRest.Default;
            return s;
        }

        public readonly int Count => States.Length;

        public int Add(ref World world, int shape, Pose pose, Filter filter, in CharacterProperties props, ushort material = 0, ulong user = 0)
        {
            int body = world.AddKinematic(shape, pose, filter, material, user);
            world.BodyRef(body).Flags |= BodyFlags.Character;
            return Attach(world, body, props);
        }

        public int Attach(in World world, int body, in CharacterProperties props)
        {
            EnsureMaps(world);
            ref var wb = ref world.Bodies.Ptr[body];
            int i = AddEntry(body, wb.Pose, new CharacterCollider { Shape = wb.Shape, Filter = wb.Filter }, props);
            characterOfBody.Ptr[body] = i;
            return i;
        }

        public int Attach(int body, Pose pose, in CharacterCollider collider, in CharacterProperties props)
        {
            GrowMaps(body + 1);
            int i = AddEntry(body, pose, collider, props);
            characterOfBody.Ptr[body] = i;
            return i;
        }

        public void Rebind(int index, int body)
        {
            GrowMaps(body + 1);
            int old = Bodies.Ptr[index];
            if ((uint)old < (uint)characterOfBody.Length && characterOfBody.Ptr[old] == index) characterOfBody.Ptr[old] = CharacterConstants.None;
            Bodies.Ptr[index] = body;
            characterOfBody.Ptr[body] = index;
        }

        void GrowMaps(int n)
        {
            while (characterOfBody.Length < n) characterOfBody.Add(CharacterConstants.None);
            while (platformOfBody.Length < n) platformOfBody.Add(CharacterConstants.None);
        }

        int AddEntry(int body, in Pose pose, in CharacterCollider collider, in CharacterProperties props)
        {
            if (!writerUsed.IsCreated) InitializeWriterFlag();
            int i = States.Add(CharacterState.At(pose));
            Props.Add(props);
            Bodies.Add(body);
            Colliders.Add(collider);
            Stored.Add(default);
            RestStates.Add(default);
            if (Lods.Length != 0) Lods.Add(default);
            Capsules.Add(new CapsuleSelection { Original = collider.Shape + 1 });
            StatefulCounts.Add(0);
            DeferredRanges.Add(default);
            for (int k = 0; k < StatefulCapacity; k++) Stateful.Add(default);
            StaticRegions.Add(default);
            StaticRegionIds.Resize(StaticRegions.Length * StaticRegionCapacity);
            return i;
        }

        public void Remove(int index)
        {
            int last = States.Length - 1;
            characterOfBody.Ptr[Bodies.Ptr[index]] = CharacterConstants.None;
            if (index != last)
            {
                States.Ptr[index] = States.Ptr[last];
                Props.Ptr[index] = Props.Ptr[last];
                Bodies.Ptr[index] = Bodies.Ptr[last];
                Colliders.Ptr[index] = Colliders.Ptr[last];
                Stored.Ptr[index] = Stored.Ptr[last];
                RestStates.Ptr[index] = RestStates.Ptr[last];
                if (Lods.Length != 0) Lods.Ptr[index] = Lods.Ptr[last];
                StatefulCounts.Ptr[index] = StatefulCounts.Ptr[last];
                DeferredRanges.Ptr[index] = DeferredRanges.Ptr[last];
                for (int k = 0; k < StatefulCapacity; k++)
                    Stateful.Ptr[index * StatefulCapacity + k] = Stateful.Ptr[last * StatefulCapacity + k];
                StaticRegions.Ptr[index] = StaticRegions.Ptr[last];
                for (int k = 0; k < StaticRegionCapacity; k++)
                    StaticRegionIds.Ptr[index * StaticRegionCapacity + k] = StaticRegionIds.Ptr[last * StaticRegionCapacity + k];
                characterOfBody.Ptr[Bodies.Ptr[index]] = index;
            }
            Capsules.RemoveAtSwapBack(index);
            if (last == 0)
            {
                selectionsEnabled = false;
                writerUsed.Ptr[0] = 0;
            }
            States.Length = last;
            Props.Length = last;
            Bodies.Length = last;
            Colliders.Length = last;
            Stored.Length = last;
            RestStates.Length = last;
            if (Lods.Length != 0) Lods.Length = last;
            StatefulCounts.Length = last;
            DeferredRanges.Length = last;
            Stateful.Length = last * StatefulCapacity;
            StaticRegions.Length = last;
            StaticRegionIds.Length = last * StaticRegionCapacity;
        }

        public void EnsureMaps(in World world)
        {
            if (BeginMaps(world)) Neighbors.FinishBuild(world);
        }

        public bool BeginMaps(in World world)
        {
            GrowMaps(world.Bodies.Length);
            if (StaticKey != world.StaticTreeStamp || StaticSource != world.Bounds.Ptr)
            {
                StaticKey = world.StaticTreeStamp;
                StaticSource = world.Bounds.Ptr;
                StaticEpoch++;
            }
            if (world.BroadphaseStamp == 0 || Neighbors.IsCurrent(world)) return false;
            Neighbors.BeginBuild(world);
            return true;
        }

        public void SetUpdateEvery(int index, int every)
        {
            every = every < 1 ? 1 : every > MaxUpdateEvery ? MaxUpdateEvery : every;
            if (Lods.Length != States.Length)
            {
                if (every == 1) return;
                Lods.Resize(States.Length);
            }
            ref var l = ref Lods.Ptr[index];
            if (l.Interval == every) return;
            l.Every = (byte)every;
            l.Target = (byte)(1 + (uint)Bodies.Ptr[index] % (uint)every);
        }

        public readonly int UpdateEvery(int index) => Lods.Length == 0 ? 1 : Lods.Ptr[index].Interval;

        public readonly int CharacterOf(int body) => (uint)body < (uint)characterOfBody.Length ? characterOfBody.Ptr[body] : CharacterConstants.None;

        public readonly int PlatformOf(int body) => (uint)body < (uint)platformOfBody.Length ? platformOfBody.Ptr[body] : CharacterConstants.None;

        public void AddPlatform(in World world, int body)
        {
            EnsureMaps(world);
            if (platformOfBody.Ptr[body] >= 0) return;
            platformOfBody.Ptr[body] = PlatformBodies.Add(body);
            Platforms.Add(TrackedTransform.At(world.Bodies.Ptr[body].Pose));
        }

        public void AddPlatform(int body, Pose pose)
        {
            GrowMaps(body + 1);
            if (platformOfBody.Ptr[body] >= 0) return;
            platformOfBody.Ptr[body] = PlatformBodies.Add(body);
            Platforms.Add(TrackedTransform.At(pose));
        }

        public void RemovePlatform(int body)
        {
            int p = PlatformOf(body);
            if (p < 0) return;
            int last = PlatformBodies.Length - 1;
            platformOfBody.Ptr[body] = CharacterConstants.None;
            if (p != last)
            {
                PlatformBodies.Ptr[p] = PlatformBodies.Ptr[last];
                Platforms.Ptr[p] = Platforms.Ptr[last];
                platformOfBody.Ptr[PlatformBodies.Ptr[p]] = p;
            }
            PlatformBodies.Length = last;
            Platforms.Length = last;
        }

        public void ReleaseBodyReferences(int body) => ReleaseBodyReferences(body, default);

        public void ReleaseBodyReferences(ReadOnlySpan<byte> retiredByBody) => ReleaseBodyReferences(CharacterConstants.None, retiredByBody);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        internal static bool Released(int id, int body, ReadOnlySpan<byte> retiredByBody) =>
            id >= 0 && (id == body || ((uint)id < (uint)retiredByBody.Length && retiredByBody[id] != 0));

        internal void ReleaseBodyReferences(int body, ReadOnlySpan<byte> retiredByBody)
        {
            if (body >= 0) RemovePlatform(body);
            else
            {
                if (retiredByBody.IsEmpty) return;
                for (int p = PlatformBodies.Length - 1; p >= 0; p--)
                {
                    int id = PlatformBodies.Ptr[p];
                    if (Released(id, body, retiredByBody)) RemovePlatform(id);
                }
            }
            for (int i = 0; i < States.Length; i++)
            {
                ref var b = ref States.Ptr[i];
                if (Released(b.Parent, body, retiredByBody))
                {
                    b.RelativeVelocity += b.ParentVelocity;
                    b.ParentVelocity = default;
                    b.Parent = CharacterConstants.None;
                    b.ParentLocalAnchorPoint = default;
                    b.RotationFromParent = Q.Identity;
                }
                if (Released(b.PreviousParent, body, retiredByBody)) b.PreviousParent = CharacterConstants.None;
                if (Released(b.GroundHit.Body, body, retiredByBody))
                {
                    b.IsGrounded = false;
                    b.WasGroundedBeforeCharacterUpdate = false;
                    b.GroundHit = BasicHit.None;
                    RestStates.Ptr[i] = default;
                }
                int count = StatefulCounts.Ptr[i];
                var hits = Stateful.Ptr + (long)i * StatefulCapacity;
                int kept = 0;
                for (int j = 0; j < count; j++)
                {
                    if (Released(hits[j].Hit.Hit.Body, body, retiredByBody)) continue;
                    if (j != kept) hits[kept] = hits[j];
                    kept++;
                }
                if (kept == count) continue;
                StatefulCounts.Ptr[i] = kept;
                for (int j = kept; j < count; j++) hits[j] = default;
            }
        }

        public readonly bool HasTrackedTransform(in World world, int body)
        {
            if (PlatformOf(body) < 0) return false;
            return world.Bodies.Ptr[body].IsAlive;
        }

        public readonly TrackedTransform Tracked(int body) => Platforms.Ptr[platformOfBody.Ptr[body]];

        public void UpdatePlatforms(in World world)
        {
            for (int i = 0; i < PlatformBodies.Length; i++)
            {
                ref var t = ref Platforms.Ptr[i];
                t.Previous = t.Current;
                t.Current = world.Bodies.Ptr[PlatformBodies.Ptr[i]].Pose;
            }
        }

        public void UpdatePlatforms<W>(ref W world) where W : struct, ICharacterWorld
        {
            for (int i = 0; i < PlatformBodies.Length; i++)
            {
                ref var t = ref Platforms.Ptr[i];
                t.Previous = t.Current;
                if (world.BodyPose(PlatformBodies.Ptr[i], out var pose)) t.Current = pose;
            }
        }

        public void StoreCharacterData() => StoreCharacterData(0, States.Length);

        public void StoreCharacterData(int start, int end)
        {
            for (int i = start; i < end; i++)
            {
                ref var st = ref States.Ptr[i];
                ref var p = ref Props.Ptr[i];
                ref var d = ref Stored.Ptr[i];
                d.SimulateDynamicBody = p.SimulateDynamicBody;
                d.Mass = p.Mass;
                d.RelativeVelocity = st.RelativeVelocity;
                d.ParentVelocity = st.ParentVelocity;
            }
        }

        public void BeginTick(in World world)
        {
            EnsureMaps(world);
            BeginRange(0, States.Length);
        }

        public void BeginTick() => BeginRange(0, States.Length);

        public void BeginRange(int start, int end)
        {
            StoreCharacterData(start, end);
            new Span<DeferredRange>(DeferredRanges.Ptr + start, end - start).Clear();
        }

        public CharacterStep StepFor(World* world, CharacterSystem* self, CharacterContext* ctx, int index, float dt)
        {
            int body = self->Bodies.Ptr[index];
            ref var wb = ref world->Bodies.Ptr[body];
            return new CharacterStep
            {
                World = world,
                System = self,
                Context = ctx,
                State = self->States.Ptr + index,
                Props = self->Props.Ptr + index,
                Materials = world->Materials.Ptr,
                MaterialCount = world->Materials.Length,
                Index = index,
                Self = body,
                SelfShape = wb.Shape,
                SelfFilter = wb.Filter,
                Dt = dt,
                TickDt = dt
            };
        }

        public CharacterStep StepFor(CharacterSystem* self, CharacterContext* ctx, in Buf<Material> materials, int index, float dt)
        {
            ref var c = ref self->Colliders.Ptr[index];
            return new CharacterStep
            {
                World = null,
                System = self,
                Context = ctx,
                State = self->States.Ptr + index,
                Props = self->Props.Ptr + index,
                Materials = materials.Ptr,
                MaterialCount = materials.Length,
                Index = index,
                Self = self->Bodies.Ptr[index],
                SelfShape = c.Shape,
                SelfFilter = c.Filter,
                Dt = dt,
                TickDt = dt
            };
        }

        public void UpdateRange<R>(ref World world, ref R rules, ref CharacterContext ctx, int start, int end, float dt) where R : struct, ICharacterRules
        {
            fixed (World* w = &world)
            fixed (CharacterSystem* self = &this)
            {
                var env = new PyCharacterWorld(w, self);
                UpdateRange(ref world, ref rules, ref env, ref ctx, start, end, dt);
            }
        }

        public void UpdateRange<R, W>(ref World world, ref R rules, ref W env, ref CharacterContext ctx, int start, int end, float dt) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            fixed (World* w = &world)
            fixed (CharacterSystem* self = &this)
            fixed (CharacterContext* c = &ctx)
            {
                for (int i = start; i < end; i++)
                {
                    var s = StepFor(w, self, c, i, dt);
                    CharacterUpdate.UpdateCharacter(ref rules, ref env, ref s);
                }
            }
        }

        public void UpdateRange<R, W>(ref R rules, ref W env, ref CharacterContext ctx, in Buf<Material> materials, int start, int end, float dt) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            fixed (CharacterSystem* self = &this)
            fixed (CharacterContext* c = &ctx)
            {
                for (int i = start; i < end; i++)
                {
                    var s = StepFor(self, c, materials, i, dt);
                    CharacterUpdate.UpdateCharacter(ref rules, ref env, ref s);
                }
            }
        }

        public void ApplyDeferredOrdered<B>(ref B bodies, CharacterContext* contexts, int contextCount) where B : struct, IBodyWriter
        {
            for (int i = 0; i < DeferredRanges.Length; i++)
            {
                var r = DeferredRanges.Ptr[i];
                if (r.Count == 0 || (uint)r.Context >= (uint)contextCount) continue;
                var list = contexts[r.Context].Deferred.Ptr;
                for (int k = 0; k < r.Count; k++)
                {
                    ref var imp = ref list[r.Start + k];
                    int ci = CharacterOf(imp.Body);
                    if (ci >= 0) ApplyCharacter(ci, imp);
                    else bodies.ApplyImpulse(imp);
                }
                DeferredRanges.Ptr[i] = default;
            }
            for (int c = 0; c < contextCount; c++) contexts[c].ClearDeferred();
        }

        public readonly void WriteBack<B>(ref B bodies, int start, int end) where B : struct, IBodyWriter
        {
            for (int i = start; i < end; i++) bodies.SetPose(Bodies.Ptr[i], States.Ptr[i].Pose);
        }

        public void Tick<R, W, B>(ref R rules, ref W env, ref B bodies, ref CharacterContext ctx, in Buf<Material> materials, float dt) where R : struct, ICharacterRules where W : struct, ICharacterWorld where B : struct, IBodyWriter
        {
            BeginTick();
            UpdateRange(ref rules, ref env, ref ctx, materials, 0, States.Length, dt);
            fixed (CharacterContext* c = &ctx) ApplyDeferredOrdered(ref bodies, c, 1);
            WriteBack(ref bodies, 0, States.Length);
        }

        public void ApplyDeferred(ref World world, ref CharacterContext ctx)
        {
            for (int i = 0; i < ctx.Deferred.Length; i++) Apply(ref world, ctx.Deferred.Ptr[i]);
            ctx.ClearDeferred();
        }

        public void ApplyDeferredOrdered(ref World world, CharacterContext* contexts, int contextCount)
        {
            for (int i = 0; i < DeferredRanges.Length; i++)
            {
                var r = DeferredRanges.Ptr[i];
                if (r.Count == 0 || (uint)r.Context >= (uint)contextCount) continue;
                var list = contexts[r.Context].Deferred.Ptr;
                for (int k = 0; k < r.Count; k++) Apply(ref world, list[r.Start + k]);
                DeferredRanges.Ptr[i] = default;
            }
            for (int c = 0; c < contextCount; c++) contexts[c].ClearDeferred();
        }

        public readonly void ApplyDeferredRange(ref World world, CharacterContext* contexts, int contextCount, int start, int end, bool bodies)
        {
            var ranges = DeferredRanges.Ptr;
            int n = DeferredRanges.Length;
            for (int i = 0; i < n; i++)
            {
                var r = ranges[i];
                if (r.Count == 0 || (uint)r.Context >= (uint)contextCount) continue;
                var list = contexts[r.Context].Deferred.Ptr + r.Start;
                for (int k = 0; k < r.Count; k++)
                {
                    int ci = CharacterOf(list[k].Body);
                    if (ci >= 0)
                    {
                        if (ci >= start && ci < end) ApplyCharacter(ci, list[k]);
                    }
                    else if (bodies) ApplyBody(ref world, list[k]);
                }
            }
        }

        public void FinishDeferred(CharacterContext* contexts, int contextCount)
        {
            bool any = false;
            for (int c = 0; c < contextCount; c++)
            {
                any |= contexts[c].Deferred.Length != 0;
                contexts[c].ClearDeferred();
            }
            if (any) new Span<DeferredRange>(DeferredRanges.Ptr, DeferredRanges.Length).Clear();
        }

        void Apply(ref World world, in DeferredImpulse imp)
        {
            int ci = CharacterOf(imp.Body);
            if (ci >= 0) ApplyCharacter(ci, imp);
            else ApplyBody(ref world, imp);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        readonly void ApplyCharacter(int ci, in DeferredImpulse imp)
        {
            if (Stored.Ptr[ci].SimulateDynamicBody) States.Ptr[ci].RelativeVelocity += imp.LinearVelocityChange;
            if (imp.Displacement.x != 0f || imp.Displacement.y != 0f || imp.Displacement.z != 0f) States.Ptr[ci].Pose.pos += imp.Displacement;
        }

        internal static void ApplyBody(ref World world, in DeferredImpulse imp)
        {
            bool moved = imp.Displacement.x != 0f || imp.Displacement.y != 0f || imp.Displacement.z != 0f;
            if (BodyMath.HasVelocityAndMass(world, imp.Body))
            {
                world.Wake(imp.Body);
                ref var m = ref world.Motions.Ptr[imp.Body];
                m.Linear += imp.LinearVelocityChange;
                m.Angular += imp.AngularVelocityChange;
            }
            if (moved && (uint)imp.Body < (uint)world.Bodies.Length)
            {
                world.Wake(imp.Body);
                world.Bodies.Ptr[imp.Body].Pose.pos += imp.Displacement;
            }
        }

        public void WriteBack(ref World world) => WriteBack(ref world, 0, States.Length);

        public void WriteBack(ref World world, int start, int end)
        {
            var bodies = world.Bodies.Ptr;
            for (int i = start; i < end; i++)
                bodies[Bodies.Ptr[i]].Pose = States.Ptr[i].Pose;
        }

        public void Tick<R>(ref World world, ref R rules, ref CharacterContext ctx, float dt) where R : struct, ICharacterRules
        {
            BeginTick(world);
            UpdateRange(ref world, ref rules, ref ctx, 0, States.Length, dt);
            fixed (CharacterContext* c = &ctx) ApplyDeferredOrdered(ref world, c, 1);
            WriteBack(ref world);
        }

        public readonly int StatefulCount(int index) => StatefulCounts.Ptr[index];

        public readonly ref StatefulHit StatefulAt(int index, int i) => ref Stateful.Ptr[index * StatefulCapacity + i];

        internal struct CapsuleSelection
        {
            internal int Original;
            internal int Stance;
        }

        const float FloatSpacingAtOne = 1f / 8388608f;

        struct CapsuleBlocker : ICollector<DistanceHit>
        {
            internal Buf<Material> Materials;
            internal V3 Up;
            internal float FootTolerance;
            internal Buf<Aabb> Bounds;
            internal float BottomY;
            internal DistanceHit Obstacle;
            public bool EarlyOutOnFirstHit => true;
            public float MaxFraction => 0f;
            public int Count { get; private set; }

            internal void Retry(float bottomY)
            {
                BottomY = bottomY;
                Count = 0;
            }

            public bool Add(in DistanceHit hit)
            {
                if (hit.Distance >= -0.000001f || (hit.Material < Materials.Length && !BodyMath.IsCollidable(Materials.Ptr[hit.Material]))) return false;
                if (M.Dot(hit.Normal, Up) >= 0.99999f)
                {
                    if (hit.Distance >= -FootTolerance) return false;
                    if (Up.Equals(V3.Up) && BottomY >= Bounds.Ptr[hit.Body].max.y) return false;
                }
                Obstacle = hit;
                Count = 1;
                return true;
            }
        }

        static bool Upright(in Shape shape) =>
            shape.Type == ShapeType.Capsule && shape.Radius > 0f && shape.A.x == 0f && shape.A.z == 0f &&
            shape.B.x == 0f && shape.B.z == 0f && shape.B.y >= shape.A.y &&
            System.MathF.Abs(shape.A.y - shape.Radius) <= M.Max(0.000001f, M.Min(0.001f, shape.B.y * (0.5f * FloatSpacingAtOne))) &&
            shape.B.y + shape.Radius <= float.MaxValue;

        void InitializeWriterFlag()
        {
            writerUsed = Buf<int>.Exact(1);
            writerUsed.Add(0);
        }

        internal readonly bool WriterUsed => writerUsed.IsCreated && Volatile.Read(ref writerUsed.Ptr[0]) != 0;

        internal readonly void MarkWriterUsed()
        {
            if (!WriterUsed) Interlocked.Exchange(ref writerUsed.Ptr[0], 1);
        }

        public readonly bool HasCapsuleSelections => selectionsEnabled;

        public readonly int CapsuleOverride(int body)
        {
            int i = CharacterOf(body);
            return (uint)i < (uint)Capsules.Length && Capsules.Ptr[i].Stance != 0 ? Colliders.Ptr[i].Shape : CharacterConstants.None;
        }

        public readonly ulong CapsuleDigest()
        {
            if (!selectionsEnabled) return 0;
            ulong hash = 0;
            for (int i = 0; i < Capsules.Length; i++)
            {
                var selection = Capsules.Ptr[i];
                if (selection.Stance == 0) continue;
                hash = (hash ^ (uint)Bodies.Ptr[i]) * PyHash.Step;
                hash = (hash ^ (uint)Colliders.Ptr[i].Shape) * PyHash.Step;
                hash = (hash ^ ((ulong)(uint)selection.Original << 32 | (uint)selection.Stance)) * PyHash.Step;
            }
            return hash;
        }

        public readonly int StandShapeOf(int index)
        {
            if ((uint)index >= (uint)Count) return CharacterConstants.None;
            int original = Capsules.Ptr[index].Original;
            return original == 0 ? Colliders.Ptr[index].Shape : original - 1;
        }

        public readonly int ResolveStance(int index, int shape)
        {
            if ((uint)index >= (uint)Count || shape < 0) return CharacterConstants.None;
            if (!selectionsEnabled) return shape;
            ref var selection = ref Capsules.Ptr[index];
            if (selection.Stance == 0)
            {
                Colliders.Ptr[index].Shape = shape;
                return shape;
            }
            selection.Stance = shape + 1;
            return Colliders.Ptr[index].Shape;
        }

        public bool TrySetCapsule(ref World world, int body, int shape)
        {
            int i = CharacterOf(body);
            if ((uint)i >= (uint)Count || (uint)body >= (uint)world.Bodies.Length || Bodies.Ptr[i] != body) return false;
            ref var actor = ref world.Bodies.Ptr[body];
            if (!actor.IsAlive || !actor.IsDynamic) return false;
            var selection = Capsules.Ptr[i];
            bool clear = shape == CharacterConstants.None;
            if (clear && selection.Stance == 0) return true;
            int target = clear ? selection.Stance - 1 : shape;
            int current = actor.Shape;
            int original = StandShapeOf(i);
            int count = world.Shapes.Shapes.Length;
            if ((uint)target >= (uint)count || (uint)current >= (uint)count || (uint)original >= (uint)count) return false;
            ref var before = ref world.Shapes.Shapes.Ptr[current];
            ref var after = ref world.Shapes.Shapes.Ptr[target];
            if (!Upright(before) || !Upright(after) || !Upright(world.Shapes.Shapes.Ptr[original])) return false;
            if (current == target && !clear && selection.Stance != 0) return true;
            if (current != target)
            {
                if (after.Radius > before.Radius || after.B.y + after.Radius > before.B.y + before.Radius)
                {
                    ref var state = ref States.Ptr[i];
                    var pose = state.Pose;
                    if (state.Parent >= 0 && HasTrackedTransform(world, state.Parent))
                    {
                        var parent = world.Bodies.Ptr[state.Parent].Pose;
                        pose.pos += parent.Apply(state.ParentLocalAnchorPoint) - state.GroundHit.Position;
                    }
                    var up = pose.rot * V3.Up;
                    float elevation = System.MathF.Abs(M.Dot(pose.pos, up));
                    var input = new DistanceInput(target, pose, 0f, actor.Filter, body);
                    var blocker = new CapsuleBlocker
                    {
                        Materials = world.Materials,
                        Up = up,
                        Bounds = world.Bounds,
                        BottomY = pose.pos.y + after.LocalBounds.min.y,
                        FootTolerance = M.Min(0.001f, M.Max(elevation, after.B.y) * FloatSpacingAtOne)
                    };
                    if (world.Distance(input, ref blocker))
                    {
                        var hit = blocker.Obstacle;
                        float slope = M.Dot(hit.Normal, up);
                        float growth = after.Radius - before.Radius;
                        if (!state.IsGrounded || state.GroundHit.Body != hit.Body || growth <= 0f ||
                            slope < M.Max(0.5f, Props.Ptr[i].MaxGroundedSlopeDotProduct) ||
                            M.Dot(hit.Normal, state.GroundHit.Normal) < 0.999f ||
                            -hit.Distance > growth * (1f - slope) + 0.00001f) return false;
                        var lift = up * ((0.00001f - hit.Distance) / slope);
                        input.Pose.pos += lift;
                        blocker.Retry(input.Pose.pos.y + after.LocalBounds.min.y);
                        if (world.Distance(input, ref blocker)) return false;
                        state.Pose.pos += lift;
                    }
                }
                actor.Pose = States.Ptr[i].Pose;
                actor.Shape = target;
                RestStates.Ptr[i] = default;
                world.UpdateBounds(body, body + 1);
                world.FinishBroadphase();
            }
            selectionsEnabled = true;
            selection.Original = original + 1;
            if (clear) selection.Stance = 0;
            else if (selection.Stance == 0) selection.Stance = current + 1;
            Capsules.Ptr[i] = selection;
            Colliders.Ptr[i].Shape = target;
            return true;
        }

        public void Save(ref CharacterSnapshot snapshot)
        {
            SaveState(ref snapshot);
            if (selectionsEnabled || snapshot.WriterUsed)
            {
                int count = Count;
                snapshot.Shapes.Reserve(count);
                snapshot.Shapes.Length = count;
                var shapes = snapshot.Shapes.Ptr;
                var colliders = Colliders.Ptr;
                int* groups = shapes + (count & ~3);
                int* end = shapes + count;
                for (; shapes < groups; shapes += 4, colliders += 4)
                {
                    shapes[0] = colliders[0].Shape;
                    shapes[1] = colliders[1].Shape;
                    shapes[2] = colliders[2].Shape;
                    shapes[3] = colliders[3].Shape;
                }
                for (; shapes < end; shapes++, colliders++) *shapes = colliders->Shape;
            }
            else snapshot.Shapes.Clear();
        }

        internal void SaveState(ref CharacterSnapshot snapshot)
        {
            snapshot.SelectionsEnabled = selectionsEnabled;
            snapshot.WriterUsed = WriterUsed;
            if (selectionsEnabled) snapshot.Capsules.CopyFrom(Capsules);
            else snapshot.Capsules.Clear();
            snapshot.States.CopyFrom(States);
            snapshot.RestStates.CopyFrom(RestStates);
            snapshot.Lods.CopyFrom(Lods);
            snapshot.Props.CopyFrom(Props);
            if (snapshot.PackStatefulHits) PackHits(ref snapshot.Stateful);
            else snapshot.Stateful.CopyFrom(Stateful);
            snapshot.StatefulCounts.CopyFrom(StatefulCounts);
            snapshot.Platforms.CopyFrom(Platforms);
        }

        void PackHits(ref Buf<StatefulHit> packed)
        {
            int* counts = StatefulCounts.Ptr;
            int total = 0;
            int length = StatefulCounts.Length;
            int row = 0;
            for (; row <= length - 4; row += 4)
                total += (counts[row] + counts[row + 1]) + (counts[row + 2] + counts[row + 3]);
            for (; row < length; row++) total += counts[row];
            if (total > packed.Capacity) packed.Reserve(total);
            packed.Length = total;
            if (total == 0) return;
            var dst = packed.Ptr;
            var src = Stateful.Ptr;
            for (int i = 0; i < StatefulCounts.Length; i++, src += StatefulCapacity)
            {
                int n = counts[i];
                for (int j = 0; j < n; j++) *dst++ = src[j];
            }
        }

        void UnpackHits(in Buf<StatefulHit> packed)
        {
            Stateful.Resize(States.Length * StatefulCapacity);
            if (packed.Length == 0) return;
            var src = packed.Ptr;
            var dst = Stateful.Ptr;
            for (int i = 0; i < StatefulCounts.Length; i++, dst += StatefulCapacity)
            {
                int n = StatefulCounts.Ptr[i];
                int kept = M.Min(n, StatefulCapacity);
                StatefulCounts.Ptr[i] = kept;
                for (int j = 0; j < kept; j++) dst[j] = src[j];
                src += n;
            }
        }

        public void Restore(in CharacterSnapshot snapshot)
        {
            if (snapshot.Shapes.Length != 0)
            {
                int count = snapshot.Shapes.Length;
                Colliders.Resize(count);
                var colliders = Colliders.Ptr;
                var shapes = snapshot.Shapes.Ptr;
                int* groups = shapes + (count & ~3);
                int* end = shapes + count;
                for (; shapes < groups; shapes += 4, colliders += 4)
                {
                    colliders[0].Shape = shapes[0];
                    colliders[1].Shape = shapes[1];
                    colliders[2].Shape = shapes[2];
                    colliders[3].Shape = shapes[3];
                }
                for (; shapes < end; shapes++, colliders++) colliders->Shape = *shapes;
            }
            else if (selectionsEnabled || WriterUsed)
            {
                for (int i = 0; i < M.Min(Capsules.Length, Colliders.Length); i++) Colliders.Ptr[i].Shape = Capsules.Ptr[i].Original - 1;
            }
            RestoreState(snapshot);
        }

        void RestoreState(in CharacterSnapshot snapshot)
        {
            if (snapshot.SelectionsEnabled) Capsules.CopyFrom(snapshot.Capsules);
            else
            {
                Capsules.Resize(snapshot.States.Length);
                if (selectionsEnabled)
                    for (int i = 0; i < Capsules.Length; i++) Capsules.Ptr[i].Stance = 0;
            }
            if (!writerUsed.IsCreated && snapshot.States.Length != 0) InitializeWriterFlag();
            if (writerUsed.IsCreated) writerUsed.Ptr[0] = snapshot.WriterUsed ? 1 : 0;
            selectionsEnabled = snapshot.SelectionsEnabled;
            States.CopyFrom(snapshot.States);
            RestStates.CopyFrom(snapshot.RestStates);
            Lods.CopyFrom(snapshot.Lods);
            Props.CopyFrom(snapshot.Props);
            StatefulCounts.CopyFrom(snapshot.StatefulCounts);
            if (snapshot.PackStatefulHits) UnpackHits(snapshot.Stateful);
            else Stateful.CopyFrom(snapshot.Stateful);
            Platforms.CopyFrom(snapshot.Platforms);
            StaticRegions.Resize(States.Length);
            StaticRegions.AsSpan().Clear();
            StaticRegionIds.Resize(States.Length * StaticRegionCapacity);
            StaticEpoch++;
        }

        internal void RestoreRoster(in World world, in CharacterSnapshot snapshot, in Buf<int> bodies, in Buf<CharacterCollider> colliders, in Buf<int> platforms, in Buf<int> standingShapes)
        {
            Bodies.CopyFrom(bodies);
            Colliders.CopyFrom(colliders);
            PlatformBodies.CopyFrom(platforms);
            RestoreState(snapshot);
            int count = world.Bodies.Length;
            characterOfBody.Reserve(count);
            platformOfBody.Reserve(count);
            characterOfBody.Length = platformOfBody.Length = count;
            characterOfBody.AsSpan().Fill(CharacterConstants.None);
            platformOfBody.AsSpan().Fill(CharacterConstants.None);
            var characters = characterOfBody.Ptr;
            int rows = Bodies.Length;
            var ids = Bodies.Ptr;
            var capsules = Capsules.Ptr;
            if (selectionsEnabled)
            {
                for (int i = 0; i < rows; i++) characters[ids[i]] = i;
            }
            else if (standingShapes.Length == 0)
            {
                var restored = Colliders.Ptr;
                for (int i = 0; i < rows; i++)
                {
                    characters[ids[i]] = i;
                    capsules[i].Original = restored[i].Shape + 1;
                }
            }
            else
            {
                var originals = standingShapes.Ptr;
                for (int i = 0; i < rows; i++)
                {
                    characters[ids[i]] = i;
                    capsules[i].Original = originals[i];
                }
            }
            for (int i = 0; i < PlatformBodies.Length; i++) platformOfBody.Ptr[PlatformBodies.Ptr[i]] = i;
            Stored.Resize(Count);
            DeferredRanges.Resize(Count);
            BeginTick();
            Neighbors.Stamp = 0;
            Neighbors.Source = null;
            StaticKey = world.StaticTreeStamp;
            StaticSource = world.Bounds.Ptr;
        }

        public void Dispose()
        {
            States.Dispose();
            Props.Dispose();
            Bodies.Dispose();
            writerUsed.Dispose();
            Capsules.Dispose();
            Colliders.Dispose();
            Stored.Dispose();
            RestStates.Dispose();
            Lods.Dispose();
            Stateful.Dispose();
            StatefulCounts.Dispose();
            PlatformBodies.Dispose();
            Platforms.Dispose();
            characterOfBody.Dispose();
            platformOfBody.Dispose();
            DeferredRanges.Dispose();
            Neighbors.Dispose();
            StaticRegions.Dispose();
            StaticRegionIds.Dispose();
        }
    }

    public struct CharacterSnapshot : IDisposable
    {
        public Buf<CharacterState> States;
        public Buf<CharacterProperties> Props;
        public Buf<StatefulHit> Stateful;
        public Buf<int> StatefulCounts;
        public Buf<TrackedTransform> Platforms;
        public Buf<CharacterRestState> RestStates;
        public Buf<CharacterLod> Lods;
        internal Buf<CharacterSystem.CapsuleSelection> Capsules;
        internal Buf<int> Shapes;
        internal bool SelectionsEnabled;
        internal bool WriterUsed;
        public readonly bool PackStatefulHits;

        public CharacterSnapshot(bool packStatefulHits)
        {
            this = default;
            PackStatefulHits = packStatefulHits;
        }

        public void Dispose()
        {
            Capsules.Dispose();
            Shapes.Dispose();
            States.Dispose();
            RestStates.Dispose();
            Lods.Dispose();
            Props.Dispose();
            Stateful.Dispose();
            StatefulCounts.Dispose();
            Platforms.Dispose();
        }
    }
}
