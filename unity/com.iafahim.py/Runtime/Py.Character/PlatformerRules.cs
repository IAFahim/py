using System;

namespace Py.Character
{
    public unsafe struct PlatformerRules : ICharacterRules
    {
        public DefaultRules Base;
        public PlatformerParams Params;
        public PlatformerEnv Env;
        public PlatformerInput* Inputs;
        public PlatformerState* States;
        public int Count;

        public readonly StepParams Steps => Base.StepAndSlope;

        public void UpdateGroundingUp(ref CharacterStep s)
        {
            if ((uint)s.Index >= (uint)Count)
            {
                CharacterDefaults.UpdateGroundingUp(ref s);
                return;
            }
            Platformer.Prepare(ref s, ref States[s.Index], Params, Env, Base.GravityVector);
        }

        public bool CanCollideWithHit(ref CharacterStep s, in BasicHit hit) => CharacterDefaults.CanCollideWithHit(ref s, hit);
        public bool IsGroundedOnHit<W>(ref W world, ref CharacterStep s, in BasicHit hit, GroundingEvaluation evaluation) where W : struct, ICharacterWorld => CharacterDefaults.IsGroundedOnHit(ref this, ref world, ref s, hit, evaluation, Base.StepAndSlope);
        public void OnMovementHit<W>(ref W world, ref CharacterStep s, ref CharacterHit hit, ref V3 remainingDirection, ref float remainingDistance, V3 originalDirection, float hitDistance) where W : struct, ICharacterWorld => CharacterDefaults.OnMovementHit(ref this, ref world, ref s, ref hit, ref remainingDirection, ref remainingDistance, originalDirection, hitDistance, Base.StepAndSlope);
        public void OverrideDynamicHitMasses(ref CharacterStep s, ref BodyMass self, ref BodyMass other, in BasicHit hit) { }
        public void ProjectVelocityOnHits(ref CharacterStep s, ref V3 velocity, ref bool grounded, ref BasicHit groundHit, in V3 originalDirection) => CharacterDefaults.ProjectVelocityOnHits(ref s, ref velocity, ref grounded, ref groundHit, originalDirection, Base.StepAndSlope);
        public readonly V3 Gravity(ref CharacterStep s) => (uint)s.Index < (uint)Count ? States[s.Index].Gravity : Base.GravityVector;

        public void ControlVelocity<W>(ref W world, ref CharacterStep s) where W : struct, ICharacterWorld
        {
            if ((uint)s.Index >= (uint)Count) return;
            Platformer.Update(ref this, ref world, ref s, ref States[s.Index], Inputs[s.Index], Params, Env);
        }
    }

    public unsafe struct PlatformerSystem : IDisposable
    {
        public Buf<PlatformerState> States;
        public Buf<PlatformerInput> Inputs;
        public PlatformerParams Params;
        public DefaultRules Base;

        public static PlatformerSystem Create(int capacity = 64)
        {
            var s = default(PlatformerSystem);
            s.States = new Buf<PlatformerState>(capacity);
            s.Inputs = new Buf<PlatformerInput>(capacity);
            s.Params = PlatformerParams.Default;
            s.Base = DefaultRules.Create();
            return s;
        }

        public readonly int Count => States.Length;

        public int Add(V3 up)
        {
            Inputs.Add(default);
            return States.Add(PlatformerState.At(up));
        }

        public void Remove(int index)
        {
            int last = States.Length - 1;
            if (index != last)
            {
                States.Ptr[index] = States.Ptr[last];
                Inputs.Ptr[index] = Inputs.Ptr[last];
            }
            States.Length = last;
            Inputs.Length = last;
        }

        public void ReleaseBodyReferences(ref CharacterSystem characters, int body)
        {
            var anchors = default(Buf<RopeAnchor>);
            ReleaseBodyReferences(ref characters, body, default, ref anchors);
        }

        public void ReleaseBodyReferences(ref CharacterSystem characters, int body, ref Buf<RopeAnchor> bodyAnchors) =>
            ReleaseBodyReferences(ref characters, body, default, ref bodyAnchors);

        public void ReleaseBodyReferences(ref CharacterSystem characters, ReadOnlySpan<byte> retiredByBody, ref Buf<RopeAnchor> bodyAnchors) =>
            ReleaseBodyReferences(ref characters, CharacterConstants.None, retiredByBody, ref bodyAnchors);

        void ReleaseBodyReferences(ref CharacterSystem characters, int body, ReadOnlySpan<byte> retiredByBody, ref Buf<RopeAnchor> bodyAnchors)
        {
            if (body < 0 && retiredByBody.IsEmpty) return;
            characters.ReleaseBodyReferences(body, retiredByBody);
            for (int i = 0; i < States.Length; i++)
            {
                ref var st = ref States.Ptr[i];
                if (st.Anchored && CharacterSystem.Released(st.AnchorBody, body, retiredByBody))
                    Platformer.ReleaseAnchor(ref st);
            }
            int kept = 0;
            for (int j = 0; j < bodyAnchors.Length; j++)
            {
                if (CharacterSystem.Released(bodyAnchors.Ptr[j].Body, body, retiredByBody)) continue;
                if (j != kept) bodyAnchors.Ptr[kept] = bodyAnchors.Ptr[j];
                kept++;
            }
            bodyAnchors.Length = kept;
        }

        public readonly PlatformerRules Rules(in PlatformerEnv env) => new PlatformerRules
        {
            Base = Base,
            Params = Params,
            Env = env,
            Inputs = Inputs.Ptr,
            States = States.Ptr,
            Count = M.Min(States.Length, Inputs.Length)
        };

        public readonly void UpdateRange(ref World world, ref CharacterSystem characters, ref CharacterContext ctx, in PlatformerEnv env, int start, int end, float dt)
        {
            var rules = Rules(env);
            characters.UpdateRange(ref world, ref rules, ref ctx, start, end, dt);
        }

        public readonly void ApplyShapes(ref World world, in CharacterSystem characters, int start, int end)
        {
            if (characters.HasCapsuleSelections)
            {
                fixed (World* w = &world)
                {
                    var writer = new WorldBodyWriter(w);
                    ApplySelected(ref writer, characters, start, M.Min(end, M.Min(States.Length, characters.Count)));
                }
                return;
            }
            int stand = Params.StandShape;
            int crouch = Params.CrouchShape;
            if (stand < 0 || crouch < 0) return;
            int limit = M.Min(end, M.Min(States.Length, characters.Count));
            var states = States.Ptr;
            var bodies = world.Bodies.Ptr;
            var ids = characters.Bodies.Ptr;
            var selections = characters.Capsules.Ptr;
            var colliders = characters.Colliders.Ptr;
            for (int i = start; i < limit; i++)
            {
                int shape = states[i].Crouched ? crouch : stand;
                if (selections[i].Original != 0) colliders[i].Shape = shape;
                bodies[ids[i]].Shape = shape;
            }
        }

        public readonly void Tick(ref World world, ref CharacterSystem characters, ref CharacterContext ctx, in PlatformerEnv env, float dt)
        {
            int n = M.Min(characters.Count, States.Length);
            characters.BeginTick(world);
            UpdateRange(ref world, ref characters, ref ctx, env, 0, characters.Count, dt);
            fixed (CharacterContext* c = &ctx) characters.ApplyDeferredOrdered(ref world, c, 1);
            ApplyShapes(ref world, characters, 0, n);
            characters.WriteBack(ref world);
        }

        public readonly void UpdateRange<W>(ref W world, ref CharacterSystem characters, ref CharacterContext ctx, in PlatformerEnv env, in Buf<Material> materials, int start, int end, float dt) where W : struct, ICharacterWorld
        {
            var rules = Rules(env);
            characters.UpdateRange(ref rules, ref world, ref ctx, materials, start, end, dt);
        }

        public readonly void ApplyShapes<B>(ref B bodies, ref CharacterSystem characters, int start, int end) where B : struct, IBodyWriter
        {
            if (Params.StandShape < 0 || Params.CrouchShape < 0) return;
            int limit = M.Min(end, M.Min(States.Length, characters.Count));
            if (start >= limit) return;
            if (!characters.HasCapsuleSelections)
            {
                var selections = characters.Capsules.Ptr;
                var colliders = characters.Colliders.Ptr;
                for (int i = start; i < limit; i++)
                {
                    if (selections[i].Original == 0) selections[i].Original = colliders[i].Shape + 1;
                    int shape = States.Ptr[i].Crouched ? Params.CrouchShape : Params.StandShape;
                    colliders[i].Shape = shape;
                    bodies.SetShape(characters.Bodies.Ptr[i], shape);
                }
                return;
            }
            ApplySelected(ref bodies, characters, start, limit);
        }

        readonly void ApplySelected<B>(ref B bodies, in CharacterSystem characters, int start, int end) where B : struct, IBodyWriter
        {
            if (Params.StandShape < 0 || Params.CrouchShape < 0) return;
            for (int i = start; i < end; i++)
            {
                int shape = States.Ptr[i].Crouched ? Params.CrouchShape : Params.StandShape;
                shape = characters.ResolveStance(i, shape);
                bodies.SetShape(characters.Bodies.Ptr[i], shape);
            }
        }

        public readonly void Tick<W, B>(ref W world, ref B bodies, ref CharacterSystem characters, ref CharacterContext ctx, in PlatformerEnv env, in Buf<Material> materials, float dt) where W : struct, ICharacterWorld where B : struct, IBodyWriter
        {
            int n = M.Min(characters.Count, States.Length);
            characters.BeginTick();
            UpdateRange(ref world, ref characters, ref ctx, env, materials, 0, characters.Count, dt);
            fixed (CharacterContext* c = &ctx) characters.ApplyDeferredOrdered(ref bodies, c, 1);
            ApplyShapes(ref bodies, ref characters, 0, n);
            characters.WriteBack(ref bodies, 0, characters.Count);
        }

        public readonly void Save(ref Buf<PlatformerState> snapshot) => snapshot.CopyFrom(States);

        public bool Restore(in Buf<PlatformerState> snapshot)
        {
            bool same = snapshot.Length == States.Length && snapshot.Length == Inputs.Length;
            States.CopyFrom(snapshot);
            Inputs.Resize(snapshot.Length);
            return same;
        }

        public readonly ulong Digest() => Platformer.Digest(States.Ptr, 0, States.Length);

        public void Dispose()
        {
            States.Dispose();
            Inputs.Dispose();
        }
    }
}
