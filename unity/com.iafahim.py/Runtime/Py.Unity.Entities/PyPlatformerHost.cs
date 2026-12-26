#if PY_ENTITIES
using System;
using Py.Character;

namespace Py.Unity
{
    internal unsafe struct PyPlatformerHost : IDisposable
    {
        struct Profile
        {
            public PlatformerParams Settings;
            public float CrouchHeight;
            public bool Seen;
            public bool Active;
            public bool EvaluateGrounding;
        }

        struct Capsule
        {
            public float Radius;
            public float Height;
            public int Shape;
        }

        PlatformerSystem controller;
        Buf<Profile> profiles;
        Buf<Capsule> capsules;
        int firstPending;
        int lastPending;
        internal PyPlatformerEnvironment Environment;

        internal void Begin(int count)
        {
            firstPending = int.MaxValue;
            lastPending = -1;
            while (controller.Count < count) controller.Add(V3.Up);
            profiles.Resize(count);
            Environment.Clear();
        }

        internal void Set(ref World world, ref CharacterSystem characters, int body, in PyPlatformerDefinition definition, in PyPlatformerInput input)
        {
            int index = characters.CharacterOf(body);
            if ((uint)index >= (uint)profiles.Length) return;
            ref var profile = ref profiles.Ptr[index];
            ref var state = ref controller.States.Ptr[index];
            if (!profile.Active)
            {
                state = PlatformerState.At(characters.States.Ptr[index].Pose.rot * V3.Up);
                profile.EvaluateGrounding = characters.Props.Ptr[index].EvaluateGrounding;
                profile.Settings.StandShape = characters.StandShapeOf(index);
                profile.Active = true;
            }
            profile.Seen = true;
            ref var settings = ref profile.Settings;
            float radius = settings.Radius;
            int shape = settings.CrouchShape;
            int standShape = settings.StandShape;
            settings = definition.Settings;
            settings.StandShape = standShape;
            if (!state.Crouched && (settings.Abilities & (PlatformerAbilities.Roll | PlatformerAbilities.Crouch)) == 0)
            {
                profile.CrouchHeight = 0f;
                settings.CrouchShape = settings.StandShape;
            }
            else
            {
                float height = M.Max(definition.CrouchHeight, 2f * settings.Radius);
                if (height != profile.CrouchHeight || radius != settings.Radius || (uint)shape >= (uint)world.Shapes.Shapes.Length)
                {
                    profile.CrouchHeight = height;
                    shape = CharacterConstants.None;
                    firstPending = M.Min(firstPending, body);
                    lastPending = M.Max(lastPending, body);
                }
                settings.CrouchShape = shape;
            }
            state.Held &= ~input.Pressed;
            controller.Inputs.Ptr[index] = new PlatformerInput { Look = input.Look.ToPy(), Buttons = input.Pressed | input.Held };
        }

        void ResolveCapsules(ref ShapeStore shapes, in CharacterSystem characters)
        {
            for (int body = firstPending; body <= lastPending; body++)
            {
                int index = characters.CharacterOf(body);
                if ((uint)index >= (uint)profiles.Length) continue;
                ref var profile = ref profiles.Ptr[index];
                if (!profile.Seen || profile.Settings.CrouchShape >= 0) continue;
                profile.Settings.CrouchShape = CrouchingShape(ref shapes, profile.Settings.Radius, profile.CrouchHeight);
            }
        }

        int CrouchingShape(ref ShapeStore shapes, float radius, float height)
        {
            for (int i = 0; i < capsules.Length; i++)
            {
                ref var entry = ref capsules.Ptr[i];
                if (entry.Radius == radius && entry.Height == height) return entry.Shape;
            }
            var a = new V3(0f, radius, 0f);
            var b = new V3(0f, height - radius, 0f);
            int shape = -1;
            for (int i = 0; i < shapes.Shapes.Length; i++)
            {
                ref var s = ref shapes.Shapes.Ptr[i];
                if (s.Type != ShapeType.Capsule || s.Radius != radius || !s.A.Equals(a) || !s.B.Equals(b)) continue;
                shape = i;
                break;
            }
            if (shape < 0) shape = shapes.AddCapsule(a, b, radius);
            capsules.Add(new Capsule { Radius = radius, Height = height, Shape = shape });
            return shape;
        }

        internal void Prepare(ref World world, ref CharacterSystem characters)
        {
            if (firstPending <= lastPending) ResolveCapsules(ref world.Shapes, characters);
            for (int i = 0; i < profiles.Length; i++)
            {
                ref var profile = ref profiles.Ptr[i];
                if (!profile.Active) continue;
                if (!profile.Seen)
                {
                    Deactivate(ref world, ref characters, i);
                    continue;
                }
                profile.Seen = false;
                ref var state = ref controller.States.Ptr[i];
                if (state.Mode != PlatformerMode.Rope) continue;
                if ((profile.Settings.Abilities & PlatformerAbilities.Rope) != 0 && Environment.HasAnchor(state)) continue;
                state.Mode = PlatformerMode.Air;
                state.ModeTime = 0f;
                state.AnchorBody = CharacterConstants.None;
                state.Flags &= ~PlatformerFlags.Anchored;
            }
            Environment.Prepare();
        }

        internal void Deactivate(ref World world, ref CharacterSystem characters, int index)
        {
            if ((uint)index >= (uint)profiles.Length || !profiles.Ptr[index].Active) return;
            ref var profile = ref profiles.Ptr[index];
            world.Bodies.Ptr[characters.Bodies.Ptr[index]].Shape = characters.ResolveStance(index, profile.Settings.StandShape);
            characters.Props.Ptr[index].EvaluateGrounding = profile.EvaluateGrounding;
            controller.States.Ptr[index] = default;
            profile.Active = false;
            profile.Seen = false;
        }

        internal void Remove(int index)
        {
            if ((uint)index >= (uint)profiles.Length) return;
            profiles.RemoveAtSwapBack(index);
            controller.Remove(index);
        }

        internal void ReleaseBodyReferences(ref CharacterSystem characters, int body) =>
            controller.ReleaseBodyReferences(ref characters, body, ref Environment.Attached);

        internal void ReleaseBodyReferences(ref CharacterSystem characters, ReadOnlySpan<byte> retiredByBody) =>
            controller.ReleaseBodyReferences(ref characters, retiredByBody, ref Environment.Attached);

        internal void Advance(ref World world, ref CharacterSystem characters, in Buf<BasicInput> inputs, in Buf<PyCharacterControl> controls,
            ref CharacterContext context, int start, int end, float dt)
        {
            var basic = BasicRules.Create(inputs);
            var platformer = controller.Rules(Environment.View);
            for (int i = start; i < end; i++)
            {
                ref var control = ref controls.Ptr[i];
                ref var profile = ref profiles.Ptr[i];
                if (!profile.Active)
                {
                    basic.Control = control.Control;
                    basic.Base.StepAndSlope = control.Steps;
                    basic.Base.GravityVector = control.Gravity;
                    characters.UpdateRange(ref world, ref basic, ref context, i, i + 1, dt);
                    continue;
                }
                ref var input = ref controller.Inputs.Ptr[i];
                input.Move = inputs.Ptr[i].Move;
                if (inputs.Ptr[i].Jump)
                {
                    controller.States.Ptr[i].Held &= ~PlatformerButtons.Jump;
                    input.Buttons |= PlatformerButtons.Jump;
                }
                platformer.Base.StepAndSlope = control.Steps;
                platformer.Base.GravityVector = control.Gravity;
                platformer.Params = profile.Settings;
                characters.UpdateRange(ref world, ref platformer, ref context, i, i + 1, dt);
            }
        }

        internal readonly void ApplyShapes(ref World world, in CharacterSystem characters)
        {
            if (!characters.HasCapsuleSelections)
            {
                for (int i = 0; i < profiles.Length; i++)
                {
                    ref var profile = ref profiles.Ptr[i];
                    if (!profile.Active) continue;
                    Platformer.ApplyShapes(world.Bodies.Ptr, characters.Bodies.Ptr, controller.States.Ptr,
                        profile.Settings.StandShape, profile.Settings.CrouchShape, i, i + 1);
                }
                return;
            }
            for (int i = 0; i < profiles.Length; i++)
            {
                ref var profile = ref profiles.Ptr[i];
                if (!profile.Active) continue;
                int shape = controller.States.Ptr[i].Crouched ? profile.Settings.CrouchShape : profile.Settings.StandShape;
                world.Bodies.Ptr[characters.Bodies.Ptr[i]].Shape = characters.ResolveStance(i, shape);
            }
        }

        internal readonly PyPlatformerState StateOf(int index) =>
            (uint)index < (uint)profiles.Length && profiles.Ptr[index].Active
                ? new PyPlatformerState { Value = controller.States.Ptr[index], IsActive = true }
                : default;

        public void Dispose()
        {
            controller.Dispose();
            profiles.Dispose();
            capsules.Dispose();
            Environment.Dispose();
        }
    }
}
#endif
