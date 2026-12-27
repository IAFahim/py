using System;

namespace Py.Character
{
    public unsafe struct PlatformerSnapshot : IDisposable
    {
        CharacterSnapshot characters;
        Buf<int> bodies;
        Buf<CharacterCollider> colliders;
        Buf<int> platforms;
        Buf<int> standingShapes;
        Buf<PlatformerState> states;
        Buf<PlatformerInput> inputs;
        Buf<V3> anchors;
        Buf<RopeAnchor> bodyAnchors;
        PlatformerParams parameters;
        DefaultRules rules;
        CharacterRest rest;
        bool planarGround;
        ulong bodyKey;
        long tick;
        int shapeCount;
        int bodyCount;
        int statefulCapacity;
        bool saved;

        public bool TrySave(in World world, ref CharacterSystem system, in PlatformerSystem controller,
            in Buf<V3> fixedAnchors, in Buf<RopeAnchor> attachedAnchors)
        {
            if (!Valid(world, system, controller, fixedAnchors, attachedAnchors)) return false;
            if (!saved) characters = new CharacterSnapshot(packStatefulHits: true);
            system.SaveState(ref characters);
            if (characters.WriterUsed && !characters.SelectionsEnabled)
            {
                int count = system.Count;
                standingShapes.Reserve(count);
                standingShapes.Length = count;
                int* standing = standingShapes.Ptr;
                var capsules = system.Capsules.Ptr;
                var colliders = system.Colliders.Ptr;
                for (int i = 0; i < count; i++)
                {
                    int original = capsules[i].Original;
                    standing[i] = original == 0 ? colliders[i].Shape + 1 : original;
                }
            }
            else standingShapes.Clear();
            bodies.CopyFrom(system.Bodies);
            colliders.CopyFrom(system.Colliders);
            platforms.CopyFrom(system.PlatformBodies);
            states.CopyFrom(controller.States);
            inputs.CopyFrom(controller.Inputs);
            anchors.CopyFrom(fixedAnchors);
            bodyAnchors.CopyFrom(attachedAnchors);
            parameters = controller.Params;
            rules = controller.Base;
            rest = system.Rest;
            planarGround = system.PlanarGround;
            bodyKey = BodyKey(world);
            tick = world.Tick;
            shapeCount = world.Shapes.Shapes.Length;
            bodyCount = world.Bodies.Length;
            statefulCapacity = system.StatefulCapacity;
            saved = true;
            return true;
        }

        public readonly bool TryRestore(in World world, ref CharacterSystem system, ref PlatformerSystem controller,
            ref Buf<V3> fixedAnchors, ref Buf<RopeAnchor> attachedAnchors)
        {
            if (!saved || statefulCapacity != system.StatefulCapacity || tick != world.Tick ||
                !Sized(world.Bodies, bodyCount) || world.Shapes.Shapes.Length < shapeCount ||
                !Sized(world.Shapes.Shapes, world.Shapes.Shapes.Length) || !world.Materials.IsCreated || BodyKey(world) != bodyKey) return false;
            system.RestoreRoster(world, characters, bodies, colliders, platforms, standingShapes);
            system.Rest = rest;
            system.PlanarGround = planarGround;
            controller.States.CopyFrom(states);
            controller.Inputs.CopyFrom(inputs);
            controller.Params = parameters;
            controller.Base = rules;
            fixedAnchors.CopyFrom(anchors);
            attachedAnchors.CopyFrom(bodyAnchors);
            return true;
        }

        static ulong BodyKey(in World world)
        {
            ulong slots = PyHash.Step;
            ulong poses = PyHash.Step;
            ulong filters = PyHash.Step;
            for (int i = 0; i < world.Bodies.Length; i++)
            {
                Body* body = world.Bodies.Ptr + i;
                ulong role = (ulong)(uint)body->Shape << 32 | (uint)body->Flags << 16 | body->Material;
                slots = (slots ^ role) * PyHash.Step;
                slots = (slots ^ body->User) * PyHash.Step;
                slots = (slots ^ (body->Mode | (ulong)body->BaseMode << 32)) * PyHash.Step;
                filters = (filters ^ (body->Filter.BelongsTo | (ulong)body->Filter.CollidesWith << 32)) * PyHash.Step;
                filters = (filters ^ (body->BaseFilter.BelongsTo | (ulong)body->BaseFilter.CollidesWith << 32)) * PyHash.Step;
                filters = (filters ^ ((uint)body->Filter.GroupIndex | (ulong)(uint)body->BaseFilter.GroupIndex << 32)) * PyHash.Step;
                uint* p = (uint*)&body->Pose;
                poses = (poses ^ (p[0] | (ulong)p[1] << 32)) * PyHash.Step;
                poses = (poses ^ (p[2] | (ulong)p[3] << 32)) * PyHash.Step;
                poses = (poses ^ (p[4] | (ulong)p[5] << 32)) * PyHash.Step;
                poses = (poses ^ p[6]) * PyHash.Step;
            }
            return PyHash.Mix(PyHash.Mix(slots) ^ filters) ^ poses;
        }

        static bool Sized<T>(in Buf<T> buffer, long count) where T : unmanaged =>
            count >= 0 && buffer.Length == count && count <= buffer.Capacity && (count == 0 || buffer.IsCreated);

        static bool Alive(in World world, int id) => (uint)id < (uint)world.Bodies.Length && world.Bodies.Ptr[id].IsAlive;

        static bool Valid(in World world, in CharacterSystem system, in PlatformerSystem controller,
            in Buf<V3> fixedAnchors, in Buf<RopeAnchor> attachedAnchors)
        {
            int n = system.Count;
            int capacity = system.StatefulCapacity;
            int shapes = world.Shapes.Shapes.Length;
            if (!world.Materials.IsCreated || !Sized(world.Bodies, world.Bodies.Length) || n > world.Bodies.Length ||
                !Sized(world.Shapes.Shapes, shapes) || n > int.MaxValue / CharacterSystem.StaticRegionCapacity ||
                !Sized(system.States, n) || !Sized(system.Props, n) || !Sized(system.RestStates, n) || (system.Lods.Length != 0 && !Sized(system.Lods, n)) ||
                !Sized(system.Capsules, n) || !Sized(system.Bodies, n) || !Sized(system.Colliders, n) || !Sized(system.DeferredRanges, n) ||
                capacity < 0 || !Sized(system.StatefulCounts, n) || !Sized(system.Stateful, (long)n * capacity) ||
                !Sized(system.PlatformBodies, system.Platforms.Length) || !Sized(system.Platforms, system.Platforms.Length) ||
                !Sized(controller.States, n) || !Sized(controller.Inputs, n) ||
                !Sized(fixedAnchors, fixedAnchors.Length) || !Sized(attachedAnchors, attachedAnchors.Length) ||
                controller.Params.StandShape >= shapes || controller.Params.CrouchShape >= shapes) return false;

            for (int i = 0; i < n; i++)
            {
                int id = system.Bodies.Ptr[i];
                int count = system.StatefulCounts.Ptr[i];
                if (!Alive(world, id) || system.CharacterOf(id) != i || (uint)system.Colliders.Ptr[i].Shape >= (uint)shapes ||
                    (uint)world.Bodies.Ptr[id].Shape >= (uint)shapes || system.DeferredRanges.Ptr[i].Count != 0 || (uint)count > (uint)capacity) return false;
                ref var actor = ref system.States.Ptr[i];
                ref var state = ref controller.States.Ptr[i];
                if ((actor.Parent >= 0 && !Alive(world, actor.Parent)) ||
                    (actor.PreviousParent >= 0 && !Alive(world, actor.PreviousParent)) ||
                    (actor.GroundHit.IsValid && !Alive(world, actor.GroundHit.Body)) ||
                    (state.Anchored && !Alive(world, state.AnchorBody))) return false;
                for (int j = 0; j < count; j++)
                    if (!Alive(world, system.StatefulAt(i, j).Hit.Hit.Body)) return false;
            }
            for (int i = 0; i < system.PlatformBodies.Length; i++)
            {
                int id = system.PlatformBodies.Ptr[i];
                if (!Alive(world, id) || system.PlatformOf(id) != i) return false;
            }
            for (int i = 0; i < attachedAnchors.Length; i++)
            {
                int id = attachedAnchors.Ptr[i].Body;
                if (id >= 0 && !Alive(world, id)) return false;
            }
            return true;
        }

        public void Dispose()
        {
            characters.Dispose();
            bodies.Dispose();
            colliders.Dispose();
            platforms.Dispose();
            standingShapes.Dispose();
            states.Dispose();
            inputs.Dispose();
            anchors.Dispose();
            bodyAnchors.Dispose();
            this = default;
        }
    }
}
