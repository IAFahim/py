using Py;
using Py.Character;

namespace Py.Examples;

public static class FirstScene
{
    public static World CreateWorld(float dt)
    {
        var world = World.Create();
        world.FixedDelta = dt;
        return world;
    }

    public static int AddGround(ref World world)
    {
        int slab = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(50f, 0.5f, 50f), Q.Identity);
        return world.AddStatic(slab, Pose.Identity, Filter.Default);
    }

    public static int AddCrate(ref World world, V3 at, float halfSize)
    {
        int box = world.Shapes.AddBox(V3.Zero, new V3(halfSize), Q.Identity);
        return world.AddDynamic(box, new Pose(Q.Identity, at), 1f, Filter.Default);
    }

    public static Pose PoseOf(in World world, int body) => world.Bodies[body].Pose;

    public static float DropOneCrate(int ticks)
    {
        var world = CreateWorld(1f / 60f);
        try
        {
            AddGround(ref world);
            int crate = AddCrate(ref world, new V3(0f, 5f, 0f), 0.5f);
            for (int t = 0; t < ticks; t++) world.Step();
            return PoseOf(world, crate).pos.y;
        }
        finally
        {
            world.Dispose();
        }
    }
}

public static class BodyBlocks
{
    public static bool SetBarrier(ref World world, int body, int open, int closed, ushort surface, bool raised) =>
        world.TrySetCollider(body, raised ? open : closed, surface, Filter.Default);

    public static int AddBall(ref World world, V3 at, float radius, float mass)
    {
        int shape = world.Shapes.AddSphere(V3.Zero, radius);
        return world.AddDynamic(shape, new Pose(Q.Identity, at), mass, Filter.Default);
    }

    public static int AddPill(ref World world, V3 at, float radius, float height, float mass)
    {
        int shape = world.Shapes.AddCapsule(new V3(0f, radius, 0f), new V3(0f, height - radius, 0f), radius);
        return world.AddDynamic(shape, new Pose(Q.Identity, at), mass, Filter.Default);
    }

    public static int AddRock(ref World world, V3 at, float mass)
    {
        ReadOnlySpan<V3> points = stackalloc V3[]
        {
            new V3(-0.5f, 0f, -0.4f), new V3(0.6f, 0f, -0.3f), new V3(0f, 0f, 0.6f),
            new V3(-0.3f, 0.5f, 0f), new V3(0.3f, 0.6f, 0.1f), new V3(0f, 0.9f, -0.1f),
        };
        int shape = world.Shapes.AddConvexHull(points);
        return world.AddDynamic(shape, new Pose(Q.Identity, at), mass, Filter.Default);
    }

    public static int AddTable(ref World world, V3 at, float mass)
    {
        int top = world.Shapes.AddBox(V3.Zero, new V3(1f, 0.05f, 0.6f), Q.Identity);
        int leg = world.Shapes.AddBox(V3.Zero, new V3(0.05f, 0.4f, 0.05f), Q.Identity);
        ReadOnlySpan<ChildShape> parts = stackalloc ChildShape[]
        {
            new ChildShape { Shape = top, Local = new Pose(Q.Identity, new V3(0f, 0.85f, 0f)) },
            new ChildShape { Shape = leg, Local = new Pose(Q.Identity, new V3(-0.9f, 0.4f, -0.5f)) },
            new ChildShape { Shape = leg, Local = new Pose(Q.Identity, new V3(0.9f, 0.4f, -0.5f)) },
            new ChildShape { Shape = leg, Local = new Pose(Q.Identity, new V3(-0.9f, 0.4f, 0.5f)) },
            new ChildShape { Shape = leg, Local = new Pose(Q.Identity, new V3(0.9f, 0.4f, 0.5f)) },
        };
        int shape = world.Shapes.AddCompound(parts);
        return world.AddDynamic(shape, new Pose(Q.Identity, at), mass, Filter.Default);
    }

    public static ushort AddBouncy(ref World world)
    {
        var bouncy = Material.Default;
        bouncy.Restitution = 0.8f;
        bouncy.Friction = 0.2f;
        return world.AddMaterial(bouncy);
    }

    public static int AddMovingPlatform(ref World world, V3 at, V3 velocity)
    {
        int slab = world.Shapes.AddBox(V3.Zero, new V3(2f, 0.1f, 2f), Q.Identity);
        int platform = world.AddKinematic(slab, new Pose(Q.Identity, at), Filter.Default);
        world.MotionRef(platform).Linear = velocity;
        return platform;
    }

    public static void Kick(ref World world, int body, V3 velocityChange) =>
        world.AddPush(new Push { Body = body, VelocityChange = velocityChange });

    public static void Shove(ref World world, int body, V3 impulse) =>
        world.AddPush(new Push { Body = body, Impulse = impulse });

    public static (float BallY, float PillY, float RockY, float TableY, float PlatformX, float KickedZ) Run(int ticks)
    {
        var world = FirstScene.CreateWorld(1f / 60f);
        try
        {
            FirstScene.AddGround(ref world);
            ushort bouncy = AddBouncy(ref world);
            int ball = AddBall(ref world, new V3(0f, 3f, 0f), 0.25f, 1f);
            world.BodyRef(ball).Material = bouncy;
            int pill = AddPill(ref world, new V3(2f, 1f, 0f), 0.3f, 1.8f, 70f);
            int rock = AddRock(ref world, new V3(4f, 2f, 0f), 50f);
            int table = AddTable(ref world, new V3(-4f, 0.1f, 0f), 20f);
            int platform = AddMovingPlatform(ref world, new V3(0f, 4f, 8f), new V3(1f, 0f, 0f));
            int crate = FirstScene.AddCrate(ref world, new V3(0f, 0.5f, -6f), 0.5f);
            for (int t = 0; t < ticks; t++)
            {
                if (t == 10) Kick(ref world, crate, new V3(0f, 0f, 3f));
                world.Step();
            }

            return (world.Bodies[ball].Pose.pos.y, world.Bodies[pill].Pose.pos.y, world.Bodies[rock].Pose.pos.y,
                world.Bodies[table].Pose.pos.y, world.Bodies[platform].Pose.pos.x, world.Bodies[crate].Pose.pos.z);
        }
        finally
        {
            world.Dispose();
        }
    }
}

public static class JointBlocks
{
    public static int AddDoor(ref World world, V3 hingeAt, float swing)
    {
        int panel = world.Shapes.AddBox(new V3(0.5f, 0f, 0f), new V3(0.5f, 1f, 0.05f), Q.Identity);
        int door = world.AddDynamic(panel, new Pose(Q.Identity, hingeAt), 10f, Filter.Default);
        var upright = new Pose(M.AxisAngle(V3.Forward, M.HalfPi), V3.Zero);
        world.AddJoint(Joint.Hinge(door, upright, Joint.World, new Pose(upright.rot, hingeAt), -swing, swing));
        return door;
    }

    public static int AddLamp(ref World world, V3 ceiling, float cord)
    {
        int bulb = world.Shapes.AddSphere(V3.Zero, 0.15f);
        int lamp = world.AddDynamic(bulb, new Pose(Q.Identity, ceiling - new V3(0f, cord, 0f)), 1f, Filter.Default);
        world.AddJoint(Joint.Ball(lamp, new V3(0f, cord, 0f), Joint.World, ceiling));
        return lamp;
    }

    public static int Weld(ref World world, int body, int to, float breakImpulse)
    {
        var at = world.Bodies[body].Pose;
        var frameB = to == Joint.World ? at : world.Bodies[to].Pose.Inverse() * at;
        var weld = Joint.Fixed(body, Pose.Identity, to, frameB);
        weld.BreakImpulse = breakImpulse;
        return world.AddJoint(weld);
    }

    public static bool IsBroken(in World world, int joint) => world.Joints[joint].Broken != 0;

    public static int BeginGrab(ref World world, int crate, V3 localGrip, V3 cursor)
    {
        var hold = new JointDrive { Target = Q.Identity, Stiffness = 90f, Damping = 9f, MaxTorque = 30f };
        return world.AddJoint(Joint.Grab(crate, localGrip, Joint.World, cursor, 400f, 35f, 80f, hold));
    }

    public static void MoveGrab(ref World world, int grab, V3 cursor)
    {
        world.SetGrabTarget(grab, cursor);
        world.Step();
    }

    public static void EndGrab(ref World world, int grab) => world.RemoveGrab(grab);

    public static (float DoorAngle, float LampDrop, bool HeldBeforeHit, bool BrokeAfterHit) Run()
    {
        var world = FirstScene.CreateWorld(1f / 60f);
        try
        {
            world.Gravity = new V3(0f, -9.81f, 0f);
            int door = AddDoor(ref world, new V3(0f, 1f, 0f), 0.5f);
            world.MotionRef(door).Angular = new V3(0f, 6f, 0f);
            int lamp = AddLamp(ref world, new V3(3f, 3f, 0f), 1f);
            world.MotionRef(lamp).Linear = new V3(2f, 0f, 0f);
            int box = world.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            int sign = world.AddDynamic(box, new Pose(Q.Identity, new V3(-3f, 2f, 0f)), 1f, Filter.Default);
            int weld = Weld(ref world, sign, Joint.World, 2f);
            float widest = 0f;
            for (int t = 0; t < 60; t++)
            {
                world.Step();
                var r = world.Bodies[door].Pose.rot;
                widest = MathF.Max(widest, 2f * M.Atan2(MathF.Abs(r.y), r.w));
            }

            bool held = !IsBroken(world, weld) && M.Distance(world.Bodies[sign].Pose.pos, new V3(-3f, 2f, 0f)) < 0.05f;
            BodyBlocks.Kick(ref world, sign, new V3(0f, 0f, 20f));
            for (int t = 0; t < 30; t++) world.Step();
            float drop = 3f - world.Bodies[lamp].Pose.pos.y;
            return (widest, drop, held, IsBroken(world, weld));
        }
        finally
        {
            world.Dispose();
        }
    }
}

public static class QueryBlocks
{
    public static bool GroundBelow(in World world, V3 from, float maxDrop, out RayHit hit) =>
        world.CastRay(new RayInput(from, from - new V3(0f, maxDrop, 0f), Filter.Default), out hit);

    public static bool CanSee(in World world, V3 eye, int target, int self)
    {
        var at = world.Bodies[target].Pose.pos;
        if (!world.CastRay(new RayInput(eye, at, Filter.Default, self), out RayHit hit)) return true;
        return hit.Body == target;
    }

    public static int AllAlongRay(in World world, V3 from, V3 to, ref Buf<RayHit> hits)
    {
        var all = new AllCollector<RayHit>(1f, hits);
        world.CastRay(new RayInput(from, to, Filter.Default), ref all);
        hits = all.Hits;
        return hits.Length;
    }

    public static bool SphereCast(in World world, int sphere, V3 from, V3 move, out CastHit hit) =>
        world.CastShape(new CastInput(sphere, new Pose(Q.Identity, from), move, Filter.Default), out hit);

    public static int InBox(in World world, in Aabb box, ref Buf<int> bodies)
    {
        var list = new BodyListCollector(bodies);
        world.OverlapAabb(box, Filter.Default, ref list);
        bodies = list.Bodies;
        return bodies.Length;
    }

    public static bool Nearest(in World world, int shape, V3 at, float within, out DistanceHit hit) =>
        world.Distance(new DistanceInput(shape, new Pose(Q.Identity, at), within, Filter.Default), out hit);

    public static (float Ground, bool Sees, bool Blocked, int Pierced, float CastAt, int Boxed, float Near) Run()
    {
        var world = FirstScene.CreateWorld(1f / 60f);
        var hits = new Buf<RayHit>(2);
        var bodies = new Buf<int>(2);
        try
        {
            FirstScene.AddGround(ref world);
            int a = FirstScene.AddCrate(ref world, new V3(0f, 0.5f, 5f), 0.5f);
            int b = FirstScene.AddCrate(ref world, new V3(0f, 0.5f, 10f), 0.5f);
            int c = FirstScene.AddCrate(ref world, new V3(0f, 0.5f, 15f), 0.5f);
            int ball = world.Shapes.AddSphere(V3.Zero, 0.25f);
            world.UpdateBroadphase();
            GroundBelow(world, new V3(3f, 4f, 0f), 10f, out RayHit ground);
            bool sees = CanSee(world, new V3(0f, 0.5f, 0f), a, -1);
            bool blocked = !CanSee(world, new V3(0f, 0.5f, 0f), b, -1);
            int pierced = AllAlongRay(world, new V3(0f, 0.5f, 0f), new V3(0f, 0.5f, 20f), ref hits);
            SphereCast(world, ball, new V3(0f, 0.5f, 0f), new V3(0f, 0f, 20f), out CastHit cast);
            int boxed = InBox(world, new Aabb(new V3(-1f, 0f, 8f), new V3(1f, 2f, 16f)), ref bodies);
            Nearest(world, ball, new V3(1f, 1.5f, 15f), 5f, out DistanceHit near);
            return (ground.Position.y, sees, blocked, pierced, cast.Position.z, boxed, near.Body == c ? near.Distance : -1f);
        }
        finally
        {
            bodies.Dispose();
            hits.Dispose();
            world.Dispose();
        }
    }
}

public static unsafe class CharacterBlocks
{
    public static (float Forward, bool Grounded) Walk(int ticks)
    {
        var world = FirstScene.CreateWorld(1f / 60f);
        var characters = CharacterSystem.Create();
        var ctx = CharacterContext.Create();
        var inputs = new Buf<BasicInput>(1);
        try
        {
            FirstScene.AddGround(ref world);
            int capsule = world.Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
            int hero = characters.Add(ref world, capsule, new Pose(Q.Identity, new V3(0f, 0.01f, 0f)), Filter.Default, CharacterProperties.Default);
            inputs.Add(default);
            var rules = BasicRules.Create(inputs);
            world.UpdateBroadphase();
            for (int t = 0; t < ticks; t++)
            {
                rules.Inputs.Ptr[hero] = new BasicInput { Move = V3.Forward, Jump = t == 30 };
                characters.Tick(ref world, ref rules, ref ctx, world.FixedDelta);
                world.Step();
            }

            return (characters.States[hero].Pose.pos.z, characters.States[hero].IsGrounded);
        }
        finally
        {
            inputs.Dispose();
            ctx.Dispose();
            characters.Dispose();
            world.Dispose();
        }
    }

    public static (float Peak, int Jumps) DoubleJump(int ticks)
    {
        var world = FirstScene.CreateWorld(1f / 60f);
        var characters = CharacterSystem.Create();
        var ctx = CharacterContext.Create();
        var inputs = new Buf<HeroInput>(1);
        var air = new Buf<int>(1);
        try
        {
            FirstScene.AddGround(ref world);
            int capsule = world.Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
            int hero = characters.Add(ref world, capsule, new Pose(Q.Identity, new V3(0f, 0.01f, 0f)), Filter.Default, CharacterProperties.Default);
            inputs.Add(default);
            air.Add(0);
            var rules = HeroRules.Create(inputs, air);
            world.UpdateBroadphase();
            float peak = 0f;
            int jumps = 0;
            for (int t = 0; t < ticks; t++)
            {
                bool press = t == 20 || t == 35;
                rules.Inputs.Ptr[hero] = new HeroInput { Move = V3.Zero, Jump = press, Sprint = false };
                float before = characters.States[hero].RelativeVelocity.y;
                characters.Tick(ref world, ref rules, ref ctx, world.FixedDelta);
                world.Step();
                if (characters.States[hero].RelativeVelocity.y > 5f && characters.States[hero].RelativeVelocity.y > before + 1f) jumps++;
                peak = MathF.Max(peak, characters.States[hero].Pose.pos.y);
            }

            return (peak, jumps);
        }
        finally
        {
            air.Dispose();
            inputs.Dispose();
            ctx.Dispose();
            characters.Dispose();
            world.Dispose();
        }
    }

    public static (float HeroForward, int Grounded, long Skipped) CrowdWithFarCharacters(int ticks)
    {
        var world = FirstScene.CreateWorld(1f / 60f);
        var characters = CharacterSystem.Create(64);
        var ctx = CharacterContext.Create();
        var inputs = new Buf<BasicInput>(64);
        try
        {
            FirstScene.AddGround(ref world);
            int capsule = world.Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
            for (int i = 0; i < 40; i++)
            {
                characters.Add(ref world, capsule, new Pose(Q.Identity, new V3((i % 8) * 5f - 17.5f, 0.01f, (i / 8) * 5f - 10f)), Filter.Default, CharacterProperties.Default);
                inputs.Add(new BasicInput { Move = i % 2 == 0 ? V3.Forward : V3.Right });
            }

            int hero = 0;
            var rules = BasicRules.Create(inputs);
            world.UpdateBroadphase();
            for (int t = 0; t < ticks; t++)
            {
                var eye = characters.States[hero].Pose.pos;
                for (int i = 0; i < characters.Count; i++)
                {
                    var d = characters.States[i].Pose.pos - eye;
                    characters.SetUpdateEvery(i, M.LengthSq(d) < 20f * 20f ? 1 : 4);
                }

                characters.Tick(ref world, ref rules, ref ctx, world.FixedDelta);
                world.Step();
            }

            int grounded = 0;
            for (int i = 0; i < characters.Count; i++)
                if (characters.States[i].IsGrounded) grounded++;
            return (characters.States[hero].Pose.pos.z, grounded, ctx.Skips);
        }
        finally
        {
            inputs.Dispose();
            ctx.Dispose();
            characters.Dispose();
            world.Dispose();
        }
    }

    public static void TickByHand<R>(ref World world, ref CharacterSystem characters, ref CharacterContext ctx, ref R rules, float dt) where R : struct, ICharacterRules
    {
        characters.BeginTick(world);
        fixed (World* w = &world)
        fixed (CharacterSystem* self = &characters)
        fixed (CharacterContext* c = &ctx)
        {
            var env = new PyCharacterWorld(w, self);
            for (int i = 0; i < characters.Count; i++)
            {
                var s = characters.StepFor(w, self, c, i, dt);
                CharacterUpdate.Initialize(ref rules, ref env, ref s, dt);
                CharacterUpdate.Grounding(ref rules, ref env, ref s);
                rules.ControlVelocity(ref env, ref s);
                CharacterUpdate.MovementAndDecollisions(ref rules, ref env, ref s);
                CharacterUpdate.RecordDeferred(ref s);
            }

            characters.ApplyDeferredOrdered(ref world, c, 1);
        }

        characters.WriteBack(ref world);
    }

    public static (float Forward, bool Grounded) WalkByHand(int ticks)
    {
        var world = FirstScene.CreateWorld(1f / 60f);
        var characters = CharacterSystem.Create();
        var ctx = CharacterContext.Create();
        var inputs = new Buf<BasicInput>(1);
        try
        {
            FirstScene.AddGround(ref world);
            int capsule = world.Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
            int hero = characters.Add(ref world, capsule, new Pose(Q.Identity, new V3(0f, 0.01f, 0f)), Filter.Default, CharacterProperties.Default);
            inputs.Add(new BasicInput { Move = V3.Forward });
            var rules = BasicRules.Create(inputs);
            world.UpdateBroadphase();
            for (int t = 0; t < ticks; t++)
            {
                TickByHand(ref world, ref characters, ref ctx, ref rules, world.FixedDelta);
                world.Step();
            }

            return (characters.States[hero].Pose.pos.z, characters.States[hero].IsGrounded);
        }
        finally
        {
            inputs.Dispose();
            ctx.Dispose();
            characters.Dispose();
            world.Dispose();
        }
    }
}

public struct HeroInput
{
    public V3 Move;
    public bool Jump;
    public bool Sprint;
}

public unsafe struct HeroRules : ICharacterRules
{
    public StepParams StepAndSlope;
    public V3 GravityVector;
    public float Speed;
    public float JumpSpeed;
    public int AirJumps;
    public Buf<HeroInput> Inputs;
    public Buf<int> AirJumpsUsed;

    public static HeroRules Create(Buf<HeroInput> inputs, Buf<int> airJumpsUsed) => new HeroRules
    {
        StepAndSlope = StepParams.Default,
        GravityVector = new V3(0f, -30f, 0f),
        Speed = 6f,
        JumpSpeed = 10f,
        AirJumps = 1,
        Inputs = inputs,
        AirJumpsUsed = airJumpsUsed,
    };

    public readonly StepParams Steps => StepAndSlope;
    public readonly V3 Gravity(ref CharacterStep s) => GravityVector;
    public void UpdateGroundingUp(ref CharacterStep s) => CharacterDefaults.UpdateGroundingUp(ref s);
    public bool CanCollideWithHit(ref CharacterStep s, in BasicHit hit) => CharacterDefaults.CanCollideWithHit(ref s, hit);
    public bool IsGroundedOnHit<W>(ref W world, ref CharacterStep s, in BasicHit hit, GroundingEvaluation evaluation) where W : struct, ICharacterWorld =>
        CharacterDefaults.IsGroundedOnHit(ref this, ref world, ref s, hit, evaluation, StepAndSlope);
    public void OnMovementHit<W>(ref W world, ref CharacterStep s, ref CharacterHit hit, ref V3 remainingDirection, ref float remainingDistance, V3 originalDirection, float hitDistance) where W : struct, ICharacterWorld =>
        CharacterDefaults.OnMovementHit(ref this, ref world, ref s, ref hit, ref remainingDirection, ref remainingDistance, originalDirection, hitDistance, StepAndSlope);
    public void OverrideDynamicHitMasses(ref CharacterStep s, ref BodyMass self, ref BodyMass other, in BasicHit hit) { }
    public void ProjectVelocityOnHits(ref CharacterStep s, ref V3 velocity, ref bool grounded, ref BasicHit groundHit, in V3 originalDirection) =>
        CharacterDefaults.ProjectVelocityOnHits(ref s, ref velocity, ref grounded, ref groundHit, originalDirection, StepAndSlope);

    public void ControlVelocity<W>(ref W world, ref CharacterStep s) where W : struct, ICharacterWorld
    {
        ref var body = ref s.Body;
        var input = Inputs.Ptr[s.Index];
        ref int used = ref AirJumpsUsed.Ptr[s.Index];
        float speed = input.Sprint ? Speed * 1.6f : Speed;
        if (body.IsGrounded)
        {
            used = 0;
            CharacterControl.StandardGroundMoveInterpolated(ref body.RelativeVelocity, input.Move * speed, 15f, s.Dt, body.GroundingUp, body.GroundHit.Normal);
            if (input.Jump) CharacterControl.StandardJump(ref body, body.GroundingUp * JumpSpeed, true, body.GroundingUp);
            return;
        }

        CharacterControl.StandardAirMove(ref body.RelativeVelocity, input.Move * 40f, speed, body.GroundingUp, s.Dt, false);
        if (input.Jump && used < AirJumps)
        {
            used++;
            CharacterControl.StandardJump(ref body, body.GroundingUp * JumpSpeed, true, body.GroundingUp);
        }

        body.RelativeVelocity += GravityVector * s.Dt;
    }
}

public static class BoneBlocks
{
    public static Pose ItemPose(in Pose bone, in Pose grip) => bone * grip;

    public static void FollowPose(ref World world, int item, in Pose target, float dt)
    {
        var now = world.Bodies[item].Pose;
        ref var motion = ref world.MotionRef(item);
        motion.Linear = (target.pos - now.pos) / dt;
        motion.Angular = M.Conjugate(now.rot) * (M.AngularDelta(now.rot, target.rot) / dt);
    }

    public static int Hold(ref World world, int hand, int item, in Pose grip, float breakImpulse)
    {
        world.BodyRef(item).Pose = ItemPose(world.Bodies[hand].Pose, grip);
        var hold = Joint.Fixed(hand, grip, item, Pose.Identity);
        hold.BreakImpulse = breakImpulse;
        return world.AddJoint(hold);
    }

    public static float SwordFollowsAnimatedHand(int ticks)
    {
        var world = FirstScene.CreateWorld(1f / 60f);
        try
        {
            int blade = world.Shapes.AddBox(new V3(0f, 0f, 0.5f), new V3(0.03f, 0.03f, 0.5f), Q.Identity);
            var grip = new Pose(Q.Identity, new V3(0f, -0.08f, 0.02f));
            var hand = HandAt(0);
            int sword = world.AddKinematic(blade, ItemPose(hand, grip), Filter.Default);
            float worst = 0f;
            for (int t = 1; t <= ticks; t++)
            {
                hand = HandAt(t);
                FollowPose(ref world, sword, ItemPose(hand, grip), world.FixedDelta);
                world.Step();
                worst = MathF.Max(worst, M.Distance(world.Bodies[sword].Pose.pos, ItemPose(hand, grip).pos));
            }

            return worst;
        }
        finally
        {
            world.Dispose();
        }
    }

    public static Pose HandAt(long tick)
    {
        float a = tick * 0.05f;
        return new Pose(M.AxisAngle(V3.Up, a), new V3(M.Cos(a) * 0.6f, 1.2f + 0.1f * M.Sin(2f * a), M.Sin(a) * 0.6f));
    }

    public static (float GripError, bool Dropped) RagdollKeepsItsSword(int ticks)
    {
        var world = FirstScene.CreateWorld(1f / 60f);
        try
        {
            FirstScene.AddGround(ref world);
            Span<RagdollBone> bones = stackalloc RagdollBone[Ragdoll.HumanoidBones];
            Span<int> shapes = stackalloc int[Ragdoll.HumanoidBones];
            Span<int> bodies = stackalloc int[Ragdoll.HumanoidBones];
            Span<int> joints = stackalloc int[Ragdoll.HumanoidBones];
            Span<Pose> pose = stackalloc Pose[Ragdoll.HumanoidBones];
            Ragdoll.Humanoid(1.8f, 70f, bones);
            Ragdoll.AddShapes(ref world.Shapes, bones, shapes);
            Ragdoll.BindPose(bones, new Pose(Q.Identity, new V3(0f, 1f, 0f)), pose);
            var body = new Filter(1u, ~0u, -1);
            Ragdoll.Create(ref world, bones, shapes, pose, body, bodies, joints);
            int blade = world.Shapes.AddBox(new V3(0f, 0f, 0.4f), new V3(0.02f, 0.02f, 0.4f), Q.Identity);
            int sword = world.AddDynamic(blade, Pose.Identity, 1.5f, body);
            var grip = new Pose(Q.Identity, new V3(0f, -0.15f, 0f));
            int hold = Hold(ref world, bodies[Ragdoll.LowerArmR], sword, grip, 1000f);
            for (int t = 0; t < ticks; t++) world.Step();
            var want = ItemPose(world.Bodies[bodies[Ragdoll.LowerArmR]].Pose, grip).pos;
            return (M.Distance(world.Bodies[sword].Pose.pos, want), world.Joints[hold].Broken != 0);
        }
        finally
        {
            world.Dispose();
        }
    }
}

public static class RopeBlocks
{
    public static int AddChain(ref World world, V3 top, int links, float linkLength, Span<int> bodies)
    {
        float half = linkLength * 0.5f;
        float r = linkLength * 0.2f;
        int link = world.Shapes.AddCapsule(new V3(0f, r - half, 0f), new V3(0f, half - r, 0f), r);
        var noSelf = new Filter(~0u, ~0u, -7);
        int above = Joint.World;
        var hook = top;
        for (int i = 0; i < links; i++)
        {
            var at = top - new V3(0f, half + i * linkLength, 0f);
            bodies[i] = world.AddDynamic(link, new Pose(Q.Identity, at), 0.5f, noSelf);
            world.AddJoint(Joint.Ball(above, hook, bodies[i], new V3(0f, half, 0f)));
            above = bodies[i];
            hook = new V3(0f, -half, 0f);
        }

        return bodies[links - 1];
    }

    public static int Grapple(ref World world, int body, V3 hook, float length) =>
        world.AddJoint(Joint.Rope(body, V3.Zero, Joint.World, hook, length));

    public static ClothRange HangRope(ref Cloth cloth, V3 top, float length, int segments)
    {
        ClothRange rope = cloth.Rope(top, top - new V3(0f, length, 0f), segments, 0.2f, 0f);
        cloth.Pin(rope.First, top);
        return rope;
    }

    public static (float ChainEnd, float SwingLength, float RopeEnd) Run(int ticks)
    {
        var world = FirstScene.CreateWorld(1f / 60f);
        var cloth = Cloth.Create();
        try
        {
            Span<int> chain = stackalloc int[6];
            int end = AddChain(ref world, new V3(0f, 6f, 0f), 6, 0.5f, chain);
            int bob = BodyBlocks.AddBall(ref world, new V3(5f, 4f, 0f), 0.3f, 2f);
            Grapple(ref world, bob, new V3(3f, 6f, 0f), 3f);
            ClothRange rope = HangRope(ref cloth, new V3(-4f, 12f, 0f), 10f, 40);
            for (int t = 0; t < ticks; t++)
            {
                Cloth.Step(ref cloth, world, world.FixedDelta, 8);
                world.Step();
            }

            return (world.Bodies[end].Pose.pos.y, M.Distance(world.Bodies[bob].Pose.pos, new V3(3f, 6f, 0f)), cloth.Position(rope.Last).y);
        }
        finally
        {
            cloth.Dispose();
            world.Dispose();
        }
    }
}

public static unsafe class RewindBlocks
{
    public static byte[] Save(in World world)
    {
        var bytes = new byte[world.SnapshotSize];
        fixed (byte* p = bytes) world.Capture(p);
        return bytes;
    }

    public static void Load(ref World world, byte[] bytes)
    {
        fixed (byte* p = bytes) world.Restore(p);
    }

    public static World Build()
    {
        var world = FirstScene.CreateWorld(1f / 60f);
        FirstScene.AddGround(ref world);
        for (int i = 0; i < 6; i++) FirstScene.AddCrate(ref world, new V3(i * 1.2f, 0.5f, 0f), 0.5f);
        return world;
    }

    public static void Play(ref World world, int ticks, int kickTick, int kickBody)
    {
        for (int i = 0; i < ticks; i++)
        {
            if (world.Tick == kickTick) BodyBlocks.Kick(ref world, kickBody, new V3(0f, 5f, 0f));
            world.Step();
        }
    }

    public static (ulong Straight, ulong Fixed, ulong Guessed) LateInput()
    {
        var straight = Build();
        var mine = Build();
        try
        {
            Play(ref straight, 120, 40, 3);
            Play(ref mine, 30, -1, 0);
            byte[] at30 = Save(mine);
            Play(ref mine, 90, -1, 0);
            ulong guessed = mine.Digest();
            Load(ref mine, at30);
            Play(ref mine, 90, 40, 3);
            return (straight.Digest(), mine.Digest(), guessed);
        }
        finally
        {
            mine.Dispose();
            straight.Dispose();
        }
    }
}
