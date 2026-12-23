using Py;
using Py.Character;

namespace Py.Examples;

public static unsafe class TimelineBlocks
{
    public const uint Floor = 1u;
    public const uint Wall = 4u;
    public const uint Player = 2u;

    public static int AddPlayer(ref World world, V3 at)
    {
        int ball = world.Shapes.AddSphere(V3.Zero, 0.5f);
        return world.AddDynamic(ball, new Pose(Q.Identity, at), 1f, new Filter(Player, Floor | Wall | Player));
    }

    public static void Ghost(ref Scopes scopes, ulong clip, int body, long tick)
    {
        scopes.Begin(clip, body, ScopeSlots.CollidesWith, ScopeOp.AndNot, Wall, until: tick + 1);
    }

    public static void HalfGravity(ref Scopes scopes, ulong clip, int body)
    {
        scopes.BeginFloat(clip, body, ScopeSlots.GravityFactor, ScopeOp.MulFloat, 0.5f);
    }

    public static void Frozen(ref Scopes scopes, ulong clip, int body)
    {
        scopes.Begin(clip, body, ScopeSlots.Mode, ScopeOp.Or, Modes.Frozen, order: 10);
    }

    public static void Jump(ref World world, int body, float speed)
    {
        world.SetVelocityAlong(body, new V3(0f, 1f, 0f), speed);
    }

    public static void Wind(ref World world, int body, V3 acceleration)
    {
        world.AddAcceleration(body, acceleration);
    }

    public static void Tick(ref World world, ref Scopes scopes, int body, float jump)
    {
        world.ResolveScopes(ref scopes);
        if (jump > 0f) Jump(ref world, body, jump);
        world.Step();
    }

    public static float RunSpeed(in Scopes scopes, int character, float authored)
    {
        return scopes.Value(character, ScopeSlots.User, authored);
    }

    public static void CharacterJump(ref CharacterSystem characters, int character, float speed)
    {
        ref var state = ref characters.States[character];
        state.RelativeVelocity = Kicks.SetAlong(state.RelativeVelocity, state.GroundingUp, speed);
    }

    public static void Heavy(ref CharacterSystem characters, ref Scopes scopes, ulong clip, int character, long tick)
    {
        scopes.BeginFloat(clip, character, ScopeSlots.CharacterMass, ScopeOp.MulFloat, 3f);
        characters.ResolveScopes(ref scopes, tick);
    }

    public static void Save(in World world, in Scopes scopes, byte* worldBytes, ref Scopes savedScopes)
    {
        world.Capture(worldBytes);
        scopes.CopyTo(ref savedScopes);
    }

    public static void Load(ref World world, ref Scopes scopes, byte* worldBytes, in Scopes savedScopes)
    {
        world.Restore(worldBytes);
        savedScopes.CopyTo(ref scopes);
    }

    public static float GhostThroughAWall(int ghostTicks)
    {
        var world = World.Create();
        var scopes = Scopes.Create();
        try
        {
            int slab = world.Shapes.AddBox(V3.Zero, new V3(20f, 0.5f, 20f), Q.Identity);
            int panel = world.Shapes.AddBox(V3.Zero, new V3(0.25f, 3f, 20f), Q.Identity);
            world.AddStatic(slab, new Pose(Q.Identity, new V3(0f, -0.5f, 0f)), new Filter(Floor, ~0u));
            world.AddStatic(panel, new Pose(Q.Identity, new V3(3f, 3f, 0f)), new Filter(Wall, ~0u));
            int player = AddPlayer(ref world, new V3(0f, 0.5f, 0f));
            const ulong clip = 1;
            for (int t = 0; t < 90; t++)
            {
                if (t >= 20 && t < 20 + ghostTicks) Ghost(ref scopes, clip, player, world.Tick);
                world.ResolveScopes(ref scopes);
                world.SetVelocityAlong(player, new V3(1f, 0f, 0f), 4f);
                world.Step();
            }
            return world.Bodies[player].Pose.pos.x;
        }
        finally
        {
            scopes.Dispose();
            world.Dispose();
        }
    }
}
