using Py;
using Xunit;

namespace Py.Examples;

public static class PoweredRagdoll
{
    public static void PowerTick(ref World world, ReadOnlySpan<int> joints, int pelvis,
        ReadOnlySpan<Q> targetLocal, ReadOnlySpan<BoneGains> gains, Pose animatedPelvis, long hitTick)
    {
        float strength = M.Clamp((world.Tick - hitTick - 4) / 12f, 0f, 1f);
        Ragdoll.Drive(ref world, joints, targetLocal, gains, strength);
        Ragdoll.PullRoot(ref world, pelvis, animatedPelvis, world.FixedDelta, 800f, 120f, 1600f * strength);
        world.Step();
    }
}

public class PoweredRagdollExampleTests
{
    [Fact]
    public void HitReleasesTheDriveBeforeItBlendsBackIn()
    {
        const int count = Ragdoll.HumanoidBones;
        const int arm = Ragdoll.UpperArmR;
        var world = World.Create(count + 1);
        try
        {
            Span<RagdollBone> bones = stackalloc RagdollBone[count];
            Span<int> shapes = stackalloc int[count];
            Span<int> bodies = stackalloc int[count];
            Span<int> joints = stackalloc int[count];
            Span<Pose> poses = stackalloc Pose[count];
            Span<BoneGains> gains = stackalloc BoneGains[count];
            Span<Q> targetLocal = stackalloc Q[count];
            Ragdoll.Humanoid(1.8f, 70f, bones);
            Ragdoll.AddShapes(ref world.Shapes, bones, shapes);
            Ragdoll.BindPose(bones, new Pose(Q.Identity, V3.Up), poses);
            Ragdoll.Create(ref world, bones, shapes, poses, new Filter(~0u, ~0u, -1), bodies, joints);
            for (int i = 0; i < count; i++)
            {
                float mass = bones[i].Mass;
                gains[i] = new BoneGains { Stiffness = 140f * mass, Damping = 15f * mass, MaxTorque = 60f * mass };
                targetLocal[i] = bones[i].Local.rot;
            }
            targetLocal[arm] *= M.AxisAngle(V3.Forward, -0.3f);

            Pose pelvis = poses[Ragdoll.Pelvis];
            int root = bodies[Ragdoll.Pelvis];
            world.Gravity = V3.Zero;
            while (world.Tick < 90) PoweredRagdoll.PowerTick(ref world, joints, root, targetLocal, gains, pelvis, -30);
            var before = world.Bodies[bodies[arm]].Pose;
            long hit = world.Tick;
            world.AddPush(new Push { Body = bodies[arm], Impulse = new V3(0f, -4f, 2f) });
            PoweredRagdoll.PowerTick(ref world, joints, root, targetLocal, gains, pelvis, hit);
            Assert.Equal((byte)0, world.Joints[joints[arm]].EnableDrive);
            Assert.True(M.Length(world.Bodies[bodies[arm]].Pose.pos - before.pos) > 0.005f);
            while (world.Tick < hit + 100) PoweredRagdoll.PowerTick(ref world, joints, root, targetLocal, gains, pelvis, hit);
            var parent = world.Bodies[bodies[bones[arm].Parent]].Pose;
            Assert.Equal(gains[arm].MaxTorque, world.Joints[joints[arm]].Drive.MaxTorque);
            Assert.InRange(M.Length(M.AngularDelta(parent.rot * targetLocal[arm], world.Bodies[bodies[arm]].Pose.rot)), 0f, 0.08f);
        }
        finally { world.Dispose(); }
    }
}
