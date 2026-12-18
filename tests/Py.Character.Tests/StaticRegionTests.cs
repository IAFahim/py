using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe class StaticRegionTests
{
    sealed class Scene : IDisposable
    {
        public Rig R = new Rig();
        public Buf<BasicInput> Inputs = new Buf<BasicInput>(32);
        public BasicRules Rules;

        public Scene()
        {
            Rules = BasicRules.Create(Inputs);
            R.Box(new V3(0f, -0.5f, 0f), Q.Identity, new V3(200f, 1f, 200f), Motion3.Static);
            for (int k = 0; k < 6; k++) R.Box(new V3(k * 2f - 5f, 0.1f, 3f + k * 0.7f), Rig.Euler(0f, k * 17f, 0f), new V3(1.2f, 0.2f, 1.2f), Motion3.Static);
            for (int k = 0; k < 12; k++)
            {
                int c = R.Character(new V3((k % 6) * 2f - 5f, 0.05f, (k / 6) * 1.5f), Q.Identity);
                Inputs.Add(new BasicInput { Move = M.Normalize(new V3((k % 3) * 0.2f - 0.2f, 0f, 1f)) });
            }
            Rules.Inputs = Inputs;
        }

        public void Dispose()
        {
            Inputs.Dispose();
            R.Dispose();
        }
    }

    [Fact]
    public void CachedStaticRegionsMatchFreshGathersWhileStaticsChange()
    {
        using var a = new Scene();
        using var b = new Scene();
        int wallA = 0, wallB = 0, rampA = 0, rampB = 0;
        for (int t = 0; t < 120; t++)
        {
            if (t == 20)
            {
                wallA = a.R.Box(new V3(0f, 1f, 9f), Q.Identity, new V3(14f, 2f, 0.5f), Motion3.Static);
                wallB = b.R.Box(new V3(0f, 1f, 9f), Q.Identity, new V3(14f, 2f, 0.5f), Motion3.Static);
                rampA = a.R.Box(new V3(30f, 0f, 30f), Q.Identity, new V3(3f, 0.4f, 3f), Motion3.Static);
                rampB = b.R.Box(new V3(30f, 0f, 30f), Q.Identity, new V3(3f, 0.4f, 3f), Motion3.Static);
            }
            if (t == 60)
            {
                a.R.World.SetStaticPose(rampA, new Pose(Rig.Euler(-8f, 0f, 0f), new V3(0f, 0f, 6f)));
                b.R.World.SetStaticPose(rampB, new Pose(Rig.Euler(-8f, 0f, 0f), new V3(0f, 0f, 6f)));
                a.R.World.UpdateBroadphase();
                b.R.World.UpdateBroadphase();
            }
            if (t == 90)
            {
                a.R.World.SetStaticPose(wallA, new Pose(Q.Identity, new V3(0f, 1f, -40f)));
                b.R.World.SetStaticPose(wallB, new Pose(Q.Identity, new V3(0f, 1f, -40f)));
                a.R.World.UpdateBroadphase();
                b.R.World.UpdateBroadphase();
            }
            a.R.Tick(ref a.Rules);
            b.R.System.StaticEpoch++;
            b.R.Tick(ref b.Rules);
            for (int k = 0; k < a.R.System.States.Length; k++)
            {
                Assert.Equal(a.R.S(k).Pose.pos, b.R.S(k).Pose.pos);
                Assert.Equal(a.R.S(k).RelativeVelocity, b.R.S(k).RelativeVelocity);
            }
            if (t == 85)
            {
                int blocked = 0;
                for (int k = 0; k < a.R.System.States.Length; k++) blocked += a.R.S(k).Pose.pos.z < 9f ? 1 : 0;
                Assert.True(blocked >= 6, $"blocked {blocked}");
            }
        }
        int cached = 0;
        for (int k = 0; k < a.R.System.StaticRegions.Length; k++) cached += a.R.System.StaticRegions[k].Epoch == a.R.System.StaticEpoch ? 1 : 0;
        Assert.True(cached > 0);
        float far = 0f;
        for (int k = 0; k < a.R.System.States.Length; k++) far = M.Max(far, a.R.S(k).Pose.pos.z);
        Assert.True(far > 12f, $"far {far}");
    }
}
