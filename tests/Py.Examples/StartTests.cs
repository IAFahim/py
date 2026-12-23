using System.Reflection;
using Py;
using UnityEngine;
using Xunit;

namespace Py.Examples;

public class StartTests
{
    [Fact]
    public void ARaisedBarrierKeepsItsIdentityAndClearsTheLane()
    {
        var world = FirstScene.CreateWorld(1f / 60f);
        try
        {
            var size = new V3(1f, 1f, 0.1f);
            int closed = world.Shapes.AddBox(new V3(0f, 1f, 0f), size, Q.Identity);
            int open = world.Shapes.AddBox(new V3(0f, 4f, 0f), size, Q.Identity);
            int barrier = world.AddStatic(closed, Pose.Identity, Filter.Default);
            world.Step();
            Assert.True(BodyBlocks.SetBarrier(ref world, barrier, open, closed, 0, true));
            world.UpdateBroadphase();
            Assert.Equal(open, world.BodyRef(barrier).Shape);
            Assert.Equal(3f, world.Bounds[barrier].min.y, 3);
            Assert.True(BodyBlocks.SetBarrier(ref world, barrier, open, closed, 0, false));
            world.Step();
            Assert.Equal(closed, world.BodyRef(barrier).Shape);
            Assert.Equal(0f, world.Bounds[barrier].min.y, 3);
        }
        finally
        {
            world.Dispose();
        }
    }

    [Fact]
    public void TheFirstCrateFallsAndRestsOnTheGround()
    {
        float y = FirstScene.DropOneCrate(240);
        Assert.InRange(y, 0.45f, 0.55f);
    }

    [Fact]
    public void TheUnitySceneMovesItsTransforms()
    {
        var scene = new PyScene();
        var crate = new Transform { position = new Vector3(0f, 4f, 0f) };
        scene.crates = new[] { crate };
        Call(scene, "Awake");
        for (int t = 0; t < 200; t++) Call(scene, "FixedUpdate");
        Assert.InRange(crate.position.y, 0.45f, 0.55f);
        Assert.InRange(crate.rotation.w, 0.99f, 1.01f);
        Call(scene, "OnDestroy");
    }

    static void Call(PyScene scene, string name) =>
        typeof(PyScene).GetMethod(name, BindingFlags.Instance | BindingFlags.NonPublic)!.Invoke(scene, null);

    [Fact]
    public void BodyBlocksDoWhatTheyAreCalled()
    {
        var r = BodyBlocks.Run(180);
        Assert.InRange(r.BallY, 0.2f, 3f);
        Assert.InRange(r.PillY, -0.05f, 0.3f);
        Assert.InRange(r.RockY, -0.1f, 0.3f);
        Assert.InRange(r.TableY, -0.05f, 0.15f);
        Assert.InRange(r.PlatformX, 2.9f, 3.1f);
        Assert.True(r.KickedZ > -5.5f, $"kicked {r.KickedZ}");
    }

    [Fact]
    public void JointBlocksHoldSwingAndBreak()
    {
        var r = JointBlocks.Run();
        Assert.InRange(r.DoorAngle, 0.4f, 0.55f);
        Assert.InRange(r.LampDrop, 0.5f, 1.05f);
        Assert.True(r.HeldBeforeHit);
        Assert.True(r.BrokeAfterHit);
    }

    [Fact]
    public void QueryBlocksFindWhatIsThere()
    {
        var r = QueryBlocks.Run();
        Assert.InRange(r.Ground, -0.01f, 0.01f);
        Assert.True(r.Sees);
        Assert.True(r.Blocked);
        Assert.Equal(3, r.Pierced);
        Assert.InRange(r.CastAt, 4.4f, 4.6f);
        Assert.Equal(3, r.Boxed);
        Assert.InRange(r.Near, 0.44f, 0.47f);
    }

    [Fact]
    public void TheBasicCharacterWalksJumpsAndLands()
    {
        var r = CharacterBlocks.Walk(120);
        Assert.True(r.Forward > 10f, $"forward {r.Forward}");
        Assert.True(r.Grounded);
    }

    [Fact]
    public void CustomRulesGiveADoubleJump()
    {
        var r = CharacterBlocks.DoubleJump(120);
        Assert.Equal(2, r.Jumps);
        Assert.True(r.Peak > 2.5f, $"peak {r.Peak}");
    }

    [Fact]
    public void FarCharactersUpdateLessOftenAndStillWalk()
    {
        var r = CharacterBlocks.CrowdWithFarCharacters(120);
        Assert.True(r.HeroForward > 5f, $"forward {r.HeroForward}");
        Assert.Equal(40, r.Grounded);
        Assert.True(r.Skipped > 40 * 120 / 4, $"skipped {r.Skipped}");
    }

    [Fact]
    public void AHandBuiltUpdateWalksLikeTheFullOne()
    {
        var r = CharacterBlocks.WalkByHand(120);
        Assert.True(r.Forward > 10f, $"forward {r.Forward}");
        Assert.True(r.Grounded);
    }

    [Fact]
    public void AnItemFollowsAnAnimatedBone()
    {
        Assert.True(BoneBlocks.SwordFollowsAnimatedHand(120) < 1e-3f);
    }

    [Fact]
    public void ARagdollKeepsItsSwordInHand()
    {
        var r = BoneBlocks.RagdollKeepsItsSword(180);
        Assert.False(r.Dropped);
        Assert.True(r.GripError < 0.05f, $"grip error {r.GripError}");
    }

    [Fact]
    public void ChainsHangAndRopesHoldLength()
    {
        var r = RopeBlocks.Run(240);
        Assert.InRange(r.ChainEnd, 3.1f, 3.4f);
        Assert.True(r.SwingLength < 3.05f, $"swing {r.SwingLength}");
        Assert.InRange(r.RopeEnd, 1.5f, 2.3f);
    }

    [Fact]
    public void RewindingWithTheLateInputMatchesTheStraightRun()
    {
        var r = RewindBlocks.LateInput();
        Assert.Equal(r.Straight, r.Fixed);
        Assert.NotEqual(r.Straight, r.Guessed);
    }
}
