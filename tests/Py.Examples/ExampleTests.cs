using Py;
using Xunit;

namespace Py.Examples;

public class ExampleTests
{
    [Fact]
    public void TheLoopGivesTheSameDigestOnOneAndFourWorkers()
    {
        Assert.Equal(DeterministicLoop.Run(240, 1), DeterministicLoop.Run(240, 4));
    }

    [Fact]
    public void RestoringASnapshotReplaysBitForBit()
    {
        Assert.True(DeterministicLoop.ReplayMatches(180));
    }

    [Fact]
    public void DesyncCheckFindsTheFirstDifferentDigest()
    {
        var mine = new ulong[100];
        var theirs = new ulong[100];
        for (int i = 70; i < 100; i++) theirs[i] = 1ul;
        Assert.Equal(70, DeterministicLoop.FirstDesync(mine, theirs, 10));
        Assert.Equal(-1, DeterministicLoop.FirstDesync(mine, mine, 10));
    }

    [Fact]
    public void RollbackWithLateInputsEndsOnTheStraightRun()
    {
        ulong rolled = Rollback.Run(230, 6, out int rollbacks);
        Assert.True(rollbacks >= 7, $"rollbacks {rollbacks}");
        Assert.Equal(DeterministicLoop.Run(230, 1), rolled);
        Assert.Equal(rolled, Rollback.Run(230, 0, out int none));
        Assert.Equal(0, none);
    }

    [Fact]
    public void ACarDrivesOff()
    {
        Assert.True(Cars.Drive(180) > 10f);
    }

    [Fact]
    public void ThePredictedCarMatchesTheServer()
    {
        var r = PredictedRace.Run(300);
        Assert.True(r.Synced);
        Assert.True(r.Corrections > 100, $"corrections {r.Corrections}");
        Assert.Equal(0f, r.LastError);
        Assert.True(r.Travelled > 20f, $"travelled {r.Travelled}");
        Assert.True(r.RemoteVisible);
    }

    [Fact]
    public void QuantisedStateKeepsTheClientOnTheServerAndIsSmall()
    {
        var (match, bytes, snapshot) = StateSync.Run(48, 120);
        Assert.True(match);
        Assert.True(bytes * 4 < snapshot, $"{bytes} vs {snapshot}");
    }

    [Fact]
    public void ADeltaAgainstTheAckedBaselineRebuildsTheServerWorld()
    {
        var (match, delta, snapshot) = Deltas.SendOneDelta();
        Assert.True(match);
        Assert.True(delta * 2 < snapshot, $"{delta} vs {snapshot}");
    }

    [Fact]
    public void AShotAtThePastHitsWhereTheTargetWas()
    {
        var (past, present) = LagCompensation.Run();
        Assert.True(past);
        Assert.False(present);
    }

    [Fact]
    public void SmoothingHidesTheCorrectionAndDecaysToZero()
    {
        var a = new Pose(Q.Identity, V3.Zero);
        var b = new Pose(Q.Identity, new V3(2f, 0f, 0f));
        Assert.Equal(1f, Smoothing.Render(a, b, 0.5f).pos.x, 5);
        var (jump, settled) = Smoothing.Correct();
        Assert.True(jump < 1e-4f, $"jump {jump}");
        Assert.True(settled);
    }

    [Fact]
    public void TheHeroWalksAndJumps()
    {
        var (forward, peak, grounded) = Platforming.Run(120);
        Assert.True(forward > 3f, $"forward {forward}");
        Assert.True(peak > 0.8f, $"peak {peak}");
        Assert.True(grounded);
    }

    [Fact]
    public void TheGenericBackendPathMovesTheHeroExactlyLikeTheWorldPath()
    {
        Assert.Equal(Platforming.Run(120), Platforming.Run(120, backend: true));
    }

    [Fact]
    public void TheRagdollFallsAndStaysOnTheGround()
    {
        var (start, end, lowest) = Ragdolls.Drop(180);
        Assert.True(end < start - 0.3f, $"pelvis {start} to {end}");
        Assert.True(lowest > -0.05f, $"lowest {lowest}");
    }

    [Fact]
    public void AHalfDensityBoxFloatsAtHalfDepth()
    {
        float depth = Volumes.FloatingDepth(600);
        Assert.InRange(depth, 0.45f, 0.55f);
    }

    [Fact]
    public void TheBlastPushesAwayAndThePlanetPullsIn()
    {
        var (kick, fall) = Volumes.BlastAndPlanet();
        Assert.True(kick.x > 0.5f, $"kick {kick.x}");
        Assert.True(fall > 0.1f, $"fall {fall}");
    }

    [Fact]
    public void TheProjectileHitsTheWall()
    {
        var (body, wall, alive) = Shooting.Projectile();
        Assert.Equal(wall, body);
        Assert.Equal(0, alive);
    }

    [Fact]
    public void OnlyTheBulletStopsAtTheThinPlate()
    {
        Assert.True(Shooting.Bullet(false) > 2.6f);
        Assert.True(Shooting.Bullet(true) < 2.6f);
    }

    [Fact]
    public void TheBoulderBreaksTheWall()
    {
        var (breaks, pieces) = Destruction.BreakWall();
        Assert.Equal(1, breaks);
        Assert.Equal(12, pieces);
    }

    [Fact]
    public void TheRopeHoldsTheCrate()
    {
        var (height, pushes) = RopesAndCloth.HangCrate(600);
        Assert.InRange(height, 7.6f, 7.8f);
        Assert.Equal(1, pushes);
    }

    [Fact]
    public void TheMeshCubeRestsOnAFace()
    {
        Assert.InRange(MeshBodies.DropCube(240), 0.48f, 0.52f);
    }

    [Fact]
    public void TheMotorSpinsAndTheRopeHolds()
    {
        var (spin, length) = Joints.MotorAndRope(180);
        Assert.InRange(spin, -2.1f, -1.9f);
        Assert.InRange(length, 1.5f, 2.05f);
    }

    [Fact]
    public void TheTriggerReportsEnterAndLeaveAndFiltersSeparateLayers()
    {
        var (enter, leave, ignored) = Triggers.Run();
        Assert.Equal(1, enter);
        Assert.Equal(1, leave);
        Assert.True(ignored);
    }

    [Fact]
    public void TunedWorldsAgreeAcrossWorkersAndFallAsleep()
    {
        var one = Performance.Tuned(300, 1);
        var four = Performance.Tuned(300, 4);
        Assert.Equal(one.Digest, four.Digest);
        Assert.True(one.Awake < 33, $"awake {one.Awake}");
    }

    [Fact]
    public void RangeKernelsOnThreadsMatchOneCall()
    {
        Assert.True(Performance.RangesMatchOneCall(64, 90));
    }
}
