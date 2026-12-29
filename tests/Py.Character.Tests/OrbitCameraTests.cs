using System;
using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public class OrbitCameraTests
{
    [Fact]
    public void TurnClampsPitchWrapsYawAndClampsZoom()
    {
        var cam = new OrbitCamera { Distance = 5f };
        var s = OrbitSettings.Default;
        OrbitCameras.Turn(ref cam, s, 4f, 3f, 20f);
        Assert.InRange(cam.Yaw, -M.Pi, M.Pi);
        Assert.InRange(cam.Yaw, 4f - M.TwoPi - 1e-5f, 4f - M.TwoPi + 1e-5f);
        Assert.Equal(s.MaxPitch, cam.Pitch);
        Assert.Equal(s.MaxDistance, cam.Distance);
        OrbitCameras.Turn(ref cam, s, 0f, -10f, -20f);
        Assert.Equal(s.MinPitch, cam.Pitch);
        Assert.Equal(s.MinDistance, cam.Distance);
    }

    [Theory]
    [InlineData(0f, 8f, 2f, -2.8495559f)]
    [InlineData(0f, -8f, 2f, 2.8495559f)]
    [InlineData(1.5f, 12.5f, 1f, 1.4336294f)]
    [InlineData(-1.5f, -12.5f, 1f, -1.4336294f)]
    public void AccumulatedTurnKeepsYawWrappedInOneCall(float start, float yaw, float speed, float expected)
    {
        var cam = new OrbitCamera { Yaw = start, Distance = 5f, Free = 3.25f };
        var s = OrbitSettings.Default;
        s.RotationSpeed = speed;
        OrbitCameras.Turn(ref cam, s, yaw, 3f, 20f);
        Assert.InRange(cam.Yaw, -M.Pi, M.Pi);
        Assert.InRange(cam.Yaw, expected - 1e-5f, expected + 1e-5f);
        Assert.Equal(s.MaxPitch, cam.Pitch);
        Assert.Equal(s.MaxDistance, cam.Distance);
        Assert.Equal(3.25f, cam.Free);
        float before = cam.Yaw;
        OrbitCameras.Turn(ref cam, s, 0f, 0f, 0f);
        Assert.Equal(BitConverter.SingleToInt32Bits(before), BitConverter.SingleToInt32Bits(cam.Yaw));
    }

    [Theory]
    [InlineData(0f, 1f)]
    [InlineData(0f, 4f)]
    [InlineData(0f, -4f)]
    [InlineData(M.Pi, 0f)]
    [InlineData(-M.Pi, 0f)]
    [InlineData(1.5f, -2f)]
    public void OrdinaryTurnKeepsPriorYawBits(float start, float yaw)
    {
        float expected = start + yaw;
        if (expected > M.Pi) expected -= M.TwoPi;
        else if (expected < -M.Pi) expected += M.TwoPi;
        var cam = new OrbitCamera { Yaw = start, Distance = 5f };
        var s = OrbitSettings.Default;
        OrbitCameras.Turn(ref cam, s, yaw, 0f, 0f);
        Assert.Equal(BitConverter.SingleToInt32Bits(expected), BitConverter.SingleToInt32Bits(cam.Yaw));
    }

    [Fact]
    public void FiniteTurnsPreserveThePrincipalAngleAndPreviouslyValidBits()
    {
        int cases = 0, preserved = 0, multiple = 0;
        const double period = 2d * Math.PI;

        void CheckTurn(float start, float yaw, float speed)
        {
            int index = cases++;
            float pitch = (index % 7 - 3) * 0.8f;
            float zoom = (index % 9 - 4) * 2.25f;
            var cam = new OrbitCamera { Yaw = start, Pitch = 0.2f, Distance = 5f, Free = 3.25f };
            var s = OrbitSettings.Default;
            s.RotationSpeed = speed;
            s.ZoomSpeed = 0.75f;
            float angle = start + yaw * speed;
            float old = angle;
            if (old > M.Pi) old -= M.TwoPi;
            else if (old < -M.Pi) old += M.TwoPi;
            float pitchExpected = Math.Clamp(cam.Pitch + pitch * s.RotationSpeed, s.MinPitch, s.MaxPitch);
            float zoomExpected = Math.Clamp(cam.Distance + zoom * s.ZoomSpeed, s.MinDistance, s.MaxDistance);

            OrbitCameras.Turn(ref cam, s, yaw, pitch, zoom);
            Assert.InRange(cam.Yaw, -M.Pi, M.Pi);
            double reference = Math.IEEERemainder((double)angle, period);
            double residual = Math.IEEERemainder((double)cam.Yaw - reference, period);
            Assert.InRange(residual, -1e-5d, 1e-5d);
            if (old >= -M.Pi && old <= M.Pi)
            {
                preserved++;
                Assert.Equal(BitConverter.SingleToInt32Bits(old), BitConverter.SingleToInt32Bits(cam.Yaw));
            }
            else multiple++;
            Assert.Equal(BitConverter.SingleToInt32Bits(pitchExpected), BitConverter.SingleToInt32Bits(cam.Pitch));
            Assert.Equal(BitConverter.SingleToInt32Bits(zoomExpected), BitConverter.SingleToInt32Bits(cam.Distance));
            Assert.Equal(3.25f, cam.Free);
            float before = cam.Yaw;
            OrbitCameras.Turn(ref cam, s, 0f, 0f, 0f);
            Assert.Equal(BitConverter.SingleToInt32Bits(before), BitConverter.SingleToInt32Bits(cam.Yaw));
        }

        foreach (float start in new[] { -M.Pi, -1.25f, 0f, 1.25f, M.Pi })
            for (int step = -16; step <= 16; step++)
                foreach (float speed in new[] { 0.5f, 1f, 2f })
                    CheckTurn(start, step * 0.75f, speed);

        foreach (float sign in new[] { -1f, 1f })
            for (int n = 1; n <= 9; n += 2)
            {
                float edge = sign * n * M.Pi;
                float below = MathF.BitDecrement(edge);
                float above = MathF.BitIncrement(edge);
                CheckTurn(0f, MathF.BitDecrement(below), 1f);
                CheckTurn(0f, below, 1f);
                CheckTurn(0f, edge, 1f);
                CheckTurn(0f, above, 1f);
                CheckTurn(0f, MathF.BitIncrement(above), 1f);
            }

        Assert.Equal(545, cases);
        Assert.Equal(371, preserved);
        Assert.Equal(174, multiple);
    }

    [Fact]
    public void PositivePitchLooksDownFromAbove()
    {
        var rot = OrbitCameras.Rotation(V3.Up, V3.Forward, 0f, 0.5f);
        var pose = OrbitCameras.Place(new V3(0f, 1f, 0f), rot, 4f);
        Assert.True(pose.pos.y > 2f && pose.pos.z < 0f, $"camera at {pose.pos.y} {pose.pos.z}");
        Assert.InRange(M.Distance(pose.pos, new V3(0f, 1f, 0f)), 3.999f, 4.001f);
    }

    [Fact]
    public void AWallPullsTheCameraInAndItEasesBackOut()
    {
        var w = World.Create();
        try
        {
            int wallShape = w.Shapes.AddBox(V3.Zero, new V3(5f, 5f, 0.25f), Q.Identity);
            int wall = w.AddStatic(wallShape, new Pose(Q.Identity, new V3(0f, 1f, -3f)), Filter.Default);
            int me = w.Shapes.AddCapsule(new V3(0f, 0.3f, 0f), new V3(0f, 1.5f, 0f), 0.3f);
            int player = w.AddKinematic(me, Pose.Identity, Filter.Default);
            int probe = w.Shapes.AddSphere(V3.Zero, 0.2f);
            w.UpdateBroadphase();
            var cam = new OrbitCamera { Distance = 6f, Free = 6f };
            var s = OrbitSettings.Default;
            var target = new V3(0f, 1f, 0f);
            var pose = OrbitCameras.Update(ref cam, s, w, probe, target, V3.Up, V3.Forward, Filter.Default, player, 1f / 60f);
            Assert.InRange(cam.Free, 2.5f, 2.56f);
            Assert.True(pose.pos.z > -2.75f, $"camera behind the wall at {pose.pos.z}");
            w.Remove(wall);
            w.UpdateBroadphase();
            float before = cam.Free;
            OrbitCameras.Update(ref cam, s, w, probe, target, V3.Up, V3.Forward, Filter.Default, player, 1f / 60f);
            Assert.True(cam.Free > before && cam.Free < 6f, $"free {cam.Free}");
            for (int t = 0; t < 120; t++) OrbitCameras.Update(ref cam, s, w, probe, target, V3.Up, V3.Forward, Filter.Default, player, 1f / 60f);
            Assert.InRange(cam.Free, 5.99f, 6f);
            Assert.Equal(2f, OrbitCameras.Smooth(5f, 2f, 10f, 1f / 60f));
            Assert.Equal(6f, OrbitCameras.Obstruct(w, probe, target, V3.Back, 6f, Filter.Default, player));
        }
        finally
        {
            w.Dispose();
        }
    }
}
