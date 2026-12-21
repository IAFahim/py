using System.Reflection;
using Py;
using UnityEngine;
using Xunit;

namespace Py.Examples;

public class ReadmeTests
{
    [Fact]
    public void TheBallFallsAndRestsOnTheFloor()
    {
        Assert.InRange(Readme.DropABall(), 0.45f, 0.55f);
    }

    [Fact]
    public void TheRayStopsOnTheFloor()
    {
        var (hit, height, body) = Readme.RayDown();
        Assert.True(hit);
        Assert.Equal(0, body);
        Assert.InRange(height, -0.001f, 0.001f);
    }

    [Fact]
    public void TheCharacterSlidesAlongTheWall()
    {
        var (feet, grounded) = Readme.WalkIntoAWall(90);
        Assert.True(grounded);
        Assert.InRange(feet.z, 1.9f, 2.01f);
        Assert.True(feet.x > 8f, $"x {feet.x}");
        Assert.InRange(feet.y, -0.01f, 0.05f);
    }

    [Fact]
    public void TheUnityComponentMovesItsBalls()
    {
        var scene = new PyBalls();
        var left = new Transform { position = new Vector3(-2f, 3f, 0f) };
        var right = new Transform { position = new Vector3(2f, 6f, 0f) };
        scene.balls = new[] { left, right };
        Call(scene, "Awake");
        for (int t = 0; t < 250; t++) Call(scene, "FixedUpdate");
        Assert.InRange(left.position.y, 0.45f, 0.55f);
        Assert.InRange(right.position.y, 0.45f, 0.55f);
        Assert.InRange(left.position.x, -2.01f, -1.99f);
        Assert.InRange(right.position.x, 1.99f, 2.01f);
        Call(scene, "OnDestroy");
    }

    static void Call(PyBalls scene, string name) =>
        typeof(PyBalls).GetMethod(name, BindingFlags.Instance | BindingFlags.NonPublic)!.Invoke(scene, null);
}
