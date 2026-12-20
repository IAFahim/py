using UnityEngine;
using Xunit;

namespace Py.Unity.Tests;

public class BodyGeometryTests
{
    static void Near(V3 expected, V3 actual) => Assert.InRange(M.Distance(expected, actual), 0f, 1e-5f);

    [Theory]
    [InlineData(PyShapeKind.Box)]
    [InlineData(PyShapeKind.Sphere)]
    [InlineData(PyShapeKind.Capsule)]
    [InlineData(PyShapeKind.Cylinder)]
    public void MetreHandlesRoundTripThroughScaledBodyDefinition(PyShapeKind kind)
    {
        var body = ScriptableObject.CreateInstance<PyBodyAsset>();
        body.Shape = kind;
        body.Height = 3f;
        body.Radius = 0.4f;
        body.BoxSize = new Vector3(4f, 5f, 6f);
        var scale = new Vector3(-2f, 4f, -3f);
        var handles = new PyBodyGeometry
        {
            Center = new V3(-6f, 1f, 3f),
            BoxSize = new V3(7f, 6f, 5f),
            Radius = 1.5f,
            Height = 7.25f
        };
        Assert.True(handles.TryUnscale(kind, scale, out var local));
        local.Apply(body);
        Near(new V3(-3f, 0.25f, 1f), PyAuthoringMath.ToPy(body.Center));
        var result = PyBodyGeometry.Scaled(body, scale);
        Near(handles.Center, result.Center);
        if (kind == PyShapeKind.Box)
        {
            Near(handles.BoxSize, result.BoxSize);
            Assert.Equal(0.4f, body.Radius);
        }
        else
        {
            Assert.Equal(1.5f, result.Radius, 5);
            Assert.Equal(kind == PyShapeKind.Sphere ? 0.375f : 0.5f, body.Radius);
            Assert.Equal(4f, body.BoxSize.x);
        }
        if (kind == PyShapeKind.Capsule || kind == PyShapeKind.Cylinder)
            Assert.Equal(7.25f, result.Height, 5);
        else Assert.Equal(3f, body.Height);
    }

    [Theory]
    [InlineData(PyShapeKind.Box)]
    [InlineData(PyShapeKind.Sphere)]
    [InlineData(PyShapeKind.Capsule)]
    [InlineData(PyShapeKind.Cylinder)]
    public void EnclosesEveryPointIncludingBoxCornersAndCapsuleShoulders(PyShapeKind kind)
    {
        var center = new V3(-5f, 0.25f, 12f);
        V3[] cloud =
        [
            center + V3.Up * 4f, center - V3.Up * 4f,
            center + new V3(3f, 2f, 4f), center - new V3(3f, 2f, 4f)
        ];
        Assert.True(PyBodyGeometry.TryFit(kind, cloud, out var fit));
        Near(center, fit.Center);
        if (kind == PyShapeKind.Box) Near(new V3(6f, 8f, 8f), fit.BoxSize);
        else if (kind == PyShapeKind.Sphere) Assert.Equal(MathF.Sqrt(29f), fit.Radius);
        else
        {
            Assert.Equal(5f, fit.Radius);
            Assert.Equal(kind == PyShapeKind.Cylinder ? 8f : 14f, fit.Height);
        }
        var scale = new Vector3(-3f, 0.5f, 2f);
        Assert.True(fit.TryUnscale(kind, scale, out var local));
        var body = ScriptableObject.CreateInstance<PyBodyAsset>();
        body.Shape = kind;
        local.Apply(body);
        var baked = body.ToDefinition(default, Quaternion.identity, scale);
        foreach (var point in cloud)
        {
            var delta = M.Abs(point - baked.Center);
            if (kind == PyShapeKind.Box)
            {
                Assert.True(delta.x <= baked.Size.x && delta.y <= baked.Size.y && delta.z <= baked.Size.z);
                continue;
            }
            if (kind == PyShapeKind.Cylinder) Assert.True(delta.y <= baked.Size.y);
            delta.y = kind == PyShapeKind.Cylinder ? 0f : M.Max(0f, delta.y - baked.Size.y);
            Assert.True(M.Length(delta) <= baked.Size.x + 1e-5f);
        }
    }

    [Fact]
    public void ClampUsesTheScaledCapsuleDiameterAndRejectsUnsafeInput()
    {
        var scale = new Vector3(4f, 0.5f, -2f);
        var shape = new PyBodyGeometry { Radius = 2f, Height = 0.2f };
        Assert.True(shape.TryUnscale(PyShapeKind.Capsule, scale, out var capsule));
        Assert.Equal(8f, capsule.Height);
        Assert.True(shape.TryUnscale(PyShapeKind.Cylinder, scale, out var cylinder));
        Assert.Equal(0.4f, cylinder.Height);
        Assert.False(shape.TryUnscale(PyShapeKind.Box, Vector3.zero, out _));
        Assert.False(shape.TryUnscale((PyShapeKind)255, scale, out _));
        Assert.False(PyBodyGeometry.TryFit(PyShapeKind.Box, Array.Empty<V3>(), out _));
        Assert.False(PyBodyGeometry.TryFit(PyShapeKind.Box, new[] { V3.Up, V3.Up }, out _));
        Assert.False(PyBodyGeometry.TryFit(PyShapeKind.Sphere, new[] { V3.Up, new V3(float.NaN) }, out _));
        Assert.False(PyBodyGeometry.TryFit((PyShapeKind)255, new[] { V3.Up, -V3.Up }, out _));
    }
}
