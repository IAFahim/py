using Unity.Mathematics;
using Unity.Transforms;
using Xunit;
using UFilter = Unity.Physics.CollisionFilter;
using UMaterial = Unity.Physics.Material;
using UResponse = Unity.Physics.CollisionResponsePolicy;

namespace Py.Unity.Tests;

public unsafe class LayoutTests
{
    static int Off<T>(ref T root, ref float field) where T : unmanaged
    {
        fixed (T* r = &root)
        fixed (float* f = &field)
            return (int)((byte*)f - (byte*)r);
    }

    [Fact]
    public void BridgeLayoutCheckPasses() => Assert.Equal(0, PyUnityLayout.Check());

    [Fact]
    public void VectorAndQuaternionMatchUnityMathematics()
    {
        Assert.Equal(12, sizeof(V3));
        Assert.Equal(sizeof(float3), sizeof(V3));
        var v = default(V3);
        var f = default(float3);
        Assert.Equal(Off(ref f, ref f.x), Off(ref v, ref v.x));
        Assert.Equal(Off(ref f, ref f.y), Off(ref v, ref v.y));
        Assert.Equal(Off(ref f, ref f.z), Off(ref v, ref v.z));
        Assert.Equal(16, sizeof(Q));
        Assert.Equal(sizeof(quaternion), sizeof(Q));
        var q = default(Q);
        var u = default(quaternion);
        Assert.Equal(Off(ref u, ref u.value.x), Off(ref q, ref q.x));
        Assert.Equal(Off(ref u, ref u.value.y), Off(ref q, ref q.y));
        Assert.Equal(Off(ref u, ref u.value.z), Off(ref q, ref q.z));
        Assert.Equal(Off(ref u, ref u.value.w), Off(ref q, ref q.w));
    }

    [Fact]
    public void PoseMatchesRigidTransform()
    {
        Assert.Equal(28, sizeof(Pose));
        Assert.Equal(sizeof(RigidTransform), sizeof(Pose));
        var p = default(Pose);
        var t = default(RigidTransform);
        Assert.Equal(Off(ref t, ref t.rot.value.x), Off(ref p, ref p.rot.x));
        Assert.Equal(Off(ref t, ref t.pos.x), Off(ref p, ref p.pos.x));
        Assert.Equal(0, Off(ref p, ref p.rot.x));
        Assert.Equal(16, Off(ref p, ref p.pos.x));
    }

    [Fact]
    public void FilterMatchesCollisionFilter()
    {
        Assert.Equal(12, sizeof(Filter));
        Assert.Equal(sizeof(UFilter), sizeof(Filter));
        var f = new Filter(0x12345678u, 0x9abcdef0u, -7);
        var u = f.ToUnity();
        Assert.Equal(f.BelongsTo, u.BelongsTo);
        Assert.Equal(f.CollidesWith, u.CollidesWith);
        Assert.Equal(f.GroupIndex, u.GroupIndex);
        Assert.Equal(f, u.ToPy());
        var a = new Filter(1u, 2u, 0);
        var b = new Filter(2u, 1u, 0);
        Assert.Equal(Filter.IsEnabled(a, b), UFilter.IsCollisionEnabled(a.ToUnity(), b.ToUnity()));
        Assert.Equal(Filter.IsEnabled(a, new Filter(4u, 4u)), UFilter.IsCollisionEnabled(a.ToUnity(), new Filter(4u, 4u).ToUnity()));
    }

    [Fact]
    public void MaterialMapsFieldByField()
    {
        Assert.Equal(12, sizeof(Material));
        Assert.Equal(sizeof(UMaterial), sizeof(Material));
        Assert.Equal((byte)UMaterial.CombinePolicy.GeometricMean, (byte)CombinePolicy.GeometricMean);
        Assert.Equal((byte)UMaterial.CombinePolicy.Minimum, (byte)CombinePolicy.Minimum);
        Assert.Equal((byte)UMaterial.CombinePolicy.Maximum, (byte)CombinePolicy.Maximum);
        Assert.Equal((byte)UMaterial.CombinePolicy.ArithmeticMean, (byte)CombinePolicy.ArithmeticMean);
        Assert.Equal(UResponse.Collide, CollisionResponse.Collide.ToUnity());
        Assert.Equal(UResponse.CollideRaiseCollisionEvents, CollisionResponse.CollideRaiseEvents.ToUnity());
        Assert.Equal(UResponse.RaiseTriggerEvents, CollisionResponse.RaiseTriggerEvents.ToUnity());
        Assert.Equal(UResponse.None, CollisionResponse.None.ToUnity());
        for (int r = 0; r < 4; r++)
        {
            var m = new Material { Friction = 0.3f + r, Restitution = 0.1f * r, FrictionCombine = (CombinePolicy)r, RestitutionCombine = (CombinePolicy)(3 - r), Response = (CollisionResponse)r, CustomTags = (byte)(17 * r) };
            var u = m.ToUnity();
            Assert.Equal(m.Response.ToUnity(), u.CollisionResponse);
            Assert.Equal(m, u.ToPy());
        }
    }

    [Fact]
    public void LocalTransformLayoutIsPositionScaleRotation()
    {
        Assert.Equal(32, sizeof(LocalTransform));
        var t = default(LocalTransform);
        Assert.Equal(0, Off(ref t, ref t.Position.x));
        Assert.Equal(12, Off(ref t, ref t.Scale));
        Assert.Equal(16, Off(ref t, ref t.Rotation.value.x));
    }

    [Fact]
    public void ConversionsKeepRawBits()
    {
        var p = new Pose(new Q(BitConverter.Int32BitsToSingle(0x7fc00001), -0f, 1e-38f, 0.75f), new V3(float.Epsilon, -1.5f, float.MaxValue));
        var t = p.ToUnity();
        var back = t.ToPy();
        Assert.Equal(BitConverter.SingleToInt32Bits(p.rot.x), BitConverter.SingleToInt32Bits(back.rot.x));
        Assert.Equal(BitConverter.SingleToInt32Bits(p.rot.y), BitConverter.SingleToInt32Bits(t.rot.value.y));
        Assert.Equal(BitConverter.SingleToInt32Bits(p.pos.x), BitConverter.SingleToInt32Bits(t.pos.x));
        Assert.Equal(p.pos.z, back.pos.z);
        ref var r = ref PyUnity.AsUnity(ref p);
        r.pos.y = 9f;
        Assert.Equal(9f, p.pos.y);
        Assert.True(PyUnity.AsUnity(&p.pos) == (float3*)&p.pos);
    }
}
