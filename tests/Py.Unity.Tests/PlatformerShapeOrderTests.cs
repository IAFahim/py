using Py.Character;
using UnityEngine;
using Xunit;

namespace Py.Unity.Tests;

public unsafe class PlatformerShapeOrderTests
{
    [Fact]
    public void EnablingRollAndChangingRadiusReuseOnlyMatchingCapsules()
    {
        var world = World.Create(16);
        var host = PyCharacterHost.Create();
        try
        {
            var actor = ScriptableObject.CreateInstance<PyCharacterAsset>();
            var asset = ScriptableObject.CreateInstance<PyPlatformerAsset>();
            var character = actor.ToDefinition();
            int id = host.Add(ref world, character, Pose.Identity);
            host.EnableProfiles();
            int first = world.Shapes.Shapes.Length;
            var profile = asset.ToDefinition(character, actor.ToControl());
            profile.CrouchHeight = 1.125f;
            profile.Settings.Abilities = PlatformerAbilities.Rope;
            Gather();
            Assert.Equal(first, world.Shapes.Shapes.Length);
            profile.Settings.Abilities = PlatformerAbilities.Roll;
            Gather();
            Assert.Equal(first + 1, world.Shapes.Shapes.Length);
            Assert.Equal(0.5f, world.Shapes.Shapes[first].Radius);
            profile.Settings.Radius = 0.375f;
            Gather();
            Assert.Equal(first + 2, world.Shapes.Shapes.Length);
            Assert.Equal(0.375f, world.Shapes.Shapes[first + 1].Radius);
            profile.Settings.Radius = 0.5f;
            Gather();
            Assert.Equal(first + 2, world.Shapes.Shapes.Length);

            void Gather()
            {
                host.Platformer->Begin(host.Count);
                host.Platformer->Set(ref world, ref host.Characters, id, profile, default);
                host.Platformer->Prepare(ref world, ref host.Characters);
            }
        }
        finally
        {
            host.Dispose();
            world.Dispose();
        }
    }

    [Fact]
    public void ReverseGatherAndSwapBackAssignNewCapsulesByNativeBodyId()
    {
        var world = World.Create(32);
        var host = PyCharacterHost.Create();
        try
        {
            int ground = world.Shapes.AddBox(default, new V3(50f, 0.5f, 50f), Q.Identity);
            world.AddStatic(ground, new Pose(Q.Identity, -V3.Up * 0.5f), Filter.Default);
            var actor = ScriptableObject.CreateInstance<PyCharacterAsset>();
            var asset = ScriptableObject.CreateInstance<PyPlatformerAsset>();
            var control = actor.ToControl();
            var ids = new int[5];
            var profiles = new PyPlatformerDefinition[ids.Length];
            for (int i = 0; i < ids.Length; i++)
            {
                actor.Radius = i == 1 ? 0.375f : 0.5f;
                var definition = actor.ToDefinition();
                ids[i] = host.Add(ref world, definition, new Pose(Q.Identity, new V3(i * 3f, 0.01f, 0)));
                asset.CrouchHeight = i == 3 ? 1.125f : 1.125f + i * 0.125f;
                profiles[i] = asset.ToDefinition(definition, control);
            }
            host.EnableProfiles();
            var input = new PyPlatformerInput { Held = PlatformerButtons.Crouch };
            int cached = world.Shapes.AddCapsule(V3.Up * 0.5f, V3.Up * 0.875f, 0.5f);
            int first = world.Shapes.Shapes.Length;
            for (int pass = 0; pass < 2; pass++)
            {
                if (pass == 1)
                {
                    host.Remove(ref world, ids[0]);
                    int replacement = host.Add(ref world, actor.ToDefinition(), new Pose(Q.Identity, V3.Up * 0.01f));
                    Assert.Equal(ids[0], replacement);
                    Assert.NotEqual(0, host.Characters.CharacterOf(replacement));
                    for (int i = 0; i < ids.Length; i++) profiles[i].CrouchHeight += 0.0625f;
                    first = world.Shapes.Shapes.Length;
                }
                world.UpdateBroadphase();
                for (int t = 0; t < 12; t++)
                {
                    host.Platformer->Begin(host.Count);
                    host.BeginInputs();
                    for (int j = ids.Length - 1; j >= 0; j--)
                    {
                        host.Platformer->Set(ref world, ref host.Characters, ids[j], profiles[j], input);
                        host.SetInput(ids[j], default, control);
                    }
                    host.Platformer->Prepare(ref world, ref host.Characters);
                    host.Tick(ref world, world.FixedDelta);
                    world.Step();
                }
                Assert.Equal(first, world.Bodies[ids[0]].Shape);
                Assert.Equal(first + 1, world.Bodies[ids[1]].Shape);
                Assert.Equal(pass == 0 ? cached : first + 2, world.Bodies[ids[2]].Shape);
                Assert.Equal(first, world.Bodies[ids[3]].Shape);
                Assert.Equal(first + 2 + pass, world.Bodies[ids[4]].Shape);
                Assert.Equal(first + 3 + pass, world.Shapes.Shapes.Length);
            }
        }
        finally
        {
            host.Dispose();
            world.Dispose();
        }
    }
}
