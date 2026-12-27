using Py.Character;
using Py.Vehicles;
using Xunit;

namespace Py.Examples;

public unsafe class ShowcaseTests
{
    [Fact]
    public void BlastBreaksOnlyTheNearbyWall()
    {
        var world = World.Create();
        var walls = Destructibles.Create();
        var volumes = VolumeSet.Create();
        try
        {
            int near = SmashYard.AddWall(ref world, ref walls, V3.Zero);
            int far = SmashYard.AddWall(ref world, ref walls, V3.Right * 13f);
            world.UpdateBroadphase();
            SmashYard.Bang(ref world, ref volumes, ref walls, V3.Up);
            Assert.False(walls[near].IsIntact);
            Assert.True(walls[far].IsIntact);
            Assert.Equal(1, walls.Breaks.Length);
        }
        finally
        {
            volumes.Dispose();
            walls.Dispose();
            world.Dispose();
        }
    }

    [Fact]
    public void ABoulderBreaksTheWallDuringTick()
    {
        var world = World.Create();
        var walls = Destructibles.Create();
        try
        {
            int wall = SmashYard.AddWall(ref world, ref walls, V3.Zero);
            int ball = world.Shapes.AddSphere(V3.Zero, 0.5f);
            int boulder = world.AddDynamic(ball, new Pose(Q.Identity, new V3(0f, 1.5f, -3f)), 300f, Filter.Default);
            world.MotionRef(boulder).Linear = new V3(0f, 0f, 18f);
            int totalBreaks = 0;
            for (int i = 0; i < 60; i++) totalBreaks += SmashYard.Tick(ref world, ref walls);
            Assert.False(walls[wall].IsIntact);
            Assert.True(totalBreaks > 0);
        }
        finally
        {
            walls.Dispose();
            world.Dispose();
        }
    }

    [Fact]
    public void CurrentCarriesTheLogsDownstream()
    {
        var world = World.Create();
        var volumes = VolumeSet.Create();
        try
        {
            Span<int> logs = stackalloc int[5];
            RaftRapids.AddRiver(ref volumes, V3.Forward, V3.Zero);
            int deck = RaftRapids.AddRaft(ref world, V3.Zero, logs);
            world.UpdateBroadphase();
            for (int i = 0; i < 120; i++)
            {
                volumes.Apply(ref world);
                world.Step();
            }
            Assert.True(world.Bodies[deck].Pose.pos.z > 0.5f);
            foreach (int log in logs) Assert.InRange(world.Bodies[log].Pose.pos.y, -0.5f, 0.5f);
        }
        finally
        {
            volumes.Dispose();
            world.Dispose();
        }
    }

    [Fact]
    public void WindInTheSailPullsTheRaft()
    {
        var world = World.Create();
        var volumes = VolumeSet.Create();
        var cloth = Cloth.Create(256, 1024);
        try
        {
            Span<int> logs = stackalloc int[5];
            RaftRapids.AddRiver(ref volumes, V3.Zero, 8f * V3.Forward);
            int deck = RaftRapids.AddRaft(ref world, V3.Zero, logs);
            var sail = RaftRapids.AddSail(ref world, ref cloth, deck);
            world.UpdateBroadphase();
            for (int i = 0; i < 120; i++) RaftRapids.Tick(ref world, ref volumes, ref cloth);
            Assert.True(world.Bodies[deck].Pose.pos.z > 0.5f);
            Assert.True(cloth.Position(sail.At(6, 6)).z > world.Bodies[deck].Pose.pos.z);
        }
        finally
        {
            cloth.Dispose();
            volumes.Dispose();
            world.Dispose();
        }
    }

    [Fact]
    public void MotorWheelsDriveTheDeckAlongTheGround()
    {
        var world = World.Create();
        try
        {
            FirstScene.AddGround(ref world);
            int deck = Cart.AddCart(ref world, V3.Up * 0.52f, 12f);
            for (int i = 0; i < 120; i++) world.Step();
            Assert.True(world.Bodies[deck].Pose.pos.z > 3f);
            Assert.InRange(world.Bodies[deck].Pose.pos.y, 0.45f, 0.55f);
        }
        finally
        {
            world.Dispose();
        }
    }

    [Fact]
    public void TheLaunchedDummyFliesIntoTheNet()
    {
        var world = World.Create();
        var net = Cloth.Create(1600, 9600);
        try
        {
            Span<int> bodies = stackalloc int[Ragdoll.HumanoidBones];
            Span<int> joints = stackalloc int[Ragdoll.HumanoidBones];
            var cannon = new Pose(M.AxisAngle(V3.Forward, -M.Pi / 4f), V3.Up);
            StuntDummies.Shoot(ref world, cannon, 14f, bodies, joints);
            var sheet = StuntDummies.AddNet(ref net, new V3(14, 3, -6), 12f);
            int hips = bodies[Ragdoll.Pelvis];
            float lowest = 3f;
            for (int i = 0; i < 180; i++)
            {
                StuntDummies.Tick(ref world, ref net);
                lowest = MathF.Min(lowest, net.Position(sheet.At(20, 20)).y);
            }
            Assert.InRange(world.Bodies[hips].Pose.pos.x, 14f, 26f);
            Assert.InRange(world.Bodies[hips].Pose.pos.y, -3f, 4f);
            Assert.InRange(lowest, -3f, 2f);
        }
        finally
        {
            net.Dispose();
            world.Dispose();
        }
    }

    [Fact]
    public void TheAnimatedArmSweepsIntoTheCrate()
    {
        var world = World.Create();
        try
        {
            int bar = world.Shapes.AddBox(V3.Right, new V3(1f, 0.2f, 0.1f), Q.Identity);
            int arm = world.AddKinematic(bar, Pose.Identity, Filter.Default);
            int crate = FirstScene.AddCrate(ref world, new V3(1f, 0f, -1f), 0.15f);
            world.Gravity = V3.Zero;
            for (int i = 0; i < 15; i++)
            {
                StuntDummies.SpinArm(ref world, arm, V3.Zero, 1f);
                world.Step();
            }
            Assert.True(world.Bodies[crate].Pose.pos.z < -1.5f);
        }
        finally
        {
            world.Dispose();
        }
    }

    [Fact]
    public void PipClimbsTheTaggedWall()
    {
        var world = World.Create();
        var characters = CharacterSystem.Create();
        var moves = PlatformerSystem.Create();
        var ctx = CharacterContext.Create();
        var volumes = VolumeSet.Create();
        try
        {
            FirstScene.AddGround(ref world);
            PipsIsland.AddVines(ref world, new V3(0, 2, 3.5f), new V3(2, 2, 1.5f));
            int pip = PipsIsland.AddPip(ref world, ref characters, ref moves, V3.Zero);
            world.UpdateBroadphase();
            moves.Inputs[pip].Move = V3.Forward;
            for (int i = 0; i < 100; i++)
            {
                PipsIsland.Tick(ref world, ref characters, ref ctx, ref moves, volumes, default, default);
                if (moves.States[pip].Mode == PlatformerMode.Climb && characters.States[pip].Pose.pos.y > 1f) return;
            }
            Assert.Fail("Pip never climbed above one metre");
        }
        finally
        {
            volumes.Dispose();
            ctx.Dispose();
            moves.Dispose();
            characters.Dispose();
            world.Dispose();
        }
    }

    [Fact]
    public void PipLandsOnTheSideOfTheMoon()
    {
        var world = World.Create();
        var characters = CharacterSystem.Create();
        var moves = PlatformerSystem.Create();
        var ctx = CharacterContext.Create();
        var volumes = VolumeSet.Create();
        try
        {
            PipsIsland.AddMoon(ref world, ref volumes, V3.Zero, 4f);
            int pip = PipsIsland.AddPip(ref world, ref characters, ref moves, V3.Right * 6f);
            world.UpdateBroadphase();
            for (int i = 0; i < 90; i++)
                PipsIsland.Tick(ref world, ref characters, ref ctx, ref moves, volumes, default, default);
            Assert.True(characters.States[pip].IsGrounded);
            Assert.True(characters.States[pip].GroundingUp.x > 0.9f);
            Assert.InRange(characters.States[pip].Pose.pos.x, 3.9f, 4.1f);
            V3 landed = characters.States[pip].Pose.pos;
            moves.Inputs[pip].Move = V3.Forward;
            for (int i = 0; i < 60; i++)
                PipsIsland.Tick(ref world, ref characters, ref ctx, ref moves, volumes, default, default);
            Assert.True(characters.States[pip].IsGrounded);
            Assert.True(M.Distance(characters.States[pip].Pose.pos, landed) > 1f);
            Assert.True(characters.States[pip].GroundingUp.x < 0.9f);
        }
        finally
        {
            volumes.Dispose();
            ctx.Dispose();
            moves.Dispose();
            characters.Dispose();
            world.Dispose();
        }
    }

    [Fact]
    public void TheCrowdRunsTowardsTheTruckAtThreeUpdateRates()
    {
        var world = World.Create(1024);
        var crowd = CharacterSystem.Create(1000);
        var ctx = CharacterContext.Create();
        var inputs = new Buf<BasicInput>(1000);
        try
        {
            int field = world.Shapes.AddBox(-V3.Up * 0.5f, new V3(100f, 0.5f, 100f), Q.Identity);
            world.AddStatic(field, Pose.Identity, Filter.Default);
            int capsule = world.Shapes.AddCapsule(V3.Up * 0.4f, V3.Up * 1.4f, 0.4f);
            for (int i = 0; i < 1000; i++)
            {
                var feet = new V3(i % 40 * 2f, 0.01f, i / 40 * -2f);
                crowd.Add(ref world, capsule, new Pose(Q.Identity, feet), Filter.Default, CharacterProperties.Default);
                inputs.Add(default);
            }
            world.UpdateBroadphase();
            var rules = BasicRules.Create(inputs);
            Stampede.SetUpdateRates(ref crowd, V3.Zero);
            Assert.Equal(1, crowd.UpdateEvery(0));
            Assert.Equal(2, crowd.UpdateEvery(20));
            Assert.Equal(4, crowd.UpdateEvery(39));
            for (int i = 0; i < 30; i++)
            {
                Stampede.Steer(crowd, ref inputs, V3.Forward * 100f);
                crowd.Tick(ref world, ref rules, ref ctx, world.FixedDelta);
                world.Step();
            }
            for (int i = 0; i < crowd.Count; i++)
                Assert.True(crowd.States[i].Pose.pos.z > i / 40 * -2f + 0.5f);
        }
        finally
        {
            inputs.Dispose();
            ctx.Dispose();
            crowd.Dispose();
            world.Dispose();
        }
    }

    [Fact]
    public void AReleasedGrabLetsTheCrateFly()
    {
        var world = World.Create();
        try
        {
            int crate = FirstScene.AddCrate(ref world, V3.Zero, 0.3f);
            int grip = JointBlocks.BeginGrab(ref world, crate, V3.Zero, V3.Zero);
            for (int i = 1; i <= 30; i++) JointBlocks.MoveGrab(ref world, grip, V3.Up * (i / 15f));
            float released = world.Bodies[crate].Pose.pos.y;
            Assert.True(released > 1f);
            JointBlocks.EndGrab(ref world, grip);
            world.Step();
            Assert.True(world.Bodies[crate].Pose.pos.y > released);
            for (int i = 0; i < 60; i++) world.Step();
            Assert.True(world.Bodies[crate].Pose.pos.y < released);
        }
        finally
        {
            world.Dispose();
        }
    }

    [Fact]
    public void OnlyTheRecordedRockRetracesItsFlight()
    {
        var world = World.Create();
        var history = PoseHistory.Create(32, 1);
        try
        {
            int rock = FirstScene.AddCrate(ref world, V3.Up, 0.2f);
            int other = FirstScene.AddCrate(ref world, V3.Right * 8f, 0.2f);
            history.Track(rock);
            TimeLab.Freeze(ref world, rock, 12);
            for (int i = 0; i < 12; i++) world.Step();
            Assert.Equal(1f, world.Bodies[rock].Pose.pos.y);
            TimeLab.LetGo(ref world, rock, V3.Right * 6f);
            for (int i = 0; i < 30; i++)
            {
                history.Record(world);
                world.Step();
            }
            Assert.True(world.Bodies[rock].Pose.pos.x > 2f);
            float before = world.Bodies[other].Pose.pos.y;
            long last = world.Tick - 1;
            for (long i = last; i > last - 30; i--)
            {
                Assert.True(TimeLab.RewindOne(ref world, history, rock, i));
                world.Step();
            }
            Assert.InRange(M.Distance(world.Bodies[rock].Pose.pos, V3.Up), 0f, 0.001f);
            Assert.True(world.Bodies[other].Pose.pos.y < before);
            Assert.False(TimeLab.RewindOne(ref world, history, rock, 0));
        }
        finally
        {
            history.Dispose();
            world.Dispose();
        }
    }

    [Fact]
    public void GhostExpiresAfterCrossingTheWall()
    {
        var world = World.Create();
        try
        {
            const uint walls = 4;
            int panel = world.Shapes.AddBox(V3.Zero, new V3(0.1f, 2f, 2f), Q.Identity);
            world.AddStatic(panel, Pose.Identity, new Filter(walls, ~0u));
            int crate = FirstScene.AddCrate(ref world, -V3.Right, 0.2f);
            world.MotionRef(crate).Linear = V3.Right * 6f;
            TimeLab.Ghost(ref world, crate, walls, 20);
            for (int i = 0; i < 21; i++) world.Step();
            Assert.True(world.Bodies[crate].Pose.pos.x > 0.5f);
            Assert.Equal(walls, world.Bodies[crate].Filter.CollidesWith & walls);
        }
        finally
        {
            world.Dispose();
        }
    }

    [Fact]
    public void TheBeltCarriesTheRedBoxPastTheSensorAndOpensTheFlap()
    {
        var world = World.Create();
        try
        {
            var sensor = Material.Default;
            sensor.Response = CollisionResponse.RaiseTriggerEvents;
            int beam = world.Shapes.AddBox(V3.Zero, new V3(0.05f, 0.6f, 1f), Q.Identity);
            int eye = world.AddStatic(beam, new Pose(Q.Identity, V3.Right), new Filter(4, 2), world.AddMaterial(sensor));
            int plank = world.Shapes.AddBox(V3.Zero, new V3(4f, 0.1f, 1f), Q.Identity);
            int belt = world.AddKinematic(plank, Pose.Identity, Filter.Default);
            int servo = ParcelFactory.AddFlap(ref world, new V3(3f, 0.4f, -0.57f));
            int box = world.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity);
            int parcel = world.AddDynamic(box, new Pose(Q.Identity, V3.Up * 0.3f), 1f, new Filter(2, ~0u));
            world.BodyRef(parcel).Flags |= BodyFlags.ReportTriggers;
            world.BodyRef(parcel).User = ParcelFactory.Red;
            for (int i = 0; i < 90; i++)
            {
                ParcelFactory.RunBelt(ref world, belt, V3.Right * 2f, Pose.Identity);
                world.Step();
                ParcelFactory.Sort(ref world, eye, servo);
            }
            Assert.True(world.Bodies[parcel].Pose.pos.x > 1f);
            Assert.Equal(0.8f, world.Joints[servo].Drive.TargetPosition);
            Assert.InRange(MathF.Abs(world.Bodies[world.Joints[servo].BodyB].Pose.rot.y), 0.1f, 0.5f);
        }
        finally
        {
            world.Dispose();
        }
    }

    [Fact]
    public void TheBumperKicksTheBallBackAcrossTheTable()
    {
        var world = World.Create();
        try
        {
            world.Gravity = V3.Zero;
            int ball = Pinball.AddBall(ref world, V3.Zero);
            int shape = world.Shapes.AddSphere(V3.Zero, 0.4f);
            int bumper = world.AddStatic(shape, new Pose(Q.Identity, V3.Right), Filter.Default);
            world.MotionRef(ball).Linear = new V3(3f, 0f, 2f);
            int points = 0;
            for (int i = 0; i < 30; i++)
            {
                world.Step();
                points += Pinball.Bumpers(ref world, ball, bumper, 1);
                Assert.InRange(world.Bodies[ball].Pose.pos.z, -0.001f, 0.001f);
            }
            Assert.Equal(100, points);
            Assert.True(world.Motions[ball].Linear.x < -5f);
        }
        finally
        {
            world.Dispose();
        }
    }

    [Fact]
    public void PressAndReleaseDriveTheFlipperInOppositeDirections()
    {
        var world = World.Create();
        try
        {
            int hinge = Pinball.AddFlipper(ref world, V3.Zero);
            int bat = world.Joints[hinge].BodyB;
            Pinball.Flip(ref world, hinge, true);
            for (int i = 0; i < 15; i++) world.Step();
            Assert.True(world.Bodies[bat].Pose.rot.z > 0.1f);
            Pinball.Flip(ref world, hinge, false);
            for (int i = 0; i < 30; i++) world.Step();
            Assert.True(world.Bodies[bat].Pose.rot.z < -0.1f);
        }
        finally
        {
            world.Dispose();
        }
    }

    [Fact]
    public void DelayedInputsReachTheServerAndSnapshotsReachTheDriver()
    {
        float Run(int delay)
        {
            var settings = VehicleNetSettings.Production(64 * 1024, Cars.Dt, 150f, 1024);
            var server = VehicleNetServer.Create(Cars.Build(2), settings, stackalloc int[] { 0 });
            var client = VehicleNetClient.Create(Cars.Build(2), settings, 0);
            var link = NetLinkSettings.Lossless(delay, 72 * 1024, 64);
            var up = NetLink.Create(link);
            var down = NetLink.Create(link);
            try
            {
                int size = Math.Max(server.MaxSnapshotPacket, client.MaxInputPacket);
                using var buffer = new Buf<byte>(size);
                byte* packet = buffer.Ptr;
                var pedal = new VehicleInput { Throttle = 1f };
                var rivalInput = new VehicleInput { Throttle = 0.6f };
                for (long time = 0; time < 240; time++)
                {
                    server.Sim.Inputs[1] = rivalInput;
                    LaggyRace.Tick(time, ref server, ref client, ref up, ref down, pedal, packet, size);
                }

                Assert.True(client.Synced);
                Assert.True(server.Sim.CarPose(0).pos.z > 10f);
                Assert.True(client.Rendered.pos.z > server.Sim.CarPose(0).pos.z);
                Assert.True(client.Tick > server.Tick);
                Assert.True(client.RemotePose(1, out Pose rival));
                Assert.True(rival.pos.z > 5f);
                return M.Distance(client.Rendered.pos, server.Sim.CarPose(0).pos);
            }
            finally
            {
                down.Dispose();
                up.Dispose();
                client.Dispose();
                server.Dispose();
            }
        }

        float lowDelayGap = Run(6);
        float highDelayGap = Run(18);
        Assert.True(highDelayGap > lowDelayGap);
    }

    [Fact]
    public void RaceOrderUpdatesAsCarsCrossTheGates()
    {
        var sim = Cars.Build(2);
        try
        {
            var gates = new[]
            {
                new Gate(new Pose(Q.Identity, new V3(5f, 1f, 5f)), 15f, 5f),
                new Gate(new Pose(Q.Identity, new V3(5f, 1f, 25f)), 15f, 5f),
            };
            Span<RaceProgress> progress = stackalloc RaceProgress[2];
            Span<V3> previous = stackalloc V3[2];
            Span<int> order = stackalloc int[2];
            for (int car = 0; car < 2; car++) previous[car] = sim.CarPose(car).pos;
            for (int tick = 0; tick < 300 && !(progress[0].Lap == 1 && progress[0].Next == 0); tick++)
            {
                sim.Inputs[0] = new VehicleInput { Throttle = 1f };
                sim.Inputs[1] = new VehicleInput { Throttle = 0.5f };
                sim.Step();
                LaggyRace.TrackRace(gates, progress, previous, sim, 1, order);
            }

            Assert.Equal(0, order[0]);
            Assert.Equal(1, progress[0].Lap);
            Assert.Equal(0, progress[0].Next);
            Assert.True(Race.Score(progress[0], gates.Length) > Race.Score(progress[1], gates.Length));
        }
        finally
        {
            sim.Dispose();
        }
    }

    [Fact]
    public void ExportedLedgeLoadsAndFiltersRays()
    {
        var world = ExportedScene.Load(Path.Combine(AppContext.BaseDirectory, "ledge.json"));
        try
        {
            Assert.True(world.CastRay(new RayInput(new V3(6f, 4f, 0f), new V3(6f, -1f, 0f), new Filter(4u, 2u)), out RayHit hit));
            Assert.Equal(1.5f, hit.Position.y, 4);
            Assert.Equal(0.25f, world.Materials[hit.Material].Friction);
            Assert.False(world.CastRay(new RayInput(new V3(8f, 4f, 0f), new V3(8f, -1f, 0f), new Filter(4u, 2u)), out _));
            Assert.False(world.CastRay(new RayInput(new V3(6f, 4f, 0f), new V3(6f, -1f, 0f), new Filter(1u, 2u)), out _));
        }
        finally
        {
            world.Dispose();
        }
    }

    [Fact]
    public void ThePressurePlateLaunchesTheMarbleOnce()
    {
        var world = World.Create();
        try
        {
            int plate = Momentum.AddPlate(ref world, V3.Zero);
            int marble = BodyBlocks.AddBall(ref world, V3.Up, 0.2f, 1f);
            world.BodyRef(marble).Flags |= BodyFlags.ReportTriggers;
            int launches = 0;
            for (int tick = 0; tick < 60; tick++)
            {
                world.Step();
                if (Momentum.Launch(ref world, plate, marble)) launches++;
            }

            Assert.Equal(1, launches);
            Assert.True(world.Bodies[marble].Pose.pos.y > 2f);
        }
        finally
        {
            world.Dispose();
        }
    }

    [Fact]
    public void RemovingTheIceAndRubberRuleLetsRubberSlideFartherOnlyOnIce()
    {
        var withRule = SlideRubber(removeRule: false);
        var withoutRule = SlideRubber(removeRule: true);
        Assert.True(withoutRule.Ice > withRule.Ice + 1f, $"With rule {withRule.Ice}, without rule {withoutRule.Ice}");
        Assert.Equal(withRule.Mud, withoutRule.Mud);
        Assert.True(withoutRule.Ice > withoutRule.Mud + 1f);
    }

    static (float Ice, float Mud) SlideRubber(bool removeRule)
    {
        var world = World.Create();
        try
        {
            PySurfaces.AddTerrain(ref world, out ushort ice, out ushort rubber);
            Assert.Equal(0.05f, world.Materials[ice].Friction);
            Assert.Equal(0.9f, world.Materials[rubber].Friction);
            if (removeRule) Assert.True(world.RemoveMaterialPair(ice, rubber));

            int box = world.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            int AddSlider(float x)
            {
                int id = world.AddDynamic(box, new Pose(Q.Identity, new V3(x, 0.25f, 0)), 1f, Filter.Default, rubber);
                world.MotionRef(id).Linear = V3.Forward * 4f;
                return id;
            }

            int onIce = AddSlider(-5f);
            int onMud = AddSlider(5f);
            for (int i = 0; i < 60; i++) world.Step();
            return (world.Bodies[onIce].Pose.pos.z, world.Bodies[onMud].Pose.pos.z);
        }
        finally
        {
            world.Dispose();
        }
    }
}
