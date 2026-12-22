using System;

namespace Py.Tour;

public static class Events
{
    const uint Player = 1u;
    const uint Debris = 2u;
    const uint Zone = 4u;

    public static void Run(Stop stop)
    {
        Trigger(stop);
        Landing(stop);
    }

    static void Trigger(Stop stop)
    {
        var world = World.Create(16);
        try
        {
            world.Gravity = V3.Zero;
            var sensor = Material.Default;
            sensor.Response = CollisionResponse.RaiseTriggerEvents;
            ushort sensorMaterial = world.AddMaterial(sensor);
            int cube = world.Shapes.AddBox(V3.Zero, new V3(1f), Q.Identity);
            int zone = world.AddStatic(cube, new Pose(Q.Identity, new V3(0f, 5f, 0f)), new Filter(Zone, Player), sensorMaterial);
            int ball = world.Shapes.AddSphere(V3.Zero, 0.25f);
            int player = world.AddDynamic(ball, new Pose(Q.Identity, new V3(-3f, 5f, 0f)), 1f, new Filter(Player, ~Debris));
            world.BodyRef(player).Flags |= BodyFlags.ReportTriggers;
            world.MotionRef(player).Linear = new V3(3f, 0f, 0f);
            world.MotionRef(player).LinearDamping = 0f;
            int junk = world.AddDynamic(ball, new Pose(Q.Identity, new V3(-1f, 5f, 0f)), 1f, new Filter(Debris, ~Player));
            int enter = -1, leave = -1;
            for (int t = 0; t < 120; t++)
            {
                world.Step();
                for (int e = 0; e < world.Events.Length; e++)
                {
                    ContactEvent ev = world.Events[e];
                    if (ev.IsTrigger == 0 || ev.BodyA != zone) continue;
                    if (ev.Kind == ContactKind.Enter && enter < 0) enter = t;
                    if (ev.Kind == ContactKind.Leave && leave < 0) leave = t;
                }
            }

            stop.Line($"trigger zone: the player entered on tick {enter} and left on tick {leave}, and the zone never pushed it");
            stop.Check(enter > 0 && leave > enter && world.Bodies[player].Pose.pos.x > 2f, "one enter and one leave event, and the player passed straight through");
            stop.Check(world.Bodies[junk].Pose.pos.x == -1f, "debris on a separate collision lane was not touched by the player flying through it");
        }
        finally
        {
            world.Dispose();
        }
    }

    static void Landing(Stop stop)
    {
        var world = World.Create(16);
        try
        {
            int ground = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(10f, 0.5f, 10f), Q.Identity);
            world.AddStatic(ground, Pose.Identity, Filter.Default);
            int ball = world.AddDynamic(world.Shapes.AddSphere(V3.Zero, 0.3f), new Pose(Q.Identity, new V3(0f, 3f, 0f)), 2f, Filter.Default);
            world.BodyRef(ball).Flags |= BodyFlags.ReportContacts;
            int enters = 0, landed = -1;
            float impulse = 0f;
            V3 point = default;
            for (int t = 0; t < 120; t++)
            {
                world.Step();
                for (int e = 0; e < world.Events.Length; e++)
                {
                    ContactEvent ev = world.Events[e];
                    if (ev.IsTrigger != 0 || ev.Kind != ContactKind.Enter) continue;
                    enters++;
                    if (landed < 0)
                    {
                        landed = t;
                        impulse = ev.Impulse;
                        point = ev.Point;
                    }
                }
            }

            stop.Line($"contact event: a 2 kg ball dropped from 3 m landed on tick {landed} at y = {point.y:0.00} m with a {impulse:0.0} N·s impact impulse");
            stop.Check(enters >= 1 && landed > 0 && impulse > 5f && MathF.Abs(point.y) < 0.1f, "the landing reports where it touched and how hard, for sounds and damage");
        }
        finally
        {
            world.Dispose();
        }
    }
}
