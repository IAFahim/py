using System;

namespace Py.Vehicles.Bench
{
    public static unsafe partial class Methods
    {
        const int Racers = 64;

        sealed class RaceScene
        {
            public readonly Gate[] Gates = new Gate[16];
            public readonly RaceProgress[] Progress = new RaceProgress[Racers];
            public readonly V3[] From = new V3[Racers];
            public readonly V3[] To = new V3[Racers];
            public readonly int[] Order = new int[Racers];
            public readonly NetEntity[] Roster = new NetEntity[Racers];
            public readonly RaceMovement[] Moves = new RaceMovement[Racers];
            public readonly RaceStanding[] Board = new RaceStanding[Racers];
            public readonly RaceStanding[] Remote = new RaceStanding[Racers];

            public RaceScene()
            {
                for (int g = 0; g < Gates.Length; g++)
                {
                    float a = g * M.TwoPi / Gates.Length;
                    var rot = M.AxisAngle(V3.Up, a);
                    Gates[g] = new Gate(new Pose(rot * M.AxisAngle(V3.Up, -M.HalfPi), rot * new V3(0f, 1f, -100f)), 6f, 3f);
                }
                for (int i = 0; i < Racers; i++)
                {
                    float a = i * 0.37f;
                    From[i] = new V3(-100f * M.Sin(a), 0.5f, -100f * M.Cos(a));
                    To[i] = new V3(-100f * M.Sin(a + 0.4f), 0.5f, -100f * M.Cos(a + 0.4f));
                    Roster[i] = new NetEntity { User = (uint)i, Generation = 1 };
                    Moves[i] = new RaceMovement { Entity = Roster[i], From = From[i], To = To[i] };
                    Progress[i] = new RaceProgress { Lap = 1 + (i & 3), Next = i % Gates.Length };
                }
            }
        }

        struct RaceAdvanceOp : IOp
        {
            public RaceScene S;

            public void Reset()
            {
            }

            public int Run()
            {
                int n = 0;
                for (int i = 0; i < Racers; i++)
                {
                    var p = S.Progress[i];
                    n += Race.Advance(S.Gates, ref p, S.From[i], S.To[i], 1) ? 1 : 0;
                    n += Race.Crossed(S.Gates[i & 15], S.From[i], S.To[i]) ? 1 : 0;
                }
                hashSink += (ulong)n;
                return Racers;
            }
        }

        struct RaceLimitedOp : IOp
        {
            public RaceScene S;

            public void Reset()
            {
            }

            public int Run()
            {
                int n = 0;
                for (int i = 0; i < Racers; i++)
                {
                    var p = S.Progress[i];
                    n += Race.Advance(S.Gates, ref p, S.From[i], S.To[i], 1, 3) ? 1 : 0;
                }
                hashSink += (ulong)n;
                return Racers;
            }
        }

        struct RaceRoundOp : IOp
        {
            public RaceScene S;

            public void Reset()
            {
            }

            public int Run()
            {
                var round = new RaceRound();
                var client = new RaceRound();
                byte* packet = stackalloc byte[1200];
                if (!round.Begin(1, 0, 6000, 300, 3, S.Gates.Length, S.Roster, S.Board) ||
                    !round.Step(1, S.Gates, S.Moves, S.Board)) throw new InvalidOperationException();
                int n = round.Write(S.Board, packet, 1200);
                if (!client.Receive(1, packet, n, S.Remote)) throw new InvalidOperationException();
                hashSink += (ulong)S.Remote[0].Rank;
                return Racers;
            }
        }

        struct RaceRankOp : IOp
        {
            public RaceScene S;

            public void Reset()
            {
            }

            public int Run()
            {
                Race.Rank(S.Gates, S.Progress, S.To, 3, S.Order);
                hashSink += (ulong)S.Order[0];
                return Racers;
            }
        }

        struct RaceQueriesOp : IOp
        {
            public RaceScene S;

            public void Reset()
            {
            }

            public int Run()
            {
                float s = 0f;
                for (int i = 0; i < Racers; i++)
                {
                    ref var p = ref S.Progress[i];
                    s += Race.Remaining(S.Gates, p, S.To[i]) + Race.Score(p, S.Gates.Length) + Race.Respawn(S.Gates, p).pos.x;
                    s += Race.Finished(p, 3) ? 1f : 0f;
                    s += Race.OutOfBounds(new Aabb(new V3(-150f), new V3(150f)), S.To[i]) ? 1f : 0f;
                }
                hashSink += (ulong)s;
                return Racers;
            }
        }

        static void RunRace(string filter)
        {
            var s = new RaceScene();
            Report(filter, "Race.Advance + Crossed", "racer", new RaceAdvanceOp { S = s });
            Report(filter, "Race.Advance with lap limit", "racer", new RaceLimitedOp { S = s });
            Report(filter, "RaceRound.Begin/Step/Write/Receive (64)", "racer", new RaceRoundOp { S = s });
            Report(filter, "Race.Rank (64 racers)", "racer", new RaceRankOp { S = s });
            Report(filter, "Race.Remaining/Score/Respawn/...", "racer", new RaceQueriesOp { S = s });
        }
    }
}
