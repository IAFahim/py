using System.Diagnostics;
using System.Runtime.CompilerServices;
using Py;
using Py.Character;

namespace Py.Character.Bench;

public static unsafe class Phases
{
    public const int Count = 13;

    public static readonly string[] Names =
    {
        "Initialize",
        "ParentMovement",
        "ApplyRotationFromParent",
        "Grounding",
        "ControlVelocity",
        "ApplyExternalAcceleration",
        "PreventGroundingFromFutureSlopeChange",
        "GroundPushing",
        "MovementAndDecollisions",
        "MovingPlatformDetection",
        "ParentMomentum",
        "ProcessStatefulHits",
        "RecordDeferred",
    };

    [MethodImpl(MethodImplOptions.NoInlining)]
    public static void Run<R>(ref R rules, ref CharacterStep s, long* t) where R : struct, ICharacterRules
    {
        var steps = rules.Steps;
        var env = new PyCharacterWorld(s.World, s.System);
        t[0] = Stopwatch.GetTimestamp();
        CharacterUpdate.Initialize(ref rules, ref env, ref s, s.Dt);
        t[1] = Stopwatch.GetTimestamp();
        CharacterUpdate.ParentMovement(ref rules, ref env, ref s, s.State->WasGroundedBeforeCharacterUpdate);
        t[2] = Stopwatch.GetTimestamp();
        CharacterUpdate.ApplyRotationFromParent(ref s);
        t[3] = Stopwatch.GetTimestamp();
        CharacterUpdate.Grounding(ref rules, ref env, ref s);
        t[4] = Stopwatch.GetTimestamp();
        rules.ControlVelocity(ref env, ref s);
        t[5] = Stopwatch.GetTimestamp();
        CharacterUpdate.ApplyExternalAcceleration(ref s);
        t[6] = Stopwatch.GetTimestamp();
        CharacterUpdate.PreventGroundingFromFutureSlopeChange(ref rules, ref env, ref s, steps);
        t[7] = Stopwatch.GetTimestamp();
        CharacterUpdate.GroundPushing(ref rules, ref env, ref s, rules.Gravity(ref s), 1f);
        t[8] = Stopwatch.GetTimestamp();
        CharacterUpdate.MovementAndDecollisions(ref rules, ref env, ref s);
        t[9] = Stopwatch.GetTimestamp();
        CharacterUpdate.MovingPlatformDetection(ref env, ref s);
        t[10] = Stopwatch.GetTimestamp();
        CharacterUpdate.ParentMomentum(ref env, ref s);
        t[11] = Stopwatch.GetTimestamp();
        CharacterUpdate.ProcessStatefulHits(ref s);
        t[12] = Stopwatch.GetTimestamp();
        CharacterUpdate.RecordDeferred(ref s);
        t[13] = Stopwatch.GetTimestamp();
    }

    public static double TimerOverheadNs()
    {
        var samples = new double[7];
        for (int r = 0; r < samples.Length; r++)
        {
            long acc = 0;
            const int n = 200_000;
            for (int i = 0; i < n; i++)
            {
                long a = Stopwatch.GetTimestamp();
                long b = Stopwatch.GetTimestamp();
                acc += b - a;
            }
            samples[r] = acc * 1e9 / Stopwatch.Frequency / n;
        }
        Array.Sort(samples);
        return samples[samples.Length / 2];
    }
}
