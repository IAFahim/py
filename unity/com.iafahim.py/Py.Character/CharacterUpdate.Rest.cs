using System;
using System.Runtime.CompilerServices;
#if NET
using System.Runtime.Intrinsics.X86;
#endif

namespace Py.Character
{
    public static unsafe partial class CharacterUpdate
    {
        [MethodImpl(MethodImplOptions.NoInlining)]
        static bool TryRest<R, W>(ref R rules, ref W world, ref CharacterStep s) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            ref var sys = ref *s.System;
            PrefetchRest(ref sys, s.Index + 4);
            ref var r = ref sys.RestStates.Ptr[s.Index];
            CountRest(ref s, ref r);
            if (r.Frames < sys.Rest.Frames || r.Stamp != sys.StaticKey || !b.IsGrounded || b.Parent >= 0 || !Still(r.Pose, b.Pose) || !QuietAround(ref s)) return false;
            var ground = b.GroundHit;
            Initialize(ref rules, ref world, ref s, s.Dt);
            ParentMovement(ref rules, ref world, ref s, b.WasGroundedBeforeCharacterUpdate);
            ApplyRotationFromParent(ref s);
            Land(ref rules, ref s, ground);
            rules.ControlVelocity(ref world, ref s);
            ApplyExternalAcceleration(ref s);
            float speed = sys.Rest.Speed;
            if (b.IsGrounded && M.LengthSq(b.RelativeVelocity) <= speed * speed)
            {
                b.RelativeVelocity = default;
                s.Context->Rests++;
            }
            else
            {
                r.Frames = 0;
                PreventGroundingFromFutureSlopeChange(ref rules, ref world, ref s, rules.Steps);
                GroundPushing(ref rules, ref world, ref s, rules.Gravity(ref s), 1f);
                MovementAndDecollisions(ref rules, ref world, ref s);
            }
            MovingPlatformDetection(ref world, ref s);
            ParentMomentum(ref world, ref s);
            ProcessStatefulHits(ref s);
            RecordDeferred(ref s);
            return true;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void PrefetchRest(ref CharacterSystem sys, int next)
        {
#if NET
            if (!Sse.IsSupported || next >= sys.States.Length) return;
            Sse.Prefetch0(sys.States.Ptr + next);
            Sse.Prefetch0(sys.RestStates.Ptr + next);
            if (sys.StatefulCapacity <= 0) return;
            byte* st = (byte*)(sys.Stateful.Ptr + (long)next * sys.StatefulCapacity);
            Sse.Prefetch0(st);
            Sse.Prefetch0(st + 64);
#endif
        }

        const float RestDrift = 1e-3f;
        const float RestTurn = 1e-6f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool Still(in Pose a, in Pose b) => M.LengthSq(a.pos - b.pos) <= RestDrift * RestDrift && 1f - MathF.Abs(M.Dot(a.rot, b.rot)) <= RestTurn;

        static bool QuietAround(ref CharacterStep s)
        {
            ref var w = ref *s.World;
            ref var sys = ref *s.System;
            if (!sys.Neighbors.IsCurrent(w)) return false;
            float speedSq = sys.Rest.Speed * sys.Rest.Speed;
            var margin = new V3(sys.Rest.Margin);
            var bb = w.Bounds.Ptr[s.Self];
            var box = new Aabb(bb.min - margin, bb.max + margin);
            ref var ctx = ref *s.Context;
            ctx.HasRegion = false;
            ref var found = ref ctx.Candidates;
            found.Clear();
            if (!sys.Neighbors.Gather(w, box, s.SelfBody.Filter, ref found)) return false;
            Motion* motions = w.Motions.Ptr;
            StoredCharacterData* stored = sys.Stored.Ptr;
            for (int i = 0, n = found.Length; i < n; i++)
            {
                int id = found.Ptr[i];
                if (id == s.Self) continue;
                int c = sys.CharacterOf(id);
                if (c >= 0)
                {
                    ref var d = ref stored[c];
                    if (M.LengthSq(d.RelativeVelocity + d.ParentVelocity) > speedSq) return false;
                    continue;
                }
                ref var m = ref motions[id];
                if (M.LengthSq(m.Linear) > speedSq || M.LengthSq(m.Angular) > speedSq) return false;
            }
            return true;
        }

        static void CountRest(ref CharacterStep s, ref CharacterRestState r)
        {
            ref var b = ref *s.State;
            ref var sys = ref *s.System;
            float speed = sys.Rest.Speed;
            int g = b.GroundHit.Body;
            if (!b.IsGrounded || b.Parent >= 0 || (uint)g >= (uint)s.World->Bodies.Length
                || (s.World->Bodies.Ptr[g].Flags & (BodyFlags.Dynamic | BodyFlags.Kinematic)) != 0
                || M.LengthSq(b.RelativeVelocity) > speed * speed || M.LengthSq(b.ExternalAcceleration) > 0f)
            {
                r.Frames = 0;
                return;
            }
            if (r.Stamp != sys.StaticKey || !Still(r.Pose, b.Pose))
            {
                r.Stamp = sys.StaticKey;
                r.Pose = b.Pose;
                r.Frames = 0;
            }
            if (r.Frames < sys.Rest.Frames) r.Frames++;
        }
    }
}
