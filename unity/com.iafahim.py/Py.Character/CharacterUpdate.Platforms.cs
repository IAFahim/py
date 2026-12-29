namespace Py.Character
{
    public static unsafe partial class CharacterUpdate
    {
        public static void ParentMovement<R, W>(ref R rules, ref W world, ref CharacterStep s, bool constrainRotationToGroundingUp) where R : struct, ICharacterRules where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            ref var sys = ref *s.System;
            if (b.Parent >= 0 && !IsTracked(ref world, sys, b.Parent)) b.Parent = CharacterConstants.None;
            if (b.PreviousParent < 0) b.ParentVelocity = default;
            if (b.Parent < 0) return;

            var tt = sys.Tracked(b.Parent);
            var targetPos = tt.Current.Apply(tt.Previous.InverseApply(b.Pose.pos));
            var targetRot = M.Normalize(tt.Current.rot * M.Conjugate(tt.Previous.rot) * b.Pose.rot);
            if (constrainRotationToGroundingUp)
            {
                var anchor = tt.Current.Apply(b.ParentLocalAnchorPoint);
                var corrected = CharacterMath.CreateRotationWithUpPriority(b.GroundingUp, targetRot * V3.Forward);
                CharacterMath.SetRotationAroundPoint(ref targetRot, ref targetPos, anchor, corrected);
            }

            var disp = targetPos - b.Pose.pos;
            b.ParentVelocity = s.Dt > 0f ? disp / s.Dt : default;
            b.RotationFromParent = M.Normalize(M.Conjugate(b.Pose.rot) * targetRot);

            float d2 = M.LengthSq(disp);
            if (s.Props->DetectMovementCollisions && s.Props->DetectObstructionsForParentBodyMovement && d2 > CharacterConstants.Epsilon)
            {
                float len = M.Length(disp);
                var dir = disp / len;
                CharacterQueries.CastAll(ref world, ref s, b.Pose, dir, len);
                if (CharacterQueries.FilterForMove(ref rules, ref world, ref s, dir, b.Parent, false, out var closest, out _))
                    b.Pose.pos += dir * (len * closest.Fraction);
                else
                    b.Pose.pos += disp;
            }
            else
                b.Pose.pos = targetPos;
        }

        public static void MovingPlatformDetection<W>(ref W world, ref CharacterStep s) where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            ref var sys = ref *s.System;
            if (b.IsGrounded && b.GroundHit.Body >= 0 && sys.PlatformOf(b.GroundHit.Body) >= 0 && world.BodyPose(b.GroundHit.Body, out var platform))
            {
                b.Parent = b.GroundHit.Body;
                b.ParentLocalAnchorPoint = platform.InverseApply(b.GroundHit.Position);
            }
            else
            {
                b.Parent = CharacterConstants.None;
                b.ParentLocalAnchorPoint = default;
            }
        }

        public static void ParentMomentum<W>(ref W world, ref CharacterStep s) where W : struct, ICharacterWorld
        {
            ref var b = ref *s.State;
            ref var sys = ref *s.System;
            if (b.Parent >= 0 && !IsTracked(ref world, sys, b.Parent)) b.Parent = CharacterConstants.None;
            if (b.Parent == b.PreviousParent) return;
            if (b.PreviousParent >= 0)
            {
                b.RelativeVelocity += b.ParentVelocity;
                b.ParentVelocity = default;
            }
            if (b.Parent >= 0)
            {
                var tt = sys.Tracked(b.Parent);
                b.ParentVelocity = tt.PointVelocity(b.Pose.pos, s.TickDt > 0f ? s.TickDt : s.Dt);
                b.RelativeVelocity -= b.ParentVelocity;
                if (b.IsGrounded)
                    CharacterMath.ProjectVelocityOnGrounding(ref b.RelativeVelocity, b.GroundHit.Normal, b.GroundingUp);
            }
        }

        static bool IsTracked<W>(ref W world, in CharacterSystem sys, int body) where W : struct, ICharacterWorld => sys.PlatformOf(body) >= 0 && world.BodyPose(body, out _);

        public static void ProcessStatefulHits(ref CharacterStep s)
        {
            ref var sys = ref *s.System;
            int cap = sys.StatefulCapacity;
            if (cap <= 0) return;
            ref var ctx = ref *s.Context;
            var old = sys.Stateful.Ptr + (long)s.Index * cap;
            int oldCount = sys.StatefulCounts.Ptr[s.Index];
            ref var scratch = ref ctx.StatefulScratch;
            scratch.Clear();
            for (int i = 0; i < ctx.Hits.Length; i++)
            {
                ref var h = ref ctx.Hits.Ptr[i];
                int body = h.Hit.Body;
                if (body < 0) continue;
                bool seen = false;
                for (int j = 0; j < scratch.Length; j++)
                    if (scratch.Ptr[j].Hit.Hit.Body == body) { seen = true; break; }
                if (seen) continue;
                var state = HitState.Enter;
                for (int j = 0; j < oldCount; j++)
                {
                    if (old[j].Hit.Hit.Body != body) continue;
                    state = old[j].State == HitState.Exit ? HitState.Enter : HitState.Stay;
                    break;
                }
                scratch.Add(new StatefulHit { State = state, Hit = h });
            }
            int fresh = scratch.Length;
            for (int j = 0; j < oldCount; j++)
            {
                if (old[j].State == HitState.Exit) continue;
                bool still = false;
                for (int k = 0; k < fresh; k++)
                    if (scratch.Ptr[k].Hit.Hit.Body == old[j].Hit.Hit.Body) { still = true; break; }
                if (!still) scratch.Add(new StatefulHit { State = HitState.Exit, Hit = old[j].Hit });
            }
            int n = M.Min(scratch.Length, cap);
            for (int i = 0; i < n; i++) old[i] = scratch.Ptr[i];
            sys.StatefulCounts.Ptr[s.Index] = n;
        }
    }
}
