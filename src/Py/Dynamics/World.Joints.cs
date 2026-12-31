using System;
using System.Runtime.CompilerServices;

namespace Py
{
    public unsafe partial struct World
    {
        static readonly V3 AxisX = new V3(1f, 0f, 0f);
        static readonly V3 AxisY = new V3(0f, 1f, 0f);
        static readonly V3 AxisZ = new V3(0f, 0f, 1f);

        int SolverIndex(int body)
        {
            if ((uint)body >= (uint)Bodies.Length) return 0;
            return dyn.SolverMap.Ptr[body];
        }

        void RetireJoints(int body)
        {
            bool wake = false;
            var end = Joints.Ptr + Joints.Length;
            for (var current = Joints.Ptr; current < end; current++)
            {
                ref var joint = ref *current;
                if (joint.BodyA != body && joint.BodyB != body) continue;
                int partner = joint.BodyA == body ? joint.BodyB : joint.BodyA;
                if (joint.Enabled != 0 && joint.Broken == 0 && (uint)partner < (uint)Bodies.Length && IsSleeping(partner))
                {
                    if (!wake) dyn.WakeMarks.Resize(Bodies.Length);
                    MarkWake(partner);
                    wake = true;
                }
                joint.Enabled = 0;
                joint.BodyA = joint.BodyB = Joint.World;
                joint.LinearImpulse = joint.AngularImpulse = default;
                joint.AxialImpulse = joint.MotorImpulse = joint.LowerImpulse = joint.UpperImpulse = joint.StepImpulse = 0f;
            }
            if (wake) WakeMarked();
        }

        void PrepareJoints(float h)
        {
            int n = Joints.Length;
            int active = 0;
            dyn.JointPreps.Resize(n);
            var sb = dyn.SolverBodies.Ptr;
            var bodies = Bodies.Ptr;
            for (int i = 0; i < n; i++)
            {
                ref var j = ref Joints.Ptr[i];
                ref var jp = ref dyn.JointPreps.Ptr[i];
                jp = default;
                byte previousArc = j.Arc;
                ServoSeam seam = default;
                if (previousArc == WrappedArc && i < servoSeams.Length)
                {
                    seam = servoSeams.Ptr[i];
                    servoSeams.Ptr[i] = default;
                }
                j.Arc = FreeArc;
                j.StepImpulse = 0f;
                if (j.Enabled == 0 || j.Broken != 0) continue;
                bool hasA = j.BodyA >= 0 && j.BodyA < Bodies.Length && bodies[j.BodyA].IsAlive;
                bool hasB = j.BodyB >= 0 && j.BodyB < Bodies.Length && bodies[j.BodyB].IsAlive;
                if ((j.BodyA >= 0 && !hasA) || (j.BodyB >= 0 && !hasB) || (!hasA && !hasB)) continue;
                int ia = hasA ? SolverIndex(j.BodyA) : 0;
                int ib = hasB ? SolverIndex(j.BodyB) : 0;
                ref var A = ref sb[ia];
                ref var B = ref sb[ib];
                if (A.InvMass == 0f && B.InvMass == 0f && M.LengthSq(A.InvI.c0) + M.LengthSq(B.InvI.c0) == 0f)
                {
                    if (previousArc == WrappedArc && i < servoSeams.Length && ((hasA && IsSleeping(j.BodyA)) || (hasB && IsSleeping(j.BodyB))))
                    {
                        j.Arc = WrappedArc;
                        servoSeams.Ptr[i] = seam;
                    }
                    continue;
                }
                var poseA = hasA ? bodies[j.BodyA].Pose : Pose.Identity;
                var poseB = hasB ? bodies[j.BodyB].Pose : Pose.Identity;
                var pa = poseA.Apply(j.FrameA.pos);
                var pb = poseB.Apply(j.FrameB.pos);
                jp.Active = 1;
                jp.A = ia;
                jp.B = ib;
                jp.WriteA = Writes(ia, A);
                jp.WriteB = Writes(ib, B);
                jp.Lane = (byte)(j.Type == JointType.BallSocket && j.EnableLimit == 0 && j.EnableDrive == 0 && ia != ib ? 1 : 0);
                active++;
                jp.RA = ia == 0 ? default : pa - A.Com;
                jp.RB = ib == 0 ? default : pb - B.Com;
                jp.D0 = pb - pa;
                var qa = poseA.rot * j.FrameA.rot;
                var qb = poseB.rot * j.FrameB.rot;
                var angK = Mat.Add(A.InvI, B.InvI);
                switch (j.Type)
                {
                    case JointType.Hinge:
                    {
                        jp.Axis = qa * AxisX;
                        jp.Perp1 = qa * AxisY;
                        jp.Perp2 = qa * AxisZ;
                        var aB = qb * AxisX;
                        jp.Align0 = M.Cross(jp.Axis, aB);
                        var yB = qb * AxisY;
                        float sine = M.Dot(M.Cross(jp.Perp1, yB), jp.Axis);
                        float cosine = M.Dot(jp.Perp1, yB);
                        jp.Angle0 = M.Atan2(sine, cosine);
                        if (j.EnableDrive != 0)
                        {
                            if (BoundedServo(j))
                            {
                                if (servoSeams.Length != n) servoSeams.Resize(n);
                                if (previousArc == WrappedArc && seam.Sine == sine && seam.Cosine == cosine)
                                    jp.Angle0 += jp.Angle0 < 0f ? M.TwoPi : -M.TwoPi;
                                if (ib == 0) jp.QB = qb;
                                j.Arc = DirectArc;
                            }
                            DriveRates(j.Drive, h, ref jp);
                            jp.Offset = (byte)(HungFarOut(A, jp.Axis, jp.RA) || HungFarOut(B, jp.Axis, jp.RB) ? 1 : 0);
                        }
                        break;
                    }
                    case JointType.Dof:
                        PrepareDof(j.Locks, qa, qb, angK, ref jp);
                        break;
                    case JointType.Fixed:
                        jp.AngMass = Mat.Inverse(angK);
                        jp.Rot0 = M.AngularDelta(qa, qb);
                        break;
                    case JointType.Prismatic:
                    {
                        jp.Axis = qa * AxisX;
                        jp.Perp1 = qa * AxisY;
                        jp.Perp2 = qa * AxisZ;
                        jp.AngMass = Mat.Inverse(angK);
                        jp.Rot0 = M.AngularDelta(qa, qb);
                        if (j.EnableDrive != 0)
                        {
                            float k = j.Drive.Stiffness, c = j.Drive.Damping;
                            float den = h * (c + h * k);
                            jp.DriveGamma = den > 0f ? 1f / den : 0f;
                            jp.DriveBeta = h * k * jp.DriveGamma;
                        }
                        break;
                    }
                    case JointType.BallSocket:
                        if (j.EnableLimit != 0)
                        {
                            jp.QA = qa;
                            jp.QB = qb;
                        }
                        if (j.EnableDrive != 0)
                        {
                            DriveRates(j.Drive, h, ref jp);
                            jp.Drive0 = M.AngularDelta(qa * j.Drive.Target, qb);
                        }
                        break;
                    case JointType.Grab:
                        if (ia == ib)
                        {
                            jp.Active = 0;
                            active--;
                            break;
                        }
                        PrepareGrab(ref j, ref jp, qa, qb, h);
                        break;
                }
            }
            PlanJoints(active);
        }

        const float FarOut = 8f;

        static bool HungFarOut(in SolverBody body, V3 axis, V3 anchor) =>
            M.Dot(axis, body.InvI * axis) * M.LengthSq(anchor - axis * M.Dot(anchor, axis)) > FarOut * body.InvMass;

        static void DriveRates(in JointDrive drive, float h, ref JointPrep jp)
        {
            float den = h * (drive.Damping + h * drive.Stiffness);
            jp.DriveGamma = den > 0f ? 1f / den : 0f;
            jp.DriveBeta = h * drive.Stiffness * jp.DriveGamma;
        }

        static void PrepareDof(byte locks, Q qa, Q qb, M3 angK, ref JointPrep jp)
        {
            jp.Axis = qa * AxisX;
            jp.Perp1 = qa * AxisY;
            jp.Perp2 = qa * AxisZ;
            int ang = (locks >> 3) & 7;
            if (ang == 7)
            {
                jp.AngMass = Mat.Inverse(angK);
                jp.Rot0 = M.AngularDelta(qa, qb);
            }
            else if (ang == 3 || ang == 5 || ang == 6)
            {
                var e = ang == 6 ? AxisX : ang == 5 ? AxisY : AxisZ;
                jp.Align0 = M.Cross(qa * e, qb * e);
            }
            else if (ang != 0)
            {
                var r = M.Conjugate(qa) * qb;
                if (r.w < 0f) r = new Q(-r.x, -r.y, -r.z, -r.w);
                float c = ang == 1 ? r.x : ang == 2 ? r.y : r.z;
                jp.Angle0 = 2f * M.Atan2(c, r.w);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float WrapAngle(float a)
        {
            if (a > M.Pi) a -= M.TwoPi * MathF.Floor((a + M.Pi) * (1f / M.TwoPi));
            else if (a < -M.Pi) a += M.TwoPi * MathF.Floor((M.Pi - a) * (1f / M.TwoPi));
            return a;
        }

        static M3 PointK(in SolverBody a, in SolverBody b, V3 ra, V3 rb)
        {
            float m = a.InvMass + b.InvMass;
            return new M3(PointColumn(a, b, ra, rb, AxisX, m), PointColumn(a, b, ra, rb, AxisY, m), PointColumn(a, b, ra, rb, AxisZ, m));
        }

        static V3 PointColumn(in SolverBody a, in SolverBody b, V3 ra, V3 rb, V3 e, float m) =>
            e * m + M.Cross(a.InvI * M.Cross(ra, e), ra) + M.Cross(b.InvI * M.Cross(rb, e), rb);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ApplyPoint(ref BodyState sa, in SolverBody a, ref BodyState sb, in SolverBody b, V3 ra, V3 rb, V3 p)
        {
            sa.V -= p * a.InvMass;
            sa.W -= a.InvI * M.Cross(ra, p);
            sb.V += p * b.InvMass;
            sb.W += b.InvI * M.Cross(rb, p);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ApplyAngular(ref BodyState sa, in SolverBody a, ref BodyState sb, in SolverBody b, V3 l)
        {
            sa.W -= a.InvI * l;
            sb.W += b.InvI * l;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static V3 PointVelocity(in BodyState a, in BodyState b, V3 ra, V3 rb) => b.V + M.Cross(b.W, rb) - a.V - M.Cross(a.W, ra);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float AngularMass(in SolverBody a, in SolverBody b, V3 axis)
        {
            float k = M.Dot(axis, a.InvI * axis) + M.Dot(axis, b.InvI * axis);
            return k > 0f ? 1f / k : 0f;
        }

        const int JointsPerWorker = 32;
        const int BlockJoints = 32;
        const int BigGroup = 4 * BlockJoints;
        const int MaxJointStages = 8;

        internal readonly int JointParts => dyn.JointStages == 0 ? 0 : dyn.Shared->Workers;

        internal readonly int JointStages => dyn.JointStages;

        internal bool ScalarJoints
        {
            readonly get => dyn.ScalarJoints;
            set => dyn.ScalarJoints = value;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool NonZero(V3 v) => v.x != 0f || v.y != 0f || v.z != 0f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static byte Writes(int slot, in SolverBody b) => (byte)(slot != 0 && (b.InvMass != 0f || NonZero(b.InvI.c0) || NonZero(b.InvI.c1) || NonZero(b.InvI.c2)) ? 1 : 0);

        bool JointLanesOn => !dyn.ScalarJoints && JointLanes.Supported;

        void PlanJoints(int active)
        {
            var s = dyn.Shared;
            s->JointSplit = null;
            dyn.JointStages = 0;
            int w = s->Workers;
            bool lanes = JointLanesOn;
            bool many = w >= 2 || lanes;
            if (active < (many ? JointsPerWorker * 2 : BigGroup)) return;
            int n = Joints.Length;
            int slots = dyn.SolverBodies.Length;
            if (dyn.JointSlotStamp.Length < slots)
            {
                int old = dyn.JointSlotStamp.Length;
                dyn.JointSlotStamp.Resize(slots);
                dyn.JointSlotFirst.Resize(slots);
                dyn.JointSlotMask.Resize(slots);
                for (int i = old; i < slots; i++) dyn.JointSlotStamp.Ptr[i] = 0;
            }
            int stamp = NextJointStamp();
            dyn.JointRoot.Resize(n);
            dyn.JointOrder.Resize(active);
            dyn.JointScratch.Resize(active);
            var root = dyn.JointRoot.Ptr;
            var mark = dyn.JointSlotStamp.Ptr;
            var first = dyn.JointSlotFirst.Ptr;
            var preps = dyn.JointPreps.Ptr;
            for (int i = 0; i < n; i++)
            {
                root[i] = i;
                ref var jp = ref preps[i];
                if (jp.Active == 0) continue;
                if (jp.WriteA != 0) Link(root, mark, first, stamp, jp.A, i);
                if (jp.WriteB != 0) Link(root, mark, first, stamp, jp.B, i);
            }
            dyn.JointCount.Resize(n);
            var count = dyn.JointCount.Ptr;
            for (int i = 0; i < n; i++) count[i] = 0;
            int groups = 0, big = 0;
            for (int i = 0; i < n; i++)
            {
                if (preps[i].Active == 0) continue;
                int r = Find(root, i);
                root[i] = r;
                if (r == i) groups++;
                if (++count[r] == BigGroup) big++;
            }
            if (big == 0 && (!many || groups < (w < 2 ? JointLanes.Width : 2))) return;
            var grouped = dyn.JointScratch.Ptr;
            int at = 0;
            for (int i = 0; i < n; i++)
            {
                if (preps[i].Active == 0 || root[i] != i) continue;
                int c = count[i];
                count[i] = at;
                at += c;
            }
            for (int i = 0; i < n; i++) if (preps[i].Active != 0) grouped[count[root[i]]++] = i;
            dyn.JointUnits.Resize(active + 1);
            dyn.JointUnitStage.Resize(active + 1);
            var units = dyn.JointUnits.Ptr;
            var unitStage = dyn.JointUnitStage.Ptr;
            int unitCount = 0, stages = 1, from = 0;
            for (int i = 0; i < n; i++)
            {
                if (preps[i].Active == 0 || root[i] != i) continue;
                int end = count[i];
                int size = end - from;
                int colors = size >= BigGroup ? ColorBlocks(grouped, from, end, units + unitCount, unitStage + unitCount) : 0;
                if (colors > 0)
                {
                    unitCount += (size + BlockJoints - 1) / BlockJoints;
                    if (colors > stages) stages = colors;
                }
                else
                {
                    units[unitCount] = from;
                    unitStage[unitCount++] = 0;
                }
                from = end;
            }
            if (stages == 1 && !many) return;
            dyn.JointGroups.Resize(unitCount + 1);
            dyn.JointStageStart.Resize(stages + 1);
            var starts = dyn.JointGroups.Ptr;
            var stageStart = dyn.JointStageStart.Ptr;
            var order = dyn.JointOrder.Ptr;
            for (int k = 0; k <= stages; k++) stageStart[k] = 0;
            for (int u = 0; u < unitCount; u++) stageStart[unitStage[u] + 1]++;
            for (int k = 0; k < stages; k++) stageStart[k + 1] += stageStart[k];
            int* fill = stackalloc int[MaxJointStages + 1];
            for (int k = 0; k <= stages; k++) fill[k] = stageStart[k];
            dyn.JointUnitAt.Resize(unitCount);
            var unitAt = dyn.JointUnitAt.Ptr;
            for (int u = 0; u < unitCount; u++) unitAt[fill[unitStage[u]]++] = u;
            at = 0;
            for (int k = 0; k < unitCount; k++)
            {
                int u = unitAt[k];
                int start = units[u];
                int end = u + 1 < unitCount ? units[u + 1] : active;
                starts[k] = at;
                for (int p = start; p < end; p++) order[at++] = grouped[p];
            }
            starts[unitCount] = active;
            int ways = w < 1 ? 1 : w;
            dyn.JointSplit.Resize(stages * (ways + 1));
            var split = dyn.JointSplit.Ptr;
            for (int k = 0; k < stages; k++)
            {
                var row = split + k * (ways + 1);
                int u0 = stageStart[k], u1 = stageStart[k + 1];
                int p0 = starts[u0], total = starts[u1] - p0;
                row[0] = u0;
                int part = 1;
                for (int u = u0; u < u1 && part < ways; u++)
                {
                    long done = starts[u + 1] - p0;
                    while (part < ways && done * ways >= (long)total * part) row[part++] = u + 1;
                }
                while (part <= ways) row[part++] = u1;
            }
            dyn.JointStages = stages;
            s->JointSplit = split;
        }

        int NextJointStamp()
        {
            if (++dyn.JointStamp == int.MaxValue)
            {
                dyn.JointSlotStamp.AsSpan().Clear();
                dyn.JointStamp = 1;
            }
            return dyn.JointStamp;
        }

        int ColorBlocks(int* grouped, int from, int end, int* units, int* stage)
        {
            int stamp = NextJointStamp();
            var mark = dyn.JointSlotStamp.Ptr;
            var masks = dyn.JointSlotMask.Ptr;
            var preps = dyn.JointPreps.Ptr;
            int used = 0, b = 0;
            for (int start = from; start < end; start += BlockJoints, b++)
            {
                int stop = start + BlockJoints < end ? start + BlockJoints : end;
                ulong taken = 0;
                for (int p = start; p < stop; p++)
                {
                    ref var jp = ref preps[grouped[p]];
                    if (jp.WriteA != 0 && mark[jp.A] == stamp) taken |= masks[jp.A];
                    if (jp.WriteB != 0 && mark[jp.B] == stamp) taken |= masks[jp.B];
                }
                if (taken == ulong.MaxValue) return 0;
                int c = M.TrailingZeros(~taken);
                if (c >= MaxJointStages) return 0;
                ulong bit = 1ul << c;
                for (int p = start; p < stop; p++)
                {
                    ref var jp = ref preps[grouped[p]];
                    if (jp.WriteA != 0) Paint(mark, masks, stamp, jp.A, bit);
                    if (jp.WriteB != 0) Paint(mark, masks, stamp, jp.B, bit);
                }
                units[b] = start;
                stage[b] = c;
                if (c >= used) used = c + 1;
            }
            return used;
        }

        static void Paint(int* mark, ulong* masks, int stamp, int slot, ulong bit)
        {
            if (mark[slot] != stamp)
            {
                mark[slot] = stamp;
                masks[slot] = 0;
            }
            masks[slot] |= bit;
        }

        static void Link(int* root, int* mark, int* first, int stamp, int slot, int joint)
        {
            if (mark[slot] != stamp)
            {
                mark[slot] = stamp;
                first[slot] = joint;
                return;
            }
            int a = Find(root, first[slot]), b = Find(root, joint);
            if (a < b) root[b] = a;
            else if (b < a) root[a] = b;
        }

        static int Find(int* root, int i)
        {
            while (root[i] != i)
            {
                root[i] = root[root[i]];
                i = root[i];
            }
            return i;
        }

        JointJob JointJobFor(float h, Soft soft) => new JointJob
        {
            Joints = Joints.Ptr,
            Preps = dyn.JointPreps.Ptr,
            Seams = servoSeams.Ptr,
            Bodies = dyn.SolverBodies.Ptr,
            States = dyn.States.Ptr,
            H = h,
            Soft = soft
        };

        void RunJoints(float h, Soft soft, int phase, bool finalRelax = false)
        {
            if (Joints.Length == 0) return;
            var s = dyn.Shared;
            var job = JointJobFor(h, soft);
            job.FinalRelax = finalRelax;
            if (dyn.JointStages == 0)
            {
                if (phase == StepPhase.JointWarmStart) WarmStartJointRange(job, 0, Joints.Length);
                else SolveJointRange(job, 0, Joints.Length, phase == StepPhase.JointSolve);
                return;
            }
            job.Order = dyn.JointOrder.Ptr;
            job.Groups = dyn.JointGroups.Ptr;
            job.Lanes = JointLanesOn;
            int w = s->Workers;
            var split = dyn.JointSplit.Ptr;
            for (int k = 0; k < dyn.JointStages; k++)
            {
                var row = split + k * (w + 1);
                if (w < 2 || row[w] - row[0] < 2) JointGroupRange(job, row[0], row[w], phase);
                else
                {
                    s->Joint = job;
                    s->JointSplit = row;
                    StepTeam.Phase(s, phase);
                }
            }
        }

        void WarmStartJoints(float h, Soft soft) => RunJoints(h, soft, StepPhase.JointWarmStart);

        void SolveJoints(float h, Soft soft, bool useBias, bool finalRelax = false) => RunJoints(h, soft, useBias ? StepPhase.JointSolve : StepPhase.JointRelax, finalRelax);

        internal static void JointGroupRange(in JointJob job, int firstGroup, int endGroup, int phase)
        {
#if NET
            if (job.Lanes)
            {
                JointLanes.Groups(job, firstGroup, endGroup, phase);
                return;
            }
#endif
            int start = job.Groups[firstGroup], end = job.Groups[endGroup];
            if (phase == StepPhase.JointWarmStart) WarmStartJointRange(job, start, end);
            else SolveJointRange(job, start, end, phase == StepPhase.JointSolve);
        }

        internal static void WarmStartJointRange(in JointJob job, int start, int end)
        {
            for (int k = start; k < end; k++) WarmStartJoint(job, job.Order == null ? k : job.Order[k]);
        }

        internal static void SolveJointRange(in JointJob job, int start, int end, bool useBias)
        {
            for (int k = start; k < end; k++) SolveJoint(job, job.Order == null ? k : job.Order[k], useBias);
        }

        [SkipLocalsInit]
        internal static void WarmStartJoint(in JointJob job, int i)
        {
            var sb = job.Bodies;
            var st = job.States;
            ref var jp = ref job.Preps[i];
            if (jp.Active == 0) return;
            ref var j = ref job.Joints[i];
            ref var A = ref sb[jp.A];
            ref var B = ref sb[jp.B];
            BodyState la, lb;
            var pa = st + jp.A;
            var pb = st + jp.B;
            if (jp.WriteA == 0)
            {
                la = *pa;
                pa = &la;
            }
            if (jp.WriteB == 0)
            {
                lb = *pb;
                pb = &lb;
            }
            ref var SA = ref *pa;
            ref var SB = ref *pb;
            var rA = jp.A == 0 ? default : (A.Rot * M.Conjugate(A.Rot0)) * jp.RA;
            var rB = jp.B == 0 ? default : (B.Rot * M.Conjugate(B.Rot0)) * jp.RB;
            switch (j.Type)
            {
                case JointType.Distance:
                {
                    var d = jp.D0 + (SB.Dp + rB - jp.RB) - (SA.Dp + rA - jp.RA);
                    var u = M.NormalizeSafe(d, AxisY);
                    ApplyPoint(ref SA, A, ref SB, B, rA, rB, u * (j.AxialImpulse + j.LowerImpulse - j.UpperImpulse));
                    break;
                }
                case JointType.BallSocket:
                    ApplyPoint(ref SA, A, ref SB, B, rA, rB, j.LinearImpulse);
                    ApplyAngular(ref SA, A, ref SB, B, j.AngularImpulse);
                    if (j.EnableLimit != 0) WarmStartConeTwist(ref j, ref jp, ref SA, A, ref SB, B);
                    break;
                case JointType.Hinge:
                    ApplyPoint(ref SA, A, ref SB, B, rA, rB, j.LinearImpulse);
                    ApplyAngular(ref SA, A, ref SB, B, jp.Perp1 * j.AngularImpulse.x + jp.Perp2 * j.AngularImpulse.y + jp.Axis * (j.LowerImpulse - j.UpperImpulse + j.MotorImpulse + j.AxialImpulse));
                    break;
                case JointType.Fixed:
                case JointType.Grab:
                    ApplyPoint(ref SA, A, ref SB, B, rA, rB, j.LinearImpulse);
                    ApplyAngular(ref SA, A, ref SB, B, j.AngularImpulse);
                    break;
                case JointType.Prismatic:
                    WarmStartPrismatic(ref j, ref jp, ref SA, A, ref SB, B, rA, rB);
                    break;
                case JointType.Dof:
                    WarmStartDof(ref j, ref jp, ref SA, A, ref SB, B, rA, rB);
                    break;
            }
        }

        [SkipLocalsInit]
        internal static void SolveJoint(in JointJob job, int i, bool useBias)
        {
            ref var jp = ref job.Preps[i];
            if (jp.Active == 0) return;
            var sb = job.Bodies;
            var st = job.States;
            ref var j = ref job.Joints[i];
            ref var A = ref sb[jp.A];
            ref var B = ref sb[jp.B];
            BodyState la, lb;
            var pa = st + jp.A;
            var pb = st + jp.B;
            if (jp.WriteA == 0)
            {
                la = *pa;
                pa = &la;
            }
            if (jp.WriteB == 0)
            {
                lb = *pb;
                pb = &lb;
            }
            ref var SA = ref *pa;
            ref var SB = ref *pb;
            float h = job.H;
            SolveJoint(ref j, ref jp, ref SA, A, ref SB, B, h, 1f / h, job.Soft, useBias);
            if (job.FinalRelax && j.Arc != FreeArc)
            {
                float predicted = jp.Angle0 + M.Dot(SB.Th - SA.Th, jp.Axis);
                if (MathF.Abs(predicted) > M.HalfPi) SaveSolvedSeam(ref j, jp, A, B, predicted, ref job.Seams[i]);
            }
            if (!useBias)
                j.StepImpulse += j.Type == JointType.Distance
                    ? MathF.Abs(j.AxialImpulse + j.LowerImpulse - j.UpperImpulse)
                    : j.Type == JointType.Prismatic
                        ? M.Length(new V3(j.LinearImpulse.x, j.LinearImpulse.y, j.LowerImpulse - j.UpperImpulse + j.MotorImpulse + j.AxialImpulse))
                        : M.Length(j.LinearImpulse);
        }

        static void SolveJoint(ref Joint j, ref JointPrep jp, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, float h, float invH, Soft soft, bool useBias)
        {
            var rA = jp.A == 0 ? default : (A.Rot * M.Conjugate(A.Rot0)) * jp.RA;
            var rB = jp.B == 0 ? default : (B.Rot * M.Conjugate(B.Rot0)) * jp.RB;
            var d = jp.D0 + (SB.Dp + rB - jp.RB) - (SA.Dp + rA - jp.RA);
            switch (j.Type)
            {
                case JointType.Distance:
                    SolveDistance(ref j, ref SA, A, ref SB, B, rA, rB, d, soft, useBias, invH);
                    return;
                case JointType.Dof:
                    SolveDof(ref j, ref jp, ref SA, A, ref SB, B, rA, rB, d, soft, useBias);
                    return;
                case JointType.Prismatic:
                    SolvePrismatic(ref j, ref jp, ref SA, A, ref SB, B, rA, rB, d, soft, useBias, h, invH);
                    return;
                case JointType.Grab:
                    SolveGrab(ref j, jp, ref SA, A, ref SB, B, rA, rB, d, h);
                    return;
                case JointType.Hinge:
                    if (jp.Offset != 0)
                    {
                        SolveOffsetHinge(ref j, ref jp, ref SA, A, ref SB, B, rA, rB, d, soft, useBias, h, invH);
                        return;
                    }
                    SolveHinge(ref j, ref jp, ref SA, A, ref SB, B, soft, useBias, h, invH);
                    break;
                case JointType.Fixed:
                {
                    var e = jp.Rot0 + SB.Th - SA.Th;
                    var cdot = SB.W - SA.W;
                    var l = useBias ? -(jp.AngMass * ((cdot + e * soft.BiasRate) * soft.MassScale)) - j.AngularImpulse * soft.ImpulseScale : -(jp.AngMass * cdot);
                    j.AngularImpulse += l;
                    ApplyAngular(ref SA, A, ref SB, B, l);
                    break;
                }
                default:
                    if (j.EnableDrive != 0) SolveAngularDrive(ref j, jp, ref SA, A, ref SB, B, h);
                    if (j.EnableLimit != 0) SolveConeTwist(ref j, ref jp, ref SA, A, ref SB, B, soft, useBias, invH);
                    break;
            }
            {
                var mass = Mat.Inverse(PointK(A, B, rA, rB));
                var cdot = PointVelocity(SA, SB, rA, rB);
                var p = useBias
                    ? -(mass * ((cdot + d * soft.BiasRate) * soft.MassScale)) - j.LinearImpulse * soft.ImpulseScale
                    : -(mass * cdot);
                j.LinearImpulse += p;
                ApplyPoint(ref SA, A, ref SB, B, rA, rB, p);
            }
        }

        static void SolveAngularDrive(ref Joint j, in JointPrep jp, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, float h)
        {
            var e = jp.Drive0 + SB.Th - SA.Th;
            var cdot = SB.W - SA.W;
            var l = -(SoftMass(Mat.Add(A.InvI, B.InvI), jp.DriveGamma) * (cdot + e * jp.DriveBeta + j.AngularImpulse * jp.DriveGamma));
            var acc = j.AngularImpulse + l;
            float lim = j.Drive.MaxTorque * h;
            if (j.Drive.MaxTorque > 0f) acc = M.ClampLength(acc, lim);
            l = acc - j.AngularImpulse;
            j.AngularImpulse = acc;
            ApplyAngular(ref SA, A, ref SB, B, l);
        }

        static void SolveDistance(ref Joint j, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, V3 rA, V3 rB, V3 d, Soft soft, bool useBias, float invH)
        {
            float len = M.Length(d);
            if (len < 1e-9f) return;
            var u = d / len;
            var cA = M.Cross(rA, u);
            var cB = M.Cross(rB, u);
            float k = A.InvMass + B.InvMass + M.Dot(cA, A.InvI * cA) + M.Dot(cB, B.InvI * cB);
            if (k <= 0f) return;
            float mass = 1f / k;
            if (j.MaxDistance > 0f && j.MinDistance >= j.MaxDistance)
            {
                float c = len - j.MaxDistance;
                float cdot = M.Dot(u, PointVelocity(SA, SB, rA, rB));
                float l = useBias ? -mass * soft.MassScale * (cdot + soft.BiasRate * c) - soft.ImpulseScale * j.AxialImpulse : -mass * cdot;
                j.AxialImpulse += l;
                ApplyPoint(ref SA, A, ref SB, B, rA, rB, u * l);
                return;
            }
            if (j.MinDistance > 0f)
            {
                float g = len - j.MinDistance;
                float gdot = M.Dot(u, PointVelocity(SA, SB, rA, rB));
                float l = Limit(g, gdot, mass, j.LowerImpulse, soft, useBias, invH);
                float next = M.Max(j.LowerImpulse + l, 0f);
                l = next - j.LowerImpulse;
                j.LowerImpulse = next;
                ApplyPoint(ref SA, A, ref SB, B, rA, rB, u * l);
            }
            if (j.MaxDistance > 0f)
            {
                float g = j.MaxDistance - len;
                float gdot = -M.Dot(u, PointVelocity(SA, SB, rA, rB));
                float l = Limit(g, gdot, mass, j.UpperImpulse, soft, useBias, invH);
                float next = M.Max(j.UpperImpulse + l, 0f);
                l = next - j.UpperImpulse;
                j.UpperImpulse = next;
                ApplyPoint(ref SA, A, ref SB, B, rA, rB, u * -l);
            }
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float Limit(float g, float gdot, float mass, float acc, Soft soft, bool useBias, float invH)
        {
            if (g > 0f) return -mass * (gdot + g * invH);
            if (useBias) return -mass * soft.MassScale * (gdot + soft.BiasRate * g) - soft.ImpulseScale * acc;
            return -mass * gdot;
        }

        const byte FreeArc = 0;
        const byte DirectArc = 1;
        const byte WrappedArc = 2;

        static void SaveSolvedSeam(ref Joint j, in JointPrep jp, in SolverBody a, in SolverBody b, float predicted, ref ServoSeam seam)
        {
            var axis = jp.Axis;
            var yA = jp.Perp1;
            if (jp.A != 0)
            {
                var qa = a.Rot * j.FrameA.rot;
                axis = qa * AxisX;
                yA = qa * AxisY;
            }
            var qb = jp.B == 0 ? jp.QB : b.Rot * j.FrameB.rot;
            var yB = qb * AxisY;
            float sine = M.Dot(M.Cross(yA, yB), axis);
            if ((sine < 0f) == (predicted < 0f)) return;
            float cosine = M.Dot(yA, yB);
            seam.Sine = sine;
            seam.Cosine = cosine;
            j.Arc = WrappedArc;
        }

        static void SolveHinge(ref Joint j, ref JointPrep jp, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, Soft soft, bool useBias, float h, float invH)
        {
            var axis = jp.Axis;
            if (j.EnableMotor != 0)
            {
                float mass = AngularMass(A, B, axis);
                float cdot = M.Dot(SB.W - SA.W, axis) - j.MotorSpeed;
                float l = -mass * cdot;
                float lim = j.MaxMotorTorque * h;
                float next = M.Clamp(j.MotorImpulse + l, -lim, lim);
                l = next - j.MotorImpulse;
                j.MotorImpulse = next;
                ApplyAngular(ref SA, A, ref SB, B, axis * l);
            }
            if (j.EnableLimit != 0)
            {
                float mass = AngularMass(A, B, axis);
                float angle = jp.Angle0 + M.Dot(SB.Th - SA.Th, axis);
                {
                    float g = angle - j.LowerAngle;
                    float gdot = M.Dot(SB.W - SA.W, axis);
                    float l = Limit(g, gdot, mass, j.LowerImpulse, soft, useBias, invH);
                    float next = M.Max(j.LowerImpulse + l, 0f);
                    l = next - j.LowerImpulse;
                    j.LowerImpulse = next;
                    ApplyAngular(ref SA, A, ref SB, B, axis * l);
                }
                {
                    float g = j.UpperAngle - angle;
                    float gdot = -M.Dot(SB.W - SA.W, axis);
                    float l = Limit(g, gdot, mass, j.UpperImpulse, soft, useBias, invH);
                    float next = M.Max(j.UpperImpulse + l, 0f);
                    l = next - j.UpperImpulse;
                    j.UpperImpulse = next;
                    ApplyAngular(ref SA, A, ref SB, B, axis * -l);
                }
            }
            var rel = SB.Th - SA.Th;
            for (int k = 0; k < 2; k++)
            {
                var b = k == 0 ? jp.Perp1 : jp.Perp2;
                float mass = AngularMass(A, B, b);
                float c = M.Dot(jp.Align0, b) + M.Dot(rel, b);
                float cdot = M.Dot(SB.W - SA.W, b);
                float acc = k == 0 ? j.AngularImpulse.x : j.AngularImpulse.y;
                float l = useBias ? -mass * soft.MassScale * (cdot + soft.BiasRate * c) - soft.ImpulseScale * acc : -mass * cdot;
                if (k == 0) j.AngularImpulse.x += l;
                else j.AngularImpulse.y += l;
                ApplyAngular(ref SA, A, ref SB, B, b * l);
            }
            if (j.EnableDrive != 0) HingeDrive(ref j, ref jp, ref SA, A, ref SB, B, axis, soft, useBias, h);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static bool BoundedServo(in Joint j) =>
            j.EnableLimit != 0 && j.UpperAngle - j.LowerAngle > M.Pi && (j.LowerAngle > -M.Pi || j.UpperAngle < M.Pi) &&
            j.Drive.TargetPosition >= j.LowerAngle && j.Drive.TargetPosition <= j.UpperAngle;

        static void HingeDrive(ref Joint j, ref JointPrep jp, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, V3 axis, Soft soft, bool useBias, float h)
        {
            float invMass = M.Dot(axis, A.InvI * axis) + M.Dot(axis, B.InvI * axis);
            float k = invMass + jp.DriveGamma;
            if (k <= 0f) return;
            float angle = jp.Angle0 + M.Dot(SB.Th - SA.Th, axis);
            float target = j.Drive.TargetPosition;
            float e = j.Arc != FreeArc ? angle - target : WrapAngle(angle - target);
            float cdot = M.Dot(SB.W - SA.W, axis);
            float l = -(cdot + e * jp.DriveBeta + j.AxialImpulse * jp.DriveGamma) / k;
            float acc = j.AxialImpulse + l;
            if (j.Drive.MaxTorque > 0f)
            {
                float lim = j.Drive.MaxTorque * h;
                acc = M.Clamp(acc, -lim, lim);
            }
            if (j.EnableLimit != 0 && (target < j.LowerAngle || target > j.UpperAngle)) acc = YieldToLimit(j, acc, cdot, angle, angle - e, invMass, soft, useBias, h);
            l = acc - j.AxialImpulse;
            j.AxialImpulse = acc;
            ApplyAngular(ref SA, A, ref SB, B, axis * l);
        }

        readonly struct HingeRow
        {
            public readonly V3 Axis;
            public readonly V3 Coupling;
            public readonly V3 Response;
            public readonly float Admittance;

            [MethodImpl(MethodImplOptions.AggressiveInlining)]
            public HingeRow(in SolverBody a, in SolverBody b, V3 ra, V3 rb, V3 axis, in M3 pointMass, float shrink)
            {
                var turnA = a.InvI * axis;
                var turnB = b.InvI * axis;
                Axis = axis;
                Coupling = M.Cross(turnA, ra) + M.Cross(turnB, rb);
                Response = pointMass * Coupling;
                Admittance = M.Dot(axis, turnA) + M.Dot(axis, turnB) - M.Dot(Coupling, Response) * shrink;
            }
        }

        struct OffsetPoint
        {
            public M3 Mass;
            public V3 RA;
            public V3 RB;
            public V3 Owed;
            public float Give;
            public float Shrink;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ApplyHingeRow(ref Joint j, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, ref OffsetPoint at, in HingeRow row, float impulse)
        {
            var point = (at.Owed + row.Response * impulse) * -at.Shrink;
            at.Owed = default;
            j.LinearImpulse += point;
            ApplyAngular(ref SA, A, ref SB, B, row.Axis * impulse);
            ApplyPoint(ref SA, A, ref SB, B, at.RA, at.RB, point);
        }

        static void SolveOffsetHinge(ref Joint j, ref JointPrep jp, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, V3 rA, V3 rB, V3 d, Soft soft, bool useBias, float h, float invH)
        {
            OffsetPoint at;
            at.Mass = Mat.Inverse(PointK(A, B, rA, rB));
            at.RA = rA;
            at.RB = rB;
            at.Give = useBias ? soft.ImpulseScale / soft.MassScale : 0f;
            at.Shrink = 1f / (1f + at.Give);
            var bias = useBias ? d * soft.BiasRate : default;
            at.Owed = at.Mass * (PointVelocity(SA, SB, rA, rB) + bias) + j.LinearImpulse * at.Give;
            if (j.EnableMotor != 0) OffsetMotor(ref j, ref SA, A, ref SB, B, ref at, jp.Axis, h);
            if (j.EnableLimit != 0)
            {
                float angle = jp.Angle0 + M.Dot(SB.Th - SA.Th, jp.Axis);
                OffsetLimit(ref j, ref SA, A, ref SB, B, ref at, jp.Axis, angle - j.LowerAngle, ref j.LowerImpulse, soft, useBias, invH);
                OffsetLimit(ref j, ref SA, A, ref SB, B, ref at, -jp.Axis, j.UpperAngle - angle, ref j.UpperImpulse, soft, useBias, invH);
            }
            OffsetAlign(ref j, ref SA, A, ref SB, B, ref at, jp.Perp1, jp.Align0, ref j.AngularImpulse.x, soft, useBias);
            OffsetAlign(ref j, ref SA, A, ref SB, B, ref at, jp.Perp2, jp.Align0, ref j.AngularImpulse.y, soft, useBias);
            OffsetDrive(ref j, ref jp, ref SA, A, ref SB, B, ref at, soft, useBias, h);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        static void OffsetMotor(ref Joint j, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, ref OffsetPoint at, V3 axis, float h)
        {
            var row = new HingeRow(A, B, at.RA, at.RB, axis, at.Mass, at.Shrink);
            float cdot = M.Dot(SB.W - SA.W, axis) - j.MotorSpeed;
            float l = row.Admittance > 0f ? (M.Dot(row.Coupling, at.Owed) * at.Shrink - cdot) / row.Admittance : 0f;
            float lim = j.MaxMotorTorque * h;
            float next = M.Clamp(j.MotorImpulse + l, -lim, lim);
            l = next - j.MotorImpulse;
            j.MotorImpulse = next;
            ApplyHingeRow(ref j, ref SA, A, ref SB, B, ref at, row, l);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        static void OffsetLimit(ref Joint j, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, ref OffsetPoint at, V3 toward, float gap, ref float held, Soft soft, bool useBias, float invH)
        {
            float cdot = M.Dot(SB.W - SA.W, toward);
            float error = gap > 0f ? cdot + gap * invH : useBias ? cdot + soft.BiasRate * gap : cdot;
            var row = new HingeRow(A, B, at.RA, at.RB, toward, at.Mass, at.Shrink);
            float gamma = gap <= 0f ? at.Give * row.Admittance : 0f;
            float den = row.Admittance + gamma;
            float l = den > 0f ? (M.Dot(row.Coupling, at.Owed) * at.Shrink - error - gamma * held) / den : 0f;
            float next = M.Max(held + l, 0f);
            l = next - held;
            held = next;
            if (next > 0f || l != 0f) ApplyHingeRow(ref j, ref SA, A, ref SB, B, ref at, row, l);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        static void OffsetAlign(ref Joint j, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, ref OffsetPoint at, V3 axis, V3 align, ref float held, Soft soft, bool useBias)
        {
            var row = new HingeRow(A, B, at.RA, at.RB, axis, at.Mass, at.Shrink);
            float cdot = M.Dot(SB.W - SA.W, axis);
            float error = useBias ? cdot + soft.BiasRate * (M.Dot(align, axis) + M.Dot(SB.Th - SA.Th, axis)) : cdot;
            float gamma = at.Give * row.Admittance;
            float den = row.Admittance + gamma;
            float l = den > 0f ? (M.Dot(row.Coupling, at.Owed) * at.Shrink - error - gamma * held) / den : 0f;
            held += l;
            ApplyHingeRow(ref j, ref SA, A, ref SB, B, ref at, row, l);
        }

        [MethodImpl(MethodImplOptions.NoInlining)]
        static void OffsetDrive(ref Joint j, ref JointPrep jp, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, ref OffsetPoint at, Soft soft, bool useBias, float h)
        {
            var row = new HingeRow(A, B, at.RA, at.RB, jp.Axis, at.Mass, at.Shrink);
            float angle = jp.Angle0 + M.Dot(SB.Th - SA.Th, jp.Axis);
            float target = j.Drive.TargetPosition;
            float e = j.Arc != FreeArc ? angle - target : WrapAngle(angle - target);
            float cdot = M.Dot(SB.W - SA.W, jp.Axis);
            float den = row.Admittance + jp.DriveGamma;
            float l = 0f;
            if (den > 0f)
            {
                l = (M.Dot(row.Coupling, at.Owed) * at.Shrink - cdot - e * jp.DriveBeta - j.AxialImpulse * jp.DriveGamma) / den;
                float acc = j.AxialImpulse + l;
                if (j.Drive.MaxTorque > 0f)
                {
                    float lim = j.Drive.MaxTorque * h;
                    acc = M.Clamp(acc, -lim, lim);
                }
                if (j.EnableLimit != 0 && (target < j.LowerAngle || target > j.UpperAngle))
                {
                    float invMass = M.Dot(jp.Axis, A.InvI * jp.Axis) + M.Dot(jp.Axis, B.InvI * jp.Axis);
                    acc = YieldToLimit(j, acc, cdot, angle, angle - e, invMass * YieldMassShare, soft, useBias, h);
                }
                l = acc - j.AxialImpulse;
                j.AxialImpulse = acc;
            }
            ApplyHingeRow(ref j, ref SA, A, ref SB, B, ref at, row, l);
        }

        const float LimitApproach = 0.5f;
        const float YieldMassShare = 0.75f;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float YieldToLimit(in Joint j, float acc, float cdot, float angle, float target, float invMass, Soft soft, bool useBias, float h)
        {
            float side = target > j.UpperAngle ? 1f : target < j.LowerAngle ? -1f : 0f;
            float push = acc * side;
            if (push <= 0f || invMass <= 0f) return acc;
            float held = j.AxialImpulse * side;
            float speed = cdot * side;
            float gap = side > 0f ? j.UpperAngle - angle : angle - j.LowerAngle;
            float approach = gap > 0f ? gap * LimitApproach / h : gap * soft.BiasRate;
            float most;
            if (useBias) most = held + (approach - speed) * soft.MassScale / invMass - held * soft.ImpulseScale;
            else
            {
                float steady = M.Max(approach - held * invMass * soft.ImpulseScale / soft.MassScale, 0f);
                most = held + (steady - speed) / invMass;
            }
            return side * M.Max(M.Min(push, most), 0f);
        }

        static void WarmStartDof(ref Joint j, ref JointPrep jp, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, V3 rA, V3 rB)
        {
            int ang = (j.Locks >> 3) & 7;
            if (ang == 7) ApplyAngular(ref SA, A, ref SB, B, j.AngularImpulse);
            else if (ang != 0) ApplyAngular(ref SA, A, ref SB, B, jp.Axis * j.AngularImpulse.x + jp.Perp1 * j.AngularImpulse.y + jp.Perp2 * j.AngularImpulse.z);
            if ((j.Locks & 7) == 0) return;
            var q = jp.A == 0 ? Q.Identity : A.Rot * M.Conjugate(A.Rot0);
            var d = jp.D0 + (SB.Dp + rB - jp.RB) - (SA.Dp + rA - jp.RA);
            var p = (q * jp.Axis) * j.LinearImpulse.x + (q * jp.Perp1) * j.LinearImpulse.y + (q * jp.Perp2) * j.LinearImpulse.z;
            ApplyPoint(ref SA, A, ref SB, B, rA + d, rB, p);
        }

        static void SolveDof(ref Joint j, ref JointPrep jp, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, V3 rA, V3 rB, V3 d, Soft soft, bool useBias)
        {
            int ang = (j.Locks >> 3) & 7;
            if (ang == 7)
            {
                var cdot = SB.W - SA.W;
                var l = useBias ? -(jp.AngMass * ((cdot + (jp.Rot0 + SB.Th - SA.Th) * soft.BiasRate) * soft.MassScale)) - j.AngularImpulse * soft.ImpulseScale : -(jp.AngMass * cdot);
                j.AngularImpulse += l;
                ApplyAngular(ref SA, A, ref SB, B, l);
            }
            else if (ang != 0)
            {
                bool two = ang == 3 || ang == 5 || ang == 6;
                var rel = SB.Th - SA.Th;
                for (int k = 0; k < 3; k++)
                {
                    if ((ang & (1 << k)) == 0) continue;
                    var axis = k == 0 ? jp.Axis : k == 1 ? jp.Perp1 : jp.Perp2;
                    float mass = AngularMass(A, B, axis);
                    float c = (two ? M.Dot(jp.Align0, axis) : jp.Angle0) + M.Dot(rel, axis);
                    float cdot = M.Dot(SB.W - SA.W, axis);
                    float acc = k == 0 ? j.AngularImpulse.x : k == 1 ? j.AngularImpulse.y : j.AngularImpulse.z;
                    float l = useBias ? -mass * soft.MassScale * (cdot + soft.BiasRate * c) - soft.ImpulseScale * acc : -mass * cdot;
                    if (k == 0) j.AngularImpulse.x += l;
                    else if (k == 1) j.AngularImpulse.y += l;
                    else j.AngularImpulse.z += l;
                    ApplyAngular(ref SA, A, ref SB, B, axis * l);
                }
            }
            int lin = j.Locks & 7;
            if (lin == 0) return;
            var q = jp.A == 0 ? Q.Identity : A.Rot * M.Conjugate(A.Rot0);
            var arm = rA + d;
            float ma = A.InvMass, mb = B.InvMass;
            for (int k = 0; k < 3; k++)
            {
                if ((lin & (1 << k)) == 0) continue;
                var line = MakeLine(A, B, arm, rB, q * (k == 0 ? jp.Axis : k == 1 ? jp.Perp1 : jp.Perp2));
                if (line.K <= 0f) continue;
                float cdot = LineVelocity(line, SA, SB);
                float acc = k == 0 ? j.LinearImpulse.x : k == 1 ? j.LinearImpulse.y : j.LinearImpulse.z;
                float l = useBias ? -(cdot + M.Dot(d, line.N) * soft.BiasRate) * soft.MassScale / line.K - acc * soft.ImpulseScale : -cdot / line.K;
                if (k == 0) j.LinearImpulse.x += l;
                else if (k == 1) j.LinearImpulse.y += l;
                else j.LinearImpulse.z += l;
                ApplyLine(line, ref SA, ma, ref SB, mb, l);
            }
        }

        struct Line
        {
            public V3 N;
            public V3 CA;
            public V3 CB;
            public V3 IA;
            public V3 IB;
            public float K;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static Line MakeLine(in SolverBody a, in SolverBody b, V3 ra, V3 rb, V3 n)
        {
            Line l;
            l.N = n;
            l.CA = M.Cross(ra, n);
            l.CB = M.Cross(rb, n);
            l.IA = a.InvI * l.CA;
            l.IB = b.InvI * l.CB;
            l.K = a.InvMass + b.InvMass + M.Dot(l.CA, l.IA) + M.Dot(l.CB, l.IB);
            return l;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static float LineVelocity(in Line l, in BodyState sa, in BodyState sb) => M.Dot(l.N, sb.V - sa.V) + M.Dot(l.CB, sb.W) - M.Dot(l.CA, sa.W);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static void ApplyLine(in Line l, ref BodyState sa, float ma, ref BodyState sb, float mb, float x)
        {
            sa.V -= l.N * (x * ma);
            sa.W -= l.IA * x;
            sb.V += l.N * (x * mb);
            sb.W += l.IB * x;
        }

        static void WarmStartPrismatic(ref Joint j, ref JointPrep jp, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, V3 rA, V3 rB)
        {
            var q = jp.A == 0 ? Q.Identity : A.Rot * M.Conjugate(A.Rot0);
            var d = jp.D0 + (SB.Dp + rB - jp.RB) - (SA.Dp + rA - jp.RA);
            var p = (q * jp.Perp1) * j.LinearImpulse.x + (q * jp.Perp2) * j.LinearImpulse.y
                + (q * jp.Axis) * (j.LowerImpulse - j.UpperImpulse + j.MotorImpulse + j.AxialImpulse);
            ApplyPoint(ref SA, A, ref SB, B, rA + d, rB, p);
            ApplyAngular(ref SA, A, ref SB, B, j.AngularImpulse);
        }

        static void SolvePrismatic(ref Joint j, ref JointPrep jp, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, V3 rA, V3 rB, V3 d, Soft soft, bool useBias, float h, float invH)
        {
            var qa = jp.A == 0 ? Q.Identity : A.Rot * M.Conjugate(A.Rot0);
            var arm = rA + d;
            if ((j.EnableDrive | j.EnableMotor | j.EnableLimit) != 0) PrismaticAxis(ref j, ref jp, ref SA, A, ref SB, B, qa * jp.Axis, arm, rB, d, soft, useBias, h, invH);
            var cdot = SB.W - SA.W;
            var l = useBias ? -(jp.AngMass * ((cdot + (jp.Rot0 + SB.Th - SA.Th) * soft.BiasRate) * soft.MassScale)) - j.AngularImpulse * soft.ImpulseScale : -(jp.AngMass * cdot);
            j.AngularImpulse += l;
            ApplyAngular(ref SA, A, ref SB, B, l);
            PrismaticPerp(ref j, ref SA, A, ref SB, B, qa * jp.Perp1, qa * jp.Perp2, arm, rB, d, soft, useBias);
        }

        static void PrismaticAxis(ref Joint j, ref JointPrep jp, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, V3 axis, V3 arm, V3 rB, V3 d, Soft soft, bool useBias, float h, float invH)
        {
            float ma = A.InvMass, mb = B.InvMass;
            var ax = MakeLine(A, B, arm, rB, axis);
            float axisMass = ax.K > 0f ? 1f / ax.K : 0f;
            float s = M.Dot(d, axis);
            if (j.EnableDrive != 0)
            {
                float k = ax.K + jp.DriveGamma;
                if (k > 0f)
                {
                    float l = -(LineVelocity(ax, SA, SB) + (s - j.Drive.TargetPosition) * jp.DriveBeta + j.AxialImpulse * jp.DriveGamma) / k;
                    float acc = j.AxialImpulse + l;
                    if (j.Drive.MaxForce > 0f)
                    {
                        float lim = j.Drive.MaxForce * h;
                        acc = M.Clamp(acc, -lim, lim);
                    }
                    l = acc - j.AxialImpulse;
                    j.AxialImpulse = acc;
                    ApplyLine(ax, ref SA, ma, ref SB, mb, l);
                }
            }
            if (j.EnableMotor != 0)
            {
                float l = -axisMass * (LineVelocity(ax, SA, SB) - j.MotorSpeed);
                float lim = j.MaxMotorTorque * h;
                float next = M.Clamp(j.MotorImpulse + l, -lim, lim);
                l = next - j.MotorImpulse;
                j.MotorImpulse = next;
                ApplyLine(ax, ref SA, ma, ref SB, mb, l);
            }
            if (j.EnableLimit != 0)
            {
                float lo = Limit(s - j.MinDistance, LineVelocity(ax, SA, SB), axisMass, j.LowerImpulse, soft, useBias, invH);
                float nextLo = M.Max(j.LowerImpulse + lo, 0f);
                lo = nextLo - j.LowerImpulse;
                j.LowerImpulse = nextLo;
                ApplyLine(ax, ref SA, ma, ref SB, mb, lo);
                float hi = Limit(j.MaxDistance - s, -LineVelocity(ax, SA, SB), axisMass, j.UpperImpulse, soft, useBias, invH);
                float nextHi = M.Max(j.UpperImpulse + hi, 0f);
                hi = nextHi - j.UpperImpulse;
                j.UpperImpulse = nextHi;
                ApplyLine(ax, ref SA, ma, ref SB, mb, -hi);
            }
        }

        static void PrismaticPerp(ref Joint j, ref BodyState SA, in SolverBody A, ref BodyState SB, in SolverBody B, V3 n1, V3 n2, V3 arm, V3 rB, V3 d, Soft soft, bool useBias)
        {
            var p1 = MakeLine(A, B, arm, rB, n1);
            var p2 = MakeLine(A, B, arm, rB, n2);
            float k12 = M.Dot(p1.CA, p2.IA) + M.Dot(p1.CB, p2.IB);
            float det = p1.K * p2.K - k12 * k12;
            if (det <= 0f) return;
            float inv = 1f / det;
            float b1 = LineVelocity(p1, SA, SB);
            float b2 = LineVelocity(p2, SA, SB);
            if (useBias)
            {
                b1 += M.Dot(d, n1) * soft.BiasRate;
                b2 += M.Dot(d, n2) * soft.BiasRate;
            }
            float x1 = (p2.K * b1 - k12 * b2) * inv;
            float x2 = (p1.K * b2 - k12 * b1) * inv;
            float l1 = useBias ? -x1 * soft.MassScale - j.LinearImpulse.x * soft.ImpulseScale : -x1;
            float l2 = useBias ? -x2 * soft.MassScale - j.LinearImpulse.y * soft.ImpulseScale : -x2;
            j.LinearImpulse.x += l1;
            j.LinearImpulse.y += l2;
            float ma = A.InvMass, mb = B.InvMass;
            SA.V -= p1.N * (l1 * ma) + p2.N * (l2 * ma);
            SA.W -= p1.IA * l1 + p2.IA * l2;
            SB.V += p1.N * (l1 * mb) + p2.N * (l2 * mb);
            SB.W += p1.IB * l1 + p2.IB * l2;
        }

        void BreakJoints()
        {
            for (int i = 0; i < Joints.Length; i++)
            {
                ref var j = ref Joints.Ptr[i];
                if (dyn.JointPreps.Ptr[i].Active == 0) continue;
                if (j.BreakImpulse > 0f && j.StepImpulse > j.BreakImpulse)
                {
                    j.Broken = 1;
                    j.Enabled = 0;
                }
            }
        }
    }
}
