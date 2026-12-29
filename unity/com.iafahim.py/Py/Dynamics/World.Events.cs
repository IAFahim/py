using System;

namespace Py
{
    public unsafe partial struct World
    {
        void BuildEvents()
        {
            dyn.TouchingNext.Clear();
            for (int p = 0; p < dyn.PairInfos.Length; p++)
            {
                ref var info = ref dyn.PairInfos.Ptr[p];
                if (info.Report == 0) continue;
                if (info.Trigger == 0)
                {
                    float impulse = 0f;
                    for (int c = info.FirstConstraint; c < info.FirstConstraint + info.ConstraintCount; c++) impulse += ManifoldImpulse(c);
                    info.Impulse = impulse;
                    if (impulse > 0f) info.Touching = 1;
                }
                if (info.Touching == 0) continue;
                dyn.TouchingNext.Add(new TouchPair { A = info.A, B = info.B, Trigger = info.Trigger, KeyA = info.KeyA, Point = info.Point, Normal = info.Normal, Impulse = info.Trigger != 0 ? 0f : info.Impulse });
            }
            int ti = 0;
            var prev = Touching.Ptr;
            int prevCount = Touching.Length;
            var bodies = Bodies.Ptr;
            bool keepSleeping = dyn.Sleeping > 0;
            dyn.TouchingMerge.Clear();
            for (int c = 0; c < dyn.TouchingNext.Length; c++)
            {
                var cur = dyn.TouchingNext.Ptr[c];
                while (ti < prevCount && Less(prev[ti], cur))
                {
                    Carry(prev[ti], keepSleeping && CanCarrySleepingReport(bodies, prev[ti]));
                    ti++;
                }
                bool stay = ti < prevCount && prev[ti].A == cur.A && prev[ti].B == cur.B;
                if (stay)
                {
                    if (prev[ti].Retired != 0 || prev[ti].Trigger != cur.Trigger)
                    {
                        Carry(prev[ti], false);
                        stay = false;
                    }
                    ti++;
                }
                dyn.TouchingMerge.Add(cur);
                if (!stay) Transitions.Add(Events.Length);
                Events.Add(Event(cur, stay ? ContactKind.Stay : ContactKind.Enter));
            }
            for (; ti < prevCount; ti++)
            {
                Carry(prev[ti], keepSleeping && CanCarrySleepingReport(bodies, prev[ti]));
            }
            (Touching, dyn.TouchingMerge) = (dyn.TouchingMerge, Touching);
        }

        void Carry(in TouchPair p, bool asleep)
        {
            if (asleep && p.Retired == 0)
            {
                dyn.TouchingMerge.Add(p);
                Events.Add(Event(p, ContactKind.Stay));
            }
            else
            {
                Transitions.Add(Events.Length);
                Events.Add(new ContactEvent { BodyA = p.A, BodyB = p.B, Kind = ContactKind.Leave, IsTrigger = p.Trigger });
            }
        }

        static ContactEvent Event(in TouchPair p, byte kind) => new ContactEvent
        {
            BodyA = p.A,
            BodyB = p.B,
            Kind = kind,
            IsTrigger = p.Trigger,
            ColliderKeyA = p.KeyA,
            Point = p.Point,
            Normal = p.Normal,
            Impulse = p.Impulse
        };

        readonly bool CanCarrySleepingReport(Body* bodies, in TouchPair p)
        {
            if ((uint)p.A >= (uint)Bodies.Length || (uint)p.B >= (uint)Bodies.Length) return false;
            var a = bodies[p.A].Flags;
            var b = bodies[p.B].Flags;
            var flags = a | b;
            if ((a & b & BodyFlags.Alive) == 0 || (flags & BodyFlags.Sleeping) == 0) return false;
            var report = p.Trigger == 0 ? BodyFlags.ReportContacts : BodyFlags.ReportTriggers;
            return (flags & report) != 0;
        }

        static bool Less(in TouchPair a, in TouchPair b) => a.A < b.A || (a.A == b.A && a.B < b.B);
    }
}
