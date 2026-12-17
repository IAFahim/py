using System;

namespace Py
{
    public unsafe partial struct World
    {
        void BuildEvents()
        {
            dyn.TouchingNext.Clear();
            var ps = dyn.Points.Ptr;
            var cs = dyn.Constraints.Ptr;
            for (int p = 0; p < dyn.PairInfos.Length; p++)
            {
                ref var info = ref dyn.PairInfos.Ptr[p];
                if (info.Report == 0) continue;
                if (info.Trigger == 0)
                {
                    float impulse = 0f;
                    for (int c = info.FirstConstraint; c < info.FirstConstraint + info.ConstraintCount; c++)
                    {
                        ref var cc = ref cs[c];
                        for (int q = 0; q < cc.Count; q++) impulse += ps[cc.First + q].TotalN;
                    }
                    info.Impulse = impulse;
                    if (impulse > 0f) info.Touching = 1;
                }
                if (info.Touching == 0) continue;
                dyn.TouchingNext.Add(new TouchPair { A = info.A, B = info.B, Trigger = info.Trigger });
            }
            int pi = 0, ti = 0;
            var prev = Touching.Ptr;
            int prevCount = Touching.Length;
            for (int c = 0; c < dyn.TouchingNext.Length; c++)
            {
                var cur = dyn.TouchingNext.Ptr[c];
                while (ti < prevCount && Less(prev[ti], cur))
                {
                    Events.Add(new ContactEvent { BodyA = prev[ti].A, BodyB = prev[ti].B, Kind = ContactKind.Leave, IsTrigger = prev[ti].Trigger });
                    ti++;
                }
                bool stay = ti < prevCount && prev[ti].A == cur.A && prev[ti].B == cur.B;
                if (stay) ti++;
                while (pi < dyn.PairInfos.Length && (dyn.PairInfos.Ptr[pi].A != cur.A || dyn.PairInfos.Ptr[pi].B != cur.B)) pi++;
                ref var info = ref dyn.PairInfos.Ptr[pi];
                Events.Add(new ContactEvent
                {
                    BodyA = cur.A,
                    BodyB = cur.B,
                    Kind = stay ? ContactKind.Stay : ContactKind.Enter,
                    IsTrigger = cur.Trigger,
                    ColliderKeyA = info.KeyA,
                    Point = info.Point,
                    Normal = info.Normal,
                    Impulse = info.Trigger != 0 ? 0f : info.Impulse
                });
            }
            for (; ti < prevCount; ti++)
                Events.Add(new ContactEvent { BodyA = prev[ti].A, BodyB = prev[ti].B, Kind = ContactKind.Leave, IsTrigger = prev[ti].Trigger });
            (Touching, dyn.TouchingNext) = (dyn.TouchingNext, Touching);
        }

        static bool Less(in TouchPair a, in TouchPair b) => a.A < b.A || (a.A == b.A && a.B < b.B);
    }
}
