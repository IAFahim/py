namespace Py
{
    public unsafe partial struct World
    {
        public bool TrySetCollider(int body, int shape, ushort material, in Filter filter)
        {
            if ((uint)body >= (uint)Bodies.Length || (uint)shape >= (uint)Shapes.Shapes.Length || material >= Materials.Length) return false;
            ref var b = ref Bodies.Ptr[body];
            if (!b.IsAlive) return false;
            bool geometry = b.Shape != shape;
            bool layers = !b.BaseFilter.Equals(filter);
            if (!geometry && !layers && b.Material == material) return true;
            if (geometry && !Shapes[shape].LocalBounds.IsValid) return false;

            WakeAround(body);
            if (geometry) ChangeShape(body, ref b, shape);
            if (layers)
            {
                b.BaseFilter = filter;
                b.Filter = ColliderFilter(body, filter, Spans.Ptr, Spans.Length, Tick);
                if (DynamicTree.Layered) stamps.Ptr[LayersValid] = 0;
            }
            b.Material = material;
            ForgetContacts(body, ref WarmContacts, ref ContactCache, ref GapCache);
            return true;
        }

        static Filter ColliderFilter(int body, in Filter fallback, ModeSpan* spans, int count, long tick)
        {
            for (int i = count - 1; i >= 0; i--)
            {
                ref var span = ref spans[i];
                if (span.Body == body && span.ReplaceFilter != 0 && span.StartTick <= tick && tick < span.EndTick)
                    return span.Filter;
            }
            return fallback;
        }

        void ChangeShape(int body, ref Body b, int shape)
        {
            ref var next = ref Shapes[shape];
            var bounds = Aabb.Transform(b.Pose, next.LocalBounds);
            if (DynamicTree.Nodes.Length != 0) WakeOverlapping(bounds);
            Bounds.Ptr[body] = bounds;
            for (int i = 0; i < Joints.Length; i++)
            {
                ref var joint = ref Joints.Ptr[i];
                if (joint.BodyA != body && joint.BodyB != body) continue;
                joint.LinearImpulse = joint.AngularImpulse = default;
                joint.AxialImpulse = joint.MotorImpulse = joint.LowerImpulse = joint.UpperImpulse = joint.StepImpulse = 0f;
            }
            if (!b.IsDynamic)
            {
                staticStamp ^= StaticKey(body, b);
                b.Shape = shape;
                staticStamp ^= StaticKey(body, b);
                return;
            }

            b.Shape = shape;
            dyn.Fresh = false;
            ref var motion = ref Motions.Ptr[body];
            if ((b.Flags & BodyFlags.Kinematic) != 0)
                motion.AngularExpansion = Attach.Reach(next.LocalBounds, motion.CenterOfMass.pos);
            else
            {
                var fresh = Motion.FromMass(next.Mass, motion.InvMass > 0f ? 1f / motion.InvMass : 0f);
                if (!motion.CenterOfMass.rot.Equals(fresh.CenterOfMass.rot))
                    motion.Angular = M.Conjugate(fresh.CenterOfMass.rot) * (motion.CenterOfMass.rot * motion.Angular);
                motion.CenterOfMass = fresh.CenterOfMass;
                motion.InvInertia = fresh.InvInertia;
                motion.AngularExpansion = fresh.AngularExpansion;
                MassDirty.Ptr[body >> 6] &= ~(1UL << (body & 63));
            }
        }

        static void ForgetContacts(int body, ref Buf<WarmContact> warm, ref Buf<CachedManifold> manifolds, ref Buf<CachedGap> gaps)
        {
            int kept = 0;
            for (int i = 0; i < warm.Length; i++)
            {
                ref var c = ref warm.Ptr[i];
                if (c.BodyA == body || c.BodyB == body) continue;
                if (kept != i) warm.Ptr[kept] = c;
                kept++;
            }
            warm.Length = kept;
            kept = 0;
            for (int i = 0; i < manifolds.Length; i++)
            {
                ref var c = ref manifolds.Ptr[i];
                if (c.BodyA == body || c.BodyB == body) continue;
                if (kept != i) manifolds.Ptr[kept] = c;
                kept++;
            }
            manifolds.Length = kept;
            kept = 0;
            for (int i = 0; i < gaps.Length; i++)
            {
                ref var c = ref gaps.Ptr[i];
                if (c.BodyA == body || c.BodyB == body) continue;
                if (kept != i) gaps.Ptr[kept] = c;
                kept++;
            }
            gaps.Length = kept;
        }
    }
}
