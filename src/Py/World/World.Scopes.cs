using System.Runtime.CompilerServices;

namespace Py
{
    public static class Kicks
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 SetAlong(V3 velocity, V3 axis, float speed) => velocity + axis * (speed - M.Dot(velocity, axis));

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static V3 AtLeastAlong(V3 velocity, V3 axis, float speed)
        {
            float along = M.Dot(velocity, axis);
            return along >= speed ? velocity : velocity + axis * (speed - along);
        }
    }

    public unsafe struct WorldScopeSink : IScopeSink
    {
        public World* World;
        public Buf<int>* Refresh;

        public uint Read(int target, ushort slot)
        {
            if ((uint)target >= (uint)World->Bodies.Length) return 0u;
            ref var b = ref World->Bodies.Ptr[target];
            ref var m = ref World->Motions.Ptr[target];
            switch (slot)
            {
                case ScopeSlots.BelongsTo: return b.BaseFilter.BelongsTo;
                case ScopeSlots.CollidesWith: return b.BaseFilter.CollidesWith;
                case ScopeSlots.GroupIndex: return (uint)b.BaseFilter.GroupIndex;
                case ScopeSlots.Mode: return b.BaseMode;
                case ScopeSlots.Material: return b.Material;
                case ScopeSlots.GravityFactor: return Scopes.FloatBits(m.GravityFactor);
                case ScopeSlots.LinearDamping: return Scopes.FloatBits(m.LinearDamping);
                case ScopeSlots.AngularDamping: return Scopes.FloatBits(m.AngularDamping);
                case ScopeSlots.MaxLinearSpeed: return Scopes.FloatBits(m.MaxLinearSpeed);
                case ScopeSlots.InvMass: return Scopes.FloatBits(m.InvMass);
                case ScopeSlots.MaxAngularSpeed: return Scopes.FloatBits(b.MaxAngularSpeed);
                default: return 0u;
            }
        }

        public void Write(int target, ushort slot, uint value)
        {
            if ((uint)target >= (uint)World->Bodies.Length) return;
            ref var b = ref World->Bodies.Ptr[target];
            ref var m = ref World->Motions.Ptr[target];
            switch (slot)
            {
                case ScopeSlots.BelongsTo: b.BaseFilter.BelongsTo = value; break;
                case ScopeSlots.CollidesWith: b.BaseFilter.CollidesWith = value; break;
                case ScopeSlots.GroupIndex: b.BaseFilter.GroupIndex = (int)value; break;
                case ScopeSlots.Mode: b.BaseMode = value & ~Modes.ZoneGravity; break;
                case ScopeSlots.Material:
                    if (value >= (uint)World->Materials.Length) return;
                    b.Material = (ushort)value;
                    break;
                case ScopeSlots.GravityFactor: m.GravityFactor = Scopes.BitsFloat(value); break;
                case ScopeSlots.LinearDamping: m.LinearDamping = Scopes.BitsFloat(value); break;
                case ScopeSlots.AngularDamping: m.AngularDamping = Scopes.BitsFloat(value); break;
                case ScopeSlots.MaxLinearSpeed: m.MaxLinearSpeed = Scopes.BitsFloat(value); break;
                case ScopeSlots.InvMass:
                    m.InvMass = Scopes.BitsFloat(value);
                    World->SetMassDirty(target);
                    break;
                case ScopeSlots.MaxAngularSpeed: b.MaxAngularSpeed = Scopes.BitsFloat(value); break;
                default: return;
            }
            Refresh->Add(target << 1 | (slot <= ScopeSlots.Material ? 1 : 0));
        }
    }

    public unsafe partial struct World
    {
        public void ResolveScopes(ref Scopes scopes)
        {
            scopes.Settle(Tick);
            if (scopes.Touched.Length == 0) return;
            fixed (World* self = &this)
            fixed (Buf<int>* refresh = &scopeRefresh)
            {
                var sink = new WorldScopeSink { World = self, Refresh = refresh };
                scopes.Resolve(ref sink, 0, ScopeSlots.BodyEnd);
            }
            int n = scopeRefresh.Length;
            for (int i = 0; i < n;)
            {
                int body = scopeRefresh.Ptr[i] >> 1;
                int collider = 0;
                for (; i < n && scopeRefresh.Ptr[i] >> 1 == body; i++) collider |= scopeRefresh.Ptr[i] & 1;
                if (collider != 0) RefreshBody(body);
                else Wake(body);
            }
            scopeRefresh.Clear();
        }

        public void RefreshBody(int body)
        {
            if ((uint)body >= (uint)Bodies.Length) return;
            ref var b = ref Bodies.Ptr[body];
            if (!b.IsAlive) return;
            WakeAround(body);
            b.Filter = ColliderFilter(body, b.BaseFilter, Spans.Ptr, Spans.Length, Tick);
            uint oldMode = b.Mode;
            uint authored = SpanMode(body, b.BaseMode, Spans.Ptr, Spans.Length, Tick);
            b.Mode = WorldKernels.HasSyntheticZone(oldMode, b.BaseMode) && (authored & (Modes.NoGravity | Modes.ZoneGravity)) == 0
                ? authored | Modes.ZoneGravity | Modes.NoGravity
                : authored;
            if (DynamicTree.Layered) stamps.Ptr[0]++;
            ForgetContacts(body, ref WarmContacts, ref ContactCache, ref GapCache);
        }

        static uint SpanMode(int body, uint baseMode, ModeSpan* spans, int count, long tick)
        {
            uint mode = baseMode;
            for (int i = 0; i < count; i++)
            {
                ref var s = ref spans[i];
                if (s.Body == body && s.StartTick <= tick && tick < s.EndTick) mode = (mode | s.SetMode) & ~s.ClearMode;
            }
            return mode;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        readonly bool Moves(int body)
        {
            if ((uint)body >= (uint)Bodies.Length) return false;
            ref var b = ref Bodies.Ptr[body];
            return (b.Flags & (BodyFlags.Alive | BodyFlags.Dynamic | BodyFlags.Kinematic)) == (BodyFlags.Alive | BodyFlags.Dynamic) && (b.Mode & Modes.Frozen) == 0;
        }

        public void AddForce(int body, V3 force)
        {
            if ((uint)body >= (uint)Bodies.Length) return;
            ForceX.Ptr[body] += force.x;
            ForceY.Ptr[body] += force.y;
            ForceZ.Ptr[body] += force.z;
        }

        public void AddAcceleration(int body, V3 acceleration) => Pushes.Add(new Push { Body = body, VelocityChange = acceleration * FixedDelta });

        public void SetVelocityAlong(int body, V3 axis, float speed)
        {
            if (!Moves(body)) return;
            Wake(body);
            ref var m = ref Motions.Ptr[body];
            m.Linear = Kicks.SetAlong(m.Linear, axis, speed);
        }
    }
}
