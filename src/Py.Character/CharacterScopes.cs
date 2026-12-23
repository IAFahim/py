namespace Py.Character
{
    public unsafe struct CharacterScopeSink : IScopeSink
    {
        public CharacterProperties* Props;
        public int Count;

        public uint Read(int target, ushort slot)
        {
            if ((uint)target >= (uint)Count) return 0u;
            ref var p = ref Props[target];
            switch (slot)
            {
                case ScopeSlots.CharacterMass: return Scopes.FloatBits(p.Mass);
                case ScopeSlots.CharacterSnapDistance: return Scopes.FloatBits(p.GroundSnappingDistance);
                case ScopeSlots.CharacterMaxSlopeDot: return Scopes.FloatBits(p.MaxGroundedSlopeDotProduct);
                default: return 0u;
            }
        }

        public void Write(int target, ushort slot, uint value)
        {
            if ((uint)target >= (uint)Count) return;
            ref var p = ref Props[target];
            switch (slot)
            {
                case ScopeSlots.CharacterMass: p.Mass = Scopes.BitsFloat(value); break;
                case ScopeSlots.CharacterSnapDistance: p.GroundSnappingDistance = Scopes.BitsFloat(value); break;
                case ScopeSlots.CharacterMaxSlopeDot: p.MaxGroundedSlopeDotProduct = Scopes.BitsFloat(value); break;
            }
        }
    }

    public unsafe partial struct CharacterSystem
    {
        public void ResolveScopes(ref Scopes scopes, long tick)
        {
            scopes.Settle(tick);
            if (scopes.Touched.Length == 0) return;
            var sink = new CharacterScopeSink { Props = Props.Ptr, Count = Props.Length };
            scopes.Resolve(ref sink, ScopeSlots.CharacterMass, ScopeSlots.CharacterEnd);
        }
    }
}
