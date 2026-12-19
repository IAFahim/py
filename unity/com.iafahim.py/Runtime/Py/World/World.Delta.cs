namespace Py
{
    public unsafe partial struct World
    {
        public readonly int CaptureDelta(byte* baseline, int baselineLength, byte* scratch, byte* dst)
        {
            Capture(scratch);
            return SnapshotDelta.Encode(baseline, baselineLength, scratch, SnapshotSize, dst);
        }

        public int RestoreDelta(byte* baseline, int baselineLength, byte* delta, int deltaLength, byte* scratch, int scratchLength)
        {
            int n = SnapshotDelta.Decode(baseline, baselineLength, delta, deltaLength, scratch, scratchLength);
            if (n < sizeof(SnapshotHeader) || ((SnapshotHeader*)scratch)->Magic != SnapshotMagic) return -1;
            Restore(scratch);
            return n;
        }
    }
}
