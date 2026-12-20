using Xunit;

namespace Py.Character.Tests;

public unsafe class CharacterSnapshotTests
{
    static CharacterSystem Crowd(int count, int capacity)
    {
        var sys = CharacterSystem.Create(count, capacity);
        for (int i = 0; i < count; i++) sys.Attach(i, Pose.Identity, default, CharacterProperties.Default);
        return sys;
    }

    static StatefulHit Contact(int index, int slot)
    {
        var hit = new BasicHit { Body = index * 16 + slot, SubKey = slot, Normal = V3.Up, Position = new V3(index, slot, index + slot) };
        return new StatefulHit
        {
            State = (HitState)((index + slot) % 3),
            Hit = CharacterHit.Create(hit, slot == 0, index % 2 == 0, new V3(index, -slot, 1))
        };
    }

    [Theory]
    [InlineData(0, 0)]
    [InlineData(8, 8)]
    [InlineData(8, 2)]
    [InlineData(2, 8)]
    public void PackedSnapshotRestoresLiveHitsInOrder(int sourceCapacity, int targetCapacity)
    {
        var source = Crowd(80, sourceCapacity);
        var target = Crowd(80, targetCapacity);
        var packed = new CharacterSnapshot(packStatefulHits: true);
        var dense = new CharacterSnapshot();
        try
        {
            for (int phase = 0; phase < 3; phase++)
            {
                int live = 0;
                for (int i = 0; i < source.Count; i++)
                {
                    int n = phase == 0 ? sourceCapacity : phase == 1 ? i % (sourceCapacity + 1) : 0;
                    source.StatefulCounts[i] = n;
                    for (int j = 0; j < n; j++) source.StatefulAt(i, j) = Contact(i, j);
                    live += n;
                }
                source.Save(ref packed);
                source.Save(ref dense);
                Assert.Equal(live, packed.Stateful.Length);
                Assert.Equal(source.Count * sourceCapacity, dense.Stateful.Length);
                target.Stateful.AsSpan().Clear();
                target.Restore(packed);
                Assert.Equal(target.Count * targetCapacity, target.Stateful.Length);
                for (int i = 0; i < target.Count; i++)
                {
                    int kept = Math.Min(source.StatefulCount(i), targetCapacity);
                    Assert.Equal(kept, target.StatefulCount(i));
                    for (int j = 0; j < kept; j++) Assert.Equal(source.StatefulAt(i, j), target.StatefulAt(i, j));
                }
            }
        }
        finally
        {
            dense.Dispose();
            packed.Dispose();
            target.Dispose();
            source.Dispose();
        }
    }

    [Fact]
    public void SparseRollbackUsesLessNativeStorageAndNoWarmAllocations()
    {
        var sys = Crowd(256, 8);
        var snapshot = new CharacterSnapshot(packStatefulHits: true);
        try
        {
            for (int i = 0; i < sys.Count; i++)
            {
                sys.StatefulCounts[i] = 1;
                sys.StatefulAt(i, 0) = Contact(i, 0);
            }
            sys.Save(ref snapshot);
            sys.Restore(snapshot);
            var buffer = snapshot.Stateful.Ptr;
            Assert.True(snapshot.Stateful.Capacity < sys.Stateful.Capacity);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 100; i++)
            {
                sys.Save(ref snapshot);
                sys.Restore(snapshot);
            }
            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            Assert.Equal(0, allocated);
            Assert.True(snapshot.Stateful.Ptr == buffer);
        }
        finally
        {
            snapshot.Dispose();
            sys.Dispose();
        }
    }
}
