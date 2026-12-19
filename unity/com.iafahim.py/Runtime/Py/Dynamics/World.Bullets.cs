namespace Py
{
    public unsafe partial struct World
    {
        public readonly int BulletCount => bulletCount;

        public readonly bool IsBullet(int id) => (Bodies.Ptr[id].Flags & BodyFlags.Bullet) != 0;

        public void SetBullet(int id, bool on)
        {
            ref var b = ref Bodies.Ptr[id];
            bool was = (b.Flags & BodyFlags.Bullet) != 0;
            if (was == on) return;
            if (on)
            {
                b.Flags |= BodyFlags.Bullet;
                bulletCount++;
            }
            else
            {
                b.Flags &= ~BodyFlags.Bullet;
                bulletCount--;
            }
        }

        public int RecountBullets()
        {
            bulletCount = Bullets.Count(Bodies.Ptr, Bodies.Length);
            return bulletCount;
        }

        public readonly BulletScene BulletScene => new BulletScene
        {
            Bodies = Bodies.Ptr,
            Motions = Motions.Ptr,
            Materials = Materials.Ptr,
            Bounds = Bounds.Ptr,
            Shapes = Shapes,
            StaticTree = StaticTree,
            Slop = Bullets.DefaultSlop
        };

        void SweepBullets()
        {
            int n = dyn.SolverBodies.Length;
            bulletPaths.Clear();
            int count = Bullets.Gather(Bodies.Ptr, dyn.SolverBodies.Ptr, dyn.States.Ptr, 1, n, ref bulletPaths);
            if (count == 0) return;
            bulletHits.Resize(count);
            var scene = BulletScene;
            if (Bullets.Sweep(scene, bulletPaths.Ptr, 0, count, bulletHits.Ptr) > 0) Bullets.Apply(Bodies.Ptr, bulletHits.Ptr, count);
        }
    }
}
