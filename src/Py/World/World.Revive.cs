namespace Py
{
    public unsafe partial struct World
    {
        public readonly bool IsFree(int id)
        {
            if ((uint)id >= (uint)Bodies.Length || Bodies.Ptr[id].IsAlive) return false;
            for (int i = 0; i < freeList.Length; i++)
            {
                if (freeList.Ptr[i] == id) return true;
            }

            return false;
        }

        public bool Revive(int id, in Body body, in Motion motion)
        {
            if ((body.Flags & BodyFlags.Alive) == 0 || (uint)body.Shape >= (uint)Shapes.Shapes.Length) return false;
            int at = -1;
            if ((uint)id < (uint)Bodies.Length)
            {
                if (Bodies.Ptr[id].IsAlive) return false;
                for (int i = 0; i < freeList.Length; i++)
                {
                    if (freeList.Ptr[i] == id)
                    {
                        at = i;
                        break;
                    }
                }

                if (at < 0) return false;
                for (int i = at; i < freeList.Length - 1; i++) freeList.Ptr[i] = freeList.Ptr[i + 1];
                freeList.Length--;
            }
            else if (id != Bodies.Length)
            {
                return false;
            }
            else
            {
                Bodies.Add(default);
                Motions.Add(default);
                Bounds.Add(default);
                if (ForceX.Length != Bodies.Capacity) SyncColumns();
            }

            Bodies.Ptr[id] = body;
            Motions.Ptr[id] = motion;
            Bounds.Ptr[id] = Aabb.Transform(body.Pose, Shapes[body.Shape].LocalBounds);
            if (Spans.Length > 0) spansClean = 0;
            if (body.IsDynamic) dynamicVersion++;
            else staticStamp ^= StaticKey(id, body);
            if ((body.Flags & BodyFlags.Bullet) != 0) bulletCount++;
            if (DynamicTree.Layered) stamps.Ptr[LayersValid] = 0;
            return true;
        }
    }
}
