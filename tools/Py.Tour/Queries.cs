using System;

namespace Py.Tour;

public static class Queries
{
    public static void Run(Stop stop)
    {
        var world = World.Create(32);
        var hits = new Buf<RayHit>(8);
        var found = new Buf<int>(8);
        try
        {
            int ground = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(20f, 0.5f, 20f), Q.Identity);
            world.AddStatic(ground, Pose.Identity, Filter.Default);
            int post = world.Shapes.AddBox(V3.Zero, new V3(0.25f, 1f, 0.25f), Q.Identity);
            Span<int> posts = stackalloc int[5];
            for (int i = 0; i < posts.Length; i++) posts[i] = world.AddStatic(post, new Pose(Q.Identity, new V3(2f + 2f * i, 1f, 0f)), Filter.Default);
            world.UpdateBroadphase();

            var line = new RayInput(new V3(0f, 1f, 0f), new V3(12f, 1f, 0f), Filter.Default);
            bool first = world.CastRay(line, out RayHit hit);
            stop.Line($"ray along the row: first hit is post 1 at x = {hit.Position.x:0.00} m, normal ({hit.Normal.x:0}, {hit.Normal.y:0}, {hit.Normal.z:0})");
            stop.Check(first && hit.Body == posts[0] && MathF.Abs(hit.Position.x - 1.75f) < 1e-3f, "the closest-hit ray stops at the front face of the first post");

            var all = new AllCollector<RayHit>(1f, hits);
            world.CastRay(line, ref all);
            hits = all.Hits;
            stop.Line($"the same ray with an all-hits collector (a piercing shot): {hits.Length} posts");
            stop.Check(hits.Length == posts.Length, "the piercing ray passes through all five posts");

            bool skip = world.CastRay(new RayInput(line.Start, line.End, Filter.Default, posts[0]), out RayHit second);
            stop.Check(skip && second.Body == posts[1], "a ray that ignores the shooter's own body hits the next post");

            int small = world.Shapes.AddSphere(V3.Zero, 0.5f);
            int large = world.Shapes.AddSphere(V3.Zero, 0.9f);
            var through = new V3(0f, 0f, -10f);
            bool smallBlocked = world.CastShape(new CastInput(small, new Pose(Q.Identity, new V3(5f, 1f, 5f)), through, Filter.Default), out CastHit smallHit);
            bool largeBlocked = world.CastShape(new CastInput(large, new Pose(Q.Identity, new V3(5f, 1f, 5f)), through, Filter.Default), out CastHit largeHit);
            stop.Line($"sphere casts through the 1.5 m gap between posts 2 and 3: a 1.0 m ball {(smallBlocked ? "is blocked" : "fits")}, a 1.8 m ball {(largeBlocked ? $"is blocked after {largeHit.Fraction * 10f:0.00} m" : "fits")}");
            stop.Check(!smallBlocked && largeBlocked, "the small ball fits through the gap and the large one does not");

            var list = new BodyListCollector(found);
            world.OverlapAabb(new Aabb(new V3(3f, 0.5f, -1f), new V3(7f, 1.5f, 1f)), Filter.Default, ref list);
            found = list.Bodies;
            stop.Line($"box overlap from x = 3 to 7 m (an explosion radius or a pickup zone): {found.Length} posts");
            stop.Check(found.Length == 2, "the overlap finds exactly the two posts inside the box");

            int probe = world.Shapes.AddSphere(V3.Zero, 0.1f);
            bool near = world.Distance(new DistanceInput(probe, new Pose(Q.Identity, new V3(6.2f, 1.5f, 1f)), 5f, Filter.Default), out DistanceHit closest);
            stop.Line($"nearest surface to a point 1 m in front of the row and 1.5 m up: post {IndexOf(posts, closest.Body) + 1}, {closest.Distance:0.00} m away");
            stop.Check(near && closest.Body == posts[2] && MathF.Abs(closest.Distance - 0.65f) < 1e-3f, "the distance query finds the nearest post and the exact gap to it");
        }
        finally
        {
            found.Dispose();
            hits.Dispose();
            world.Dispose();
        }
    }

    static int IndexOf(ReadOnlySpan<int> items, int value)
    {
        for (int i = 0; i < items.Length; i++) if (items[i] == value) return i;
        return -1;
    }
}
