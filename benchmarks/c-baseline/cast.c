#include "cast.h"
#define MaxCastIterations 40
#define CastTolerance 1e-4f
#define SweepSlack 1e-5f
#define TouchEpsilon 1e-6f

typedef struct { float Distance; V3 Normal, PointA, PointB; } CD;

INL CD finish(V3 coreA, V3 coreB, V3 n, float core, float ra, float rb)
{
    CD r; r.Distance = core - ra - rb; r.Normal = n; r.PointA = sub(coreA, mul(n, ra)); r.PointB = add(coreB, mul(n, rb)); return r;
}

static V3 closest_on_segment(V3 p, V3 a, V3 b)
{
    V3 ab = sub(b, a); float l2 = lsq(ab);
    if (l2 <= 1e-30f) return a;
    float t = clampf(dot(sub(p, a), ab) / l2, 0.f, 1.f);
    return add(a, mul(ab, t));
}

static void ortho(V3 n, V3 *t1)
{
    if (fabsf(n.x) > 0.57735f) *t1 = normalize(v3(n.y, -n.x, 0.f));
    else *t1 = normalize(v3(0.f, n.z, -n.y));
}

static float segment_segment(V3 p1, V3 q1, V3 p2, V3 q2, V3 *c1, V3 *c2)
{
    V3 d1 = sub(q1, p1), d2 = sub(q2, p2), r = sub(p1, p2);
    float a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r), s, t;
    const float eps = 1e-30f;
    if (a <= eps && e <= eps) { s = 0.f; t = 0.f; }
    else if (a <= eps) { s = 0.f; t = clampf(f / e, 0.f, 1.f); }
    else {
        float c = dot(d1, r);
        if (e <= eps) { t = 0.f; s = clampf(-c / a, 0.f, 1.f); }
        else {
            float b = dot(d1, d2);
            float den = a * e - b * b;
            s = den > 1e-7f * a * e ? clampf((b * f - c * e) / den, 0.f, 1.f) : 0.f;
            t = (b * s + f) / e;
            if (t < 0.f) { t = 0.f; s = clampf(-c / a, 0.f, 1.f); }
            else if (t > 1.f) { t = 1.f; s = clampf((b - c) / a, 0.f, 1.f); }
        }
    }
    *c1 = add(p1, mul(d1, s)); *c2 = add(p2, mul(d2, t));
    return lsq(sub(*c1, *c2));
}

static CD sphere_sphere(V3 ca, float ra, V3 cb, float rb)
{
    V3 d = sub(ca, cb); float l2 = lsq(d);
    if (l2 > 1e-18f) { float l = sqrtf(l2); return finish(ca, cb, mul(d, 1.f / l), l, ra, rb); }
    return finish(ca, cb, v3(0, 1, 0), 0.f, ra, rb);
}

static CD sphere_capsule(V3 c, float rs, V3 p0, V3 p1, float rc)
{
    V3 q = closest_on_segment(c, p0, p1); V3 d = sub(c, q); float l2 = lsq(d);
    if (l2 > TouchEpsilon * TouchEpsilon) { float l = sqrtf(l2); return finish(c, q, mul(d, 1.f / l), l, rs, rc); }
    V3 axis = sub(p1, p0), n;
    if (lsq(axis) > 1e-18f) ortho(normalize(axis), &n); else n = v3(0, 1, 0);
    return finish(c, q, n, 0.f, rs, rc);
}

static CD capsule_capsule(V3 a0, V3 a1, float ra, V3 b0, V3 b1, float rb)
{
    V3 ca, cb; segment_segment(a0, a1, b0, b1, &ca, &cb);
    V3 d = sub(ca, cb); float l2 = lsq(d);
    if (l2 > TouchEpsilon * TouchEpsilon) { float l = sqrtf(l2); return finish(ca, cb, mul(d, 1.f / l), l, ra, rb); }
    V3 da = sub(a1, a0), db = sub(b1, b0);
    V3 centers = sub(mul(add(a0, a1), 0.5f), mul(add(b0, b1), 0.5f));
    V3 n = cross(da, db); float nl2 = lsq(n);
    if (nl2 <= 1e-12f * lsq(da) * lsq(db) || nl2 <= 1e-30f) {
        V3 axis = lsq(da) > 1e-18f ? da : db;
        if (lsq(axis) > 1e-18f) {
            V3 an = normalize(axis); V3 perp = sub(centers, mul(an, dot(centers, an)));
            if (lsq(perp) > 1e-18f) n = normalize(perp); else ortho(an, &n);
        } else { float c2 = lsq(centers); n = c2 > 1e-24f ? mul(centers, 1.f / sqrtf(c2)) : v3(0, 1, 0); }
    } else n = mul(n, 1.f / sqrtf(nl2));
    if (dot(n, centers) < 0.f) n = neg(n);
    return finish(ca, cb, n, dot(d, n), ra, rb);
}

static float sphere_box_local(V3 p, V3 h, V3 *ln, V3 *bp)
{
    V3 q = v3(clampf(p.x, -h.x, h.x), clampf(p.y, -h.y, h.y), clampf(p.z, -h.z, h.z));
    V3 d = sub(p, q); float l2 = lsq(d);
    if (l2 > 1e-18f) { float l = sqrtf(l2); *ln = mul(d, 1.f / l); *bp = q; return l; }
    int axis = 0; float depth = h.x - fabsf(p.x);
    float dy = h.y - fabsf(p.y); if (dy < depth) { depth = dy; axis = 1; }
    float dz = h.z - fabsf(p.z); if (dz < depth) { depth = dz; axis = 2; }
    float sign = idx(p, axis) >= 0.f ? 1.f : -1.f;
    float *l = (float *)ln; ln->x = ln->y = ln->z = 0.f; l[axis] = sign;
    *bp = p; ((float *)bp)[axis] = sign * idx(h, axis);
    return -depth;
}

static int clip_segment_box(V3 p, V3 d, V3 h, float *t0o, float *t1o)
{
    float t0 = 0.f, t1 = 1.f;
    for (int i = 0; i < 3; i++) {
        float o = idx(p, i), di = idx(d, i), hi = idx(h, i);
        if (fabsf(di) < 1e-20f) { if (o < -hi || o > hi) { *t0o = t0; *t1o = t1; return 0; } continue; }
        float inv = 1.f / di; float a = (-hi - o) * inv, b = (hi - o) * inv;
        if (a > b) { float tmp = a; a = b; b = tmp; }
        if (a > t0) t0 = a;
        if (b < t1) t1 = b;
        if (t0 > t1) { *t0o = t0; *t1o = t1; return 0; }
    }
    *t0o = t0; *t1o = t1; return 1;
}

INL void box_edges(int axis, V3 p0, V3 p1, V3 h, float ga2, float um, float up, float vm, float vp, float reach2, float *best, V3 *sp, V3 *bp)
{
    for (int k = 0; k < 4; k++) {
        int hu = (k & 1) != 0, hv = (k & 2) != 0;
        if (ga2 + (hu ? up : um) + (hv ? vp : vm) > reach2) continue;
        float eu, ev, ea = axis == 0 ? h.x : axis == 1 ? h.y : h.z;
        if (axis == 0) { eu = hu ? h.y : -h.y; ev = hv ? h.z : -h.z; }
        else if (axis == 1) { eu = hu ? h.x : -h.x; ev = hv ? h.z : -h.z; }
        else { eu = hu ? h.x : -h.x; ev = hv ? h.y : -h.y; }
        V3 e0 = axis == 0 ? v3(-ea, eu, ev) : axis == 1 ? v3(eu, -ea, ev) : v3(eu, ev, -ea);
        V3 e1 = axis == 0 ? v3(ea, eu, ev) : axis == 1 ? v3(eu, ea, ev) : v3(eu, ev, ea);
        V3 c0, c1; segment_segment(p0, p1, e0, e1, &c0, &c1);
        float dd = lsq(sub(c0, c1));
        if (dd < *best) { *best = dd; *sp = c0; *bp = c1; }
    }
}

INL V3 clamp_box(V3 p, V3 h) { return v3(clampf(p.x, -h.x, h.x), clampf(p.y, -h.y, h.y), clampf(p.z, -h.z, h.z)); }

__attribute__((noinline)) static float segment_box_closest(V3 p0, V3 p1, V3 h, V3 *sp, V3 *bp)
{
    V3 s0 = p0, b0 = clamp_box(p0, h);
    float best = lsq(sub(s0, b0));
    V3 q1 = clamp_box(p1, h); float d1 = lsq(sub(p1, q1));
    if (d1 < best) { best = d1; s0 = p1; b0 = q1; }
    V3 lo = vmin(p0, p1), hi = vmax(p0, p1);
    float scale = fabsf(p0.x) + fabsf(p0.y) + fabsf(p0.z) + fabsf(p1.x) + fabsf(p1.y) + fabsf(p1.z) + h.x + h.y + h.z;
    float reach = sqrtf(best) + 1e-5f * (scale + 1.f);
    float reach2 = reach * reach;
    V3 zero = v3(0, 0, 0);
    V3 below = vmax(vmax(add(lo, h), sub(neg(h), hi)), zero);
    V3 above = vmax(vmax(sub(lo, h), sub(h, hi)), zero);
    V3 along = vmax(vmax(sub(lo, h), sub(neg(h), hi)), zero);
    below = v3(below.x * below.x, below.y * below.y, below.z * below.z);
    above = v3(above.x * above.x, above.y * above.y, above.z * above.z);
    along = v3(along.x * along.x, along.y * along.y, along.z * along.z);
    V3 near = vmin(below, above);
    if (along.x + near.y + near.z <= reach2) box_edges(0, p0, p1, h, along.x, below.y, above.y, below.z, above.z, reach2, &best, &s0, &b0);
    if (along.y + near.x + near.z <= reach2) box_edges(1, p0, p1, h, along.y, below.x, above.x, below.z, above.z, reach2, &best, &s0, &b0);
    if (along.z + near.x + near.y <= reach2) box_edges(2, p0, p1, h, along.z, below.x, above.x, below.y, above.y, reach2, &best, &s0, &b0);
    *sp = s0; *bp = b0; return best;
}

INL void box_axis(V3 p0, V3 p1, V3 h, V3 axis, float *best, V3 *bestAxis)
{
    float r = h.x * fabsf(axis.x) + h.y * fabsf(axis.y) + h.z * fabsf(axis.z);
    float s0 = dot(p0, axis), s1 = dot(p1, axis);
    float dp = r - fmn(s0, s1);
    if (dp < *best) { *best = dp; *bestAxis = axis; }
    float dn = fmx(s0, s1) + r;
    if (dn < *best) { *best = dn; *bestAxis = neg(axis); }
}

static void box_edge_axis(V3 p0, V3 p1, V3 h, V3 axis, float dl2, float *best, V3 *bestAxis)
{
    float l2 = lsq(axis);
    if (l2 <= 1e-12f * dl2 || l2 <= 1e-30f) return;
    box_axis(p0, p1, h, mul(axis, 1.f / sqrtf(l2)), best, bestAxis);
}

INL V3 deepest_on_segment(V3 p0, V3 p1, V3 axis, V3 tie)
{
    float d0 = dot(p0, axis), d1 = dot(p1, axis);
    float tol = 1e-6f * (1.f + sqrtf(lsq(sub(p1, p0))));
    if (d1 - d0 > tol) return p0;
    if (d0 - d1 > tol) return p1;
    return tie;
}

__attribute__((noinline)) static float capsule_box_deep(V3 p0, V3 p1, V3 h, V3 ds, int inside, float t0, float t1, V3 *sp, V3 *bp, V3 *ln)
{
    V3 bestAxis = v3(1, 0, 0); float best = 3.40282347e+38f;
    box_axis(p0, p1, h, v3(1, 0, 0), &best, &bestAxis);
    box_axis(p0, p1, h, v3(0, 1, 0), &best, &bestAxis);
    box_axis(p0, p1, h, v3(0, 0, 1), &best, &bestAxis);
    float dl2 = lsq(ds);
    box_edge_axis(p0, p1, h, v3(0.f, -ds.z, ds.y), dl2, &best, &bestAxis);
    box_edge_axis(p0, p1, h, v3(ds.z, 0.f, -ds.x), dl2, &best, &bestAxis);
    box_edge_axis(p0, p1, h, v3(-ds.y, ds.x, 0.f), dl2, &best, &bestAxis);
    V3 coreA = deepest_on_segment(p0, p1, bestAxis, *sp);
    if (inside) { V3 c0 = add(p0, mul(ds, t0)), c1 = add(p0, mul(ds, t1)); coreA = deepest_on_segment(c0, c1, bestAxis, *sp); }
    *sp = coreA; *bp = add(coreA, mul(bestAxis, best)); *ln = bestAxis;
    return -best;
}

static float capsule_box_local(V3 p0, V3 p1, V3 h, V3 *sp, V3 *bp, V3 *ln)
{
    V3 ds = sub(p1, p0); float t0, t1;
    int inside = clip_segment_box(p0, ds, h, &t0, &t1);
    if (!inside) {
        float l2 = segment_box_closest(p0, p1, h, sp, bp);
        if (l2 > TouchEpsilon * TouchEpsilon) { float l = sqrtf(l2); *ln = mul(sub(*sp, *bp), 1.f / l); return l; }
    } else *sp = add(p0, mul(ds, (t0 + t1) * 0.5f));
    return capsule_box_deep(p0, p1, h, ds, inside, t0, t1, sp, bp, ln);
}

INL int swept_misses_box(V3 w0, V3 w1, V3 p0, V3 p1, V3 l, V3 sweep, V3 h, float radii)
{
    float world = fabsf(w0.x) + fabsf(w0.y) + fabsf(w0.z) + fabsf(w1.x) + fabsf(w1.y) + fabsf(w1.z)
        + 3.f * (fabsf(sweep.x) + fabsf(sweep.y) + fabsf(sweep.z));
    float local = fabsf(p0.x) + fabsf(p0.y) + fabsf(p0.z) + fabsf(p1.x) + fabsf(p1.y) + fabsf(p1.z)
        + fabsf(l.x) + fabsf(l.y) + fabsf(l.z) + fabsf(h.x) + fabsf(h.y) + fabsf(h.z) + radii;
    float reach = radii + CastTolerance + SweepSlack * (world + local);
    V3 zero = v3(0, 0, 0);
    V3 lo = add(vmin(p0, p1), vmin(l, zero));
    V3 hi = add(vmax(p0, p1), vmax(l, zero));
    V3 a = v3(fabsf(h.x), fabsf(h.y), fabsf(h.z));
    return lo.x - reach > a.x || lo.y - reach > a.y || lo.z - reach > a.z || hi.x + reach < -a.x || hi.y + reach < -a.y || hi.z + reach < -a.z;
}

__attribute__((noinline)) static int cast_round_box(const Convex *moving, V3 translation, const Convex *box, float maxFraction, float *fraction, V3 *position, V3 *normal)
{
    *fraction = 0.f; *position = v3(0, 0, 0); *normal = v3(0, 0, 0);
    int capsule = moving->Type == 1;
    V3 w0 = moving->P0, w1 = moving->P1;
    float ra = moving->Radius, rb = box->Radius;
    V3 h = box->Half;
    V3 p0 = qrot(box->InvRot, sub(w0, box->P0));
    V3 p1 = capsule ? qrot(box->InvRot, sub(w1, box->P0)) : p0;
    V3 tm = mul(translation, maxFraction);
    if (swept_misses_box(w0, capsule ? w1 : w0, p0, p1, qrot(box->InvRot, tm), tm, h, ra + rb)) return 0;
    float t = 0.f;
    for (int it = 0;;) {
        V3 ln, bp, spx; float core;
        if (capsule) core = capsule_box_local(p0, p1, h, &spx, &bp, &ln);
        else core = sphere_box_local(p0, h, &ln, &bp);
        float dist = core - ra - rb;
        V3 n = qrot(box->Rot, ln);
        if (dist <= CastTolerance) {
            if (it == 0 && dist < 0.f && dot(translation, n) > 0.f && dist > -CastTolerance) return 0;
            *fraction = t; *position = add(add(box->P0, qrot(box->Rot, bp)), mul(n, rb)); *normal = n; return 1;
        }
        float closing = -dot(translation, n);
        if (closing <= 1e-12f) return 0;
        float dt = (dist - CastTolerance * 0.5f) / closing;
        t += dt;
        if (t > maxFraction || ++it == MaxCastIterations) return 0;
        V3 step = mul(translation, dt);
        w0 = add(w0, step); p0 = qrot(box->InvRot, sub(w0, box->P0));
        if (capsule) { w1 = add(w1, step); p1 = qrot(box->InvRot, sub(w1, box->P0)); }
    }
}

__attribute__((noinline)) static int cast_round_round(const Convex *moving, V3 translation, const Convex *target, float maxFraction, float *fraction, V3 *position, V3 *normal)
{
    *fraction = 0.f; *position = v3(0, 0, 0); *normal = v3(0, 0, 0);
    int kind = (int)moving->Type * 2 + (int)target->Type;
    V3 w0 = moving->P0, w1 = moving->P1, b0 = target->P0, b1 = target->P1;
    float ra = moving->Radius, rb = target->Radius, t = 0.f;
    for (int it = 0;;) {
        CD d;
        switch (kind) {
        case 0: d = sphere_sphere(w0, ra, b0, rb); break;
        case 1: d = sphere_capsule(w0, ra, b0, b1, rb); break;
        case 2: d = sphere_capsule(b0, rb, w0, w1, ra); d.Normal = neg(d.Normal); d.PointB = d.PointA; break;
        default: d = capsule_capsule(w0, w1, ra, b0, b1, rb); break;
        }
        if (d.Distance <= CastTolerance) {
            if (it == 0 && d.Distance < 0.f && dot(translation, d.Normal) > 0.f && d.Distance > -CastTolerance) return 0;
            *fraction = t; *position = d.PointB; *normal = d.Normal; return 1;
        }
        float closing = -dot(translation, d.Normal);
        if (closing <= 1e-12f) return 0;
        float dt = (d.Distance - CastTolerance * 0.5f) / closing;
        t += dt;
        if (t > maxFraction || ++it == MaxCastIterations) return 0;
        V3 step = mul(translation, dt);
        w0 = add(w0, step); w1 = add(w1, step);
    }
}

int cast_convex(const Convex *moving, const V3 *translation, const Convex *target, float maxFraction, float *fraction, V3 *position, V3 *normal)
{
    if (moving->Type <= 1) {
        if (target->Type == 2) return cast_round_box(moving, *translation, target, maxFraction, fraction, position, normal);
        if (target->Type <= 1) return cast_round_round(moving, *translation, target, maxFraction, fraction, position, normal);
    }
    return -1;
}
