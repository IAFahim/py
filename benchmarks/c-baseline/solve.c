#include <immintrin.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

enum { RAx = 0, RAy = 8, RAz = 16, RBx = 24, RBy = 32, RBz = 40, Sep = 48, NMass = 56, T1Mass = 64, T2Mass = 72, Nimp = 80, T1imp = 88, T2imp = 96, Row = 104 };

typedef struct {
    int A[8], B[8];
    float Nx[8], Ny[8], Nz[8], T1x[8], T1y[8], T1z[8];
    float IA[48], IB[48];
    float Friction[8];
    int Count[8];
    float P[416];
} Block;

typedef struct { float v[16]; } State;

typedef struct { float BiasRate, MassScale, ImpulseScale, StiffBiasRate, StiffMassScale, StiffImpulseScale, InvH, Pushout; } Soft;

typedef __m256 V;

static inline V ld(const float *p) { return _mm256_loadu_ps(p); }
static inline void stv(float *p, V v) { _mm256_storeu_ps(p, v); }
static inline V add(V a, V b) { return _mm256_add_ps(a, b); }
static inline V sub(V a, V b) { return _mm256_sub_ps(a, b); }
static inline V mul(V a, V b) { return _mm256_mul_ps(a, b); }
static inline V gt(V a, V b) { return _mm256_cmp_ps(a, b, _CMP_GT_OQ); }
static inline V sel(V m, V a, V b) { return _mm256_blendv_ps(b, a, m); }
static inline V bc(float x) { return _mm256_set1_ps(x); }

static inline int block_points(const Block *c)
{
    const int *k = c->Count;
    int a = k[0] > k[1] ? k[0] : k[1], b = k[2] > k[3] ? k[2] : k[3], d = k[4] > k[5] ? k[4] : k[5], e = k[6] > k[7] ? k[6] : k[7];
    a = a > b ? a : b;
    d = d > e ? d : e;
    return a > d ? a : d;
}

static inline V pair(const State *st, int lo, int hi, int off)
{
    return _mm256_loadu2_m128(st[hi].v + off, st[lo].v + off);
}

static inline void transpose(V r0, V r1, V r2, V r3, V *c0, V *c1, V *c2, V *c3)
{
    V t0 = _mm256_unpacklo_ps(r0, r1), t1 = _mm256_unpacklo_ps(r2, r3), t2 = _mm256_unpackhi_ps(r0, r1), t3 = _mm256_unpackhi_ps(r2, r3);
    *c0 = _mm256_shuffle_ps(t0, t1, 0x44);
    *c1 = _mm256_shuffle_ps(t0, t1, 0xEE);
    *c2 = _mm256_shuffle_ps(t2, t3, 0x44);
    *c3 = _mm256_shuffle_ps(t2, t3, 0xEE);
}

static inline void gather(const State *st, const int *i, int off, V *x, V *y, V *z, V *w)
{
    transpose(pair(st, i[0], i[4], off), pair(st, i[1], i[5], off), pair(st, i[2], i[6], off), pair(st, i[3], i[7], off), x, y, z, w);
}

static inline void scatter(State *st, const int *i, unsigned mask, V x, V y, V z, V w, int off)
{
    V r0, r1, r2, r3;
    transpose(x, y, z, w, &r0, &r1, &r2, &r3);
    if (mask & 1) _mm_storeu_ps(st[i[0]].v + off, _mm256_castps256_ps128(r0));
    if (mask & 2) _mm_storeu_ps(st[i[1]].v + off, _mm256_castps256_ps128(r1));
    if (mask & 4) _mm_storeu_ps(st[i[2]].v + off, _mm256_castps256_ps128(r2));
    if (mask & 8) _mm_storeu_ps(st[i[3]].v + off, _mm256_castps256_ps128(r3));
    if (mask & 16) _mm_storeu_ps(st[i[4]].v + off, _mm256_extractf128_ps(r0, 1));
    if (mask & 32) _mm_storeu_ps(st[i[5]].v + off, _mm256_extractf128_ps(r1, 1));
    if (mask & 64) _mm_storeu_ps(st[i[6]].v + off, _mm256_extractf128_ps(r2, 1));
    if (mask & 128) _mm_storeu_ps(st[i[7]].v + off, _mm256_extractf128_ps(r3, 1));
}

static void warm_block(Block *c, State *st)
{
    V vAx, vAy, vAz, mA, wAx, wAy, wAz, vBx, vBy, vBz, mB, wBx, wBy, wBz, u;
    gather(st, c->A, 0, &vAx, &vAy, &vAz, &mA);
    gather(st, c->A, 4, &wAx, &wAy, &wAz, &u);
    gather(st, c->B, 0, &vBx, &vBy, &vBz, &mB);
    gather(st, c->B, 4, &wBx, &wBy, &wBz, &u);
    V nx = ld(c->Nx), ny = ld(c->Ny), nz = ld(c->Nz), ux = ld(c->T1x), uy = ld(c->T1y), uz = ld(c->T1z);
    V sx = sub(mul(ny, uz), mul(nz, uy)), sy = sub(mul(nz, ux), mul(nx, uz)), sz = sub(mul(nx, uy), mul(ny, ux));
    const float *ia = c->IA, *ib = c->IB;
    int np = block_points(c);
    for (int q = 0; q < np; q++) {
        const float *r = c->P + q * Row;
        V rAx = ld(r + RAx), rAy = ld(r + RAy), rAz = ld(r + RAz), rBx = ld(r + RBx), rBy = ld(r + RBy), rBz = ld(r + RBz);
        V pn = ld(r + Nimp), p1 = ld(r + T1imp), p2 = ld(r + T2imp);
        V Px = add(add(mul(nx, pn), mul(ux, p1)), mul(sx, p2));
        V Py = add(add(mul(ny, pn), mul(uy, p1)), mul(sy, p2));
        V Pz = add(add(mul(nz, pn), mul(uz, p1)), mul(sz, p2));
        vAx = add(vAx, mul(Px, mA)); vAy = add(vAy, mul(Py, mA)); vAz = add(vAz, mul(Pz, mA));
        V cx = sub(mul(rAy, Pz), mul(rAz, Py)), cy = sub(mul(rAz, Px), mul(rAx, Pz)), cz = sub(mul(rAx, Py), mul(rAy, Px));
        wAx = add(wAx, add(add(mul(ld(ia), cx), mul(ld(ia + 8), cy)), mul(ld(ia + 16), cz)));
        wAy = add(wAy, add(add(mul(ld(ia + 8), cx), mul(ld(ia + 24), cy)), mul(ld(ia + 32), cz)));
        wAz = add(wAz, add(add(mul(ld(ia + 16), cx), mul(ld(ia + 32), cy)), mul(ld(ia + 40), cz)));
        vBx = sub(vBx, mul(Px, mB)); vBy = sub(vBy, mul(Py, mB)); vBz = sub(vBz, mul(Pz, mB));
        cx = sub(mul(rBy, Pz), mul(rBz, Py)); cy = sub(mul(rBz, Px), mul(rBx, Pz)); cz = sub(mul(rBx, Py), mul(rBy, Px));
        wBx = sub(wBx, add(add(mul(ld(ib), cx), mul(ld(ib + 8), cy)), mul(ld(ib + 16), cz)));
        wBy = sub(wBy, add(add(mul(ld(ib + 8), cx), mul(ld(ib + 24), cy)), mul(ld(ib + 32), cz)));
        wBz = sub(wBz, add(add(mul(ld(ib + 16), cx), mul(ld(ib + 32), cy)), mul(ld(ib + 40), cz)));
    }
    V zero = _mm256_setzero_ps();
    unsigned wa = (unsigned)_mm256_movemask_ps(gt(mA, zero)), wb = (unsigned)_mm256_movemask_ps(gt(mB, zero));
    scatter(st, c->A, wa, vAx, vAy, vAz, mA, 0);
    scatter(st, c->A, wa, wAx, wAy, wAz, zero, 4);
    scatter(st, c->B, wb, vBx, vBy, vBz, mB, 0);
    scatter(st, c->B, wb, wBx, wBy, wBz, zero, 4);
}

static void solve_block(Block *c, State *st, const Soft *sp, int useBias)
{
    V vAx, vAy, vAz, mA, wAx, wAy, wAz, vBx, vBy, vBz, mB, wBx, wBy, wBz, u;
    gather(st, c->A, 0, &vAx, &vAy, &vAz, &mA);
    gather(st, c->A, 4, &wAx, &wAy, &wAz, &u);
    gather(st, c->B, 0, &vBx, &vBy, &vBz, &mB);
    gather(st, c->B, 4, &wBx, &wBy, &wBz, &u);
    V nx = ld(c->Nx), ny = ld(c->Ny), nz = ld(c->Nz), ux = ld(c->T1x), uy = ld(c->T1y), uz = ld(c->T1z);
    V sx = sub(mul(ny, uz), mul(nz, uy)), sy = sub(mul(nz, ux), mul(nx, uz)), sz = sub(mul(nx, uy), mul(ny, ux));
    V fr = ld(c->Friction), zero = _mm256_setzero_ps(), one = bc(1.f);
    const float *ia = c->IA, *ib = c->IB;
    int np = block_points(c);
    for (int q = 0; q < np; q++) {
        float *r = c->P + q * Row;
        V rAx = ld(r + RAx), rAy = ld(r + RAy), rAz = ld(r + RAz), rBx = ld(r + RBx), rBy = ld(r + RBy), rBz = ld(r + RBz);
        V maxF = mul(fr, ld(r + Nimp));
        V dx = sub(add(vAx, sub(mul(wAy, rAz), mul(wAz, rAy))), add(vBx, sub(mul(wBy, rBz), mul(wBz, rBy))));
        V dy = sub(add(vAy, sub(mul(wAz, rAx), mul(wAx, rAz))), add(vBy, sub(mul(wBz, rBx), mul(wBx, rBz))));
        V dz = sub(add(vAz, sub(mul(wAx, rAy), mul(wAy, rAx))), add(vBz, sub(mul(wBx, rBy), mul(wBy, rBx))));
        V v1 = add(add(mul(ux, dx), mul(uy, dy)), mul(uz, dz));
        V v2 = add(add(mul(sx, dx), mul(sy, dy)), mul(sz, dz));
        V o1 = ld(r + T1imp), o2 = ld(r + T2imp);
        V n1 = sub(o1, mul(ld(r + T1Mass), v1)), n2 = sub(o2, mul(ld(r + T2Mass), v2));
        V l2 = add(mul(n1, n1), mul(n2, n2));
        V clamp = gt(l2, mul(maxF, maxF));
        V k = _mm256_div_ps(maxF, _mm256_sqrt_ps(l2));
        n1 = sel(clamp, mul(n1, k), n1);
        n2 = sel(clamp, mul(n2, k), n2);
        V d1 = sub(n1, o1), d2 = sub(n2, o2);
        stv(r + T1imp, n1);
        stv(r + T2imp, n2);
        V Px = add(mul(ux, d1), mul(sx, d2)), Py = add(mul(uy, d1), mul(sy, d2)), Pz = add(mul(uz, d1), mul(sz, d2));
        vAx = add(vAx, mul(Px, mA)); vAy = add(vAy, mul(Py, mA)); vAz = add(vAz, mul(Pz, mA));
        V cx = sub(mul(rAy, Pz), mul(rAz, Py)), cy = sub(mul(rAz, Px), mul(rAx, Pz)), cz = sub(mul(rAx, Py), mul(rAy, Px));
        wAx = add(wAx, add(add(mul(ld(ia), cx), mul(ld(ia + 8), cy)), mul(ld(ia + 16), cz)));
        wAy = add(wAy, add(add(mul(ld(ia + 8), cx), mul(ld(ia + 24), cy)), mul(ld(ia + 32), cz)));
        wAz = add(wAz, add(add(mul(ld(ia + 16), cx), mul(ld(ia + 32), cy)), mul(ld(ia + 40), cz)));
        vBx = sub(vBx, mul(Px, mB)); vBy = sub(vBy, mul(Py, mB)); vBz = sub(vBz, mul(Pz, mB));
        cx = sub(mul(rBy, Pz), mul(rBz, Py)); cy = sub(mul(rBz, Px), mul(rBx, Pz)); cz = sub(mul(rBx, Py), mul(rBy, Px));
        wBx = sub(wBx, add(add(mul(ld(ib), cx), mul(ld(ib + 8), cy)), mul(ld(ib + 16), cz)));
        wBy = sub(wBy, add(add(mul(ld(ib + 8), cx), mul(ld(ib + 24), cy)), mul(ld(ib + 32), cz)));
        wBz = sub(wBz, add(add(mul(ld(ib + 16), cx), mul(ld(ib + 32), cy)), mul(ld(ib + 40), cz)));
    }
    V pAx, pAy, pAz, pBx, pBy, pBz, hAx, hAy, hAz, hBx, hBy, hBz;
    gather(st, c->A, 8, &pAx, &pAy, &pAz, &u);
    gather(st, c->B, 8, &pBx, &pBy, &pBz, &u);
    gather(st, c->A, 12, &hAx, &hAy, &hAz, &u);
    gather(st, c->B, 12, &hBx, &hBy, &hBz, &u);
    V stiff = _mm256_or_ps(_mm256_cmp_ps(mA, zero, _CMP_EQ_OQ), _mm256_cmp_ps(mB, zero, _CMP_EQ_OQ));
    V biasRate = sel(stiff, bc(sp->StiffBiasRate), bc(sp->BiasRate));
    V massScale = sel(stiff, bc(sp->StiffMassScale), bc(sp->MassScale));
    V impulseScale = sel(stiff, bc(sp->StiffImpulseScale), bc(sp->ImpulseScale));
    V invH = bc(sp->InvH), negPush = bc(-sp->Pushout);
    V dpn = add(add(mul(nx, sub(pAx, pBx)), mul(ny, sub(pAy, pBy))), mul(nz, sub(pAz, pBz)));
    for (int q = 0; q < np; q++) {
        float *r = c->P + q * Row;
        V rAx = ld(r + RAx), rAy = ld(r + RAy), rAz = ld(r + RAz), rBx = ld(r + RBx), rBy = ld(r + RBy), rBz = ld(r + RBz);
        V gAx = sub(mul(rAy, nz), mul(rAz, ny)), gAy = sub(mul(rAz, nx), mul(rAx, nz)), gAz = sub(mul(rAx, ny), mul(rAy, nx));
        V gBx = sub(mul(rBy, nz), mul(rBz, ny)), gBy = sub(mul(rBz, nx), mul(rBx, nz)), gBz = sub(mul(rBx, ny), mul(rBy, nx));
        V sep = sub(add(add(ld(r + Sep), dpn), add(add(mul(hAx, gAx), mul(hAy, gAy)), mul(hAz, gAz))), add(add(mul(hBx, gBx), mul(hBy, gBy)), mul(hBz, gBz)));
        V pos = gt(sep, zero), bias, ms, isc;
        if (useBias) {
            V bs = mul(biasRate, sep);
            bias = sel(pos, mul(sep, invH), sel(gt(bs, negPush), bs, negPush));
            ms = sel(pos, one, massScale);
            isc = sel(pos, zero, impulseScale);
        } else {
            bias = sel(pos, mul(sep, invH), zero);
            ms = one;
            isc = zero;
        }
        V vn = sub(add(add(add(mul(nx, sub(vAx, vBx)), mul(ny, sub(vAy, vBy))), mul(nz, sub(vAz, vBz))), add(add(mul(wAx, gAx), mul(wAy, gAy)), mul(wAz, gAz))), add(add(mul(wBx, gBx), mul(wBy, gBy)), mul(wBz, gBz)));
        V old = ld(r + Nimp);
        V negm = _mm256_xor_ps(ld(r + NMass), bc(-0.f));
        V imp = sub(mul(mul(negm, ms), add(vn, bias)), mul(isc, old));
        V sum = add(old, imp);
        V next = sel(gt(sum, zero), sum, zero);
        imp = sub(next, old);
        stv(r + Nimp, next);
        V ja = mul(imp, mA);
        vAx = add(vAx, mul(nx, ja)); vAy = add(vAy, mul(ny, ja)); vAz = add(vAz, mul(nz, ja));
        wAx = add(wAx, mul(add(add(mul(ld(ia), gAx), mul(ld(ia + 8), gAy)), mul(ld(ia + 16), gAz)), imp));
        wAy = add(wAy, mul(add(add(mul(ld(ia + 8), gAx), mul(ld(ia + 24), gAy)), mul(ld(ia + 32), gAz)), imp));
        wAz = add(wAz, mul(add(add(mul(ld(ia + 16), gAx), mul(ld(ia + 32), gAy)), mul(ld(ia + 40), gAz)), imp));
        V jb = mul(imp, mB);
        vBx = sub(vBx, mul(nx, jb)); vBy = sub(vBy, mul(ny, jb)); vBz = sub(vBz, mul(nz, jb));
        wBx = sub(wBx, mul(add(add(mul(ld(ib), gBx), mul(ld(ib + 8), gBy)), mul(ld(ib + 16), gBz)), imp));
        wBy = sub(wBy, mul(add(add(mul(ld(ib + 8), gBx), mul(ld(ib + 24), gBy)), mul(ld(ib + 32), gBz)), imp));
        wBz = sub(wBz, mul(add(add(mul(ld(ib + 16), gBx), mul(ld(ib + 32), gBy)), mul(ld(ib + 40), gBz)), imp));
    }
    unsigned wa = (unsigned)_mm256_movemask_ps(gt(mA, zero)), wb = (unsigned)_mm256_movemask_ps(gt(mB, zero));
    scatter(st, c->A, wa, vAx, vAy, vAz, mA, 0);
    scatter(st, c->A, wa, wAx, wAy, wAz, zero, 4);
    scatter(st, c->B, wb, vBx, vBy, vBz, mB, 0);
    scatter(st, c->B, wb, wBx, wBy, wBz, zero, 4);
}

static void pass(Block *blocks, State *st, const int *start, int colors, const Soft *sp, int phase)
{
    for (int c = 0; c < colors; c++)
        for (int b = start[c]; b < start[c + 1]; b++) {
            if (phase == 0) warm_block(blocks + b, st);
            else solve_block(blocks + b, st, sp, phase == 1);
        }
}

static double now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1e3 + t.tv_nsec * 1e-6;
}

static int cmpd(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return x < y ? -1 : x > y; }

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s solve-corpus.bin\n", argv[0]); return 2; }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 2; }
    int head[4];
    Soft sp;
    if (fread(head, 4, 4, f) != 4 || fread(&sp, sizeof sp, 1, f) != 1) return 2;
    int colors = head[0], nb = head[1], ns = head[2], manifolds = head[3];
    int *start = malloc(sizeof(int) * (colors + 1));
    Block *in = aligned_alloc(64, sizeof(Block) * nb), *blocks = aligned_alloc(64, sizeof(Block) * nb), *outB = malloc(sizeof(Block) * nb);
    State *sin = aligned_alloc(64, sizeof(State) * ns), *st = aligned_alloc(64, sizeof(State) * ns), *outS = malloc(sizeof(State) * ns);
    double csharp;
    if (fread(start, 4, colors + 1, f) != (size_t)(colors + 1) || fread(sin, sizeof(State), ns, f) != (size_t)ns || fread(in, sizeof(Block), nb, f) != (size_t)nb
        || fread(outS, sizeof(State), ns, f) != (size_t)ns || fread(outB, sizeof(Block), nb, f) != (size_t)nb || fread(&csharp, 8, 1, f) != 1) { fprintf(stderr, "short corpus\n"); return 2; }
    fclose(f);
    memcpy(blocks, in, sizeof(Block) * nb);
    memcpy(st, sin, sizeof(State) * ns);
    pass(blocks, st, start, colors, &sp, 0);
    pass(blocks, st, start, colors, &sp, 1);
    pass(blocks, st, start, colors, &sp, 2);
    int same = memcmp(st, outS, sizeof(State) * ns) == 0 && memcmp(blocks, outB, sizeof(Block) * nb) == 0;
    double t[21];
    for (int rep = 0; rep < 21; rep++) {
        double t0 = now();
        pass(blocks, st, start, colors, &sp, 0);
        pass(blocks, st, start, colors, &sp, 1);
        pass(blocks, st, start, colors, &sp, 2);
        t[rep] = now() - t0;
    }
    qsort(t, 21, sizeof(double), cmpd);
    printf("  %d colours, %d blocks, %d manifolds: bits %s C#; warm+solve+relax C %.3f ms (%.1f ns per manifold), C# %.3f ms (%.1f ns), C#/C %.2f\n",
        colors, start[colors], manifolds, same ? "equal to" : "DIFFER from", t[10], t[10] * 1e6 / manifolds, csharp, csharp * 1e6 / manifolds, csharp / t[10]);
    return same ? 0 : 1;
}
