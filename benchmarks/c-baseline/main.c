#include "cast.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static double now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1e9 + t.tv_nsec;
}

static double replay(const CastRecord *r, long n, int kind)
{
    volatile float sink = 0.f;
    long done = 0;
    double t0 = now();
    for (int rep = 0; rep < 5; rep++)
        for (long i = 0; i < n; i++) {
            const CastRecord *c = &r[i];
            if (kind >= 0 && (c->Target.Type == 2 ? 0 : 1) != kind) continue;
            float f; V3 p, nn;
            cast_convex(&c->Moving, &c->Translation, &c->Target, c->MaxFraction, &f, &p, &nn);
            sink += f;
            done++;
        }
    return (now() - t0) / (done ? done : 1);
}

static double best(const CastRecord *r, long n, int kind)
{
    double b = 1e30;
    for (int round = 0; round < 15; round++) {
        double t = replay(r, n, kind);
        if (t < b) b = t;
    }
    return b;
}

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s cast-corpus.bin\n", argv[0]); return 2; }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 2; }
    fseek(f, 0, SEEK_END);
    long size = ftell(f);
    fseek(f, 0, SEEK_SET);
    CastRecord *r = malloc(size);
    if (fread(r, 1, size, f) != (size_t)size) return 2;
    fclose(f);
    long n = size / (long)sizeof(CastRecord), differ = 0;
    for (long i = 0; i < n; i++) {
        float fr; V3 p, nn;
        int hit = cast_convex(&r[i].Moving, &r[i].Translation, &r[i].Target, r[i].MaxFraction, &fr, &p, &nn);
        if (hit != r[i].Hit || memcmp(&fr, &r[i].Fraction, 4) || memcmp(&p, &r[i].Position, 12) || memcmp(&nn, &r[i].Normal, 12)) differ++;
    }
    for (int w = 0; w < 3; w++) replay(r, n, -1);
    printf("  %ld casts, %ld differ from the C# bits, best of 15: all %.1f ns, round-box %.1f ns, round-round %.1f ns per cast\n", n, differ, best(r, n, -1), best(r, n, 0), best(r, n, 1));
    free(r);
    return differ ? 1 : 0;
}
