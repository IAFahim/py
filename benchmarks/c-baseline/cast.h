#include <math.h>
#include <stdint.h>
typedef struct { float x, y, z; } V3;
typedef struct { float x, y, z, w; } Q;
typedef struct {
    uint8_t Type; uint8_t pad[3];
    float Radius;
    V3 P0, P1, P2, P3, Half;
    Q Rot, InvRot;
    void *Verts;
    int Count; int pad2;
} Convex;
typedef struct {
    Convex Moving, Target;
    V3 Translation; float MaxFraction;
    int Hit; float Fraction; V3 Position; V3 Normal;
} CastRecord;

#define INL static inline __attribute__((always_inline))
INL V3 v3(float x, float y, float z) { V3 r = {x, y, z}; return r; }
INL V3 add(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
INL V3 sub(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
INL V3 neg(V3 a) { return v3(-a.x, -a.y, -a.z); }
INL V3 mul(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
INL float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
INL V3 cross(V3 a, V3 b) { return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
INL float lsq(V3 a) { return a.x * a.x + a.y * a.y + a.z * a.z; }
INL float fmn(float a, float b) { return a < b ? a : b; }
INL float fmx(float a, float b) { return a > b ? a : b; }
INL V3 vmin(V3 a, V3 b) { return v3(fmn(a.x, b.x), fmn(a.y, b.y), fmn(a.z, b.z)); }
INL V3 vmax(V3 a, V3 b) { return v3(fmx(a.x, b.x), fmx(a.y, b.y), fmx(a.z, b.z)); }
INL float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
INL float idx(V3 v, int i) { return i == 0 ? v.x : i == 1 ? v.y : v.z; }
INL V3 qrot(Q q, V3 v) { V3 u = v3(q.x, q.y, q.z); V3 t = mul(cross(u, v), 2.0f); return add(add(v, mul(t, q.w)), cross(u, t)); }
INL V3 normalize(V3 a) { return mul(a, 1.0f / sqrtf(lsq(a))); }

int cast_convex(const Convex *moving, const V3 *translation, const Convex *target, float maxFraction, float *fraction, V3 *position, V3 *normal);
