// core3d.h: everything for the on-Switch 3D viewer except hardware access (no libnx needed).
// Software 3D: orientation fusion, vibration extraction, spring-mass shake, rasteriser (z-buffer),
// bitmap font, and the scene. Frames: body x = right, y = forward (top edge), z = out of the face; world is z-up.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>

#define SW 1280
#define SH 720
#define TN 90
#define TAU 6.2831853f
#define RGB(r, g, b) (0xFF000000u | ((uint32_t)(b) << 16) | ((uint32_t)(g) << 8) | (uint32_t)(r))

typedef struct { float x, y, z; } V3;
typedef struct { float m[3][3]; } M3;
static inline V3 v3(float x, float y, float z) { V3 v = {x, y, z}; return v; }
static inline V3 vadd(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline V3 vsub(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline V3 vmul(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static inline float vdot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline V3 vcross(V3 a, V3 b) { return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
static inline float vlen(V3 a) { return sqrtf(vdot(a, a)); }
static inline V3 mmul(const M3 *R, V3 v) {
    return v3(R->m[0][0] * v.x + R->m[0][1] * v.y + R->m[0][2] * v.z,
              R->m[1][0] * v.x + R->m[1][1] * v.y + R->m[1][2] * v.z,
              R->m[2][0] * v.x + R->m[2][1] * v.y + R->m[2][2] * v.z);
}
static M3 qmat(const float q[4]) {
    float w = q[0], x = q[1], y = q[2], z = q[3];
    M3 R = {{{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)},
             {2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)},
             {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}}};
    return R;
}
static void qint(float q[4], V3 w, float dt) {   // integrate body-rate w (rad/s)
    float dq[4] = {-q[1] * w.x - q[2] * w.y - q[3] * w.z, q[0] * w.x + q[2] * w.z - q[3] * w.y,
                   q[0] * w.y - q[1] * w.z + q[3] * w.x, q[0] * w.z + q[1] * w.y - q[2] * w.x};
    float n = 0;
    for (int i = 0; i < 4; i++) { q[i] += 0.5f * dq[i] * dt; n += q[i] * q[i]; }
    n = 1.0f / sqrtf(n);
    for (int i = 0; i < 4; i++) q[i] *= n;
}
static M3 rot_to_up(V3 g) {                       // rotation taking unit g onto +z
    M3 I = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    V3 a = vcross(g, v3(0, 0, 1));
    float s = vlen(a), c = g.z;
    if (s < 1e-6f) { if (c < 0) { I.m[1][1] = -1; I.m[2][2] = -1; } return I; }
    float K[3][3] = {{0, -a.z, a.y}, {a.z, 0, -a.x}, {-a.y, a.x, 0}}, f = (1 - c) / (s * s);
    M3 R;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) {
        float k2 = K[i][0] * K[0][j] + K[i][1] * K[1][j] + K[i][2] * K[2][j];
        R.m[i][j] = (i == j) + K[i][j] + k2 * f;
    }
    return R;
}

// ------------------------------------------------------------- app state ----
typedef struct {
    float q[4];                 // body -> world orientation
    V3 lp, rawlp, vib, pos, vel; int haslp, hasraw;
    float vmag, peak;
    V3 trail[TN]; int tn;
    M3 cal; int flip;           // sensor -> model mapping (calibration), 180-degree swap
    float yaw, pitch, dist;     // camera
    float lx, ly, rx, ry; uint64_t btn;
    float sq[4], simT, shake;   // simulator state
} App;

static void app_reset_pose(App *a) { a->q[0] = 1; a->q[1] = a->q[2] = a->q[3] = 0; a->haslp = 0; a->tn = 0; }
static void app_init(App *a) {
    memset(a, 0, sizeof *a);
    a->cal = (M3){{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    a->sq[0] = 1; a->yaw = 0.5f; a->pitch = 0.42f; a->dist = 9.5f;
    app_reset_pose(a);
}
static V3 sensor_map(const App *a, V3 v) { v = mmul(&a->cal, v); if (a->flip) { v.x = -v.x; v.y = -v.y; } return v; }

// acc in G, gyr in rev/s, dt in seconds (already mapped into the model frame)
static void fuse(App *a, V3 acc, V3 gyr, float dt) {
    if (dt < 0.001f) dt = 0.001f;
    if (dt > 0.05f) dt = 0.05f;
    V3 w = vmul(gyr, TAU);
    float n = vlen(acc); M3 R = qmat(a->q);
    if (n > 0.7f && n < 1.3f)       // trust gravity only near 1 G
        w = vadd(w, vmul(vcross(vmul(acc, 1 / n), v3(R.m[2][0], R.m[2][1], R.m[2][2])), 2.0f));
    qint(a->q, w, dt);
    R = qmat(a->q);
    if (!a->haslp) { a->lp = acc; a->haslp = 1; }
    a->lp = vadd(a->lp, vmul(vsub(acc, a->lp), 0.12f));
    V3 hp = vsub(acc, a->lp);
    a->vib = mmul(&R, hp);
    float m = vlen(hp);
    a->vmag += (m - a->vmag) * (m > a->vmag ? 0.35f : 0.08f);
    a->peak = m > a->peak * 0.985f ? m : a->peak * 0.985f;
}
static void app_frame(App *a, float dt) {     // once per frame: spring-mass shake + trail
    float *p = &a->pos.x, *v = &a->vel.x, *u = &a->vib.x;
    for (int i = 0; i < 3; i++) {
        v[i] += (-70 * p[i] - 5 * v[i] + 90 * u[i]) * dt;
        p[i] += v[i] * dt;
        if (p[i] > 0.6f) p[i] = 0.6f;
        if (p[i] < -0.6f) p[i] = -0.6f;
    }
    if (a->tn == TN) { memmove(a->trail, a->trail + 1, sizeof(V3) * (TN - 1)); a->tn--; }
    a->trail[a->tn++] = a->vib;
}
static float frnd(void) { static uint32_t s = 12345; s = s * 1664525u + 1013904223u; return (s >> 8) / 16777216.0f - 0.5f; }
static void sim_step(App *a, float dt) {      // virtual controller: tumbles, shakes in bursts
    a->simT += dt; float t = a->simT;
    V3 g = v3(0.16f * sinf(0.7f * t), 0.12f * sinf(0.5f * t + 1), 0.08f * sinf(0.3f * t + 2));
    qint(a->sq, vmul(g, TAU), dt);
    M3 R = qmat(a->sq);
    V3 acc = v3(R.m[2][0], R.m[2][1], R.m[2][2]);
    int sh = a->shake > 0 || fmodf(t, 7.0f) > 5.2f; if (a->shake > 0) a->shake -= dt;
    float amp = sh ? 1.4f : 0.012f, nz = sh ? 0.12f : 0.008f, o = sinf(TAU * (13 + 2 * sinf(t)) * t);
    V3 ax = v3(sinf(0.9f * t), 0.6f * cosf(1.3f * t), 0.35f);
    acc = vadd(acc, vadd(vmul(ax, amp * o), v3(frnd() * nz, frnd() * nz, frnd() * nz)));
    g = vadd(g, v3(frnd() * nz * 0.3f, frnd() * nz * 0.3f, frnd() * nz * 0.3f));
    float ph = t * 1.6f;
    a->lx = 0.8f * cosf(ph); a->ly = 0.8f * sinf(ph); a->rx = 0.8f * cosf(-ph * 0.7f); a->ry = 0.8f * sinf(-ph * 0.7f);
    a->btn = (fmodf(t, 2.0f) < 0.3f ? 1 : 0) | (fmodf(t, 3.0f) > 2.6f ? 2 : 0);
    fuse(a, acc, g, dt);
}

// ------------------------------------------------------------ rasteriser ----
static uint32_t *g_px; static int g_stride; static float g_z[SW * SH];
static float g_cy, g_sy, g_cp, g_sp, g_dist;
typedef struct { float x, y, d; } P2;
#define TARGET v3(0.9f, 0, 0)

static P2 proj(V3 p) {
    p = vsub(p, TARGET);
    float x1 = g_cy * p.x - g_sy * p.y, y1 = g_sy * p.x + g_cy * p.y;
    float y2 = g_cp * y1 - g_sp * p.z, z2 = g_sp * y1 + g_cp * p.z;
    float d = g_dist + y2; if (d < 0.3f) d = 0.3f;
    float s = 1150.0f / d;
    P2 r = {SW / 2 + x1 * s, SH / 2 - z2 * s, d};
    return r;
}
static inline void put(int x, int y, uint32_t c) { if ((unsigned)x < SW && (unsigned)y < SH) g_px[y * g_stride + x] = c; }
static void rect(int x, int y, int w, int h, uint32_t c) { for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) put(x + i, y + j, c); }
static uint32_t shade(uint32_t c, float k) {
    int r = (c & 255) * k, g = ((c >> 8) & 255) * k, b = ((c >> 16) & 255) * k;
    return RGB(r > 255 ? 255 : r, g > 255 ? 255 : g, b > 255 ? 255 : b);
}
static uint32_t mixc(uint32_t a, uint32_t b, float t) {
    return RGB((int)((a & 255) + ((int)(b & 255) - (int)(a & 255)) * t), (int)(((a >> 8) & 255) + ((int)((b >> 8) & 255) - (int)((a >> 8) & 255)) * t),
               (int)(((a >> 16) & 255) + ((int)((b >> 16) & 255) - (int)((a >> 16) & 255)) * t));
}
static void line2(P2 a, P2 b, uint32_t c, int thick) {
    float dx = b.x - a.x, dy = b.y - a.y, n = fabsf(dx) > fabsf(dy) ? fabsf(dx) : fabsf(dy);
    if (n > 4000 || n != n) return;
    int steps = (int)n + 1;
    for (int i = 0; i <= steps; i++) { float t = (float)i / steps; rect((int)(a.x + dx * t) - thick / 2, (int)(a.y + dy * t) - thick / 2, thick, thick, c); }
}
static void line3(V3 a, V3 b, uint32_t c, int thick) { line2(proj(a), proj(b), c, thick); }

static void tri(P2 a, P2 b, P2 c, uint32_t col) {     // visible = negative area (screen y is down)
    float area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    if (area >= -0.01f) return;
    int x0 = (int)fminf(a.x, fminf(b.x, c.x)), x1 = (int)fmaxf(a.x, fmaxf(b.x, c.x)) + 1;
    int y0 = (int)fminf(a.y, fminf(b.y, c.y)), y1 = (int)fmaxf(a.y, fmaxf(b.y, c.y)) + 1;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > SW) x1 = SW;
    if (y1 > SH) y1 = SH;
    for (int y = y0; y < y1; y++) for (int x = x0; x < x1; x++) {
        float px = x + 0.5f, py = y + 0.5f;
        float w0 = (c.x - b.x) * (py - b.y) - (c.y - b.y) * (px - b.x);
        float w1 = (a.x - c.x) * (py - c.y) - (a.y - c.y) * (px - c.x);
        float w2 = (b.x - a.x) * (py - a.y) - (b.y - a.y) * (px - a.x);
        if (w0 > 0 || w1 > 0 || w2 > 0) continue;
        float d = (w0 * a.d + w1 * b.d + w2 * c.d) / area;
        if (d < g_z[y * SW + x]) { g_z[y * SW + x] = d; g_px[y * g_stride + x] = col; }
    }
}

static const int BF[6][4] = {{4, 5, 7, 6}, {0, 2, 3, 1}, {1, 3, 7, 5}, {0, 4, 6, 2}, {2, 6, 7, 3}, {0, 1, 5, 4}};
static const V3 BN[6] = {{0, 0, 1}, {0, 0, -1}, {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}};
static void box(V3 c, V3 h, const M3 *R, V3 pos, uint32_t col) {
    P2 pp[8];
    for (int i = 0; i < 8; i++) {
        V3 l = v3(c.x + ((i & 1) ? h.x : -h.x), c.y + ((i & 2) ? h.y : -h.y), c.z + ((i & 4) ? h.z : -h.z));
        pp[i] = proj(vadd(mmul(R, l), pos));
    }
    for (int f = 0; f < 6; f++) {
        V3 n = mmul(R, BN[f]);
        float lit = 0.45f + 0.55f * fmaxf(0, 0.30f * n.x - 0.40f * n.y + 0.86f * n.z);
        uint32_t k = shade(col, lit);
        tri(pp[BF[f][0]], pp[BF[f][1]], pp[BF[f][2]], k);
        tri(pp[BF[f][0]], pp[BF[f][2]], pp[BF[f][3]], k);
    }
}

// 3x5 font, rows are octal digits (3 bits each)
static const struct { char c; const char *r; } FONT[] = {
    {'0', "75557"}, {'1', "26227"}, {'2', "71747"}, {'3', "71717"}, {'4', "55711"}, {'5', "74717"}, {'6', "74757"}, {'7', "71111"},
    {'8', "75757"}, {'9', "75717"}, {'A', "25755"}, {'B', "65656"}, {'C', "74447"}, {'D', "65556"}, {'E', "74647"}, {'F', "74644"},
    {'G', "74557"}, {'H', "55755"}, {'I', "72227"}, {'J', "11152"}, {'K', "55655"}, {'L', "44447"}, {'M', "57755"}, {'N', "65555"},
    {'O', "25552"}, {'P', "65644"}, {'Q', "25573"}, {'R', "65655"}, {'S', "74717"}, {'T', "72222"}, {'U', "55557"}, {'V', "55552"},
    {'W', "55775"}, {'X', "55255"}, {'Y', "55222"}, {'Z', "71247"}, {'.', "00002"}, {':', "02020"}, {'-', "00700"}, {'+', "02720"}};
static void text(int x, int y, int s, uint32_t col, const char *t) {
    for (; *t; t++, x += 4 * s)
        for (unsigned i = 0; i < sizeof FONT / sizeof *FONT; i++)
            if (FONT[i].c == *t) {
                for (int r = 0; r < 5; r++) for (int k = 0; k < 3; k++)
                    if ((FONT[i].r[r] - '0') & (4 >> k)) rect(x + k * s, y + r * s, s, s, col);
                break;
            }
}

// ----------------------------------------------------------------- scene ----
#define FZ (-1.2f)
static void scene_render(App *a, uint32_t *px, int stride_px, int live, const char *status) {
    g_px = px; g_stride = stride_px;
    g_cy = cosf(a->yaw); g_sy = sinf(a->yaw); g_cp = cosf(a->pitch); g_sp = sinf(a->pitch); g_dist = a->dist;
    for (int y = 0; y < SH; y++) for (int x = 0; x < SW; x++) { px[y * stride_px + x] = RGB(14, 17, 22); g_z[y * SW + x] = 1e9f; }
    const uint32_t gridc = RGB(35, 42, 52);
    for (int i = -7; i <= 7; i++) line3(v3(i, -5, FZ), v3(i, 5, FZ), gridc, 1);
    for (int j = -5; j <= 5; j++) line3(v3(-7, j, FZ), v3(7, j, FZ), gridc, 1);

    M3 R = qmat(a->q);
    V3 pos = a->pos;
    // floor shadow
    P2 sh[4]; int k = 0;
    for (int sx = -1; sx <= 1; sx += 2) for (int sy = -1; sy <= 1; sy += 2) {
        V3 w = mmul(&R, v3(sx * 1.2f, sy * 0.475f, 0));
        sh[k++] = proj(v3(pos.x + w.x, pos.y + w.y, FZ));
    }
    // corners order from loops: (-,-),(-,+),(+,-),(+,+); draw both windings so culling cannot hide it
    tri(sh[0], sh[1], sh[3], RGB(8, 10, 13)); tri(sh[0], sh[3], sh[1], RGB(8, 10, 13));
    tri(sh[0], sh[3], sh[2], RGB(8, 10, 13)); tri(sh[0], sh[2], sh[3], RGB(8, 10, 13));

    // controller
    box(v3(0, 0, 0), v3(0.85f, 0.475f, 0.07f), &R, pos, RGB(74, 84, 100));
    box(v3(0, 0, 0.075f), v3(0.75f, 0.4f, 0.005f), &R, pos, RGB(40, 100, 160));
    box(v3(-1.02f, 0, 0), v3(0.17f, 0.475f, 0.07f), &R, pos, RGB(25, 195, 230));
    box(v3(1.02f, 0, 0), v3(0.17f, 0.475f, 0.07f), &R, pos, RGB(255, 77, 94));
    box(v3(-1.02f + a->lx * 0.05f, 0.22f + a->ly * 0.05f, 0.1f), v3(0.075f, 0.075f, 0.025f), &R, pos, RGB(120, 130, 145));
    box(v3(1.02f + a->rx * 0.05f, -0.2f + a->ry * 0.05f, 0.1f), v3(0.075f, 0.075f, 0.025f), &R, pos, RGB(120, 130, 145));
    static const float BD[4][2] = {{0.11f, 0}, {0, -0.11f}, {0, 0.11f}, {-0.11f, 0}};   // A B X Y
    for (int i = 0; i < 4; i++)
        box(v3(1.02f + BD[i][0], 0.22f + BD[i][1], 0.085f), v3(0.04f, 0.04f, 0.015f), &R, pos,
            (a->btn >> i) & 1 ? RGB(63, 185, 80) : RGB(150, 158, 172));

    // gravity + vibration arrows
    line3(pos, vadd(pos, v3(0, 0, -0.9f)), RGB(90, 169, 255), 3);
    float vm = vlen(a->vib);
    if (vm > 0.03f) {
        float L = vm * 1.6f; if (L > 2.4f) L = 2.4f;
        V3 tip = vadd(pos, vmul(a->vib, L / vm));
        line3(pos, tip, RGB(255, 180, 84), 3);
        P2 t = proj(tip); rect((int)t.x - 4, (int)t.y - 4, 9, 9, RGB(255, 216, 168));
    }

    // vibration cube with 3D trail
    const V3 C = {3.3f, 0, 0}; const float H = 1.2f, RG = 2.0f;
    for (int i = 0; i < 8; i++) for (int b = 0; b < 3; b++) if (!(i & (1 << b))) {
        V3 p0 = v3(C.x + ((i & 1) ? H : -H), C.y + ((i & 2) ? H : -H), C.z + ((i & 4) ? H : -H));
        V3 p1 = p0; (&p1.x)[b] += 2 * H;
        line3(p0, p1, RGB(47, 56, 70), 1);
    }
    static const uint32_t AX[3] = {RGB(230, 75, 75), RGB(63, 185, 80), RGB(75, 139, 230)};
    for (int b = 0; b < 3; b++) { V3 lo = C, hi = C; (&lo.x)[b] -= H; (&hi.x)[b] += H; line3(lo, hi, shade(AX[b], 0.6f), 1); }
    V3 prev = C;
    for (int i = 0; i < a->tn; i++) {
        V3 p = C;
        for (int b = 0; b < 3; b++) { float v = (&a->trail[i].x)[b] * (H / RG); if (v > H) v = H; if (v < -H) v = -H; (&p.x)[b] += v; }
        float t = (float)i / TN;
        if (i) line3(prev, p, mixc(RGB(42, 33, 24), RGB(255, 180, 84), t * t), 1 + (int)(2 * t));
        prev = p;
    }
    if (a->tn) { P2 h = proj(prev); rect((int)h.x - 5, (int)h.y - 5, 11, 11, RGB(255, 216, 168)); }

    // HUD
    char buf[96];
    text(16, 14, 3, live ? RGB(63, 185, 80) : RGB(90, 169, 255), live ? "LIVE" : "SIM");
    snprintf(buf, sizeof buf, "VIB %.2f G  PEAK %.2f G", a->vmag, a->peak);
    text(96, 14, 3, RGB(203, 213, 225), buf);
    rect(16, 40, 300, 10, RGB(28, 34, 43));
    float f = a->vmag / 1.5f; if (f > 1) f = 1;
    rect(16, 40, (int)(300 * f), 10, a->vmag < 0.3f ? RGB(63, 185, 80) : a->vmag < 0.9f ? RGB(255, 180, 84) : RGB(230, 75, 75));
    if (status && *status) text(16, 60, 3, RGB(255, 180, 84), status);
    text(16, SH - 30, 2, RGB(139, 149, 165), "DPAD ORBIT  ZL ZR ZOOM  Y CAL FLAT  X SWAP LR  B RESET YAW  A SHAKE  L SIM-LIVE  + QUIT");
}
