/* mcp_model: the reference for the M65-MCP (spec in mcp_model.h, src/mcp/MCP1.md, MCP2.md, MCP3.md). */
#include <string.h>
#include "softfloat.h"
#include "mcp_model.h"

const uint32_t mcp_const[16] = {
    0x00000000, 0x3F800000, 0x40000000, 0x3F000000,   /* 0, 1, 2, 0.5 */
    0x41200000, 0x40490FDB, 0x3FC90FDB, 0x40C90FDB,   /* 10, pi, pi/2, 2pi */
    0x402DF854, 0x3F317218, 0x3FB8AA3B, 0x3E9A209B,   /* e, ln 2, log2 e, log10 2 */
    0x3FB504F3, 0x3F3504F3, 0x7F800000, MCP_DEFAULT_NAN  /* sqrt 2, 1/sqrt 2, +inf, NaN */
};

static float32_t F(uint32_t v) { float32_t f; f.v = v; return f; }

static int is_nan(uint32_t v) { return (v & 0x7F800000) == 0x7F800000 && (v & 0x007FFFFF); }
static int is_snan(uint32_t v) { return is_nan(v) && !(v & 0x00400000); }

/* SoftFloat's rounding mode for MCTRL's */
static uint_fast8_t sf_mode(int rm)
{
    static const uint_fast8_t m[4] = {
        softfloat_round_near_even, softfloat_round_min, softfloat_round_max, softfloat_round_minMag
    };
    return m[rm & 3];
}

/* SoftFloat's flags as MFLAGS bits */
static uint8_t mflags_of(uint_fast8_t f)
{
    return (uint8_t)((f & softfloat_flag_invalid ? MCP_FL_INVALID : 0)
                   | (f & softfloat_flag_infinite ? MCP_FL_DIVZERO : 0)
                   | (f & softfloat_flag_overflow ? MCP_FL_OVERFLOW : 0)
                   | (f & softfloat_flag_underflow ? MCP_FL_UNDERFLOW : 0)
                   | (f & softfloat_flag_inexact ? MCP_FL_INEXACT : 0));
}

/* minNum / maxNum (IEEE 754-2008) with -0 below +0 */
static uint32_t minmax(uint32_t a, uint32_t b, int max, uint8_t *fl)
{
    if (is_snan(a) || is_snan(b)) {
        *fl |= MCP_FL_INVALID;
        return MCP_DEFAULT_NAN;
    }
    if (is_nan(a) && is_nan(b)) return MCP_DEFAULT_NAN;
    if (is_nan(a)) return b;
    if (is_nan(b)) return a;
    if (((a | b) & 0x7FFFFFFF) == 0)              /* two zeros: by sign */
        return max ? (a & b) : (a | b);
    int a_lt_b = f32_lt_quiet(F(a), F(b));
    return (a_lt_b != max) ? a : b;
}

static uint8_t class_of(uint32_t v)
{
    uint8_t c = (uint8_t)(v >> 31);
    uint32_t e = (v >> 23) & 0xFF, m = v & 0x007FFFFF;
    if (e == 0) c |= m ? 0x04 : 0x02;             /* subnormal / zero */
    else if (e < 0xFF) c |= 0x08;                 /* normal */
    else if (!m) c |= 0x10;                       /* infinity */
    else c |= (m & 0x00400000) ? 0x20 : 0x40;     /* quiet / signalling NaN */
    return c;
}

mcp_res mcp_core(int op, uint32_t a, uint32_t b, int rmode)
{
    mcp_res res;
    memset(&res, 0, sizeof res);
    softfloat_roundingMode = sf_mode(rmode);
    softfloat_detectTininess = softfloat_tininess_afterRounding;
    softfloat_exceptionFlags = 0;
    uint8_t extra = 0;                            /* flags not raised through SoftFloat */
    res.wr_f = 1;
    switch (op) {
    case MCP_FMOVE: res.r = b; break;
    case MCP_FADD:  res.r = f32_add(F(a), F(b)).v; break;
    case MCP_FSUB:  res.r = f32_sub(F(a), F(b)).v; break;
    case MCP_FSUBR: res.r = f32_sub(F(b), F(a)).v; break;
    case MCP_FMUL:  res.r = f32_mul(F(a), F(b)).v; break;
    case MCP_FDIV:  res.r = f32_div(F(a), F(b)).v; break;
    case MCP_FDIVR: res.r = f32_div(F(b), F(a)).v; break;
    case MCP_FRECIP: res.r = f32_div(F(0x3F800000), F(b)).v; break;
    case MCP_FSQRT: res.r = f32_sqrt(F(b)).v; break;
    case MCP_FABS:  res.r = b & 0x7FFFFFFF; break;
    case MCP_FNEG:  res.r = b ^ 0x80000000; break;
    case MCP_FRINT: res.r = f32_roundToInt(F(b), sf_mode(rmode), false).v; break;
    case MCP_FTRUNC: res.r = f32_roundToInt(F(b), softfloat_round_minMag, false).v; break;
    case MCP_FMIN:  res.r = minmax(a, b, 0, &extra); break;
    case MCP_FMAX:  res.r = minmax(a, b, 1, &extra); break;
    case MCP_FCONST: res.r = mcp_const[b & 15]; break;
    case MCP_FCMP:
        res.wr_f = 0;
        res.wr_cond = 1;
        if (is_nan(a) || is_nan(b)) {
            res.cond = 0x08;
            if (is_snan(a) || is_snan(b)) extra |= MCP_FL_INVALID;
        } else if (f32_eq(F(a), F(b))) res.cond = 0x02;
        else if (f32_lt_quiet(F(a), F(b))) res.cond = 0x01;
        else res.cond = 0x04;
        softfloat_exceptionFlags = 0;             /* (the quiet compares raise nothing here) */
        break;
    case MCP_FCLASS:
        res.wr_f = 0;
        res.wr_cond = 1;
        res.cond = class_of(b);
        break;
    case MCP_FTOI:
        res.wr_f = 0;
        res.wr_mint = 1;
        res.mint = (uint32_t)f32_to_i32(F(b), sf_mode(rmode), true);
        break;
    case MCP_FTOX:                                /* round(b * 2^16), the product exact in f64 */
        res.wr_f = 0;
        res.wr_mint = 1;
        res.mint = (uint32_t)f64_to_i32(f64_mul(f32_to_f64(F(b)), (float64_t){0x40F0000000000000ull}),
                                        sf_mode(rmode), true);
        break;
    case MCP_FTOI16: {
        res.wr_f = 0;
        res.wr_mint = 1;
        int32_t v = f32_to_i32(F(b), sf_mode(rmode), true);
        if (softfloat_exceptionFlags & softfloat_flag_invalid) {
            v = is_nan(b) ? 0 : (b >> 31) ? -32768 : 32767;
        } else if (v > 32767 || v < -32768) {     /* the rounded integer does not fit */
            v = v > 0 ? 32767 : -32768;
            softfloat_exceptionFlags = softfloat_flag_invalid;
        }
        res.mint = (uint32_t)v;
        break;
    }
    case MCP_ILD: res.r = i32_to_f32((int32_t)b).v; break;
    case MCP_XLD: {                               /* round(v) * 2^-16: exact scaling, |result| >= 2^-16 */
        uint32_t r = i32_to_f32((int32_t)b).v;
        res.r = (r & 0x7FFFFFFF) ? r - (16u << 23) : r;
        break;
    }
    default:                                      /* (not a core operation) */
        res.wr_f = 0;
        break;
    }
    res.flags = (uint8_t)(mflags_of(softfloat_exceptionFlags) | extra);
    return res;
}

uint32_t mcp_fma(uint32_t a, uint32_t b, uint32_t c, int rmode, uint8_t *flags)
{
    softfloat_roundingMode = sf_mode(rmode);
    softfloat_detectTininess = softfloat_tininess_afterRounding;
    softfloat_exceptionFlags = 0;
    uint32_t r = f32_mulAdd(F(a), F(b), F(c)).v;
    *flags |= mflags_of(softfloat_exceptionFlags);
    return r;
}

void mcp_reset(mcp_state *s)
{
    static mcp_cmd keep[512];                       /* (MRESET keeps the program memory, */
    static uint8_t vin[16384], vout[MCP_SMEM_MAX];  /*  the vertex array, the result buffer, */
    static uint32_t ctab[32768], cattr[8];          /*  the cell unit's table and records) */
    int stage = s->stage, sbits = s->sbits;
    memcpy(keep, s->prog, sizeof keep);
    memcpy(vin, s->vin, sizeof vin);
    memcpy(vout, s->vout, sizeof vout);
    memcpy(ctab, s->ctab, sizeof ctab);
    memcpy(cattr, s->cattr, sizeof cattr);
    memset(s, 0, sizeof *s);
    memcpy(s->prog, keep, sizeof keep);
    memcpy(s->vin, vin, sizeof vin);
    memcpy(s->vout, vout, sizeof vout);
    memcpy(s->ctab, ctab, sizeof ctab);
    memcpy(s->cattr, cattr, sizeof cattr);
    s->stage = stage;
    s->sbits = sbits;
    s->mplimit = 0x100000;
    s->cset[MCPC_WORDS] = 40;                       /* 160 x 100 cells by rows */
    s->cset[MCPC_PAIRS] = 50;
    s->cset[MCPC_STRIDE] = 40;
    s->cset[MCPC_SEL] = MCPC_RARE << 4;             /* a coin, a coin, a rare bit */
    s->cset[MCPC_RATE] = 0x444;                     /* 1 in 16 */
    s->cgen = MCPC_SEED;
}

/* ---- the vertex path (stage 4) ---- */

int mcp_vfmt_size(int fmt)
{
    return (fmt & 1 ? 12 : 8) + (fmt & 2 ? 4 : 0) + (fmt & 4 ? 4 : 0) + 4 * ((fmt >> 3) & 3);
}

int mcp_vfmt_offset(int fmt, int field)
{
    int pos = fmt & 1 ? 12 : 8, nrm = fmt & 2 ? 4 : 0, col = fmt & 4 ? 4 : 0;
    switch (field) {
    case 0: return 0;
    case 1: return nrm ? pos : -1;
    case 2: return col ? pos + nrm : -1;
    default: return (fmt >> 3) & 3 ? pos + nrm + col : -1;
    }
}

/* an integer i (|i| < 2^16) times 2^-k as FP32: exact */
static uint32_t int_scaled(int32_t i, int k)
{
    uint32_t r = i32_to_f32(i).v;
    return (r & 0x7FFFFFFF) ? r - ((uint32_t)k << 23) : r;
}

/* the vertex array's word at byte address a (bits 1-0 ignored), little-endian */
static uint32_t vin_word(const mcp_state *s, int a)
{
    a &= 0x3FFC;
    return (uint32_t)s->vin[a] | (uint32_t)s->vin[a + 1] << 8 | (uint32_t)s->vin[a + 2] << 16
           | (uint32_t)s->vin[a + 3] << 24;
}

uint32_t mcp_vout_conv(uint32_t v, int fmt, int rm, uint8_t *flags)
{
    static const struct { int k; int64_t lo, hi; } c[] = {
        [MCPV_S12_4] = {4, -32768, 32767}, [MCPV_U16] = {16, 0, 65535}, [MCPV_S16] = {0, -32768, 32767},
        [MCPV_S16_16] = {16, -2147483648LL, 2147483647LL}, [MCPV_U8] = {8, 0, 255}
    };
    if (fmt == MCPV_F32 || fmt == MCPV_F32HI) return v;
    /* v x 2^k exactly in f64, rounded to an integer by MCTRL's mode; NaN 0;
     * out of the format's range: the bound, invalid only */
    softfloat_exceptionFlags = 0;
    float64_t x = f64_mul(f32_to_f64(F(v)), (float64_t){(uint64_t)(1023 + c[fmt].k) << 52});
    int64_t n = f64_to_i64(x, sf_mode(rm), true);
    uint8_t fl = mflags_of(softfloat_exceptionFlags);
    if (is_nan(v)) {
        n = 0;
        fl = MCP_FL_INVALID;
    } else if (n < c[fmt].lo || n > c[fmt].hi || (softfloat_exceptionFlags & softfloat_flag_invalid)) {
        n = (v >> 31) ? c[fmt].lo : c[fmt].hi;
        fl = MCP_FL_INVALID;
    }
    *flags |= fl;
    return (uint32_t)n;
}

/* the state memory's size in bytes less one (stage 6; before it 32 KB) */
static uint32_t smask(const mcp_state *s)
{
    return (1u << (s->stage >= 6 && s->sbits ? s->sbits : 15)) - 1;
}

/* the result buffer: n bytes of v at the current entry's byte off; from
 * stage 6 with u = 1-4 at byte off from the word Pu points at instead (no
 * wrap inside an entry then: only at the memory's end) */
static void vout_put_u(mcp_state *s, int u, int off, uint32_t v, int n)
{
    if (u) {
        uint32_t base = s->p[u] * 4 + (uint32_t)off;
        for (int k = 0; k < n; k++) s->vout[(base + (uint32_t)k) & smask(s)] = (uint8_t)(v >> (8 * k));
        return;
    }
    int base = (s->vtxidx & 1023) * 32;
    for (int k = 0; k < n; k++) s->vout[base + ((off + k) & 31)] = (uint8_t)(v >> (8 * k));
}

static void vout_put(mcp_state *s, int off, uint32_t v, int n)
{
    vout_put_u(s, 0, off, v, n);
}

/* EIN Fd: the value at offset off (in the format's own size) from the word
 * Pk points at. Formats: 0 FP32, 1 FP32's top half (the low half 0), 2 s16
 * 12.4, 3 u16 x 2^-16. Every conversion is exact. */
static uint32_t ein(const mcp_state *s, int k, int fmt, int off)
{
    uint32_t a = s->p[k] * 4 + (uint32_t)off * (fmt ? 2 : 4), w = 0;
    for (int i = 0; i < (fmt ? 2 : 4); i++) w |= (uint32_t)s->vout[(a + (uint32_t)i) & smask(s)] << (8 * i);
    switch (fmt) {
    case 0: return w;
    case 1: return w << 16;
    case 2: return int_scaled((int16_t)w, 4);
    default: return int_scaled((int32_t)w, 16);
    }
}

/* VIN Vd, field t: X_OK or X_BAD */
static int exec_vin(mcp_state *s, int d, int t)
{
    int fmt = s->vfmt, off = mcp_vfmt_offset(fmt, t);
    uint32_t *vd = &s->f[4 * (d & 3)], r[4];
    if (t > 2 || off < 0) return 3;                 /* (X_BAD, defined below) */
    int a = s->vinidx + off;
    if (t == 0 && (fmt & 1)) {                      /* FP32 x, y, z: as they are */
        for (int k = 0; k < 3; k++) r[k] = vin_word(s, a + 4 * k);
        r[3] = 0x3F800000;
    } else if (t == 0) {                            /* s16 x, y, z: x 2^-VPOSEXP */
        uint32_t w0 = vin_word(s, a), w1 = vin_word(s, a + 4);
        r[0] = int_scaled((int16_t)(w0 & 0xFFFF), s->vposexp & 15);
        r[1] = int_scaled((int16_t)(w0 >> 16), s->vposexp & 15);
        r[2] = int_scaled((int16_t)(w1 & 0xFFFF), s->vposexp & 15);
        r[3] = 0x3F800000;
    } else if (t == 1) {                            /* s8 nx, ny, nz: x 2^-7 */
        uint32_t w = vin_word(s, a);
        for (int k = 0; k < 3; k++) r[k] = int_scaled((int8_t)(w >> (8 * k)), 7);
        r[3] = 0;
    } else {                                        /* u8 r, g, b, a: x 2^-8 */
        uint32_t w = vin_word(s, a);
        for (int k = 0; k < 4; k++) r[k] = int_scaled((int32_t)((w >> (8 * k)) & 255), 8);
    }
    memcpy(vd, r, sizeof r);
    return 0;
}

/* ---- commands ---- */

enum { X_OK, X_EXIT, X_END, X_BAD };      /* exec_cmd: go on, PEXIT taken, PEND, a bad command */
#define X_SKIP 16                         /* (+ n: PSKIP taken, n commands skipped) */
#define X_JUMP 1024                       /* (+ the entry: PLOOP or PJUMP taken) */

uint8_t mcp_clip_codes(const uint32_t v[4])
{
    for (int k = 0; k < 4; k++)
        if (is_nan(v[k])) return 0x80;
    float32_t x = F(v[0]), y = F(v[1]), z = F(v[2]), w = F(v[3]), nw = F(v[3] ^ 0x80000000u), zero = F(0);
    uint_fast8_t keep = softfloat_exceptionFlags;
    uint8_t c = (uint8_t)((f32_lt_quiet(x, nw) ? 0x01 : 0) | (f32_lt_quiet(w, x) ? 0x02 : 0)
                        | (f32_lt_quiet(y, nw) ? 0x04 : 0) | (f32_lt_quiet(w, y) ? 0x08 : 0)
                        | (f32_lt_quiet(z, zero) ? 0x10 : 0) | (f32_lt_quiet(w, z) ? 0x20 : 0)
                        | (f32_lt_quiet(zero, w) ? 0 : 0x40));
    softfloat_exceptionFlags = keep;
    return c;
}

static uint32_t op2(mcp_state *s, int op, uint32_t a, uint32_t b, uint8_t *fl)
{
    mcp_res r = mcp_core(op, a, b, s->mctrl & 3);
    *fl |= r.flags;
    return r.r;
}

/* a . b over n components, a[k], b[k] at the given strides: the first a
 * product, the rest fused, left to right (MCP2.md "Arithmetic") */
static uint32_t dot(mcp_state *s, const uint32_t *a, int sa, const uint32_t *b, int sb, int n, uint8_t *fl)
{
    uint32_t d = op2(s, MCP_FMUL, a[0], b[0], fl);
    for (int k = 1; k < n; k++)
        d = mcp_fma(a[k * sa], b[k * sb], d, s->mctrl & 3, fl);
    return d;
}

/* ---- the cell unit (stage 7; MCP4.md, "Stage 3") ---- */

/* which old cell each new cell's five bits come from: the 24 orders of
 * (0, 1, 2, 3), the smallest first; a number above 23 is 0 (each its own) */
static const uint8_t cperm[24][4] = {
    {0,1,2,3}, {0,1,3,2}, {0,2,1,3}, {0,2,3,1}, {0,3,1,2}, {0,3,2,1},
    {1,0,2,3}, {1,0,3,2}, {1,2,0,3}, {1,2,3,0}, {1,3,0,2}, {1,3,2,0},
    {2,0,1,3}, {2,0,3,1}, {2,1,0,3}, {2,1,3,0}, {2,3,0,1}, {2,3,1,0},
    {3,0,1,2}, {3,0,2,1}, {3,1,0,2}, {3,1,2,0}, {3,2,0,1}, {3,2,1,0}
};

static int cnum(int v) { return v ? v : 4096; }

/* the five bits of a cell that has just become material m */
static int cborn(const mcp_state *s, int m, int v, int rnd)
{
    const uint32_t r = s->cattr[m];
    switch (r >> 5 & 3) {
    case 1: return (int)(r & 31);
    case 2: return rnd & (int)(r & 31);
    default: return v;
    }
}

/* one step of the region whose first word is p: the cut 0 or 1, the flag */
static void cell_step(mcp_state *s, uint32_t p, int cut, int flag)
{
    const int lines = 2 * cnum(s->cset[MCPC_PAIRS]), cells = 4 * cnum(s->cset[MCPC_WORDS]);
    const uint32_t stride = 4 * (uint32_t)cnum(s->cset[MCPC_STRIDE]), mask = smask(s);
    for (int li = cut; li + 1 < lines - cut; li += 2)
        for (int ce = cut; ce + 1 < cells - cut; ce += 2) {
            const uint32_t base = 4 * p + (uint32_t)li * stride + (uint32_t)ce;
            const uint32_t at[4] = { base & mask, (base + 1) & mask, (base + stride) & mask, (base + stride + 1) & mask };
            uint8_t old[4], now[4];
            uint32_t x = s->cgen, k = 0;
            x ^= x << 13; x ^= x >> 17; x ^= x << 5;
            s->cgen = x;
            for (int j = 0; j < 4; j++) { old[j] = s->vout[at[j]]; k |= (uint32_t)(old[j] & 7) << (3 * j); }
            for (int j = 0; j < 3; j++) {               /* byte j of the generator belongs to bit 12 + j */
                const uint32_t byte = x >> (8 * j) & 0xFF;
                const int n = s->cset[MCPC_RATE] >> (4 * j) & 7;
                int b;
                switch (s->cset[MCPC_SEL] >> (2 * j) & 3) {
                case MCPC_COIN: b = (int)(byte >> 7); break;
                case MCPC_RARE: b = !(byte & ((1u << n) - 1)); break;
                case MCPC_CUT: b = cut; break;
                default: b = flag; break;
                }
                k |= (uint32_t)b << (12 + j);
            }
            const uint32_t e = s->ctab[k];
            const int pn = (int)(e >> 12 & 31), ev = (int)(e >> 17 & 1), rnd = (int)(x >> 24 & 31);
            const uint8_t *from = cperm[pn < 24 ? pn : 0];
            int changed = 0;
            for (int j = 0; j < 4; j++) {
                int m = (int)(e >> (3 * j) & 7), v = old[from[j]] >> 3;
                if (m != (old[from[j]] & 7)) {
                    v = cborn(s, m, v, rnd);            /* it became something else */
                } else {
                    const uint32_t r = s->cattr[m];
                    const int what = (int)(r >> (ev ? 10 : 8) & 3);
                    if (what == 1 || what == 2) {
                        const int bound = what == 1 ? 0 : 31, next = (int)(r >> (what == 1 ? 12 : 16) & 7);
                        if (v != bound) v += what == 1 ? -1 : 1;
                        else if (next != m) { m = next; v = cborn(s, m, v, rnd); }
                    }
                }
                now[j] = (uint8_t)(m | v << 3);
                changed |= now[j] != old[j];
            }
            for (int j = 0; j < 4; j++) s->vout[at[j]] = now[j];
            if (changed && s->cchanged < 0xFFFF) s->cchanged++;
        }
}

uint32_t mcp_cstep_accesses(const mcp_state *s, int regs1, int regs2)
{
    const int n = regs2 & 255 ? regs2 & 255 : 256, cut = regs1 & 1;
    const uint32_t words = (uint32_t)cnum(s->cset[MCPC_WORDS]), pairs = (uint32_t)cnum(s->cset[MCPC_PAIRS]);
    const uint32_t odd = (uint32_t)(cut ? (n + 1) / 2 : n / 2);       /* steps with the cut a cell on */
    return 4 * words * (pairs * (uint32_t)n - odd);
}

/* a small whole number as FP32: exact */
static uint32_t csmall(int v)
{
    int e = 0;
    if (!v) return 0;
    while (v >> (e + 1)) e++;
    return (uint32_t)(127 + e) << 23 | (((uint32_t)v << (23 - e)) & 0x7FFFFF);
}

/* a wide form: X_OK, or X_BAD for a reserved one (or one the stage lacks) */
static int exec_wide(mcp_state *s, int op, int r1, int r2)
{
    int d = (r1 >> 4) & 15, a = r1 & 15, t = (r2 >> 4) & 15, rm = s->mctrl & 3;
    int u = s->stage >= 6 ? r2 & 15 : 0;            /* (before MCP-4 the low four bits are not looked at) */
    uint32_t *vd = &s->f[4 * (d & 3)], *vs = &s->f[4 * (a & 3)], *vt = &s->f[4 * (t & 3)];
    uint32_t tmp[16];
    uint8_t fl = 0;
    if (s->stage >= 2 && op <= MCPW_FMS) {
        switch (op) {
        case MCPW_FADD3: s->f[d] = op2(s, MCP_FADD, s->f[a], s->f[t], &fl); break;
        case MCPW_FSUB3: s->f[d] = op2(s, MCP_FSUB, s->f[a], s->f[t], &fl); break;
        case MCPW_FMUL3: s->f[d] = op2(s, MCP_FMUL, s->f[a], s->f[t], &fl); break;
        case MCPW_FMA:   s->f[d] = mcp_fma(s->f[a], s->f[t], s->f[d], rm, &fl); break;
        default:         s->f[d] = mcp_fma(s->f[a] ^ 0x80000000u, s->f[t], s->f[d], rm, &fl); break;
        }
    } else if (s->stage >= 3 && op >= MCPW_VMOVE && op <= MCPW_VNORM3) {
        switch (op) {
        case MCPW_VMOVE:
            memcpy(tmp, vs, 16);
            memcpy(vd, tmp, 16);
            break;
        case MCPW_VADD: case MCPW_VSUB: case MCPW_VMUL: {
            int o = op == MCPW_VADD ? MCP_FADD : op == MCPW_VSUB ? MCP_FSUB : MCP_FMUL;
            for (int k = 0; k < 4; k++) tmp[k] = op2(s, o, vs[k], vt[k], &fl);
            memcpy(vd, tmp, 16);
            break;
        }
        case MCPW_VSCALE:
            for (int k = 0; k < 4; k++) tmp[k] = op2(s, MCP_FMUL, vs[k], s->f[t], &fl);
            memcpy(vd, tmp, 16);
            break;
        case MCPW_VDOT3: s->f[d] = dot(s, vs, 1, vt, 1, 3, &fl); break;
        case MCPW_VDOT4: s->f[d] = dot(s, vs, 1, vt, 1, 4, &fl); break;
        case MCPW_VCROSS:
            tmp[0] = mcp_fma(vs[1], vt[2], op2(s, MCP_FMUL, vs[2], vt[1], &fl) ^ 0x80000000u, rm, &fl);
            tmp[1] = mcp_fma(vs[2], vt[0], op2(s, MCP_FMUL, vs[0], vt[2], &fl) ^ 0x80000000u, rm, &fl);
            tmp[2] = mcp_fma(vs[0], vt[1], op2(s, MCP_FMUL, vs[1], vt[0], &fl) ^ 0x80000000u, rm, &fl);
            tmp[3] = 0;
            memcpy(vd, tmp, 16);
            break;
        default: {                                      /* VNORM3 */
            uint32_t n = dot(s, vs, 1, vs, 1, 3, &fl);
            uint32_t r = op2(s, MCP_FSQRT, 0, n, &fl);
            uint32_t q = op2(s, MCP_FDIV, 0x3F800000u, r, &fl);
            for (int k = 0; k < 3; k++) tmp[k] = op2(s, MCP_FMUL, vs[k], q, &fl);
            tmp[3] = vs[3];
            memcpy(vd, tmp, 16);
            break;
        }
        }
    } else if (s->stage >= 4 && op == MCPW_VIN) {
        if (exec_vin(s, d, t)) return X_BAD;
    } else if (s->stage >= 4 && op == MCPW_VOUT) {   /* Fs in format d at byte 2t */
        static const int width[MCPV_NFMT] = {4, 2, 2, 2, 2, 4};
        if (d >= MCPV_NFMT || (width[d] == 4 && (t & 1)) || u > 4) return X_BAD;
        uint32_t v = mcp_vout_conv(s->f[a], d, rm, &fl);
        if (d == MCPV_F32HI) v >>= 16;
        vout_put_u(s, u, 2 * t, v, width[d]);
    } else if (s->stage >= 4 && op == MCPW_VOUTC) {  /* Vs as four bytes at byte 2t */
        if ((t & 1) || u > 4) return X_BAD;
        for (int k = 0; k < 4; k++) vout_put_u(s, u, 2 * t + k, mcp_vout_conv(vs[k], MCPV_U8, rm, &fl), 1);
    } else if (s->stage >= 6 && op == MCPW_EIN) {    /* Fd = [Pk + (s << 4 | t)], k and the format in u */
        s->f[d] = ein(s, (u & 3) + 1, u >> 2, a << 4 | t);
    } else if (s->stage >= 6 && op == MCPW_EOUT) {   /* [Pk + (s << 4 | t)] = Fd: EIN's formats, written */
        static const int vf[4] = {MCPV_F32, MCPV_F32HI, MCPV_S12_4, MCPV_U16};
        int fmt = u >> 2, n = fmt ? 2 : 4;
        uint32_t v = mcp_vout_conv(s->f[d], vf[fmt], rm, &fl);
        uint32_t at = s->p[(u & 3) + 1] * 4 + (uint32_t)(a << 4 | t) * (uint32_t)n;
        if (fmt == 1) v >>= 16;
        for (int k = 0; k < n; k++) s->vout[(at + (uint32_t)k) & smask(s)] = (uint8_t)(v >> (8 * k));
    } else if (s->stage >= 6 && op == MCPW_PCNT) {   /* Cd = and starts from (s << 8 | t << 4 | u) */
        if (d > 3) return X_BAD;
        s->cnt[d] = s->rld[d] = (uint16_t)(a << 8 | t << 4 | u);
    } else if (s->stage >= 6 && op == MCPW_PGET) {   /* Pd = the 16-bit word at byte 2t of the record at VINIDX */
        if (d < 1 || d > 4) return X_BAD;
        int b = (s->vinidx + 2 * t) & 0x3FFF;
        s->p[d] = ((uint32_t)s->vin[b] | (uint32_t)s->vin[(b + 1) & 0x3FFF] << 8) & (smask(s) >> 2);
    } else if (s->stage >= 6 && op == MCPW_PIDX) {   /* Pd = Ps + int(Ft) (s 0: int(Ft) alone): Ft as VOUT's s16 */
        if (d < 1 || d > 4 || a > 4) return X_BAD;
        int32_t n = (int16_t)mcp_vout_conv(s->f[t], MCPV_S16, rm, &fl);
        s->p[d] = ((a ? s->p[a] : 0) + (uint32_t)n) & (smask(s) >> 2);
    } else if (s->stage >= 6 && op == MCPW_VINW) {   /* Fd = word t of the record at VINIDX, as it is */
        if (t > 7) return X_BAD;
        s->f[d] = vin_word(s, s->vinidx + 4 * t);
    } else if (s->stage >= 7 && op == MCPW_CSET) {   /* cell register d = (s << 8 | t << 4 | u) */
        static const uint16_t keep[MCPC_NSET] = {0xFFF, 0xFFF, 0xFFF, 0x3F, 0x777};
        if (d >= MCPC_NSET) return X_BAD;
        s->cset[d] = (uint16_t)((a << 8 | t << 4 | u) & keep[d]);
    } else if (s->stage >= 7 && op == MCPW_CSTEP) {  /* the region at Pd, (t << 4 | u) steps; s: the first cut, the flag */
        if (d < 1 || d > 4 || (a & 12)) return X_BAD;
        const int n = (t << 4 | u) ? (t << 4 | u) : 256;
        s->cchanged = 0;
        for (int i = 0; i < n; i++) cell_step(s, s->p[d], (a ^ i) & 1, a >> 1 & 1);
        s->mcond = s->cchanged ? 4 : 2;             /* as FCMP of the changed blocks against 0 */
    } else if (s->stage >= 7 && (op == MCPW_CIN || op == MCPW_COUT)) {
        /* the cell int(Ft) bytes on from the word Ps points at; u: 0 its material, 1 the whole byte, 2 its five bits.
         * CIN: Fd = that; COUT: that = Fd, held to what fits */
        static const int top[3] = {7, 255, 31};
        if (a < 1 || a > 4 || u > 2) return X_BAD;
        const int32_t n = (int16_t)mcp_vout_conv(s->f[t], MCPV_S16, rm, &fl);
        const uint32_t at = (s->p[a] * 4 + (uint32_t)n) & smask(s);
        const uint8_t c = s->vout[at];
        if (op == MCPW_CIN) {
            s->f[d] = csmall(u == 0 ? c & 7 : u == 1 ? c : c >> 3);
        } else {
            int32_t v = (int16_t)mcp_vout_conv(s->f[d], MCPV_S16, rm, &fl);
            if (v < 0) { v = 0; fl |= MCP_FL_INVALID; }
            if (v > top[u]) { v = top[u]; fl |= MCP_FL_INVALID; }
            s->vout[at] = (uint8_t)(u == 0 ? (c & 0xF8) | v : u == 1 ? v : (c & 7) | v << 3);
        }
    } else if (s->stage >= 3 && op >= MCPW_MLOAD && op <= MCPW_MMUL) {
        switch (op) {
        case MCPW_MLOAD: memcpy(s->m, s->f, sizeof s->m); break;
        case MCPW_MSTORE: memcpy(s->f, s->m, sizeof s->f); break;
        case MCPW_MXV:                                   /* row r . Vs */
            for (int r = 0; r < 4; r++) tmp[r] = dot(s, &s->m[4 * r], 1, vs, 1, 4, &fl);
            memcpy(vd, tmp, 16);
            break;
        case MCPW_MTXV:                                  /* column r . Vs */
            for (int r = 0; r < 4; r++) tmp[r] = dot(s, &s->m[r], 4, vs, 1, 4, &fl);
            memcpy(vd, tmp, 16);
            break;
        default:                                         /* MMUL: M = M x F */
            for (int r = 0; r < 4; r++)
                for (int c = 0; c < 4; c++)
                    tmp[4 * r + c] = dot(s, &s->m[4 * r], 1, &s->f[c], 4, 4, &fl);
            memcpy(s->m, tmp, sizeof s->m);
            break;
        }
    } else {
        return X_BAD;
    }
    s->mflags |= fl;
    return X_OK;
}

static void run_program(mcp_state *s, uint32_t v);

/* one command; in_prog: from a program. X_BAD outside a program sets
 * MSTATUS bit 3 and is otherwise ignored; in a program it aborts it. */
static int exec_cmd(mcp_state *s, const mcp_cmd *c, int in_prog)
{
    int d = (c->regs >> 4) & 15, src = c->regs & 15, core = -1;
    uint32_t b = 0;
    int r = X_OK;
    if (c->form == 0) {
        int op = c->op;
        if (op == MCP_SETCTRL) { s->mctrl = (uint8_t)(c->regs & 0x03); return X_OK; }
        if (op == MCP_SETFLAGS) { s->mflags = (uint8_t)(c->regs & 0x1F); return X_OK; }
        if (op == MCP_FXCHG) {
            uint32_t t = s->f[d];
            s->f[d] = s->f[src];
            s->f[src] = t;
            return X_OK;
        }
        if (s->stage >= 1 && op == MCP_PEXIT)
            return in_prog && (s->mcond & c->regs) ? X_EXIT : X_OK;
        if (s->stage >= 1 && op == MCP_PEND)
            return in_prog ? X_END : X_OK;
        if (s->stage >= 4 && op == MCP_VNEXT) {
            s->vinidx = (uint16_t)((s->vinidx + mcp_vfmt_size(s->vfmt)) & 0x3FFC);
            return X_OK;
        }
        if (s->stage >= 4 && op == MCP_VEND) {
            s->vtxidx = (uint16_t)((s->vtxidx + 1) & 1023);
            return X_OK;
        }
        if (s->stage >= 5 && op == MCP_VCLIP) {           /* Vs's clip codes: MCOND and the entry's byte 30 */
            uint8_t cc = mcp_clip_codes(&s->f[4 * (src & 3)]);
            s->mcond = cc;
            vout_put(s, 30, cc, 1);
            return X_OK;
        }
        if (s->stage >= 4 && op == MCP_VPASS) {           /* the attribute words, to entry word data + k */
            int n = (s->vfmt >> 3) & 3, a = s->vinidx + mcp_vfmt_offset(s->vfmt, 3);
            for (int k = 0; k < n; k++) vout_put(s, 4 * ((c->regs + k) & 7), vin_word(s, a + 4 * k), 4);
            return X_OK;
        }
        if (op >= (s->stage >= 1 ? MCP_NREGOPS2 : MCP_NREGOPS)) r = X_BAD;
        else {
            core = op;
            b = op == MCP_FCONST ? (uint32_t)src : s->f[src];
        }
    } else if (c->form == 1) {
        static const int mem_core[16] = {
            MCP_FMOVE, MCP_FADD, MCP_FSUB, MCP_FSUBR, MCP_FMUL, MCP_FDIV, MCP_FDIVR, MCP_FCMP,
            MCP_FMIN, MCP_FMAX, MCP_FSQRT, MCP_FRECIP, MCP_ILD, MCP_XLD, -1, -1
        };
        int m = c->op & 15;
        if (s->stage >= 1 && m == MCPM_PRUN) {
            if (in_prog) r = X_BAD;                          /* (no nesting) */
            else run_program(s, c->v);
        } else if (s->stage >= 6 && m == MCPM_PSET && !d) {
            /* no pointer named: the list. VINIDX = bits 0-13 and VFMT = bits 16-20, or
             * (bit 31) VINIDX moves on by bits 0-15, signed, and VFMT stays */
            if (c->v & MCP_PSET_REL) {
                if (c->v & 0x7FFF0000) r = X_BAD;
                else s->vinidx = (uint16_t)((s->vinidx + (c->v & 0xFFFF)) & 0x3FFC);
            } else if (c->v & 0xFFE0C000) r = X_BAD;
            else {
                s->vinidx = (uint16_t)(c->v & 0x3FFC);
                s->vfmt = (uint8_t)((c->v >> 16) & 0x1F);
            }
        } else if (s->stage >= 6 && m == MCPM_PSET) {
            /* the pointers in the mask d (bit k: P(k+1)) = n (bits 0-23, signed)
             * + Ps (bits 24-26, 1-4), or + themselves (bit 31), or + nothing */
            int ps = (c->v >> 24) & 7;
            uint32_t n = (c->v & 0x00FFFFFF) | (c->v & 0x00800000 ? 0xFF000000u : 0);
            if (ps > 4 || (c->v & 0x78000000) || (ps && (c->v & MCP_PSET_REL))) r = X_BAD;
            else {
                uint32_t src = ps ? s->p[ps] : 0;
                for (int k = 0; k < 4; k++)
                    if (d >> k & 1)
                        s->p[k + 1] = ((c->v & MCP_PSET_REL ? s->p[k + 1] : src) + n) & (smask(s) >> 2);
            }
        } else if (mem_core[m] < 0) r = X_BAD;
        else {
            core = mem_core[m];
            b = c->v;
        }
    } else if (c->form == 2 && s->stage >= 6 && (c->op == MCPW_PLOOP || c->op == MCPW_PJUMP)) {
        /* in a program. PLOOP: Cd one less; not 0 yet: on at the entry (s << 8 | t << 4 | u);
         * 0: Cd starts over and the program goes on. PJUMP: on at the entry if MCOND and d
         * is not 0, or always if d is 0. */
        int entry = (src << 8) | (int)(c->v & 0xFF);
        if (entry > 511 || (c->op == MCPW_PLOOP && d > 3)) r = X_BAD;
        else if (!in_prog) return X_OK;
        else if (c->op == MCPW_PJUMP) return !d || (s->mcond & d) ? X_JUMP + entry : X_OK;
        else {
            s->cnt[d] = (uint16_t)((s->cnt[d] - 1) & 0xFFF);
            if (s->cnt[d]) return X_JUMP + entry;
            s->cnt[d] = s->rld[d];
            return X_OK;
        }
    } else if (c->form == 2 && s->stage >= 5 && c->op == MCPW_PSKIP) {
        /* in a program: skip the next t commands if MCOND and (d << 4 | s) is not 0 */
        if (in_prog && (s->mcond & c->regs)) return X_SKIP + (int)((c->v >> 4) & 15);
        return X_OK;
    } else if (c->form == 2) {
        r = s->stage >= 1 ? exec_wide(s, c->op, c->regs, (int)(c->v & 0xFF)) : X_BAD;
    } else {
        r = X_BAD;
    }
    if (r == X_BAD) {
        if (in_prog) return X_BAD;
        s->sticky |= 0x08;
        return X_OK;
    }
    if (core >= 0) {
        mcp_res res = mcp_core(core, s->f[d], b, s->mctrl & 3);
        if (res.wr_f) s->f[d] = res.r;
        if (res.wr_mint) s->mint = res.mint;
        if (res.wr_cond) s->mcond = res.cond;
        s->mflags |= res.flags;
    }
    return X_OK;
}

/* PRUN v: the program at v bits 0-8, at most v bits 16-31 passes (0: 65,536) */
static void run_program(mcp_state *s, uint32_t v)
{
    int start = (int)(v & 511), pc = start, code = 0;
    uint32_t total = v >> 16, done = 0, executed = 0, limit = s->mplimit & 0xFFFFFF;
    if (!total) total = 65536;
    s->mperr = 0;
    for (;;) {
        if (pc > 511) { code = MCP_ERR_END; break; }
        if (limit && executed == limit) { code = MCP_ERR_LIMIT; break; }
        executed++;
        int r = exec_cmd(s, &s->prog[pc], 1);
        if (r == X_BAD) { code = MCP_ERR_BADOP; break; }
        if (r == X_EXIT) break;
        if (r == X_END) {
            if (++done == total) break;
            pc = start;
            continue;
        }
        if (r >= X_JUMP) { pc = r - X_JUMP; continue; }
        if (r >= X_SKIP) pc += r - X_SKIP;
        pc++;
    }
    s->mpcnt = (uint16_t)done;
    if (code) {
        s->mperr = (uint8_t)code;
        s->sticky |= 0x20;
    }
}

void mcp_exec(mcp_state *s, int op, int regs, uint32_t v)
{
    mcp_cmd c;
    c.form = op >= 0 && op < 0x80 ? 0 : op >= 0x80 && op <= 0x8F ? 1 : 3;
    c.op = (uint8_t)op;
    c.regs = (uint8_t)regs;
    c.v = v;
    exec_cmd(s, &c, 0);
}

void mcp_exec_wide(mcp_state *s, int op, int regs1, int regs2)
{
    mcp_cmd c;
    c.form = 2;
    c.op = (uint8_t)op;
    c.regs = (uint8_t)regs1;
    c.v = (uint8_t)regs2;
    exec_cmd(s, &c, 0);
}

/* the stream's format: the command's length from its first byte, and the
 * command once collected */
static int cmd_len(const mcp_state *s, uint8_t first)
{
    if (first >= 0x80 && first <= 0x8F) return 6;
    if (first == 0x90 && s->stage >= 1) return 4;
    return 2;
}

static mcp_cmd cmd_of(const uint8_t *b, int n)
{
    mcp_cmd c;
    c.op = b[0];
    c.regs = b[1];
    c.v = 0;
    if (n == 6) {
        c.form = 1;
        c.v = (uint32_t)b[2] | (uint32_t)b[3] << 8 | (uint32_t)b[4] << 16 | (uint32_t)b[5] << 24;
    } else if (n == 4) {
        c.form = 2;
        c.op = b[1];
        c.regs = b[2];
        c.v = b[3];
    } else {
        c.form = b[0] < 0x80 ? 0 : 3;
    }
    return c;
}

void mcp_stream(mcp_state *s, uint8_t byte)
{
    s->sbuf[s->sn++] = byte;
    int n = cmd_len(s, s->sbuf[0]);
    if (s->sn < n) return;
    s->sn = 0;
    mcp_cmd c = cmd_of(s->sbuf, n);
    exec_cmd(s, &c, 0);
}

void mcp_stream_restart(mcp_state *s)
{
    s->sn = 0;
}

void mcp_mpload(mcp_state *s, uint8_t byte)
{
    s->lbuf[s->ln++] = byte;
    int n = cmd_len(s, s->lbuf[0]);
    if (s->ln < n) return;
    s->ln = 0;
    s->prog[s->mpptr & 511] = cmd_of(s->lbuf, n);
    s->mpptr = (uint16_t)((s->mpptr + 1) & 511);
}

void mcp_mpload_restart(mcp_state *s)
{
    s->ln = 0;
}

void mcp_mpread(const mcp_state *s, uint8_t out[8])
{
    const mcp_cmd *c = &s->prog[s->mpptr & 511];
    out[0] = c->form;
    out[1] = c->op;
    out[2] = c->regs;
    for (int k = 0; k < 4; k++) out[3 + k] = (uint8_t)(c->v >> (8 * k));
    out[7] = 0;
}

uint8_t mcp_status(const mcp_state *s)
{
    return (uint8_t)((s->mflags ? 0x80 : 0) | s->sticky);
}

void mcp_vin_write(mcp_state *s, uint8_t byte)
{
    s->vin[s->vinptr & 0x3FFF] = byte;
    s->vinptr = (uint16_t)((s->vinptr + 1) & 0x3FFF);
}

void mcp_vreg_write(mcp_state *s, int off, uint8_t v)
{
    switch (off) {
    case 0x04: s->vinptr = (uint16_t)((s->vinptr & 0x3F00) | v); break;
    case 0x05: s->vinptr = (uint16_t)((s->vinptr & 0x00FF) | (v & 0x3F) << 8); break;
    case 0x06: s->vinidx = (uint16_t)((s->vinidx & 0x3F00) | (v & 0xFC)); break;
    case 0x07: s->vinidx = (uint16_t)((s->vinidx & 0x00FC) | (v & 0x3F) << 8); break;
    case 0x08: s->vfmt = v & 0x1F; break;
    case 0x09: s->vposexp = v & 0x0F; break;
    case 0x0C: s->vtxidx = (uint16_t)((s->vtxidx & 0x300) | v); break;
    case 0x0D: s->vtxidx = (uint16_t)((s->vtxidx & 0x0FF) | (v & 3) << 8); break;
    case 0x0E: s->vbank = (uint8_t)(v & (smask(s) >> 11)); break;
    default:                                        /* stage 6: P1-P4 at $010-$01F, 32 bits each */
        if (s->stage >= 6 && off >= 0x10 && off <= 0x1F) {
            int k = 1 + ((off - 0x10) >> 2), sh = 8 * (off & 3);
            s->p[k] = ((s->p[k] & ~(0xFFu << sh)) | (uint32_t)v << sh) & (smask(s) >> 2);
        } else if (s->stage >= 7 && off >= 0x20 && off <= 0x21) {      /* stage 7, the cell page: CTPTR */
            int sh = 8 * (off & 1);
            s->ctptr = (uint16_t)(((s->ctptr & ~(0xFFu << sh)) | (uint32_t)v << sh) & 0x7FFF);
            s->ctn = 0;
        } else if (s->stage >= 7 && off >= 0x24 && off <= 0x27) {      /* CTDATA: four bytes an entry, one port */
            s->ctbuf[s->ctn++] = v;
            if (s->ctn == 4) {
                s->ctab[s->ctptr] = ((uint32_t)s->ctbuf[0] | (uint32_t)s->ctbuf[1] << 8 | (uint32_t)s->ctbuf[2] << 16) & MCPC_ENTRY;
                s->ctptr = (uint16_t)((s->ctptr + 1) & 0x7FFF);
                s->ctn = 0;
            }
        } else if (s->stage >= 7 && off >= 0x28 && off <= 0x2B) {      /* CSEED */
            int sh = 8 * (off & 3);
            s->cgen = (s->cgen & ~(0xFFu << sh)) | (uint32_t)v << sh;
        } else if (s->stage >= 7 && off >= 0x40 && off <= 0x5F) {      /* the materials' records */
            int m = (off - 0x40) >> 2, sh = 8 * (off & 3);
            s->cattr[m] = ((s->cattr[m] & ~(0xFFu << sh)) | (uint32_t)v << sh) & MCPC_ATTR;
        }
        break;
    }
}

uint8_t mcp_vreg_read(const mcp_state *s, int off)
{
    switch (off) {
    case 0x04: return (uint8_t)s->vinptr;
    case 0x05: return (uint8_t)(s->vinptr >> 8);
    case 0x06: return (uint8_t)s->vinidx;
    case 0x07: return (uint8_t)(s->vinidx >> 8);
    case 0x08: return s->vfmt;
    case 0x09: return s->vposexp;
    case 0x0C: return (uint8_t)s->vtxidx;
    case 0x0D: return (uint8_t)(s->vtxidx >> 8);
    case 0x0E: return s->vbank;
    default:
        if (s->stage >= 6 && off >= 0x10 && off <= 0x1F)
            return (uint8_t)(s->p[1 + ((off - 0x10) >> 2)] >> (8 * (off & 3)));
        if (s->stage >= 7 && off >= 0x20 && off <= 0x5F) {              /* the cell page */
            if (off <= 0x21) return (uint8_t)(s->ctptr >> (8 * (off & 1)));
            if (off >= 0x24 && off <= 0x27) return (uint8_t)(s->ctab[s->ctptr] >> (8 * (off & 3)));
            if (off >= 0x28 && off <= 0x2B) return (uint8_t)(s->cgen >> (8 * (off & 3)));
            if (off >= 0x2C && off <= 0x2D) return (uint8_t)(s->cchanged >> (8 * (off - 0x2C)));
            if (off >= 0x30 && off <= 0x39) return (uint8_t)(s->cset[(off - 0x30) >> 1] >> (8 * (off & 1)));
            if (off >= 0x40) return (uint8_t)(s->cattr[(off - 0x40) >> 2] >> (8 * (off & 3)));
        }
        return 0;
    }
}

void mcp_window_write(mcp_state *s, int off, uint8_t v)
{
    if (s->stage >= 6) s->vout[((uint32_t)s->vbank * 2048 + (uint32_t)(off & 0x7FF)) & smask(s)] = v;
}

uint8_t mcp_window_read(const mcp_state *s, int off)
{
    return s->vout[((uint32_t)s->vbank * 2048 + (uint32_t)(off & 2047)) & smask(s)];
}
