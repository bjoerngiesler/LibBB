#include "BBFloatFormat.h"

#include <stdint.h>
#include <string.h>
#include <math.h>

// Float-only number formatting and parsing: see BBFloatFormat.h.

namespace {

// Exact decimal digits of a float: x = M * 2^E with M < 2^24. Integer part and binary fraction are kept in 64 bits;
// values outside that range are first scaled by powers of ten in float (offset10 counts the scaling).
struct Digits {
    char d[80];     // digits, most significant first, no leading zeros
    int n = 0;      // number of digits in d
    int decpt = 0;  // value = 0.d * 10^decpt
    bool restNonzero = false; // digits after the last one generated would not all be zero
};

void exactDigits(float x, int maxDigits, Digits& out) {
    int offset10 = 0;
    // Bring x into the range where the digits can be generated exactly in 64 bits (see the header).
    while(x >= 1e18f) { x /= 1e10f; offset10 += 10; }
    while(x < 1e-15f) { x *= 1e10f; offset10 -= 10; }

    int e2;
    float m = frexpf(x, &e2);                       // x = m * 2^e2, 0.5 <= m < 1
    uint32_t M = (uint32_t)ldexpf(m, 24);           // exact: 24 bits
    int E = e2 - 24;                                // x = M * 2^E

    uint64_t ip;                                    // integer part
    uint64_t frac = 0;                              // fraction: frac / 2^s
    int s = 0;
    if(E >= 0) {
        ip = (uint64_t)M << E;                      // E <= 36 after the scaling above
    } else {
        s = -E;                                     // s <= 74 after the scaling above
        ip = (s >= 32) ? 0 : (M >> s);
        frac = (s >= 32) ? M : (M & ((1u << s) - 1));
    }

    // Integer part, then the fraction, digit by digit
    char tmp[24];
    int ni = 0;
    while(ip > 0) { tmp[ni++] = char('0' + ip % 10); ip /= 10; }
    out.n = 0;
    out.decpt = ni + offset10;
    for(int i = ni - 1; i >= 0 && out.n < maxDigits; i--) out.d[out.n++] = tmp[i];
    out.restNonzero = false;
    if(out.n == maxDigits) {
        // more integer digits than wanted: are the rest zero?
        for(int i = ni - 1 - out.n; i >= 0; i--) if(tmp[i] != '0') out.restNonzero = true;
        if(frac != 0) out.restNonzero = true;
        return;
    }
    // Fraction digits: next digit = floor(frac * 10 / 2^s). While s is too large for frac * 10 to stay in 64 bits,
    // multiply by 5 and halve the denominator instead (the same as * 10), which keeps the fraction exact.
    bool leading = (out.n == 0);
    while(frac != 0 && out.n < maxDigits) {
        if(s > 60) { frac *= 5; s--; }
        else frac *= 10;
        int digit = (s >= 64) ? 0 : int(frac >> s);
        if(s < 64) frac &= (1ull << s) - 1;
        if(leading && digit == 0) { out.decpt--; continue; }
        leading = false;
        out.d[out.n++] = char('0' + digit);
    }
    out.restNonzero = (frac != 0);
}

// Rounds the digits in d to keep digits (half to even on an exact tie, as dtoa does). Returns the new count; may
// carry into a new leading digit (then decpt grows).
int roundDigits(Digits& g, int keep) {
    if(keep >= g.n) return g.n;
    if(keep < 0) return -1;
    char next = g.d[keep];
    bool restNonzero = g.restNonzero;
    for(int i = keep + 1; i < g.n; i++) if(g.d[i] != '0') restNonzero = true;
    bool up;
    if(next > '5') up = true;
    else if(next < '5') up = false;
    else if(restNonzero) up = true;
    else up = (keep > 0) && ((g.d[keep - 1] - '0') & 1); // exact tie: to even (0 digits kept: rounds to 0)
    g.n = keep;
    if(up) {
        int i = keep - 1;
        while(i >= 0 && g.d[i] == '9') { g.d[i] = '0'; i--; }
        if(i >= 0) {
            g.d[i]++;
        } else {                                    // 999 -> 1000
            memmove(g.d + 1, g.d, (size_t)g.n);
            g.d[0] = '1';
            g.n++;
            g.decpt++;
        }
    }
    return g.n;
}

// mant * 10^exp10 rounded to the nearest float. The value is kept as a 64-bit mantissa q * 2^e2 with q's top bit
// set; each step by 10 truncates and remembers lost bits as sticky, so the final rounding to 24 bits is right
// except for values within a few 2^-63 of a halfway point.
float scaleExact(uint32_t mant, int exp10) {
    uint64_t q = mant;
    int e2 = 0;
    bool sticky = false;
    while(!(q >> 63)) { q <<= 1; e2--; }
    if(exp10 > 60) return INFINITY;
    if(exp10 < -70) return 0;
    for(; exp10 > 0; exp10--) {                     // q * 10: 96 bits, then back to 64
        uint64_t lo = (q & 0xffffffffull) * 10, hi = (q >> 32) * 10;
        uint64_t t = hi + (lo >> 32);               // value = t * 2^32 + (lo & 0xffffffff)
        uint32_t low = uint32_t(lo);
        int k = 0;
        while((t >> (32 + k)) != 0) k++;            // t has 32 + k bits
        if(low & ((1u << k) - 1)) sticky = true;
        q = (t << (32 - k)) | (uint64_t(low) >> k);
        e2 += k;
    }
    for(; exp10 < 0; exp10++) {                     // q / 10, renormalized with the remainder's bits
        uint64_t quo = q / 10, r = q % 10;
        int sh = 0;
        while(!((quo << sh) >> 63)) sh++;
        uint64_t rs = r << sh;                      // r < 10, sh <= 4: fits
        q = (quo << sh) | (rs / 10);
        if(rs % 10) sticky = true;
        e2 -= sh;
    }
    uint32_t m24 = uint32_t(q >> 40);
    uint64_t rest = q & ((1ull << 40) - 1), half = 1ull << 39;
    if(rest > half || (rest == half && (sticky || (m24 & 1)))) m24++;
    if(m24 == (1u << 24)) { m24 >>= 1; e2++; }
    return ldexpf((float)m24, e2 + 40);
}

int lowerEq(const char* s, const char* word) { // length of word if s starts with it (any case), else 0
    int i = 0;
    for(; word[i]; i++) {
        char c = s[i];
        if(c >= 'A' && c <= 'Z') c = char(c - 'A' + 'a');
        if(c != word[i]) return 0;
    }
    return i;
}

} // namespace

namespace bb {

int floatToDigits(float x, int mode, int ndigits, int* decpt, int* sign, char* buf, size_t bufSize) {
    *sign = signbit(x) ? 1 : 0;
    if(isnan(x) || isinf(x)) {
        const char* s = isnan(x) ? "NaN" : "Infinity";
        strncpy(buf, s, bufSize - 1);
        buf[bufSize - 1] = 0;
        *decpt = 9999;
        return (int)strlen(buf);
    }
    x = fabsf(x);
    if(x == 0) {
        strncpy(buf, "0", bufSize);
        *decpt = 1;
        return 1;
    }

    size_t cap = bufSize - 1 < sizeof(Digits::d) ? bufSize - 1 : sizeof(Digits::d);
    Digits g;
    int n;
    if(mode <= 1) {
        // Shortest that reads back as x: a float needs at most 9 significant digits.
        exactDigits(x, (int)cap, g);
        Digits best;
        for(int p = 1; p <= 9; p++) {
            Digits t = g;
            roundDigits(t, p);
            // read back "0.DIGITS e DECPT"
            char num[40];
            int k = 0;
            num[k++] = '.';
            for(int i = 0; i < t.n; i++) num[k++] = t.d[i];
            num[k++] = 'e';
            int e = t.decpt;
            if(e < 0) { num[k++] = '-'; e = -e; }
            char eb[8];
            int ne = 0;
            do { eb[ne++] = char('0' + e % 10); e /= 10; } while(e);
            while(ne) num[k++] = eb[--ne];
            num[k] = 0;
            best = t;
            if(parseFloat(num) == x) break;
        }
        g = best;
        n = g.n;
    } else {
        int wanted;
        if(mode == 2) {
            wanted = ndigits < 1 ? 1 : ndigits;
            exactDigits(x, (int)cap, g);
        } else { // mode 3: ndigits after the point
            exactDigits(x, (int)cap, g);
            wanted = g.decpt + ndigits;
            if(wanted < 0) {                        // rounds to zero
                buf[0] = 0;
                *decpt = -ndigits;
                return 0;
            }
            if(wanted == 0) {                       // only the rounding digit: 0 or 1 at the last place
                Digits t = g;
                // round the whole value to 0 digits: up if it is above half a unit of the last place
                bool up = t.d[0] > '5' || (t.d[0] == '5' && (t.restNonzero || t.n > 1));
                if(!up) { buf[0] = 0; *decpt = -ndigits; return 0; }
                buf[0] = '1'; buf[1] = 0;
                *decpt = -ndigits + 1;
                return 1;
            }
        }
        if(wanted > (int)cap) wanted = (int)cap;
        n = roundDigits(g, wanted);
    }
    while(n > 1 && g.d[n - 1] == '0') n--;         // no trailing zeros
    memcpy(buf, g.d, (size_t)n);
    buf[n] = 0;
    *decpt = g.decpt;
    return n;
}

float parseFloat(const char* str, char** end) {
    const char* p = str;
    while(*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r' || *p == '\f' || *p == '\v') p++;
    bool neg = false;
    if(*p == '+' || *p == '-') { neg = (*p == '-'); p++; }

    int k;
    if((k = lowerEq(p, "infinity")) || (k = lowerEq(p, "inf"))) {
        if(end) *end = (char*)(p + k);
        return neg ? -INFINITY : INFINITY;
    }
    if((k = lowerEq(p, "nan"))) {
        if(end) *end = (char*)(p + k);
        return NAN;
    }

    // Up to 9 significant digits in an integer; further digits only move the exponent
    uint32_t mant = 0;
    int sig = 0, exp10 = 0;
    bool any = false, roundUp = false;
    for(; *p >= '0' && *p <= '9'; p++) {
        any = true;
        if(sig < 9) { if(mant || *p != '0') { mant = mant * 10 + uint32_t(*p - '0'); sig += (mant != 0); } }
        else { exp10++; if(sig == 9 && *p >= '5') roundUp = true, sig = 10; }
    }
    if(*p == '.') {
        p++;
        for(; *p >= '0' && *p <= '9'; p++) {
            any = true;
            if(sig < 9) {
                if(mant || *p != '0') { mant = mant * 10 + uint32_t(*p - '0'); sig += (mant != 0); }
                exp10--;
            } else if(sig == 9 && *p >= '5') { roundUp = true; sig = 10; }
        }
    }
    if(!any) {
        if(end) *end = (char*)str;
        return 0;
    }
    if(roundUp) mant++;
    if(*p == 'e' || *p == 'E') {
        const char* q = p + 1;
        bool eneg = false;
        if(*q == '+' || *q == '-') { eneg = (*q == '-'); q++; }
        if(*q >= '0' && *q <= '9') {
            int e = 0;
            for(; *q >= '0' && *q <= '9'; q++) if(e < 10000) e = e * 10 + (*q - '0');
            exp10 += eneg ? -e : e;
            p = q;
        }
    }
    if(end) *end = (char*)p;

    float v = 0;
    if(mant != 0) v = scaleExact(mant, exp10);
    return neg ? -v : v;
}

void useFloatFormatting() {}

float expFloat(float x) {
    if(x != x) return x;                            // NaN
    if(x > 88.7228394f) return HUGE_VALF;
    if(x < -103.972084f) return 0.0f;
    // x = k*ln2 + r, |r| <= ln2/2; ln2 in two parts so that k*ln2_hi is exact
    int k = (int)(x * 1.44269502f + (x < 0 ? -0.5f : 0.5f));
    float r = (x - (float)k * 0.693145752f) - (float)k * 1.42860677e-6f;
    // e^r: Taylor to r^7 (error < 2e-9 relative at |r| = 0.347)
    float p = 1.0f + r*(1.0f + r*(0.5f + r*(1.0f/6 + r*(1.0f/24 + r*(1.0f/120 + r*(1.0f/720 + r*(1.0f/5040)))))));
    return ldexpf(p, k);
}

}; // namespace bb

#if defined(ARDUINO_ARCH_SAMD) && !defined(BB_DOUBLE_FORMATTING)
#include <stdlib.h>
struct _reent;

// newlib's printf calls this for %f, %e, %g (through __cvt). It may write zeros behind the returned digits, up to
// ndigits (+ the decimal point position for %f): hence the size. Not reentrant, like the rest of the console.
extern "C" char* _dtoa_r(struct _reent*, double d, int mode, int ndigits, int* decpt, int* sign, char** rve) {
    static char buf[112];
    if(ndigits > 50) ndigits = 50;
    int n = bb::floatToDigits((float)d, mode, ndigits, decpt, sign, buf, sizeof(buf));
    if(rve) *rve = buf + n;
    return buf;
}

extern "C" float strtof(const char* str, char** end) { return bb::parseFloat(str, end); }
extern "C" double strtod(const char* str, char** end) { return bb::parseFloat(str, end); }
extern "C" double atof(const char* str) { return bb::parseFloat(str, nullptr); }

// newlib's float wrappers (w_sqrtf.c, w_asinf.c) handle domain errors with a double-precision struct exception
// and errno; that alone pulls in ~3 KB of soft-float double code (division, subtraction). The core routines return
// NaN for invalid arguments all the same, and nothing here reads errno.
extern "C" float __ieee754_sqrtf(float);
extern "C" float __ieee754_asinf(float);
extern "C" float sqrtf(float x) { return __ieee754_sqrtf(x); }
extern "C" float asinf(float x) { return __ieee754_asinf(x); }
extern "C" float expf(float x) { return bb::expFloat(x); }   // newlib's computes in double (sf_exp.c)
#endif
