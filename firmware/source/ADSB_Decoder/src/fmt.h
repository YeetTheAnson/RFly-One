// Float-free number formatting. The printf of this toolchain (newlib-nano) has no %f support: it prints nothing.
#pragma once
#include <stdint.h>
#include <stdio.h>

// Returns v with `dec` decimals ("12.34"). Rotating buffers: valid for the next 8 calls (single threaded use only).
inline const char* fx(double v, int dec) {
    static char bufs[8][24];
    static uint8_t idx = 0;
    char* b = bufs[idx++ & 7];
    bool neg = v < 0;
    if (neg) v = -v;
    uint32_t scale = 1;
    for (int i = 0; i < dec; i++) scale *= 10;
    double scaled_d = v * scale + 0.5;
    uint32_t scaled = scaled_d > 4e9 ? 4000000000u : (uint32_t)scaled_d;
    uint32_t ip = scaled / scale, fp = scaled % scale;
    int n = snprintf(b, 24, "%s%lu", (neg && scaled) ? "-" : "", (unsigned long)ip);
    if (dec > 0 && n < 22) {
        b[n++] = '.';
        for (int i = dec - 1; i >= 0 && n < 23; i--) {
            uint32_t p = 1;
            for (int k = 0; k < i; k++) p *= 10;
            b[n++] = '0' + (fp / p) % 10;
        }
        b[n] = 0;
    }
    return b;
}
