#pragma once
// Speech of C4FM (Yaesu Amateur Radio Digital Standards 1.02) with mbelib: V/D mode type 1
// AMBE+2 3600 bit/s with its error correction (4.2.1 (7)), type 2 the 49 vocoder bits
// (4.5 (3)), voice FR mode 7200 bit/s with 4400 bit/s of speech (4.4 (7)), the same frame as
// the IMBE of P25.
#include <cstdint>
#include <cstring>
#include "ysf_link.h"
extern "C" {
#include <mbelib.h>
}

namespace ysf {
    class Vocoder {
    public:
        Vocoder() { reset(); }
        void reset() { mbe_initMbeParms(&cur, &prev, &prevEnh); }
        // a frame of 20 ms to 160 samples (8 kHz); returns the bit errors in the code words of the frame
        int decode(VoiceKind k, const uint8_t* bits, int16_t* pcm) {
            int e1 = 0, e2 = 0;
            char err[64] = {};
            short out[160] = {};
            if (k == V_AMBE72) {
                static const uint8_t W[36] = { 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2, 0, 2 };
                static const uint8_t X[36] = { 23, 10, 22, 9, 21, 8, 20, 7, 19, 6, 18, 5, 17, 4, 16, 3, 15, 2, 14, 1, 13, 0, 12, 10, 11, 9, 10, 8, 9, 7, 8, 6, 7, 5, 6, 4 };
                static const uint8_t Y[36] = { 0, 2, 0, 2, 0, 2, 0, 2, 0, 3, 0, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3, 1, 3 };
                static const uint8_t Z[36] = { 5, 3, 4, 2, 3, 1, 2, 0, 1, 13, 0, 12, 22, 11, 21, 10, 20, 9, 19, 8, 18, 7, 17, 6, 16, 5, 15, 4, 14, 3, 13, 2, 12, 1, 11, 0 };
                char fr[4][24] = {}, d[49] = {};
                for (int i = 0; i < 36; i++) { fr[W[i]][X[i]] = (char)bits[2 * i]; fr[Y[i]][Z[i]] = (char)bits[2 * i + 1]; }
                mbe_processAmbe3600x2450Frame(out, &e1, &e2, err, fr, d, &cur, &prev, &prevEnh, 3);
            }
            else if (k == V_AMBE49) {
                char d[49];
                for (int i = 0; i < 49; i++) { d[i] = (char)bits[i]; }
                mbe_processAmbe2450Data(out, &e1, &e2, err, d, &cur, &prev, &prevEnh, 3);
            }
            else {
                // interleaving of P25 (TIA-102.BABA): first bit of dibit i to c[W][X], second to c[Y][Z]
                static const uint8_t W[72] = { 0, 2, 4, 1, 3, 5, 0, 2, 4, 1, 3, 6, 0, 2, 4, 1, 3, 6, 0, 2, 4, 1, 3, 6, 0, 2, 4, 1, 3, 6, 0, 2, 4, 1, 3, 6,
                                               0, 2, 5, 1, 3, 6, 0, 2, 5, 1, 3, 6, 0, 2, 5, 1, 3, 7, 0, 2, 5, 1, 3, 7, 0, 2, 5, 1, 4, 7, 0, 3, 5, 2, 4, 7 };
                static const uint8_t X[72] = { 22, 20, 10, 20, 18, 0, 20, 18, 8, 18, 16, 13, 18, 16, 6, 16, 14, 11, 16, 14, 4, 14, 12, 9, 14, 12, 2, 12, 10, 7, 12, 10, 0, 10, 8, 5,
                                               10, 8, 13, 8, 6, 3, 8, 6, 11, 6, 4, 1, 6, 4, 9, 4, 2, 6, 4, 2, 7, 2, 0, 4, 2, 0, 5, 0, 13, 2, 0, 21, 3, 21, 11, 0 };
                static const uint8_t Y[72] = { 1, 3, 5, 0, 2, 4, 1, 3, 6, 0, 2, 4, 1, 3, 6, 0, 2, 4, 1, 3, 6, 0, 2, 4, 1, 3, 6, 0, 2, 4, 1, 3, 6, 0, 2, 5,
                                               1, 3, 6, 0, 2, 5, 1, 3, 6, 0, 2, 5, 1, 3, 6, 0, 2, 5, 1, 3, 7, 0, 2, 5, 1, 4, 7, 0, 3, 5, 2, 4, 7, 1, 3, 5 };
                static const uint8_t Z[72] = { 21, 19, 1, 21, 19, 9, 19, 17, 14, 19, 17, 7, 17, 15, 12, 17, 15, 5, 15, 13, 10, 15, 13, 3, 13, 11, 8, 13, 11, 1, 11, 9, 6, 11, 9, 14,
                                               9, 7, 4, 9, 7, 12, 7, 5, 2, 7, 5, 10, 5, 3, 0, 5, 3, 8, 3, 1, 5, 3, 1, 6, 1, 14, 3, 1, 22, 4, 22, 12, 1, 22, 20, 2 };
                char fr[8][23] = {}, d[88] = {};
                for (int i = 0; i < 72; i++) { fr[W[i]][X[i]] = (char)bits[2 * i]; fr[Y[i]][Z[i]] = (char)bits[2 * i + 1]; }
                mbe_processImbe7200x4400Frame(out, &e1, &e2, err, fr, d, &cur, &prev, &prevEnh, 3);
            }
            for (int i = 0; i < 160; i++) { pcm[i] = out[i]; }
            return e2;
        }

    private:
        mbe_parms cur, prev, prevEnh;
    };
}
