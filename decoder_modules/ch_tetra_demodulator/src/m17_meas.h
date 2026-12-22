#pragma once
// M17 transmitter measurements (M17 Protocol Specification 2.2.0, 1.3 and 1.5) on
// decoded frames: the ideal symbols are rebuilt from the decoded contents (sync
// burst + re-encoded payload), so every symbol of a frame is known. Measured at the
// symbol centres after the receive RRC filter, where the deviations of Table 1.1
// are defined (1.3):
//  - mean frequency of each of the 4 symbol levels against the carrier -> outer and
//    inner deviation (nominal 2400 / 800 Hz, tolerance +-5 %, 1.5)
//  - carrier: mean frequency of the frames (tolerance +-1 kHz, 1.5)
//  - symbol rate: frame timing over the transmission (tolerance +-100 ppm, 1.5)
//  - FSK error: rms deviation of the symbol centres from the fitted ideal levels,
//    in % of the outer deviation (no limit in the specification)
// plus the eye diagram (traces of the RRC output +-1 symbol around every symbol
// centre) and the histogram of the symbol centre frequencies.
// Calibration tone (1.3): repeating +3 +3 -3 -3 (or +1 +1 -1 -1) gives a 1.2 kHz tone
// of 3394 Hz (1131 Hz) peak deviation +-5 %, measured with a frequency demodulator
// (ToneMeter, from the ToneBlock results of m17_rx.h).
// Transmit filter (1.3): at most 0.5 dB off the ideal RRC (alpha 0.5) from 0 to 2.4 kHz,
// at least 40 dB down from 4.8 kHz (evaluated up to 10 kHz); a stopband within 10 dB of
// the noise of the estimate is limited by the receiver.
// The measurement itself is common to the 4FSK standards: fsk4_meas.h.
// Frequencies and the symbol rate are measured against the clock of the SDR.
// No SDR++ dependencies, unit-testable.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>
#include "m17_phy.h"
#include "m17_rx.h"
#include "fsk4_meas.h"

namespace m17 {
    constexpr double DEV_OUTER_HZ = 2400.0, DEV_INNER_HZ = 800.0;   // Table 1.1
    constexpr double DEV_TOL = 0.05;                               // 1.5
    constexpr double CARRIER_TOL_HZ = 1000.0;                      // 1.5
    constexpr double RATE_TOL_PPM = 100.0;                         // 1.5
    constexpr double TONE_OUTER_HZ = 2400.0 * 1.41421356237, TONE_INNER_HZ = 800.0 * 1.41421356237;   // 1.3
    constexpr int RATE_MIN_FRAMES = 25;                            // 1 s of frames for a symbol rate
    constexpr double FILT_PASS_DB = 0.5, FILT_PASS_HZ = 2400.0;      // 1.3
    constexpr double FILT_STOP_DB = -40.0, FILT_STOP_HZ = 4800.0;    // 1.3

    using fsk4::EyeData;
    using fsk4::FilterResp;
    using fsk4::MeasResult;
    using fsk4::ToneResult;
    using fsk4::TracePoint;

    // ideal RRC (alpha 0.5, 4800 symbols/s), magnitude normalised to 0 Hz
    inline double rrcIdeal(double f) { return fsk4::rrcIdeal(f, 0.5); }

    // all 192 symbols of a frame (sync burst + payload)
    class Meter : public fsk4::Meter<FRAME_SYMS> {
    public:
        static_assert(WAVE_LEN == m17::WAVE_LEN && RAW_LEN == m17::RAW_LEN && RAW_PAD == m17::RAW_PAD, "RxFrame does not fit the meter");
        Meter() : fsk4::Meter<FRAME_SYMS>(config()) {}
        void addFrame(const RxFrame& f, const int* ideal) { fsk4::Meter<FRAME_SYMS>::addFrame(f.wave, f.raw, f.sample, ideal); }

    private:
        static fsk4::MeterCfg config() {
            fsk4::MeterCfg c;
            c.alpha = 0.5;
            c.passHz = FILT_PASS_HZ;
            c.stopHz = FILT_STOP_HZ;
            c.stopDb = FILT_STOP_DB;
            c.first = 0;
            c.last = FRAME_SYMS;
            c.periodSamples = FRAME_SYMS * RX_SPS;
            c.rateMinFrames = RATE_MIN_FRAMES;
            return c;
        }
    };

    // calibration tone (1.3)
    class ToneMeter : public fsk4::ToneMeter {
    public:
        ToneMeter() : fsk4::ToneMeter(TONE_OUTER_HZ, TONE_INNER_HZ, Receiver::TONE_BLOCK) {}
    };
}
