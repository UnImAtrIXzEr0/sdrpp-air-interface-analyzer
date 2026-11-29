#pragma once
#include "iq_frontend.h"
#include "vfo_manager.h"
#include "source.h"
#include "sink.h"
#include "trx.h"
#include <module.h>
#include <atomic>

namespace sigpath {
    SDRPP_EXPORT Event<bool> txState;
    SDRPP_EXPORT Event<float> averageTxSignalLevel;  // in range 0..1 where 1 matches max signal level on wire to SDR
    SDRPP_EXPORT IQFrontEnd iqFrontEnd;
    SDRPP_EXPORT VFOManager vfoManager;
    SDRPP_EXPORT SourceManager sourceManager;
    SDRPP_EXPORT SinkManager sinkManager;
    SDRPP_EXPORT Transmitter *transmitter;
    // Breaks in the I/Q stream: a source adds 1 just before it writes the first samples
    // after a break (file played again from the start, samples lost by the device).
    // Analyses that fit a model over a stretch of samples leave out the stretch around it.
    SDRPP_EXPORT std::atomic<uint64_t> iqStreamBreaks;

};