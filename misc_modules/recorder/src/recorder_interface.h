#pragma once

enum {
    RECORDER_IFACE_CMD_GET_MODE,
    RECORDER_IFACE_CMD_SET_MODE,
    RECORDER_IFACE_CMD_START,
    RECORDER_IFACE_CMD_STOP,
    RECORDER_IFACE_CMD_GET_STATUS   // out: RecorderStatus*
};

enum {
    RECORDER_MODE_BASEBAND,
    RECORDER_MODE_AUDIO
};

#include <cstdint>
#include <string>

// state of a recorder (RECORDER_IFACE_CMD_GET_STATUS)
struct RecorderStatus {
    bool recording = false;
    bool folderValid = false;    // the recording folder exists (a recording can start)
    int mode = 0;                // RECORDER_MODE_*
    uint64_t samples = 0;        // samples (frames) written
    double samplerate = 0.0;
    uint64_t bytes = 0;          // size of the data written so far (without header)
    std::string folder;          // recording folder (expanded)
    std::string file;            // file of the current or last recording, empty if none yet
};
