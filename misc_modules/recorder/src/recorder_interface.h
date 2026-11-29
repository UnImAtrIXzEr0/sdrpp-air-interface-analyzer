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
    // lossless packing after the stop (baseband only): x.wav -> x.wav.zst, checked, then x.wav deleted
    bool packAfterStop = false;
    bool packing = false;        // a recording is being packed (or waits for it)
    float packProgress = 0.0f;   // 0..1 of the file being packed
    int packWaiting = 0;         // recordings waiting after the one being packed
    uint64_t packDone = 0;       // counts finished packings (success or failure)
    std::string packFile;        // result of the last packing: the .wav.zst, or the kept .wav after a failure
    std::string packError;       // empty after success
};
