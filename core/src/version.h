#pragma once

#define VERSION_STR "1.2.1-brown"

// Amateur radio TETRA edition, forked from SDR++Brown
#define EDITION_NAME "SDR++ Air Interface Analyzer"
#define EDITION_VERSION "0.26.2-test.10"
#define EDITION_TITLE EDITION_NAME " v" EDITION_VERSION
// Release stage shown in window title, About and splash screen; set to ""
// for a regular release, the addition then disappears everywhere
#define EDITION_STAGE "experimental beta"
#define EDITION_HAS_STAGE (sizeof(EDITION_STAGE) > 1)
// Origin of the code base for the log (the window title stays short)
#define EDITION_ORIGIN "based on SDR++ by Alexandre Rouma (ON5RYZ), via SDR++Brown v" VERSION_STR
