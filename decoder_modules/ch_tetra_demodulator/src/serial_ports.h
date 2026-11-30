#pragma once
// Serial ports with what is known about the device behind each one, so that the
// port lists offer only what fits: the GPS receiver gets the ports that are not
// a TETRA radio, the PEI and the measurement stream only the ports of a known
// radio. Every device is listed once (on Linux the stable /dev/serial/by-id
// link is used as its path when there is one, with the short name beside it).
//
//  - Linux: /sys/class/tty/ttyUSB* and ttyACM*, the USB ids and the interface
//    number from the parent directories in sysfs.
//  - Windows: every present device with a COM name ("PortName", class Ports;
//    "AttachedTo", class Modem),
//    the ids from its hardware id "USB\VID_xxxx&PID_xxxx&MI_xx"; COM ports
//    without such a device (virtual ports) are added without ids.
//
// Known radios: USB vendor/product ids of radios whose PEI was seen on USB
// (0cad:9019 "TETRA PEI interface", two interfaces: the PEI and, with the test
// page set to it, the measurement stream).

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <setupapi.h>
#pragma comment(lib, "setupapi.lib")
#pragma comment(lib, "advapi32.lib")
#else
#include <dirent.h>
#include <climits>
#include <unistd.h>
#endif

namespace sports {

    struct Port {
        std::string path;   // what is saved and opened
        std::string dev;    // short name: ttyUSB0, COM5
        std::string desc;   // product name as the device states it (may be empty)
        int vid = -1, pid = -1, iface = -1;
        bool radio = false; // a known TETRA radio
    };

    inline bool knownRadio(int vid, int pid) {
        static const int ids[][2] = { { 0x0cad, 0x9019 } };
        for (auto& i : ids) { if (i[0] == vid && i[1] == pid) { return true; } }
        return false;
    }

    // text in the list: "TETRA radio USB #1 (ttyUSB0)", "u-blox GNSS receiver (ttyACM0)", "COM3"
    // radioTxt: the translated "TETRA radio"
    inline std::string label(const Port& p, const std::string& radioTxt) {
        if (p.radio) {
            std::string s = radioTxt;
            if (p.iface >= 0) { s += " USB #" + std::to_string(p.iface + 1); }
            return s + " (" + p.dev + ")";
        }
        if (!p.desc.empty() && p.desc != p.dev) { return p.desc + " (" + p.dev + ")"; }
        return p.dev;
    }

#ifdef _WIN32
    inline std::string upper(std::string s) { for (auto& c : s) { c = (char)toupper((unsigned char)c); } return s; }
    // two paths name the same port ("COM5", "\\.\COM5", "com5")
    inline std::string canon(const std::string& s) {
        std::string u = upper(s);
        if (u.rfind("\\\\.\\", 0) == 0) { u = u.substr(4); }
        return u;
    }
    inline int hexAfter(const std::string& s, const char* key) {
        size_t i = s.find(key);
        if (i == std::string::npos) { return -1; }
        return (int)strtol(s.c_str() + i + strlen(key), nullptr, 16);
    }

    inline std::vector<Port> list(const std::string& = std::string()) {
        std::vector<Port> out;
        HDEVINFO h = SetupDiGetClassDevsA(nullptr, nullptr, nullptr, DIGCF_ALLCLASSES | DIGCF_PRESENT);
        if (h != INVALID_HANDLE_VALUE) {
            SP_DEVINFO_DATA d;
            d.cbSize = sizeof(d);
            for (DWORD i = 0; SetupDiEnumDeviceInfo(h, i, &d); i++) {
                // the COM name: "PortName" in the device key (class Ports), for
                // modems "AttachedTo" in the driver key
                char name[64] = {};
                auto readKey = [&](DWORD which, const char* value) {
                    HKEY k = SetupDiOpenDevRegKey(h, &d, DICS_FLAG_GLOBAL, 0, which, KEY_READ);
                    if (k == INVALID_HANDLE_VALUE) { return false; }
                    DWORD sz = sizeof(name) - 1, type = 0;
                    memset(name, 0, sizeof(name));
                    LONG r = RegQueryValueExA(k, value, nullptr, &type, (BYTE*)name, &sz);
                    RegCloseKey(k);
                    return r == ERROR_SUCCESS && type == REG_SZ && strncmp(name, "COM", 3) == 0;
                };
                if (!readKey(DIREG_DEV, "PortName") && !readKey(DIREG_DRV, "AttachedTo")) { continue; }
                Port p;
                p.dev = p.path = name;
                char buf[1024] = {};
                if (SetupDiGetDeviceRegistryPropertyA(h, &d, SPDRP_HARDWAREID, nullptr, (BYTE*)buf, sizeof(buf) - 2, nullptr)) {
                    std::string hw = upper(buf);   // first string of the list
                    p.vid = hexAfter(hw, "VID_");
                    p.pid = hexAfter(hw, "PID_");
                    p.iface = hexAfter(hw, "MI_");
                }
                memset(buf, 0, sizeof(buf));
                if (SetupDiGetDeviceRegistryPropertyA(h, &d, SPDRP_FRIENDLYNAME, nullptr, (BYTE*)buf, sizeof(buf) - 2, nullptr)) {
                    p.desc = buf;
                    // the friendly name usually ends in " (COMn)": not twice
                    std::string tail = " (" + p.dev + ")";
                    if (p.desc.size() > tail.size() && p.desc.compare(p.desc.size() - tail.size(), tail.size(), tail) == 0) {
                        p.desc.resize(p.desc.size() - tail.size());
                    }
                }
                p.radio = knownRadio(p.vid, p.pid);
                // the same COM port from two devices (port and modem): keep the one with the USB id
                bool dup = false;
                for (auto& q : out) {
                    if (canon(q.dev) != canon(p.dev)) { continue; }
                    dup = true;
                    if (q.vid < 0 && p.vid >= 0) { q = p; }
                }
                if (!dup) { out.push_back(p); }
            }
            SetupDiDestroyDeviceInfoList(h);
        }
        // COM ports without a device entry (virtual ports, other drivers)
        char target[512];
        for (int i = 1; i <= 64; i++) {
            std::string n = "COM" + std::to_string(i);
            if (!QueryDosDeviceA(n.c_str(), target, sizeof(target))) { continue; }
            bool have = false;
            for (auto& p : out) { if (canon(p.dev) == n) { have = true; } }
            if (!have) { Port p; p.dev = p.path = n; out.push_back(p); }
        }
        std::sort(out.begin(), out.end(), [](const Port& a, const Port& b) {
            if (a.dev.size() != b.dev.size()) { return a.dev.size() < b.dev.size(); }
            return a.dev < b.dev;
        });
        return out;
    }
#else
    inline std::string canon(const std::string& s) {
        char buf[PATH_MAX];
        if (realpath(s.c_str(), buf)) { return buf; }
        return s;
    }
    inline std::string readLine(const std::string& f) {
        FILE* fp = fopen(f.c_str(), "r");
        if (!fp) { return std::string(); }
        char buf[256] = {};
        if (!fgets(buf, sizeof(buf), fp)) { buf[0] = 0; }
        fclose(fp);
        std::string s = buf;
        while (!s.empty() && (s.back() == '\n' || s.back() == '\r' || s.back() == ' ')) { s.pop_back(); }
        return s;
    }

    // root: prefix of /sys and /dev (tests: a directory tree with the same layout)
    inline std::vector<Port> list(const std::string& root = std::string()) {
        std::vector<Port> out;
        DIR* dir = opendir((root + "/sys/class/tty").c_str());
        if (dir) {
            struct dirent* e;
            while ((e = readdir(dir)) != nullptr) {
                std::string n = e->d_name;
                if (n.rfind("ttyUSB", 0) != 0 && n.rfind("ttyACM", 0) != 0) { continue; }
                Port p;
                p.dev = n;
                p.path = root + "/dev/" + n;
                // walk up from the device to the USB interface and the USB device
                std::string d = canon(root + "/sys/class/tty/" + n + "/device");
                for (int up = 0; up < 5 && d.size() > 1; up++) {
                    std::string ifn = readLine(d + "/bInterfaceNumber");
                    if (p.iface < 0 && !ifn.empty()) { p.iface = (int)strtol(ifn.c_str(), nullptr, 16); }
                    std::string v = readLine(d + "/idVendor");
                    if (!v.empty()) {
                        p.vid = (int)strtol(v.c_str(), nullptr, 16);
                        p.pid = (int)strtol(readLine(d + "/idProduct").c_str(), nullptr, 16);
                        p.desc = readLine(d + "/product");
                        break;
                    }
                    d = d.substr(0, d.find_last_of('/'));
                }
                p.radio = knownRadio(p.vid, p.pid);
                out.push_back(p);
            }
            closedir(dir);
        }
        // the stable name from /dev/serial/by-id as the path, where there is one
        DIR* byId = opendir((root + "/dev/serial/by-id").c_str());
        if (byId) {
            struct dirent* e;
            while ((e = readdir(byId)) != nullptr) {
                if (e->d_name[0] == '.') { continue; }
                std::string l = root + "/dev/serial/by-id/" + e->d_name;
                std::string t = canon(l);
                for (auto& p : out) { if (t == canon(p.path)) { p.path = l; } }
            }
            closedir(byId);
        }
        std::sort(out.begin(), out.end(), [](const Port& a, const Port& b) {
            if (a.dev.size() != b.dev.size()) { return a.dev.size() < b.dev.size(); }
            return a.dev < b.dev;
        });
        return out;
    }
#endif

    // two saved paths name the same port (by-id link and /dev/ttyUSB0, COM5 and \\.\COM5)
    inline bool same(const std::string& a, const std::string& b) {
        if (a.empty() || b.empty()) { return false; }
        return a == b || canon(a) == canon(b);
    }

    // the entry of a saved path, nullptr when the port is not present
    inline const Port* find(const std::vector<Port>& v, const std::string& path) {
        for (auto& p : v) { if (same(p.path, path)) { return &p; } }
        return nullptr;
    }
}
