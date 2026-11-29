#pragma once
// Serial port for the TETRA radio (PEI and its measurement stream): COMx on
// Windows, /dev/tty* on Linux. Raw 8N1, reads with a timeout of 200 ms.
// Not thread-safe: one reader thread per port.

#include <cstring>
#include <string>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#endif

class SerialPort {
public:
    ~SerialPort() { close(); }

    // text of the last failed open()
    const std::string& error() const { return err; }

    // open(): raw 8N1; readSome(): >0 bytes read, 0 nothing within 200 ms, <0 port gone
#ifdef _WIN32
    bool open(const std::string& port, int baud) {
        std::string path = "\\\\.\\" + port;
        h = CreateFileA(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, NULL, OPEN_EXISTING, 0, NULL);
        if (h == INVALID_HANDLE_VALUE) {
            err = "Cannot open " + port + " (in use or not present)";
            return false;
        }
        DCB dcb;
        ZeroMemory(&dcb, sizeof(dcb));
        dcb.DCBlength = sizeof(dcb);
        GetCommState(h, &dcb);
        dcb.BaudRate = baud;
        dcb.ByteSize = 8;
        dcb.Parity = NOPARITY;
        dcb.StopBits = ONESTOPBIT;
        dcb.fBinary = TRUE;
        dcb.fDtrControl = DTR_CONTROL_ENABLE;
        dcb.fRtsControl = RTS_CONTROL_ENABLE;
        dcb.fOutxCtsFlow = FALSE;
        dcb.fOutxDsrFlow = FALSE;
        SetCommState(h, &dcb);
        COMMTIMEOUTS to;
        ZeroMemory(&to, sizeof(to));
        to.ReadIntervalTimeout = 50;
        to.ReadTotalTimeoutConstant = 200;
        to.WriteTotalTimeoutConstant = 1000;
        SetCommTimeouts(h, &to);
        return true;
    }

    int readSome(char* buf, int n) {
        DWORD got = 0;
        if (!ReadFile(h, buf, n, &got, NULL)) { return -1; }
        return (int)got;
    }

    bool writeAll(const std::string& s) {
        DWORD put = 0;
        return WriteFile(h, s.data(), (DWORD)s.size(), &put, NULL) && put == (DWORD)s.size();
    }

    void close() {
        if (h != INVALID_HANDLE_VALUE) {
            CloseHandle(h);
            h = INVALID_HANDLE_VALUE;
        }
    }
#else
    static speed_t baudConst(int b) {
        switch (b) {
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        default: return B9600;
        }
    }

    bool open(const std::string& port, int baud) {
        fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd < 0) {
            int e = errno;
            if (e == EACCES) {
                err = "No permission for " + port + ". Add your user to the 'dialout' group (sudo usermod -aG dialout $USER) and log in again.";
            }
            else {
                err = "Cannot open " + port + ": " + strerror(e);
            }
            return false;
        }
        struct termios tio;
        if (tcgetattr(fd, &tio) == 0) {
            cfmakeraw(&tio);
            cfsetispeed(&tio, baudConst(baud));
            cfsetospeed(&tio, baudConst(baud));
            tio.c_cflag |= (CLOCAL | CREAD);
            tcsetattr(fd, TCSANOW, &tio); // without effect on USB ports, harmless
        }
        return true;
    }

    int readSome(char* buf, int n) {
        struct pollfd p = { fd, POLLIN, 0 };
        int r = poll(&p, 1, 200);
        if (r <= 0) { return r; }
        if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) { return -1; }
        ssize_t got = read(fd, buf, n);
        if (got < 0 && (errno == EAGAIN || errno == EINTR)) { return 0; }
        return (int)got;
    }

    bool writeAll(const std::string& s) {
        size_t off = 0;
        for (int tries = 0; off < s.size() && tries < 50; tries++) {
            ssize_t w = write(fd, s.data() + off, s.size() - off);
            if (w > 0) { off += (size_t)w; continue; }
            if (w < 0 && errno != EAGAIN && errno != EINTR) { return false; }
            struct pollfd p = { fd, POLLOUT, 0 };
            poll(&p, 1, 20);
        }
        return off == s.size();
    }

    void close() {
        if (fd >= 0) {
            ::close(fd);
            fd = -1;
        }
    }
#endif

private:
    std::string err;
#ifdef _WIN32
    HANDLE h = INVALID_HANDLE_VALUE;
#else
    int fd = -1;
#endif
};
