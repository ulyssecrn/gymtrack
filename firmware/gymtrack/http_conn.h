// Minimal blocking writer around an accepted mbed TCPSocket (see gymtrack.ino).
#pragma once
#include <Arduino.h>
#include "TCPSocket.h"

struct Conn {
    TCPSocket *s;
    bool ok = true;
    void write(const void *buf, size_t len) {
        const uint8_t *p = (const uint8_t *)buf;
        while (ok && len) {
            nsapi_size_or_error_t n = s->send(p, min(len, (size_t)1460));
            if (n <= 0) {
                ok = false;
                break;
            }
            p += n;
            len -= n;
        }
    }
    void print(const char *str) { write(str, strlen(str)); }
};
