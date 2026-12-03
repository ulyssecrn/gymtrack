// Raw IMU logging to the QSPI flash, no filesystem.
//
// Flash map (16 MB): 0-1 MB Wi-Fi firmware partition (FAT), 14-16 MB Wi-Fi
// memory-mapped firmware. We use 2-14 MB: one 4 KB directory sector, then the
// recordings back to back, each starting on a 4 KB sector.
//
// Record = 16 bytes: uint32 t_ms, int16 acc[3] (1/8192 g), int16 gyro[3] (1/16.384 deg/s).
// 104 Hz -> 1.7 KB/s -> about 2 h of recordings in total.
//
// Writes happen in a separate thread below the IMU loop (a sector erase takes
// ~40 ms, which would otherwise stall the 104 Hz sampling).
#pragma once
#include <Arduino.h>
#include <BlockDevice.h>
#include <mbed.h>

#define LOG_BASE (2u * 1024 * 1024)
#define LOG_END (14u * 1024 * 1024)
#define LOG_SECTOR 4096u
#define LOG_MAX 128
#define LOG_MAGIC 0x314C5447u  // "GTL1"

struct __attribute__((packed)) LogRecord {
    uint32_t t_ms;
    int16_t acc[3];
    int16_t gyr[3];
};

struct __attribute__((packed)) LogEntry {
    uint32_t magic;
    uint32_t start;      // byte offset in flash
    uint32_t n;          // records
    uint32_t duration_ms;
    char label[16];
};

class Logger {
  public:
    LogEntry dir[LOG_MAX];
    int n_logs = 0;
    volatile bool active = false;
    volatile bool full = false;
    char label[16] = "";
    uint32_t start_ms = 0;
    volatile uint32_t n = 0;  // records in the current recording

    bool begin() {
        bd = mbed::BlockDevice::get_default_instance();
        if (!bd || bd->init() != 0) return false;
        bd->read(dir, LOG_BASE, sizeof(dir));
        n_logs = 0;
        while (n_logs < LOG_MAX && dir[n_logs].magic == LOG_MAGIC) n_logs++;
        thread.start(mbed::callback(this, &Logger::writer));
        return true;
    }

    uint32_t next_free() const {
        if (!n_logs) return LOG_BASE + LOG_SECTOR;
        const LogEntry &e = dir[n_logs - 1];
        return e.start + (e.n * sizeof(LogRecord) + LOG_SECTOR - 1) / LOG_SECTOR * LOG_SECTOR;
    }
    uint32_t free_bytes() const { return LOG_END - (active ? reserve_off : next_free()); }

    bool start(const char *lab, uint32_t now) {
        if (active || n_logs >= LOG_MAX || next_free() + LOG_SECTOR > LOG_END) return false;
        strncpy(label, lab, sizeof(label) - 1);
        label[sizeof(label) - 1] = 0;
        rec_start = wr_off = reserve_off = next_free();
        n = 0;
        fill = 0;
        cur = 0;
        start_ms = now;
        full = false;
        active = true;
        return true;
    }

    // main thread, 104 Hz
    void add(uint32_t t, const float a[3], const float w[3]) {
        if (!active || full) return;
        LogRecord &r = buf[cur][fill];
        r.t_ms = t;
        for (int i = 0; i < 3; i++) {
            r.acc[i] = clamp16(a[i] * 8192.0f);
            r.gyr[i] = clamp16(w[i] * 16.384f);
        }
        n++;
        if (++fill == PER_SECTOR) flush_buffer();
    }

    void stop(uint32_t now) {
        if (!active) return;
        active = false;
        if (fill) {
            memset(&buf[cur][fill], 0xFF, (PER_SECTOR - fill) * sizeof(LogRecord));
            flush_buffer();
        }
        while (pending) rtos::ThisThread::sleep_for(5);
        LogEntry &e = dir[n_logs++];
        e.magic = LOG_MAGIC;
        e.start = rec_start;
        e.n = n;
        e.duration_ms = now - start_ms;
        strncpy(e.label, label, sizeof(e.label));
        save_dir();
    }

    void clear() {
        if (active) return;
        memset(dir, 0xFF, sizeof(dir));
        n_logs = 0;
        save_dir();
    }

    // web thread: read part of recording i
    int read(int i, uint32_t off, void *dst, uint32_t len) {
        if (i < 0 || i >= n_logs) return -1;
        return bd->read(dst, dir[i].start + off, len);
    }

    mbed::BlockDevice *bd = nullptr;  // also used for the board number (gymtrack.ino)

  private:
    static const int PER_SECTOR = LOG_SECTOR / sizeof(LogRecord);
    LogRecord buf[2][PER_SECTOR];
    int cur = 0, fill = 0;
    volatile int pending = 0;  // buffers waiting for the writer
    volatile int to_write = 0;
    uint32_t rec_start = 0, wr_off = 0, reserve_off = 0;
    rtos::Thread thread{osPriorityNormal, 4096};  // not below the core's socket reader threads
    rtos::Semaphore sem{0};

    static int16_t clamp16(float v) { return v > 32767 ? 32767 : (v < -32768 ? -32768 : (int16_t)lrintf(v)); }

    void flush_buffer() {
        if (pending || reserve_off + LOG_SECTOR > LOG_END) {
            // writer still busy with the other buffer (or flash full): drop this
            // one; the gap shows up in the timestamps
            if (!pending) full = true;
            n -= fill;
            fill = 0;
            return;
        }
        reserve_off += LOG_SECTOR;
        to_write = cur;
        pending = 1;
        cur ^= 1;
        fill = 0;
        sem.release();
    }

    void writer() {
        while (true) {
            sem.acquire();
            bd->erase(wr_off, LOG_SECTOR);
            bd->program(buf[to_write], wr_off, LOG_SECTOR);
            wr_off += LOG_SECTOR;
            pending = 0;
        }
    }

    void save_dir() {
        bd->erase(LOG_BASE, LOG_SECTOR);
        bd->program(dir, LOG_BASE, sizeof(dir));
    }
};
