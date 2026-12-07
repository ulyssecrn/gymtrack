// GymTrack firmware for the Arduino Nicla Vision (M7 core).
//
// - Samples the IMU at 104 Hz.
// - Detects exercise sets (arm curl, bench press, squat) with a model trained on
//   RecGym and counts reps (tracker.h).
// - Logs raw IMU data to the QSPI flash for our own dataset (logger.h).
// - Hosts a Wi-Fi network "GymTrack" (password gymtrack123) with a page at
//   http://192.168.3.1 to start/stop detection and recordings, see sets and
//   battery, and download recordings as CSV.
//
// Serial (115200) commands: s = state JSON, i1/i0 = detection on/off,
// l<label> = start recording, L = stop recording, c = clear sets, t = model self-test,
// d<i> = check recording i, D<i> = print recording i as CSV, w = Wi-Fi status,
// m1/m0 = Edge Impulse / own model.

// Classifier: Edge Impulse library (firmware/libraries/exercise_recognition_inferencing.zip)
// or, with this line commented out, our own model from model/train_recgym.py.
#define USE_EI

#include <Arduino_LSM6DSOX.h>
#include <WiFi.h>

#include "Arduino_PowerManagement.h"
#include "http_conn.h"
#include "logger.h"
#include "preproc.h"
#include "tracker.h"
#include "web_page.h"

#define AP_SSID "GymTrack"
#define AP_PASS "gymtrack123"
static char ap_ssid[16] = AP_SSID;  // + board number, see load_board_id()
volatile bool auto_off = true;      // switched off from the page for battery tests
#define IMU_HZ 104.0f

Tracker tracker;
Preproc pre;
Logger logger;
Battery battery;
Charger charger;
rtos::Mutex state_mutex;  // guards tracker and pre between the IMU loop and the web thread

// The IMU loop runs above this (set in setup) and sleeps between samples.
rtos::Thread web_thread(osPriorityNormal, 12 * 1024);

volatile bool infer_on = true;
volatile bool wifi_ok = false;
struct {
    float v = 0;
    int pct = 0, ma = 0, chg = -1;
    int avg_ma = 0, mah = 0, full_mah = 0, tte_s = -1;  // gauge: average current (+ = charging), remaining, time to empty
} bat;
uint32_t imu_samples = 0;
float imu_rate = 0;

static void led(int pin, bool on) { digitalWrite(pin, on ? LOW : HIGH); }  // active low

// ---------- JSON ----------
static char json[8192];
static int jlen;
static void jp(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(json + jlen, sizeof(json) - jlen, fmt, ap);
    va_end(ap);
    if (n > 0) jlen = min((int)sizeof(json) - 1, jlen + n);
}

static void build_state() {
    jlen = 0;
    uint32_t now = millis();
    state_mutex.lock();
    jp("{\"name\":\"%s\",", ap_ssid);
    jp("\"up\":%lu,\"imu_hz\":%.1f,\"bat\":{\"v\":%.3f,\"pct\":%d,\"ma\":%d,\"chg\":%d,", now / 1000,
       imu_rate, bat.v, bat.pct, bat.ma, bat.chg);
    jp("\"avg\":%d,\"mah\":%d,\"full\":%d,\"tte\":%ld},\"ao\":%d,", bat.avg_ma, bat.mah, bat.full_mah,
       (long)bat.tte_s, (int)auto_off);
#ifdef USE_EI
    jp("\"model\":\"%s\",", tracker.use_ei ? "edge-impulse" : "own");
#else
    jp("\"model\":\"own\",");
#endif
    jp("\"inf\":%d,\"wc\":%d,\"p\":[%.3f,%.3f,%.3f,%.3f],", infer_on ? 1 : 0, tracker.win_class,
       tracker.prob[0], tracker.prob[1], tracker.prob[2], tracker.prob[3]);
    jp("\"set\":{\"ex\":%d,\"reps\":%d,\"t\":%.1f},", tracker.cur_ex, tracker.reps(),
       tracker.cur_ex >= 0 ? (now - tracker.set_start_ms) / 1000.0f : 0.0f);
    jp("\"sets\":[");
    int first = max(0, tracker.n_sets - MAX_SETS);
    for (int i = tracker.n_sets - 1; i >= first; i--) {
        const SetRecord &s = tracker.sets[i % MAX_SETS];
        jp("%s[%d,%d,%.1f,%lu]", i == tracker.n_sets - 1 ? "" : ",", s.ex, s.reps,
           (s.end_ms - s.start_ms) / 1000.0f, s.start_ms / 1000);
    }
    jp("],\"ka\":%.5f,\"kg\":%.7f,", pre.ka, pre.kg);
    state_mutex.unlock();
    jp("\"log\":{\"on\":%d,\"label\":\"%s\",\"t\":%.1f,\"n\":%lu,\"full\":%d,\"free\":%lu},\"logs\":[",
       logger.active ? 1 : 0, logger.label, logger.active ? (now - logger.start_ms) / 1000.0f : 0.0f,
       (unsigned long)logger.n, logger.full ? 1 : 0, (unsigned long)logger.free_bytes());
    for (int i = logger.n_logs - 1; i >= 0; i--)
        jp("%s[%d,\"%s\",%.1f,%lu]", i == logger.n_logs - 1 ? "" : ",", i, logger.dir[i].label,
           logger.dir[i].duration_ms / 1000.0f, (unsigned long)logger.dir[i].n);
    jp("]}");
}

// ---------- commands shared by HTTP and serial ----------
static void set_infer(bool on) {
    state_mutex.lock();
    if (!on) tracker.finish();
    infer_on = on;
    state_mutex.unlock();
}

static void clean_label(const char *in, char *out, int n) {
    int j = 0;
    for (int i = 0; in[i] && j < n - 1; i++) {
        char c = in[i];
        if (isalnum(c) || c == '_' || c == '-') out[j++] = c;
    }
    out[j] = 0;
    if (!j) strcpy(out, "unlabeled");
}

// ---------- HTTP ----------
// Plain mbed TCPSocket server. The core's WiFiServer/WiFiClient is not used: its
// per-connection reader thread busy-waits, and clears its receive buffer after
// that thread has started, which loses the start of the request.
static bool query_param(const char *req, const char *key, char *out, int n) {
    const char *q = strchr(req, '?');
    if (!q) return false;
    char k[16];
    snprintf(k, sizeof(k), "%s=", key);
    const char *p = strstr(q, k);
    if (!p) return false;
    p += strlen(k);
    int j = 0;
    while (*p && *p != '&' && *p != ' ' && j < n - 1) out[j++] = *p++;
    out[j] = 0;
    return true;
}

static void send_head(Conn &c, const char *type, long len) {
    char h[160];
    snprintf(h, sizeof(h),
             "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %ld\r\n"
             "Cache-Control: no-store\r\nConnection: keep-alive\r\n\r\n",
             type, len);
    c.print(h);
}

static void send_404(Conn &c) { c.print("HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: keep-alive\r\n\r\n"); }

static void send_log(Conn &c, int i) {
    static uint8_t chunk[2048];
    if (i < 0 || i >= logger.n_logs) return send_404(c);
    uint32_t total = logger.dir[i].n * sizeof(LogRecord);
    send_head(c, "application/octet-stream", total);
    for (uint32_t off = 0; off < total && c.ok; off += sizeof(chunk)) {
        uint32_t len = min((uint32_t)sizeof(chunk), total - off);
        logger.read(i, off, chunk, len);
        c.write(chunk, len);
    }
}

volatile uint32_t http_requests = 0;
static char last_req[48] = "";
volatile bool off_requested = false;  // set by /api/off or 'o', handled in loop()
volatile uint32_t last_http_ms = 0;
static uint32_t boot_cpucr = 0;

static bool starts(const char *s, const char *prefix) { return strncmp(s, prefix, strlen(prefix)) == 0; }

// req: the request line (headers already consumed)
static void handle(Conn &c, char *req) {
    http_requests++;
    // No Serial.print here: USB serial writes block forever while a host holds the
    // port open (DTR) without reading, which froze the web server. 'w' shows last_req.
    strncpy(last_req, req, sizeof(last_req) - 1);
    last_http_ms = millis();

    char v[24];
    if (starts(req, "GET /api/state")) {
        build_state();
        send_head(c, "application/json", jlen);
        c.write(json, jlen);
    } else if (starts(req, "GET /api/log/") && isdigit(req[13])) {
        send_log(c, atoi(req + 13));
    } else if (starts(req, "GET /api/")) {
        if (starts(req, "GET /api/infer") && query_param(req, "on", v, sizeof(v))) {
            set_infer(v[0] == '1');
        } else if (starts(req, "GET /api/sets/clear")) {
            state_mutex.lock();
            tracker.finish();
            tracker.n_sets = 0;
            state_mutex.unlock();
        } else if (starts(req, "GET /api/log/start")) {
            char lab[16];
            if (!query_param(req, "label", v, sizeof(v))) strcpy(v, "unlabeled");
            clean_label(v, lab, sizeof(lab));
            logger.start(lab, millis());
        } else if (starts(req, "GET /api/log/stop")) {
            logger.stop(millis());
        } else if (starts(req, "GET /api/log/clear")) {
            logger.clear();
        } else if (starts(req, "GET /api/model") && query_param(req, "ei", v, sizeof(v))) {
            state_mutex.lock();
#ifdef USE_EI
            tracker.finish();
            tracker.use_ei = v[0] == '1';
#endif
            state_mutex.unlock();
        } else if (starts(req, "GET /api/autooff") && query_param(req, "on", v, sizeof(v))) {
            auto_off = v[0] == '1';
        } else if (starts(req, "GET /api/off")) {
            off_requested = true;
        } else if (starts(req, "GET /api/cal")) {
            state_mutex.lock();
            if (query_param(req, "ka", v, sizeof(v)) && atof(v) > 0) pre.ka = atof(v);
            if (query_param(req, "kg", v, sizeof(v)) && atof(v) > 0) pre.kg = atof(v);
            state_mutex.unlock();
        }
        send_head(c, "application/json", 11);
        c.print("{\"ok\":true}");
    } else if (starts(req, "GET / ") || starts(req, "GET /index")) {
        send_head(c, "text/html; charset=utf-8", sizeof(WEB_PAGE) - 1);
        c.write(WEB_PAGE, sizeof(WEB_PAGE) - 1);
    } else {
        send_404(c);
    }
}

// The core's lwIP is built with only 4 sockets in total (MBED_CONF_LWIP_SOCKET_MAX):
// the access point's DHCP server and our listener take two, leaving two. So keep
// one client connection alive and reuse it, and when a new connection arrives
// (in the last free socket), drop the old one. Browsers retry a GET on a fresh
// connection when a kept-alive one is closed, and the page retries its polling.
#define MAX_CLIENTS 1
static Slot clients[MAX_CLIENTS];

static void drop(Slot &cl) {
    cl.s->close();  // also frees sockets created by accept()
    cl.s = nullptr;
    cl.n = 0;
}

static void web_loop() {
    static TCPSocket listener;
    listener.open(WiFi.getNetwork());
    int on = 1;
    listener.setsockopt(NSAPI_SOCKET, NSAPI_REUSEADDR, &on, sizeof(on));
    listener.bind(80);
    listener.listen(4);
    listener.set_blocking(false);
    while (true) {
        bool busy = false;
        uint32_t now = millis();

        nsapi_error_t err;
        TCPSocket *ns = listener.accept(&err);
        if (ns) {
            int slot = -1, oldest = 0;
            for (int i = 0; i < MAX_CLIENTS; i++) {
                if (!clients[i].s) slot = i;
                else if (clients[i].last < clients[oldest].last) oldest = i;
            }
            if (slot < 0) {
                drop(clients[oldest]);
                slot = oldest;
            }
            ns->set_blocking(false);
            clients[slot].s = ns;
            clients[slot].n = 0;
            clients[slot].last = now;
            busy = true;
        }

        for (Slot &cl : clients) {
            if (!cl.s) continue;
            nsapi_size_or_error_t r = cl.s->recv(cl.buf + cl.n, sizeof(cl.buf) - 1 - cl.n);
            if (r == 0 || (r < 0 && r != NSAPI_ERROR_WOULD_BLOCK)) {  // peer closed or error
                drop(cl);
                continue;
            }
            if (r > 0) {
                cl.n += r;
                cl.buf[cl.n] = 0;
                cl.last = now;
                busy = true;
            } else if (now - cl.last > 10000) {  // idle for 10 s
                drop(cl);
                continue;
            }
            char *end = strstr(cl.buf, "\r\n\r\n");
            if (!end && cl.n >= (int)sizeof(cl.buf) - 1) {  // oversized headers
                drop(cl);
                continue;
            }
            if (!end) continue;
            // one complete request: cut the request line, answer, keep the rest
            int used = end + 4 - cl.buf;
            char line[200];
            int ll = strcspn(cl.buf, "\r\n");
            if (ll > (int)sizeof(line) - 1) ll = sizeof(line) - 1;
            memcpy(line, cl.buf, ll);
            line[ll] = 0;
            memmove(cl.buf, cl.buf + used, cl.n - used + 1);
            cl.n -= used;
            cl.s->set_blocking(true);
            cl.s->set_timeout(3000);
            Conn c{cl.s};
            handle(c, line);
            cl.s->set_blocking(false);
            cl.last = millis();
            if (!c.ok) drop(cl);
        }
        if (!busy) rtos::ThisThread::sleep_for(5);
    }
}

// ---------- self-test: on-device features/probabilities vs Python ----------
static void self_test() {
    float worst_f = 0, worst_p = 0;
    for (int k = 0; k < MODEL_N_TEST; k++) {
        float win[WIN][N_CH], f[MODEL_N_FEAT], p[4];
        memcpy(win, &MODEL_TEST_WIN[k * WIN * N_CH], sizeof(win));
        compute_features(win, f);
        mlp_predict(f, p);
        for (int i = 0; i < MODEL_N_FEAT; i++) worst_f = max(worst_f, fabsf(f[i] - MODEL_TEST_FEAT[k * MODEL_N_FEAT + i]));
        for (int i = 0; i < 4; i++) worst_p = max(worst_p, fabsf(p[i] - MODEL_TEST_PROB[k * 4 + i]));
    }
    uint32_t t0 = micros();
    float win[WIN][N_CH], f[MODEL_N_FEAT], p[4];
    memcpy(win, MODEL_TEST_WIN, sizeof(win));
    compute_features(win, f);
    mlp_predict(f, p);
    Serial.print("self-test: max feature diff ");
    Serial.print(worst_f, 6);
    Serial.print(", max prob diff ");
    Serial.print(worst_p, 6);
    Serial.print(worst_p < 1e-3f ? " PASS" : " FAIL");
    Serial.print(", inference ");
    Serial.print(micros() - t0);
    Serial.println(" us");
#ifdef USE_EI
    // Edge Impulse model on the same RecGym windows (last 2 s of each), expected
    // ArmCurl, BenchPress, Squat, Other
    for (int k = 0; k < MODEL_N_TEST; k++) {
        static float buf[EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE];
        memcpy(buf, &MODEL_TEST_WIN[(k * WIN + WIN - EI_CLASSIFIER_RAW_SAMPLE_COUNT) * N_CH], sizeof(buf));
        signal_t sig;
        numpy::signal_from_buffer(buf, EI_CLASSIFIER_DSP_INPUT_FRAME_SIZE, &sig);
        ei_impulse_result_t res = {0};
        t0 = micros();
        int err = run_classifier(&sig, &res, false);
        uint32_t us = micros() - t0;
        Serial.print("EI test window ");
        Serial.print(MODEL_CLASSES[k]);
        Serial.print(": err ");
        Serial.print(err);
        for (int c = 0; c < 4; c++) {
            Serial.print(' ');
            Serial.print(res.classification[c].label);
            Serial.print('=');
            Serial.print(res.classification[c].value, 2);
        }
        Serial.print("  ");
        Serial.print(us);
        Serial.println(" us");
    }
#endif
}

// ---------- setup / loop ----------
static void read_battery() {
    bat.v = battery.voltage();
    bat.pct = battery.percentage();
    bat.ma = battery.current();
    bat.chg = (int)charger.getState();
    bat.avg_ma = battery.averageCurrent();
    bat.mah = battery.remainingCapacity();
    bat.full_mah = battery.fullCapacity();
    bat.tte_s = battery.timeToEmpty();
}

// ---------- board number: Wi-Fi "GymTrack<n>", so several prototypes can run side by side ----------
// Stored in the QSPI sector just below the recordings (unused by the Wi-Fi firmware
// and the log), so it survives reflashing and "Delete all". Set with serial "n<1..99>",
// "n0" goes back to plain "GymTrack".
#define ID_ADDR (LOG_BASE - LOG_SECTOR)
#define ID_MAGIC 0x31445447u  // "GTD1"

static void load_board_id() {
    uint32_t v[2] = {0, 0};
    if (logger.bd && logger.bd->read(v, ID_ADDR, sizeof(v)) == 0 && v[0] == ID_MAGIC && v[1] >= 1 && v[1] <= 99)
        snprintf(ap_ssid, sizeof(ap_ssid), AP_SSID "%lu", (unsigned long)v[1]);
}

static void save_board_id(int id) {
    static uint8_t page[256];
    memset(page, 0xFF, sizeof(page));
    uint32_t v[2] = {ID_MAGIC, (uint32_t)id};
    memcpy(page, v, sizeof(v));
    logger.bd->erase(ID_ADDR, LOG_SECTOR);
    if (id > 0) logger.bd->program(page, ID_ADDR, sizeof(page));
}

// ---------- power off: STM32 standby, the reset button boots it again ----------
// The battery cannot be unplugged inside the case, so this is the off switch. In
// standby the pins go high-impedance, which also turns off the Wi-Fi chip (WL_REG_ON).
#define AUTO_OFF_MS (15UL * 60 * 1000)  // on battery, no page, no set, no recording

static void power_off() {
    Serial.print("power off (press reset to turn on), option bytes 0x");
    Serial.println(FLASH->OPTSR_CUR, HEX);
    state_mutex.lock();
    tracker.finish();
    state_mutex.unlock();
    if (logger.active) logger.stop(millis());  // writes the recording's directory entry
    IMU.end();
    for (int k = 0; k < 2; k++) {  // two red blinks, also lets the HTTP reply go out
        led(LEDR, true);
        delay(150);
        led(LEDR, false);
        delay(150);
    }
    led(LEDG, false);
    led(LEDB, false);
    delay(200);

    // Same sequence as Arduino_LowPowerPortentaH7::standbyM7, without its Portenta parts
    core_util_critical_section_enter();
    GPIOG->BSRR = GPIO_PIN_4 << 16;  // WL_REG_ON low: Wi-Fi chip off (it beacons on its own otherwise)
    // The M4 never boots, so it never allows standby itself: allow it on its behalf
    SET_BIT(PWR->CPU2CR, PWR_CPU2CR_PDDS_D2 | PWR_CPU2CR_PDDS_D3);
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;  // pending SysTick/PendSV would wake WFI
    SysTick->CTRL = 0;
    for (int i = 0; i < 8; i++) {
        NVIC->ICER[i] = 0xffffffff;
        NVIC->ICPR[i] = 0xffffffff;
    }
    EXTI->IMR1 = 0;
    EXTI->IMR2 = 1 << 13;
    EXTI->IMR3 &= ~0x1f5ffffUL;
    EXTI->PR1 |= 0x3fffff;
    EXTI->PR2 |= (1 << 17) | (1 << 19);
    EXTI->PR3 |= (1 << 18) | (1 << 20) | (1 << 21) | (1 << 22);
    PWR->WKUPCR = 0x3f;
    HAL_PWREx_ConfigD3Domain(PWR_D3_DOMAIN_STOP);
    HAL_PWREx_EnterSTANDBYMode(PWR_D3_DOMAIN);
    HAL_PWREx_EnterSTANDBYMode(PWR_D2_DOMAIN);
    HAL_PWREx_EnterSTANDBYMode(PWR_D1_DOMAIN);
    while (true) __WFI();  // only reached if standby was refused
}

void setup() {
    osThreadSetPriority(osThreadGetId(), osPriorityAboveNormal);
    // which low-power state the last power off reached (read by 'w'), then clear the flags
    boot_cpucr = PWR->CPUCR;
    PWR->CPUCR |= PWR_CPUCR_CSSF;
    Serial.begin(115200);
    pinMode(LEDR, OUTPUT);
    pinMode(LEDG, OUTPUT);
    pinMode(LEDB, OUTPUT);
    led(LEDR, false);
    led(LEDG, false);
    led(LEDB, true);
    for (uint32_t t = millis(); !Serial && millis() - t < 1500;) delay(50);

    self_test();

    charger.begin();
    BatteryCharacteristics bc;
    bc.capacity = 350;  // mAh
    bc.endOfChargeCurrent = charger.getEndOfChargeCurrent();
    bc.chargeVoltage = charger.getChargeVoltage();
    battery = Battery(bc);
    Serial.println(battery.begin(true) ? "battery ok" : "battery not found");
    read_battery();

    if (!IMU.begin()) {
        Serial.println("IMU failed");
        while (1) {
            led(LEDR, true);
            delay(200);
            led(LEDR, false);
            delay(200);
        }
    }
    Serial.println(logger.begin() ? "flash ok" : "flash failed");
    Serial.print("recordings: ");
    Serial.println(logger.n_logs);
    load_board_id();

    if (WiFi.beginAP(ap_ssid, AP_PASS) == WL_AP_LISTENING) {
        delay(1000);
        web_thread.start(web_loop);
        wifi_ok = true;
        Serial.print("Wi-Fi \"");
        Serial.print(ap_ssid);
        Serial.print("\" up, open http://");
        Serial.println(WiFi.localIP());
    } else {
        Serial.println("Wi-Fi AP failed (run WiFiFirmwareUpdater)");
    }
    led(LEDB, false);
}

// print recording i as CSV (same format as the page's download), for tools/pull_logs.py
static void csv_log(int i) {
    if (i < 0 || i >= logger.n_logs) {
        Serial.println("no such recording");
        return;
    }
    Serial.print("BEGIN ");
    Serial.print(i);
    Serial.print(' ');
    Serial.print(logger.dir[i].label);
    Serial.print(' ');
    Serial.println(logger.dir[i].n);
    Serial.println("timestamp,accX,accY,accZ,gyrX,gyrY,gyrZ");
    LogRecord r;
    uint32_t t0 = 0;
    char line[96];
    for (uint32_t k = 0; k < logger.dir[i].n; k++) {
        logger.read(i, k * sizeof(r), &r, sizeof(r));
        if (!k) t0 = r.t_ms;
        snprintf(line, sizeof(line), "%lu,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f", (unsigned long)(r.t_ms - t0),
                 r.acc[0] / 8192.0f, r.acc[1] / 8192.0f, r.acc[2] / 8192.0f, r.gyr[0] / 16.384f,
                 r.gyr[1] / 16.384f, r.gyr[2] / 16.384f);
        Serial.println(line);
    }
    Serial.println("END");
}

// check a recording: first records and the largest gap between samples
static void dump_log(int i) {
    if (i < 0 || i >= logger.n_logs) {
        Serial.println("no such recording");
        return;
    }
    LogRecord r, prev;
    uint32_t max_gap = 0;
    for (uint32_t k = 0; k < logger.dir[i].n; k++) {
        logger.read(i, k * sizeof(r), &r, sizeof(r));
        if (k < 3) {
            Serial.print(r.t_ms);
            for (int j = 0; j < 3; j++) { Serial.print(' '); Serial.print(r.acc[j] / 8192.0f, 3); }
            for (int j = 0; j < 3; j++) { Serial.print(' '); Serial.print(r.gyr[j] / 16.384f, 2); }
            Serial.println();
        }
        if (k) max_gap = max(max_gap, r.t_ms - prev.t_ms);
        prev = r;
    }
    Serial.print(logger.dir[i].n);
    Serial.print(" records, max gap ");
    Serial.print(max_gap);
    Serial.println(" ms");
}

static void serial_commands() {
    static char line[32];
    static int n = 0;
    while (Serial.available()) {
        char ch = Serial.read();
        if (ch != '\n' && ch != '\r') {
            if (n < (int)sizeof(line) - 1) line[n++] = ch;
            continue;
        }
        line[n] = 0;
        if (!n) continue;
        n = 0;
        if (line[0] == 's') {
            build_state();
            Serial.println(json);
        } else if (line[0] == 'i') {
            set_infer(line[1] == '1');
        } else if (line[0] == 'l') {
            char lab[16];
            clean_label(line + 1, lab, sizeof(lab));
            Serial.println(logger.start(lab, millis()) ? "recording" : "cannot record");
        } else if (line[0] == 'L') {
            logger.stop(millis());
            Serial.println("stopped");
        } else if (line[0] == 'c') {
            state_mutex.lock();
            tracker.n_sets = 0;
            state_mutex.unlock();
        } else if (line[0] == 't') {
            self_test();
        } else if (line[0] == 'w') {
            Serial.print("wifi ok ");
            Serial.print(wifi_ok);
            Serial.print(", status ");
            Serial.print(WiFi.status());
            Serial.print(", ip ");
            Serial.print(WiFi.localIP());
            Serial.print(", http requests ");
            Serial.print(http_requests);
            Serial.print(", last: ");
            Serial.println(last_req);
            Serial.print("last power off reached: system standby ");
            Serial.print((boot_cpucr & PWR_CPUCR_SBF) != 0);
            Serial.print(", D1 standby ");
            Serial.print((boot_cpucr & PWR_CPUCR_SBF_D1) != 0);
            Serial.print(", D2 standby ");
            Serial.println((boot_cpucr & PWR_CPUCR_SBF_D2) != 0);
        } else if (line[0] == 'o') {
            off_requested = true;
        } else if (line[0] == 'n' && isdigit(line[1])) {
            int id = atoi(line + 1);
            if (id > 99 || !logger.bd) {
                Serial.println("board number must be 0..99");
            } else {
                save_board_id(id);
                Serial.println("board number saved, restarting");
                delay(200);
                NVIC_SystemReset();
            }
        } else if (line[0] == 'm') {
            state_mutex.lock();
#ifdef USE_EI
            tracker.finish();
            tracker.use_ei = line[1] == '1';
#endif
            state_mutex.unlock();
        } else if (line[0] == 'D') {
            csv_log(atoi(line + 1));
        } else if (line[0] == 'd') {
            dump_log(atoi(line + 1));
        }
    }
}

void loop() {
    static uint32_t last_bat = 0, rate_t = 0, rate_n = 0, led_off = 0;
    static int last_reps = 0, last_ex = -1;
    uint32_t now = millis();

    if (IMU.accelerationAvailable() && IMU.gyroscopeAvailable()) {
        float a[3], w[3], s[6];
        IMU.readAcceleration(a[0], a[1], a[2]);
        IMU.readGyroscope(w[0], w[1], w[2]);
        imu_samples++;
        rate_n++;
        logger.add(now, a, w);

        state_mutex.lock();
        bool ready = pre.push(a, w, 1.0f / IMU_HZ, s);
        if (ready && infer_on) tracker.push(s, now);
        int ex = tracker.cur_ex, reps = tracker.reps();
        state_mutex.unlock();

        if (ex != last_ex) {
            Serial.print(ex >= 0 ? "set start: " : "set end");
            Serial.println(ex >= 0 ? MODEL_CLASSES[ex] : "");
            last_ex = ex;
            last_reps = reps;
        }
        if (ex >= 0 && reps != last_reps) {
            Serial.print("rep ");
            Serial.println(reps);
            last_reps = reps;
            led(LEDG, true);
            led_off = now + 120;
        }
    } else {
        delay(1);
    }

    if (led_off && (int32_t)(now - led_off) >= 0) {
        led(LEDG, false);
        led_off = 0;
    }
    led(LEDR, logger.active);

    if (now - rate_t >= 2000) {
        imu_rate = rate_n * 1000.0f / (now - rate_t);
        rate_t = now;
        rate_n = 0;
    }
    if (now - last_bat >= 5000) {
        last_bat = now;
        read_battery();
    }
    serial_commands();

    static uint32_t last_active = 0;
    if (tracker.cur_ex >= 0 || logger.active || bat.ma > -5) last_active = now;  // ma > -5: on USB
    uint32_t lh = last_http_ms;
    if ((int32_t)(lh - last_active) > 0) last_active = lh;
    if (off_requested || (auto_off && now - last_active > AUTO_OFF_MS)) power_off();
}
