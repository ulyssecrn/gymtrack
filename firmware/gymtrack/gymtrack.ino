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
// d<i> = check recording i, w = Wi-Fi status.

// Classifier: Edge Impulse library (firmware/libraries/exercise_recognition_inferencing.zip)
// or, with this line commented out, our own model from model/train_recgym.py.
#define USE_EI

#include <Arduino_LSM6DSOX.h>
#include <WiFi.h>

#include "Arduino_PowerManagement.h"
#include "logger.h"
#include "preproc.h"
#include "tracker.h"
#include "web_page.h"

#define AP_SSID "GymTrack"
#define AP_PASS "gymtrack123"
#define IMU_HZ 104.0f

Tracker tracker;
Preproc pre;
Logger logger;
Battery battery;
Charger charger;
rtos::Mutex state_mutex;  // guards tracker and pre between the IMU loop and the web thread

WiFiServer server(80);
rtos::Thread web_thread(osPriorityBelowNormal, 12 * 1024);

volatile bool infer_on = true;
volatile bool wifi_ok = false;
struct {
    float v = 0;
    int pct = 0, ma = 0, chg = -1;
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
    jp("{\"up\":%lu,\"imu_hz\":%.1f,\"bat\":{\"v\":%.3f,\"pct\":%d,\"ma\":%d,\"chg\":%d},", now / 1000,
       imu_rate, bat.v, bat.pct, bat.ma, bat.chg);
#ifdef USE_EI
    jp("\"model\":\"edge-impulse\",");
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
static bool query_param(const String &req, const char *key, char *out, int n) {
    String k = String(key) + "=";
    int q = req.indexOf('?');
    if (q < 0) return false;
    int p = req.indexOf(k, q);
    if (p < 0) return false;
    p += k.length();
    int e = p;
    while (e < (int)req.length() && req[e] != '&' && req[e] != ' ') e++;
    String v = req.substring(p, e);
    v.replace("%20", "_");
    strncpy(out, v.c_str(), n - 1);
    out[n - 1] = 0;
    return true;
}

static void send_head(WiFiClient &c, const char *type, long len = -1) {
    c.print("HTTP/1.1 200 OK\r\nContent-Type: ");
    c.print(type);
    if (len >= 0) {
        c.print("\r\nContent-Length: ");
        c.print(len);
    }
    c.print("\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n");
}

static void send_log(WiFiClient &c, int i) {
    static uint8_t chunk[2048];
    if (i < 0 || i >= logger.n_logs) {
        c.print("HTTP/1.1 404 Not Found\r\nConnection: close\r\n\r\n");
        return;
    }
    uint32_t total = logger.dir[i].n * sizeof(LogRecord);
    send_head(c, "application/octet-stream", total);
    for (uint32_t off = 0; off < total && c.connected();) {
        uint32_t len = min((uint32_t)sizeof(chunk), total - off);
        logger.read(i, off, chunk, len);
        int sent = c.write(chunk, len);
        if (sent <= 0) break;
        off += sent;
    }
}

volatile uint32_t http_requests = 0;
static char last_req[48] = "";

static void handle(WiFiClient &c) {
    String req = c.readStringUntil('\n');
    http_requests++;
    strncpy(last_req, req.c_str(), sizeof(last_req) - 1);
    if (!req.startsWith("GET /api/state")) {  // the page polls state twice a second
        Serial.print("http: ");
        Serial.println(req);
    }
    uint32_t t = millis();
    while (c.connected() && millis() - t < 300) {  // drain headers
        String h = c.readStringUntil('\n');
        if (h.length() <= 1) break;
    }
    char v[24];
    if (req.startsWith("GET /api/state")) {
        build_state();
        send_head(c, "application/json", jlen);
        c.write((const uint8_t *)json, jlen);
        return;
    }
    if (req.startsWith("GET /api/log/") && isdigit(req[13])) {
        send_log(c, req.substring(13).toInt());
        return;
    }
    if (req.startsWith("GET /api/")) {
        if (req.startsWith("GET /api/infer") && query_param(req, "on", v, sizeof(v))) {
            set_infer(v[0] == '1');
        } else if (req.startsWith("GET /api/sets/clear")) {
            state_mutex.lock();
            tracker.finish();
            tracker.n_sets = 0;
            state_mutex.unlock();
        } else if (req.startsWith("GET /api/log/start")) {
            char lab[16];
            if (!query_param(req, "label", v, sizeof(v))) strcpy(v, "unlabeled");
            clean_label(v, lab, sizeof(lab));
            logger.start(lab, millis());
        } else if (req.startsWith("GET /api/log/stop")) {
            logger.stop(millis());
        } else if (req.startsWith("GET /api/log/clear")) {
            logger.clear();
        } else if (req.startsWith("GET /api/cal")) {
            state_mutex.lock();
            if (query_param(req, "ka", v, sizeof(v)) && atof(v) > 0) pre.ka = atof(v);
            if (query_param(req, "kg", v, sizeof(v)) && atof(v) > 0) pre.kg = atof(v);
            state_mutex.unlock();
        }
        send_head(c, "application/json", 11);
        c.print("{\"ok\":true}");
        return;
    }
    if (req.startsWith("GET / ") || req.startsWith("GET /index")) {
        send_head(c, "text/html; charset=utf-8", sizeof(WEB_PAGE) - 1);
        const char *p = WEB_PAGE;
        size_t left = sizeof(WEB_PAGE) - 1;
        while (left && c.connected()) {
            int sent = c.write((const uint8_t *)p, min(left, (size_t)2048));
            if (sent <= 0) break;
            p += sent;
            left -= sent;
        }
        return;
    }
    c.print("HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
}

static void web_loop() {
    while (true) {
        WiFiClient c = server.available();
        if (!c) {
            rtos::ThisThread::sleep_for(5);
            continue;
        }
        c.setTimeout(500);
        handle(c);
        c.flush();
        c.stop();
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
}

void setup() {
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

    if (WiFi.beginAP(AP_SSID, AP_PASS) == WL_AP_LISTENING) {
        delay(1000);
        server.begin();
        web_thread.start(web_loop);
        wifi_ok = true;
        Serial.print("Wi-Fi \"" AP_SSID "\" up, open http://");
        Serial.println(WiFi.localIP());
    } else {
        Serial.println("Wi-Fi AP failed (run WiFiFirmwareUpdater)");
    }
    led(LEDB, false);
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
}
