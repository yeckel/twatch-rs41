// TTGO T-Watch 2019 Firmware
// Displays: time, GPS coordinates, satellite count, battery status,
//           RS41 radiosonde bearing/elevation (when FSK active)
// Serial terminal for status and commands (USB + Bluetooth SPP)

#include <LilyGoWatch.h>
#include <acsip.h>
#include <math.h>
#include <Preferences.h>
#include <BluetoothSerial.h>

// ─── Hardware objects ────────────────────────────────────────────────────────
TTGOClass        *watch     = nullptr;
TFT_eSPI         *tft       = nullptr;
AXP20X_Class     *power     = nullptr;
PCF8563_Class    *rtc       = nullptr;

HardwareSerial   *gpsSerial = nullptr;
Acsip             s7xg;

// ─── Dual-output console (USB Serial + Bluetooth SPP) ────────────────────────
BluetoothSerial btSerial;

class DualPrint : public Print {
public:
    Print *a = nullptr;   // USB Serial
    Print *b = nullptr;   // Bluetooth Serial
    size_t write(uint8_t c) override {
        if (a) a->write(c);
        if (b) b->write(c);
        return 1;
    }
    size_t write(const uint8_t *buf, size_t sz) override {
        if (a) a->write(buf, sz);
        if (b) b->write(buf, sz);
        return sz;
    }
};

DualPrint con;  // console output — use con.print/println/printf everywhere

static bool conAvailable() { return Serial.available() || btSerial.available(); }
static char conRead() {
    if (Serial.available()) return (char)Serial.read();
    if (btSerial.available()) return (char)btSerial.read();
    return 0;
}

// ─── State ──────────────────────────────────────────────────────────────────
struct {
    double   lat          = 0.0;
    double   lon          = 0.0;
    bool     hasFix       = false;
    uint16_t year         = 0;
    uint8_t  month        = 0, day    = 0;
    uint8_t  hour         = 0, minute = 0, second = 0;
    int8_t   satellites   = -1;   // -1 = unknown
    float    battVoltage  = 0.0;
    bool     gpsOk        = false;
    bool     s7xgDetected = false;
    char     fwVersion[32]= {0};
} state;

// ─── RS41 / Sonde state ──────────────────────────────────────────────────────
// RS41 descramble mask (64-byte repeating LFSR)
static const uint8_t RS41_MASK[64] = {
    0x96, 0x83, 0x3E, 0x51, 0xB1, 0x49, 0x08, 0x98,
    0x32, 0x05, 0x59, 0x0E, 0xF9, 0x44, 0xC6, 0x26,
    0x21, 0x60, 0xC2, 0xEA, 0x79, 0x5D, 0x6D, 0xA1,
    0x54, 0x69, 0x47, 0x0C, 0xDC, 0xE8, 0x5C, 0xF1,
    0xF7, 0x76, 0x82, 0x7F, 0x07, 0x99, 0xA2, 0x2C,
    0x93, 0x7C, 0x30, 0x63, 0xF5, 0x10, 0x2E, 0x61,
    0xD0, 0xBC, 0xB4, 0xB6, 0x06, 0xAA, 0xF4, 0x23,
    0x78, 0x6E, 0x3B, 0xAE, 0xBF, 0x7B, 0x4C, 0xC1
};

struct SondeState {
    bool   active      = false;   // FSK receive running
    bool   hasFix      = false;   // last decoded frame valid
    float  freqMHz     = 403.0f;
    char   id[10]      = {0};     // sonde serial (8 chars + null)
    double lat         = 0.0;
    double lon         = 0.0;
    float  alt         = 0.0;     // metres
    int    sats        = 0;
    float  temp        = -999.0f; // °C, -999 = not available
    float  bearing     = 0.0f;   // degrees (watch→sonde)
    float  elevation   = 0.0f;   // degrees above horizon
    float  distKm      = 0.0f;   // slant distance km
    int16_t rssi       = 0;       // last frame RSSI dBm
    uint32_t lastFrame = 0;       // millis() of last good frame

    // ── Descent rate tracking (ring buffer of 8 alt/time samples) ────────────
    static const int DR_BUF = 8;
    float    altBuf[8]     = {0};
    uint32_t timeBuf[8]    = {0};
    uint8_t  drIdx         = 0;   // next write position
    uint8_t  drCount       = 0;   // number of valid samples
    float    descentRate   = 0.0f;// m/s positive = descending
} sonde;

// Derive sonde fix directly from coordinates — avoids flag staleness issues
static bool sondeHasValidPos() {
    return sonde.active && sonde.lastFrame > 0 &&
           (millis() - sonde.lastFrame < 120000) &&
           (fabsf((float)sonde.lat) > 0.001f || fabsf((float)sonde.lon) > 0.001f) &&
           sonde.alt > -1000.0f && sonde.alt < 50000.0f;
}

// ─── Persistent storage (NVS) ────────────────────────────────────────────────
static Preferences prefs;

// ─── Screen management ──────────────────────────────────────────────────────
// Screen 0 = main (time/GPS/sonde overview/battery)
// Screen 1 = FSK control (freq selector + start/stop)
// Screen 2 = sonde detail (full data + compass)
// Screen 3 = landing predictor (big distance, altitude, ETA)
// Screen 4 = settings (brightness)
static uint8_t currentScreen = 0;
static void switchScreen(uint8_t screen);  // forward declaration
static volatile bool btnPressedFlag = false;

#define AXP202_INT_PIN  35
void IRAM_ATTR btnISR() { btnPressedFlag = true; }

// ─── Brightness ──────────────────────────────────────────────────────────────
static uint8_t brightness = 200;   // restored from NVS at boot

static void applyBrightness() {
    watch->setBrightness(brightness);
}

static void nvsSave() {
    prefs.begin("watch", false);
    prefs.putFloat("freq",       sonde.freqMHz);
    prefs.putString("id",        sonde.id);
    prefs.putDouble("lat",       sonde.lat);
    prefs.putDouble("lon",       sonde.lon);
    prefs.putFloat("alt",        sonde.alt);
    prefs.putUChar("brightness", brightness);
    prefs.end();
}

static void nvsLoad() {
    prefs.begin("watch", true);   // read-only
    sonde.freqMHz = prefs.getFloat("freq",  403.0f);
    String sid    = prefs.getString("id",   "");
    strncpy(sonde.id, sid.c_str(), sizeof(sonde.id) - 1);
    sonde.lat     = prefs.getDouble("lat",  0.0);
    sonde.lon     = prefs.getDouble("lon",  0.0);
    sonde.alt     = prefs.getFloat("alt",   0.0f);
    brightness    = prefs.getUChar("brightness", 200);
    prefs.end();
    // Mark as stale fix — has coords but not live this session
    sonde.hasFix    = (sonde.id[0] != '\0' && sonde.lat != 0.0);
    sonde.lastFrame = 0;
}

// ─── Timing ─────────────────────────────────────────────────────────────────
uint32_t lastTimeDraw  = 0;
uint32_t lastGpsPoll   = 0;
uint32_t lastBattPoll  = 0;
uint32_t lastSerialOut = 0;
uint32_t lastSondeDraw = 0;
uint32_t lastRtcSync   = 0;  // millis of last RTC write

// Sync RTC from GPS time, but at most once per 60 seconds
static void syncRtcFromGps() {
    if (millis() - lastRtcSync < 60000) return;
    lastRtcSync = millis();
    rtc->setDateTime(state.year, state.month, state.day,
                     state.hour, state.minute, state.second);
}

// ─── Display helpers ─────────────────────────────────────────────────────────
// Colour palette
#define C_BG       TFT_BLACK
#define C_TIME     TFT_WHITE
#define C_DATE     0x8410          // grey
#define C_GPS_OK   TFT_GREEN
#define C_GPS_NO   TFT_RED
#define C_BATT     0xFDA0          // orange/amber
#define C_LABEL    0x7BEF          // light grey
#define C_BORDER   0x39E7          // dark grey
#define C_ACCENT   0x07FF          // cyan
#define C_SONDE    0xFFE0          // yellow for sonde data

// Display section Y boundaries
#define Y_TIME_TOP   4
#define Y_DATE       57
#define Y_LINE1      75     // hline below time/date
#define Y_GPS_TOP    76
#define Y_LINE2      141    // hline below GPS
#define Y_SONDE_TOP  142
#define Y_LINE3      206    // hline below sonde
#define Y_BATT_TOP   207

// Draw a horizontal divider line
static void hline(int y) {
    tft->drawFastHLine(0, y, 240, C_BORDER);
}

// Draw a right-justified string; returns x used
static void drawRight(const char *str, int x, int y, uint8_t font, uint16_t color) {
    tft->setTextColor(color, C_BG);
    tft->setTextFont(font);
    int16_t w = tft->textWidth(str, font);
    tft->setCursor(x - w, y);
    tft->print(str);
}

// Draw a label+value pair on the same line
static void drawKV(int x, int y, const char *label, const char *value,
                   uint16_t vc = C_TIME) {
    tft->setTextColor(C_LABEL, C_BG);
    tft->setTextFont(2);
    tft->setCursor(x, y);
    tft->print(label);
    tft->setTextColor(vc, C_BG);
    tft->print(value);
}

// Clear a rectangular region to background
static void clearRect(int x, int y, int w, int h) {
    tft->fillRect(x, y, w, h, C_BG);
}

// ─── Full screen layout ───────────────────────────────────────────────────────
static void drawStaticLayout() {
    tft->fillScreen(C_BG);

    hline(Y_LINE1);
    hline(Y_LINE2);
    hline(Y_LINE3);

    // Section labels
    tft->setTextFont(1);
    tft->setTextColor(C_LABEL, C_BG);
    tft->setCursor(4, Y_GPS_TOP);    tft->print("GPS");
    tft->setCursor(4, Y_SONDE_TOP);  tft->print("SONDE");
    tft->setCursor(4, Y_BATT_TOP);   tft->print("BATTERY");
}

// ─── Update sections ──────────────────────────────────────────────────────────
static void updateTimeSection() {
    RTC_Date d = rtc->getDateTime();
    static const char *dow[] = {"Sun","Mon","Tue","Wed","Thu","Fri","Sat"};

    char timeBuf[16], dateBuf[24];
    snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d:%02d", d.hour, d.minute, d.second);

    // Day-of-week via Tomohiko Sakamoto's algorithm
    int y = d.year, m = d.month, day = d.day;
    static int t[] = {0,3,2,5,0,3,5,1,4,6,2,4};
    if (m < 3) y--;
    int wday = (y + y/4 - y/100 + y/400 + t[m-1] + day) % 7;
    snprintf(dateBuf, sizeof(dateBuf), "%s %02d/%02d/%04d",
             dow[wday], day, d.month, d.year);

    // Big time — font 7 is 48px tall, starts at y=4, ends ~y=52
    clearRect(0, 4, 240, 50);
    tft->setTextColor(C_TIME, C_BG);
    tft->setTextFont(7);
    int16_t tw = tft->textWidth(timeBuf, 7);
    tft->setCursor((240 - tw) / 2, 4);
    tft->print(timeBuf);

    // Date just below the time
    clearRect(0, 56, 240, 18);
    tft->setTextFont(2);
    tft->setTextColor(C_DATE, C_BG);
    int16_t dw = tft->textWidth(dateBuf, 2);
    tft->setCursor((240 - dw) / 2, 57);
    tft->print(dateBuf);
}

static void updateGpsSection() {
    clearRect(0, Y_GPS_TOP + 10, 240, Y_LINE2 - Y_GPS_TOP - 10);

    if (!state.s7xgDetected) {
        tft->setTextFont(2);
        tft->setTextColor(C_GPS_NO, C_BG);
        tft->setCursor(4, Y_GPS_TOP + 12);
        tft->print("S7XG not detected");
        return;
    }

    char buf[40];
    int y = Y_GPS_TOP + 10;

    if (state.hasFix) {
        snprintf(buf, sizeof(buf), "%.6f %s",
                 state.lat >= 0 ? state.lat : -state.lat,
                 state.lat >= 0 ? "N" : "S");
        drawKV(4, y,      "LAT: ", buf, C_GPS_OK);

        snprintf(buf, sizeof(buf), "%.6f %s",
                 state.lon >= 0 ? state.lon : -state.lon,
                 state.lon >= 0 ? "E" : "W");
        drawKV(4, y + 16, "LON: ", buf, C_GPS_OK);
    } else {
        tft->setTextFont(2);
        tft->setTextColor(C_GPS_NO, C_BG);
        tft->setCursor(4, y);
        tft->print("Searching for fix...");
        tft->setCursor(4, y + 16);
        tft->print("(may take a few minutes)");
    }

    // Satellite count + fix indicator on same line
    if (state.satellites >= 0) {
        snprintf(buf, sizeof(buf), "%d sats", state.satellites);
    } else {
        snprintf(buf, sizeof(buf), "-- sats");
    }
    drawKV(4, y + 32, "", buf, state.hasFix ? C_GPS_OK : C_GPS_NO);

    // Right-aligned fix quality indicator
    const char *fixLabel = state.hasFix ? "3D FIX" : (state.satellites > 0 ? "NO FIX" : "SEARCH");
    uint16_t fixColor = state.hasFix ? C_GPS_OK : (state.satellites > 0 ? C_BATT : C_GPS_NO);
    tft->setTextColor(fixColor, C_BG);
    tft->setTextFont(2);
    int16_t sw = tft->textWidth(fixLabel, 2);
    tft->setCursor(240 - sw - 4, y + 32);
    tft->print(fixLabel);
}

static void updateBattSection() {
    clearRect(0, Y_BATT_TOP + 10, 240, 240 - Y_BATT_TOP - 10);

    state.battVoltage = power->getBattVoltage() / 1000.0f;
    bool charging     = power->isChargingIRQ();
    float pct         = ((state.battVoltage - 3.2f) / (4.2f - 3.2f)) * 100.0f;
    if (pct > 100.0f) pct = 100.0f;
    if (pct < 0.0f)   pct = 0.0f;

    char buf[32];
    int y = Y_BATT_TOP + 10;

    // Voltage + percentage on one line
    snprintf(buf, sizeof(buf), "%.2fV  %.0f%%", state.battVoltage, pct);
    drawKV(4, y, "Batt: ", buf, C_BATT);

    if (charging) {
        tft->setTextColor(C_GPS_OK, C_BG);
        tft->setTextFont(2);
        int16_t sw = tft->textWidth("[CHRG]", 2);
        tft->setCursor(240 - sw - 4, y);
        tft->print("[CHRG]");
    }

    // Battery bar on second line
    int barW = 200, barH = 10, barX = 20, barY = y + 17;
    int fillW = (int)(barW * pct / 100.0f);
    tft->drawRect(barX, barY, barW, barH, C_LABEL);
    tft->fillRect(barX + 1, barY + 1, barW - 2, barH - 2, C_BG);
    uint16_t barColor = (pct > 50) ? C_GPS_OK : (pct > 20) ? C_BATT : C_GPS_NO;
    if (fillW > 2) tft->fillRect(barX + 1, barY + 1, fillW - 2, barH - 2, barColor);
}

// ─── Bearing / elevation helpers ─────────────────────────────────────────────
static const float DEG2RAD = M_PI / 180.0f;
static const float RAD2DEG = 180.0f / M_PI;
static const float EARTH_R = 6371.0f;  // km

// Haversine great-circle distance in km
static float haversineKm(double lat1, double lon1, double lat2, double lon2) {
    double dLat = (lat2 - lat1) * DEG2RAD;
    double dLon = (lon2 - lon1) * DEG2RAD;
    double a = sin(dLat / 2) * sin(dLat / 2) +
               cos(lat1 * DEG2RAD) * cos(lat2 * DEG2RAD) *
               sin(dLon / 2) * sin(dLon / 2);
    return (float)(EARTH_R * 2.0 * atan2(sqrt(a), sqrt(1 - a)));
}

// Forward bearing from (lat1,lon1) to (lat2,lon2) in degrees [0,360)
static float bearingDeg(double lat1, double lon1, double lat2, double lon2) {
    double dLon = (lon2 - lon1) * DEG2RAD;
    double y = sin(dLon) * cos(lat2 * DEG2RAD);
    double x = cos(lat1 * DEG2RAD) * sin(lat2 * DEG2RAD) -
               sin(lat1 * DEG2RAD) * cos(lat2 * DEG2RAD) * cos(dLon);
    float b = (float)(atan2(y, x) * RAD2DEG);
    return fmod(b + 360.0f, 360.0f);
}

// Elevation angle in degrees given horizontal distance (km) and height diff (m)
static float elevationDeg(float horizKm, float altDiffM) {
    if (horizKm < 0.01f) return 90.0f;
    return atan2f(altDiffM / 1000.0f, horizKm) * RAD2DEG;
}

// Direction arrow character for 8 compass points
static const char *bearingArrow(float b) {
    // N=0, NE=45, E=90, SE=135, S=180, SW=225, W=270, NW=315
    static const char *arrows[] = {"^", "'/", ">", "\\.", "v", "`\\", "<", "/'"}; // approximate
    static const char *dirs[]   = {" N", "NE", " E", "SE", " S", "SW", " W", "NW"};
    int idx = (int)((b + 22.5f) / 45.0f) % 8;
    return dirs[idx];
}

// ─── Sonde display section ────────────────────────────────────────────────────
static void updateSondeSection() {
    int y0 = Y_SONDE_TOP + 10;
    clearRect(0, y0, 240, Y_LINE3 - y0);

    if (!sonde.active) {
        tft->setTextFont(2);
        if (sonde.id[0]) {
            // Show last known sonde data from NVS
            char buf[48];
            tft->setTextColor(C_LABEL, C_BG);
            tft->setCursor(4, y0);
            snprintf(buf, sizeof(buf), "Last: %s @ %.3f MHz", sonde.id, sonde.freqMHz);
            tft->print(buf);
            tft->setTextColor(C_GPS_NO, C_BG);
            tft->setCursor(4, y0 + 16);
            snprintf(buf, sizeof(buf), "%.4f%c %.4f%c %.0fm",
                     sonde.lat >= 0 ? sonde.lat : -sonde.lat, sonde.lat >= 0 ? 'N' : 'S',
                     sonde.lon >= 0 ? sonde.lon : -sonde.lon, sonde.lon >= 0 ? 'E' : 'W',
                     sonde.alt);
            tft->print(buf);
        } else {
            tft->setTextColor(C_LABEL, C_BG);
            tft->setCursor(4, y0);
            tft->print("FSK off  (fskstart <MHz>)");
        }
        return;
    }

    tft->setTextFont(2);

    // Line 1: freq + sonde ID (or "searching")
    char buf[48];
    snprintf(buf, sizeof(buf), "%.3f MHz  %s",
             sonde.freqMHz,
             sonde.id[0] ? sonde.id : "searching...");
    // ID in white when found, cyan when searching
    tft->setTextColor(sonde.id[0] ? TFT_WHITE : C_ACCENT, C_BG);
    tft->setCursor(4, y0);
    tft->print(buf);

    if (!sondeHasValidPos()) {
        tft->setTextColor(C_LABEL, C_BG);
        tft->setCursor(4, y0 + 16);
        tft->print("No sonde decoded yet");
        return;
    }

    // Line 2: bearing and elevation
    float horizKm = haversineKm(state.lat, state.lon, sonde.lat, sonde.lon);
    float altDiff = sonde.alt - 0.0f;  // watch altitude unknown; use sonde alt as elevation ref
    // If watch has GPS fix, calculate properly
    float elev = elevationDeg(horizKm, sonde.alt);  // approx (watch ~sea level)
    float bear = bearingDeg(state.lat, state.lon, sonde.lat, sonde.lon);

    sonde.bearing   = bear;
    sonde.elevation = elev;
    sonde.distKm    = sqrtf(horizKm * horizKm + (sonde.alt / 1000.0f) * (sonde.alt / 1000.0f));

    snprintf(buf, sizeof(buf), "%s %.0f\xB0  Elev %.1f\xB0",
             bearingArrow(bear), bear, elev);
    tft->setTextColor(C_ACCENT, C_BG);
    tft->setCursor(4, y0 + 16);
    tft->print(buf);

    // Line 3: distance (WHITE = most important) and altitude
    snprintf(buf, sizeof(buf), "D:%.1fkm  Alt:%.0fm  Sv:%d",
             sonde.distKm, sonde.alt, sonde.sats);
    tft->setTextColor(TFT_WHITE, C_BG);
    tft->setCursor(4, y0 + 32);
    tft->print(buf);

    // Line 4: RSSI + temp (secondary info, grey)
    if (sonde.temp > -998.0f) {
        snprintf(buf, sizeof(buf), "RSSI:%ddBm  T:%.1f\xB0" "C",
                 sonde.rssi, sonde.temp);
    } else {
        snprintf(buf, sizeof(buf), "RSSI:%ddBm", sonde.rssi);
    }
    tft->setTextColor(C_LABEL, C_BG);
    tft->setCursor(4, y0 + 48);
    tft->print(buf);
}

// ─── RS41 frame decoder ──────────────────────────────────────────────────────
// Called when ESP32 receives ">> rs41_rx <624_hex_chars> <rssi>" from STM32.
// Unmarshals hex, XOR-descrambles, finds and parses subframe blocks.

// RS41 subframe block IDs we care about
#define RS41_BLOCK_STATUS  0x79   // sonde serial, frame number
#define RS41_BLOCK_GPS     0x7B   // ECEF position (int32 × 0.01 m), velocity, sats
#define RS41_BLOCK_PTU     0x7A   // MEAS block: pressure/temp/humidity raw ADC

// CRC-16/CCITT-FALSE helper (used to validate each subframe block)
static uint16_t crc16(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
    }
    return crc;
}

static float readFloat4(const uint8_t *p) { float f; memcpy(&f, p, 4); return f; }

// ECEF Cartesian (meters) → WGS-84 geodetic (degrees + meters altitude).
// Uses iterative Bowring method; converges in ≤ 10 iterations.
static void ecefToLLA(double x, double y, double z, float *lat, float *lon, float *alt) {
    const double a  = 6378137.0;           // WGS-84 semi-major axis (m)
    const double e2 = 6.6943799901413e-3;  // WGS-84 first eccentricity squared
    double p   = sqrt(x * x + y * y);
    double lonR = atan2(y, x);
    double latR = atan2(z, p * (1.0 - e2));  // initial approximation
    for (int i = 0; i < 10; i++) {
        double N  = a / sqrt(1.0 - e2 * sin(latR) * sin(latR));
        double lN = atan2(z + e2 * N * sin(latR), p);
        if (fabs(lN - latR) < 1e-12) { latR = lN; break; }
        latR = lN;
    }
    double N = a / sqrt(1.0 - e2 * sin(latR) * sin(latR));
    *lat = (float)(latR * 180.0 / M_PI);
    *lon = (float)(lonR * 180.0 / M_PI);
    *alt = (float)(p / cos(latR) - N);
}

// Parse a single subframe block starting at buf[offset].
// Returns bytes consumed (header+data+crc), or 1 on error (skip one byte).
static int parseBlock(const uint8_t *buf, int offset, int totalLen) {
    if (offset + 4 > totalLen) return 0;
    uint8_t blockId  = buf[offset];
    uint8_t blockLen = buf[offset + 1];
    if (blockLen == 0 || offset + 2 + blockLen + 2 > totalLen) return 1;

    const uint8_t *data = buf + offset + 2;
    uint16_t expectedCRC = (uint16_t)buf[offset + 2 + blockLen] |
                           ((uint16_t)buf[offset + 2 + blockLen + 1] << 8);
    uint16_t calcCRC = crc16(data, blockLen);  // CRC covers data bytes only (not id/len header)
    if (calcCRC != expectedCRC) return 2 + blockLen + 2;  // skip bad block

    switch (blockId) {
        case RS41_BLOCK_STATUS:
            if (blockLen >= 10) {
                // bytes 0-1: frame number (uint16 LE); bytes 2-9: sonde ID (8 ASCII chars)
                char tmp[9] = {0};
                memcpy(tmp, data + 2, 8);
                tmp[8] = '\0';
                strncpy(sonde.id, tmp, sizeof(sonde.id) - 1);
            }
            break;
        case RS41_BLOCK_GPS:
            // ECEF x,y,z as int32 × 0.01 m, then velocity (int16 × 0.01 m/s),
            // byte 18 = sAcc, byte 19 = numSats
            if (blockLen >= 21) {
                auto rd32 = [&](int off) -> int32_t {
                    return (int32_t)data[off]       | ((int32_t)data[off+1] << 8) |
                           ((int32_t)data[off+2] << 16) | ((int32_t)data[off+3] << 24);
                };
                float lat, lon, alt;
                ecefToLLA(rd32(0) * 0.01, rd32(4) * 0.01, rd32(8) * 0.01, &lat, &lon, &alt);
                sonde.sats = data[19];
                // Only update position if this frame has valid coords;
                // keep last good position when sonde GPS is intermittent
                bool thisFrameValid = (alt > -1000.0f && alt < 50000.0f &&
                                       (fabsf(lat) > 0.001f || fabsf(lon) > 0.001f));
                if (thisFrameValid) {
                    sonde.lat  = lat;
                    sonde.lon  = lon;
                    sonde.alt  = alt;
                    sonde.hasFix = true;
                }
                // Update descent rate ring buffer
                if (thisFrameValid) {
                    uint8_t i = sonde.drIdx;
                    sonde.altBuf[i]  = alt;
                    sonde.timeBuf[i] = millis();
                    sonde.drIdx  = (i + 1) % SondeState::DR_BUF;
                    if (sonde.drCount < SondeState::DR_BUF) sonde.drCount++;
                    // Compute rate between oldest and newest sample
                    if (sonde.drCount >= 2) {
                        uint8_t oldest = (sonde.drIdx) % sonde.drCount; // next-write is oldest
                        uint8_t newest = (sonde.drIdx + sonde.drCount - 1) % SondeState::DR_BUF;
                        float dAlt  = sonde.altBuf[oldest] - sonde.altBuf[newest]; // positive = descending
                        float dtSec = (sonde.timeBuf[newest] - sonde.timeBuf[oldest]) / 1000.0f;
                        sonde.descentRate = (dtSec > 0.5f) ? dAlt / dtSec : sonde.descentRate;
                    }
                }
            }
            break;
        case RS41_BLOCK_PTU:
            if (blockLen >= 6) {
                int32_t rawT = (int32_t)data[3] | ((int32_t)data[4] << 8) | ((int32_t)data[5] << 16);
                if (rawT & 0x800000) rawT |= 0xFF000000;
                sonde.temp = rawT / 100.0f;
            }
            break;
    }
    return 2 + blockLen + 2;
}

static bool decodeRS41Frame(const uint8_t *raw, int16_t rssi) {
    uint8_t frame[312];
    // Bytes 0..47: RS Reed-Solomon parity; byte 48 is the RS41 frame type (0x0F).
    // Data blocks start at byte 49. XOR mask covers the full frame from byte 0;
    // received payload starts at logical frame byte 8 (after sync consumed by SX1278),
    // so payload byte i uses mask[(i + 8) & 63].
    for (int i = 0; i < 312; i++) frame[i] = raw[i] ^ RS41_MASK[(i + 8) & 63];
    sonde.rssi      = rssi;
    sonde.lastFrame = millis();
    int offset = 49, iter = 0;
    while (offset < 312 && iter < 40) {
        iter++;
        if (frame[offset] == 0x00) { offset++; continue; }
        int consumed = parseBlock(frame, offset, 312);
        if (consumed <= 0) break;
        offset += consumed;
    }
    return sonde.hasFix;
}

static void handleRS41Line(const String &line) {
    // line: "rs41_rx <624 hex> <rssi>"
    int hexStart = line.indexOf(' ') + 1;
    int hexEnd   = line.lastIndexOf(' ');
    if (hexStart < 1 || hexEnd <= hexStart || (hexEnd - hexStart) < 624) return;
    int16_t rssi = (int16_t)line.substring(hexEnd + 1).toInt();
    uint8_t raw[312];
    for (int i = 0; i < 312; i++) {
        char hi = line.charAt(hexStart + i * 2);
        char lo = line.charAt(hexStart + i * 2 + 1);
        raw[i]  = (uint8_t)(
            ((isdigit(hi) ? hi - '0' : (int)(toupper(hi) - 'A' + 10)) << 4) |
             (isdigit(lo) ? lo - '0' : (int)(toupper(lo) - 'A' + 10)));
    }
    bool ok = decodeRS41Frame(raw, rssi);
    con.printf("[RS41] id=%-8s RSSI:%ddBm  %s  lat=%.4f lon=%.4f alt=%.0fm sats=%d T=%.1f°C\n",
                  sonde.id[0] ? sonde.id : "?",
                  rssi, ok ? "FIX" : "no-fix",
                  sonde.lat, sonde.lon, sonde.alt, sonde.sats, sonde.temp);
    if (ok) nvsSave();   // persist latest ID, coords, freq
    lastSondeDraw = 0;
}

static void pollS7XGUnsolicited() {
    static String unsolBuf;
    if (!gpsSerial) return;
    while (gpsSerial->available()) {
        char c = (char)gpsSerial->read();
        if (c == '\n') {
            unsolBuf.trim();
            // STM32 sends "\n\r>> rs41_rx ..." so after trim the buffer starts with ">> rs41_rx"
            if (unsolBuf.startsWith(">> rs41_rx "))
                handleRS41Line(unsolBuf.substring(3));  // strip ">> " to get "rs41_rx ..."
            else if (unsolBuf.startsWith("rs41_rx "))
                handleRS41Line(unsolBuf);
            unsolBuf = "";
        } else if (c != '\r') {
            unsolBuf += c;
            if (unsolBuf.length() > 900) unsolBuf = "";
        }
    }
}

// ─── S7XG / GPS ──────────────────────────────────────────────────────────────
static bool initS7XG() {
    watch->enableLDO4();
    delay(200);
    watch->enableLDO3();
    delay(200);

    gpsSerial = new HardwareSerial(1);
    gpsSerial->begin(115200, SERIAL_8N1, GPS_RX, GPS_TX);

    con.println("[S7XG] Calling s7xg.begin()...");
    if (!s7xg.begin(*gpsSerial)) {
        con.println("[S7XG] Init FAILED – module not responding");
        return false;
    }

    // Read module info (Acsip methods share an internal buffer, copy each result)
    char fwBuf[32] = {0}, hwBuf[32] = {0}, uuidBuf[48] = {0};
    const char *ver = s7xg.getVersion();
    strncpy(fwBuf,   ver ? ver : "?", sizeof(fwBuf) - 1);
    strncpy(state.fwVersion, fwBuf, sizeof(state.fwVersion) - 1);
    const char *hw = s7xg.getHardWareVer();
    strncpy(hwBuf,   hw  ? hw  : "?", sizeof(hwBuf)  - 1);
    const char *uuid = s7xg.getUUID();
    strncpy(uuidBuf, uuid ? uuid : "?", sizeof(uuidBuf) - 1);
    con.printf("[S7XG] FW: %s  HW: %s  UUID: %s\n", fwBuf, hwBuf, uuidBuf);

    // Configure GPS
    s7xg.setLevelShift(true);
    s7xg.gpsReset();
    delay(100);
    s7xg.setStart(S7XG_GPS_START_HOT);
    s7xg.setSatelliteSystem(S7XG_SATELLITE_GPS_GLONASS);
    s7xg.setPositioningCycle(1000);
    s7xg.setMode(S7XG_GPS_MODE_MANUAL);

    con.println("[S7XG] GPS started (hot start, GPS+GLONASS)");
    return true;
}

// Parse satellite count and time from a brief NMEA raw dump.
// Only call when sonde RX is NOT active (raw_dump blocks STM32).
// Sends "gps raw_dump 2" and parses $GPGGA/$GNGGA for sat count,
// $GNRMC/$GPRMC for time, $GNZDA for date+time.
static void pollGpsNmea() {
    if (!gpsSerial || !state.s7xgDetected) return;
    if (sonde.active) return;  // don't block RS41 reception

    con.println("[NMEA] Polling for sats/time...");

    // Drain stale data
    while (gpsSerial->available()) gpsSerial->read();

    gpsSerial->println("gps raw_dump 2");

    // Read NMEA for up to 3.5 seconds (2s dump + margin)
    uint32_t endMs = millis() + 3500;
    String line;
    bool gotDone = false;
    int8_t  parsedSats = -1;
    uint8_t parsedHour = 0xFF, parsedMin = 0, parsedSec = 0;
    uint16_t parsedYear = 0;
    uint8_t  parsedMonth = 0, parsedDay = 0;

    while (millis() < endMs) {
        while (gpsSerial->available()) {
            char c = (char)gpsSerial->read();
            if (c == '\n') {
                line.trim();
                // Parse $GPGGA or $GNGGA for satellite count
                // Format: $G?GGA,HHMMSS.ss,lat,N,lon,E,qual,numSV,...
                if (line.startsWith("$GPGGA") || line.startsWith("$GNGGA")) {
                    int field = 0, start = 0;
                    for (int i = 0; i <= (int)line.length(); i++) {
                        if (i == (int)line.length() || line[i] == ',' || line[i] == '*') {
                            if (field == 7) {  // numSatellites
                                String val = line.substring(start, i);
                                if (val.length() > 0) parsedSats = (int8_t)val.toInt();
                            }
                            field++;
                            start = i + 1;
                        }
                    }
                }
                // Parse $GNRMC or $GPRMC for time
                // Format: $G?RMC,HHMMSS.ss,status,lat,...,date,...
                else if (line.startsWith("$GNRMC") || line.startsWith("$GPRMC")) {
                    int field = 0, start = 0;
                    for (int i = 0; i <= (int)line.length(); i++) {
                        if (i == (int)line.length() || line[i] == ',' || line[i] == '*') {
                            String val = line.substring(start, i);
                            if (field == 1 && val.length() >= 6) {  // time HHMMSS
                                parsedHour = val.substring(0, 2).toInt();
                                parsedMin  = val.substring(2, 4).toInt();
                                parsedSec  = val.substring(4, 6).toInt();
                            } else if (field == 9 && val.length() == 6) {  // date DDMMYY
                                parsedDay   = val.substring(0, 2).toInt();
                                parsedMonth = val.substring(2, 4).toInt();
                                parsedYear  = 2000 + val.substring(4, 6).toInt();
                            }
                            field++;
                            start = i + 1;
                        }
                    }
                }
                // Parse $GNZDA for full date+time
                // Format: $GNZDA,HHMMSS.ss,DD,MM,YYYY,ltzh,ltzn*cs
                else if (line.startsWith("$GNZDA")) {
                    int field = 0, start = 0;
                    for (int i = 0; i <= (int)line.length(); i++) {
                        if (i == (int)line.length() || line[i] == ',' || line[i] == '*') {
                            String val = line.substring(start, i);
                            if (field == 1 && val.length() >= 6) {
                                parsedHour = val.substring(0, 2).toInt();
                                parsedMin  = val.substring(2, 4).toInt();
                                parsedSec  = val.substring(4, 6).toInt();
                            } else if (field == 2 && val.length() > 0) parsedDay   = val.toInt();
                            else if (field == 3 && val.length() > 0) parsedMonth = val.toInt();
                            else if (field == 4 && val.length() > 0) parsedYear  = val.toInt();
                            field++;
                            start = i + 1;
                        }
                    }
                }
                else if (line.indexOf("raw_dump_done") >= 0) {
                    gotDone = true;
                    break;
                }
                line = "";
            } else if (c != '\r') {
                line += c;
            }
        }
        if (gotDone) break;
        delay(10);
    }

    // Update state with parsed values
    if (parsedSats >= 0) {
        state.satellites = parsedSats;
        con.printf("[NMEA] Sats: %d\n", parsedSats);
    }
    if (parsedHour != 0xFF && parsedYear >= 2020) {
        state.hour   = parsedHour;
        state.minute = parsedMin;
        state.second = parsedSec;
        state.year   = parsedYear;
        state.month  = parsedMonth;
        state.day    = parsedDay;
        syncRtcFromGps();
        con.printf("[NMEA] Time: %04d-%02d-%02d %02d:%02d:%02d\n",
                      parsedYear, parsedMonth, parsedDay,
                      parsedHour, parsedMin, parsedSec);
    }
    if (parsedSats < 0 && parsedHour == 0xFF) {
        con.printf("[NMEA] No data parsed (done=%d)\n", gotDone);
    }
}

static void pollGPS() {
    if (!state.s7xgDetected) return;

    GPSDataStruct data;
    int ret = s7xg.getData(data, S7XG_GPS_DATA_DD);

    if (ret == S7XG_OK && data.isValid) {
        // STM32 sends 0,0 coords with year=0 when no position fix;
        // Acsip library still parses this as isValid=true (9 fields match).
        bool realFix = (data.dd.lat != 0.0 || data.dd.lng != 0.0)
                       && data.dd.datetime.year >= 2020;
        if (realFix) {
            state.hasFix  = true;
            state.lat     = data.dd.lat;
            state.lon     = data.dd.lng;
            state.year    = data.dd.datetime.year;
            state.month   = data.dd.datetime.month;
            state.day     = data.dd.datetime.day;
            state.hour    = data.dd.datetime.hour;
            state.minute  = data.dd.datetime.minute;
            state.second  = data.dd.datetime.second;

            syncRtcFromGps();

            con.printf("[GPS] Fix: %.6f, %.6f  UTC: %04d-%02d-%02d %02d:%02d:%02d\n",
                          state.lat, state.lon,
                          state.year, state.month, state.day,
                          state.hour, state.minute, state.second);
        } else {
            state.hasFix = false;
            // Even without position fix, STM32 may send valid time
            // (after the STM32 firmware update that includes time always)
            if (data.dd.datetime.year >= 2020) {
                state.year   = data.dd.datetime.year;
                state.month  = data.dd.datetime.month;
                state.day    = data.dd.datetime.day;
                state.hour   = data.dd.datetime.hour;
                state.minute = data.dd.datetime.minute;
                state.second = data.dd.datetime.second;
                syncRtcFromGps();
            }
            con.println("[GPS] DD returned zeros (no position fix)");
        }
    } else {
        state.hasFix = false;
        if (ret != S7XG_OK) {
            con.printf("[GPS] No fix (ret=%d)\n", ret);
        }
    }
}

// ─── Serial terminal ─────────────────────────────────────────────────────────
static void printSerialStatus() {
    RTC_Date d = rtc->getDateTime();
    float pct  = ((state.battVoltage - 3.2f) / (4.2f - 3.2f)) * 100.0f;
    if (pct > 100.0f) pct = 100.0f;
    if (pct < 0.0f)   pct = 0.0f;

    con.println("------ T-Watch Status ------");
    con.printf("  Time   : %04d-%02d-%02d %02d:%02d:%02d\n",
                  d.year, d.month, d.day, d.hour, d.minute, d.second);
    if (state.hasFix) {
        con.printf("  GPS    : %.6f, %.6f  (3D fix, %d sats)\n",
                      state.lat, state.lon, state.satellites);
    } else if (state.satellites > 0) {
        con.printf("  GPS    : searching... (%d sats visible)\n", state.satellites);
    } else {
        con.printf("  GPS    : searching... (sats: %s)\n",
                      state.satellites >= 0 ? "0" : "N/A");
    }
    con.printf("  Battery: %.3fV  %.0f%%  %s\n",
                  state.battVoltage, pct,
                  power->isChargingIRQ() ? "CHARGING" : "discharging");
    con.printf("  S7XG   : %s  FW: %s\n",
                  state.s7xgDetected ? "detected" : "NOT FOUND",
                  state.fwVersion[0] ? state.fwVersion : "-");
    con.println("----------------------------");
}

// Send a raw AT command to the S7XG and print the response
static void s7xgRaw(const char *atCmd, uint32_t timeoutMs = 2000) {
    if (!gpsSerial) { con.println("[RAW] gpsSerial not init"); return; }
    // Drain stale input
    while (gpsSerial->available()) gpsSerial->read();

    con.printf("[S7XG >>] %s\n", atCmd);
    gpsSerial->println(atCmd);

    uint32_t deadline = millis() + timeoutMs;
    String resp = "";
    while (millis() < deadline) {
        while (gpsSerial->available()) {
            char c = (char)gpsSerial->read();
            resp += c;
            // The S7XG prompt is "\r\n>> " — stop once we see it
            if (resp.endsWith("\r\n>> ")) {
                resp = resp.substring(0, resp.length() - 5); // strip prompt
                goto done;
            }
        }
    }
done:
    resp.trim();
    if (resp.length() == 0) resp = "(no response / timeout)";
    con.printf("[S7XG <<] %s\n", resp.c_str());
}

static void handleSerialCommand(const String &cmd) {
    if (cmd == "status" || cmd == "s") {
        printSerialStatus();
    } else if (cmd == "gpsreset") {
        con.println("[CMD] Resetting GPS...");
        s7xg.gpsReset();
        delay(500);
        s7xg.setStart(S7XG_GPS_START_COLD);
        state.hasFix = false;
        con.println("[CMD] GPS cold-started");
    } else if (cmd == "reboot") {
        con.println("[CMD] Rebooting...");
        delay(200);
        ESP.restart();
    } else if (cmd.startsWith("time ")) {
        int hh, mm, ss;
        if (sscanf(cmd.c_str() + 5, "%d:%d:%d", &hh, &mm, &ss) == 3) {
            RTC_Date d = rtc->getDateTime();
            rtc->setDateTime(d.year, d.month, d.day, hh, mm, ss);
            con.printf("[CMD] Time set to %02d:%02d:%02d\n", hh, mm, ss);
        } else {
            con.println("[CMD] Usage: time HH:MM:SS");
        }
    } else if (cmd.startsWith("date ")) {
        int yr, mo, dy;
        if (sscanf(cmd.c_str() + 5, "%d-%d-%d", &yr, &mo, &dy) == 3) {
            RTC_Date d = rtc->getDateTime();
            rtc->setDateTime(yr, mo, dy, d.hour, d.minute, d.second);
            con.printf("[CMD] Date set to %04d-%02d-%02d\n", yr, mo, dy);
        } else {
            con.println("[CMD] Usage: date YYYY-MM-DD");
        }
    } else if (cmd.startsWith("raw ")) {
        // Forward raw AT command to S7XG and print response
        s7xgRaw(cmd.c_str() + 4);
    } else if (cmd == "coldbridge") {
        // Power-cycle S7XG via AXP202 LDO4, then raw bridge — probes all commands before GPS starts
        if (!gpsSerial) { con.println("[COLDBRIDGE] gpsSerial not init"); return; }
        con.println("[COLDBRIDGE] Power-cycling S7XG via LDO3+LDO4...");
        power->setPowerOutPut(AXP202_LDO4, AXP202_OFF);
        power->setPowerOutPut(AXP202_LDO3, AXP202_OFF);
        delay(1500);  // ensure module fully loses power
        power->setPowerOutPut(AXP202_LDO4, AXP202_ON);
        power->setLDO4Voltage(AXP202_LDO4_1800MV);
        power->setLDO3Mode(1);
        power->setPowerOutPut(AXP202_LDO3, AXP202_ON);
        delay(3000);  // wait for STM32 boot + settle
        while (gpsSerial->available()) gpsSerial->read();
        con.println("[COLDBRIDGE] S7XG booted fresh. Now in raw bridge mode (type 'exit' to leave).");
        con.println("[COLDBRIDGE] GPS NOT started — all commands available. Try: sip get_ver, rf get_freq, etc.");

        String bridgeBuf = "";
        bool bridgeActive = true;
        uint32_t lastActivity = millis();
        while (bridgeActive) {
            if (conAvailable()) {
                char c = conRead();
                if (c == 0x03) { bridgeActive = false; break; }
                bridgeBuf += c;
                if (c == '\n' || c == '\r') {
                    bridgeBuf.trim();
                    if (bridgeBuf == "exit") { bridgeActive = false; }
                    else if (bridgeBuf.length() > 0) { gpsSerial->println(bridgeBuf); }
                    bridgeBuf = "";
                    lastActivity = millis();
                }
            }
            if (gpsSerial->available()) { con.write((char)gpsSerial->read()); lastActivity = millis(); }
            if (millis() - lastActivity > 300000) bridgeActive = false;
        }
        // Re-init GPS
        con.println("\n[COLDBRIDGE] Re-initializing S7XG GPS...");
        state.s7xgDetected = initS7XG();
        con.println("[COLDBRIDGE] Done.");

    } else if (cmd == "bridge") {
        // Full serial bridge to S7XG: pauses all library polling, passes bytes raw
        // Exit with Ctrl-C (0x03) or type "exit" on a line by itself
        if (!gpsSerial) { con.println("[BRIDGE] gpsSerial not init"); return; }
        con.println("[BRIDGE] Entering raw S7XG bridge. Send 'exit' to leave.");
        con.println("[BRIDGE] All library GPS polling suspended.");
        // Stop GPS to make the module responsive to all commands
        gpsSerial->println("gps set_mode off");
        delay(500);
        while (gpsSerial->available()) gpsSerial->read();

        String bridgeBuf = "";
        bool bridgeActive = true;
        uint32_t lastActivity = millis();
        while (bridgeActive) {
            // Console → S7XG
            if (conAvailable()) {
                char c = conRead();
                if (c == 0x03) { bridgeActive = false; break; } // Ctrl-C
                bridgeBuf += c;
                if (c == '\n' || c == '\r') {
                    bridgeBuf.trim();
                    if (bridgeBuf == "exit") { bridgeActive = false; }
                    else if (bridgeBuf.length() > 0) {
                        gpsSerial->println(bridgeBuf);
                    }
                    bridgeBuf = "";
                    lastActivity = millis();
                }
            }
            // S7XG → USB
            if (gpsSerial->available()) {
                char c = (char)gpsSerial->read();
                con.write(c);
                lastActivity = millis();
            }
            // Idle timeout after 3 minutes
            if (millis() - lastActivity > 180000) bridgeActive = false;
        }
        // Restart GPS
        con.println("\n[BRIDGE] Exiting. Restarting GPS...");
        s7xg.setLevelShift(true);
        s7xg.setStart(S7XG_GPS_START_HOT);
        s7xg.setSatelliteSystem(S7XG_SATELLITE_GPS_GLONASS);
        s7xg.setPositioningCycle(1000);
        s7xg.setMode(S7XG_GPS_MODE_MANUAL);
        lastGpsPoll = millis();
        con.println("[BRIDGE] GPS restarted.");
    } else if (cmd == "help" || cmd == "h" || cmd == "?") {
        con.println("Commands:");
        con.println("  status / s          - print full status");
        con.println("  gpsreset            - cold-restart GPS");
        con.println("  gpsraw [sec]        - dump raw NMEA from GPS for N seconds (default 30)");
        con.println("  gpsdiag             - probe GPS: toggle level-shift, try baud rates & pins");
        con.println("  time HH:MM:SS       - set RTC time");
        con.println("  date YYYY-MM-DD     - set RTC date");
        con.println("  reboot              - restart ESP32");
        con.println("  fskstart [freq_MHz] - start RS41 FSK receive (e.g. fskstart 403.0)");
        con.println("  fskstop             - stop FSK receive");
        con.println("  txcarrier [freq_MHz]- transmit continuous carrier (e.g. txcarrier 403.0)");
        con.println("  txstop              - stop carrier / FSK transmit");
        con.println("  coldbridge          - power-cycle S7XG then raw bridge");
        con.println("  bridge              - raw serial bridge to S7XG");
        con.println("    e.g.  raw sip get_ver");
        con.println("    e.g.  raw gps get_data dd");
        con.println("    e.g.  raw rf set_freq 403000000");
        con.println("    e.g.  raw rf rssi      (300 ms peak RSSI)");
        con.println("    e.g.  raw rf rawmode   (continuous RX + RSSI snapshot)");
    } else if (cmd == "gpsdiag") {
        if (!gpsSerial) { con.println("[GPSDIAG] gpsSerial not init"); return; }
        con.println("[GPSDIAG] Sending 'gps diag' to STM32. Takes ~20 seconds...");
        while (gpsSerial->available()) gpsSerial->read();
        gpsSerial->println("gps diag");
        // Stream all output for 25 seconds (diag takes ~18s)
        uint32_t endMs = millis() + 25000;
        while (millis() < endMs) {
            while (gpsSerial->available()) {
                char c = (char)gpsSerial->read();
                if (c == '\r') continue;
                con.write(c);
            }
            delay(5);
        }
        while (gpsSerial->available()) gpsSerial->read();
        con.println("\n[GPSDIAG] Done.");
    } else if (cmd.startsWith("gpsraw")) {
        if (!gpsSerial) { con.println("[GPSRAW] gpsSerial not init"); return; }
        int sec = 30;
        if (cmd.length() > 7) sec = cmd.substring(7).toInt();
        if (sec < 1 || sec > 120) sec = 30;

        con.printf("[GPSRAW] Requesting raw NMEA dump for %d seconds from STM32...\n", sec);
        con.println("[GPSRAW] Watch for $GP/$GN/$GI NMEA sentences.");
        con.println("[GPSRAW] No sentences = GPS chip not powered or not initialized.");
        con.println("[GPSRAW] Press 'q' + Enter or Ctrl-C to abort early.\n");

        // Stop FSK if active (avoid corrupted output mix)
        if (sonde.active) {
            gpsSerial->println("rf fsk_stop");
            delay(300);
        }
        while (gpsSerial->available()) gpsSerial->read();

        // Ask STM32 to bridge raw GPS bytes to us
        char dumpCmd[32];
        snprintf(dumpCmd, sizeof(dumpCmd), "gps raw_dump %d", sec);
        gpsSerial->println(dumpCmd);

        // Read back: first response is ">> Ok", then raw NMEA bytes,
        // then ">> raw_dump_done" when finished
        uint32_t endMs = millis() + ((uint32_t)sec + 5) * 1000;
        int lineCount = 0;
        bool seenOk   = false;
        String rxLine = "";
        while (millis() < endMs) {
            while (gpsSerial->available()) {
                char c = (char)gpsSerial->read();
                if (c == '\n') {
                    rxLine.trim();
                    if (!seenOk && (rxLine.endsWith("Ok") || rxLine.startsWith("Ok"))) {
                        seenOk = true;   // swallow the ACK silently
                    } else if (rxLine.indexOf("raw_dump_done") >= 0) {
                        goto dump_done;
                    } else if (rxLine.length() > 0) {
                        con.println(rxLine);
                        lineCount++;
                    }
                    rxLine = "";
                } else if (c != '\r') {
                    rxLine += c;
                }
            }
            if (conAvailable()) {
                char esc = conRead();
                if (esc == 0x03 || esc == 'q') {
                    gpsSerial->write('\n');  // poke STM32 to abort
                    break;
                }
            }
            delay(5);
        }
        dump_done:
        con.printf("\n[GPSRAW] Done. %d NMEA lines received.\n", lineCount);
        if (lineCount == 0)
            con.println("[GPSRAW] Hint: try 'gpsdiag' to check GPS pin states and byte count.");
        else if (lineCount > 0 && lineCount < 5)
            con.println("[GPSRAW] Got some data. If no $GPRMC with valid fix, GPS has no satellite lock.");

        // Restore FSK if it was active
        if (sonde.active) {
            char atcmd[32];
            snprintf(atcmd, sizeof(atcmd), "rf fsk_start %.0f", sonde.freqMHz * 1e6f);
            s7xgRaw(atcmd, 3000);
        }
        lastGpsPoll = millis();
    } else if (cmd.startsWith("fskstart")) {
        float mhz = sonde.freqMHz;
        if (cmd.length() > 9) mhz = cmd.substring(9).toFloat();
        if (mhz < 137.0f || mhz > 525.0f) {
            con.println("[FSK] Frequency out of range (137–525 MHz)");
            return;
        }
        sonde.freqMHz = mhz;
        sonde.active  = true;
        sonde.hasFix  = false;
        // Send command to STM32 firmware (new S7XG firmware handles it)
        char atcmd[32];
        snprintf(atcmd, sizeof(atcmd), "rf fsk_start %.0f", mhz * 1e6f);
        s7xgRaw(atcmd, 3000);
        nvsSave();   // persist frequency
        con.printf("[FSK] Started at %.3f MHz\n", mhz);
        lastSondeDraw = 0;
    } else if (cmd == "fskstop") {
        sonde.active = false;
        s7xgRaw("rf fsk_stop", 2000);
        con.println("[FSK] Stopped");
        lastSondeDraw = 0;
    } else if (cmd.startsWith("txcarrier")) {
        float mhz = sonde.freqMHz;
        if (cmd.length() > 10) mhz = cmd.substring(10).toFloat();
        if (mhz < 137.0f || mhz > 525.0f) {
            con.println("[TX] Frequency out of range (137–525 MHz)");
            return;
        }
        sonde.freqMHz = mhz;
        sonde.active  = false;
        char atcmd[40];
        snprintf(atcmd, sizeof(atcmd), "rf tx_carrier %.0f", mhz * 1e6f);
        s7xgRaw(atcmd, 3000);
        con.printf("[TX] Carrier on %.4f MHz — use 'txstop' to stop\n", mhz);
    } else if (cmd == "txstop") {
        sonde.active = false;
        s7xgRaw("rf fsk_stop", 2000);
        con.println("[TX] Carrier stopped");
    } else if (cmd == "touchtest") {
        con.println("[TOUCH] Polling for 5 seconds — touch the screen...");
        uint32_t end = millis() + 5000;
        int count = 0;
        while (millis() < end) {
            if (watch->touched()) {
                int16_t tx, ty;
                watch->getTouch(tx, ty);
                con.printf("[TOUCH] x=%d y=%d\n", tx, ty);
                count++;
                delay(200);
            }
            delay(20);
        }
        con.printf("[TOUCH] %d events detected\n", count);
    } else if (cmd.length() > 0) {
        con.printf("[CMD] Unknown: '%s'  (type 'help')\n", cmd.c_str());
    }
}

static String serialBuf;
static String btBuf;

static void readSerial() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            serialBuf.trim();
            if (serialBuf.length() > 0) handleSerialCommand(serialBuf);
            serialBuf = "";
        } else {
            serialBuf += c;
        }
    }
    while (btSerial.available()) {
        char c = (char)btSerial.read();
        if (c == '\n' || c == '\r') {
            btBuf.trim();
            if (btBuf.length() > 0) handleSerialCommand(btBuf);
            btBuf = "";
        } else {
            btBuf += c;
        }
    }
}

// ─── Screen 1: FSK Control ──────────────────────────────────────────────────
// 6 frequency-adjust touch buttons (3 cols × 2 rows) + 1 big START/STOP button
struct FreqBtn { int x, y, w, h; float delta; const char *label; };
static const FreqBtn FREQ_BTNS[6] = {
    {  8, 62, 70, 40,  1.000f, "+1.0"  },
    { 86, 62, 70, 40,  0.100f, "+0.1"  },
    {164, 62, 70, 40,  0.010f, "+0.01" },
    {  8,106, 70, 40, -1.000f, "-1.0"  },
    { 86,106, 70, 40, -0.100f, "-0.1"  },
    {164,106, 70, 40, -0.010f, "-0.01" },
};
#define FSK_BTN_X   12
#define FSK_BTN_Y  155
#define FSK_BTN_W  216
#define FSK_BTN_H   52

static void drawFreqBtn(const FreqBtn &b) {
    tft->drawRoundRect(b.x, b.y, b.w, b.h, 5, C_BORDER);
    tft->setTextFont(2);
    int16_t tw = tft->textWidth(b.label, 2);
    tft->setTextColor(C_TIME, C_BG);
    tft->setCursor(b.x + (b.w - tw) / 2, b.y + 13);
    tft->print(b.label);
}

static void drawFreqScreen(bool full) {
    if (full) {
        tft->fillScreen(C_BG);
        // Title bar
        tft->fillRect(0, 0, 240, 22, 0x0008);    // very dark blue header
        tft->setTextFont(2);
        tft->setTextColor(C_ACCENT, 0x0008);
        tft->setCursor(60, 4);
        tft->print("FSK CONTROL");
        // Freq adjust buttons (static — only drawn on full redraw)
        for (auto &b : FREQ_BTNS) drawFreqBtn(b);
        tft->drawFastHLine(0, 150, 240, C_BORDER);
    }

    // ── Frequency value (changes with each tap) ───────────────────────────
    clearRect(0, 23, 240, 36);
    char buf[32];
    snprintf(buf, sizeof(buf), "%.3f MHz", sonde.freqMHz);
    tft->setTextFont(4);
    int16_t fw = tft->textWidth(buf, 4);
    tft->setTextColor(C_TIME, C_BG);
    tft->setCursor((240 - fw) / 2, 25);
    tft->print(buf);

    // ── START / STOP button ────────────────────────────────────────────────
    bool active = sonde.active;
    uint16_t btnFill = active ? 0xC800 : 0x03A0;  // dark red : dark green
    uint16_t btnBord = active ? TFT_RED : C_GPS_OK;
    tft->fillRoundRect(FSK_BTN_X, FSK_BTN_Y, FSK_BTN_W, FSK_BTN_H, 8, btnFill);
    tft->drawRoundRect(FSK_BTN_X, FSK_BTN_Y, FSK_BTN_W, FSK_BTN_H, 8, btnBord);
    tft->setTextFont(4);
    const char *btnTxt = active ? "STOP RX" : "START RX";
    int16_t lw = tft->textWidth(btnTxt, 4);
    tft->setTextColor(TFT_WHITE, btnFill);
    tft->setCursor((240 - lw) / 2, FSK_BTN_Y + 14);
    tft->print(btnTxt);

    // ── Status / RSSI line ─────────────────────────────────────────────────
    clearRect(0, 213, 240, 27);
    tft->setTextFont(1);
    if (active) {
        uint32_t ageSec = (millis() - sonde.lastFrame) / 1000;
        char sbuf[48];
        if (sonde.id[0])
            snprintf(sbuf, sizeof(sbuf), "%s  RSSI:%ddBm  %lus ago",
                     sonde.id, sonde.rssi, (unsigned long)ageSec);
        else
            snprintf(sbuf, sizeof(sbuf), "Searching...  RSSI:%ddBm", sonde.rssi);
        tft->setTextColor(sonde.id[0] ? C_SONDE : C_LABEL, C_BG);
        tft->setCursor(4, 217);
        tft->print(sbuf);
    } else {
        tft->setTextColor(C_LABEL, C_BG);
        tft->setCursor(4, 217);
        tft->print("Press START RX to begin receiving");
    }
}

static void handleTouchFreqScreen(int tx, int ty) {
    // Frequency adjustment buttons
    for (auto &b : FREQ_BTNS) {
        if (tx >= b.x && tx < b.x + b.w && ty >= b.y && ty < b.y + b.h) {
            sonde.freqMHz = roundf((sonde.freqMHz + b.delta) * 1000.0f) / 1000.0f;
            if (sonde.freqMHz < 137.0f) sonde.freqMHz = 137.0f;
            if (sonde.freqMHz > 525.0f) sonde.freqMHz = 525.0f;
            nvsSave();   // persist new frequency immediately
            drawFreqScreen(false);
            return;
        }
    }
    // START / STOP button
    if (tx >= FSK_BTN_X && tx < FSK_BTN_X + FSK_BTN_W &&
        ty >= FSK_BTN_Y && ty < FSK_BTN_Y + FSK_BTN_H) {
        if (sonde.active) {
            sonde.active = false;
            s7xgRaw("rf fsk_stop", 2000);
            con.println("[FSK] Stopped via touch");
        } else {
            sonde.active  = true;
            sonde.hasFix  = false;
            char atcmd[32];
            snprintf(atcmd, sizeof(atcmd), "rf fsk_start %.0f", sonde.freqMHz * 1e6f);
            s7xgRaw(atcmd, 3000);
            con.printf("[FSK] Started at %.3f MHz via touch\n", sonde.freqMHz);
            lastSondeDraw = 0;
        }
        drawFreqScreen(false);
    }
}

// ─── Screen 2: Sonde Detail + Compass ───────────────────────────────────────
// Compass centred at (cx,cy) with radius r, arrow pointing to bearing (°, 0=N CW)
static void drawCompass(int cx, int cy, int r, float bearing) {
    // Clear compass area
    tft->fillRect(cx - r - 4, cy - r - 4, 2 * (r + 4), 2 * (r + 4), C_BG);
    // Outer rings
    tft->drawCircle(cx, cy, r,     C_BORDER);
    tft->drawCircle(cx, cy, r - 1, 0x18E3);   // slightly lighter inner ring

    // Cardinal ticks + labels
    const struct { float ang; const char *lbl; uint16_t col; } cards[4] = {
        {   0.0f, "N", C_GPS_NO  },
        {  90.0f, "E", C_LABEL   },
        { 180.0f, "S", C_LABEL   },
        { 270.0f, "W", C_LABEL   },
    };
    for (auto &c : cards) {
        float rad = c.ang * DEG2RAD;
        float cs = sinf(rad), cc = cosf(rad);
        // Outer tick
        tft->drawLine(cx + (int)((r)   * cs), cy - (int)((r)   * cc),
                      cx + (int)((r-6) * cs), cy - (int)((r-6) * cc), c.col);
        // Label (font 1 = 6w×8h)
        tft->setTextFont(1);
        tft->setTextColor(c.col, C_BG);
        tft->setCursor(cx + (int)((r-14) * cs) - 3, cy - (int)((r-14) * cc) - 4);
        tft->print(c.lbl);
    }
    // Intercardinal small ticks
    for (int i = 0; i < 8; i++) {
        float rad = i * 45.0f * DEG2RAD;
        tft->drawLine(cx + (int)(r * sinf(rad)),   cy - (int)(r * cosf(rad)),
                      cx + (int)((r-4)*sinf(rad)), cy - (int)((r-4)*cosf(rad)), C_BORDER);
    }

    // Bearing needle: filled triangle (tip toward bearing, tail opposite)
    float brad = bearing * DEG2RAD;
    int   nlen = r - 16;  // needle length from centre
    int   tail = 14;      // tail length from centre
    int   hw   = 6;       // half-width at base

    int tipX = cx + (int)(nlen * sinf(brad));
    int tipY = cy - (int)(nlen * cosf(brad));
    int baseX = cx - (int)(tail * sinf(brad));
    int baseY = cy + (int)(tail * cosf(brad));
    // Perpendicular wings at base
    int w1x = baseX + (int)(hw * cosf(brad));
    int w1y = baseY + (int)(hw * sinf(brad));
    int w2x = baseX - (int)(hw * cosf(brad));
    int w2y = baseY - (int)(hw * sinf(brad));

    tft->fillTriangle(tipX, tipY, w1x, w1y, w2x, w2y, C_ACCENT);   // cyan needle
    tft->fillTriangle(baseX - (int)(tail*0.5f*sinf(brad)), baseY + (int)(tail*0.5f*cosf(brad)),
                      w1x, w1y, w2x, w2y, C_LABEL);                 // grey tail

    // Centre dot
    tft->fillCircle(cx, cy, 4, TFT_WHITE);
    tft->fillCircle(cx, cy, 2, C_BG);
}

static void drawSondeScreen(bool full) {
    if (full) tft->fillScreen(C_BG);

    char buf[56];

    // ── Header bar ────────────────────────────────────────────────────────────
    if (full) {
        tft->fillRect(0, 0, 240, 13, 0x0008);
    }
    tft->setTextFont(1);
    clearRect(0, 0, 178, 13);
    tft->setTextColor(TFT_WHITE, 0x0008);
    if (sonde.id[0])
        snprintf(buf, sizeof(buf), "SONDE: %s", sonde.id);
    else if (sonde.active)
        snprintf(buf, sizeof(buf), "SONDE: searching...");
    else
        snprintf(buf, sizeof(buf), "SONDE: RX inactive");
    tft->setCursor(3, 3);
    tft->print(buf);

    clearRect(178, 0, 62, 13);
    if (sonde.active) {
        snprintf(buf, sizeof(buf), "%ddBm", sonde.rssi);
        int16_t rw = tft->textWidth(buf, 1);
        tft->setTextColor(C_LABEL, 0x0008);
        tft->setCursor(237 - rw, 3);
        tft->print(buf);
    }

    tft->drawFastHLine(0, 13, 240, C_BORDER);

    static bool sondeHadFix = false;
    bool validPos = sondeHasValidPos();

    if (!validPos) {
        if (full || sondeHadFix) {
            clearRect(0, 15, 240, 225);
            tft->setTextFont(2);
            tft->setTextColor(C_LABEL, C_BG);
            tft->setCursor(4, 22);
            tft->print(sonde.active ? "Waiting for sonde GPS fix..." : "Start RX on screen 1");
            tft->setCursor(4, 40);
            snprintf(buf, sizeof(buf), "Freq: %.3f MHz", sonde.freqMHz);
            tft->setTextColor(C_ACCENT, C_BG);
            tft->print(buf);
            // Compass placeholder
            tft->drawFastHLine(0, 108, 240, C_BORDER);
            tft->drawCircle(120, 174, 58, C_BORDER);
            tft->setTextFont(2);
            tft->setTextColor(C_LABEL, C_BG);
            int16_t nw = tft->textWidth("No fix", 2);
            tft->setCursor(120 - nw/2, 170);
            tft->print("No fix");
        }
        sondeHadFix = false;
        return;
    }

    // Clear stale "Waiting..." text when fix first acquired
    if (!sondeHadFix || full) {
        clearRect(0, 15, 240, 225);
        sondeHadFix = true;
    }

    // ── Data rows (font 1 = 8px line height → 11px with gap) ─────────────────
    int y = 15;
    // Recompute bearing / dist / elev
    float horizKm = haversineKm(state.lat, state.lon, sonde.lat, sonde.lon);
    float bear    = bearingDeg(state.lat, state.lon, sonde.lat, sonde.lon);
    float elev    = elevationDeg(horizKm, sonde.alt);
    float slant   = sqrtf(horizKm * horizKm + (sonde.alt / 1000.0f) * (sonde.alt / 1000.0f));
    sonde.bearing   = bear;
    sonde.elevation = elev;
    sonde.distKm    = slant;

    clearRect(0, y, 240, 95);

    tft->setTextFont(1);

    // Lat
    snprintf(buf, sizeof(buf), "Lat: %.5f %c",
             sonde.lat  >= 0 ? sonde.lat  : -sonde.lat,  sonde.lat  >= 0 ? 'N' : 'S');
    tft->setTextColor(C_GPS_OK, C_BG); tft->setCursor(3, y); tft->print(buf); y += 11;

    // Lon
    snprintf(buf, sizeof(buf), "Lon: %.5f %c",
             sonde.lon >= 0 ? sonde.lon : -sonde.lon, sonde.lon >= 0 ? 'E' : 'W');
    tft->setTextColor(C_GPS_OK, C_BG); tft->setCursor(3, y); tft->print(buf); y += 11;

    // Alt + sats + freq
    snprintf(buf, sizeof(buf), "Alt: %.0fm   Sv: %d   %.3f MHz",
             sonde.alt, sonde.sats, sonde.freqMHz);
    tft->setTextColor(C_SONDE, C_BG); tft->setCursor(3, y); tft->print(buf); y += 11;

    // Distance + bearing  (WHITE = most important)
    snprintf(buf, sizeof(buf), "Dist: %.1f km   Brg: %.0f\xB0 %s",
             slant, bear, bearingArrow(bear));
    tft->setTextColor(TFT_WHITE, C_BG); tft->setCursor(3, y); tft->print(buf); y += 11;

    // Elevation + RSSI
    snprintf(buf, sizeof(buf), "Elev: %.1f\xB0   RSSI: %d dBm",
             elev, sonde.rssi);
    tft->setTextColor(C_ACCENT, C_BG); tft->setCursor(3, y); tft->print(buf); y += 11;

    // Watch GPS fix status (relevant for bearing accuracy)
    if (state.hasFix) {
        snprintf(buf, sizeof(buf), "Watch: %.4f%c %.4f%c",
                 state.lat >= 0 ? state.lat : -state.lat, state.lat >= 0 ? 'N' : 'S',
                 state.lon >= 0 ? state.lon : -state.lon, state.lon >= 0 ? 'E' : 'W');
        tft->setTextColor(C_LABEL, C_BG);
    } else {
        snprintf(buf, sizeof(buf), "Watch GPS: no fix (bearing may be wrong)");
        tft->setTextColor(C_GPS_NO, C_BG);
    }
    tft->setCursor(3, y); tft->print(buf); y += 11;

    tft->drawFastHLine(0, y + 1, 240, C_BORDER);

    // ── Compass ───────────────────────────────────────────────────────────────
    int compassY = y + 4;
    int remaining = 240 - compassY;
    int cr = min(remaining / 2 - 6, 68);
    int cx = 120, cy2 = compassY + remaining / 2;
    drawCompass(cx, cy2, cr, bear);

    // Elevation wedge: small arc on compass circle indicating elevation angle
    // Draw as a short line from centre upward scaled by elevation
    {
        float elevRad = elev * DEG2RAD;
        int elevLen = (int)(cr * sinf(elevRad));  // projection of elevation
        // Draw elevation indicator as colored arc segment text
        tft->setTextFont(1);
        tft->setTextColor(C_SONDE, C_BG);
        snprintf(buf, sizeof(buf), "^%.0f\xB0", elev);
        tft->setCursor(cx + cr + 5, cy2 - 4);
        tft->print(buf);
    }
}

// ─── Screen 3: Landing predictor ─────────────────────────────────────────────
static void drawLandingScreen(bool full) {
    if (full) tft->fillScreen(C_BG);

    char buf[64];
    uint32_t C_ETA    = TFT_YELLOW;
    uint32_t C_RATE   = TFT_ORANGE;
    uint32_t C_ALT    = TFT_GREEN;
    uint32_t C_DIST   = TFT_CYAN;

    // ── Title bar ─────────────────────────────────────────────────────────────
    if (full) {
        tft->drawFastHLine(0, 20, 240, C_BORDER);
    }
    tft->setTextFont(2);
    tft->setCursor(4, 3);
    if (sonde.id[0]) {
        snprintf(buf, sizeof(buf), "LAND  %s  %ddBm", sonde.id, sonde.rssi);
    } else {
        snprintf(buf, sizeof(buf), "LANDING PREDICTOR");
    }
    tft->setTextColor(C_LABEL, C_BG);
    tft->print(buf);
    tft->fillRect(tft->getCursorX(), 3, 240 - tft->getCursorX(), 16, C_BG);

    static bool landingHadFix = false;
    bool validPos = sondeHasValidPos();

    if (!validPos) {
        if (full || landingHadFix) {
            clearRect(0, 22, 240, 218);
            tft->setTextFont(2);
            tft->setTextColor(C_GPS_NO, C_BG);
            tft->setCursor(20, 110);
            tft->print(sonde.active ? "Waiting for sonde GPS fix..." : "Start RX on screen 1");
        }
        landingHadFix = false;
        return;
    }

    // Clear stale "Waiting..." text when fix first acquired
    if (!landingHadFix || full) {
        clearRect(0, 22, 240, 218);
        landingHadFix = true;
    }

    // ── Distance (huge font 7 = 7-segment style, digits+dot only) ────────────
    // font 7 glyphs are 48 px tall; we print the number, then unit in font 4
    int y = 28;

    // Distance label
    tft->setTextFont(1);
    tft->setTextColor(C_LABEL, C_BG);
    tft->setCursor(4, y); tft->print("DISTANCE"); y += 11;

    // Choose precision
    char distNum[16];
    if (sonde.distKm >= 100.0f)
        snprintf(distNum, sizeof(distNum), "%.0f", sonde.distKm);
    else if (sonde.distKm >= 10.0f)
        snprintf(distNum, sizeof(distNum), "%.1f", sonde.distKm);
    else
        snprintf(distNum, sizeof(distNum), "%.2f", sonde.distKm);

    tft->setTextFont(7);  // huge 7-segment font (digits + '.')
    tft->setTextColor(C_DIST, C_BG);
    int16_t numW = tft->textWidth(distNum, 7);
    tft->setCursor(4, y);
    tft->print(distNum);
    // Erase old digits to the right (width may shrink)
    tft->fillRect(4 + numW, y, 240 - 4 - numW, 48, C_BG);

    // Unit next to number in font 4
    tft->setTextFont(4);
    tft->setTextColor(C_DIST, C_BG);
    tft->setCursor(4 + numW + 4, y + 20);
    tft->print("km");
    y += 52;

    tft->drawFastHLine(0, y, 240, C_BORDER); y += 4;

    // ── Altitude ─────────────────────────────────────────────────────────────
    tft->setTextFont(1);
    tft->setTextColor(C_LABEL, C_BG);
    tft->setCursor(4, y); tft->print("ALTITUDE"); y += 11;

    tft->setTextFont(6);  // font 6 = 48px, full charset
    tft->setTextColor(C_ALT, C_BG);
    snprintf(buf, sizeof(buf), "%.0f m", sonde.alt);
    tft->setCursor(4, y);
    tft->print(buf);
    tft->fillRect(4 + tft->textWidth(buf, 6), y, 240 - 4 - tft->textWidth(buf, 6), 48, C_BG);
    y += 52;

    tft->drawFastHLine(0, y, 240, C_BORDER); y += 4;

    // ── Descent rate & ETA ───────────────────────────────────────────────────
    // Terrain altitude: use 0 (GPS library doesn't expose watch altitude).
    // A future improvement could read it from an external NMEA source.
    const float terrainAlt = 0.0f;

    tft->setTextFont(2);
    if (sonde.descentRate > 0.1f) {
        snprintf(buf, sizeof(buf), "Descent: %.1f m/s", sonde.descentRate);
        tft->setTextColor(C_RATE, C_BG);
        tft->setCursor(4, y); tft->print(buf);
        tft->fillRect(4 + tft->textWidth(buf, 2), y, 240, 16, C_BG);
        y += 18;

        float aboveGround = sonde.alt - terrainAlt;
        if (aboveGround > 0.0f) {
            float etaSec = aboveGround / sonde.descentRate;
            int   etaMin = (int)(etaSec / 60.0f);
            int   etaSc  = (int)(etaSec) % 60;
            tft->setTextFont(4);
            tft->setTextColor(C_ETA, C_BG);
            if (etaMin < 60) {
                snprintf(buf, sizeof(buf), "ETA %d:%02d", etaMin, etaSc);
            } else {
                snprintf(buf, sizeof(buf), "ETA >1h");
            }
            tft->setCursor(4, y);
            tft->print(buf);
            tft->fillRect(4 + tft->textWidth(buf, 4), y, 240, 28, C_BG);
            y += 30;
        }
    } else if (sonde.descentRate <= -0.1f) {
        // Ascending
        snprintf(buf, sizeof(buf), "Climbing: %.1f m/s", -sonde.descentRate);
        tft->setTextColor(C_GPS_OK, C_BG);
        tft->setCursor(4, y); tft->print(buf);
        tft->fillRect(4 + tft->textWidth(buf, 2), y, 240, 16, C_BG);
        y += 18;
        snprintf(buf, sizeof(buf), "ETA: still ascending");
        tft->setTextColor(C_LABEL, C_BG);
        tft->setCursor(4, y); tft->print(buf);
        tft->fillRect(4 + tft->textWidth(buf, 2), y, 240, 16, C_BG);
        y += 18;
    } else {
        // Too few samples yet
        snprintf(buf, sizeof(buf), "Descent: measuring...");
        tft->setTextColor(C_LABEL, C_BG);
        tft->setCursor(4, y); tft->print(buf);
        tft->fillRect(4 + tft->textWidth(buf, 2), y, 240, 16, C_BG);
        y += 18;
    }

    // ── Sonde sats + age footer ───────────────────────────────────────────────
    if (y < 230) {
        uint32_t ageSec = (millis() - sonde.lastFrame) / 1000;
        snprintf(buf, sizeof(buf), "Sats:%d  Age:%lus", sonde.sats, (unsigned long)ageSec);
        tft->setTextFont(1);
        tft->setTextColor(C_LABEL, C_BG);
        tft->setCursor(4, 230);
        tft->print(buf);
        tft->fillRect(4 + tft->textWidth(buf, 1), 230, 240, 10, C_BG);
    }
}

// ─── Screen 4: Settings ───────────────────────────────────────────────────────
// 4 brightness buttons + "Back" button.  Accessible via long crown press.
struct BrightBtn { int x, y, w, h; uint8_t level; const char *label; };
static const BrightBtn BRIGHT_BTNS[4] = {
    {  8, 60, 50, 44,  64, "25%"  },
    { 66, 60, 50, 44, 128, "50%"  },
    {124, 60, 50, 44, 192, "75%"  },
    {182, 60, 50, 44, 255, "MAX"  },
};
#define BACK_BTN_X  60
#define BACK_BTN_Y 180
#define BACK_BTN_W 120
#define BACK_BTN_H  44

static void drawSettingsScreen(bool full) {
    if (full) tft->fillScreen(C_BG);

    // Title
    tft->setTextFont(4);
    tft->setTextColor(TFT_WHITE, C_BG);
    int16_t tw = tft->textWidth("SETTINGS", 4);
    tft->setCursor((240 - tw) / 2, 10);
    tft->print("SETTINGS");
    tft->drawFastHLine(0, 40, 240, C_BORDER);

    // Brightness label
    tft->setTextFont(2);
    tft->setTextColor(C_LABEL, C_BG);
    tft->setCursor(4, 46);
    tft->print("BRIGHTNESS");

    // 4 level buttons
    for (auto &b : BRIGHT_BTNS) {
        bool active = (brightness == b.level);
        uint32_t fill  = active ? C_ACCENT   : C_BG;
        uint32_t bord  = active ? TFT_WHITE  : C_BORDER;
        uint32_t tcol  = active ? TFT_BLACK  : C_LABEL;
        tft->fillRoundRect(b.x, b.y, b.w, b.h, 6, fill);
        tft->drawRoundRect(b.x, b.y, b.w, b.h, 6, bord);
        tft->setTextFont(2);
        int16_t lw = tft->textWidth(b.label, 2);
        tft->setTextColor(tcol, fill);
        tft->setCursor(b.x + (b.w - lw) / 2, b.y + 14);
        tft->print(b.label);
    }

    // Current brightness bar (visual indicator below buttons)
    int barW = (int)(brightness / 255.0f * 220);
    tft->fillRect(10, 112, 220, 10, C_BORDER);
    tft->fillRect(10, 112, barW, 10,  C_ACCENT);
    tft->drawRect(10,  112, 220, 10, C_LABEL);

    char bval[16];
    snprintf(bval, sizeof(bval), "%d / 255", brightness);
    tft->setTextFont(1);
    tft->setTextColor(C_LABEL, C_BG);
    int16_t vw = tft->textWidth(bval, 1);
    tft->setCursor((240 - vw) / 2, 128);
    tft->print(bval);
    tft->fillRect((240 - vw) / 2 + vw, 128, 240, 8, C_BG);

    // Divider
    tft->drawFastHLine(0, 145, 240, C_BORDER);

    // Back button
    tft->fillRoundRect(BACK_BTN_X, BACK_BTN_Y, BACK_BTN_W, BACK_BTN_H, 8, C_BG);
    tft->drawRoundRect(BACK_BTN_X, BACK_BTN_Y, BACK_BTN_W, BACK_BTN_H, 8, C_LABEL);
    tft->setTextFont(4);
    int16_t bw = tft->textWidth("Back", 4);
    tft->setTextColor(TFT_WHITE, C_BG);
    tft->setCursor(BACK_BTN_X + (BACK_BTN_W - bw) / 2, BACK_BTN_Y + 9);
    tft->print("Back");
}

static void handleTouchSettingsScreen(int tx, int ty) {
    for (auto &b : BRIGHT_BTNS) {
        if (tx >= b.x && tx < b.x + b.w && ty >= b.y && ty < b.y + b.h) {
            brightness = b.level;
            applyBrightness();
            nvsSave();
            drawSettingsScreen(false);
            con.printf("[SETTINGS] Brightness → %d\n", brightness);
            return;
        }
    }
    if (tx >= BACK_BTN_X && tx < BACK_BTN_X + BACK_BTN_W &&
        ty >= BACK_BTN_Y && ty < BACK_BTN_Y + BACK_BTN_H) {
        switchScreen(0);
    }
}

// ─── Screen switcher ─────────────────────────────────────────────────────────
static void switchScreen(uint8_t screen) {
    currentScreen = screen;
    switch (screen) {
        case 0:
            drawStaticLayout();
            updateTimeSection();
            updateGpsSection();
            updateSondeSection();
            updateBattSection();
            break;
        case 1:
            drawFreqScreen(true);
            break;
        case 2:
            drawSondeScreen(true);
            break;
        case 3:
            drawLandingScreen(true);
            break;
        case 4:
            drawSettingsScreen(true);
            break;
    }
    con.printf("[UI] Screen %d\n", screen);
}

// ─── setup / loop ─────────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    btSerial.begin("T-Watch");   // Bluetooth SPP name
    con.a = &Serial;
    con.b = &btSerial;
    delay(200);
    con.println("\n\n===== T-Watch 2019 Starting =====");

    watch = TTGOClass::getWatch();
    watch->begin();

    tft   = watch->tft;
    power = watch->power;
    rtc   = watch->rtc;

    // Load persisted frequency, sonde ID and last coordinates
    nvsLoad();
    con.printf("[NVS] freq=%.3f MHz  id='%s'  lat=%.4f lon=%.4f alt=%.0fm\n",
                  sonde.freqMHz, sonde.id, sonde.lat, sonde.lon, sonde.alt);

    // Backlight on (128 / 255)
    watch->openBL();
    applyBrightness();

    con.println("[HW] Display, power, RTC initialised");

    // Set a sane default time if RTC is not set (year 0 = uninitialised)
    RTC_Date d = rtc->getDateTime();
    if (d.year < 2020) {
        rtc->setDateTime(2025, 1, 1, 0, 0, 0);
        con.println("[RTC] Set to default 2025-01-01 00:00:00");
    } else {
        con.printf("[RTC] Time: %04d-%02d-%02d %02d:%02d:%02d\n",
                      d.year, d.month, d.day, d.hour, d.minute, d.second);
    }

    // Draw initial display
    drawStaticLayout();
    updateTimeSection();

    // Battery initial read
    state.battVoltage = power->getBattVoltage() / 1000.0f;
    updateBattSection();
    updateSondeSection();

    // Splash message while S7XG initialises
    tft->setTextFont(2);
    tft->setTextColor(C_ACCENT, C_BG);
    tft->setCursor(4, Y_GPS_TOP + 10);
    tft->print("Initialising S7XG...");

    // Init S7XG
    state.s7xgDetected = initS7XG();
    if (!state.s7xgDetected) {
        tft->setTextColor(C_GPS_NO, C_BG);
        tft->setCursor(4, Y_GPS_TOP + 10);
        tft->print("S7XG NOT FOUND      ");
        con.println("[S7XG] Not found – GPS unavailable. Check wiring.");
    }

    updateGpsSection();

    con.println("[READY] Serial terminal active. Type 'help' for commands.");
    printSerialStatus();

    // ── Button (AXP202 PEK) interrupt for screen cycling ─────────────────────
    pinMode(AXP202_INT_PIN, INPUT_PULLUP);
    attachInterrupt(AXP202_INT_PIN, btnISR, FALLING);
    watch->power->enableIRQ(AXP202_PEK_SHORTPRESS_IRQ | AXP202_PEK_LONGPRESS_IRQ, true);
    watch->power->clearIRQ();

    // ── Touch (already initialised by watch->begin(); just wake it up) ────────
    watch->touchToMonitor();
    con.printf("[TOUCH] FocalTech probe: %d touch point(s) at boot\n",
                  watch->touch->getTouched());
}

void loop() {
    uint32_t now = millis();

    // ── Serial terminal ──────────────────────────────────────────────────────
    readSerial();

    // ── Unsolicited S7XG data (rs41_rx frames) ──────────────────────────────
    if (sonde.active) pollS7XGUnsolicited();

    // ── Button: short press = cycle screens 0-3; long press = settings ──────
    if (btnPressedFlag) {
        btnPressedFlag = false;
        watch->power->readIRQ();
        if (watch->power->isPEKLongtPressIRQ()) {
            // Long press: toggle settings screen
            switchScreen(currentScreen == 4 ? 0 : 4);
        } else if (watch->power->isPEKShortPressIRQ()) {
            // Short press: cycle main screens (skip settings)
            if (currentScreen == 4) {
                switchScreen(0);
            } else {
                switchScreen((currentScreen + 1) % 4);
            }
        }
        watch->power->clearIRQ();
    }

    // ── Touch input (screen-specific) ────────────────────────────────────────
    static uint32_t lastTouch = 0;
    if ((now - lastTouch) > 300 && watch->touched()) {
        int16_t tx, ty;
        watch->getTouch(tx, ty);
        lastTouch = now;
        if (currentScreen == 1) handleTouchFreqScreen((int)tx, (int)ty);
        if (currentScreen == 4) handleTouchSettingsScreen((int)tx, (int)ty);
    }

    // ── Screen 0 periodic updates ─────────────────────────────────────────────
    if (currentScreen == 0) {
        if (now - lastTimeDraw >= 1000) {
            lastTimeDraw = now;
            updateTimeSection();
        }
        if (now - lastBattPoll >= 30000) {
            lastBattPoll = now;
            updateBattSection();
        }
        if (now - lastSondeDraw >= 2000) {
            lastSondeDraw = now;
            updateSondeSection();
        }
    }

    // ── GPS poll (runs regardless of screen) ──────────────────────────────────
    uint32_t gpsPeriod = sonde.active ? 30000 : 10000;
    if (state.s7xgDetected && (now - lastGpsPoll >= gpsPeriod)) {
        lastGpsPoll = now;
        pollGPS();
        // NMEA poll for sats/time (only when sonde RX inactive, every other cycle)
        static uint32_t lastNmeaPoll = 0;
        if (!sonde.active && (now - lastNmeaPoll >= 15000)) {
            lastNmeaPoll = now;
            pollGpsNmea();
        }
        if (currentScreen == 0) updateGpsSection();
    }

    // ── Screen 1 status refresh (RSSI / age) ─────────────────────────────────
    if (currentScreen == 1 && (now - lastSondeDraw >= 2000)) {
        lastSondeDraw = now;
        drawFreqScreen(false);
    }

    // ── Screen 2 sonde data refresh ───────────────────────────────────────────
    if (currentScreen == 2 && (now - lastSondeDraw >= 2000)) {
        lastSondeDraw = now;
        drawSondeScreen(false);
    }

    // ── Screen 3 landing predictor refresh ────────────────────────────────────
    if (currentScreen == 3 && (now - lastSondeDraw >= 2000)) {
        lastSondeDraw = now;
        drawLandingScreen(false);
    }

    // ── Periodic serial status dump (every 60 seconds) ───────────────────────
    if (now - lastSerialOut >= 60000) {
        lastSerialOut = now;
        printSerialStatus();
    }

    delay(10);
}
