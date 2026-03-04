// =============================================================================
// S78G Custom Firmware — STM32L073 inside Acsip S78G module
// =============================================================================
// Replaces the stock Acsip firmware.  Implements:
//  • GPS passthrough from Sony CXD5603GF (Acsip-protocol compatible)
//  • SX1278 FSK receive for RS41 radiosondes at 400–406 MHz
//  • AT command interface matching the Acsip subset used by the ESP32 firmware
//
// Flash via SWD (ST-LINK): SWDIO=PA13, SWCLK=PA14, NRST=pin4 on S78G PCB.
//
// PIN ASSIGNMENTS (verified from LilyGO T-Impulse S78G Factory firmware):
//   SX1278 via SPI2 : CS=PB12, SCK=PB13, MISO=PB14, MOSI=PB15
//                     DIO0=PB11 (PayloadReady), RESET=PB10
//   Host UART→ESP32 : USART1  PA9=TX, PA10=RX  @ 115200 baud
//   GPS UART→Sony   : LPUART1 PC10=TX, PC11=RX @ 115200 baud
//   GPS power       : PA3 active-HIGH (chip power)
//   GPS 1.8V domain : PB0 active-HIGH
//   GPS level-shift : PC6 active-HIGH
//   GPS reset       : PB2 active-LOW
// =============================================================================

#include <Arduino.h>
#include <SPI.h>
#include <TinyGPS++.h>

// ─── Clock override ───────────────────────────────────────────────────────────
// The acsip_s76s variant's SystemClock_Config() requires an external HSE crystal
// which does NOT exist on the S76G/S78G module (it uses internal oscillators only).
// Override to use HSI16 (16 MHz internal) — no external crystal required.
extern "C" void SystemClock_Config(void) {
    RCC_OscInitTypeDef osc = {};
    RCC_ClkInitTypeDef clk = {};

    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState       = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState   = RCC_PLL_NONE;
    HAL_RCC_OscConfig(&osc);

    clk.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK
                       | RCC_CLOCKTYPE_PCLK1  | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_HSI;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_0);
}

// ─── Configurable pin defines ─────────────────────────────────────────────────
#define SX1278_CS       PB12
#define SX1278_SCK      PB13
#define SX1278_MISO     PB14
#define SX1278_MOSI     PB15
#define SX1278_DIO0     PB11   // PayloadReady interrupt (active HIGH)
#define SX1278_RESET    PB10

#define GPS_LEVEL_SHIFT PC6    // 3.3 V → 1.8 V level-shifter enable, active HIGH
#define GPS_POWER       PA3    // GPS chip power enable, active HIGH
#define GPS_1V8_POWER   PB0    // 1.8 V power domain enable, active HIGH
// GPS_RESET = PB2 (active LOW) — not in acsip_s76s pin map, use HAL GPIO directly

// ─── Serial port objects ──────────────────────────────────────────────────────
// USART1 (PA9=TX, PA10=RX) is the host UART to ESP32 — confirmed by S76S variant.
// PC10/PC11 (LPUART1) is the GPS UART to Sony CXD5603GF inside the S78G SiP.
HardwareSerial HostSerial(PA10, PA9);   // RX=PA10, TX=PA9  (USART1) → ESP32
HardwareSerial GpsSerial(PC11, PC10);   // RX=PC11, TX=PC10 (LPUART1) → Sony GPS

SPIClass Spi2(SX1278_MOSI, SX1278_MISO, SX1278_SCK);  // SPI2 for SX1278

TinyGPSPlus gps;

// ─── SX1278 register addresses ───────────────────────────────────────────────
#define REG_PA_CONFIG       0x09
#define REG_FIFO            0x00
#define REG_OP_MODE         0x01
#define REG_BITRATE_MSB     0x02
#define REG_BITRATE_LSB     0x03
#define REG_FDEV_MSB        0x04
#define REG_FDEV_LSB        0x05
#define REG_FRF_MSB         0x06
#define REG_FRF_MID         0x07
#define REG_FRF_LSB         0x08
#define REG_RX_BW           0x12
#define REG_AFC_BW          0x13
#define REG_AFC_CTRL        0x1B
#define REG_PREAMBLE_DETECT 0x1F
#define REG_RSSI_VALUE      0x11
#define REG_LNA             0x0C
#define REG_RX_CONFIG       0x0D
#define REG_SYNC_CONFIG     0x27
#define REG_SYNC_VALUE_1    0x28   // through 0x2F (8 bytes)
#define REG_PKT_CONFIG1     0x30
#define REG_PKT_CONFIG2     0x31
#define REG_PAYLOAD_LEN     0x32
#define REG_FIFO_THRESH     0x35   // was wrongly 0x3D (which is RegLowBat)
#define REG_IRQ_FLAGS1      0x3E
#define REG_IRQ_FLAGS2      0x3F
#define REG_VERSION         0x42

// RegOpMode values (FSK, no LoRa)
#define FSK_SLEEP           0x00
#define FSK_STANDBY         0x01
#define FSK_TX              0x03
#define FSK_RX_CONTINUOUS   0x05

// IRQ flags 2 (RegIrqFlags2 = 0x3F)
#define IRQ2_FIFO_FULL      0x80
#define IRQ2_FIFO_EMPTY     0x40
#define IRQ2_FIFO_LEVEL     0x20   // FIFO >= threshold
#define IRQ2_FIFO_OVERRUN   0x10
#define IRQ2_PKT_SENT       0x08
#define IRQ2_PAYLOAD_READY  0x04
#define IRQ2_CRC_OK         0x02

// RS41 frame constants
// The SX1278 assembles received bits MSB-first, but RS41 transmits LSB-first.
// This means every byte in the FIFO is bit-reversed relative to the logical value.
// The sync word in the register must therefore be bit-reversed too.
// Logical sync: 10 B6 CA 11 22 96 12 F8
// Bit-reversed: 08 6D 53 88 44 69 48 1F  ← what SX1278 sync detector sees
static const uint8_t RS41_SYNC[8] = {0x08, 0x6D, 0x53, 0x88, 0x44, 0x69, 0x48, 0x1F};
#define RS41_PAYLOAD_LEN    312    // bytes after the 8-byte sync word

// XOR descramble mask (64-byte repeating LFSR).
// Applied starting at frame byte 0 (i.e. mask[0] corresponds to the first
// sync byte). The SX1278 consumes the 8 sync bytes, so received payload byte i
// must be XOR'd with mask[(i+8) & 63]. This is handled on the ESP32 side.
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

// Byte bit-reversal lookup table — undoes the LSB-first / MSB-first mismatch.
static const uint8_t BITREV[256] = {
    0x00,0x80,0x40,0xC0,0x20,0xA0,0x60,0xE0,0x10,0x90,0x50,0xD0,0x30,0xB0,0x70,0xF0,
    0x08,0x88,0x48,0xC8,0x28,0xA8,0x68,0xE8,0x18,0x98,0x58,0xD8,0x38,0xB8,0x78,0xF8,
    0x04,0x84,0x44,0xC4,0x24,0xA4,0x64,0xE4,0x14,0x94,0x54,0xD4,0x34,0xB4,0x74,0xF4,
    0x0C,0x8C,0x4C,0xCC,0x2C,0xAC,0x6C,0xEC,0x1C,0x9C,0x5C,0xDC,0x3C,0xBC,0x7C,0xFC,
    0x02,0x82,0x42,0xC2,0x22,0xA2,0x62,0xE2,0x12,0x92,0x52,0xD2,0x32,0xB2,0x72,0xF2,
    0x0A,0x8A,0x4A,0xCA,0x2A,0xAA,0x6A,0xEA,0x1A,0x9A,0x5A,0xDA,0x3A,0xBA,0x7A,0xFA,
    0x06,0x86,0x46,0xC6,0x26,0xA6,0x66,0xE6,0x16,0x96,0x56,0xD6,0x36,0xB6,0x76,0xF6,
    0x0E,0x8E,0x4E,0xCE,0x2E,0xAE,0x6E,0xEE,0x1E,0x9E,0x5E,0xDE,0x3E,0xBE,0x7E,0xFE,
    0x01,0x81,0x41,0xC1,0x21,0xA1,0x61,0xE1,0x11,0x91,0x51,0xD1,0x31,0xB1,0x71,0xF1,
    0x09,0x89,0x49,0xC9,0x29,0xA9,0x69,0xE9,0x19,0x99,0x59,0xD9,0x39,0xB9,0x79,0xF9,
    0x05,0x85,0x45,0xC5,0x25,0xA5,0x65,0xE5,0x15,0x95,0x55,0xD5,0x35,0xB5,0x75,0xF5,
    0x0D,0x8D,0x4D,0xCD,0x2D,0xAD,0x6D,0xED,0x1D,0x9D,0x5D,0xDD,0x3D,0xBD,0x7D,0xFD,
    0x03,0x83,0x43,0xC3,0x23,0xA3,0x63,0xE3,0x13,0x93,0x53,0xD3,0x33,0xB3,0x73,0xF3,
    0x0B,0x8B,0x4B,0xCB,0x2B,0xAB,0x6B,0xEB,0x1B,0x9B,0x5B,0xDB,0x3B,0xBB,0x7B,0xFB,
    0x07,0x87,0x47,0xC7,0x27,0xA7,0x67,0xE7,0x17,0x97,0x57,0xD7,0x37,0xB7,0x77,0xF7,
    0x0F,0x8F,0x4F,0xCF,0x2F,0xAF,0x6F,0xEF,0x1F,0x9F,0x5F,0xDF,0x3F,0xBF,0x7F,0xFF
};

// ─── SPI helpers ──────────────────────────────────────────────────────────────
static inline uint8_t spiRead(uint8_t reg) {
    digitalWrite(SX1278_CS, LOW);
    Spi2.transfer(reg & 0x7F);          // MSB=0: read
    uint8_t val = Spi2.transfer(0x00);
    digitalWrite(SX1278_CS, HIGH);
    return val;
}

static inline void spiWrite(uint8_t reg, uint8_t val) {
    digitalWrite(SX1278_CS, LOW);
    Spi2.transfer(reg | 0x80);          // MSB=1: write
    Spi2.transfer(val);
    digitalWrite(SX1278_CS, HIGH);
}

// Burst-read n bytes from FIFO into buf
static void spiBurstFifo(uint8_t *buf, uint16_t n) {
    digitalWrite(SX1278_CS, LOW);
    Spi2.transfer(REG_FIFO & 0x7F);
    for (uint16_t i = 0; i < n; i++) buf[i] = Spi2.transfer(0x00);
    digitalWrite(SX1278_CS, HIGH);
}

// ─── SX1278 driver ────────────────────────────────────────────────────────────
static void sx1278Reset() {
    pinMode(SX1278_RESET, OUTPUT);
    digitalWrite(SX1278_RESET, LOW);
    delay(1);
    digitalWrite(SX1278_RESET, HIGH);
    delay(6);   // datasheet: 5 ms after reset
}

static bool sx1278CheckVersion() {
    uint8_t ver = spiRead(REG_VERSION);
    return (ver == 0x12);   // SX1276/77/78/79 all report 0x12
}

// Calculate RegRxBw value for target bandwidth in kHz.
// Returns 0xFF if no match (caller uses a safe default).
static uint8_t rxBwReg(float targetKHz) {
    // BW = Fxosc / (mant * 2^(exp+2))  where mant ∈ {16,20,24}, exp ∈ 0..7
    static const uint8_t mants[3] = {16, 20, 24};
    float best = 1e9;
    uint8_t bestReg = 0x14;  // default 20.8 kHz
    for (int e = 0; e <= 7; e++) {
        for (int m = 0; m < 3; m++) {
            float bw = 32000.0f / (mants[m] * (1 << (e + 2)));
            float diff = bw - targetKHz;
            if (diff >= 0 && diff < best) {
                best = diff;
                bestReg = (uint8_t)((m << 3) | e);
            }
        }
    }
    return bestReg;
}

// Configure SX1278 for RS41 FSK reception at freqMHz.
// Call with module in FSK_STANDBY.
static bool sx1278ConfigFSK(float freqMHz) {
    // LNA: max gain (G1), +150% LNA current for HF range (>300 MHz)
    // RegLna: bits[7:5]=LnaGain, bits[1:0]=LnaBoostHf → 001_00_11 = 0x23
    spiWrite(REG_LNA, 0x23);

    // RxConfig: AfcAutoOn=1, AgcAutoOn=1, RxTrigger=PreambleDetect → 0x1E
    spiWrite(REG_RX_CONFIG, 0x1E);

    // Frequency: Frf = freq_Hz * 2^19 / 32e6
    uint32_t frf = (uint32_t)((freqMHz * 1e6f) * (1 << 19) / 32000000.0f + 0.5f);
    spiWrite(REG_FRF_MSB, (frf >> 16) & 0xFF);
    spiWrite(REG_FRF_MID, (frf >>  8) & 0xFF);
    spiWrite(REG_FRF_LSB,  frf        & 0xFF);

    // Bitrate = 4800 bps: Fxosc/4800 = 32e6/4800 = 6667 = 0x1A0B
    spiWrite(REG_BITRATE_MSB, 0x1A);
    spiWrite(REG_BITRATE_LSB, 0x0B);

    // Fdev = 2400 Hz (RS41 actual deviation): 2400/61.035 = 39.3 ≈ 39 = 0x27
    spiWrite(REG_FDEV_MSB, 0x00);
    spiWrite(REG_FDEV_LSB, 0x27);

    // RxBw ≥ 14.4 kHz (2*(fdev+bitrate/2)); use 20.8 kHz for margin
    spiWrite(REG_RX_BW,  rxBwReg(20.8f));
    // AfcBw slightly wider
    spiWrite(REG_AFC_BW, rxBwReg(25.0f));

    // AFC auto on
    spiWrite(REG_AFC_CTRL, 0x01);

    // Preamble detector: on, 2-byte 0xAA preamble, tolerance 8 (matches rdz)
    spiWrite(REG_PREAMBLE_DETECT, 0xA8);

    // Sync config:
    //   AutoRestartRxMode=01 (restart on PreambleDetect, wait for new preamble)
    //   SyncOn=1, SyncSize=7 (=8 bytes)
    //   → 0b 01 0 1 0 111 = 0x57
    spiWrite(REG_SYNC_CONFIG, 0x57);

    // Sync word (8 bytes at 0x28–0x2F)
    for (int i = 0; i < 8; i++) spiWrite(REG_SYNC_VALUE_1 + i, RS41_SYNC[i]);

    // Packet config 1: fixed-length, no DC-free encoding, no CRC, CrcAutoClearOff
    spiWrite(REG_PKT_CONFIG1, 0x08);

    // Packet config 2: DataMode=1 (packet), PayloadLength[10:8]=1 (for 312=0x138)
    //   bit6=DataMode=1, bits2:0=PayloadLength[10:8]=1  → 0x41
    spiWrite(REG_PKT_CONFIG2, 0x41);

    // Payload length LSB: 312 & 0xFF = 0x38 (56 decimal)
    spiWrite(REG_PAYLOAD_LEN, 0x38);

    // FIFO threshold: TxStartCondition=1 (FifoNotEmpty), threshold=32
    //   bit7=1, bits5:0=32  → 0x80 | 32 = 0xA0
    spiWrite(REG_FIFO_THRESH, 0xA0);

    return true;
}

// ─── FSK reception state machine ─────────────────────────────────────────────
static bool     fskActive   = false;
static float    fskFreqMHz  = 403.0f;
static uint8_t  rs41Buf[RS41_PAYLOAD_LEN];
static uint16_t rs41Idx     = 0;

static void fskStart(float freqMHz) {
    fskFreqMHz = freqMHz;
    spiWrite(REG_OP_MODE, FSK_STANDBY);
    delay(5);
    sx1278ConfigFSK(freqMHz);
    spiWrite(REG_OP_MODE, FSK_RX_CONTINUOUS);
    rs41Idx   = 0;
    fskActive = true;
}

static void fskStop() {
    spiWrite(REG_OP_MODE, FSK_STANDBY);
    fskActive = false;
    rs41Idx   = 0;
}

// Called from main loop when FSK is active; drains FIFO and fires on PayloadReady.
static void fskPoll() {
    uint8_t flags2 = spiRead(REG_IRQ_FLAGS2);

    // Drain FIFO when level threshold fires
    if (flags2 & IRQ2_FIFO_LEVEL) {
        uint16_t remaining = RS41_PAYLOAD_LEN - rs41Idx;
        uint16_t toRead    = (remaining < 32) ? remaining : 32;
        spiBurstFifo(rs41Buf + rs41Idx, toRead);
        rs41Idx += toRead;
    }

    if (flags2 & IRQ2_PAYLOAD_READY) {
        // Read any bytes still in FIFO
        while (rs41Idx < RS41_PAYLOAD_LEN) {
            rs41Buf[rs41Idx++] = spiRead(REG_FIFO);
        }

        // RS41 transmits bits LSB-first; SX1278 assembles bytes MSB-first.
        // The result is every FIFO byte is bit-reversed vs. the logical value.
        for (uint16_t j = 0; j < RS41_PAYLOAD_LEN; j++)
            rs41Buf[j] = BITREV[rs41Buf[j]];

        // RSSI: -RssiValue/2  (RegRssiValue 0x11 is unsigned, value = -2*dBm)
        int16_t rssi = -(int16_t)spiRead(REG_RSSI_VALUE) / 2;

        // Send frame to ESP32: \n\r>> rs41_rx <624 hex chars> <rssi dBm>\n
        HostSerial.print("\n\r>> rs41_rx ");
        for (uint16_t i = 0; i < RS41_PAYLOAD_LEN; i++) {
            char hex[3];
            snprintf(hex, sizeof(hex), "%02X", rs41Buf[i]);
            HostSerial.print(hex);
        }
        HostSerial.print(' ');
        HostSerial.print(rssi);
        HostSerial.print('\n');

        // Reset for next frame; SX1278 auto-restarts RX (AutoRestartRxMode=01)
        rs41Idx = 0;
    }

    // Handle FIFO overrun: clear and restart
    if (flags2 & IRQ2_FIFO_OVERRUN) {
        spiWrite(REG_IRQ_FLAGS2, IRQ2_FIFO_OVERRUN);  // write 1 to clear
        rs41Idx = 0;
    }
}

// ─── GPS section ─────────────────────────────────────────────────────────────

// Send a @-command to Sony CXD5603GF and wait for "Done" response.
static bool gpsCmd(const char *cmd) {
    while (GpsSerial.available()) GpsSerial.read();  // flush
    GpsSerial.println(cmd);
    GpsSerial.flush();
    uint32_t t0 = millis();
    String resp;
    while (millis() - t0 < 1000) {
        while (GpsSerial.available()) {
            char c = (char)GpsSerial.read();
            resp += c;
            if (resp.indexOf("Done") >= 0) return true;
        }
    }
    return false;
}

static void initGPS() {
    // 1. Enable 1.8 V power domain and GPS chip power
    pinMode(GPS_1V8_POWER, OUTPUT);
    digitalWrite(GPS_1V8_POWER, HIGH);
    pinMode(GPS_POWER, OUTPUT);
    digitalWrite(GPS_POWER, HIGH);

    // 2. Enable level-shifter (3.3 V ↔ 1.8 V)
    pinMode(GPS_LEVEL_SHIFT, OUTPUT);
    digitalWrite(GPS_LEVEL_SHIFT, HIGH);

    // 3. Reset GPS via PB2 (active LOW) — use HAL GPIO since PB2 not in pin map
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {};
    gpio.Pin   = GPIO_PIN_2;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);  // assert reset
    delay(200);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);    // release reset
    delay(500);

    // 4. Open UART at 115200 baud (Sony CXD5603GF default)
    GpsSerial.begin(115200);
    delay(100);

    // 5. Send Sony CXD5603GF initialization commands
    gpsCmd("@GSTP");               // Stop (reset state)
    gpsCmd("@BSSL 0x2EF");         // NMEA sentence mask: GGA+GLL+GSA+GSV+RMC+VTG+GNS
    gpsCmd("@GSOP 1 1000 0");      // Operation: cycle mode, 1 s interval
    gpsCmd("@GNS 0x03");           // Satellite systems: GPS + GLONASS
    gpsCmd("@GSR");                // Start positioning
}

static uint32_t lastGpsByte = 0;  // millis of last byte from GPS UART

static void pollGPS() {
    while (GpsSerial.available()) {
        gps.encode(GpsSerial.read());
        lastGpsByte = millis();
    }
    // Auto-reinit GPS if silent for 30 seconds (handles ST-LINK interference etc.)
    if (lastGpsByte > 0 && (millis() - lastGpsByte > 30000)) {
        initGPS();
        lastGpsByte = millis();  // prevent immediate re-trigger
    }
}

// Emit GPS data in the Acsip "DD" format so the existing ESP32 firmware parses it:
// "DD UTC( YYYY/MM/DD HH:MM:SS ) LAT( lat N ) LONG( lon E ) POSITIONING( Xs )"
static void sendGpsDD() {
    char buf[220];
    if (gps.location.isValid() && gps.location.age() < 5000) {
        // Use absolute lat/lon values; N/S E/W appended as in original format
        double lat = gps.location.lat();
        double lon = gps.location.lng();
        char ns = (lat >= 0) ? 'N' : 'S';
        char ew = (lon >= 0) ? 'E' : 'W';
        if (lat < 0) lat = -lat;
        if (lon < 0) lon = -lon;

        float hdop = gps.hdop.isValid() ? gps.hdop.hdop() : 99.0f;

        snprintf(buf, sizeof(buf),
                 "DD UTC( %04u/%02u/%02u %02u:%02u:%02u ) "
                 "LAT( %.6lf %c ) "
                 "LONG( %.6lf %c ) "
                 "POSITIONING( %.1fs )",
                 gps.date.year(), gps.date.month(), gps.date.day(),
                 gps.time.hour(), gps.time.minute(), gps.time.second(),
                 lat, ns,
                 lon, ew,
                 hdop);
    } else {
        // No position fix — still include valid time and satellite count
        // so ESP32 can display time/sats without needing a raw_dump
        uint16_t yr = gps.date.isValid() ? gps.date.year() : 0;
        uint8_t  mo = gps.date.isValid() ? gps.date.month() : 0;
        uint8_t  dy = gps.date.isValid() ? gps.date.day() : 0;
        uint8_t  hh = gps.time.isValid() ? gps.time.hour() : 0;
        uint8_t  mm = gps.time.isValid() ? gps.time.minute() : 0;
        uint8_t  ss = gps.time.isValid() ? gps.time.second() : 0;
        snprintf(buf, sizeof(buf),
                 "DD UTC( %u/%u/%u %u:%u:%u ) LAT( 0.000000 N ) LONG( 0.000000 E ) POSITIONING( 0.0s )",
                 yr, mo, dy, hh, mm, ss);
    }
    // Response frame: \n\r>> <buf>\n
    HostSerial.print("\n\r>> ");
    HostSerial.print(buf);
    HostSerial.print('\n');
}

// ─── AT command interface ────────────────────────────────────────────────────
// The Acsip library sends commands WITHOUT a trailing newline.
// We buffer bytes and flush command when we see \r or \n, OR after 80 ms idle.
// The response format is always: \n\r>> <content>\n

static String   cmdBuf;
static uint32_t lastRxMs = 0;

static void sendAck(const char *msg) {
    HostSerial.print("\n\r>> ");
    HostSerial.print(msg);
    HostSerial.print('\n');
}

static void handleCommand(const String &cmd) {
    if (cmd == "gps get_data dd") {
        sendGpsDD();

    } else if (cmd.startsWith("rf fsk_start")) {
        // Optional frequency arg: "rf fsk_start 403000000"
        float hz = 403000000.0f;
        if (cmd.length() > 13) hz = cmd.substring(13).toFloat();
        float mhz = hz / 1e6f;
        if (mhz < 137.0f || mhz > 525.0f) { sendAck("Invalid"); return; }
        fskStart(mhz);
        char resp[32];
        snprintf(resp, sizeof(resp), "Ok (%.3f MHz)", mhz);
        sendAck(resp);

    } else if (cmd == "rf fsk_stop") {
        fskStop();
        sendAck("Ok");

    } else if (cmd.startsWith("rf set_freq ")) {
        float hz = cmd.substring(12).toFloat();
        float mhz = hz / 1e6f;
        if (mhz < 137.0f || mhz > 525.0f) { sendAck("Invalid"); return; }
        fskFreqMHz = mhz;
        if (fskActive) fskStart(mhz);   // re-tune while active
        sendAck("Ok");

    } else if (cmd == "rf get_freq") {
        char resp[32];
        snprintf(resp, sizeof(resp), "%.0f", fskFreqMHz * 1e6f);
        sendAck(resp);

    } else if (cmd == "rf ver") {
        // Read SX1278 version register — 0x12 = chip present
        char resp[8];
        snprintf(resp, sizeof(resp), "0x%02X", spiRead(REG_VERSION));
        sendAck(resp);

    } else if (cmd == "rf rssi") {
        // Switch to continuous (raw) FSK RX to get a meaningful RSSI reading.
        // In packet mode the RSSI latch only fires on preamble detection, so
        // reading it between frames would return noise floor.  We sample for
        // 300 ms and report the peak (most likely to catch a transmission).
        bool wasActive = fskActive;
        fskActive = false;
        spiWrite(REG_OP_MODE, FSK_STANDBY);
        delay(2);
        // Continuous mode: no preamble detector, no sync word
        spiWrite(REG_PREAMBLE_DETECT, 0x00);
        spiWrite(REG_SYNC_CONFIG,     0x00);
        spiWrite(REG_PKT_CONFIG2,     0x00);   // DataMode=0 = continuous
        spiWrite(REG_RX_CONFIG,       0x0E);   // AFC+AGC, free-running
        spiWrite(REG_OP_MODE, FSK_RX_CONTINUOUS);
        delay(3);   // let RSSI measurement start

        // Sample for 300 ms; report the strongest reading seen
        int16_t best = -128;
        uint32_t deadline = millis() + 300;
        while ((int32_t)(deadline - millis()) > 0) {
            int16_t s = -(int16_t)spiRead(REG_RSSI_VALUE) / 2;
            if (s > best) best = s;
            delay(5);
        }

        // Restore state
        spiWrite(REG_OP_MODE, FSK_STANDBY);
        delay(2);
        if (wasActive) {
            fskStart(fskFreqMHz);   // restart packet RX
        } else {
            sx1278ConfigFSK(fskFreqMHz);   // re-arm config for next fskStart
        }

        char resp[24];
        snprintf(resp, sizeof(resp), "%d dBm (300ms peak)", (int)best);
        sendAck(resp);

    } else if (cmd == "rf irq") {
        // Dump both IRQ flag registers: irq1=0xXX irq2=0xXX
        uint8_t i1 = spiRead(REG_IRQ_FLAGS1);
        uint8_t i2 = spiRead(REG_IRQ_FLAGS2);
        char resp[32];
        snprintf(resp, sizeof(resp), "irq1=0x%02X irq2=0x%02X", i1, i2);
        sendAck(resp);

    } else if (cmd == "rf state") {
        // Read back key registers to verify SPI writes took effect.
        // For 405.7 MHz: FRF should read ~0x65 0x6C 0xCD
        // For 434 MHz (reset default): FRF reads 0x6C 0x40 0x00 (writes not working)
        uint8_t opmode   = spiRead(REG_OP_MODE);
        uint8_t frfMsb   = spiRead(REG_FRF_MSB);
        uint8_t frfMid   = spiRead(REG_FRF_MID);
        uint8_t frfLsb   = spiRead(REG_FRF_LSB);
        uint8_t lna      = spiRead(REG_LNA);
        uint8_t syncCfg  = spiRead(REG_SYNC_CONFIG);
        uint8_t pktCfg2  = spiRead(REG_PKT_CONFIG2);
        char resp2[80];
        snprintf(resp2, sizeof(resp2),
            "op=0x%02X frf=%02X%02X%02X lna=0x%02X sync=0x%02X pkt2=0x%02X",
            opmode, frfMsb, frfMid, frfLsb, lna, syncCfg, pktCfg2);
        sendAck(resp2);

    } else if (cmd == "rf rawmode") {
        // Raw continuous FSK mode: disable preamble detector + sync word,
        // start RX. RSSI should reflect signal immediately — used to test
        // RF path without depending on packet framing.
        spiWrite(REG_OP_MODE, FSK_STANDBY);
        delay(5);
        spiWrite(REG_PREAMBLE_DETECT, 0x00);   // preamble detector off
        spiWrite(REG_SYNC_CONFIG,     0x00);   // sync word off
        spiWrite(REG_PKT_CONFIG2,     0x00);   // continuous mode (DataMode=0)
        spiWrite(REG_RX_CONFIG,       0x0E);   // AfcAuto+AgcAuto, no trigger (free-run)
        spiWrite(REG_OP_MODE, FSK_RX_CONTINUOUS);
        delay(5);
        int16_t rssi = -(int16_t)spiRead(REG_RSSI_VALUE) / 2;
        char resp3[32];
        snprintf(resp3, sizeof(resp3), "rawmode rssi=%d dBm", (int)rssi);
        sendAck(resp3);

    } else if (cmd.startsWith("rf tx_carrier")) {
        // Transmit a continuous unmodulated carrier for RF path verification.
        // Usage: rf tx_carrier [freq_hz]  — defaults to last used frequency.
        // Stop with: rf fsk_stop
        float hz = fskFreqMHz * 1e6f;
        if (cmd.length() > 14) hz = cmd.substring(14).toFloat();
        float mhz = hz / 1e6f;
        if (mhz < 137.0f || mhz > 525.0f) { sendAck("Invalid freq"); return; }

        fskActive = false;
        fskFreqMHz = mhz;
        spiWrite(REG_OP_MODE, FSK_STANDBY);
        delay(5);

        // Frequency
        uint32_t frf = (uint32_t)((mhz * 1e6f) * (1 << 19) / 32000000.0f + 0.5f);
        spiWrite(REG_FRF_MSB, (frf >> 16) & 0xFF);
        spiWrite(REG_FRF_MID, (frf >>  8) & 0xFF);
        spiWrite(REG_FRF_LSB,  frf        & 0xFF);

        // Zero deviation → pure carrier (no frequency shift)
        spiWrite(REG_FDEV_MSB, 0x00);
        spiWrite(REG_FDEV_LSB, 0x00);

        // Continuous mode: DataMode=0, SX1278 uses FSKDATA pin for modulation;
        // with Fdev=0 output is a clean carrier regardless of that pin.
        spiWrite(REG_PKT_CONFIG2, 0x00);

        // PA_BOOST output, max power (+17 dBm).
        // S78G modules typically route the RF output through PA_BOOST.
        // If the carrier is inaudible, swap PaSelect to 0 (RFO pin) by
        // changing 0x8F → 0x4F below.
        spiWrite(REG_PA_CONFIG, 0x8F);   // PaSelect=PA_BOOST, OutPower=15 (+17 dBm)

        spiWrite(REG_OP_MODE, FSK_TX);

        char resp5[40];
        snprintf(resp5, sizeof(resp5), "tx_carrier %.4f MHz (rf fsk_stop to end)", mhz);
        sendAck(resp5);

    } else if (cmd == "rf readreg") {
        // Intentionally blank: require hex argument (handled as rf readreg XX below)
        sendAck("usage: rf readreg HH");

    } else if (cmd.startsWith("rf readreg ")) {
        // Read arbitrary register: rf readreg 06  → returns 0xXX
        String hexStr = cmd.substring(11);
        hexStr.trim();
        uint8_t regAddr = (uint8_t)strtoul(hexStr.c_str(), nullptr, 16);
        uint8_t val = spiRead(regAddr);
        char resp4[16];
        snprintf(resp4, sizeof(resp4), "0x%02X", val);
        sendAck(resp4);

    } else if (cmd == "sip get_ver") {
        sendAck("1.0.0-rs41");

    } else if (cmd == "sip get_hw_model") {
        sendAck("S78G");

    } else if (cmd == "sip get_hw_model_ver") {
        sendAck("S78G-custom-1.0");

    } else if (cmd == "rf rx_con off" || cmd == "rf lora_tx_stop") {
        sendAck("Ok");

    } else if (cmd == "rf lora_rx_stop") {
        // Original Acsip firmware sends TWO responses; Acsip library calls waitForAck() twice
        sendAck("rf lora_rx=0");
        delay(10);
        sendAck("Ok");

    } else if (cmd == "sip reset") {
        // Don't actually reset — Acsip begin() sends this as precaution;
        // a real reset risks missing the following sip get_hw_model command.
        sendAck("Ok");

    } else if (cmd == "gps set_mode manual" ||
               cmd == "gps set_mode off"    ||
               cmd.startsWith("gps set_")  ||
               cmd.startsWith("mac ")      ||
               cmd.startsWith("sip ")) {
        sendAck("Ok");   // absorb unsupported commands silently

    } else if (cmd.startsWith("gps raw_dump")) {
        // Stream raw NMEA bytes from Sony GPS UART directly to host for N seconds.
        // Usage: "gps raw_dump [seconds]"  (default 30, max 120)
        uint32_t sec = 30;
        if (cmd.length() > 12) sec = (uint32_t)cmd.substring(13).toInt();
        if (sec < 1 || sec > 120) sec = 30;
        sendAck("Ok");  // acknowledge before streaming starts
        delay(50);
        while (HostSerial.available()) HostSerial.read();  // flush stray bytes (e.g. trailing \n from println)
        uint32_t endMs = millis() + sec * 1000UL;
        while (millis() < endMs) {
            while (GpsSerial.available())
                HostSerial.write(GpsSerial.read());
            // Let host abort by sending any byte
            if (HostSerial.available()) {
                HostSerial.read();
                break;
            }
        }
        // Send a marker so the ESP32 knows dump ended
        HostSerial.print("\n\r>> raw_dump_done\n");

    } else if (cmd == "gps diag") {
        // GPS diagnostic: report pin states, count bytes, try re-init
        char resp[128];

        snprintf(resp, sizeof(resp), "GPS pins: PWR(PA3)=%d 1V8(PB0)=%d LVL(PC6)=%d RST(PB2)=%d",
                 digitalRead(GPS_POWER), digitalRead(GPS_1V8_POWER),
                 digitalRead(GPS_LEVEL_SHIFT),
                 (int)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_2));
        sendAck(resp);

        // Count bytes over 3 seconds on PC10/PC11 @ 115200
        while (GpsSerial.available()) GpsSerial.read();
        uint32_t t0 = millis();
        int byteCount = 0;
        uint8_t firstBytes[16] = {0};
        while (millis() - t0 < 3000) {
            while (GpsSerial.available()) {
                uint8_t b = GpsSerial.read();
                if (byteCount < 16) firstBytes[byteCount] = b;
                byteCount++;
            }
        }
        snprintf(resp, sizeof(resp), "PC10/PC11 115200: %d bytes in 3s. First:", byteCount);
        HostSerial.print("\n\r>> ");
        HostSerial.print(resp);
        for (int i = 0; i < min(byteCount, 16); i++) {
            char hx[4]; snprintf(hx, sizeof(hx), " %02X", firstBytes[i]);
            HostSerial.print(hx);
        }
        HostSerial.print('\n');

        // Try re-init if no bytes
        if (byteCount == 0) {
            sendAck("Re-init GPS...");
            initGPS();
            while (GpsSerial.available()) GpsSerial.read();
            t0 = millis();
            byteCount = 0;
            while (millis() - t0 < 3000) {
                while (GpsSerial.available()) { GpsSerial.read(); byteCount++; }
            }
            snprintf(resp, sizeof(resp), "After re-init: %d bytes in 3s", byteCount);
            sendAck(resp);
        }
        sendAck("diag done");

    } else if (cmd == "gps reinit") {
        // Re-run full GPS initialization sequence
        initGPS();
        sendAck("GPS re-initialized");

    } else if (cmd.length() > 0) {
        sendAck("Unknown command!");
    }
}

static void readHost() {
    bool newData = false;
    while (HostSerial.available()) {
        char c = (char)HostSerial.read();
        lastRxMs = millis();
        newData  = true;
        if (c == '\n' || c == '\r') {
            cmdBuf.trim();
            if (cmdBuf.length() > 0) {
                handleCommand(cmdBuf);
                cmdBuf = "";
            }
        } else {
            cmdBuf += c;
        }
    }
    // Flush on 80 ms idle (Acsip doesn't terminate with newline)
    if (!newData && cmdBuf.length() > 0 && (millis() - lastRxMs) > 80) {
        handleCommand(cmdBuf);
        cmdBuf = "";
    }
}

// ─── SX1278 one-time init ─────────────────────────────────────────────────────
static bool initSX1278() {
    pinMode(SX1278_CS, OUTPUT);
    digitalWrite(SX1278_CS, HIGH);

    Spi2.begin();
    Spi2.setDataMode(SPI_MODE0);
    Spi2.setClockDivider(SPI_CLOCK_DIV8);   // ~4 MHz

    sx1278Reset();

    if (!sx1278CheckVersion()) return false;

    // Put into FSK standby so we can configure freely
    spiWrite(REG_OP_MODE, FSK_STANDBY);
    delay(5);

    return true;
}

// ─── setup / loop ────────────────────────────────────────────────────────────
void setup() {
    HostSerial.begin(115200);

    // Init SX1278 radio
    bool radioOk = initSX1278();

    // Init Sony GPS
    initGPS();

    // Pre-configure FSK registers (but stay in standby until commanded)
    if (radioOk) {
        sx1278ConfigFSK(fskFreqMHz);
    }

    // Boot banner — also signals the ESP32 that we're ready
    // (Acsip begin() just starts sending commands, no banner expected,
    //  so this banner will be discarded by waitForAck as pre-prompt noise)
    HostSerial.print("\n\r>> ");   // initial prompt
}

void loop() {
    readHost();
    pollGPS();
    if (fskActive) fskPoll();
    delay(1);
}
