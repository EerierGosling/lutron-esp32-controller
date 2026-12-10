/*
 * lutron_esp32 - turn Lutron Vive zones on and off from an ESP32 + two E07-M1101D (CC1101).
 *
 * A stripped-down port of ../lutron_flipper: same packets, same CC1101 register setup, but
 * transmit-only, with the zones hardcoded below and commands typed over USB serial (115200).
 *
 *   list            show the zones and radios
 *   state           what the lights were last set to: "on 40", "off 40" or "unknown"
 *   on              every zone on (100%)
 *   off             every zone off
 *   level 40        every zone to 40% brightness (0-100, perceptual; see brightness_to_dimmer)
 *   raw 40          every zone's dimmer to exactly 40%, no curve
 *   repeats 30      send 30 copies of each command per zone per radio (default 20, max 50)
 *   sniff          start/stop printing every Lutron packet heard (like the Flipper's sniff)
 *   sniff 2        same, but listen on radio 2 instead of radio 1
 *   bad             while sniffing, also show packets whose CRC failed (off by default)
 *
 * Over WiFi (the board joins the network set in wifi_secrets.h and prints its IP; `wifi`
 * over serial prints it again), open http://<that IP>/ for a simple control page: On, Off and
 * a brightness slider. The same commands also work as URLs, where the path is the command and
 * the reply is plain text:
 *   curl http://<IP>/on        curl http://<IP>/level/40
 *   curl http://<IP>/sniff     curl http://<IP>/log   (recent sniffed packets)
 * There is no password on the web server: anyone on the same network can use it.
 *
 * Schedule: http://<IP>/schedule (linked at the bottom of the control page) sets
 * times for the lights to turn on, off or dim, on chosen days of the week. The board gets
 * the time over the internet (NTP), keeps the schedule in flash, and runs it by itself.
 * `schedule` over serial prints it.
 *
 * Every command goes out through every radio that answered at boot. The radios take turns
 * (module 1, then module 2, inside the same 75 ms frame) rather than keying up together,
 * since two transmitters on one frequency at once can garble each other at the receiver.
 *
 * Sniff listens on one radio only (radio 1 unless you pick another). on/off/level still work
 * while sniffing; that radio goes back to listening after each send, so it hears the other
 * radio's copies of the command.
 *
 * The packet codec comes from the lutron-flipper repo, as a git submodule in lutron-flipper/
 * (see cca_codec.c). After cloning: git submodule update --init
 */
#include <SPI.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <Preferences.h>
#include <StreamString.h>
#include <time.h>
#include "esp_sntp.h"
#include "esp_netif_net_stack.h"
#include "lwip/dhcp.h"
#include "lutron-flipper/cca_codec.h"
#include "wifi_secrets.h" /* WIFI_SSID / WIFI_PASSWORD: the network to join */
static_assert(sizeof(WIFI_SSID) > 1, "set WIFI_SSID in wifi_secrets.h");

/* ------------------------------------------------------------------ your setup */

/*
 * ESP32 pins wired to each E07-M1101D (module pin numbers from the Ebyte manual).
 * The modules run on 3.3 V only. GDO0 is wired but not used; GDO2 (pin 8) isn't needed.
 * Module 1 uses the VSPI peripheral and module 2 uses HSPI, so they don't share a bus.
 */
struct RadioPins {
    int8_t gdo0; /* module pin 3 (unused) */
    int8_t cs; /* module pin 4, CSN */
    int8_t sck; /* module pin 5 */
    int8_t mosi; /* module pin 6 */
    int8_t miso; /* module pin 7, MISO/GDO1 */
};

static const RadioPins RADIO_PINS[] = {
    {15, 2, 4, 5, 18}, /* module 1 */
    {14, 27, 26, 25, 33}, /* module 2 */
};
static const size_t N_RADIOS = sizeof(RADIO_PINS) / sizeof(RADIO_PINS[0]);

/*
 * Your Vive zones. Copy them from the Flipper app (Control -> group -> lights), which shows
 * each one as "Vive AABBCCDD zEE": hub = {0xAA, 0xBB, 0xCC, 0xDD}, zone = 0xEE.
 */
struct ViveZone {
    const char* name;
    uint8_t hub[4];
    uint8_t zone;
};

static const ViveZone ZONES[] = {
    {"hub 017F020F", {0x01, 0x7F, 0x02, 0x0F}, 0x53},
    {"hub 017F0211", {0x01, 0x7F, 0x02, 0x11}, 0x42},
};
static const size_t N_ZONES = sizeof(ZONES) / sizeof(ZONES[0]);

/* Time zone for the schedule, as a POSIX TZ string. This one is US Eastern with daylight
 * saving; others: "CST6CDT,M3.2.0,M11.1.0", "PST8PDT,M3.2.0,M11.1.0", "GMT0BST,M3.5.0/1,M10.5.0". */
#define TIME_ZONE "EST5EDT,M3.2.0,M11.1.0"

/* Making sure every light follows the schedule. When a scheduled time comes up, its command
 * goes out SCHEDULE_PULSES times, SCHEDULE_PULSE_GAP_S seconds apart (each one a full burst of
 * `repeats` copies), in case a light missed one. Between times, the level the schedule calls
 * for right now is sent again every SCHEDULE_REFRESH_MIN minutes (0 turns that off), and once
 * at boot as soon as the clock is set. Using on/off/level by hand (page, serial or curl)
 * stops the refreshes and any pulses still to come, until the next scheduled time takes over. */
#define SCHEDULE_PULSES 3
#define SCHEDULE_PULSE_GAP_S 15
#define SCHEDULE_REFRESH_MIN 10

/* Brightness curve. `level` (the page's slider, the schedule, serial, curl) takes perceived
 * brightness, not the dimmer's level: eyes notice changes in dim light far more than near
 * full, so the dimmer level grows exponentially with it. With 10:
 * 0 -> 0%, 5 -> 1%, 20 -> 7%, 25 -> 9%, 50 -> 24%, 75 -> 51%, 100 -> 100%. Bigger bends harder. */
static const float BRIGHTNESS_CURVE = 10.0f;

/* Same defaults as the Flipper app. */
static const uint32_t FREQ_HZ = 433602844; /* Lutron channel 26 */
static uint8_t repeats = 20; /* copies of each packet per zone; change live with `repeats <n>` */
static const uint8_t MAX_REPEATS = 50;
static const uint8_t FADE_QS = 4; /* fade time in quarter seconds (1 s) */
static const uint32_t FRAME_MS = 75; /* spacing between copies */
static const uint8_t SLOT = 0; /* TDMA slot, low 3 bits of the sequence byte */

/* ------------------------------------------------------------------ CC1101 */

static const uint32_t XTAL_HZ = 26000000; /* E07-M1101D crystal */

/* Config registers */
enum : uint8_t {
    IOCFG0 = 0x02, FIFOTHR = 0x03, SYNC1 = 0x04, SYNC0 = 0x05, PKTLEN = 0x06, PKTCTRL1 = 0x07, PKTCTRL0 = 0x08,
    ADDR = 0x09, CHANNR = 0x0A, FSCTRL1 = 0x0B, FSCTRL0 = 0x0C, FREQ2 = 0x0D, FREQ1 = 0x0E,
    FREQ0 = 0x0F, MDMCFG4 = 0x10, MDMCFG3 = 0x11, MDMCFG2 = 0x12, MDMCFG1 = 0x13,
    MDMCFG0 = 0x14, DEVIATN = 0x15, MCSM1 = 0x17, MCSM0 = 0x18, FOCCFG = 0x19, BSCFG = 0x1A,
    AGCCTRL2 = 0x1B, AGCCTRL1 = 0x1C, AGCCTRL0 = 0x1D, WORCTRL = 0x20, FREND1 = 0x21,
    FREND0 = 0x22, FSCAL3 = 0x23, FSCAL2 = 0x24, FSCAL1 = 0x25, FSCAL0 = 0x26, TEST2 = 0x2C,
    PATABLE = 0x3E, FIFO = 0x3F,
};
/* Strobes */
enum : uint8_t { SRES = 0x30, SRX = 0x34, STX = 0x35, SIDLE = 0x36, SFRX = 0x3A, SFTX = 0x3B };
/* Status registers (read with the burst bit set) */
enum : uint8_t { PARTNUM = 0x30, VERSION = 0x31, RSSI = 0x34, MARCSTATE = 0x35, RXBYTES = 0x3B };
static const uint8_t MARC_IDLE = 0x01;

/* A capture that hasn't filled CCA_RX_LEN bytes by now was noise (same as cca_radio.c). */
static const uint32_t ACCUM_TIMEOUT_MS = 25;

/*
 * Register values from lutron_flipper/cca_radio.c (cca_preset + the TX overrides in
 * cca_radio_transmit): 2-FSK, 62.5 kBaud, 41.2 kHz deviation, no hardware preamble or sync
 * (the encoded bitstream carries its own), fixed-length packets, back to IDLE after TX.
 */
static const uint8_t TX_CONFIG[][2] = {
    {IOCFG0, 0x06},   {FIFOTHR, 0x07},  {PKTCTRL1, 0x00}, {PKTCTRL0, 0x00}, {ADDR, 0x00},
    {CHANNR, 0x00},   {FSCTRL1, 0x06},  {FSCTRL0, 0x00},  {MDMCFG4, 0x5B},  {MDMCFG3, 0x3B},
    {MDMCFG2, 0x00},  {MDMCFG1, 0x00},  {MDMCFG0, 0x00},  {DEVIATN, 0x45},  {MCSM1, 0x0C},
    {MCSM0, 0x18},    {FOCCFG, 0x16},   {BSCFG, 0x6C},    {AGCCTRL2, 0x43}, {AGCCTRL1, 0x40},
    {AGCCTRL0, 0x91}, {WORCTRL, 0xFB},  {FREND1, 0x56},   {FREND0, 0x10},   {FSCAL3, 0xEA},
    {FSCAL2, 0x2A},   {FSCAL1, 0x00},   {FSCAL0, 0x1F},   {TEST2, 0xAC},
};
static const uint8_t PA_10DBM = 0xC0; /* +10 dBm at 433 MHz */

static const SPISettings SPI_CFG(4000000, MSBFIRST, SPI_MODE0);

struct Radio {
    const RadioPins* pins;
    SPIClass* spi;
    bool ok;
    /* RX state, used by the radio that sniffs */
    bool rx_active;
    uint8_t accum[CCA_RX_LEN + 4];
    size_t accum_len;
    bool accum_active;
    uint32_t accum_start_ms;
    int8_t accum_rssi;
    uint32_t overflows;
};

static SPIClass spi_hspi(HSPI);
static Radio radios[N_RADIOS];

static void cc_select(Radio& r) {
    r.spi->beginTransaction(SPI_CFG);
    digitalWrite(r.pins->cs, LOW);
    /* MISO goes low once the chip's crystal is running and it is ready for a command. */
    uint32_t t0 = micros();
    while(digitalRead(r.pins->miso) && micros() - t0 < 2000) {
    }
}

static void cc_deselect(Radio& r) {
    digitalWrite(r.pins->cs, HIGH);
    r.spi->endTransaction();
}

static uint8_t cc_strobe(Radio& r, uint8_t s) {
    cc_select(r);
    uint8_t status = r.spi->transfer(s);
    cc_deselect(r);
    return status;
}

static void cc_write(Radio& r, uint8_t reg, uint8_t val) {
    cc_select(r);
    r.spi->transfer(reg);
    r.spi->transfer(val);
    cc_deselect(r);
}

static void cc_write_burst(Radio& r, uint8_t reg, const uint8_t* data, size_t n) {
    cc_select(r);
    r.spi->transfer(reg | 0x40);
    for(size_t i = 0; i < n; i++) r.spi->transfer(data[i]);
    cc_deselect(r);
}

static void cc_read_burst(Radio& r, uint8_t reg, uint8_t* out, size_t n) {
    cc_select(r);
    r.spi->transfer(reg | 0xC0);
    for(size_t i = 0; i < n; i++) out[i] = r.spi->transfer(0);
    cc_deselect(r);
}

static uint8_t cc_status(Radio& r, uint8_t reg) {
    cc_select(r);
    r.spi->transfer(reg | 0xC0);
    uint8_t v = r.spi->transfer(0);
    cc_deselect(r);
    return v;
}

static bool cc_wait_idle(Radio& r, uint32_t timeout_ms) {
    uint32_t t0 = millis();
    while(millis() - t0 < timeout_ms) {
        if((cc_status(r, MARCSTATE) & 0x1F) == MARC_IDLE) return true;
        delayMicroseconds(50);
    }
    return false;
}

static void cc_set_frequency(Radio& r, uint32_t hz) {
    uint32_t word = (uint32_t)(((uint64_t)hz << 16) / XTAL_HZ);
    cc_write(r, FREQ2, (word >> 16) & 0xFF);
    cc_write(r, FREQ1, (word >> 8) & 0xFF);
    cc_write(r, FREQ0, word & 0xFF);
}

static bool cc_init(Radio& r) {
    const RadioPins* p = r.pins;
    pinMode(p->cs, OUTPUT);
    digitalWrite(p->cs, HIGH);
    r.spi->begin(p->sck, p->miso, p->mosi, p->cs);

    /* Manual power-on reset (CC1101 datasheet 19.1.2): toggle CS, wait, then SRES. */
    digitalWrite(p->cs, LOW);
    delayMicroseconds(10);
    digitalWrite(p->cs, HIGH);
    delayMicroseconds(50);
    cc_strobe(r, SRES);
    delay(1);

    uint8_t ver = cc_status(r, VERSION);
    if(ver == 0x00 || ver == 0xFF) return false;

    for(const auto& rv : TX_CONFIG) cc_write(r, rv[0], rv[1]);
    cc_set_frequency(r, FREQ_HZ);
    cc_write(r, PATABLE, PA_10DBM);
    cc_strobe(r, SIDLE);
    return true;
}

/* ------------------------------------------------------------------ CC1101 RX (sniff) */

/* RX settings from cca_radio.c rx_config_regs(): hardware sync on the 0xAAAA preamble
 * (15/16 bits), fixed 80-byte captures handed to cca_decode(), stay in RX after each one. */
static void cc_rx_config(Radio& r) {
    cc_write(r, SYNC1, 0xAA);
    cc_write(r, SYNC0, 0xAA);
    cc_write(r, MDMCFG2, 0x01);
    cc_write(r, PKTCTRL0, 0x00);
    cc_write(r, PKTCTRL1, 0x00);
    cc_write(r, PKTLEN, CCA_RX_LEN);
    cc_write(r, FIFOTHR, 0x07);
    cc_write(r, IOCFG0, 0x06);
    cc_write(r, MCSM1, 0x0F);
}

static void cc_start_rx(Radio& r) {
    cc_strobe(r, SIDLE);
    cc_wait_idle(r, 5);
    cc_strobe(r, SFRX);
    cc_rx_config(r);
    r.accum_len = 0;
    r.accum_active = false;
    cc_strobe(r, SRX);
    r.rx_active = true;
}

static void cc_stop_rx(Radio& r) {
    cc_strobe(r, SIDLE);
    cc_wait_idle(r, 5);
    cc_strobe(r, SFRX);
    r.accum_len = 0;
    r.accum_active = false;
    r.rx_active = false;
}

static void cc_restart_rx(Radio& r) {
    cc_strobe(r, SIDLE);
    cc_wait_idle(r, 5);
    cc_strobe(r, SFRX);
    r.accum_len = 0;
    r.accum_active = false;
    cc_strobe(r, SRX);
}

static int8_t cc_rssi_dbm(Radio& r) {
    uint8_t raw = cc_status(r, RSSI);
    if(raw >= 128) return (int8_t)(((int16_t)raw - 256) / 2 - 74);
    return (int8_t)(raw / 2 - 74);
}

/* RXBYTES can glitch mid-update; read until two consecutive reads agree. */
static uint8_t cc_rxbytes(Radio& r) {
    uint8_t a = cc_status(r, RXBYTES);
    for(int i = 0; i < 4; i++) {
        uint8_t b = cc_status(r, RXBYTES);
        if(a == b) return a;
        a = b;
    }
    return a;
}

/* Port of cca_radio_poll_rx(): call often (every ~1 ms). True when a full capture is ready. */
static bool cc_poll_rx(Radio& r, uint8_t* out, size_t* out_len, int8_t* rssi) {
    if(!r.rx_active) return false;

    uint8_t rxbytes = cc_rxbytes(r);
    if(rxbytes & 0x80) {
        r.overflows++;
        cc_restart_rx(r);
        return false;
    }
    uint8_t avail = rxbytes & 0x7F;

    if(avail > 0) {
        if(!r.accum_active) {
            r.accum_active = true;
            r.accum_start_ms = millis();
            r.accum_len = 0;
            r.accum_rssi = cc_rssi_dbm(r);
        }
        size_t space = sizeof(r.accum) - r.accum_len;
        size_t to_read = avail < space ? avail : space;
        if(to_read > 0) {
            cc_read_burst(r, FIFO, r.accum + r.accum_len, to_read);
            r.accum_len += to_read;
        }
    }

    if(!r.accum_active) return false;

    if(r.accum_len >= CCA_RX_LEN) {
        memcpy(out, r.accum, CCA_RX_LEN);
        *out_len = CCA_RX_LEN;
        *rssi = r.accum_rssi;
        /* MCSM1 RXOFF = stay in RX: the radio is already hunting for the next sync. */
        r.accum_len = 0;
        r.accum_active = false;
        return true;
    }

    if(millis() - r.accum_start_ms > ACCUM_TIMEOUT_MS) cc_restart_rx(r);
    return false;
}

/* ------------------------------------------------------------------ CC1101 TX */

/* Sends an encoded bitstream (<= 64 bytes, which covers every 24-byte CCA packet).
 * A radio that was sniffing goes back to RX afterwards. */
static bool cc_transmit(Radio& r, const uint8_t* data, size_t len) {
    if(len == 0 || len > 64) return false;
    bool was_rx = r.rx_active;

    cc_strobe(r, SIDLE);
    cc_wait_idle(r, 5);
    cc_strobe(r, SFRX);
    cc_write(r, MCSM1, 0x0C); /* back to IDLE after TX */
    cc_write(r, MDMCFG2, 0x00); /* no HW sync: the bitstream carries its own */
    cc_write(r, PKTCTRL0, 0x00);
    cc_strobe(r, SFTX);
    cc_write(r, PKTLEN, (uint8_t)len);
    cc_write_burst(r, FIFO, data, len);
    cc_strobe(r, STX); /* MCSM0 auto-calibrates on IDLE -> TX */

    /* 40 bytes at 62.5 kBaud is ~5 ms; MCSM1 drops back to IDLE when the packet is out. */
    bool ok = cc_wait_idle(r, 50);
    if(!ok) {
        cc_strobe(r, SIDLE);
        cc_wait_idle(r, 5);
        cc_strobe(r, SFTX);
    }
    if(was_rx) cc_start_rx(r);
    return ok;
}

static size_t radios_ok() {
    size_t n = 0;
    for(size_t i = 0; i < N_RADIOS; i++) n += radios[i].ok;
    return n;
}

/* ------------------------------------------------------------------ Lutron */

static uint8_t seq_counter = 0;
static uint8_t type_rot = 0;

static bool sniff_service(); /* below; keeps sniff reading while a command is sending */

/*
 * Sends one level command to each zone in `zones`, `repeats` times, interleaved (copy 1 of every
 * zone, then copy 2, ...) so all zones react on the first pass. Mirrors request_tx_group +
 * worker_do_tx in the Flipper app. Each copy goes out through every working radio in turn.
 * Returns how many radio transmissions failed.
 */
static uint32_t send_level(const size_t* zones, size_t n, uint8_t pct) {
    /* Vive hubs rotate the type byte between commands: 0x89 / 0x8A / 0x8B. */
    uint8_t type_byte = 0x89 + (type_rot++ % 3);
    uint16_t level16 = cca_pct_to_level16(pct);

    uint8_t pkts[N_ZONES][CCA_STD_LEN];
    uint8_t lens[N_ZONES];
    for(size_t i = 0; i < n; i++) {
        const ViveZone& z = ZONES[zones[i]];
        lens[i] = (uint8_t)cca_build_vive_level(pkts[i], z.hub, z.zone, level16, FADE_QS, type_byte);
    }

    uint8_t enc[CCA_ENC_MAX];
    uint32_t failures = 0;
    uint32_t next = millis();
    for(uint8_t rep = 0; rep < repeats; rep++) {
        for(size_t i = 0; i < n; i++) {
            /* seq[2:0] = TDMA slot, seq[7:3] = retransmit counter */
            pkts[i][1] = (uint8_t)(SLOT | ((seq_counter++ & 0x1F) << 3));
            cca_append_crc(pkts[i], lens[i]);
            size_t enc_len = cca_n81_encode(pkts[i], (size_t)lens[i] + 2, enc, sizeof(enc));
            if(enc_len == 0) return repeats * n * N_RADIOS;

            for(size_t k = 0; k < N_RADIOS; k++) {
                if(radios[k].ok && !cc_transmit(radios[k], enc, enc_len)) failures++;
            }

            next += FRAME_MS;
            /* Wait out the frame; while sniffing, keep reading the receiver instead of sleeping. */
            int32_t wait;
            while((wait = (int32_t)(next - millis())) > 0) {
                if(!sniff_service()) {
                    delay((uint32_t)wait);
                    break;
                }
            }
        }
    }
    return failures;
}

/* ------------------------------------------------------------------ sniff */

static Radio* sniff_radio = nullptr; /* non-null while sniffing */
static bool sniff_show_bad = false;
static uint32_t sniff_total = 0;
static uint32_t sniff_crc_bad = 0;
static uint8_t last_learned[5]; /* hub[4] + zone of the last zone line printed */
static bool have_learned = false;

/* The last sniff lines, so GET /log can show them. Serial gets every line as it happens. */
static const size_t LOG_LINES = 60;
static String sniff_log[LOG_LINES];
static size_t sniff_log_head = 0; /* next slot to write */
static size_t sniff_log_count = 0;

static void sniff_emit(const char* line) {
    Serial.println(line);
    sniff_log[sniff_log_head] = line;
    sniff_log_head = (sniff_log_head + 1) % LOG_LINES;
    if(sniff_log_count < LOG_LINES) sniff_log_count++;
}

/* Same as the Flipper's sniff list: every decoded packet, CRC failures counted but hidden
 * unless `bad` is on. Each line: time, RSSI, ok/BAD, cca_describe() summary, header bytes,
 * then the raw packet. A Vive hub command also prints a ZONES entry ready to paste (the
 * Flipper's "add to group"), once per new hub + zone. */
static void sniff_handle(const uint8_t* fifo, size_t len, int8_t rssi) {
    CcaPacket p;
    if(!cca_decode(fifo, len, &p)) return;
    sniff_total++;
    if(!p.crc_ok) sniff_crc_bad++;
    if(!p.crc_ok && !sniff_show_bad) return;

    char desc[32];
    cca_describe(&p, desc, sizeof(desc));
    char line[80 + CCA_MAX_PKT * 3];
    int n = snprintf(
        line, sizeof(line), "%9.3f %4d dB %-3s %-22s t%02X f%02X s%02X |", millis() / 1000.0,
        (int)rssi, p.crc_ok ? "ok" : "BAD", desc, (unsigned)p.type,
        (unsigned)(p.has_format ? p.format : 0), (unsigned)p.seq);
    for(uint8_t i = 0; i < p.len && n > 0 && n < (int)sizeof(line) - 4; i++) {
        n += snprintf(line + n, sizeof(line) - (size_t)n, " %02X", p.raw[i]);
    }
    sniff_emit(line);

    if(p.crc_ok && cca_is_vive_cmd(&p)) {
        uint8_t key[5] = {p.raw[2], p.raw[3], p.raw[4], p.raw[5], p.raw[12]};
        if(!have_learned || memcmp(key, last_learned, sizeof(key)) != 0) {
            memcpy(last_learned, key, sizeof(key));
            have_learned = true;
            snprintf(
                line, sizeof(line),
                "          ^ Vive hub %02X%02X%02X%02X zone %02X  ->  "
                "{\"hub %02X%02X%02X%02X\", {0x%02X, 0x%02X, 0x%02X, 0x%02X}, 0x%02X},",
                key[0], key[1], key[2], key[3], key[4], key[0], key[1], key[2], key[3],
                key[0], key[1], key[2], key[3], key[4]);
            sniff_emit(line);
        }
    }
}

/* Polls the sniffing radio once. Returns false when not sniffing. */
static bool sniff_service() {
    if(!sniff_radio) return false;
    uint8_t fifo[CCA_RX_LEN];
    size_t fifo_len = 0;
    int8_t rssi = 0;
    if(cc_poll_rx(*sniff_radio, fifo, &fifo_len, &rssi)) sniff_handle(fifo, fifo_len, rssi);
    return true;
}

/* Listens on exactly one radio: `which` (1-based), or 0 for the first working one. */
static void sniff_start(long which, Print& out) {
    if(which < 0 || which > (long)N_RADIOS) {
        out.printf("usage: sniff [1-%u]\n", (unsigned)N_RADIOS);
        return;
    }
    if(which > 0) {
        if(!radios[which - 1].ok) {
            out.printf("radio %ld wasn't found at boot, can't sniff on it\n", which);
            return;
        }
        sniff_radio = &radios[which - 1];
    } else {
        for(size_t i = 0; i < N_RADIOS; i++) {
            if(radios[i].ok) {
                sniff_radio = &radios[i];
                break;
            }
        }
    }
    if(!sniff_radio) {
        out.println("no radio found, check wiring and reset");
        return;
    }
    sniff_total = sniff_crc_bad = 0;
    have_learned = false;
    sniff_log_head = sniff_log_count = 0;
    cc_start_rx(*sniff_radio);
    out.printf(
        "sniffing on radio %u at %.6f MHz (bad packets %s). packets print on serial and at "
        "/log; `sniff` again to stop.\n",
        (unsigned)(sniff_radio - radios + 1), FREQ_HZ / 1e6, sniff_show_bad ? "shown" : "hidden");
    sniff_emit("     time  rssi    crc summary                header        | packet bytes");
}

static void sniff_stop(Print& out) {
    if(!sniff_radio) return;
    cc_stop_rx(*sniff_radio);
    out.printf(
        "stopped sniffing: %lu packets, %lu bad CRC, %lu FIFO overflows\n",
        (unsigned long)sniff_total, (unsigned long)sniff_crc_bad,
        (unsigned long)sniff_radio->overflows);
    sniff_radio = nullptr;
}

/* ------------------------------------------------------------------ schedule */

/* Each entry sets every zone to `level` at `minute` (since local midnight) on the days in
 * `days` (bit 0 = Sunday ... bit 6 = Saturday, like tm_wday). Kept in flash (NVS), so it
 * survives resets and reflashing. */
struct ScheduleEntry {
    uint16_t minute;
    uint8_t days;
    uint8_t level;
};
static const size_t MAX_SCHEDULE = 24;
static ScheduleEntry schedule[MAX_SCHEDULE];
static size_t schedule_count = 0;
static Preferences prefs;
static const char* DAY_NAMES[] = {"Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"};

/* True after on/off/level was used by hand; the next scheduled time clears it. While set, the
 * schedule doesn't refresh or re-pulse, so it won't undo what was set by hand. */
static bool manual_override = false;
static uint8_t pulses_left = 0; /* repeat sends still to go for the last scheduled time */

static void schedule_load() {
    prefs.begin("lutron", false);
    schedule_count = 0;
    if(!prefs.isKey("schedule")) return;
    size_t n = prefs.getBytesLength("schedule") / sizeof(ScheduleEntry);
    if(n > MAX_SCHEDULE) n = MAX_SCHEDULE;
    schedule_count = prefs.getBytes("schedule", schedule, n * sizeof(ScheduleEntry)) / sizeof(ScheduleEntry);
}

static void schedule_save() {
    if(schedule_count == 0) {
        prefs.remove("schedule");
    } else {
        prefs.putBytes("schedule", schedule, schedule_count * sizeof(ScheduleEntry));
    }
}

/* Local time, or false while the clock hasn't been set over NTP yet. */
static bool clock_now(struct tm& t) {
    time_t now = time(nullptr);
    if(now < 1700000000) return false; /* still counting from 1970 */
    localtime_r(&now, &t);
    return true;
}

/* Replaces the schedule from lines of "<minute> <days> <level>" (what /schedule/data takes). */
static bool schedule_parse(const String& body, String& err) {
    ScheduleEntry parsed[MAX_SCHEDULE];
    size_t n = 0;
    int start = 0;
    while(start < (int)body.length()) {
        int end = body.indexOf('\n', start);
        if(end < 0) end = body.length();
        String line = body.substring(start, end);
        start = end + 1;
        line.trim();
        if(line.length() == 0) continue;
        int minute, days, level;
        if(sscanf(line.c_str(), "%d %d %d", &minute, &days, &level) != 3 || minute < 0 ||
           minute >= 24 * 60 || days < 0 || days > 0x7F || level < 0 || level > 100) {
            err = "bad schedule line: " + line;
            return false;
        }
        if(n == MAX_SCHEDULE) {
            err = "too many times (max " + String(MAX_SCHEDULE) + ")";
            return false;
        }
        parsed[n++] = {(uint16_t)minute, (uint8_t)days, (uint8_t)level};
    }
    /* Two changes at the same minute on the same day would leave which one wins up to their
     * order, which is impossible to read on the page; refuse them. */
    for(size_t i = 0; i < n; i++) {
        for(size_t j = i + 1; j < n; j++) {
            uint8_t both = parsed[i].minute == parsed[j].minute ? (parsed[i].days & parsed[j].days) : 0;
            if(!both) continue;
            int d = 0;
            while(!(both & (1 << d))) d++;
            char buf[64];
            snprintf(buf, sizeof(buf), "two changes on %s at %02u:%02u", DAY_NAMES[d],
                     (unsigned)(parsed[i].minute / 60), (unsigned)(parsed[i].minute % 60));
            err = buf;
            return false;
        }
    }
    /* Keep it in time order (insertion sort; a couple dozen entries at most). */
    for(size_t i = 1; i < n; i++) {
        for(size_t j = i; j > 0 && parsed[j].minute < parsed[j - 1].minute; j--) {
            ScheduleEntry tmp = parsed[j];
            parsed[j] = parsed[j - 1];
            parsed[j - 1] = tmp;
        }
    }
    memcpy(schedule, parsed, n * sizeof(ScheduleEntry));
    schedule_count = n;
    schedule_save();
    return true;
}

/* First line "now <weekday 0-6> <minute>" (or "now -" if the clock isn't set), then one
 * "<minute> <days> <level>" line per entry. */
static void schedule_write(Print& out) {
    struct tm t;
    if(clock_now(t)) {
        out.printf("now %d %d\n", t.tm_wday, t.tm_hour * 60 + t.tm_min);
    } else {
        out.println("now -");
    }
    for(size_t i = 0; i < schedule_count; i++) {
        out.printf("%u %u %u\n", (unsigned)schedule[i].minute, (unsigned)schedule[i].days, (unsigned)schedule[i].level);
    }
}

static void print_clock(Print& out) {
    struct tm t;
    if(clock_now(t)) {
        char buf[40];
        strftime(buf, sizeof(buf), "%a %Y-%m-%d %H:%M:%S %Z", &t);
        out.printf("  clock: %s\n", buf);
    } else {
        out.println("  clock: not set yet (waiting for NTP)");
    }
}

static void print_schedule(Print& out) {
    print_clock(out);
    if(schedule_count == 0) out.println("  schedule: empty (set it at /schedule)");
    else if(manual_override) out.println("  set by hand: schedule waits for its next time before sending again");
    for(size_t i = 0; i < schedule_count; i++) {
        const ScheduleEntry& e = schedule[i];
        char days[8];
        for(int d = 0; d < 7; d++) days[d] = (e.days & (1 << d)) ? "SMTWTFS"[d] : '-';
        days[7] = 0;
        out.printf("  %02u:%02u  %s  %u%%\n", (unsigned)(e.minute / 60), (unsigned)(e.minute % 60), days, (unsigned)e.level);
    }
}

/* ------------------------------------------------------------------ commands (serial + HTTP) */

/* Perceived brightness (0-100) to the dimmer level actually sent, on BRIGHTNESS_CURVE. */
static uint8_t brightness_to_dimmer(uint8_t brightness) {
    if(brightness == 0) return 0;
    float d = 100.0f * (powf(BRIGHTNESS_CURVE, brightness / 100.0f) - 1.0f) / (BRIGHTNESS_CURVE - 1.0f);
    long out = lroundf(d);
    return (uint8_t)constrain(out, 1L, 100L); /* any brightness above 0 stays on */
}

/* Seconds as "3h 05m" (or "2d 4h" past a day). */
static String span(uint32_t s) {
    char buf[24];
    if(s >= 86400) snprintf(buf, sizeof(buf), "%lud %luh", (unsigned long)(s / 86400), (unsigned long)(s % 86400 / 3600));
    else snprintf(buf, sizeof(buf), "%luh %02lum", (unsigned long)(s / 3600), (unsigned long)(s % 3600 / 60));
    return buf;
}

/* The DHCP lease, read from lwIP's client state. lwIP counts lease time in whole minutes
 * (DHCP_COARSE_TIMER_SECS), so these are good to about a minute. The board asks to renew at
 * the halfway point, so on a healthy network the expiry keeps moving out and the IP stays. */
static volatile bool ddns_due = false; /* set on GOT_IP, sent from loop() by ddns_service() */

static struct dhcp* sta_dhcp() {
    esp_netif_t* nif = WiFi.STA.netif();
    struct netif* lw = nif ? (struct netif*)esp_netif_get_netif_impl(nif) : nullptr;
    return lw ? netif_dhcp_data(lw) : nullptr;
}

static void print_lease(Print& out) {
    if(WiFi.status() != WL_CONNECTED) return;
    struct dhcp* d = sta_dhcp();
    if(!d || d->offered_t0_lease == 0) {
        out.println("  lease: no DHCP lease (static IP?)");
        return;
    }
    if(d->offered_t0_lease == 0xFFFFFFFFUL) {
        out.println("  lease: never expires");
        return;
    }
    uint32_t used = (uint32_t)d->lease_used * DHCP_COARSE_TIMER_SECS;
    uint32_t left = used < d->offered_t0_lease ? d->offered_t0_lease - used : 0;
    uint32_t renew = used < d->offered_t1_renew ? d->offered_t1_renew - used : 0;
    out.printf("  lease: %s long, from DHCP server %s, last renewed %s ago\n", span(d->offered_t0_lease).c_str(),
               ipaddr_ntoa(&d->server_ip_addr), span(used).c_str());
    struct tm t;
    char at[24] = "", rat[24] = "";
    if(clock_now(t)) {
        time_t now = time(nullptr), exp = now + left, ren = now + renew;
        strftime(at, sizeof(at), " (%a %H:%M)", localtime_r(&exp, &t));
        strftime(rat, sizeof(rat), " (%a %H:%M)", localtime_r(&ren, &t));
    }
    out.printf("  lease: expires in %s%s; asks to renew in %s%s\n", span(left).c_str(), at,
               renew ? span(renew).c_str() : "0h 00m (renewing now)", rat);
}

static void print_wifi(Print& out) {
    if(WiFi.status() == WL_CONNECTED) {
        out.printf(
            "  wifi: \"%s\" via %s, %d dBm, IP %s -> http://%s/\n", WIFI_SSID, WiFi.BSSIDstr().c_str(),
            (int)WiFi.RSSI(), WiFi.localIP().toString().c_str(), WiFi.localIP().toString().c_str());
    } else {
        out.printf("  wifi: not connected to \"%s\" (still retrying)\n", WIFI_SSID);
    }
    out.printf("  this board's MAC: %s\n", WiFi.macAddress().c_str());
    print_lease(out);
}

static void print_status(Print& out) {
    for(size_t i = 0; i < N_RADIOS; i++) {
        const RadioPins* p = radios[i].pins;
        out.printf(
            "  radio %u (CS D%d SCK D%d MOSI D%d MISO D%d): %s\n",
            (unsigned)(i + 1), p->cs, p->sck, p->mosi, p->miso,
            radios[i].ok ? "ok" : "NOT FOUND");
    }
    for(size_t i = 0; i < N_ZONES; i++) {
        const ViveZone& z = ZONES[i];
        out.printf(
            "  zone %u: %-20s hub %02X%02X%02X%02X zone %02X\n",
            (unsigned)(i + 1), z.name, z.hub[0], z.hub[1], z.hub[2], z.hub[3], z.zone);
    }
    out.printf("  repeats %u, sniff %s\n", (unsigned)repeats, sniff_radio ? "on" : "off");
    print_clock(out);
    print_wifi(out);
}

static void print_help(Print& out) {
    out.println("commands: list | wifi | state | on | off | level <0-100> | raw <0-100> | repeats <1-50> | sniff [1|2] | bad | schedule");
    out.println("over http: / is the control page, /schedule the schedule; other paths are commands: /on  /off  /level/40  /repeats/30  /sniff/2  /log  /state");
}

/* Dimmer level back to perceived brightness (the inverse of brightness_to_dimmer), for `raw`. */
static uint8_t dimmer_to_brightness(uint8_t dimmer) {
    if(dimmer == 0) return 0;
    float b = 100.0f * logf(1.0f + dimmer * (BRIGHTNESS_CURVE - 1.0f) / 100.0f) / logf(BRIGHTNESS_CURVE);
    return (uint8_t)constrain(lroundf(b), 1L, 100L);
}

/* What the lights were last told, by hand or by the schedule, so the control page can show it.
 * `light_level` is the last brightness they were on at (kept through an off, so On brings that
 * back); `light_known` is false until anything has been sent since the first boot. Kept in
 * flash, so a reset doesn't lose it; written only when it changes (the schedule re-sends the
 * same level every few minutes). Nothing is heard back from the lights, so this is what was
 * sent, not a reading: a wall switch or the Lutron app changing them isn't seen. */
static bool light_known = false;
static bool light_on = false;
static uint8_t light_level = 20;

static void state_load() {
    if(!prefs.isKey("light")) return;
    uint8_t v[2];
    if(prefs.getBytes("light", v, sizeof(v)) != sizeof(v)) return;
    light_known = true;
    light_on = v[0] != 0;
    light_level = v[1];
}

/* Records a brightness (0-100, perceived; 0 is off) that was just sent. */
static void state_set(uint8_t brightness) {
    bool on = brightness > 0;
    uint8_t level = on ? brightness : light_level;
    if(light_known && on == light_on && level == light_level) return;
    light_known = true;
    light_on = on;
    light_level = level;
    uint8_t v[2] = {(uint8_t)on, level};
    prefs.putBytes("light", v, sizeof(v));
}

/* "on 40", "off 40" (off, and 40 is the brightness On would go back to) or "unknown". */
static void state_write(Print& out) {
    if(!light_known) out.println("unknown");
    else out.printf("%s %u\n", light_on ? "on" : "off", (unsigned)light_level);
}

/* Runs one command line, the same whether it came from serial or HTTP; replies go to `out`. */
static void run_command(String line, Print& out) {
    line.trim();
    line.toLowerCase();
    if(line.length() == 0) return;

    int sp = line.indexOf(' ');
    String cmd = sp < 0 ? line : line.substring(0, sp);
    String arg = sp < 0 ? String("") : line.substring(sp + 1);
    arg.trim();

    if(cmd == "list") {
        print_status(out);
        return;
    }
    if(cmd == "schedule") {
        print_schedule(out);
        return;
    }
    if(cmd == "wifi") {
        print_wifi(out);
        return;
    }
    if(cmd == "sniff") {
        if(sniff_radio) {
            sniff_stop(out);
        } else {
            sniff_start(arg.length() == 0 ? 0 : (arg.toInt() == 0 ? -1 : arg.toInt()), out);
        }
        return;
    }
    if(cmd == "repeats") {
        long v = arg.toInt();
        if(v < 1 || v > MAX_REPEATS) {
            out.printf("repeats is %u. usage: repeats <1-%u>\n", (unsigned)repeats, (unsigned)MAX_REPEATS);
            return;
        }
        repeats = (uint8_t)v;
        out.printf(
            "each command now sends %u copies per zone per radio (~%lu ms for %u zones)\n",
            (unsigned)repeats, (unsigned long)(repeats * N_ZONES * FRAME_MS), (unsigned)N_ZONES);
        return;
    }
    if(cmd == "bad") {
        sniff_show_bad = !sniff_show_bad;
        out.printf("bad-CRC packets now %s\n", sniff_show_bad ? "shown" : "hidden");
        return;
    }
    if(cmd == "state") {
        state_write(out);
        return;
    }
    uint8_t pct; /* what the dimmer is sent */
    uint8_t brightness; /* the same, as perceived brightness, for state_set */
    if(cmd == "on") {
        pct = brightness = 100;
    } else if(cmd == "off") {
        pct = brightness = 0;
    } else if(cmd == "level" || cmd == "raw") {
        long v = arg.toInt();
        /* toInt() returns 0 for non-numbers, so only accept a literal "0" as zero. */
        if(arg.length() == 0 || v < 0 || v > 100 || (v == 0 && arg != "0")) {
            out.printf("usage: %s <0-100>   e.g. %s 40\n", cmd.c_str(), cmd.c_str());
            return;
        }
        pct = cmd == "level" ? brightness_to_dimmer((uint8_t)v) : (uint8_t)v;
        brightness = cmd == "level" ? (uint8_t)v : dimmer_to_brightness(pct);
        cmd += " " + String(v) + (cmd == "level" ? "%" : "");
    } else {
        print_help(out);
        return;
    }
    if(radios_ok() == 0) {
        out.println("no radio found, check wiring and reset");
        return;
    }

    /* Set by hand: the schedule stops re-sending its own level until its next time comes up. */
    manual_override = true;
    pulses_left = 0;

    /* Every command goes to all zones; on/off ignore anything typed after them. */
    size_t zones[N_ZONES];
    for(size_t i = 0; i < N_ZONES; i++) zones[i] = i;

    uint32_t t0 = millis();
    uint32_t failures = send_level(zones, N_ZONES, pct);
    uint32_t elapsed = millis() - t0;
    state_set(brightness);
    if(failures == 0) {
        out.printf(
            "%s: dimmer %u%%, sent to %u zones via %u radios (%lu ms)\n",
            cmd.c_str(), (unsigned)pct, (unsigned)N_ZONES, (unsigned)radios_ok(), (unsigned long)elapsed);
    } else {
        out.printf(
            "%s: %lu transmissions FAILED (%lu ms)\n",
            cmd.c_str(), (unsigned long)failures, (unsigned long)elapsed);
    }
}

/* Sends a scheduled brightness (0-100, perceived) to every zone. */
static void schedule_send(uint8_t level, const char* why) {
    if(radios_ok() == 0) return;
    size_t zones[N_ZONES];
    for(size_t i = 0; i < N_ZONES; i++) zones[i] = i;
    uint32_t failures = send_level(zones, N_ZONES, brightness_to_dimmer(level));
    state_set(level);
    Serial.printf("[schedule] %s: %u%%%s\n", why, (unsigned)level, failures ? " (some transmissions FAILED)" : "");
}

/* The level the schedule calls for at minute-of-week `mow`: the latest time at or before it,
 * wrapping back into last week. -1 if the schedule is empty. */
static int schedule_level_at(int mow) {
    const int WEEK = 7 * 24 * 60;
    int best = -1, best_age = WEEK;
    for(size_t i = 0; i < schedule_count; i++) {
        for(int d = 0; d < 7; d++) {
            if(!(schedule[i].days & (1 << d))) continue;
            int age = (mow - (d * 24 * 60 + schedule[i].minute) + WEEK) % WEEK;
            if(age < best_age) {
                best_age = age;
                best = schedule[i].level;
            }
        }
    }
    return best;
}

/* Runs schedule entries as their minute comes up. Checks once a second; if the loop was
 * busy (a long send) it catches up on up to 5 missed minutes, but a bigger jump (the clock
 * being set at boot, or a DST change) only runs the current minute. A time that comes up
 * clears manual_override and is sent SCHEDULE_PULSES times; otherwise, unless something was
 * set by hand, the current level is re-sent every SCHEDULE_REFRESH_MIN minutes. */
static void schedule_service() {
    static uint32_t last_ms = 0;
    static int last_mow = -1; /* minute of the week last checked, Sunday 00:00 = 0 */
    static uint8_t pulse_level = 0;
    static uint32_t pulse_ms = 0; /* when the last pulse went out */
    static uint32_t sync_ms = 0; /* when the schedule last sent anything */
    static bool synced = false; /* sent anything since boot */
    if(millis() - last_ms < 1000) return;
    last_ms = millis();
    struct tm t;
    if(!clock_now(t)) return;
    const int WEEK = 7 * 24 * 60;
    int mow = t.tm_wday * 24 * 60 + t.tm_hour * 60 + t.tm_min;
    if(last_mow < 0) last_mow = (mow + WEEK - 1) % WEEK; /* first check: run this minute */

    if(mow != last_mow) {
        int gap = (mow - last_mow + WEEK) % WEEK;
        if(gap > 5) gap = 1;
        for(int k = gap - 1; k >= 0; k--) {
            int m = (mow - k + WEEK) % WEEK;
            int day = m / (24 * 60), minute = m % (24 * 60);
            for(size_t i = 0; i < schedule_count; i++) {
                const ScheduleEntry& e = schedule[i];
                if(e.minute != minute || !(e.days & (1 << day))) continue;
                char why[24];
                snprintf(why, sizeof(why), "%s %02d:%02d", DAY_NAMES[day], minute / 60, minute % 60);
                schedule_send(e.level, why);
                manual_override = false;
                pulse_level = e.level;
                pulses_left = SCHEDULE_PULSES > 1 ? SCHEDULE_PULSES - 1 : 0;
                pulse_ms = sync_ms = millis();
                synced = true;
            }
        }
        last_mow = mow;
    }

    if(pulses_left > 0 && millis() - pulse_ms >= SCHEDULE_PULSE_GAP_S * 1000UL) {
        pulses_left--;
        schedule_send(pulse_level, "repeat");
        pulse_ms = sync_ms = millis();
        return;
    }

    if(SCHEDULE_REFRESH_MIN > 0 && !manual_override && pulses_left == 0 &&
       (!synced || millis() - sync_ms >= SCHEDULE_REFRESH_MIN * 60000UL)) {
        int level = schedule_level_at(mow);
        sync_ms = millis();
        synced = true;
        if(level >= 0) schedule_send((uint8_t)level, "refresh");
    }
}

/* ------------------------------------------------------------------ HTTP */

static WebServer server(80);
static bool http_started = false;

/* The web files live in web/ and are compiled in with #embed (C23; GCC 15 allows it in C++).
 * The Makefile points the compiler at web/ with --embed-dir; edit the files there, not here. */

/* The control page at "/" (web/index.html). It calls the same endpoints as curl: /on, /off,
 * /level/<n>. The image on it is web/krotus.png. */
static const uint8_t KROTUS_PNG[] = {
#embed "krotus.png"
};

static const uint8_t PAGE[] = {
#embed "index.html"
};

/* The schedule page at "/schedule" (web/schedule.html). Same look as the control page. A list of times like an
 * alarm clock, with a read-only week chart above it. It reads and replaces the whole schedule
 * through /schedule/data each time one is saved or deleted. */
static const uint8_t SCHEDULE_PAGE[] = {
#embed "schedule.html"
};

/* Collects a command's reply for the HTTP response and echoes it to serial too. */
class ReplyPrint : public Print {
public:
    String text;
    size_t write(uint8_t c) override {
        text += (char)c;
        Serial.write(c);
        return 1;
    }
    size_t write(const uint8_t* buf, size_t n) override {
        for(size_t i = 0; i < n; i++) write(buf[i]);
        return n;
    }
};

/* "/" is the control page. Any other path is a command: "/level/40" runs "level 40". Query
 * values are appended too, so "/level?value=40" works the same. "/help" lists the commands,
 * "/log" shows the recent sniff lines. */
static void http_handle() {
    String path = server.uri();
    if(path == "/") {
        server.send_P(200, "text/html", (PGM_P)PAGE, sizeof(PAGE));
        return;
    }
    if(path == "/schedule") {
        server.send_P(200, "text/html", (PGM_P)SCHEDULE_PAGE, sizeof(SCHEDULE_PAGE));
        return;
    }
    if(path == "/schedule/data") {
        if(server.method() == HTTP_POST) {
            String err;
            if(!schedule_parse(server.arg("plain"), err)) {
                server.send(400, "text/plain", err + "\n");
                return;
            }
            Serial.printf("[http %s] schedule saved, %u times\n", server.client().remoteIP().toString().c_str(), (unsigned)schedule_count);
        }
        StreamString body;
        schedule_write(body);
        server.send(200, "text/plain", static_cast<const String&>(body));
        return;
    }
    if(path == "/krotus.png") {
        server.sendHeader("Cache-Control", "max-age=86400");
        server.send_P(200, "image/png", (PGM_P)KROTUS_PNG, sizeof(KROTUS_PNG));
        return;
    }
    if(path == "/log") {
        String body;
        size_t start = (sniff_log_head + LOG_LINES - sniff_log_count) % LOG_LINES;
        for(size_t i = 0; i < sniff_log_count; i++) {
            body += sniff_log[(start + i) % LOG_LINES];
            body += '\n';
        }
        if(sniff_log_count == 0) body = sniff_radio ? "sniffing, nothing heard yet\n" : "sniff is off (start it with /sniff)\n";
        server.send(200, "text/plain", body);
        return;
    }

    String line = path.substring(1);
    line.replace('/', ' ');
    for(int i = 0; i < server.args(); i++) {
        if(server.argName(i) == "plain") continue; /* request body */
        line += ' ';
        line += server.arg(i);
    }
    line.trim();

    Serial.printf("[http %s] %s\n", server.client().remoteIP().toString().c_str(), line.length() ? line.c_str() : "/");
    ReplyPrint reply;
    run_command(line, reply);
    server.send(200, "text/plain", reply.text);
}

static void http_start() {
    server.onNotFound(http_handle);
    server.begin();
    http_started = true;
}

static void wifi_start() {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    /* By default the ESP32 joins the first access point it finds with this name. Scan every
     * channel and pick the strongest instead (matters with several APs / mesh nodes). */
    WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
    WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);

    /* Which access points carry the network, and how strong? (The ESP32 only sees 2.4 GHz.) */
    int found = WiFi.scanNetworks();
    /* Read after the scan: the WiFi driver reports 00:00:00:00:00:00 until it has started. */
    Serial.printf("wifi: this board's MAC address is %s\n", WiFi.macAddress().c_str());
    int seen = 0;
    for(int i = 0; i < found; i++) {
        if(WiFi.SSID(i) != WIFI_SSID) continue;
        seen++;
        Serial.printf(
            "wifi: sees \"%s\" at %s, channel %d, %d dBm, security type %d\n", WIFI_SSID,
            WiFi.BSSIDstr(i).c_str(), (int)WiFi.channel(i), (int)WiFi.RSSI(i), (int)WiFi.encryptionType(i));
    }
    if(!seen) Serial.printf("wifi: \"%s\" not visible on 2.4 GHz (%d networks seen)\n", WIFI_SSID, found);
    WiFi.scanDelete();

    /* Say why the network turned us away, e.g. 15 = wrong password, 201 = not found. */
    WiFi.onEvent(
        [](WiFiEvent_t, WiFiEventInfo_t info) {
            Serial.printf("wifi: disconnected, reason %u\n", (unsigned)info.wifi_sta_disconnected.reason);
        },
        ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
    /* Fires on every (re)connect, so the IP is reported even if it changes later. */
    WiFi.onEvent(
        [](WiFiEvent_t, WiFiEventInfo_t) {
            Serial.printf(
                "wifi: connected to %s (%d dBm), IP %s, http://%s/\n", WiFi.BSSIDstr().c_str(),
                (int)WiFi.RSSI(), WiFi.localIP().toString().c_str(), WiFi.localIP().toString().c_str());
            ddns_due = true;
        },
        ARDUINO_EVENT_WIFI_STA_GOT_IP);

    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    /* Clock for the schedule. SNTP keeps retrying in the background until the network is up. */
    sntp_set_time_sync_notification_cb([](struct timeval*) {
        struct tm t;
        if(!clock_now(t)) return;
        char buf[40];
        strftime(buf, sizeof(buf), "%a %Y-%m-%d %H:%M:%S %Z", &t);
        Serial.printf("clock: set over NTP, %s\n", buf);
    });
    configTzTime(TIME_ZONE, "pool.ntp.org", "time.google.com", "time.nist.gov");
    Serial.printf("wifi: connecting to \"%s\"", WIFI_SSID);
    uint32_t t0 = millis();
    while(WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
        delay(250);
        Serial.print('.');
    }
    Serial.println();
    if(WiFi.status() != WL_CONNECTED) {
        Serial.println("wifi: not connected yet, will keep retrying in the background");
    }
    http_start();
}

/* ------------------------------------------------------------------ ddns */

/* Tell the ddns/ server our IP: on every GOT_IP (boot, reconnect, new address) and whenever the
 * DHCP lease renews, which shows up as lwIP's lease_used counter going back down. */
static void ddns_service() {
    if(!DDNS_URL[0] || WiFi.status() != WL_CONNECTED) return;
    static uint16_t last_used = 0;
    struct dhcp* d = sta_dhcp();
    if(d) {
        if(d->lease_used < last_used) ddns_due = true;
        last_used = d->lease_used;
    }
    if(!ddns_due) return;
    ddns_due = false;
    /* https is accepted with any certificate: no CA bundle to keep up to date, at the cost of
     * trusting whoever answers. */
    WiFiClientSecure tls;
    WiFiClient plain;
    tls.setInsecure();
    String url = String(DDNS_URL) + "/update-ip?pwd=" + DDNS_TOKEN;
    HTTPClient http;
    http.setTimeout(3000);
    http.begin(url.startsWith("https") ? (WiFiClient&)tls : plain, url);
    int code = http.POST(WiFi.localIP().toString());
    http.end();
    Serial.printf("ddns: posted %s, HTTP %d\n", WiFi.localIP().toString().c_str(), code);
}

/* ------------------------------------------------------------------ main */

void setup() {
    /* Sniff lines are ~130 chars; buffer them so printing never stalls the RX polling. */
    Serial.setTxBufferSize(4096);
    Serial.begin(115200);
    delay(500);
    Serial.println("\nlutron_esp32");

    for(size_t i = 0; i < N_RADIOS; i++) {
        radios[i].pins = &RADIO_PINS[i];
        radios[i].spi = i == 0 ? &SPI : &spi_hspi;
        radios[i].ok = cc_init(radios[i]);
        if(radios[i].ok) {
            Serial.printf("radio %u: CC1101 version 0x%02X\n", (unsigned)(i + 1), cc_status(radios[i], VERSION));
        } else {
            Serial.printf(
                "radio %u: CC1101 not responding - check wiring (3.3 V, SPI pins, CS)\n", (unsigned)(i + 1));
        }
    }
    schedule_load();
    state_load();
    wifi_start();
    print_status(Serial);
    print_help(Serial);
}

void loop() {
    sniff_service();
    schedule_service();
    ddns_service();
    if(http_started) server.handleClient();

    static String buf;
    while(Serial.available()) {
        char c = (char)Serial.read();
        if(c == '\n' || c == '\r') {
            run_command(buf, Serial);
            buf = "";
        } else if(buf.length() < 64) {
            buf += c;
        }
    }
}
