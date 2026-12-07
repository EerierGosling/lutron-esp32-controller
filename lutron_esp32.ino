/*
 * lutron_esp32 - turn Lutron Vive zones on and off from an ESP32 + two E07-M1101D (CC1101).
 *
 * A stripped-down port of ../lutron_flipper: same packets, same CC1101 register setup, but
 * transmit-only, with the zones hardcoded below and commands typed over USB serial (115200).
 *
 *   list            show the zones and radios
 *   on              every zone on (100%)
 *   off             every zone off
 *   level 40        every zone to 40% (0-100)
 *   repeats 30      send 30 copies of each command per zone per radio (default 20, max 50)
 *   sniff          start/stop printing every Lutron packet heard (like the Flipper's sniff)
 *   sniff 2        same, but listen on radio 2 instead of radio 1
 *   bad             while sniffing, also show packets whose CRC failed (off by default)
 *
 * Over WiFi (network set in wifi_secrets.h; by default the board makes its own), open
 * http://lutron.local/ for a simple control page: On, Off and a brightness slider. The same
 * commands also work as URLs, where the path is the command and the reply is plain text:
 *   curl http://lutron.local/on        curl http://lutron.local/level/40
 *   curl http://lutron.local/sniff     curl http://lutron.local/log   (recent sniffed packets)
 * There is no password on the web server: anyone on the same network can use it.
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
#include <ESPmDNS.h>
#include <DNSServer.h>
#include "lutron-flipper/cca_codec.h"
#include "krotus_png.h" /* the image on the control page */
#include "wifi_secrets.h" /* AP_SSID / AP_PASSWORD (own network), WIFI_SSID / WIFI_PASSWORD (join) */
#ifndef AP_SSID
#define AP_SSID ""
#define AP_PASSWORD ""
#endif
#ifndef WIFI_SSID
#define WIFI_SSID ""
#define WIFI_PASSWORD ""
#endif

/* The board answers at http://lutron.local/ as well as its IP address. On its own network it
 * answers both mDNS (Apple devices) and plain DNS (Android, Windows) for this name. */
#define MDNS_NAME "lutron"
#define LOCAL_HOSTNAME MDNS_NAME ".local"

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

/* ------------------------------------------------------------------ commands (serial + HTTP) */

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
    if(WiFi.getMode() == WIFI_AP) {
        out.printf(
            "  wifi: own network \"%s\", %u connected, http://%s/ (http://%s/)\n", AP_SSID,
            (unsigned)WiFi.softAPgetStationNum(), LOCAL_HOSTNAME, WiFi.softAPIP().toString().c_str());
    } else if(WiFi.status() == WL_CONNECTED) {
        out.printf("  wifi: http://%s/  (http://%s.local/)\n", WiFi.localIP().toString().c_str(), MDNS_NAME);
    } else {
        out.println("  wifi: not connected");
    }
}

static void print_help(Print& out) {
    out.println("commands: list | on | off | level <0-100> | repeats <1-50> | sniff [1|2] | bad");
    out.println("over http: / is the control page; other paths are commands: /on  /off  /level/40  /repeats/30  /sniff/2  /log");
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
    uint8_t pct;
    if(cmd == "on") {
        pct = 100;
    } else if(cmd == "off") {
        pct = 0;
    } else if(cmd == "level") {
        long v = arg.toInt();
        /* toInt() returns 0 for non-numbers, so only accept a literal "0" as zero. */
        if(arg.length() == 0 || v < 0 || v > 100 || (v == 0 && arg != "0")) {
            out.println("usage: level <0-100>   e.g. level 40");
            return;
        }
        pct = (uint8_t)v;
    } else {
        print_help(out);
        return;
    }
    if(radios_ok() == 0) {
        out.println("no radio found, check wiring and reset");
        return;
    }

    /* Every command goes to all zones; on/off ignore anything typed after them. */
    size_t zones[N_ZONES];
    for(size_t i = 0; i < N_ZONES; i++) zones[i] = i;

    uint32_t t0 = millis();
    uint32_t failures = send_level(zones, N_ZONES, pct);
    uint32_t elapsed = millis() - t0;
    if(failures == 0) {
        out.printf(
            "%s %u%%: sent to %u zones via %u radios (%lu ms)\n",
            cmd.c_str(), (unsigned)pct, (unsigned)N_ZONES, (unsigned)radios_ok(), (unsigned long)elapsed);
    } else {
        out.printf(
            "%s: %lu transmissions FAILED (%lu ms)\n",
            cmd.c_str(), (unsigned long)failures, (unsigned long)elapsed);
    }
}

/* ------------------------------------------------------------------ HTTP */

static WebServer server(80);
static bool http_started = false;
static DNSServer dns_server; /* answers lutron.local on the board's own network */

/* The control page at "/". It calls the same endpoints as curl: /on, /off, /level/<n>. */
static const char PAGE[] PROGMEM = R"HTML(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Lights</title>
<style>
  /* The Krotus page's look: red serif text on black, white accents. */
  :root { color-scheme: dark; --red: red; --white: #fff; --line: #888; }
  body { margin: 0; background: #000; color: var(--red);
         font: 18px/1.4 "Times New Roman", Times, serif; }
  main { max-width: 360px; margin: 0 auto; padding: 32px 16px; }
  h1 { font-size: 40px; font-weight: bold; margin: 0 0 24px; }
  .krotus { display: block; width: 100%; max-width: 287px; height: auto; margin: 0 auto 32px; }
  .row { display: flex; gap: 12px; }
  button { flex: 1; font: inherit; font-weight: bold; padding: 16px; border-radius: 0;
           border: 2px solid var(--white); background: #000; color: var(--white); cursor: pointer; }
  button:active { background: var(--white); color: #000; }
  button:disabled, input:disabled { opacity: .5; }
  label { display: flex; justify-content: space-between; margin: 32px 0 10px; }
  #pct { color: var(--white); }
  input[type=range] { width: 100%; accent-color: var(--red); }
  hr { border: 0; border-top: 2px solid var(--line); margin: 28px 0 16px; }
  #status { min-height: 1.4em; font-style: italic; }
</style>
</head>
<body>
<main>
  <h1>Lights</h1>
  <img class="krotus" src="/krotus.png" width="287" height="208" alt="Krotus">
  <div class="row">
    <button data-cmd="on">On</button>
    <button data-cmd="off">Off</button>
  </div>
  <label for="level">Brightness <span id="pct">20%</span></label>
  <input id="level" type="range" min="0" max="100" step="5" value="20">
  <hr>
  <div id="status"></div>
</main>
<script>
  const status = document.getElementById("status");
  const level = document.getElementById("level");
  const pct = document.getElementById("pct");
  const buttons = document.querySelectorAll("button");
  const controls = [...buttons, level];

  /* The slider is perceptual, not linear: our eyes notice changes at low light far more than
   * near full, so the dimmer level grows exponentially with slider position.
   * Slider 0 -> 0%, 25 -> 9%, 50 -> 24%, 75 -> 51%, 100 -> 100%. A bigger CURVE bends harder. */
  const CURVE = 10;
  const toLevel = s => Math.round(100 * (Math.pow(CURVE, s / 100) - 1) / (CURVE - 1));

  async function send(path, busy, done) {
    controls.forEach(c => c.disabled = true);
    status.textContent = busy;
    try {
      const reply = (await (await fetch(path)).text()).trim();
      status.textContent = /FAILED|no radio|usage/.test(reply) ? reply : done;
    } catch (e) {
      status.textContent = "Couldn't reach the controller. Are you on its WiFi?";
    }
    controls.forEach(c => c.disabled = false);
  }

  /* On turns the lights on at the slider's brightness; Off turns them off. */
  buttons.forEach(b => b.onclick = () => {
    if (b.dataset.cmd === "on") {
      const out = toLevel(Number(level.value));
      send("/level/" + out, "Sending…",
           "Lights on at " + level.value + "% (dimmer at " + out + "%).");
    } else {
      send("/off", "Sending…", "Lights off.");
    }
  });
  level.oninput = () => pct.textContent = level.value + "%";
  level.onchange = () => {
    const out = toLevel(Number(level.value));
    send("/level/" + out, "Sending…",
         "Brightness set to " + level.value + "% (dimmer at " + out + "%).");
  };
</script>
</body>
</html>
)HTML";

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
        server.send(200, "text/html", PAGE);
        return;
    }
    if(path == "/krotus.png") {
        server.sendHeader("Cache-Control", "max-age=86400");
        server.send_P(200, "image/png", (PGM_P)KROTUS_PNG, KROTUS_PNG_LEN);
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
    if(MDNS.begin(MDNS_NAME)) MDNS.addService("http", "tcp", 80);
    server.onNotFound(http_handle);
    server.begin();
    http_started = true;
}

static void wifi_start() {
    if(strlen(AP_SSID) > 0) {
        /* The board's own network: no router needed. */
        WiFi.mode(WIFI_AP);
        if(!WiFi.softAP(AP_SSID, AP_PASSWORD)) {
            Serial.println("wifi: couldn't start own network (AP_PASSWORD must be 8-63 characters)");
            return;
        }
        /* Hand joining devices the board itself as their DNS server, so plain DNS lookups of
         * lutron.local reach dns_server below. (mDNS covers devices that use that instead.) */
        IPAddress ip(192, 168, 4, 1);
        if(!WiFi.softAPConfig(ip, ip, IPAddress(255, 255, 255, 0), IPAddress((uint32_t)0), ip)) {
            Serial.println("wifi: couldn't set the network's DNS; use http://192.168.4.1/");
        }
        dns_server.start(53, LOCAL_HOSTNAME, ip);
        Serial.printf(
            "wifi: own network \"%s\" is up. join it, then open http://%s/ (or http://%s/)\n",
            AP_SSID, LOCAL_HOSTNAME, WiFi.softAPIP().toString().c_str());
        http_start();
        return;
    }
    if(strlen(WIFI_SSID) == 0) {
        Serial.println("wifi: no network set in wifi_secrets.h, serial only");
        return;
    }
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    /* Can we see the network, and on what security? (The ESP32 only sees 2.4 GHz.) */
    int found = WiFi.scanNetworks();
    /* Read after the scan: the WiFi driver reports 00:00:00:00:00:00 until it has started. */
    Serial.printf("wifi: this board's MAC address is %s\n", WiFi.macAddress().c_str());
    bool seen = false;
    for(int i = 0; i < found; i++) {
        if(WiFi.SSID(i) == WIFI_SSID) {
            seen = true;
            Serial.printf(
                "wifi: sees \"%s\" on channel %d, %d dBm, security type %d\n", WIFI_SSID,
                (int)WiFi.channel(i), (int)WiFi.RSSI(i), (int)WiFi.encryptionType(i));
            break;
        }
    }
    if(!seen) Serial.printf("wifi: \"%s\" not visible on 2.4 GHz (%d networks seen)\n", WIFI_SSID, found);
    WiFi.scanDelete();

    /* Say why the network turned us away, e.g. 15 = wrong password, 201 = not found. */
    WiFi.onEvent(
        [](WiFiEvent_t, WiFiEventInfo_t info) {
            Serial.printf("wifi: disconnected, reason %u\n", (unsigned)info.wifi_sta_disconnected.reason);
        },
        ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
    WiFi.onEvent(
        [](WiFiEvent_t, WiFiEventInfo_t) {
            Serial.printf("wifi: connected, http://%s/\n", WiFi.localIP().toString().c_str());
        },
        ARDUINO_EVENT_WIFI_STA_GOT_IP);

    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    Serial.printf("wifi: connecting to \"%s\"", WIFI_SSID);
    uint32_t t0 = millis();
    while(WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
        delay(250);
        Serial.print('.');
    }
    Serial.println();
    if(WiFi.status() == WL_CONNECTED) {
        Serial.printf("wifi: connected, http://%s/\n", WiFi.localIP().toString().c_str());
    } else {
        Serial.println("wifi: not connected yet, will keep retrying in the background");
    }
    http_start();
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
    wifi_start();
    print_status(Serial);
    print_help(Serial);
}

void loop() {
    sniff_service();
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
