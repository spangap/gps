/**
 * gps — GNSS receiver task.
 *
 * Drives one UART-attached GNSS receiver (wiring from CONFIG_GPS_UART_NUM /
 * CONFIG_GPS_RX_PIN / CONFIG_GPS_TX_PIN, supplied by the board straddle's
 * kconfig: block). The autobaud table knows two receiver families, told apart
 * by the default baud they ship at (nothing else is host-visible):
 *   - Quectel L76K       default 9600 baud
 *   - u-blox MIA-M10Q    default 38400 baud
 * Both emit standard NMEA 8N1. On enable the task autobauds (tries 38400 then
 * 9600, locking on the first checksum-valid NMEA sentence) and infers the
 * model from the baud that worked.
 *
 * The straddle assumes no controllable receiver power switch — on the boards
 * that carry it the chip hangs off a shared peripheral rail — so on disable we
 * put the chip into standby over the UART instead, then tear the UART down:
 *   - u-blox M10: UBX-RXM-PMREQ software backup — real low power, wakes on a
 *     UART RX edge (so on re-enable a dummy byte revives it; see gpsAutobaud).
 *   - L76K: a CASIC AT6558 core, which speaks $PCAS and SILENTLY IGNORES MTK's
 *     $PMTK dialect — so standby is $PCAS12,65535 (both dialects are sent; a
 *     9600-baud MTK unit takes the $PMTK225,4 and discards the $PCAS). PCAS12
 *     is a TIMER, not a state: the task re-arms it while the receiver stays
 *     disabled on a live rail, or the chip wakes itself at expiry. The wake is
 *     the FORCE_ON pin where the board wires it (CONFIG_GPS_FORCE_PIN), pulsed
 *     on re-enable; without the pin, re-enable can only wait for the timer or
 *     a power cycle (s_needsPowerCycle).
 * Where a board owns the receiver's supply, s.gps.power (default 1) makes it
 * follow s.gps.enable: disable cuts the rail outright — the one off no command
 * dialect can ignore, and still a hot start where the board's switch keeps the
 * backup rail (CONFIG_GPS_POWER_KEEPS_BACKUP). power=0 leaves the rail up and
 * relies on the chip's own standby alone.
 * On (re-)enable gpsAutobaud sends a wake edge before listening (pulses FORCE_ON
 * where it exists, revives a u-blox over the UART; a power-cycled chip is simply
 * fresh).
 *
 * Loop: itsPoll is the single wait point (config changes + a ≤1 s backstop).
 * No PPS/interrupt line is supported, so we drain on a ≤1 s cadence: on each
 * wake we drain the UART non-blocking, fold every sentence into a working fix,
 * and once the publish period has elapsed publish the whole snapshot to gps.*.
 *
 * s.gps.interval (0-10) sets the fix cadence. On the u-blox M10 it drives the
 * receiver's own update rate: 0 = continuous tracking (full power, 1 Hz), 1-10 =
 * PSM cyclic tracking (PSMCT) at that period in seconds — real power saving, the
 * chip low-power-tracks between fixes (see gpsApplyRate). The L76K has no UBX PSM,
 * so there it stays a pure publish throttle. The publish period follows interval
 * (0 → 1 s, otherwise interval seconds).
 *
 * Time discipline (unless s.gps.ignore_clock is set — then the clock is left
 * entirely to ntp / manual set): while the system clock is invalid (pre-2025)
 * we accept *any* valid GPS date+time — no satellites/position required (the
 * receiver streams time before it locks). Once valid we only re-discipline
 * from a real positioned fix. Either way we parse the NMEA sub-second field
 * and subtract a static per-model pipeline lag (no PPS to measure it), write
 * the corrected time to the system clock, and publish sys.time.valid.
 * Receiving GPS time inhibits ntp; we hand control back to ntp if the clock
 * goes invalid or no valid GPS time is seen for a while — 3 days with an RTC
 * to hold time, but only 1 hour without one (the RC-oscillator clock drifts).
 *
 * The RTC coupling is storage-bus only — no compile-time dependency on
 * spangap-rtc, the same way sys.time.ext keeps us free of net:
 *   - rtc.present (published by spangap-rtc after its probe) picks the ntp
 *     staleness window above; absent reads as 0 = no RTC, the cautious 1 hour.
 *   - sys.time.disciplined is a per-boot counter we bump on every discipline
 *     pass; spangap-rtc subscribes, mirroring the system clock to the chip
 *     while the bumps are fresh and keeping the clock FROM the chip once they
 *     go stale. With no RTC staged there is simply no subscriber.
 *
 * Config:    s.gps.enable (0/1), s.gps.interval (0=continuous, 1-10 s PSMCT), s.gps.ignore_clock (0/1)
 * Ephemeral: gps.model gps.baud gps.state gps.fix gps.quality gps.lat gps.lon
 *            gps.alt gps.geoid gps.speed gps.course gps.sats_used gps.sats_view
 *            gps.hdop gps.vdop gps.pdop gps.snr gps.utc gps.fix_age
 */
#include "gps.h"
#include "spangap.h"
#include "pm.h"
#include "spi_helper.h"     /* the one GPIO ISR install (PPS shares it) */

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_private/esp_gpio_reserve.h"   /* see gpsUartUninstall */
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <time.h>
#include <sys/time.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

static const char* TAG = "gps";

/* CONFIG_GPS_UART_NUM is a bare Kconfig int; the IDF UART API wants the enum,
 * so type it here. */
static constexpr uart_port_t GPS_UART = static_cast<uart_port_t>(CONFIG_GPS_UART_NUM);

/* A Kconfig bool is undefined rather than 0 when unset, so it cannot be read in
 * a C expression — resolve the two power-switch flags to usable values once. */
#ifdef CONFIG_GPS_POWER_ACTIVE_HIGH
#define GPS_POWER_ACTIVE_HIGH 1
#else
#define GPS_POWER_ACTIVE_HIGH 0
#endif
#ifdef CONFIG_GPS_POWER_KEEPS_BACKUP
#define GPS_POWER_KEEPS_BACKUP 1
#else
#define GPS_POWER_KEEPS_BACKUP 0
#endif

#define GPS_VERSION 3

/* ─────────────── clock-discipline tunables ─────────────── */

static constexpr time_t  kValidEpoch  = 1735689600;          /* 2025-01-01 00:00 UTC: below = bogus */
static constexpr int64_t kStepThreshUs = 250000;             /* don't re-step the system clock for < this (serial jitter floor) */
static constexpr int64_t kStepThreshPpsUs = 2000;            /* with PPS the floor is the ISR, not the serial path */
static constexpr int64_t kHeartbeatUs  = 60ll  * 1000000;    /* ntp-staleness reconcile cadence */
/* No GPS time for this long → hand the clock back to ntp. With an RTC the clock
 * is held on its crystal, so tolerate long GPS gaps; without one the clock rides
 * the ESP32 RC oscillator (huge drift, esp. across sleep), so reclaim it fast. */
static constexpr int64_t kNtpStaleRtcUs   = 3ll * 24 * 3600 * 1000000;  /* 3 days */
static constexpr int64_t kNtpStaleNoRtcUs = 3600ll * 1000000;           /* 1 hour */

/* A CASIC receiver's $PCAS12 standby runs a timer with a 65535 s ceiling, then
 * the chip wakes itself and tracks for nobody — re-arm at roughly half. */
static constexpr int64_t kCasicRearmUs = 32000ll * 1000000;

/* Static best-guess for the lag from the GPS fix instant to the moment the
 * time-bearing NMEA sentence is fully in our hands: receiver solution + serial
 * drain + buffer dwell. With no PPS this can't be measured — these are
 * per-model estimates (richer/faster u-blox vs slower 9600 L76K).
 * gpsDisciplineFromGps() adds the measured time-since-parse on top. */
static int64_t gpsPipelineLagUs(int baud) {
    if (baud == 38400) return 70000;    /* u-blox MIA-M10Q @ 38400 ≈ 70 ms */
    if (baud == 9600)  return 260000;   /* Quectel L76K     @ 9600  ≈ 260 ms */
    return 150000;
}

/* Baud candidates, richest receiver first; the first that yields a valid NMEA
 * sentence wins and identifies the chip. */
static constexpr int  kBauds[]      = { 38400, 9600 };
static constexpr int  kAutobaudMs   = 1500;   /* per-candidate listen window */
static constexpr int  kUartRxBuf    = 2048;   /* > 1 s of NMEA at 38400 */

/* ─────────────── working fix (folded from many sentences) ─────────────── */

struct GpsFix {
    bool    valid      = false;  /* RMC status == 'A' */
    int     quality    = 0;      /* GGA fix-quality indicator */
    int     fixType    = 1;      /* GSA: 1 none / 2 2D / 3 3D */
    bool    hasPos     = false;
    double  lat = 0, lon = 0;
    double  altMsl     = 0;      /* GGA altitude, m above MSL */
    double  geoid      = 0;      /* GGA geoid separation, m */
    double  speedKmh   = 0;      /* RMC/VTG */
    double  courseDeg  = 0;      /* RMC/VTG track made good */
    int     satsUsed   = 0;      /* GGA */
    int     satsInView = 0;      /* GSV */
    double  hdop = 0, vdop = 0, pdop = 0;
    int     snrMax     = 0;      /* best C/N0 this epoch (reset in drainUart) */
    int     yr = 0, mo = 0, dy = 0, hh = 0, mi = 0, se = 0;
    int     ms = 0;              /* RMC sub-second field (0-999), 0 if absent */
    bool    hasTime = false, hasDate = false;
    int64_t lastFixUs  = 0;      /* esp_timer at last valid (positioned) fix, 0 = never */
    int64_t timeRxUs   = 0;      /* esp_timer when the time field was parsed (for lag accounting) */
};

/* ─────────────── globals (single-task ownership) ─────────────── */

static TaskHandle_t  s_task     = nullptr;
static volatile bool s_cfgDirty = true;

static bool          s_enabled  = false;
static bool          s_running  = false;   /* UART installed + listening */
static int           s_baud     = 0;       /* last detected baud (kept across disable) */
static int           s_interval = 5;       /* s.gps.interval: 0 = continuous, 1-10 = PSMCT period (s) */
static bool          s_needsPowerCycle = false;  /* L76K put in FORCE-pin-only backup */
static pm_lock_handle_t s_pmLock = nullptr;      /* held only across autobaud detection */

static GpsFix        s_fix;
static std::string   s_line;               /* incremental NMEA line assembly */
static int64_t       s_lastPublishUs = 0;

/* motion assist (s.gps.imu_assist): park the receiver while the device is
 * standing still. Only compiled where spangap/imu is staged. */
static bool          s_imuAssist = true;
static int           s_quietS    = 600;    /* s.gps.quiet_min * 60 */
static bool          s_parked    = false;  /* standby because nothing is moving */
static bool          s_hadFix    = false;  /* a positioned fix has been seen this boot */
static bool          s_powerFollows = true; /* s.gps.power: supply follows enable (cut when disabled) */
static bool          s_powered   = true;   /* our view of the receiver's supply */
static bool          s_asleep    = false;  /* receiver known to be in standby/backup */
static int64_t       s_standbyUs = 0;      /* when a timed CASIC standby was last armed */

/* PPS (CONFIG_GPS_PPS_PIN): the edge marks the top of the second the next
 * time-bearing sentence names, so it replaces the guessed pipeline lag. Written
 * in the ISR, read on the task. */
static volatile int64_t  s_ppsEdgeUs = 0;
static volatile uint32_t s_ppsCount  = 0;
static int64_t           s_ppsUsed   = 0;  /* the edge the last discipline pass used */

/* clock discipline (all touched only on the gps task) */
static bool          s_ignoreClock = false;     /* s.gps.ignore_clock: leave the clock to ntp/manual */
static int           s_rtcPresent  = 0;         /* cache of rtc.present (refreshed each heartbeat) */
static int           s_disciplineSeq = 0;       /* per-boot sys.time.disciplined counter */
static int64_t       s_lastGpsDisciplineUs = 0; /* esp_timer when GPS last drove the clock, 0 = never */
static int64_t       s_lastHeartbeatUs = 0;     /* esp_timer of last gpsHeartbeat() */
static bool          s_ownsClock = false;       /* mirror of our last sys.time.ext write (avoid redundant writes) */

/* ─────────────── power switch ─────────────── */

/* Two ways a board can own the receiver's supply: a plain GPIO it names in
 * Kconfig, or — where the rail hangs off a PMU rather than a pin — the weak
 * gpsBoardPower() hook it defines. A board supplies one, and the pin wins if
 * both somehow exist. Neither: there is no switch, and "off" means the chip's
 * own standby. */
static bool gpsHasPowerSwitch(void) {
    return CONFIG_GPS_POWER_PIN >= 0 || gpsBoardPower != nullptr;
}

static bool gpsPowerSet(bool on) {
    if (CONFIG_GPS_POWER_PIN >= 0) {
        gpio_set_direction((gpio_num_t)CONFIG_GPS_POWER_PIN, GPIO_MODE_OUTPUT);
        gpio_set_level((gpio_num_t)CONFIG_GPS_POWER_PIN,
                       (GPS_POWER_ACTIVE_HIGH ? on : !on) ? 1 : 0);
        s_powered = on;
        s_asleep  = !on;   /* cut = hardware backup; restored = chip runs fresh */
        return true;
    }
    if (gpsBoardPower && gpsBoardPower(on)) { s_powered = on; s_asleep = !on; return true; }
    return false;
}

/* Park the UART pins whenever the driver is not installed. uart_driver_delete
 * leaves both lines floating, and light sleep's pin isolation
 * (CONFIG_PM_SLP_DISABLE_GPIO) floats them again on every nap — while a u-blox
 * in software backup is armed to wake on ANY RX edge, so a floating TX line
 * pulls it straight back into full-power tracking on the first sleep after a
 * disable or park. Drive TX at the UART idle level (high) and hold it through
 * light sleep; with the rail cut, drive low instead so the dead receiver isn't
 * back-fed through its input clamps. RX gets a matching pull so it can't float
 * either way. gpsUartInstall's uart_set_pin takes the pins back over. */
static void gpsParkPins(void) {
    if (CONFIG_GPS_TX_PIN >= 0) {
        gpio_config_t io = {};
        io.pin_bit_mask = 1ULL << CONFIG_GPS_TX_PIN;
        io.mode         = GPIO_MODE_OUTPUT;
        gpio_config(&io);
        gpio_set_level((gpio_num_t)CONFIG_GPS_TX_PIN, s_powered ? 1 : 0);
        gpio_sleep_sel_dis((gpio_num_t)CONFIG_GPS_TX_PIN);
    }
    if (CONFIG_GPS_RX_PIN >= 0) {
        gpio_config_t io = {};
        io.pin_bit_mask  = 1ULL << CONFIG_GPS_RX_PIN;
        io.mode          = GPIO_MODE_INPUT;
        io.pull_up_en    = s_powered ? GPIO_PULLUP_ENABLE  : GPIO_PULLUP_DISABLE;
        io.pull_down_en  = s_powered ? GPIO_PULLDOWN_DISABLE : GPIO_PULLDOWN_ENABLE;
        gpio_config(&io);
    }
}

/* ─────────────── PPS ─────────────── */

static void IRAM_ATTR gpsPpsIsr(void*) {
    s_ppsEdgeUs = esp_timer_get_time();
    s_ppsCount++;
}

static void gpsPpsInit(void) {
    if (CONFIG_GPS_PPS_PIN < 0) return;
    gpio_config_t io = {};
    io.pin_bit_mask = 1ULL << CONFIG_GPS_PPS_PIN;
    io.mode         = GPIO_MODE_INPUT;
    io.pull_up_en   = GPIO_PULLUP_DISABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type    = GPIO_INTR_POSEDGE;
    gpio_config(&io);
    if (spiHelperEnsureGpioIsr(0) != ESP_OK) {   /* one install for the whole app */
        warn("PPS: no GPIO ISR service — falling back to the estimated lag");
        return;
    }
    if (gpio_isr_handler_add((gpio_num_t)CONFIG_GPS_PPS_PIN, gpsPpsIsr, nullptr) == ESP_OK)
        info("PPS on GPIO%d", CONFIG_GPS_PPS_PIN);
}

/* ─────────────── NMEA helpers ─────────────── */

/* "$....*HH" with HH = XOR of every byte between '$' and '*'. */
static bool nmeaChecksumOk(std::string_view s) {
    if (s.size() < 4 || s.front() != '$') return false;
    size_t star = s.rfind('*');
    if (star == std::string_view::npos || star + 3 > s.size()) return false;
    uint8_t sum = 0;
    for (size_t i = 1; i < star; i++) sum ^= (uint8_t)s[i];
    uint8_t want = (uint8_t)strtol(std::string(s.substr(star + 1, 2)).c_str(), nullptr, 16);
    return sum == want;
}

/* Split the body (between '$' and '*') into comma fields. */
static std::vector<std::string_view> nmeaFields(std::string_view s) {
    std::vector<std::string_view> f;
    size_t star = s.rfind('*');
    std::string_view body = s.substr(1, (star == std::string_view::npos ? s.size() : star) - 1);
    size_t start = 0;
    for (;;) {
        size_t c = body.find(',', start);
        f.push_back(body.substr(start, c == std::string_view::npos ? std::string_view::npos : c - start));
        if (c == std::string_view::npos) break;
        start = c + 1;
    }
    return f;
}

static double toD(std::string_view v) {
    return v.empty() ? 0.0 : strtod(std::string(v).c_str(), nullptr);
}
static int toI(std::string_view v) {
    return v.empty() ? 0 : (int)strtol(std::string(v).c_str(), nullptr, 10);
}

/* ddmm.mmmm + hemisphere -> signed decimal degrees. */
static double toDegrees(std::string_view v, std::string_view hemi) {
    if (v.empty()) return 0.0;
    double raw = toD(v);
    double deg = std::floor(raw / 100.0);
    double min = raw - deg * 100.0;
    double dd  = deg + min / 60.0;
    if (!hemi.empty() && (hemi[0] == 'S' || hemi[0] == 'W')) dd = -dd;
    return dd;
}

/* The sentence type is the last 3 chars of the talker+type token (GGA/RMC/...),
 * so we match on those regardless of the GP/GN/GL/GA/GB talker prefix. */
static bool typeIs(std::string_view tok, const char* type3) {
    return tok.size() >= 3 && tok.compare(tok.size() - 3, 3, type3) == 0;
}

/* Fold one checksum-valid sentence into the working fix. Returns true if it was
 * a sentence type we understand (used by autobaud to confirm a live receiver). */
static bool nmeaApply(std::string_view line, GpsFix& fix) {
    auto f = nmeaFields(line);
    if (f.empty()) return false;
    std::string_view t = f[0];

    if (typeIs(t, "RMC") && f.size() >= 10) {
        fix.valid = (!f[2].empty() && f[2][0] == 'A');
        // hhmmss(.sss)
        if (f[1].size() >= 6) {
            fix.hh = toI(f[1].substr(0, 2)); fix.mi = toI(f[1].substr(2, 2));
            fix.se = toI(f[1].substr(4, 2));
            /* sub-second fraction → ms: ".5"=500, ".05"=50, ".250"=250 */
            fix.ms = 0;
            if (f[1].size() > 7 && f[1][6] == '.') {
                std::string_view frac = f[1].substr(7);
                int scale = 100;
                for (size_t i = 0; i < frac.size() && scale > 0; i++) {
                    if (frac[i] < '0' || frac[i] > '9') break;
                    fix.ms += (frac[i] - '0') * scale; scale /= 10;
                }
            }
            fix.hasTime  = true;
            fix.timeRxUs = esp_timer_get_time();   /* anchor for lag accounting */
        }
        if (fix.valid) {
            fix.lat = toDegrees(f[3], f[4]);
            fix.lon = toDegrees(f[5], f[6]);
            fix.hasPos = true;
            fix.speedKmh  = toD(f[7]) * 1.852;   /* knots -> km/h */
            fix.courseDeg = toD(f[8]);
            fix.lastFixUs = esp_timer_get_time();
        }
        if (f[9].size() >= 6) {              // ddmmyy
            fix.dy = toI(f[9].substr(0, 2)); fix.mo = toI(f[9].substr(2, 2));
            fix.yr = 2000 + toI(f[9].substr(4, 2)); fix.hasDate = true;
        }
        return true;
    }
    if (typeIs(t, "GGA") && f.size() >= 12) {
        fix.quality  = toI(f[6]);
        fix.satsUsed = toI(f[7]);
        fix.hdop     = toD(f[8]);
        if (!f[2].empty()) { fix.lat = toDegrees(f[2], f[3]);
                             fix.lon = toDegrees(f[4], f[5]); fix.hasPos = true; }
        fix.altMsl = toD(f[9]);
        fix.geoid  = toD(f[11]);
        return true;
    }
    if (typeIs(t, "GSA") && f.size() >= 18) {
        fix.fixType = toI(f[2]);             /* 1 none / 2 2D / 3 3D */
        fix.pdop    = toD(f[15]);
        fix.hdop    = toD(f[16]);
        fix.vdop    = toD(f[17]);
        return true;
    }
    if (typeIs(t, "GSV") && f.size() >= 4) {
        /* GSV is per-constellation (GP/GL/GA/GB...), each talker sending N
         * messages that all repeat its in-view count. Count it once — on this
         * talker's first message — and sum across talkers for a true total. The
         * accumulator is zeroed per epoch in drainUart(). */
        if (toI(f[2]) == 1) fix.satsInView += toI(f[3]);
        // per-sat groups of 4: prn, elev, azim, snr
        for (size_t i = 7; i < f.size(); i += 4) {
            int snr = toI(f[i]);
            if (snr > fix.snrMax) fix.snrMax = snr;
        }
        return true;
    }
    if (typeIs(t, "VTG") && f.size() >= 8) {
        if (!f[1].empty()) fix.courseDeg = toD(f[1]);
        if (!f[7].empty()) fix.speedKmh  = toD(f[7]);   /* already km/h */
        return true;
    }
    return false;
}

/* ─────────────── UART ─────────────── */

static bool gpsUartInstall(int baud) {
    uart_config_t cfg = {};
    cfg.baud_rate  = baud;
    cfg.data_bits  = UART_DATA_8_BITS;
    cfg.parity     = UART_PARITY_DISABLE;
    cfg.stop_bits  = UART_STOP_BITS_1;
    cfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;
    if (uart_driver_install(GPS_UART, kUartRxBuf, 0, 0, nullptr, 0) != ESP_OK)
        return false;
    uart_param_config(GPS_UART, &cfg);
    /* -1 (unwired TX) is UART_PIN_NO_CHANGE — commands then go nowhere,
     * harmlessly; RX-only operation still parses fine. */
    uart_set_pin(GPS_UART, CONFIG_GPS_TX_PIN, CONFIG_GPS_RX_PIN,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    return true;
}

static void gpsUartUninstall(void) {
    if (!uart_is_driver_installed(GPS_UART)) return;
    uart_driver_delete(GPS_UART);
    /* Hand the TX pin back to the GPIO reservation pool ourselves. The UART
     * driver builds its release mask in a uint32_t (uart_release_pin), so
     * BIT64(pin) truncates to zero for any pin >= 32 and the reservation
     * outlives the driver. The next uart_set_pin then finds the pin taken and
     * warns "GPIO n is not usable, maybe used by others" — once per autobaud
     * candidate — while configuring the pad correctly anyway. Revoking only
     * what we reserved is safe: the driver is gone and the pin is ours. */
    if (CONFIG_GPS_TX_PIN >= 32)
        esp_gpio_revoke(BIT64(CONFIG_GPS_TX_PIN));
}

/* ─────────────── standby / wake ─────────────── */

/* UBX-RXM-PMREQ v0 payload: infinite duration, flags = backup|force, wakeup
 * source = uartrx — u-blox M10 software backup that revives on a UART RX edge. */
static const uint8_t kUbxPmreqBackup[16] = {
    0x00,                   /* version 0 */
    0x00, 0x00, 0x00,       /* reserved */
    0x00, 0x00, 0x00, 0x00, /* duration 0 = until wakeup */
    0x06, 0x00, 0x00, 0x00, /* flags: backup (0x02) | force (0x04) */
    0x08, 0x00, 0x00, 0x00, /* wakeupSources: uartrx (0x08) */
};

/* Frame + Fletcher-checksum a UBX message and write it. */
static void ubxSend(uint8_t cls, uint8_t id, const uint8_t* payload, size_t len) {
    uint8_t hdr[6] = { 0xB5, 0x62, cls, id, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8) };
    uint8_t a = 0, b = 0;
    for (size_t i = 2; i < 6; i++) { a += hdr[i]; b += a; }
    for (size_t i = 0; i < len; i++) { a += payload[i]; b += a; }
    uint8_t ck[2] = { a, b };
    uart_write_bytes(GPS_UART, hdr, sizeof(hdr));
    if (len) uart_write_bytes(GPS_UART, payload, len);
    uart_write_bytes(GPS_UART, ck, sizeof(ck));
}

/* Frame "$<body>*<XOR-checksum>\r\n" (e.g. body "PMTK225,4") and write it. */
static void nmeaSend(const char* body) {
    uint8_t ck = 0;
    for (const char* p = body; *p; p++) ck ^= (uint8_t)*p;
    char buf[64];
    int n = snprintf(buf, sizeof(buf), "$%s*%02X\r\n", body, ck);
    if (n > 0) uart_write_bytes(GPS_UART, buf, n);
}

/* A UART RX edge wakes a u-blox out of software backup; harmless noise to a
 * fresh receiver. Sent at the top of each autobaud candidate.
 *
 * Where the board wires the L76K's FORCE_ON line (CONFIG_GPS_FORCE_PIN), a
 * pulse HIGH first — that is the only wake an L76K in deep backup answers to.
 * Pulsed and then released: held high it forces full-power mode, and the
 * standby on disable would save nothing. */
static void gpsWake(void) {
    if (CONFIG_GPS_FORCE_PIN >= 0) {
        gpio_set_direction((gpio_num_t)CONFIG_GPS_FORCE_PIN, GPIO_MODE_OUTPUT);
        gpio_set_level((gpio_num_t)CONFIG_GPS_FORCE_PIN, 1);
        vTaskDelay(pdMS_TO_TICKS(20));
        /* Release to input with BOTH pulls off — not gpio_reset_pin, whose
         * reset state includes the internal pull-up, and an L76K with FORCE_ON
         * held high is forced into full-power mode, turning every deep-backup
         * command sent afterwards into a no-op. */
        gpio_config_t io = {};
        io.pin_bit_mask = 1ULL << CONFIG_GPS_FORCE_PIN;
        io.mode         = GPIO_MODE_INPUT;
        io.pull_up_en   = GPIO_PULLUP_DISABLE;
        io.pull_down_en = GPIO_PULLDOWN_DISABLE;
        gpio_config(&io);
    }
    const uint8_t wake[2] = { 0xFF, 0xFF };
    uart_write_bytes(GPS_UART, wake, sizeof(wake));
    s_asleep = false;
}

/* Put the detected receiver into its deepest reachable low-power state, then let
 * the caller drop the UART. */
static void gpsStandby(void) {
    if (s_baud == 38400) {            /* u-blox M10 — UART-wakeable software backup */
        ubxSend(0x02, 0x41, kUbxPmreqBackup, sizeof(kUbxPmreqBackup));
        info("u-blox software backup (wakes on UART)");
    } else if (s_baud == 9600) {
        /* The L76K's core is a CASIC AT6558: it speaks $PCAS and silently
         * ignores MTK's $PMTK dialect — a $PMTK225,4 alone leaves it tracking
         * at ~20 mA behind a gps.state that says standby. Send both dialects;
         * each chipset discards the other's. PCAS12 is a TIMER (65535 s
         * ceiling), so the task re-arms it while the receiver stays disabled
         * on a live rail (see gpsTaskMain). */
        nmeaSend("PCAS12,65535");
        nmeaSend("PMTK225,4");
        s_standbyUs = esp_timer_get_time();
        s_needsPowerCycle = CONFIG_GPS_FORCE_PIN < 0;
        if (s_needsPowerCycle) info("L76K standby (wakes on its own timer or a power cycle)");
        else                   info("L76K standby (FORCE pin wakes it)");
    }
    uart_wait_tx_done(GPS_UART, pdMS_TO_TICKS(100));   /* flush before drop */
    s_asleep = true;
}

/* Tune the receiver's fix cadence to s_interval:
 *   0      → continuous tracking (PSM off, full power), 1 Hz measurement rate
 *   1..10  → PSM cyclic tracking (PSMCT) at that period in seconds — the chip
 *            low-power-tracks between fixes (M10 interface manual §3.6.2)
 * Only the u-blox M10 understands the UBX configuration interface; the L76K has
 * no UBX PSM, so for it s_interval stays a pure publish throttle and we send
 * nothing here. Written to the RAM layer only — re-sent on every (re-)enable and
 * on a live interval change, so it needn't survive a power cycle.
 *
 * One UBX-CFG-VALSET carries the key/value pairs in order; OPERATEMODE goes last
 * because u-blox requires it set after the keys it depends on. Key IDs encode the
 * value width (0x30…=U2/2 B, 0x20…=E1/1 B); little-endian throughout. */
static void gpsApplyRate(void) {
    if (s_baud != 38400) return;          /* not a u-blox M10 — nothing to tune */

    uint16_t measMs = (uint16_t)((s_interval == 0 ? 1 : s_interval) * 1000); /* RATE-MEAS, ms */
    uint8_t  mode   = (s_interval == 0) ? 0x00 : 0x02;                       /* FULL : PSMCT */

    const uint8_t pl[] = {
        0x00,                   /* version */
        0x01,                   /* layers: RAM */
        0x00, 0x00,             /* reserved */
        0x01, 0x00, 0x21, 0x30, (uint8_t)(measMs & 0xFF), (uint8_t)(measMs >> 8), /* CFG-RATE-MEAS  (U2, ms) */
        0x02, 0x00, 0x21, 0x30, 0x01, 0x00,                                       /* CFG-RATE-NAV = 1 (U2) */
        0x05, 0x00, 0xd0, 0x30, 0x00, 0x00,                                       /* CFG-PM-ONTIME = 0 (U2, enter POT asap) */
        0x01, 0x00, 0xd0, 0x20, mode,                                             /* CFG-PM-OPERATEMODE (E1) — last */
    };
    ubxSend(0x06, 0x8a, pl, sizeof(pl));
    if (s_interval == 0) info("rate: continuous tracking (1 Hz)");
    else                 info("rate: PSMCT, %d s update period", s_interval);
}

/* Try each candidate baud; lock on the first that produces a checksum-valid,
 * recognized NMEA sentence. Returns the locked baud or 0. */
static int gpsAutobaud(void) {
    for (int baud : kBauds) {
        gpsUartUninstall();
        if (!gpsUartInstall(baud)) continue;
        gpsWake();   /* revive a u-blox in software backup; the listen window
                      * below covers its ~0.5-1 s restart */

        std::string line;
        uint8_t buf[256];
        int64_t deadline = esp_timer_get_time() + (int64_t)kAutobaudMs * 1000;
        GpsFix probe;
        while (esp_timer_get_time() < deadline) {
            int n = uart_read_bytes(GPS_UART, buf, sizeof(buf), pdMS_TO_TICKS(100));
            for (int i = 0; i < n; i++) {
                char c = (char)buf[i];
                if (c == '\n') {
                    while (!line.empty() && (line.back() == '\r')) line.pop_back();
                    if (nmeaChecksumOk(line) && nmeaApply(line, probe)) {
                        info("detected NMEA @ %d baud", baud);
                        return baud;
                    }
                    line.clear();
                } else if (c == '$') {
                    line.assign(1, c);     /* resync on every sentence start */
                } else if (!line.empty() && line.size() < 120) {
                    line.push_back(c);
                }
            }
        }
    }
    gpsUartUninstall();
    return 0;
}

/* ─────────────── publish ─────────────── */

static const char* modelForBaud(int baud) {
    if (baud == 38400) return "u-blox MIA-M10Q";
    if (baud == 9600)  return "Quectel L76K";
    return "unknown";
}

static void setF(const char* key, double v, int prec) {
    char b[32];
    snprintf(b, sizeof(b), "%.*f", prec, v);
    storageSet(key, b);
}

/* tm (UTC) -> Unix epoch. newlib ships no timegm, and mktime honours the
 * device's configured TZ — so convert directly (days-from-civil, proleptic
 * Gregorian; Howard Hinnant's algorithm). */
static time_t utcToEpoch(const struct tm& t) {
    int      y = t.tm_year + 1900;
    unsigned m = t.tm_mon + 1;
    unsigned d = t.tm_mday;
    y -= m <= 2;
    int64_t  era = (y >= 0 ? y : y - 399) / 400;
    unsigned yoe = (unsigned)(y - era * 400);
    unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    int64_t  days = era * 146097 + (int64_t)doe - 719468;
    return (time_t)(days * 86400 + t.tm_hour * 3600 + t.tm_min * 60 + t.tm_sec);
}

/* Log a clock correction at a level scaled to its magnitude (the brief's tiers):
 *   < 100 ms verbose · 100 ms–5 s debug · 5–60 s info · > 60 s warn. */
static void logTimeUpdate(const char* src, int64_t deltaUs) {
    int64_t a  = deltaUs < 0 ? -deltaUs : deltaUs;
    long    ms = (long)(deltaUs / 1000);
    double  s  = deltaUs / 1e6;
    if      (a < 100000)   verb("%s time update %+ld ms",  src, ms);
    else if (a < 5000000)  dbg ("%s time update %+ld ms",  src, ms);
    else if (a < 60000000) info("%s time update %+.1f s",  src, s);
    else                   warn("%s time update %+.1f s",  src, s);
}

/* Claim the system clock, or hand it back. We own it only while it is valid
 * AND we have seen GPS time within the staleness window; otherwise — clock
 * invalid, gone stale, or the user pinned us off — we release it. The claim is
 * published on the storage bus as sys.time.ext (1 = a local authority owns the
 * clock); ntp subscribes and parks SNTP while it's set. Going through storage
 * keeps GPS free of any compile-time dependency on net — with no net staged
 * there's simply no subscriber, and GPS owns the clock outright. Mirrors the
 * last decision so we only write on a change. */
static void clockOwnershipReconcile(void) {
    bool desired;
    if (s_ignoreClock) {
        desired = false;
    } else {
        bool    valid = time(nullptr) >= kValidEpoch;
        int64_t age   = esp_timer_get_time() - s_lastGpsDisciplineUs;
        int64_t stale = (s_rtcPresent == 1) ? kNtpStaleRtcUs : kNtpStaleNoRtcUs;
        bool    fresh = s_lastGpsDisciplineUs != 0 && age <= stale;
        desired = valid && fresh;
    }
    if (desired != s_ownsClock) {
        storageSet("sys.time.ext", desired ? 1 : 0);
        s_ownsClock = desired;
        dbg("clock %s", desired ? "claimed (GPS time)" : "released");
    }
}

/* Discipline the system clock from the current fix's UTC date+time. Caller has
 * already decided the fix qualifies. Every pass — stepped or within tolerance —
 * bumps sys.time.disciplined, the "a live authority just validated the clock"
 * signal an RTC keeper defers to (and mirrors the chip from). */
static void gpsDisciplineFromGps(void) {
    struct tm tmv = {};
    tmv.tm_year = s_fix.yr - 1900;
    tmv.tm_mon  = s_fix.mo - 1;
    tmv.tm_mday = s_fix.dy;
    tmv.tm_hour = s_fix.hh;
    tmv.tm_min  = s_fix.mi;
    tmv.tm_sec  = s_fix.se;
    time_t epoch = utcToEpoch(tmv);              /* fix time is UTC */
    if (epoch < kValidEpoch) return;             /* before 2025-01-01 = bogus, ignore */

    /* With a PPS line the second boundary is a hardware event rather than an
     * estimate: the edge is the top of the second this sentence names, so
     * now = that second + however long since the edge. Only while the fix is
     * valid — receivers pulse before lock, with useless accuracy — and only for
     * an edge that preceded the sentence by less than a second, since anything
     * older belongs to a different second. */
    int64_t nowMonoUs = esp_timer_get_time();
    int64_t edgeUs    = s_ppsEdgeUs;
    int64_t sinceEdge = nowMonoUs - edgeUs;
    bool    usePps    = CONFIG_GPS_PPS_PIN >= 0 && edgeUs != 0 && s_fix.valid &&
                        edgeUs <= s_fix.timeRxUs && (s_fix.timeRxUs - edgeUs) < 1000000 &&
                        sinceEdge < 1500000;

    int64_t gpsUs;
    if (usePps) {
        gpsUs = (int64_t)epoch * 1000000 + sinceEdge;
        /* What the static estimate was guessing at, now measured: how long the
         * receiver's solution plus the serial path takes from the second's edge
         * to the sentence being in our hands. */
        storageSet("gps.lag_ms", (int)((s_fix.timeRxUs - edgeUs) / 1000));
        s_ppsUsed = edgeUs;
    } else {
        /* fix instant + receiver's own sub-second + static pipeline lag + however
         * long since we parsed the sentence = true UTC now. */
        gpsUs = (int64_t)epoch * 1000000 + (int64_t)s_fix.ms * 1000
              + gpsPipelineLagUs(s_baud)
              + (nowMonoUs - s_fix.timeRxUs);
    }

    struct timeval nowTv; gettimeofday(&nowTv, nullptr);
    int64_t nowUs = (int64_t)nowTv.tv_sec * 1000000 + nowTv.tv_usec;
    int64_t delta = gpsUs - nowUs;               /* +ve: system is behind GPS */
    bool    sysInvalid = nowUs < (int64_t)kValidEpoch * 1000000;

    logTimeUpdate(usePps ? "GPS+PPS" : "GPS", delta);

    /* Step only when worthwhile — settimeofday is a jump, and without PPS the
     * sub-250 ms residual is serial jitter not worth chasing. A PPS-derived
     * time has no such floor, so chase it much further down. Always step a
     * still-invalid clock. */
    int64_t stepThresh = usePps ? kStepThreshPpsUs : kStepThreshUs;
    if (sysInvalid || (delta < 0 ? -delta : delta) >= stepThresh) {
        struct timeval tv = { .tv_sec  = (time_t)(gpsUs / 1000000),
                              .tv_usec = (suseconds_t)(gpsUs % 1000000) };
        settimeofday(&tv, nullptr);
    }
    storageSet("sys.time.valid", 1);
    storageSet("sys.time.disciplined", ++s_disciplineSeq);

    s_lastGpsDisciplineUs = esp_timer_get_time();
    clockOwnershipReconcile();
}

/* Once a minute: refresh the rtc.present cache and reconcile ntp ownership as
 * the GPS-staleness window expires. Runs whether or not the receiver is up —
 * a claimed clock must still be released when GPS goes quiet. */
static void gpsHeartbeat(void) {
    s_rtcPresent = storageGetInt("rtc.present", 0);
    clockOwnershipReconcile();
}

static void publishFix(void) {
    const char* fixStr = (s_fix.fixType >= 3) ? "3D"
                       : (s_fix.fixType == 2) ? "2D" : "none";
    bool haveFix = s_fix.valid && s_fix.hasPos && s_fix.fixType >= 2;
    if (haveFix) s_hadFix = true;   /* the motion assist will not park before this */

    storageBegin();
    storageSet("gps.state", haveFix ? "fix" : "acquiring");
    storageSet("gps.fix",   fixStr);
    storageSet("gps.quality", s_fix.quality);

    if (s_fix.hasPos) {
        setF("gps.lat", s_fix.lat, 6);
        setF("gps.lon", s_fix.lon, 6);
    } else {
        storageSet("gps.lat", "");
        storageSet("gps.lon", "");
    }
    setF("gps.alt",    s_fix.altMsl,   1);
    setF("gps.geoid",  s_fix.geoid,    1);
    setF("gps.speed",  s_fix.speedKmh, 1);
    setF("gps.course", s_fix.courseDeg, 1);
    storageSet("gps.sats_used", s_fix.satsUsed);
    storageSet("gps.sats_view", s_fix.satsInView);
    setF("gps.hdop", s_fix.hdop, 2);
    setF("gps.vdop", s_fix.vdop, 2);
    setF("gps.pdop", s_fix.pdop, 2);
    storageSet("gps.snr", s_fix.snrMax);

    if (s_fix.hasDate && s_fix.hasTime) {
        char ts[24];
        snprintf(ts, sizeof(ts), "%04d-%02d-%02d %02d:%02d:%02d",
                 s_fix.yr, s_fix.mo, s_fix.dy, s_fix.hh, s_fix.mi, s_fix.se);
        storageSet("gps.utc", ts);
    } else {
        storageSet("gps.utc", "");
    }

    if (s_fix.lastFixUs) {
        int ageS = (int)((esp_timer_get_time() - s_fix.lastFixUs) / 1000000);
        storageSet("gps.fix_age", ageS);
    } else {
        storageSet("gps.fix_age", -1);
    }
    storageEnd();

    /* Discipline the system clock from GPS, unless pinned off. While the clock
     * is invalid we take any valid date+time (no sats/position needed — the
     * receiver streams time before it locks); once valid we trust only a real
     * positioned fix. The step threshold in gpsDisciplineFromGps() keeps this
     * from churning when re-run every publish. */
    if (!s_ignoreClock && s_fix.hasDate && s_fix.hasTime) {
        bool sysInvalid = time(nullptr) < kValidEpoch;
        if (sysInvalid || haveFix)
            gpsDisciplineFromGps();
    }
}

static void publishModel(const char* state, const char* model, int baud) {
    storageBegin();
    storageSet("gps.state", state);
    storageSet("gps.model", model);
    storageSet("gps.baud",  baud);
    storageEnd();
}

/* ─────────────── motion assist ─────────────── */
#if CONFIG_STRADDLE_IMU

/* How long the motion oracle may go quiet before we stop believing it. It
 * republishes on a 10 s heartbeat even when nothing changes, so a minute of
 * silence is a dead task or a dead part — and a silent oracle must never strand
 * the receiver in standby. */
static constexpr int32_t kImuStaleS = 60;

static volatile int32_t s_imuHeardS   = 0;   /* esp_timer seconds of the last imu.* change */
static int              s_imuSeenCount = -1; /* last imu.motion counter we acted on */
static int64_t          s_lastMovingUs = 0;

/* Parking is only safe where the receiver can be woken again. An L76K goes into
 * a backup only its FORCE_ON pin leaves, so on a board that doesn't wire that
 * pin, parking would cost the fix until the next power cycle. */
static bool gpsCanPark(void) {
    return s_baud == 38400 || CONFIG_GPS_FORCE_PIN >= 0;
}

static void gpsPark(void) {
    if (!s_running || s_parked) return;
    gpsStandby();                 /* the chip's own standby — the rail stays up, so
                                   * the ephemeris survives and the return is a hot
                                   * start rather than a 30 s cold one */
    gpsUartUninstall();
    gpsParkPins();   /* a floating TX edge would wake the receiver right back */
    s_running = false;
    s_parked  = true;
    publishModel("parked (still)", modelForBaud(s_baud), s_baud);
    info("still for %d min — GPS parked (keeping last fix)", s_quietS / 60);
}

static void gpsUnpark(const char* why) {
    if (!s_parked) return;
    s_parked = false;
    if (!s_enabled) return;
    if (!gpsUartInstall(s_baud)) { warn("resume: UART would not install"); return; }
    gpsWake();                    /* UART edge for a u-blox, FORCE pulse for an L76K */
    s_needsPowerCycle = false;
    s_running        = true;
    s_lastPublishUs  = 0;
    gpsApplyRate();
    publishModel("acquiring", modelForBaud(s_baud), s_baud);
    info("%s — GPS resuming", why);
}

/* Runs on every task pass. The oracle is storage-bus only: imu.moving is the
 * level, imu.motion the counter that a consumer which was asleep through the
 * edge can still see. */
static void gpsMotionTick(void) {
    int64_t now = esp_timer_get_time();

    /* Every reason not to park is also a reason to leave a parked receiver:
     * assist switched off, no sensor, or a sensor that has gone quiet. */
    bool assistUsable = s_imuAssist && s_quietS > 0 &&
                        storageGetInt("imu.present", 0) != 0 &&
                        (s_imuHeardS != 0 &&
                         (int32_t)(now / 1000000) - s_imuHeardS <= kImuStaleS);
    if (!assistUsable) {
        if (s_parked) gpsUnpark(!s_imuAssist ? "assist off" : "motion sensor quiet");
        return;
    }

    bool moving = storageGetInt("imu.moving", 1) != 0;
    int  count  = storageGetInt("imu.motion", 0);
    if (moving || count != s_imuSeenCount) {
        s_imuSeenCount = count;
        s_lastMovingUs = now;
        if (s_parked) gpsUnpark("motion detected");
        return;
    }

    if (!s_running || s_parked || !s_enabled) return;
    if (!s_hadFix) return;                    /* a node that booted parked still needs one fix */
    if (!gpsCanPark()) return;                /* an L76K we could not wake again */
    if (s_lastMovingUs == 0) s_lastMovingUs = now;
    if (now - s_lastMovingUs >= (int64_t)s_quietS * 1000000) gpsPark();
}

static void onImuChange(const char* /*key*/, const char* /*val*/) {
    s_imuHeardS = (int32_t)(esp_timer_get_time() / 1000000);
    if (s_task) xTaskNotifyGive(s_task);
}
#endif  /* CONFIG_STRADDLE_IMU */

/* ─────────────── config ─────────────── */

static void applyConfig(void) {
    int newInterval = storageGetInt("s.gps.interval", 5);
    if (newInterval < 0)  newInterval = 0;     /* 0 = continuous */
    if (newInterval > 10) newInterval = 10;    /* PSMCT tops out at 10 s */

    s_enabled     = storageGetInt("s.gps.enable", 0) != 0;
    s_ignoreClock = storageGetInt("s.gps.ignore_clock", 0) != 0;
    s_powerFollows = storageGetInt("s.gps.power", 1) != 0;
#if CONFIG_STRADDLE_IMU
    s_imuAssist   = storageGetInt("s.gps.imu_assist", 1) != 0;
    int quietMin  = storageGetInt("s.gps.quiet_min", 10);
    if (quietMin < 1)   quietMin = 1;
    if (quietMin > 120) quietMin = 120;
    s_quietS      = quietMin * 60;
#endif

    if (!s_enabled) {
        s_interval = newInterval;
        s_parked   = false;
        if (s_running) {
            gpsStandby();              /* backup the chip before dropping the line */
            gpsUartUninstall();
            s_running = false;
        } else if (!s_asleep && s_powered && CONFIG_GPS_RX_PIN >= 0 &&
                   !s_needsPowerCycle && !(s_powerFollows && gpsHasPowerSwitch())) {
            /* Disabled without ever running this boot (enable=0 at power-on):
             * the board raises the rail before storage is readable, so the
             * receiver is tracking at full power with nobody listening — and
             * the standby above only ever went to a receiver that was running.
             * Find it once and put it into backup. A receiver we backed up
             * last boot is revived by the probe's own wake edge and lands
             * back in backup; one the probe cannot wake was asleep already.
             * Skipped when the rail is about to be cut below — that IS the
             * standby. */
            pmLockAcquire(s_pmLock);
            int baud = gpsAutobaud();
            pmLockRelease(s_pmLock);
            if (baud) { s_baud = baud; gpsStandby(); }
            else      s_asleep = true;   /* absent, or in a backup no probe wakes */
            gpsUartUninstall();
        }
        /* The supply follows enable (s.gps.power, the default): off means the
         * rail is cut. Where the board's switch keeps the backup rail the next
         * enable is still a hot start; a board without that guarantee pays a
         * cold start, which is the trade s.gps.power=0 exists to refuse. */
        if (s_powerFollows && gpsHasPowerSwitch() && s_powered && gpsPowerSet(false)) {
            publishModel("off (unpowered)", s_baud ? modelForBaud(s_baud) : "-", s_baud);
            info("disabled (supply cut)");
        } else if (s_baud) {
            publishModel("standby", modelForBaud(s_baud), s_baud);
            info("disabled (standby)");
        } else {
            publishModel("off", s_baud ? modelForBaud(s_baud) : "-", s_baud);
        }
        gpsParkPins();   /* the UART is down either way — no floating lines into the receiver */
        return;
    }
    if (!s_powered) {
        gpsPowerSet(true);
        vTaskDelay(pdMS_TO_TICKS(200));   /* rail settle before the receiver is asked anything */
        s_needsPowerCycle = false;        /* fresh supply = fresh chip */
    }
#if CONFIG_STRADDLE_IMU
    if (s_parked) { gpsUnpark("re-enabled"); return; }
#endif
    if (s_running) {
        /* Already up: the only thing that can change here is the interval. Re-tune
         * the receiver live (continuous ↔ PSMCT / new period) and re-arm publishing
         * so the new cadence takes effect at once. */
        if (newInterval != s_interval) {
            s_interval = newInterval;
            gpsApplyRate();
            s_lastPublishUs = 0;
        }
        return;
    }
    s_interval = newInterval;

    if (CONFIG_GPS_RX_PIN < 0) {
        /* The board staged the straddle but wired no receiver (or forgot the
         * kconfig: block). Nothing to listen to. */
        warn("no GPS RX pin configured (CONFIG_GPS_RX_PIN) — receiver not wired");
        publishModel("not wired", "not wired", 0);
        return;
    }

    if (s_needsPowerCycle) {
        /* An L76K we put into FORCE-pin-only backup can't be revived over the
         * UART — surface the message the user asked for. */
        warn("GPS in deep backup — power-cycle the device to use it again");
        publishModel("power-cycle to wake", modelForBaud(s_baud), s_baud);
        return;
    }

    publishModel("detecting", "detecting...", 0);
    /* Hold off light sleep across autobaud only. The UART runs on the APB clock
     * and the detect loop blocks in uart_read_bytes, so tickless idle would gate
     * the UART mid-listen and drop the NMEA stream — the receiver reads as absent
     * at every baud. A locked-on receiver tolerates light sleep, so this covers
     * just the detect window (previously masked by WiFi's pre-connect scan lock,
     * until WiFi bring-up was deferred past the boot storm). */
    pmLockAcquire(s_pmLock);
    s_baud = gpsAutobaud();
    pmLockRelease(s_pmLock);
    if (s_baud == 0) {
        warn("GPS not detected");
        publishModel("not detected", "not detected", 0);
        gpsParkPins();
        return;
    }
    s_running = true;
    s_fix = GpsFix{};
    s_line.clear();
    s_lastPublishUs = 0;
    gpsApplyRate();   /* tune the just-locked receiver to the configured cadence */
    publishModel("acquiring", modelForBaud(s_baud), s_baud);
    info("up: %s @ %d baud", modelForBaud(s_baud), s_baud);
}

static void onCfgChange(const char* /*key*/, const char* /*val*/) {
    s_cfgDirty = true;
    if (s_task) xTaskNotifyGive(s_task);
}

/* ─────────────── drain ─────────────── */

static void drainUart(void) {
    uint8_t buf[256];
    int n = uart_read_bytes(GPS_UART, buf, sizeof(buf), 0);
    if (n <= 0) return;
    /* Fresh batch (~one 1 Hz epoch): recompute the per-epoch aggregates that
     * span multiple sentences (in-view count, best C/N0) from scratch. */
    s_fix.satsInView = 0;
    s_fix.snrMax     = 0;
    do {
        for (int i = 0; i < n; i++) {
            char c = (char)buf[i];
            if (c == '\n') {
                while (!s_line.empty() && s_line.back() == '\r') s_line.pop_back();
                if (nmeaChecksumOk(s_line)) nmeaApply(s_line, s_fix);
                s_line.clear();
            } else if (c == '$') {
                s_line.assign(1, c);                 /* resync on sentence start */
            } else if (s_line.size() >= 120) {
                s_line.clear();                       /* runaway line, drop it */
            } else if (!s_line.empty()) {
                s_line.push_back(c);
            }
        }
        if (n < (int)sizeof(buf)) break;             /* drained what was buffered */
        n = uart_read_bytes(GPS_UART, buf, sizeof(buf), 0);
    } while (n > 0);
}

/* ─────────────── CLI ─────────────── */

static void cliGps(const char* args) {
    if (args && strcmp(args, "help") == 0) {
        cliPrintf("  %-*s GNSS status\n",        CLI_HELP_COL, "gps");
        cliPrintf("  %-*s enable/disable GPS\n", CLI_HELP_COL, "gps on|off");
        return;
    }
    if (args && strcmp(args, "on")  == 0) { storageSet("s.gps.enable", 1); cliPrintf("enabled\n");  return; }
    if (args && strcmp(args, "off") == 0) { storageSet("s.gps.enable", 0); cliPrintf("disabled\n"); return; }

    cliPrintf("state:    %s\n", s_running ? (s_fix.valid ? "fix" : "acquiring")
                                          : s_parked  ? "parked (still)"
                                          : (s_enabled ? "not detected" : "off"));
    cliPrintf("model:    %s\n", s_running ? modelForBaud(s_baud) : "-");
    cliPrintf("baud:     %d\n", s_baud);
    if (s_interval == 0) cliPrintf("interval: 0 (continuous)\n");
    else                 cliPrintf("interval: %d s%s\n", s_interval,
                                   s_baud == 38400 ? " (PSMCT)" : "");
    if (s_fix.hasPos)
        cliPrintf("pos:      %.6f, %.6f  alt %.1f m\n",
                  s_fix.lat, s_fix.lon, s_fix.altMsl);
    cliPrintf("fix:      %s  q=%d\n",
              s_fix.fixType >= 3 ? "3D" : s_fix.fixType == 2 ? "2D" : "none", s_fix.quality);
    cliPrintf("sats:     %d used / %d in view  best snr %d dBHz\n",
              s_fix.satsUsed, s_fix.satsInView, s_fix.snrMax);
    cliPrintf("dop:      h=%.2f v=%.2f p=%.2f\n", s_fix.hdop, s_fix.vdop, s_fix.pdop);
    if (CONFIG_GPS_PPS_PIN >= 0)
        cliPrintf("pps:      GPIO%d, %lu pulses%s\n", CONFIG_GPS_PPS_PIN,
                  (unsigned long)s_ppsCount, s_ppsUsed ? " (disciplining)" : "");
    if (gpsHasPowerSwitch())
        cliPrintf("supply:   %s%s\n", s_powered ? "on" : "cut",
                  GPS_POWER_KEEPS_BACKUP ? " (backup rail kept)" : "");
#if CONFIG_STRADDLE_IMU
    cliPrintf("assist:   %s", s_imuAssist ? "on" : "off");
    if (s_imuAssist) cliPrintf(", park after %d min still", s_quietS / 60);
    cliPrintf("\n");
#endif
    if (s_fix.hasDate && s_fix.hasTime)
        cliPrintf("utc:      %04d-%02d-%02d %02d:%02d:%02d\n",
                  s_fix.yr, s_fix.mo, s_fix.dy, s_fix.hh, s_fix.mi, s_fix.se);
}

/* ─────────────── task ─────────────── */

/* Seconds between gps.* publishes. Tracks the configured interval, except a
 * continuous receiver (interval 0, fixing at 1 Hz) publishes every second rather
 * than spamming every drain. */
static int publishPeriodS(void) { return s_interval == 0 ? 1 : s_interval; }

static void gpsTaskMain(void*) {
    info("task up");
    itsClientInit(2);
    storageSubscribeChanges("s.gps", onCfgChange);
#if CONFIG_STRADDLE_IMU
    storageSubscribeChanges("imu", onImuChange);
#endif

    for (;;) {
        if (s_cfgDirty) { s_cfgDirty = false; applyConfig(); }

#if CONFIG_STRADDLE_IMU
        gpsMotionTick();
#endif

        if (s_running) {
            drainUart();
            int64_t now = esp_timer_get_time();
            if (s_lastPublishUs == 0 ||
                now - s_lastPublishUs >= (int64_t)publishPeriodS() * 1000000) {
                publishFix();
                s_lastPublishUs = now;
            }
        }

        /* Heartbeat (rtc.present refresh + ntp-staleness reconcile) runs on its
         * own ≤60 s cadence regardless of whether the receiver is up — a claimed
         * clock must be released even with GPS disabled or undetected. */
        int64_t now = esp_timer_get_time();
        if (s_lastHeartbeatUs == 0 || now - s_lastHeartbeatUs >= kHeartbeatUs) {
            gpsHeartbeat();
            s_lastHeartbeatUs = now;
        }

        /* A CASIC receiver's standby is a timer: left disabled (or parked) on
         * a live rail past the 65535 s ceiling, the chip wakes itself and
         * tracks for nobody. Re-arm at half the ceiling — FORCE pulse first,
         * because a mid-standby CASIC is deaf to the UART (harmless if the
         * timer already expired: the chip is awake and just takes the
         * command). */
        if ((!s_enabled || s_parked) && s_asleep && s_powered &&
            s_baud == 9600 && s_standbyUs && now - s_standbyUs >= kCasicRearmUs) {
            if (gpsUartInstall(s_baud)) {
                gpsWake();
                vTaskDelay(pdMS_TO_TICKS(300));   /* restart before it takes a command */
                gpsStandby();
                gpsUartUninstall();
            }
            gpsParkPins();
        }

        /* Single wait point. Running: wake ≤1 s to drain the 1 Hz stream and to
         * hit the next publish deadline (no IRQ/PPS wired). Otherwise block until
         * a config change — but never longer than the next heartbeat is due. */
        int waitMs = (int)((kHeartbeatUs - (esp_timer_get_time() - s_lastHeartbeatUs)) / 1000);
        if (waitMs < 0) waitMs = 0;
        if (s_running) {
            int64_t toPub = (int64_t)publishPeriodS() * 1000000 -
                            (esp_timer_get_time() - s_lastPublishUs);
            int pubMs = (toPub <= 0) ? 0 : (int)(toPub / 1000);
            if (pubMs > 1000) pubMs = 1000;
            if (pubMs < waitMs) waitMs = pubMs;
        }
        itsPoll(pdMS_TO_TICKS(waitMs));
    }
}

void GpsService::onInit() {
    if (storageGetInt("s.gps.version", 0) < GPS_VERSION) {
        storageBegin();
        storageDefault("s.gps.enable", 1);   /* a board stages this straddle only when the receiver exists → on by default; user owns it after */
        storageDefault("s.gps.interval", 5);   /* 0 = continuous tracking, 1-10 = PSMCT period (s) */
        storageDefault("s.gps.ignore_clock", 0);   /* 1 = don't set the system clock from GPS */
#if CONFIG_STRADDLE_IMU
        storageDefault("s.gps.imu_assist", 1);     /* track only while the device is moving */
        storageDefault("s.gps.quiet_min", 10);     /* minutes of stillness before parking */
#endif
        /* s.gps.power (default 1): the supply follows enable wherever a board
         * owns a switch — the rail cut is the one off no receiver dialect can
         * ignore. Inert without a switch. */
        storageDefault("s.gps.power", 1);
        storageSet("s.gps.version", GPS_VERSION);
        storageEnd();
    }
    cliRegisterCmd("gps", cliGps);
    gpsPpsInit();
    pmLockCreate(PM_NO_LIGHT_SLEEP, "gps", &s_pmLock);
    s_task = spawnTask(gpsTaskMain, TAG, 6144, nullptr, 1, 0, STACK_PSRAM);
}
