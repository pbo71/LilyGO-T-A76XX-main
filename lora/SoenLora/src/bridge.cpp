// Bridge in the hut: XIAO ESP32S3 + Wio-SX1262.
// Receives the sender's packets, sends an ACK, and answers the LTE board (S3) over UART when it raises WAKE.
//
// BRIDGE_SLEEP=0 (env bridge): always awake and always listening, on USB. The window schedule runs in the
//   background and only logs each packet's offset from the expected time, so the prediction can be checked
//   without losing a packet.
// BRIDGE_SLEEP=1 (env bridge-sleep-test, bridge-sleep): deep sleep between fixed listen windows. Wakes on the
//   timer (next window) or on WAKE from the S3 (ext0). See docs/soen-lora-plan.md.
// BRIDGE_LIGHT_SLEEP=1 (env bridge-sleep): light sleep inside the windows too. USB does not survive light sleep, so
//   the test build stays awake while it listens.
#include "soen_radio.h"
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include <esp_sleep.h>
#include <sys/time.h>

#ifndef BRIDGE_SLEEP
#define BRIDGE_SLEEP 0
#endif
#ifndef BRIDGE_LIGHT_SLEEP
#define BRIDGE_LIGHT_SLEEP 0
#endif
#ifndef BRIDGE_LOG_WAIT_MS
#define BRIDGE_LOG_WAIT_MS 0  // After each wake: wait this long, so a logger can reopen the USB port
#endif

#define HEARTBEAT_MS (10UL * 60UL * 1000UL)  // Awake build only

// Link to the LTE board (S3). Each signal has a 1 kOhm series resistor, GND is shared.
#define PIN_WAKE 2           // D1, input. D0-D5 (RTC GPIO) can wake the ESP32-S3 from deep sleep (ext0)
#define PIN_LINK_TX 5        // D4, to the S3's RX
#define PIN_LINK_RX 6        // D5, from the S3's TX (not used yet)
#define LINK_BAUD 115200
#define PIN_BAT_ADC 1        // D0, 2 x 1 MOhm from BAT+, 100 nF to GND (as on the sender)
#define BAT_DIVIDER 2.038f    // Calibrated 2026-12-11: read 4072 mV with 4.15 V on a multimeter (2.0 read ~1.9 % low)
#define MAX_DATA_AGE_S (90UL * 60UL)  // Older measurements are not passed on (NODATA instead)

// Reply line, NMEA style with an XOR checksum of the characters between '$' and '*'. Format 2 adds the
// bridge's own battery as the last field (format 1 had none; S3 firmware v5 and later reads both):
//   $SOEN,2,<counter>,<age s>,<temp 1/100 C, empty = sensor error>,<battery mV>,<RSSI dBm>,<SNR 1/4 dB>,<bridge mV>*HH
//   $SOEN,2,NODATA,<bridge mV>*HH   (no measurement yet, or older than MAX_DATA_AGE_S)

// Listen windows. The sender wakes every 30 min on its own RC clock: 1787-1803 s measured, and predicting the
// next packet from the previous one plus a smoothed interval was within +-4 s in 99 % of 350 cases.
#define NOMINAL_INTERVAL_MS 1796000L  // Mean over 5 days
// The interval is measured on the bridge's own clock. In deep sleep that is an RC oscillator, about 1 % fast
// on the first test (2026-12-07), so the first measured interval replaces the nominal one at once.
#define MIN_INTERVAL_MS 1700000L      // A measured interval outside these limits is not learned
#define MAX_INTERVAL_MS 1900000L
#define FIRST_EXTRA_MS 45000L         // Added on both sides until the bridge has measured an interval
#define WINDOW_BEFORE_MS 15000L
#define WINDOW_AFTER_MS 20000L        // A resend comes up to about 11 s after the first try
#define WIDEN_MS 15000L               // Added on both sides per missed window in a row
#define MAX_MISSED 3                  // Then search
#define SEARCH_MS (31L * 60L * 1000L)        // Listen without a break for a whole sender interval
#define SEARCH_PAUSE_MS (60L * 60L * 1000L)  // Sleep between searches (the sender may be home for charging)
#define WAKE_LOW_WAIT_MS 3000         // Before deep sleep, wait this long for the S3 to release WAKE

SX1262 radio = new Module(PIN_LORA_NSS, PIN_LORA_DIO1, PIN_LORA_RESET, PIN_LORA_BUSY, SPI);
static bool radioOk = false;

// Everything below survives deep sleep (RTC memory) and starts from these values after power-on
RTC_DATA_ATTR static bool haveLast = false;
RTC_DATA_ATTR static uint16_t lastCounter = 0;
RTC_DATA_ATTR static int64_t lastRxMs = 0;
RTC_DATA_ATTR static SoenData lastData;  // The latest new measurement, passed on to the LTE board
RTC_DATA_ATTR static int16_t lastRssi = 0;
RTC_DATA_ATTR static int8_t lastSnrQ = 0;
RTC_DATA_ATTR static uint32_t statReceived = 0, statLost = 0, statDup = 0, statCrc = 0, statForeign = 0;

// Schedule. The packet number k after the anchor is expected at anchorMs + k * intervalMs.
RTC_DATA_ATTR static bool synced = false;
RTC_DATA_ATTR static int64_t anchorMs = 0;      // When the last first-try packet arrived
RTC_DATA_ATTR static bool anchorExact = false;  // False if the anchor is a resend (arrived late)
RTC_DATA_ATTR static int32_t intervalMs = NOMINAL_INTERVAL_MS;
RTC_DATA_ATTR static uint16_t windowK = 1;      // The next window's packet number after the anchor
RTC_DATA_ATTR static uint8_t missed = 0;        // Missed windows in a row
RTC_DATA_ATTR static uint16_t intervalSamples = 0;  // Measured intervals since power-on
RTC_DATA_ATTR static int64_t nextSearchMs = 0;  // When a paused search starts again
RTC_DATA_ATTR static uint32_t statWindows = 0, statWindowHits = 0, statSearches = 0, statWakes = 0;

// Milliseconds since power-on. The ESP32 keeps this clock running through deep sleep (RTC timer).
static int64_t nowMs() {
    struct timeval tv;
    gettimeofday(&tv, nullptr);
    return (int64_t)tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

static int64_t expectedMs() { return anchorMs + (int64_t)windowK * intervalMs; }
static int32_t extraMs() { return missed * WIDEN_MS + (intervalSamples ? 0 : FIRST_EXTRA_MS); }
static int32_t windowBeforeMs() { return WINDOW_BEFORE_MS + extraMs(); }
static int32_t windowAfterMs() { return WINDOW_AFTER_MS + extraMs(); }

static void startRx() {
    soenRadioIrq = false;
    int16_t st = radio.startReceive();
    if (st != RADIOLIB_ERR_NONE) Serial.printf("startReceive error %d\n", st);
}

static bool rxDone() {
    // The flag comes from the DIO1 interrupt (awake build). With light sleep the interrupt is not used, so read
    // the pin as well
    bool done = soenRadioIrq || digitalRead(PIN_LORA_DIO1);
    soenRadioIrq = false;
    return done;
}

static void printStats() {
    Serial.printf("  total: received %lu, lost %lu, resends of known %lu, CRC errors %lu, foreign %lu\n",
                  (unsigned long)statReceived, (unsigned long)statLost, (unsigned long)statDup,
                  (unsigned long)statCrc, (unsigned long)statForeign);
}

static uint16_t readBatteryMv() {
    uint32_t sum = 0;
    for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(PIN_BAT_ADC);
    return (uint16_t)(sum / 16.0f * BAT_DIVIDER + 0.5f);
}

static void printSchedule() {
    if (synced)
        Serial.printf("  schedule: next packet in %ld s (window -%ld/+%ld s), interval %.1f s, missed %u. "
                      "Windows %lu, hit %lu, searches %lu, WAKE %lu",
                      (long)((expectedMs() - nowMs()) / 1000), (long)(windowBeforeMs() / 1000),
                      (long)(windowAfterMs() / 1000), intervalMs / 1000.0f, missed, (unsigned long)statWindows,
                      (unsigned long)statWindowHits, (unsigned long)statSearches, (unsigned long)statWakes);
    else
        Serial.printf("  schedule: not synced. Windows %lu, hit %lu, searches %lu, WAKE %lu",
                      (unsigned long)statWindows, (unsigned long)statWindowHits, (unsigned long)statSearches,
                      (unsigned long)statWakes);
    Serial.printf(", battery %u mV\n", readBatteryMv());
}

// A window passed without a packet
static void windowMissed() {
    statWindows++;
    missed++;
    windowK++;
    Serial.printf("Window missed (%u in a row)\n", missed);
    if (missed > MAX_MISSED) {
        synced = false;
        nextSearchMs = 0;
        Serial.println("Lost the sender, searching");
    }
}

// A new packet (not a resend of a known one) arrived at rxMs
static void updateSchedule(const SoenData &pkt, int64_t rxMs) {
    bool wasSynced = synced;
    bool inWindow = false;
    if (synced) {
        int64_t offset = rxMs - expectedMs();
        inWindow = offset >= -windowBeforeMs() && offset <= windowAfterMs();
        statWindows++;
        if (inWindow) statWindowHits++;
        Serial.printf("  timing: %+.1f s from expected (window -%ld/+%ld s)%s\n", offset / 1000.0f,
                      (long)(windowBeforeMs() / 1000), (long)(windowAfterMs() / 1000),
                      inWindow ? "" : ", OUTSIDE the window");
    }
    if (pkt.attempt == 0) {
        // Learn the interval only from two first tries, and only if this one was where it should be
        if (wasSynced && inWindow && anchorExact) {
            int64_t sample = (rxMs - anchorMs) / windowK;
            if (sample >= MIN_INTERVAL_MS && sample <= MAX_INTERVAL_MS) {
                // The first sample replaces the nominal value, the second counts half, then a quarter
                int32_t div = intervalSamples == 0 ? 1 : intervalSamples == 1 ? 2 : 4;
                intervalMs += (int32_t)(sample - intervalMs) / div;
                if (intervalSamples < 0xFFFF) intervalSamples++;
            }
        }
        anchorMs = rxMs;
        anchorExact = true;
        windowK = 1;
    } else if (!wasSynced || !inWindow) {
        // A resend comes late, but it is better than nothing. The next first try corrects the anchor.
        anchorMs = rxMs;
        anchorExact = false;
        windowK = 1;
    } else {
        windowK++;  // A resend in its window: keep the anchor, which is more exact
    }
    missed = 0;
    synced = true;
    if (!wasSynced) Serial.println("  synced to the sender");
}

// Reads the packet, sends the ACK and logs. Returns true for a new measurement.
static bool handlePacket(int64_t rxMs) {
    uint8_t buf[256];
    size_t len = radio.getPacketLength();
    if (len > sizeof(buf)) len = sizeof(buf);
    int16_t st = radio.readData(buf, len);
    float rssi = radio.getRSSI();
    float snr = radio.getSNR();
    float ferr = radio.getFrequencyError();

    if (st == RADIOLIB_ERR_CRC_MISMATCH) {
        statCrc++;
        Serial.printf("CRC error, RSSI %.0f dBm, SNR %.2f dB\n", rssi, snr);
        startRx();
        return false;
    }
    if (st != RADIOLIB_ERR_NONE) {
        Serial.printf("readData error %d\n", st);
        startRx();
        return false;
    }
    SoenData pkt;
    if (len != sizeof(pkt)) {
        statForeign++;
        Serial.printf("Foreign packet, %u bytes, RSSI %.0f dBm\n", (unsigned)len, rssi);
        startRx();
        return false;
    }
    memcpy(&pkt, buf, sizeof(pkt));
    if (pkt.magic != SOEN_MAGIC || pkt.version != SOEN_VERSION || pkt.type != SOEN_TYPE_DATA) {
        statForeign++;
        Serial.printf("Foreign packet, magic %02X version %u type %u\n", pkt.magic, pkt.version, pkt.type);
        startRx();
        return false;
    }

    // ACK first, log afterwards. The pause gives the sender time to switch to receive.
    SoenAck ack = {};
    ack.magic = SOEN_MAGIC;
    ack.version = SOEN_VERSION;
    ack.type = SOEN_TYPE_ACK;
    ack.senderId = pkt.senderId;
    ack.counter = pkt.counter;
    ack.rssiDbm = (int16_t)lroundf(rssi);
    ack.snrQuarterDb = (int8_t)constrain(lroundf(snr * 4.0f), -128, 127);
    delay(30);
    st = radio.transmit((uint8_t *)&ack, sizeof(ack));
    startRx();

    const char *note = "";
    bool isNew = true;
    // A resend repeats the counter with attempt > 0. The same counter on a first try means the sender
    // restarted and counts from 1 again
    if (haveLast && pkt.counter == lastCounter && pkt.attempt > 0) {
        statDup++;
        isNew = false;
        note = " (resend: our last ACK was lost)";
    } else {
        if (haveLast && pkt.counter > lastCounter) {
            uint16_t gap = pkt.counter - lastCounter - 1;
            statLost += gap;
            if (gap) Serial.printf("  %u measurement(s) lost before this one\n", gap);
        } else if (haveLast) {
            note = " (sender restarted)";
        }
        statReceived++;
        haveLast = true;
        lastCounter = pkt.counter;
        lastRxMs = rxMs;
        lastData = pkt;
        lastRssi = ack.rssiDbm;
        lastSnrQ = ack.snrQuarterDb;
    }

    if (pkt.tempCenti == SOEN_TEMP_NONE)
        Serial.printf("#%u from %u: temp -, ", pkt.counter, pkt.senderId);
    else
        Serial.printf("#%u from %u: temp %.2f C, ", pkt.counter, pkt.senderId, pkt.tempCenti / 100.0f);
    Serial.printf("battery %u mV, try %u, tx %d dBm | RSSI %.0f dBm, SNR %.2f dB, freq err %.0f Hz | %s%s\n",
                  pkt.batteryMv, pkt.attempt, pkt.txPowerDbm, rssi, snr, ferr,
                  st == RADIOLIB_ERR_NONE ? "ACK sent" : "ACK FAILED", note);
    if (isNew) updateSchedule(pkt, rxMs);
    printStats();
    return isNew;
}

// Answer the LTE board with the latest measurement
static void sendToLink() {
    char body[96];
    uint32_t ageS = haveLast ? (uint32_t)((nowMs() - lastRxMs) / 1000) : 0;
    uint16_t bridgeMv = readBatteryMv();
    if (!haveLast || ageS > MAX_DATA_AGE_S) {
        snprintf(body, sizeof(body), "SOEN,2,NODATA,%u", bridgeMv);
    } else {
        char temp[8] = "";
        if (lastData.tempCenti != SOEN_TEMP_NONE) snprintf(temp, sizeof(temp), "%d", lastData.tempCenti);
        snprintf(body, sizeof(body), "SOEN,2,%u,%lu,%s,%u,%d,%d,%u", lastData.counter, (unsigned long)ageS, temp,
                 lastData.batteryMv, lastRssi, lastSnrQ, bridgeMv);
    }
    uint8_t sum = 0;
    for (const char *c = body; *c; c++) sum ^= (uint8_t)*c;
    char line[112];
    snprintf(line, sizeof(line), "$%s*%02X\r\n", body, sum);
    Serial1.print(line);
    Serial1.flush();
    statWakes++;
    Serial.printf("WAKE: sent %s", line);
}

// WAKE going high is a request for the latest measurement
static bool wakeWas = false;
static void serviceWake() {
    bool wake = digitalRead(PIN_WAKE);
    if (wake && !wakeWas) sendToLink();
    wakeWas = wake;
}

static void beginLink() {
    pinMode(PIN_WAKE, INPUT_PULLDOWN);  // Low while the S3 sleeps and leaves the line floating
    Serial1.begin(LINK_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);
}

static void beginRadio() {
    int16_t st = soenRadioBegin(radio);
    radioOk = (st == RADIOLIB_ERR_NONE);
    if (!radioOk) {
        Serial.printf("Radio init failed: %d\n", st);
        return;
    }
#if BRIDGE_LIGHT_SLEEP
    // The GPIO wake-up for light sleep changes the pin's interrupt type, so DIO1 is read instead (rxDone)
    radio.clearPacketReceivedAction();
    // Keep the radio's control lines and the UART TX as they are during light sleep
    const gpio_num_t keep[] = {(gpio_num_t)PIN_LORA_NSS, (gpio_num_t)PIN_LORA_RESET, (gpio_num_t)PIN_LORA_RXEN,
                               (gpio_num_t)PIN_LORA_SCK, (gpio_num_t)PIN_LORA_MOSI, (gpio_num_t)PIN_LINK_TX};
    for (gpio_num_t g : keep) gpio_sleep_sel_dis(g);
#endif
}

#if BRIDGE_SLEEP

// Wait (or sleep lightly) a little while listening, until endMs at the latest
static void idleUntil(int64_t endMs) {
#if BRIDGE_LIGHT_SLEEP
    int64_t ms = endMs - nowMs();
    if (ms <= 0) return;
    bool wakeHigh = digitalRead(PIN_WAKE);
    gpio_wakeup_enable((gpio_num_t)PIN_LORA_DIO1, GPIO_INTR_HIGH_LEVEL);
    // While the S3 holds WAKE high after its answer, poll instead, or it would wake us at once
    if (wakeHigh) {
        if (ms > 20) ms = 20;
    } else {
        gpio_wakeup_enable((gpio_num_t)PIN_WAKE, GPIO_INTR_HIGH_LEVEL);
    }
    esp_sleep_enable_gpio_wakeup();
    esp_sleep_enable_timer_wakeup((uint64_t)ms * 1000ULL);
    esp_light_sleep_start();
    gpio_wakeup_disable((gpio_num_t)PIN_LORA_DIO1);
    gpio_wakeup_disable((gpio_num_t)PIN_WAKE);
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
#else
    (void)endMs;
    delay(1);
#endif
}

// Listen until endMs. Returns true as soon as a new measurement has arrived.
static bool listenUntil(int64_t endMs) {
    startRx();
    while (nowMs() < endMs) {
        if (rxDone()) {
            int64_t rxMs = nowMs();
            if (handlePacket(rxMs)) return true;
        }
        serviceWake();
        idleUntil(endMs);
    }
    return false;
}

static void runWindow() {
    int64_t now = nowMs();
    int64_t closeMs = expectedMs() + windowAfterMs();
    if (now > closeMs) {
        // Woke too late (should not happen), count it as missed
        windowMissed();
        return;
    }
    Serial.printf("Window open, packet expected in %ld s\n", (long)((expectedMs() - now) / 1000));
    if (listenUntil(closeMs)) {
        Serial.printf("Window closed after %ld s\n", (long)((nowMs() - now) / 1000));
        return;
    }
    windowMissed();
}

static void runSearch() {
    statSearches++;
    Serial.printf("Searching for the sender for up to %ld min\n", SEARCH_MS / 60000L);
    if (listenUntil(nowMs() + SEARCH_MS)) return;
    nextSearchMs = nowMs() + SEARCH_PAUSE_MS;
    Serial.printf("Nothing heard. Next search in %ld min\n", SEARCH_PAUSE_MS / 60000L);
}

static void goToSleep() {
    int64_t now = nowMs();
    int64_t wakeAt = synced ? expectedMs() - windowBeforeMs() : nextSearchMs;
    int64_t sleepMs = wakeAt - now;
    if (sleepMs < 1000) sleepMs = 1000;

    if (radioOk) radio.sleep(false);  // Cold sleep, the radio is set up again in the next window
    // Keep NSS high in deep sleep, so a floating line does not wake the SX1262. RXEN low: receiver off.
    pinMode(PIN_LORA_NSS, OUTPUT);
    digitalWrite(PIN_LORA_NSS, HIGH);
    pinMode(PIN_LORA_RXEN, OUTPUT);
    digitalWrite(PIN_LORA_RXEN, LOW);
    gpio_hold_en((gpio_num_t)PIN_LORA_NSS);
    gpio_hold_en((gpio_num_t)PIN_LORA_RXEN);
    gpio_deep_sleep_hold_en();

    // ext0 wakes on a high level, so it must not be armed while the S3 still holds WAKE high
    uint32_t t = millis();
    while (digitalRead(PIN_WAKE) && millis() - t < WAKE_LOW_WAIT_MS) {
        serviceWake();
        delay(1);
    }
    if (digitalRead(PIN_WAKE)) {
        Serial.println("WAKE still high, sleeping on the timer only");
    } else {
        rtc_gpio_pullup_dis((gpio_num_t)PIN_WAKE);
        rtc_gpio_pulldown_en((gpio_num_t)PIN_WAKE);
        esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_WAKE, 1);
    }
    printSchedule();
    Serial.printf("Awake %lu ms, sleeping %ld s\n", (unsigned long)millis(), (long)(sleepMs / 1000));
    Serial.flush();
    esp_sleep_enable_timer_wakeup((uint64_t)sleepMs * 1000ULL);
    esp_deep_sleep_start();
}

static void waitForUsb() {
#if BRIDGE_LOG_WAIT_MS > 0
    // The USB host sees the port before a logger has opened it, so Serial alone is no proof. Just wait.
    delay(BRIDGE_LOG_WAIT_MS);
#endif
}

void setup() {
    // Drive NSS high before the hold from deep sleep is released, so the SX1262 stays asleep
    pinMode(PIN_LORA_NSS, OUTPUT);
    digitalWrite(PIN_LORA_NSS, HIGH);
    gpio_hold_dis((gpio_num_t)PIN_LORA_NSS);
    gpio_hold_dis((gpio_num_t)PIN_LORA_RXEN);
    rtc_gpio_deinit((gpio_num_t)PIN_WAKE);  // ext0 left it as an RTC pin

    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    Serial.begin(115200);
#if BRIDGE_LOG_WAIT_MS == 0
    Serial.setTxTimeoutMs(0);  // No USB host in the field: never wait for one
#endif
    beginLink();

    if (cause == ESP_SLEEP_WAKEUP_EXT0) {
        // The S3 is waiting (up to 2 s): answer first, log afterwards
        sendToLink();
        wakeWas = true;  // Do not answer the same request again while WAKE is still high
        uint32_t answeredMs = millis();
        waitForUsb();
        Serial.printf("Woken by WAKE, answered %lu ms after boot\n", (unsigned long)answeredMs);
        goToSleep();
    }

    waitForUsb();
    if (cause != ESP_SLEEP_WAKEUP_TIMER)
        Serial.printf("Soen LoRa bridge (deep sleep%s), %.3f MHz SF%u BW%.0f, ACK at %d dBm\n",
                      BRIDGE_LIGHT_SLEEP ? ", light sleep in windows" : "", LORA_FREQ_MHZ, LORA_SF, LORA_BW_KHZ,
                      LORA_TX_POWER_DBM);
    beginRadio();
    if (!radioOk) {
        nextSearchMs = nowMs() + 60000;  // Try again in a minute
        synced = false;
        goToSleep();
    }
    if (synced) runWindow();
    // Also right after a window that lost the sender
    if (!synced && nowMs() >= nextSearchMs) runSearch();
    goToSleep();
}

void loop() {}  // Not reached: setup() ends in deep sleep

#else  // Always awake

void setup() {
    Serial.begin(115200);
    uint32_t t = millis();
    while (!Serial && millis() - t < 3000) delay(10);
    Serial.printf("Soen LoRa bridge (awake, windows only logged), %.3f MHz SF%u BW%.0f, ACK at %d dBm\n",
                  LORA_FREQ_MHZ, LORA_SF, LORA_BW_KHZ, LORA_TX_POWER_DBM);
    beginRadio();
    while (!radioOk) {
        delay(5000);
        beginRadio();
    }
    beginLink();
    startRx();
    Serial.println("Listening");
}

void loop() {
    if (rxDone()) handlePacket(nowMs());
    serviceWake();
    if (synced && nowMs() > expectedMs() + windowAfterMs()) windowMissed();

    static uint32_t lastBeat = 0;
    if (millis() - lastBeat >= HEARTBEAT_MS) {
        lastBeat = millis();
        if (haveLast)
            Serial.printf("Alive. Last packet %lu min ago\n", (unsigned long)((nowMs() - lastRxMs) / 60000));
        else
            Serial.println("Alive. No packet yet");
        printStats();
        printSchedule();
    }
    delay(1);
}

#endif
