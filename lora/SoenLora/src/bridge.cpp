// Bridge in the hut: XIAO ESP32S3 + Wio-SX1262.
// Always awake (on USB for now): receives the sender's packets, sends an ACK and logs signal and losses.
// When the LTE board raises WAKE, the bridge answers over UART with the latest measurement.
// Later: listen windows and deep sleep (see docs/soen-lora-plan.md).
#include "soen_radio.h"

#define HEARTBEAT_MS (10UL * 60UL * 1000UL)

// Link to the LTE board (S3). Each signal has a 1 kOhm series resistor, GND is shared.
#define PIN_WAKE 2           // D1, input. Must be D0-D5 (RTC GPIO) so it can wake from deep sleep later
#define PIN_LINK_TX 5        // D4, to the S3's RX
#define PIN_LINK_RX 6        // D5, from the S3's TX (not used yet)
#define LINK_BAUD 115200
#define MAX_DATA_AGE_S (90UL * 60UL)  // Older measurements are not passed on (NODATA instead)

// Reply line, NMEA style with an XOR checksum of the characters between '$' and '*':
//   $SOEN,1,<counter>,<age s>,<temp 1/100 C, empty = sensor error>,<battery mV>,<RSSI dBm>,<SNR 1/4 dB>*HH
//   $SOEN,1,NODATA*HH   (no measurement yet, or older than MAX_DATA_AGE_S)

SX1262 radio = new Module(PIN_LORA_NSS, PIN_LORA_DIO1, PIN_LORA_RESET, PIN_LORA_BUSY, SPI);

static bool haveLast = false;
static uint16_t lastCounter = 0;
static uint32_t lastRxMs = 0;
static SoenData lastData;       // The latest new measurement, passed on to the LTE board
static int16_t lastRssi = 0;
static int8_t lastSnrQ = 0;
static uint32_t statReceived = 0, statLost = 0, statDup = 0, statCrc = 0, statForeign = 0;

static void startRx() {
    soenRadioIrq = false;
    int16_t st = radio.startReceive();
    if (st != RADIOLIB_ERR_NONE) Serial.printf("startReceive error %d\n", st);
}

static void printStats() {
    Serial.printf("  total: received %lu, lost %lu, resends of known %lu, CRC errors %lu, foreign %lu\n",
                  (unsigned long)statReceived, (unsigned long)statLost, (unsigned long)statDup,
                  (unsigned long)statCrc, (unsigned long)statForeign);
}

static void handlePacket() {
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
        return;
    }
    if (st != RADIOLIB_ERR_NONE) {
        Serial.printf("readData error %d\n", st);
        startRx();
        return;
    }
    SoenData pkt;
    if (len != sizeof(pkt)) {
        statForeign++;
        Serial.printf("Foreign packet, %u bytes, RSSI %.0f dBm\n", (unsigned)len, rssi);
        startRx();
        return;
    }
    memcpy(&pkt, buf, sizeof(pkt));
    if (pkt.magic != SOEN_MAGIC || pkt.version != SOEN_VERSION || pkt.type != SOEN_TYPE_DATA) {
        statForeign++;
        Serial.printf("Foreign packet, magic %02X version %u type %u\n", pkt.magic, pkt.version, pkt.type);
        startRx();
        return;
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
    // A resend repeats the counter with attempt > 0. The same counter on a first try means the sender
    // restarted and counts from 1 again
    if (haveLast && pkt.counter == lastCounter && pkt.attempt > 0) {
        statDup++;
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
        lastRxMs = millis();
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
    printStats();
}

// Answer the LTE board with the latest measurement
static void sendToLink() {
    char body[96];
    uint32_t ageS = haveLast ? (millis() - lastRxMs) / 1000UL : 0;
    if (!haveLast || ageS > MAX_DATA_AGE_S) {
        snprintf(body, sizeof(body), "SOEN,1,NODATA");
    } else {
        char temp[8] = "";
        if (lastData.tempCenti != SOEN_TEMP_NONE) snprintf(temp, sizeof(temp), "%d", lastData.tempCenti);
        snprintf(body, sizeof(body), "SOEN,1,%u,%lu,%s,%u,%d,%d", lastData.counter, (unsigned long)ageS, temp,
                 lastData.batteryMv, lastRssi, lastSnrQ);
    }
    uint8_t sum = 0;
    for (const char *c = body; *c; c++) sum ^= (uint8_t)*c;
    char line[112];
    snprintf(line, sizeof(line), "$%s*%02X\r\n", body, sum);
    Serial1.print(line);
    Serial1.flush();
    Serial.printf("WAKE: sent %s", line);
}

void setup() {
    Serial.begin(115200);
    uint32_t t = millis();
    while (!Serial && millis() - t < 3000) delay(10);
    Serial.printf("Soen LoRa bridge, %.3f MHz SF%u BW%.0f, ACK at %d dBm\n", LORA_FREQ_MHZ, LORA_SF,
                  LORA_BW_KHZ, LORA_TX_POWER_DBM);
    int16_t st = soenRadioBegin(radio);
    if (st != RADIOLIB_ERR_NONE) {
        while (true) {
            Serial.printf("Radio init failed: %d\n", st);
            delay(5000);
        }
    }
    pinMode(PIN_WAKE, INPUT_PULLDOWN);  // Low while the S3 sleeps and leaves the line floating
    Serial1.begin(LINK_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);
    startRx();
    Serial.println("Listening");
}

void loop() {
    if (soenRadioIrq) {
        soenRadioIrq = false;
        handlePacket();
    }
    // WAKE going high is a request for the latest measurement
    static bool wakeWas = false;
    bool wake = digitalRead(PIN_WAKE);
    if (wake && !wakeWas) sendToLink();
    wakeWas = wake;

    static uint32_t lastBeat = 0;
    if (millis() - lastBeat >= HEARTBEAT_MS) {
        lastBeat = millis();
        if (haveLast)
            Serial.printf("Alive. Last packet %lu min ago\n", (unsigned long)((millis() - lastRxMs) / 60000UL));
        else
            Serial.println("Alive. No packet yet");
        printStats();
    }
    delay(1);
}
