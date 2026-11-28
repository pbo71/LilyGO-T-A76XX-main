// Bridge in the hut: XIAO ESP32S3 + Wio-SX1262.
// First version: always awake, receives the sender's packets, sends an ACK and logs signal and losses.
// Later: RX duty cycle, deep sleep, WAKE + UART to the LTE board (see docs/soen-lora-plan.md).
#include "soen_radio.h"

#define HEARTBEAT_MS (10UL * 60UL * 1000UL)

SX1262 radio = new Module(PIN_LORA_NSS, PIN_LORA_DIO1, PIN_LORA_RESET, PIN_LORA_BUSY, SPI);

static bool haveLast = false;
static uint16_t lastCounter = 0;
static uint32_t lastRxMs = 0;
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
    if (haveLast && pkt.counter == lastCounter) {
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
    startRx();
    Serial.println("Listening");
}

void loop() {
    if (soenRadioIrq) {
        soenRadioIrq = false;
        handlePacket();
    }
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
