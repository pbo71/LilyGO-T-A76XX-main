// Lake sender: XIAO ESP32S3 + Wio-SX1262 + DS18B20 + 18650.
// Wakes every SEND_INTERVAL_S, measures, sends one LoRa packet and waits for the bridge's ACK.
// Resends up to MAX_RESENDS times with a random pause. With USE_DEEP_SLEEP=0 it stays awake (USB log).
#include "soen_radio.h"
#include <OneWire.h>
#include <DallasTemperature.h>
#include <driver/gpio.h>
#include <esp_random.h>
#include <esp_sleep.h>

#ifndef SEND_INTERVAL_S
#define SEND_INTERVAL_S 1800
#endif
#ifndef USE_DEEP_SLEEP
#define USE_DEEP_SLEEP 1
#endif

#define SENDER_ID 1
#define PIN_DS18B20 2    // D1, 4.7 kOhm to 3V3
#define PIN_BAT_ADC 1    // D0, 2 x 1 MOhm from BAT+, 100 nF to GND
#define BAT_DIVIDER 2.0f // adjust against a multimeter if needed
#define MAX_RESENDS 3

#ifndef MARGIN_TEST
#define MARGIN_TEST 0
#endif
// Margin test: the power follows the counter (counter % 4), so a lost counter tells which power failed.
// SX1262 range is -9 to 22 dBm. The bridge answers at full power, so only the uplink is tested.
static const int8_t marginPowers[] = {22, 10, 0, -9};

SX1262 radio = new Module(PIN_LORA_NSS, PIN_LORA_DIO1, PIN_LORA_RESET, PIN_LORA_BUSY, SPI);
OneWire oneWire(PIN_DS18B20);
DallasTemperature sensors(&oneWire);

RTC_DATA_ATTR uint16_t counter = 0;  // survives deep sleep, 0 after power-on
RTC_DATA_ATTR uint32_t statSent = 0;
RTC_DATA_ATTR uint32_t statAcked = 0;
static bool radioOk = false;

static int16_t readTempCenti() {
    sensors.begin();
    if (sensors.getDeviceCount() == 0) {
        Serial.println("DS18B20: not found");
        return SOEN_TEMP_NONE;
    }
    sensors.setResolution(12);
    sensors.requestTemperatures();  // blocks about 750 ms at 12 bit
    float t = sensors.getTempCByIndex(0);
    // 85.0 is the power-on value: the conversion did not run
    if (t == DEVICE_DISCONNECTED_C || t == 85.0f) {
        Serial.printf("DS18B20: bad reading %.2f\n", t);
        return SOEN_TEMP_NONE;
    }
    return (int16_t)lroundf(t * 100.0f);
}

static uint16_t readBatteryMv() {
    uint32_t sum = 0;
    for (int i = 0; i < 16; i++) sum += analogReadMilliVolts(PIN_BAT_ADC);
    return (uint16_t)(sum / 16.0f * BAT_DIVIDER + 0.5f);
}

static bool waitForAck(uint16_t cnt, SoenAck &ack, float &ackRssi, float &ackSnr) {
    // Bridge waits 30 ms, then sends the ACK (about 0.25 s on air)
    uint32_t timeoutMs = 30 + 2 * radio.getTimeOnAir(sizeof(SoenAck)) / 1000 + 300;
    soenRadioIrq = false;
    radio.startReceive();
    uint32_t start = millis();
    while (millis() - start < timeoutMs) {
        if (!soenRadioIrq) {
            delay(1);
            continue;
        }
        soenRadioIrq = false;
        uint8_t buf[64];
        size_t len = radio.getPacketLength();
        if (len > sizeof(buf)) len = sizeof(buf);
        int16_t st = radio.readData(buf, len);
        if (st == RADIOLIB_ERR_NONE && len == sizeof(SoenAck)) {
            memcpy(&ack, buf, sizeof(ack));
            if (ack.magic == SOEN_MAGIC && ack.version == SOEN_VERSION && ack.type == SOEN_TYPE_ACK &&
                ack.senderId == SENDER_ID && ack.counter == cnt) {
                ackRssi = radio.getRSSI();
                ackSnr = radio.getSNR();
                radio.standby();
                return true;
            }
        }
        radio.startReceive();  // not ours, keep listening
    }
    radio.standby();
    return false;
}

static void runCycle() {
    counter++;
    SoenData pkt = {};
    pkt.magic = SOEN_MAGIC;
    pkt.version = SOEN_VERSION;
    pkt.type = SOEN_TYPE_DATA;
    pkt.senderId = SENDER_ID;
    pkt.counter = counter;
    pkt.tempCenti = readTempCenti();
    pkt.batteryMv = readBatteryMv();
    pkt.txPowerDbm = MARGIN_TEST ? marginPowers[counter % 4] : LORA_TX_POWER_DBM;

    if (pkt.tempCenti == SOEN_TEMP_NONE)
        Serial.printf("#%u temp -, battery %u mV\n", pkt.counter, pkt.batteryMv);
    else
        Serial.printf("#%u temp %.2f C, battery %u mV\n", pkt.counter, pkt.tempCenti / 100.0f, pkt.batteryMv);

    if (!radioOk) return;
    int16_t pst = radio.setOutputPower(pkt.txPowerDbm);
    if (pst != RADIOLIB_ERR_NONE) Serial.printf("  setOutputPower(%d) error %d\n", pkt.txPowerDbm, pst);
    else if (MARGIN_TEST) Serial.printf("  tx %d dBm\n", pkt.txPowerDbm);
    statSent++;
    for (uint8_t attempt = 0; attempt <= MAX_RESENDS; attempt++) {
        if (attempt > 0) delay(500 + esp_random() % 2000);
        pkt.attempt = attempt;
        int16_t st = radio.transmit((uint8_t *)&pkt, sizeof(pkt));
        if (st != RADIOLIB_ERR_NONE) {
            Serial.printf("  try %u: transmit error %d\n", attempt, st);
            continue;
        }
        SoenAck ack;
        float ackRssi = 0, ackSnr = 0;
        if (waitForAck(pkt.counter, ack, ackRssi, ackSnr)) {
            statAcked++;
            Serial.printf("  try %u: ACK. Bridge heard RSSI %d dBm, SNR %.2f dB. ACK RSSI %.0f dBm, SNR %.2f dB\n",
                          attempt, ack.rssiDbm, ack.snrQuarterDb / 4.0f, ackRssi, ackSnr);
            break;
        }
        Serial.printf("  try %u: no ACK\n", attempt);
    }
    Serial.printf("  acked %lu of %lu\n", (unsigned long)statAcked, (unsigned long)statSent);
}

static void goToSleep() {
    if (radioOk) radio.sleep(false);  // cold sleep, radio is set up again after wake
    // Keep NSS high in deep sleep, so a floating line does not wake the SX1262
    pinMode(PIN_LORA_NSS, OUTPUT);
    digitalWrite(PIN_LORA_NSS, HIGH);
    gpio_hold_en((gpio_num_t)PIN_LORA_NSS);
    gpio_deep_sleep_hold_en();
    uint64_t awakeMs = millis();
    uint64_t sleepMs = (uint64_t)SEND_INTERVAL_S * 1000ULL;
    sleepMs = awakeMs < sleepMs - 1000 ? sleepMs - awakeMs : 1000;
    Serial.printf("Sleeping %llu s\n", sleepMs / 1000);
    Serial.flush();
    esp_sleep_enable_timer_wakeup(sleepMs * 1000ULL);
    esp_deep_sleep_start();
}

void setup() {
    gpio_hold_dis((gpio_num_t)PIN_LORA_NSS);
    Serial.begin(115200);
    if (!USE_DEEP_SLEEP) {
        uint32_t t = millis();
        while (!Serial && millis() - t < 3000) delay(10);
    }
    if (counter == 0)
        Serial.printf("Soen LoRa sender %u, %.3f MHz SF%u BW%.0f, %d dBm, every %u s%s\n", SENDER_ID,
                      LORA_FREQ_MHZ, LORA_SF, LORA_BW_KHZ, LORA_TX_POWER_DBM, SEND_INTERVAL_S,
                      USE_DEEP_SLEEP ? ", deep sleep" : ", test mode (awake)");

    int16_t st = soenRadioBegin(radio);
    radioOk = (st == RADIOLIB_ERR_NONE);
    if (!radioOk) Serial.printf("Radio init failed: %d\n", st);

    if (USE_DEEP_SLEEP) {
        runCycle();
        goToSleep();
    }
}

void loop() {
    // Only reached in test mode
    static uint32_t last = 0;
    static bool first = true;
    if (first || millis() - last >= SEND_INTERVAL_S * 1000UL) {
        first = false;
        last = millis();
        runCycle();
    }
    delay(10);
}
