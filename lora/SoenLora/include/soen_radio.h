// Shared by sender and bridge: pins, radio settings and packet format. Both ends must match.
#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>

// XIAO ESP32S3 + Wio-SX1262 (from Meshtastic variants/esp32s3/seeed_xiao_s3/variant.h)
#define PIN_LORA_SCK 7
#define PIN_LORA_MISO 8
#define PIN_LORA_MOSI 9
#define PIN_LORA_NSS 41
#define PIN_LORA_RESET 42
#define PIN_LORA_DIO1 39
#define PIN_LORA_BUSY 40
#define PIN_LORA_RXEN 38

// 869.4-869.65 MHz sub-band: 10 % duty cycle, 500 mW ERP. 869.5 MHz +/- 62.5 kHz stays inside it.
// SF10/125 kHz: SNR limit about -15 dB, about 0.3 s per packet.
#define LORA_FREQ_MHZ 869.5
#define LORA_BW_KHZ 125.0
#define LORA_SF 10
#define LORA_CR 5             // 4/5
#define LORA_SYNC_WORD 0x12   // private (Meshtastic uses 0x2B)
#define LORA_PREAMBLE 8
#define LORA_TCXO_V 1.8       // DIO3 powers the TCXO
#define LORA_TX_POWER_DBM 22  // SX1262 maximum

#define SOEN_MAGIC 0x5E
#define SOEN_VERSION 1
#define SOEN_TYPE_DATA 1
#define SOEN_TYPE_ACK 2
#define SOEN_TEMP_NONE INT16_MIN  // no sensor / read error

struct __attribute__((packed)) SoenData {
    uint8_t magic;       // SOEN_MAGIC
    uint8_t version;     // SOEN_VERSION
    uint8_t type;        // SOEN_TYPE_DATA
    uint8_t senderId;
    uint16_t counter;    // +1 per measurement, the same on resends. Starts at 1 after power-on
    int16_t tempCenti;   // 1/100 C, SOEN_TEMP_NONE on error
    uint16_t batteryMv;
    uint8_t attempt;     // 0 = first try, 1-3 = resend
    int8_t txPowerDbm;
};

struct __attribute__((packed)) SoenAck {
    uint8_t magic;
    uint8_t version;
    uint8_t type;        // SOEN_TYPE_ACK
    uint8_t senderId;
    uint16_t counter;    // the counter being acknowledged
    int16_t rssiDbm;     // as the bridge heard the data packet
    int8_t snrQuarterDb; // SNR * 4
};

static volatile bool soenRadioIrq = false;
static void IRAM_ATTR soenRadioIsr() { soenRadioIrq = true; }

// Wio-SX1262: DIO2 drives the RF switch, RXEN must be high while receiving.
inline int16_t soenRadioBegin(SX1262 &radio) {
    SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS);
    int16_t st = radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR, LORA_SYNC_WORD,
                             LORA_TX_POWER_DBM, LORA_PREAMBLE, LORA_TCXO_V, false);
    if (st != RADIOLIB_ERR_NONE) return st;
    st = radio.setDio2AsRfSwitch(true);
    if (st != RADIOLIB_ERR_NONE) return st;
    radio.setRfSwitchPins(PIN_LORA_RXEN, RADIOLIB_NC);
    st = radio.setCurrentLimit(140);
    if (st != RADIOLIB_ERR_NONE) return st;
    radio.setPacketReceivedAction(soenRadioIsr);  // DIO1: RX done (also fires on TX done)
    return RADIOLIB_ERR_NONE;
}
