# Plan: vandtemperatur ved søen over LoRa

Et levende dokument. Ret det til, efterhånden som tests og beslutninger falder på plads.

## Mål

Måle vandtemperaturen i søen ca. 99 m fra hytten (delvis gennem træer) og få den med i de timelige
uploads fra hyttens board. Stabilitet er vigtigere end hyppighed, fordi vandtemperaturen ændrer sig langsomt.

## Arkitektur

```
 Søen (stolpe)                       Hytten
┌──────────────────┐   LoRa 868   ┌───────────────┐  WAKE+UART+GND  ┌──────────────┐  LTE
│ XIAO ESP32S3     │ ───────────► │ Bro: XIAO     │ ◄─────────────► │ S3-board     │ ────► ThingSpeak
│ + SX1262         │ ◄─────────── │ ESP32S3+SX1262│   (1 kΩ serie)  │ (SIM7670G)   │
│ DS18B20, batteri │     ACK      │ eget batteri  │                 │ eget batteri │
└──────────────────┘              └───────────────┘                 └──────────────┘
```

- **Sender (søen):** sover i dyb dvale. Vågner ca. hvert 30. minut, måler, sender en LoRa-pakke og venter
  på kvittering (ACK). Sender igen op til 3 gange med tilfældig ventetid, hvis ACK mangler.
- **Bro (hytten):** SX1262 lytter i intervaller (RX duty cycle). ESP32 sover og vækkes af DIO1, når en pakke
  kommer, gemmer målingen og kvitterer. Vækkes også af WAKE fra S3-boardet og svarer over UART.
- **S3-board (hytten):** sætter WAKE høj ved hver timelig opvågning, læser den seneste måling over UART og
  uploader den sammen med de øvrige felter.

LoRa punkt-til-punkt (rå LoRa med RadioLib), ikke LoRaWAN: ingen gateway, netværksserver eller operatør.

## Hardware

| Enhed | Hardware | Status |
|---|---|---|
| Sender | XIAO ESP32S3 & Wio-SX1262 kit (Seeed) | Modtaget 2026-11-26 |
| Bro | XIAO ESP32S3 & Wio-SX1262 kit (Seeed) | Modtaget 2026-11-26 |
| Hyttens board | LilyGO T-SIM7670G-S3-Standard, `s3/S3Firmware` | Kører (test i soveværelset) |
| Bluetooth-test | XIAO nRF52840, `xiao/XiaoBleSender` | Kører i skuret (Coded PHY) |

Hvert kit har XIAO ESP32S3, Wio-SX1262, LoRa-antenne og 2,4 GHz-antenne og leveres med Meshtastic.
Modtaget 2026-11-26.

### Pins på XIAO ESP32S3 + Wio-SX1262

Fra Meshtastics `variants/esp32s3/seeed_xiao_s3/variant.h`. Tjek mod Seeeds diagram før lodning.

| SX1262 | GPIO | XIAO-pin |
|---|---|---|
| SCK | 7 | D8 |
| MISO | 8 | D9 |
| MOSI | 9 | D10 |
| NSS (CS) | 41 | B2B-stik under XIAO |
| RESET | 42 | B2B-stik |
| DIO1 | 39 | B2B-stik |
| BUSY | 40 | B2B-stik |
| RXEN | 38 | B2B-stik |

DIO2 styrer antenneswitchen. DIO3 giver TCXO 1,8 V. Brugerknap GPIO21, LED GPIO48.
Fri til egne formål: D0-D7 (GPIO1-6, 43, 44). Ingen batterimåling på kortet (`BATTERY_PIN -1`).
Forslag: spændingsdeler til D0 (GPIO1, ADC1), DS18B20 på D1 (GPIO2).

### Ledninger på senderen

![Ledningsdiagram for senderen](images/soen-sender-wiring.svg)

### Forbindelse bro ↔ S3-board

| Signal | Retning | Note |
|---|---|---|
| WAKE | S3 → bro | Vækker broen fra dyb dvale (ext0) |
| TX/RX | begge veje | UART, fx 9600 eller 115200 baud |
| GND | fælles | Fælles stel, hver enhed har sit eget batteri |

1 kΩ i serie på hver signalledning, så en enhed uden strøm ikke fødes gennem beskyttelsesdioderne.
Pins på S3-boardet vælges blandt de ledige på stiftrækken (kamerapins).

## Protokol (udkast)

**Sender → bro:** formatversion, tæller, temperatur (1/100 °C), batteri (mV), antal gensendinger,
sendestyrke (dBm).
**Bro → sender (ACK):** tæller, RSSI og SNR for den modtagne pakke.
**Bro → S3 (UART):** temperatur, batteri, målingens alder, LoRa RSSI/SNR. Broen sender kun en værdi, der er
under ca. 90 minutter gammel. Ellers sender den "ingen data", så en gammel værdi ikke uploades som ny.

Radioindstillinger i første version (`lora/SoenLora/include/soen_radio.h`): 869,5 MHz, SF10, 125 kHz,
CR 4/5, sync word 0x12, 22 dBm. Ca. 0,3 s pr. pakke, SNR-grænse ca. -15 dB. Kan ændres efter testene, men
skal altid være ens på sender og bro.

Første version i koden: datapakken er 12 bytes (magic, version, type, sender-id, tæller, temperatur,
batteri, forsøg, sendestyrke). ACK'en er 9 bytes (tæller, RSSI og SNR, som broen hørte pakken). Broen venter
30 ms, før den sender ACK, og senderen lytter ca. 0,8 s. Tælleren ligger i RTC-hukommelsen og starter forfra
efter strømsvigt. Broen tæller tabte målinger ud fra hullerne i tælleren.

Flash: `pio run -d lora/SoenLora -e sender-test -t upload` (eller `sender`/`bridge`). Det overskriver
Meshtastic. Med native USB ender kittet tit i bootloaderen på en ny COM-port (303A:1001) efter første forsøg.
Flash så igen på den port.

## Strøm

| Enhed | Forventet gennemsnit | Kommentar |
|---|---|---|
| Sender | ca. 0,1-0,2 mA | Dyb dvale, kort opvågning hvert 30. min. Skal måles |
| Bro, altid vågen | ca. 5-8 mA | Kun til de første tests |
| Bro, optimeret | ca. 1 mA eller mindre | RX duty cycle + dyb dvale + WAKE. Skal måles |

Estimater, ikke målinger. Mål med en strømprofiler (fx PPK2).

### Batteri og sæson

Hytten bruges fra ca. midten af august til omkring april (ca. 240 døgn).

- **Sender:** én 18650 Li-ion (3000-3500 mAh, kvalitetscelle) på XIAO'ens BAT-plader, gerne i holder.
  Lades hjemme ved stuetemperatur, kører kun på afladning i frost.
  Ca. 2,5 mAh pr. døgn giver ca. 600 mAh pr. sæson. Én opladning pr. sæson er rigeligt, også med halv
  kapacitet i kulde. Det er også i orden at lade 1-2 gange i løbet af vinteren, så der er plads til at måle
  oftere eller sende med mere margin.
- **Bro:** ved ca. 1 mA bliver det ca. 24 mAh pr. døgn og ca. 5,8 Ah pr. sæson. Det kræver flere 18650 parallelt,
  en opladning midt i sæsonen eller strøm fra hyttens powerbank.
- **Uden for sæsonen:** tag batterierne hjem og opbevar dem ved ca. 50-60 % opladning.

## Regler for 868 MHz (EU)

- 868,0-868,6 MHz: højst 1 % sendetid, 25 mW ERP.
- 869,4-869,65 MHz: højst 10 % sendetid, 500 mW ERP.

Én pakke hvert 30. minut ligger langt under begge grænser.

## Tidsplan

| Periode | Fokus |
|---|---|
| Vinter 2026/27 | Firmware, test i skuret og haven. Kulde- og batteritest |
| Forår/sommer 2027 | Langtidstest af hele kæden (sender, bro, LTE-board i samme kasse), endelige kasser |
| Midt i august 2027 | Opsætning ved søen ved sæsonstart |

## Faser

### 1. Bluetooth i haven (i gang)
- [x] XIAO nRF52840 sender Coded PHY, S3 modtager (bcf425e)
- [x] S3 i soveværelset hører skuret: ca. -89 til -94 dBm
- [x] XIAO flyttet væk fra ståltaget (sammenlign RSSI)
- [ ] XIAO i 3D-printet PLA-kasse på stolpe udenfor
- [ ] Følg batteriets fald i kulde

### 2. Meshtastic-test, når kittene kommer
- [x] Forbind iPhone (Meshtastic-app) til begge kit, region EU_868, samme preset. De hører hinanden
- [x] Et kit i skuret, et på kontoret (2026-11-27): SNR 7,0 dB, RSSI -64 dBm (LongFast). Bluetooth fra
  skuret til soveværelset lå på -89 til -94 dBm, og kontoret ligger længere væk end soveværelset. LoRa sender med op til 22 dBm mod
  XIAO'ens 8 dBm, men omkring 65 dB margin til LongFasts grænse (ca. -130 dBm)
- [ ] Følg SNR/RSSI i skuret over nogle døgn (vejr, stabilitet)
- [ ] Gåtur med det ene kit, aflæs RSSI/SNR på afstand (over 100 m med huse/træer)

### 3. Egen firmware
- [x] SX1262-pins på ESP32S3-kittet og ledig pin til DS18B20 (fra Meshtastic, se Pins)
- [x] Spændingsdeler til batterimåling på senderen (XIAO ESP32S3 kan ikke selv måle). 2026-11-28: viser
  4197-4201 mV på en celle, som laderen lige havde meldt fuld (4,20 V). Faktor 2,0 passer
- [x] DS18B20 og spændingsdeler loddet på senderen (2026-11-28). Føleren læser 23,50 °C i stuen
- [x] PlatformIO-projekt `lora/SoenLora` med `sender`, `sender-test` og `bridge` (RadioLib 7.8.1)
- [x] Første link i samme rum (2026-11-28, `sender-test` hvert minut, broen altid vågen): alle pakker på første
  forsøg med ACK, RSSI -27 dBm, SNR 8 dB, frekvensfejl ca. 200 Hz
- [x] Senderen i skuret (antenne vandret, tæt på ståltaget), broen på kontoret (antenne lodret), 2026-11-28
  18:37-19:01: 25 pakker, alle på første forsøg, RSSI -71 til -80 dBm (gns. -74,9), SNR gns. 9,3 dB.
  Ca. 10 dB under Meshtastic fra skuret (-64 dBm), ikke forklaret
- [x] Puck'en på stolpen ved skuret, 2 m fra før, antennen lodret (2026-11-28 19:05): RSSI -73 til -76 dBm
  (gns. -74,0), SNR 8,7 dB, ingen gensendinger. Ingen målbar gevinst, men mindre udsving.
  Frekvensfejlen steg fra 170 til 330 Hz, da senderen kølede ned til 0,9 °C (TCXO-drift, ufarligt)
- [x] Log over natten med senderen på stolpen (2026-11-28 18:37 til 2026-11-29 09:07, `sender-test`): 870
  pakker, ingen huller, ingen gensendinger. RSSI gns. -70,1 dBm (-66 til -80), timegennemsnit -69 til -71
  hele natten. SNR gns. 8,6 dB. Temperatur ned til 0,13 °C. Batteri 4182 → 3930 mV (altid vågen)
- [ ] `sender` med dyb dvale og 30 minutter: tjek at den vågner hver gang, og mål strømmen i dvale
- [ ] S3: WAKE + UART, nye felter (navn i NVS / feltplan, se åbne spørgsmål)
- [ ] Watchdog, håndtering af manglende føler, beskyttelse mod lav spænding

### 4. Langtidstest i haven
- [ ] Senderen i kasse på stolpe, føleren i en spand vand
- [ ] Uger uden huller i kurven
- [ ] Mål strømforbruget på sender og bro
- [ ] Senderen i kassen på en stolpe ved skuret (rigtigt vejr, kun afstanden mangler)
- [x] Margintest (`sender-margin`, styrken følger tælleren: 22, 10, 0, -9 dBm). Senderen på stolpen, broen
  inde i huset 32,5 m væk, 2026-11-29 09:30-14:20: 291 pakker, 0 tabt, 0 gensendinger.

  | Styrke | Pakker | RSSI gns. (spænd) | SNR gns. (spænd) |
  |---|---|---|---|
  | 22 dBm | 73 | -76,4 (-81 til -71) | 8,7 dB (7,8 til 10,5) |
  | 10 dBm | 73 | -83,2 (-88 til -78) | 8,1 dB (6,8 til 10,5) |
  | 0 dBm | 73 | -98,1 (-114 til -92) | 2,4 dB (-12,5 til 6,0) |
  | -9 dBm | 72 | -107,1 (-113 til -102) | -5,7 dB (-12,3 til -0,3) |

  Margin ved 22 dBm: ca. 9 dB SNR til SF10's grænse (-15 dB) ved -9 dBm plus 31 dB = ca. 40 dB, ca. 34 dB
  i værste fald (fading-dyk på ca. 7 dB). Trinene 22 → 0 og 0 → -9 passer (21,7 og 9 dB), men "10 dBm"
  giver reelt ca. 15 dBm. Ved fuld styrke er SNR ikke et mål for marginen, fordi den rammer et loft omkring
  8-11 dB.

  Vurdering af søen: fri luft over 32,5 m er ca. 61 dB, så huset og skuret koster ca. 30-35 dB (i alt ca.
  91-96 dB). Søen: 99 m er ca. 71 dB, plus træer 10-20 dB og en trævæg 3-6 dB (i alt ca. 84-97 dB). Det er
  altså omtrent det samme, og det giver ca. 30-40 dB margin ved 22 dBm. Kør `sender-margin` de første dage ved
  søen for at få det målt.
- [ ] Optimer broen (RX duty cycle, dyb dvale) og mål igen

### 5. Søen
- [ ] Kasse printet i ASA eller PETG, pakning i låget, drænhul, silicagel
- [ ] Hurtig montering på stolpen (beslag/skinne), så hele kassen med føler kan tages med hjem og lades
- [ ] Stolpe i søen: antennen mindst 1 m over vandet, kassen vender mod hytten
- [ ] Broen ca. 2 m oppe på en bjælke under trætaget, antennen lodret og et par cm fri af bjælken.
  Træ dæmper kun få dB. Hold den fri af metal (tagplader, tagrende, beslag). Ikke bag energiglas,
  som kan dæmpe 20-30 dB. Placering: hytten ved saunaen (træ, lukket med vægge og dør i sæsonen), på
  den øverste vandrette bjælke under taget. Ikke inde i selve saunaen (varme og fugt)
- [ ] Hyttens board skiftes fra den gamle A7670 til et S3-board

## Åbne spørgsmål

- Hvilke ThingSpeak-felter skal vandtemperatur, senderens batteri og LoRa-signal have? Alle 8 er brugt
  på testkanalen (field6-8 er Bluetooth i dag).
- Sendestyrke og SF: fast, eller lad senderen justere efter RSSI/SNR fra ACK?
- Strøm til broen ved søen: 18650, solpanel eller powerbank (pas på auto-sluk ved lav strøm).
- Faste tidsvinduer (synkroniseret via ACK) for at spare mere på broen?
- Batterikapacitet for senderen i frost.

## Beslutninger

| Dato | Beslutning |
|---|---|
| 2026-11-21 | Bluetooth Coded PHY giver for lidt margin til 99 m gennem træer. LoRa til søen |
| 2026-11-21 | To XIAO ESP32S3 & Wio-SX1262 kit bestilt |
| 2026-11-21 | Test i haven først. Søen er ca. 200 km væk |
| 2026-11-21 | Måling ca. hvert 30. minut, stabilitet frem for hyppighed |
| 2026-11-21 | Broen har sit eget batteri |
| 2026-11-21 | Ledning mellem bro og S3-board: WAKE + UART + GND, ingen Bluetooth imellem |
| 2026-11-27 | Det gamle A7670-board kan også bruges som LTE-board, da forbindelsen er en ledning (ikke besluttet) |
| 2026-11-27 | Broen og LTE-boardet bygges ind i samme kasse, hver med sit eget batteri. LTE har ekstern antenne, som placeres et stykke fra LoRa-antennen |

## Erfaringer

- Den gamle logger ved søen brugte Sigfox og var ustabil. LTE har været meget bedre.
- Coded PHY ændrer ikke RSSI, kun hvor svagt et signal der kan modtages (ca. -105 mod -97 dBm på 1M).
- iPhone (iPhone 13, nRF Connect) kan ikke se Coded PHY.
- Metal tæt på antennen (ståltag 25 cm væk) koster signal.
- PLA er fint til en vintertest. Til flere år udendørs bruges ASA eller PETG.
- Meshtastic: de to kit hørte ikke hinanden, fordi det ene havde forkert region, og de stod på hver sit
  preset (Medium og Long). Region og modem-preset skal være ens på begge. Det samme gælder vores egen
  firmware: frekvens, SF, båndbredde og sync word skal matche.
