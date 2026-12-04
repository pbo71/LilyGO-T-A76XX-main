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
- **Bro (hytten):** sover i dyb dvale og lytter i faste vinduer. Senderen sender meget regelmæssigt (hver
  1794-1799 s målt), så broen vågner på timer ca. 15 s før den forventede pakke, lytter i ca. 30 s, kvitterer,
  gemmer målingen i RTC-hukommelsen og sover igen. Misser den pakken (fx efter strømsvigt), lytter den
  uafbrudt, til den har fanget senderen igen. Vækkes også af WAKE fra S3-boardet og svarer over UART.
  DIO1 kan ikke vække fra dyb dvale: den sidder på GPIO39, og kun GPIO0-21 kan vække ESP32-S3 fra dyb dvale
  (fra let dvale kan alle GPIO). WAKE skal derfor sidde på D0-D5 (GPIO1-6).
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
| WAKE | S3 → bro | Vækker broen fra dyb dvale (ext0). Skal sidde på D0-D5 på broen |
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

### Synkronisering af broen (faste lyttevinduer)

Broen ved ikke selv, hvornår senderen sender. Den lærer det af den første pakke, den hører, og bruger så, at
senderen sender hver halve time.

- **Opstart:** broen lytter uafbrudt (radio i RX, ESP32 i let dvale, ca. 5-6 mA), indtil den har hørt
  senderen. Det tager højst 30 minutter og koster højst ca. 3 mAh, én gang. I praksis: tænd broen først, og
  tryk R på senderen, så sender den med det samme, og de er synkroniseret på få sekunder.
- **Normal drift:** broen sover i dyb dvale til ca. 15 s før den forventede pakke og lytter i et vindue på ca.
  30 s. Den måler senderens reelle interval mellem pakkerne (målt 1793-1799 s), så senderens unøjagtige ur
  ikke gør noget.
- **Tabt synkronisering** (en pakke forsvinder, senderen genstartes): næste vindue gøres bredere. Efter et par
  missede vinduer lytter broen uafbrudt igen som ved opstart, til den har fanget senderen.
- **Gensendelser:** en gensendt pakke kommer op til ca. 10 s senere end normalt, men senderens næste
  opvågning regnes fra dens oprindelige opvågning. Derfor får datapakken et nyt felt, "ms siden opvågning",
  så broen kan regne præcist tilbage. Det kræver pakkeformat version 2 på både sender og bro.
- **WAKE fra S3-boardet** midt i en dvale ændrer ikke planen: broen svarer over UART og sover videre til næste
  vindue. Tidspunktet ligger i RTC-hukommelsen.

At lytte er det dyreste, broen gør (radioen ca. 5 mA mod næsten ingenting i dyb dvale). Lyttede den hele
tiden, ville en 18650 være tom på ca. 3 uger. Det er bredden på vinduerne, der afgør, om batteriet holder
sæsonen:

| Situation | Hvor længe | Forbrug |
|---|---|---|
| Opstart, venter på første pakke | Højst 30 min, én gang | Højst ca. 3 mAh |
| Normal drift, lyttevinduer | Ca. 30 s hvert 30. minut | Ca. 2 mAh pr. døgn |
| Dyb dvale resten af tiden | Ca. 98 % af tiden | Næsten ingenting |

## Strøm

| Enhed | Forventet gennemsnit | Kommentar |
|---|---|---|
| Sender | ca. 0,1-0,2 mA | Dyb dvale, kort opvågning hvert 30. min. Skal måles |
| Bro, altid vågen | ca. 30-50 mA | ESP32-S3 vågen. Kun til test på USB |
| Bro, radio lytter hele tiden + let dvale | ca. 5-6 mA (130 mAh/døgn) | En 18650 holder ca. 3 uger |
| Bro, RX duty cycle + let dvale | ca. 1-1,5 mA | Ca. 2-3 måneder. Senderen skal have lang preamble |
| Bro, faste lyttevinduer + dyb dvale | ca. 2-4 mAh/døgn | Valgt (2026-11-30). Hele sæsonen på én 18650. Skal måles |

Estimater, ikke målinger. Mål med en strømprofiler (fx PPK2).

### Batteri og sæson

Hytten bruges fra ca. midten af august til omkring april (ca. 240 døgn).

- **Sender:** én 18650 Li-ion (3000-3500 mAh, kvalitetscelle) på XIAO'ens BAT-plader, gerne i holder.
  Lades hjemme ved stuetemperatur, kører kun på afladning i frost.
  Ca. 2,5 mAh pr. døgn giver ca. 600 mAh pr. sæson. Én opladning pr. sæson er rigeligt, også med halv
  kapacitet i kulde. Det er også i orden at lade 1-2 gange i løbet af vinteren, så der er plads til at måle
  oftere eller sende med mere margin.
- **Bro:** med faste lyttevinduer ca. 2-4 mAh pr. døgn, ca. 0,5-1 Ah pr. sæson. Én 18650 rækker, med plads
  til at lade 1-2 gange om vinteren ligesom senderen.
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
- [x] `sender` med dyb dvale og 30 minutter på stolpen, første døgn (2026-11-29 15:10 til 2026-11-30 15:37):
  50 pakker, ingen huller, ingen gensendinger, interval 1793-1799 s (RC-oscillatoren ca. 0,3 % hurtig).
  RSSI gns. -76,6 dBm, SNR gns. 8,4 dB, 0,2-4,8 °C. Batteriet 4087 mV før og efter: faldet er under
  målestøjen (±5 mV). Hvilestrømmen skal måles direkte med µA-område, eller over uger i loggen
- [x] Samme opsætning i 5 døgn (2026-11-29 14:41 til 2026-12-04 14:55, stoppet før ugen var gået, da vi
  havde nok): 242 pakker, ingen huller, ingen gensendinger. Interval 1792-1801 s (gns. 1795,9 s) og ens fra
  -2,4 til 7,9 °C, så temperaturen flytter ikke senderens ur målbart. Uden kabel-perioden (se nedenfor) RSSI
  -70 til -90 dBm (gns. -75,9), SNR i loftet (5,3-11 dB). Frost ned til -2,4 °C ændrede intet.
  Batteriet lå på 4084-4092 mV i døgngennemsnit hele perioden, ingen målbar aflading (kulde giver nogle få mV
  lavere). 2026-12-01 06:10-15:50 lå et USB-kabel tæt op ad broens antenne: RSSI faldt til -91 til -104 dBm
  og SNR helt ned til -4,25 dB, altså 13-31 dB tab. Efter kablet blev flyttet: -70 til -74 dBm, et par dB
  bedre end før, så kablet har nok kostet lidt hele tiden
- [ ] WAKE + UART mellem broen og S3-boardet, mens broen kører på USB (hele kæden til ThingSpeak først)
- [ ] S3: nye felter (navn i NVS / feltplan, se åbne spørgsmål)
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
- [ ] Broen med faste lyttevinduer og dyb dvale (timer + WAKE), genfangst efter tabt synkronisering. Mål strømmen

### 5. Søen
- [ ] Kasse printet i ASA eller PETG, pakning i låget, drænhul, silicagel
- [ ] Hurtig montering på stolpen (beslag/skinne), så hele kassen med føler kan tages med hjem og lades
- [ ] Stolpe i søen: antennen mindst 1 m over vandet, kassen vender mod hytten
- [ ] Broen ca. 2 m oppe på en bjælke under trætaget, antennen lodret og et par cm fri af bjælken.
  Træ dæmper kun få dB. Hold den fri af metal (tagplader, tagrende, beslag). Ikke bag energiglas,
  som kan dæmpe 20-30 dB. Placering: hytten ved saunaen (træ, lukket med vægge og dør i sæsonen), på
  den øverste vandrette bjælke under taget. Ikke inde i selve saunaen (varme og fugt)
- [ ] Kablerne til broen (WAKE, UART, GND, strøm) føres væk fra antennen ud af modulets bund og vinkelret på
  antennen, ikke op langs den. Antennen skal sidde frit med 10-20 cm til kabler og metal, og så ingen kan
  lægge ting op ad den (et USB-kabel kostede 13-31 dB i haven)
- [ ] Hyttens board skiftes fra den gamle A7670 til et S3-board

## Åbne spørgsmål

- Hvilke ThingSpeak-felter skal vandtemperatur, senderens batteri og LoRa-signal have? Alle 8 er brugt
  på testkanalen (field6-8 er Bluetooth i dag).
- Sendestyrke og SF: fast, eller lad senderen justere efter RSSI/SNR fra ACK?
- Hvor bredt skal lyttevinduet være, og hvor længe skal broen lytte uafbrudt efter tabt synkronisering?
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
| 2026-11-30 | Broen bruger faste lyttevinduer og dyb dvale (ikke DIO1-opvågning, som GPIO39 ikke kan). Én 18650 til broen. WAKE + UART testes først med broen på USB |
| 2026-12-04 | Ugetesten stoppet efter 5 døgn uden et eneste tab. Det er nok til at gå videre |

## Erfaringer

- Den gamle logger ved søen brugte Sigfox og var ustabil. LTE har været meget bedre.
- Coded PHY ændrer ikke RSSI, kun hvor svagt et signal der kan modtages (ca. -105 mod -97 dBm på 1M).
- iPhone (iPhone 13, nRF Connect) kan ikke se Coded PHY.
- Metal tæt på antennen (ståltag 25 cm væk) koster signal.
- Et kabel tæt op ad antennen koster endnu mere: et USB-kabel ved broens antenne gav 13-31 dB tab
  (2026-12-01). Når både RSSI og SNR falder, er det signalet, der svækkes (skygge eller en forstyrret
  antenne). Falder kun SNR ved normal RSSI, er det støj.
- Senderens interval på 30 minutter varierede kun 1792-1801 s over 5 døgn og fra -2,4 til 7,9 °C. Det er
  et godt grundlag for brovinduerne på ±15 s.
- PLA er fint til en vintertest. Til flere år udendørs bruges ASA eller PETG.
- Meshtastic: de to kit hørte ikke hinanden, fordi det ene havde forkert region, og de stod på hver sit
  preset (Medium og Long). Region og modem-preset skal være ens på begge. Det samme gælder vores egen
  firmware: frekvens, SF, båndbredde og sync word skal matche.
