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
| Hyttens board | LilyGO T-SIM7670G-S3-Standard, `s3/S3Firmware`, DS18B20 som indeføler | Kører (test i soveværelset) |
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

### Ledninger på broen

![Ledningsdiagram for broen med batteri, spændingsdeler og forbindelse til S3-boardet](images/soen-bridge-wiring.svg)

### Forbindelse bro ↔ S3-board

| Signal | Retning | Broen | S3-boardet | Note |
|---|---|---|---|---|
| WAKE | S3 → bro | D1 (GPIO2) | 21 | Høj = spørg efter målingen. Vækker broen fra dyb dvale (ext0, derfor D0-D5). Broen har intern pull-down |
| Data | bro → S3 | D4 (GPIO5, TX) | RX-benet (GPIO44) | UART 115200 baud |
| Data | S3 → bro | D5 (GPIO6, RX) | TX-benet (GPIO43) | Bruges ikke endnu |
| GND | fælles | GND | GND | Hver enhed har sit eget batteri |

1 kΩ i serie på hver signalledning, så en enhed uden strøm ikke fødes gennem beskyttelsesdioderne.
TX og RX skal krydses. Benene mærket TX og RX på S3-boardet er UART0 (GPIO43/44), ikke 47/14. Loggen går over
USB, så UART0 er fri. Boot-ROM'en skriver lidt tekst på TX ved hver opstart, men broen læser ikke sin RX.
Broen bruger ikke D6/D7 (UART0), fordi dens egen opstartstekst ellers ville ende hos S3-boardet. D0 holdes fri
til en spændingsdeler til broens batteri.

## Protokol (udkast)

**Sender → bro:** formatversion, tæller, temperatur (1/100 °C), batteri (mV), antal gensendinger,
sendestyrke (dBm).
**Bro → sender (ACK):** tæller, RSSI og SNR for den modtagne pakke.
**Bro → S3 (UART):** temperatur, batteri, målingens alder, LoRa RSSI/SNR. Broen sender kun en værdi, der er
under ca. 90 minutter gammel. Ellers sender den "ingen data", så en gammel værdi ikke uploades som ny.

I koden (2026-12-05): S3-boardet hæver WAKE og venter op til 2 s på én linje. Broen svarer på en stigende
flanke, i dag efter ca. 5 ms:

```
$SOEN,1,<tæller>,<alder s>,<temp 1/100 °C, tom = følerfejl>,<batteri mV>,<RSSI dBm>,<SNR 1/4 dB>*HH
$SOEN,1,NODATA*HH
```

HH er XOR af tegnene mellem `$` og `*`, som i NMEA. Eksempel: `$SOEN,1,291,38,-200,4081,-76,32*04` er pakke
291, modtaget for 38 s siden, -2,00 °C, 4081 mV, -76 dBm og SNR 8 dB. S3-boardet lægger temperatur, batteri
og RSSI i field6-8. Ved intet svar, forkert checksum eller NODATA udelades felterne. Svarer broen ikke, logger
S3-boardet, om RX-ledningen hviler høj (forbundet) eller lav (ledning mangler eller broen er slukket).

Format 2 (2026-12-10, broen med spændingsdeler og S3 v5): broens egen batterispænding står sidst, også ved
NODATA. S3 v5 læser både format 1 og 2 og lægger broens spænding i field5 i stedet for vDrop (kun på
S3-boardet; saunaboardet har sin egen sketch):

```
$SOEN,2,<tæller>,<alder s>,<temp>,<batteri mV>,<RSSI dBm>,<SNR 1/4 dB>,<broens batteri mV>*HH
$SOEN,2,NODATA,<broens batteri mV>*HH
```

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

Sådan blev det i koden (`bridge.cpp`, 2026-12-07):

- Broen sover til 15 s før den forventede pakke og lytter, til pakken kommer, dog højst til 20 s efter.
  Efter en pakke sover den med det samme. Hvert mistet vindue i træk gør vinduet 15 s bredere i begge ender.
  Efter 3 mistede vinduer søger den.
- Søgning: lytter uafbrudt i 31 min (et helt senderinterval). Hører den intet, sover den en time og søger igen,
  så batteriet ikke tømmes, mens senderen er hjemme til opladning.
- Intervallet måles på broens eget ur, som i dyb dvale er en RC-oscillator, der går ca. 0,5 % for hurtigt
  (1804-1808 s for senderens ca. 1796 s). Den første måling erstatter derfor startværdien med det samme, den
  anden tæller halvt, derefter en fjerdedel. Indtil første måling er vinduet 45 s bredere i begge ender.
- Kun pakker i første forsøg bruges til tidsmåling. En gensendelse giver data, men flytter ikke ankeret,
  medmindre broen ikke har noget bedre. Pakkeformat version 2 ("ms siden opvågning") er derfor ikke nødvendig.
- WAKE (ext0 på D1): broen svarer først og logger bagefter. Før dyb dvale venter den, til S3-boardet har sænket
  WAKE, ellers ville ext0 vække den med det samme.
- Envs: `bridge` (altid vågen på USB, planen logges kun), `bridge-sleep-test` (dyb dvale, vågen i vinduerne,
  venter 3 s efter hver opvågning, så loggeren kan nå at åbne porten) og `bridge-sleep` (felt, let dvale også
  i vinduerne, ikke testet).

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
- [x] WAKE + UART mellem broen og S3-boardet, mens broen kører på USB (2026-12-05, S3 v4). Hele kæden virker:
  pakke #291 fra stolpen (-2,00 °C) nåede ThingSpeak 46 s efter, den blev sendt. Svaret kommer efter 4-7 ms.
  Første forsøg fejlede, fordi ledningerne sad på S3-boardets TX/RX-ben (GPIO43/44) og ikke på 47/14 som i
  koden. Koden bruger nu TX/RX-benene. Broen retter også en gammel fejl: samme tæller ved første forsøg
  betyder, at senderen er genstartet, ikke en gensending
- [x] S3: field6-8 på testkanalen er nu LoRa (temperatur, senderens batteri, RSSI) i stedet for Bluetooth.
  `REMOTE_SENSOR_LORA 0` skifter tilbage. Felterne er omdøbt i ThingSpeak (Lora Temp, Lora Batteri, Lora RSSI),
  og hjemmesiden følger med
- [x] Hele kæden et døgn (2026-12-05 15:56 til 2026-12-06 11:18): 41 af 41 pakker, ingen huller eller
  gensendinger. Alle 14 timeuploads havde LoRa-data i field6-8, ca. 8 s efter WAKE, og data var 7-17 min
  gamle. Ingen NODATA. S3's cyklus er ca. 61,5 min, så uploadtidspunktet flytter sig ca. 1,5 min i timen.
  Tåge om natten gav dyk i signalet (se Erfaringer), men intet tab
- [x] Andet døgn (2026-12-06 11:48 til 2026-12-07 17:44): 61 af 61 pakker (102 i træk siden broens genstart),
  ingen huller, gensendinger eller CRC-fejl. Interval 1787-1799 s. RSSI -73 til -81 dBm i 6-timers gennemsnit
  (laveste -86), SNR 5-8 dB, ingen tåge og intet dyk. -2,1 til 7,1 °C, batteri 4073-4108 mV. Alle 23
  timeuploads havde LoRa-data, data 0-1763 s gamle, ingen NODATA. En WAKE i samme sekund som en ny pakke gav
  den nye værdi (alder 0). WAKE + UART regnes for testet med broen på USB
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
- [x] Broen med faste lyttevinduer og dyb dvale (timer + WAKE), `bridge-sleep-test` på USB, 2026-12-07 19:44
  til 2026-12-08 15:41: 40 vinduer, 40 ramt, 41 pakker, 0 tabt, ingen søgninger efter den første. Pakkerne kom
  -6,2 til +7,0 s fra det forventede (vinduet er -15/+20 s), så vinduet skal ikke gøres smallere. Lært interval
  1804-1808 s. Broen er vågen ca. 17 s pr. vindue (heraf 3 s til loggen). Alle 13 uploads havde LoRa-data, og
  broen svarer 20 ms efter, at WAKE har vækket den. Den første version fangede sit første vindue +19,5 s inde,
  fordi broens ur går for hurtigt i dyb dvale. Derfor lærer den nu intervallet hurtigere og starter bredere
- [x] Spændingsdeler på broen (2 x 1 MOhm fra BAT+ til D0, 100 nF), 18650 på BAT-pladerne (2026-12-09, se
  ledningsdiagrammet). Broen skriver spændingen i loggen. Første måling 4137 mV mod 4,185 V på multimeteret
  under opladning (1,1 % lavt), faktoren 2,0 beholdes indtil videre. Broen kørte allerede på cellen, mens den
  blev loddet og sat til, og beholdt sin rytme
- [x] Broen på cellen alene (`bridge-sleep-test`, uden USB) i et døgn, 2026-12-09 16:45 til 2026-12-10 16:00:
  alle 17 uploads havde friske LoRa-data, RSSI -77 til -85 dBm. Cellen faldt fra 4,185 V (under opladning) til
  4,16-4,17 V. Overslag for testudgaven: ca. 10-12 mAh/døgn (ca. 15 s vågen pr. vindue ved fuld CPU), altså
  over de 2-4 mAh/døgn i Strøm. Ikke målt
- [x] Broens batteri på hjemmesiden (2026-12-10): broen sender format 2, S3 v5 lægger spændingen i field5
  ("Bro Batteri" på ThingSpeak), og testsiden viser den i stedet for vDrop. Gamle vDrop-værdier under 2000
  mV vises ikke. Første upload kl. 17:01 (entry 606): 4090 mV, mens multimeteret om formiddagen viste
  4,16-4,17 V. Broen måler altså 1-2 % lavt. 2026-12-11: 4072 mV mod 4,15 V på multimeteret (1,9 % lavt), så
  broens faktor er sat til 2,038. Senderen passede med 2,0, så det er forskel mellem de to XIAO'er
- [x] Kæden på batteri med S3 v5 i et døgn (2026-12-10 17:01 til 2026-12-11 15:12): alle 17 uploads havde
  broens spænding og friske LoRa-data, RSSI -74 til -88 dBm. Broens celle faldt ca. 15 mV (4090 til 4072 mV)
- [x] S3 v6 (2026-12-12): indeføleren (field3) er en DS18B20 på GPIO12 i stedet for MAX6675. Ben 3 på
  stikrækken (printet: SCK), 3V3 på ben 16, GND på ben 15, 4,7 kOhm fra DATA til 3V3. Første måling 21,7 °C,
  upload entry 639. Grænsen er 125 °C (saunaen kan passere 85 °C); udeføleren på GPIO16 er uændret. MAX6675
  brugte typisk 0,7 mA hele tiden, også i dvale, mod ca. 1 µA for en DS18B20 i hvile
- [ ] `bridge-sleep` (let dvale i vinduerne) uden USB, og mål strømmen. Genfangst efter tabt synkronisering
  (sluk senderen en time) er heller ikke testet endnu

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
- [x] Sauna-boardet (A7670, Søen-kanalen) hjemme til reparation 2026-12-15: v16 af `A7670ETest` over USB
  (NVS bevaret: Søen-nøgle, OTA-mappe `a7670e-stable`). Indeføleren (field3) er en DS18B20 på GPIO18 (hvor
  MAX6675's SCK sad), 4,7 kOhm til 3V3, føler i metalhus med sort kabel (sandsynligvis PVC, ikke bekræftet). Bluetooth-scanningen er fjernet (bruges ikke på
  A7670-boardene), så firmwaren fylder 426 kB mod ca. 1,07 MB. Første måling 21,4 °C, entry 41987. Backup af
  v14-flashen ligger uden for git
- [ ] Hyttens board skiftes fra den gamle A7670 til et S3-board

## Åbne spørgsmål

- Hvilke ThingSpeak-felter skal vandtemperatur, senderens batteri og LoRa-signal have på Søen-kanalen?
  Testkanalen bruger field6-8 (2026-12-05). På Søen er field6 tiltænkt LTE-signalet (dBm) fra
  A7670ETest v17, og field7-8 bruges midlertidigt til diagnose (v18), så LoRa-data skal fordeles på ny dér.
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
| 2026-12-05 | Testkanalens field6-8 viser LoRa i stedet for Bluetooth. Bluetooth-modulet bruges ikke længere |
| 2026-12-05 | Broen svarer S3-boardet med en tekstlinje i NMEA-stil med checksum, 115200 baud, når WAKE går høj |
| 2026-12-08 | Broens vinduer og dyb dvale virker. Vinduet forbliver -15/+20 s. Næste skridt: batteri, spændingsdeler og strømmåling |
| 2026-12-10 | Broen kører på sin 18650 med spændingsdeler. Næste skridt: `bridge-sleep` (let dvale i vinduerne) og strømmåling |
| 2026-12-10 | Testkanalens field5 viser broens batteri i stedet for vDrop. Linjen til S3 får broens spænding som format 2 |
| 2026-12-12 | S3-boardets indeføler er en DS18B20 i stedet for MAX6675 (firmware v6). Sauna-boardet beholder MAX6675 |
| 2026-12-15 | Sauna-boardet får også DS18B20 (A7670ETest v16, GPIO18) og mister Bluetooth-scanningen |

## Erfaringer

- Den gamle logger ved søen brugte Sigfox og var ustabil. LTE har været meget bedre.
- Coded PHY ændrer ikke RSSI, kun hvor svagt et signal der kan modtages (ca. -105 mod -97 dBm på 1M).
- iPhone (iPhone 13, nRF Connect) kan ikke se Coded PHY.
- Metal tæt på antennen (ståltag 25 cm væk) koster signal.
- Et kabel tæt op ad antennen koster endnu mere: et USB-kabel ved broens antenne gav 13-31 dB tab
  (2026-12-01). Når både RSSI og SNR falder, er det signalet, der svækkes (skygge eller en forstyrret
  antenne). Falder kun SNR ved normal RSSI, er det støj.
- Tåge og dug dæmper. Natten til 2026-12-06 (tåge, 0 → 4 °C) faldt RSSI fra ca. -80 til -86 … -90 dBm
  fra kl. 23 til kl. 10, med dyk til -100 dBm og SNR ned til -6,25 dB (ca. 18-24 dB under normalt). Begge
  faldt sammen, altså dæmpning, nok fugt på antenne, kasse og planter. Selve tågen dæmper næsten intet ved
  869 MHz. Intet tab, men kun ca. 9 dB margin til SF10's grænse (-15 dB) i det værste dyk. Ved søen med
  tåge over vandet skal der regnes med det samme.
- ESP32-S3's ur i dyb dvale (RC-oscillator) går ca. 0,5-1 % forkert og flytter sig lidt med temperaturen. Mål
  tider på samme ur, som man sover på, så fejlen går ud. Første forsøg ramte vinduet med kun 0,5 s til overs.
- USB-loggen på en enhed i dyb dvale mister linjer: porten forsvinder ved hver dvale, og Windows når ikke altid
  at åbne den igen. Tæl i enheden selv (RTC-hukommelse) og skriv tællerne i hver logblok.
- Senderens interval på 30 minutter varierede kun 1792-1801 s over 5 døgn og fra -2,4 til 7,9 °C. Det er
  et godt grundlag for brovinduerne på ±15 s.
- Hullet i uploads fra ca. kl. 22:30 til 06:00 er natpausen, ikke en fejl: S3-boardet og saunaboardet sender
  kun mellem kl. 06 og 23 (`ACTIVE_START_HOUR`/`ACTIVE_END_HOUR`). Broen passer sine vinduer hele natten, og
  det første upload om morgenen har frisk LoRa-data. (Natten til 2026-12-10 blev hullet først fejlagtigt
  tolket som et udfald hos operatøren, fordi begge boards havde det samtidig.)
- LilyGO's online-diagram passer ikke med stikrækken på T-SIM7670G-S3 (ben 1 = V_BAT): diagrammet viser IO12
  på ben 5, men GPIO12 sidder på ben 3 (printet: SCK). Følg teksten på printet. En DS18B20 på det forkerte ben
  giver bare "no sensor found" (2026-12-12).
- PLA er fint til en vintertest. Til flere år udendørs bruges ASA eller PETG.
- Meshtastic: de to kit hørte ikke hinanden, fordi det ene havde forkert region, og de stod på hver sit
  preset (Medium og Long). Region og modem-preset skal være ens på begge. Det samme gælder vores egen
  firmware: frekvens, SF, båndbredde og sync word skal matche.
