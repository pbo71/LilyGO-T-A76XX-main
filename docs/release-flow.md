# Release-flow

Sådan går kode fra en ændring til et board i felten. Den tekniske opsætning af OTA står i
[OTA_SETUP_GUIDE.md](../OTA_SETUP_GUIDE.md). Dette dokument beskriver arbejdsgangen.

## To repoer

| Repo | Synlighed | Indhold |
|---|---|---|
| `LilyGO-T-A76XX-main` (dette repo) | Privat | Kildekode, dokumentation, hjemmeside (`web/`) |
| `pbo71/esp-firmware` | **Offentligt** | Kun færdige firmwarefiler, som boardsene henter over mobilnettet |

Lokale kloner ligger side om side: `source/repos/LilyGO-T-A76XX-main` og `source/repos/esp-firmware`.

## Branches i kilderepoet

- Der arbejdes på **`development1`**. Ændringer testes på hardware herfra.
- Claude committer, når du beder om det. **Du pusher selv.**
- Der laves ingen pull requests til `main`, medmindre du beder om det.

## Projekter og boards

| Projekt | Board | Build-env | OTA-mappe |
|---|---|---|---|
| `examples/A7670ETest` | Testboard (T-A7670E, ESP32) | `T-A7670X` | `a7670e` |
| `examples/A7670ETest` | Saunaboard ved Søen (T-A7670E) | `T-A7670X` | `a7670e-stable` |
| `s3/S3Firmware` | T-SIM7670G-S3-Standard | `T-SIM7670G-S3` | `sim7670g-s3` (ikke udgivet) |
| `xiao/XiaoBleSender` | XIAO nRF52840 i skuret | `xiao` | Ingen OTA, flashes via USB |
| `examples/SoenA7670Temp` | Gammel sauna-firmware | | Rør ikke, kun historik |

Testboardet og saunaboardet kører **samme binære fil**. Forskellen ligger i NVS:
ThingSpeak-nøgle, SMS-nummer og eventuelt OTA-mappen (`ota_dir`).

Udgivet pr. 2026-12-26: `a7670e` v15, `a7670e-stable` v22. Saunaboardet har kørt v20/v21 siden 2026-12-24 kl. 13:50 uden
genstarter, også i en varm sauna. Det henter v22 ved næste daglige tjek.

v16 læser indeføleren som DS18B20 på GPIO18 og har ingen Bluetooth. Testboardet (`a7670e`) må først få v16,
når dets MAX6675 er skiftet til en DS18B20, ellers mister det indetemperaturen.

v17 (udgivet til `a7670e-stable` 2026-12-20): ekstra måling først ved 10 graders stigning og højst én pr. 30 min,
ingen dobbeltmåling kl. 6 eller efter koldstart, og LTE-signalet (dBm) i field6. Signalet i field6 er ikke
testet med et rigtigt modem før udgivelsen, fordi det gamle testboard mangler SIM-kort.

v18 (udgivet til `a7670e-stable` 2026-12-22, ikke testet på hardware før udgivelsen): diagnosefelter, fordi
saunaboardet stadig sender for tætte målinger under opvarmning, selv om v17's regler ikke tillader det.
field7 = årsag til målingen (1 fast tid, 2 ekstra ved stigning, 3 intet ur, 4 ny version bekræfter sig selv),
field8 = seneste rigtige genstart siden sidste upload (`esp_reset_reason_t`: 8 ingen, 1 strøm på, 3 software,
4 crash, 6 watchdog, 9 spændingsdyk). Felterne kan fjernes igen, når årsagen er fundet.

v19 (udgivet til `a7670e-stable` 2026-12-22): v18 viste, at ESP32'en låser (interrupt watchdog, kode 5) før næsten
hver upload. Genstarten slettede tidsplanen i RTC-hukommelsen, og det gav de tætte målinger. Tidsplanen overlever nu
en genstart, og en afbrudt måling prøves igen højst to gange (field7 = 5). field8 = 100 * trin + genstartskode, hvor
trinnene er `STEP_*` i `HttpsBuiltlnGet.ino` (fx 3205 = trin 32, kode 5). Årsagen til selve låsningen blev
fundet med v20. Testet på testboardet uden SIM-kort; uploaden er ikke testet før udgivelsen.

v20 (udgivet til `a7670e-stable` 2026-12-23): retter genstarten ved hver måling. Saunaboardet viste altid trin 20
(2005 eller 2009). Målt med oscilloskop på testboardet på batteri: når GPIO12 tænder modemmets forsyning, og
modemmets kondensatorer (ca. 170 uF) er tomme, falder 3V3 til 1,6-2,2 V i 1-2 ms, og ESP32'en genstarter. Med 5 V på USB
er forsyningen altid tændt, så fejlen ses kun på batteri.
- Forsyningen holdes nu tændt i deep sleep (GPIO12 holdes høj), og kun selve modemmet slukkes. Dykket kommer derfor kun
  ved koldstart, og efter en pause med for lavt batteri eller et modem, der ikke svarer.
- En RTC-watchdog med eget ur genstarter boardet, hvis det er vågent i mere end ca. 20 minutter. Saunaboardet har været
  tavst to gange (2026-12-18 og 2026-12-23) med fuldt batteri og godt signal, formentlig fordi ESP32'en hang helt.
- Testet på batteri uden dyk efter dvale, og watchdoggen med en fremprovokeret låsning
  (`-DCRASH_TEST_STEP=20 -DCRASH_TEST_HANG -DAWAKE_LIMIT_SEC=15`). Ikke testet før udgivelsen: upload og strømforbruget
  i dvale.

v21 (udgivet til `a7670e-stable` 2026-12-25): v20 sendte næsten aldrig LTE-signalet (field6), fordi modemmet svarede
"ukendt" (99) på `AT+CSQ`. Formentlig er det hurtigere på nettet, når forsyningen holdes tændt, og har ikke målt signalet
endnu. Programmet spørger nu igen hvert sekund i op til 10 sekunder. Kun bygget, ikke testet på hardware før udgivelsen,
fordi testboardet mangler SIM-kort.

v22 (udgivet til `a7670e-stable` 2026-12-26): på v21 manglede der enkelte meldinger, uden at boardet genstartede (4 på et
døgn, alle med varm sauna), og 2026-12-26 var det tavst fra kl. 15:59 til 17:54 og kom selv tilbage med svagere signal
(-89 dBm mod normalt -77). Årsagen er ukendt; mobilforbindelsen, antennen eller modemmet er mistænkt.
- En melding, der ikke kommer frem, prøves igen efter 5 minutter, højst to gange, derefter normal plan (field7 = 6).
- field8 viser, hvor den fejlede: 10000 * HTTP-resultat + 100 * trin (fx 3200 = kom ikke på nettet, 7135200 = HTTP-fejl 713).
  De sidste to cifre er altid 00, i modsætning til koden for en genstart.
- Testet på testboardet: schedule-testen og det rigtige build uden SIM-kort. Ikke testet: upload og HTTP-koderne.

## Faste regler

- `secrets.h` (`examples/A7670ETest/secrets.h`, `s3/S3Firmware/src/secrets.h`) og `web/config.php`
  committes **aldrig**.
- Provision-buildet (`*-provision`) indeholder hemmelighederne og udgives **aldrig**.
  `tools/ota_publish.py` nægter at udgive det.
- Ingen push til `esp-firmware` uden din godkendelse, fordi repoet er offentligt.
- Saunaboardet (`a7670e-stable`) opdateres kun, når du har set versionen virke på testboardet
  og siger ja.
- Backup-filen af saunaboardets gamle flash (`source/repos/backups/soen-a7670-*-full.bin`, uden
  for repoet) indeholder Søens nøgle og skal aldrig i git.

## En release (A7670ETest)

1. **Ret koden** på `development1` og hæv `FIRMWARE_VERSION` i `HttpsBuiltlnGet.ino`.
2. **Byg:** `pio run -e T-A7670X`
3. **Test på USB** (valgfrit, men anbefalet ved større ændringer):
   `pio run -e T-A7670X -t upload -t monitor`
   Uden SIM-kort og føler: `pio run -e T-A7670X-schedule-test -t upload -t monitor` afspiller en dag
   med saunatemperaturer på få minutter og viser, hvornår der rapporteres. Udgives aldrig.
4. **Commit** i kilderepoet. Du pusher.
5. **Udgiv til testmappen:**
   ```bash
   python -I tools/ota_publish.py ../esp-firmware
   git -C ../esp-firmware add a7670e
   git -C ../esp-firmware commit -m "Firmware version N"
   git -C ../esp-firmware push        # kun efter godkendelse
   ```
6. **Vent:** Testboardet henter versionen ved næste tjek. `raw.githubusercontent.com` kan cache
   `version.txt` i op til 5 minutter. Tryk reset for at tjekke med det samme.
7. **Tjek** ThingSpeak og hjemmesiden: field1 viser den kørende version.
8. **Stable** (kun efter din godkendelse):
   ```bash
   python -I tools/ota_publish.py ../esp-firmware a7670e-stable
   git -C ../esp-firmware add a7670e-stable
   git -C ../esp-firmware commit -m "Firmware version N to stable"
   git -C ../esp-firmware push
   ```

Går en ny version ned, eller sender den ikke data inden for 3 kørsler, ruller boardet selv tilbage og
installerer ikke den version igen. Ret fejlen, og udgiv N+1.

## S3Firmware

Flashes indtil videre via USB:

```bash
cd s3/S3Firmware
pio run -e T-SIM7670G-S3 -t upload
```

Boardet går i deep sleep og slipper USB. Hold **BOOT**, tryk **RST**, slip BOOT, flash, og tryk RST
bagefter.

Mappen `sim7670g-s3` er ikke oprettet i `esp-firmware` endnu. `tools/ota_publish.py` kender kun
A7670ETest og skal udvides, før S3'en kan opdateres over OTA.

## Første flash af et nyt board

1. Udfyld `secrets.h` ud fra `secrets.h.example`.
2. Flash provision-buildet én gang via USB, fx `pio run -e T-A7670X-provision -t upload -t monitor`.
   Loggen skal vise `PROVISION: secrets written to NVS`.
3. Flash det almindelige build. Hemmelighederne bliver liggende i NVS.

## Hjemmesiden

`web/` uploades manuelt til webhotellet (iot.boegebjerg.eu). Claude kan ikke uploade dertil.
`web/config.php` har hemmeligheden og committes ikke.
