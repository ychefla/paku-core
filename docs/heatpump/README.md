# ILP-ohjain: Mitsubishi MSZ-GE25VA CN105 → ESP32

Honkarannan mökin ilmalämpöpumpun etäohjaus. ESP32 juttelee sisäyksikön CN105-sarjaportin kanssa ja liittyy paku-core-firmwareen (https://github.com/ychefla/paku-core) MQTT:n kautta.

- Kytkentäkaavio: [kytkentakaavio.svg](kytkentakaavio.svg) (koko ohjesivu: [kytkentakaavio.html](kytkentakaavio.html))
- Tila 2026-11-28: CN105-pistoke ja johdotus juotettu vapaana johdotuksena (ei piirilevyä). CN105-puolen johtoa jäi n. 10 cm → jatketaan 30–50 cm:iin, jos elektroniikka sijoitetaan sisäyksikön ulkopuolelle (suositus).

## Laitteisto

| Osa | Malli |
|---|---|
| ILP | Mitsubishi Electric MSZ-GE25VA (CN105 olemassa) |
| MCU | ESP32-WROOM-32D devkit HW-394A, 30 pinniä, CH340C, USB-C (klassinen ESP32, ei PSRAM) |
| Tasonmuunnin | SparkFun BOB-12009 (BSS138), kanavat 1–2 |
| Hakkuri | Recom R-78K5.0-1.0 (12 V → 5 V, 1 A), pinnit 1 Vin, 2 GND, 3 Vout (tarkista datalehdestä) |
| Virranvalinta | J1 = Sullins PEC03SAAN 3-pin + jumpperi |
| Kondensaattorit | C1 0,1 µF (R-78K tulo), C2 220 µF/10 V + C3 0,1 µF (ESP VIN–GND) |
| CN105-pistoke | JST PAP-05V-S + APAPA22K305 (SPHD-pinnit) |

Ruuvi-skannaus jää erilliselle ESP32-S3 N16R8:lle (paku-core `honkaranta-s3`). ILP-ohjain on oma laitteensa ilman BLE:tä, jolloin Wi-Fi + TLS + OTA mahtuvat klassiseen ESP32:een.

## CN105-pinnit

| Pinni | Signaali | Kytkentä |
|---|---|---|
| 1 | 12 V | R-78K Vin |
| 2 | GND | R-78K GND (maan ketju alkaa tästä) |
| 3 | 5 V (ILP:n logiikka) | J1 A ja BSS138 HV (referenssi) |
| 4 | TX (ILP → ESP, 5 V logiikka) | BSS138 HV1 → LV1 → ESP GPIO16 (RX2) |
| 5 | RX (ESP → ILP, 5 V logiikka) | BSS138 HV2 → LV2 → ESP GPIO17 (TX2) |

Pinni 1 on PAP-kotelon ▲-merkin puolella. Varmista mittaamalla ennen kytkemistä: pinnistä 2 pinniin 1 ≈ 12 V, pinniin 3 ≈ 5 V.

## Johtolista

| Nro | Mistä | Mihin | Signaali |
|---|---|---|---|
| W1 | CN105-1 | R-78K pinni 1 (Vin) | 12 V |
| W2 | CN105-2 | R-78K pinni 2 (GND) | GND |
| W3 | R-78K pinni 2 | ESP GND (ylärivi, VIN:n vieressä) | GND |
| W4 | ESP GND (alarivi, 3V3:n vieressä) | BSS138 GND (LV-puoli) | GND |
| W5 | CN105-3 | J1 A | 5 V (ILP) |
| W6 | J1 A | BSS138 HV | 5 V (ILP) |
| W7 | R-78K pinni 3 (Vout) | J1 C | +5 V |
| W8 | J1 B (keski) | ESP VIN | VIN |
| W9 | CN105-4 (TX) | BSS138 HV1 | ILP TX |
| W10 | CN105-5 (RX) | BSS138 HV2 | ILP RX |
| W11 | BSS138 LV1 | ESP D16 (RX2) | → ESP RX |
| W12 | BSS138 LV2 | ESP D17 (TX2) | ESP TX → |
| W13 | BSS138 LV | ESP 3V3 | 3,3 V |

C1 juotetaan R-78K:n jalkojen 1–2 väliin. C2 (+ VIN) ja C3 juotetaan ESP:n ylärivin vierekkäisten VIN- ja GND-pinnien väliin. BSS138:n HV-puolen GND jää tyhjäksi (yhdistetty levyllä LV-puolen GND:hen).

## Jumpperi J1 (virtalähde)

| Asento | ESP saa virtansa |
|---|---|
| A–B | Suoraan CN105:n 5 V:sta |
| B–C | CN105:n 12 V:sta R-78K:n kautta (suositus) |
| Irti | USB-C:stä (flashaus, pöytätestaus) |

Säännöt: USB kiinni = jumpperi irti. 220 µF/10 V vain 5 V -puolelle. Pistoke ILP:hen vain virrattomana.

## Firmware

- PlatformIO-ympäristö `honkaranta-hp`: pohjana `esp32-ch340c-30pin` (board `esp32dev`, `min_spiffs.csv` → OTA mahtuu), `DEVICE_MODEL="honkaranta-hp"`, `SITE_ID="honkaranta"`, `SITE_HONKARANTA` (valitsee secrets.h:sta Honkarannan MQTT-tunnukset), `HEATPUMP_ENABLED`. Ei BLE:tä, ei MiLightia eikä MaxxFania.
- OTA-workflow käyttää automaattisesti Honkarannan tunnuksia kaikille `honkaranta-*`-malleille.
- UART2: 2400 baud, 8E1, RX = GPIO16, TX = GPIO17.
- Kirjasto: SwiCago/HeatPump.
- MQTT-topicit noudattavat skeemaa `{site_id}/{system}/{device_id}/{topic_type}` (paku-iot `docs/mqtt_schema.md`). Broker sallii `honkaranta`-käyttäjälle vain `honkaranta/#`:
  - `honkaranta/climate/heatpump/data` — tila ja mittaukset (collector tallentaa kantaan → Grafana)
  - `honkaranta/climate/heatpump/control` — komennot
- Käynnistyssyy (`esp_reset_reason()`) lähetetään MQTT:hen → näkee brownout-resetit, jos virransyöttö ei riitä.

Toteutus: [heatpump_control.cpp](../../paku_core/src/heatpump_control.cpp). Käännös ja flashaus USB:llä (jumpperi irti):

```
pio run -e honkaranta-hp -t upload
```

### MQTT

`honkaranta/climate/heatpump/data` (muutoksista, enintään 10 s välein, ja vähintään kerran minuutissa):

```json
{"device_id":"heatpump","metrics":{"connected":1,"power":1,"mode":"HEAT","target_temp_c":21,
 "fan":"AUTO","vane":"AUTO","wide_vane":"|","room_temp_c":19.5,"operating":1,"compressor_hz":32}}
```

`honkaranta/climate/heatpump/control` — mikä tahansa osajoukko kentistä. **Ei retain-lippua**, muuten komento ajettaisiin uudelleen jokaisen uudelleenyhdistyksen jälkeen ja se kumoaisi kaukosäätimellä tehdyt muutokset.

```json
{"power":"ON","mode":"HEAT","temperature":21,"fan":"AUTO","vane":"AUTO","wide_vane":"|"}
```

- `temperature` 16–31 °C (CN105:n kautta ei saa asetettua matalampaa ylläpitolämpöä).
- Virheellinen kenttä hylkää koko komennon. Kirjasto itse vaihtaisi tuntemattoman arvon hiljaa oletukseen.
- Komento muuttaa vain annetut kentät; muut säilyvät sellaisina kuin lämpöpumppu ne ilmoittaa (myös kaukosäätimellä tehdyt muutokset).

`honkaranta/climate/heatpump/result` — vastaus jokaiseen komentoon: `{"ok":true}` tai `{"ok":false,"error":"…"}`.

Jos lämpöpumppu ei vastaa, yhteyttä yritetään uudelleen minuutin välein (kirjaston yhteydenmuodostus pysäyttää laitteen n. 6 s ajaksi).

## Asennus sisäyksikköön (MSZ-GE22VA–GE50VA huolto-ohje)

1. Virrat pois ILP:n sulakkeesta.
2. Etupaneeli: irrota vaakalamellit, ruuvien suojatulpat ja ruuvit, irrota paneelin alaosan koukut, vedä alakulmia itseesi päin ja nosta paneeli ylös irti. Työkalu PH2-ruuvimeisseli.
3. Irrota kulmakotelo (corner box) ja ohjainkortin kansi. Ohjainkortin pidike kääntyy auki oikealle.
4. CN105 on ohjainkortilla, joissain MSZ-GE-malleissa kaukosäädinvastaanottimen alapuolella (oikea reuna). Yleensä punainen 5-pinninen liitin.
5. Mitsubishi ei suosittele adapteria sisäyksikön kuoren sisään: kaapeli yksikön takaosaa pitkin muiden kaapelien rinnalla ja adapteri yksikön päälle. Sisäyksikön koko 798 × 295 × 232 mm.

## Avoimet asiat

- Varmista R-78K:n pinnijärjestys datalehdestä ja BSS138-levyn silkkipainatus.
- Jatka CN105-johdot (porrastetut liitokset, kutiste, merkitse 1–5) tai tarkista, mahtuuko elektroniikka turvallisesti sisäyksikköön.
- Mittaa sisäyksikön ja katon välinen tila rasiaa varten.
- Firmware testattava oikeaa lämpöpumppua vasten (pöytätestissä ilman ILP:tä laite raportoi `connected: 0`).
