# mLRS on LR2021: ns-3 sweep

ns-3: ipmgroup/ns-3-dev-git @ ba4469f4fcf5. Antenna gain 2 dB per side, vehicle 100 m, ground 2 m, speed 20 m/s, Rician K 6 dB, 30 s per point x 3 seeds (fading cases). Range = last distance where the receiver never goes to failsafe, is connected for >= 90 % of the run and has mean LQ >= 80 % up and down; nearer distances that fail are listed as gaps. fspl and tworay-rician assume a flat earth and are capped at the radio horizon 47.0 km; smoothearth and smoothearth-rician use a spherical earth (k = 4/3, two-ray + ITU-R P.526 diffraction), no cap.


## 868, fspl, no interference: range in km

| Mode | Radio | frame ms | ToA us | sens dBm | down B/s | 14 dBm | 22 dBm |
|---|---|---|---|---|---|---|---|
| 31 Hz | LoRa SF5 BW500 CR 4/5 | 32 | 13198 | -116.00 | 2562 | 47 | 47 |
| 19 Hz | LoRa SF6 BW500 CR 4/5 | 53 | 22558 | -119.00 | 1547 | 47 | 47 |
| 19 Hz 7x | LoRa SF6 BW500 CR 4/5 | 53 | 22558 | -119.00 | 1547 | 47 | 47 |
| FSK 50 Hz | FSK 100 kbit/s | 20 | 7600 | -110.50 | 4100 | 47 | 47 |

## 868, tworay-rician, no interference: range in km

| Mode | Radio | frame ms | ToA us | sens dBm | down B/s | 14 dBm | 22 dBm |
|---|---|---|---|---|---|---|---|
| 31 Hz | LoRa SF5 BW500 CR 4/5 | 32 | 13198 | -116.00 | 2562 | 22.5 | 35 |
| 19 Hz | LoRa SF6 BW500 CR 4/5 | 53 | 22558 | -119.00 | 1547 | 25 | 37.5 |
| 19 Hz 7x | LoRa SF6 BW500 CR 4/5 | 53 | 22558 | -119.00 | 1547 | 25 | 37.5 |
| FSK 50 Hz | FSK 100 kbit/s | 20 | 7600 | -110.50 | 4097 | 15 | 25 |

## 868, smoothearth, no interference: range in km

| Mode | Radio | frame ms | ToA us | sens dBm | down B/s | 14 dBm | 22 dBm |
|---|---|---|---|---|---|---|---|
| 31 Hz | LoRa SF5 BW500 CR 4/5 | 32 | 13198 | -116.00 | 2562 | 25 | 35 |
| 19 Hz | LoRa SF6 BW500 CR 4/5 | 53 | 22558 | -119.00 | 1547 | 30 | 40 |
| 19 Hz 7x | LoRa SF6 BW500 CR 4/5 | 53 | 22558 | -119.00 | 1547 | 30 | 40 |
| FSK 50 Hz | FSK 100 kbit/s | 20 | 7600 | -110.50 | 4100 | 17.5 | 25 |

## 868, smoothearth-rician, no interference: range in km

| Mode | Radio | frame ms | ToA us | sens dBm | down B/s | 14 dBm | 22 dBm |
|---|---|---|---|---|---|---|---|
| 31 Hz | LoRa SF5 BW500 CR 4/5 | 32 | 13198 | -116.00 | 2562 | 17.5 | 27.5 |
| 19 Hz | LoRa SF6 BW500 CR 4/5 | 53 | 22558 | -119.00 | 1547 | 20 | 27.5 |
| 19 Hz 7x | LoRa SF6 BW500 CR 4/5 | 53 | 22558 | -119.00 | 1547 | 20 | 27.5 |
| FSK 50 Hz | FSK 100 kbit/s | 20 | 7600 | -110.50 | 4097 | 15 | 20 |

## 915, fspl, no interference: range in km

| Mode | Radio | frame ms | ToA us | sens dBm | down B/s | 22 dBm | 30 dBm |
|---|---|---|---|---|---|---|---|
| 31 Hz | LoRa SF5 BW500 CR 4/5 | 32 | 13198 | -116.00 | 2562 | 47 | 47 |
| 19 Hz | LoRa SF6 BW500 CR 4/5 | 53 | 22558 | -119.00 | 1547 | 47 | 47 |
| 19 Hz 7x | LoRa SF6 BW500 CR 4/5 | 53 | 22558 | -119.00 | 1547 | 47 | 47 |
| FSK 50 Hz | FSK 100 kbit/s | 20 | 7600 | -110.50 | 4100 | 47 | 47 |

## 915, tworay-rician, no interference: range in km

| Mode | Radio | frame ms | ToA us | sens dBm | down B/s | 22 dBm | 30 dBm |
|---|---|---|---|---|---|---|---|
| 31 Hz | LoRa SF5 BW500 CR 4/5 | 32 | 13198 | -116.00 | 2562 | 35 | 47 |
| 19 Hz | LoRa SF6 BW500 CR 4/5 | 53 | 22558 | -119.00 | 1547 | 37.5 | 47 |
| 19 Hz 7x | LoRa SF6 BW500 CR 4/5 | 53 | 22558 | -119.00 | 1547 | 37.5 | 47 |
| FSK 50 Hz | FSK 100 kbit/s | 20 | 7600 | -110.50 | 4100 | 25 | 40 |

## 915, smoothearth, no interference: range in km

| Mode | Radio | frame ms | ToA us | sens dBm | down B/s | 22 dBm | 30 dBm |
|---|---|---|---|---|---|---|---|
| 31 Hz | LoRa SF5 BW500 CR 4/5 | 32 | 13198 | -116.00 | 2562 | 35 | 45 |
| 19 Hz | LoRa SF6 BW500 CR 4/5 | 53 | 22558 | -119.00 | 1547 | 40 | 47.5 |
| 19 Hz 7x | LoRa SF6 BW500 CR 4/5 | 53 | 22558 | -119.00 | 1547 | 40 | 47.5 |
| FSK 50 Hz | FSK 100 kbit/s | 20 | 7600 | -110.50 | 4100 | 25 | 37.5 |

## 915, smoothearth-rician, no interference: range in km

| Mode | Radio | frame ms | ToA us | sens dBm | down B/s | 22 dBm | 30 dBm |
|---|---|---|---|---|---|---|---|
| 31 Hz | LoRa SF5 BW500 CR 4/5 | 32 | 13198 | -116.00 | 2562 | 27.5 | 37.5 |
| 19 Hz | LoRa SF6 BW500 CR 4/5 | 53 | 22558 | -119.00 | 1547 | 27.5 | 40 |
| 19 Hz 7x | LoRa SF6 BW500 CR 4/5 | 53 | 22558 | -119.00 | 1547 | 27.5 | 40 |
| FSK 50 Hz | FSK 100 kbit/s | 20 | 7600 | -110.50 | 4100 | 20 | 30 |

## 2g4, fspl, no interference: range in km

| Mode | Radio | frame ms | ToA us | sens dBm | down B/s | 12 dBm | 20 dBm |
|---|---|---|---|---|---|---|---|
| 50 Hz | LoRa SF5 BW812 CR 4/5 LI | 20 | 7890 | -111.00 | 4100 | 22.5 | 47 |
| 31 Hz | LoRa SF6 BW812 CR 4/5 LI | 32 | 13417 | -114.00 | 2562 | 35 | 47 |
| 19 Hz | LoRa SF7 BW812 CR 4/5 LI | 53 | 23525 | -116.50 | 1547 | 45 | 47 |
| FLRC 111 Hz | FLRC 650 CR 6/12 | 9 | 2390 | -104.00 | 9111 | 10 | 30 |

## 2g4, tworay-rician, no interference: range in km

| Mode | Radio | frame ms | ToA us | sens dBm | down B/s | 12 dBm | 20 dBm |
|---|---|---|---|---|---|---|---|
| 50 Hz | LoRa SF5 BW812 CR 4/5 LI | 20 | 7890 | -111.00 | 4087 | 10 | 22.5 |
| 31 Hz | LoRa SF6 BW812 CR 4/5 LI | 32 | 13417 | -114.00 | 2562 | 10 | 22.5 |
| 19 Hz | LoRa SF7 BW812 CR 4/5 LI | 53 | 23525 | -116.50 | 1545 | 12.5 | 25 |
| FLRC 111 Hz | FLRC 650 CR 6/12 | 9 | 2390 | -104.00 | 9088 | 7 | 17.5 |

## 2g4, smoothearth, no interference: range in km

| Mode | Radio | frame ms | ToA us | sens dBm | down B/s | 12 dBm | 20 dBm |
|---|---|---|---|---|---|---|---|
| 50 Hz | LoRa SF5 BW812 CR 4/5 LI | 20 | 7890 | -111.00 | 4100 | 17.5 | 25 |
| 31 Hz | LoRa SF6 BW812 CR 4/5 LI | 32 | 13417 | -114.00 | 2562 | 20 | 27.5 |
| 19 Hz | LoRa SF7 BW812 CR 4/5 LI | 53 | 23525 | -116.50 | 1547 | 22.5 | 30 |
| FLRC 111 Hz | FLRC 650 CR 6/12 | 9 | 2390 | -104.00 | 9111 | 12.5 | 20 |

## 2g4, smoothearth-rician, no interference: range in km

| Mode | Radio | frame ms | ToA us | sens dBm | down B/s | 12 dBm | 20 dBm |
|---|---|---|---|---|---|---|---|
| 50 Hz | LoRa SF5 BW812 CR 4/5 LI | 20 | 7890 | -111.00 | 4080 | 12.5 | 17.5 |
| 31 Hz | LoRa SF6 BW812 CR 4/5 LI | 32 | 13417 | -114.00 | 2556 | 12.5 | 20 |
| 19 Hz | LoRa SF7 BW812 CR 4/5 LI | 53 | 23525 | -116.50 | 1545 | 15 | 22.5 |
| FLRC 111 Hz | FLRC 650 CR 6/12 | 9 | 2390 | -104.00 | 9066 | 10 | 15 |

## Interference, smoothearth-rician: range in km

| Band | Case | Mode | power 1 | power 2 |
|---|---|---|---|---|
| 868 | none | 31 Hz | 14 dBm: 17.5 | 22 dBm: 27.5 |
| 868 | none | 19 Hz | 14 dBm: 20 | 22 dBm: 27.5 |
| 868 | none | 19 Hz 7x | 14 dBm: 20 | 22 dBm: 27.5 |
| 868 | none | FSK 50 Hz | 14 dBm: 15 | 22 dBm: 20 |
| 868 | lorawan_14dBm_300m_1pct | 31 Hz | 14 dBm: 20 | 22 dBm: 27.5 |
| 868 | lorawan_14dBm_300m_1pct | 19 Hz | 14 dBm: 20 | 22 dBm: 30 |
| 868 | lorawan_14dBm_300m_1pct | 19 Hz 7x | 14 dBm: 20 | 22 dBm: 30 |
| 868 | lorawan_14dBm_300m_1pct | FSK 50 Hz | 14 dBm: 15 | 22 dBm: 20 |
| 868 | ism_14dBm_1km_100pct | 31 Hz | 14 dBm: 12.5 | 22 dBm: 20 |
| 868 | ism_14dBm_1km_100pct | 19 Hz | 14 dBm: 15 | 22 dBm: 22.5 |
| 868 | ism_14dBm_1km_100pct | 19 Hz 7x | 14 dBm: 15 | 22 dBm: 22.5 |
| 868 | ism_14dBm_1km_100pct | FSK 50 Hz | 14 dBm: 10 | 22 dBm: 15 |
| 868 | mlrs_22dBm_500m | 31 Hz | 14 dBm: 17.5 | 22 dBm: 25 |
| 868 | mlrs_22dBm_500m | 19 Hz | 14 dBm: 20 | 22 dBm: 27.5 |
| 868 | mlrs_22dBm_500m | 19 Hz 7x | 14 dBm: 20 | 22 dBm: 27.5 |
| 868 | mlrs_22dBm_500m | FSK 50 Hz | 14 dBm: 12.5 | 22 dBm: 20 |
| 915 | none | 31 Hz | 22 dBm: 27.5 | 30 dBm: 37.5 |
| 915 | none | 19 Hz | 22 dBm: 27.5 | 30 dBm: 40 |
| 915 | none | 19 Hz 7x | 22 dBm: 27.5 | 30 dBm: 40 |
| 915 | none | FSK 50 Hz | 22 dBm: 20 | 30 dBm: 30 |
| 2g4 | none | 50 Hz | 12 dBm: 12.5 | 20 dBm: 17.5 |
| 2g4 | none | 31 Hz | 12 dBm: 12.5 | 20 dBm: 20 |
| 2g4 | none | 19 Hz | 12 dBm: 15 | 20 dBm: 22.5 |
| 2g4 | none | FLRC 111 Hz | 12 dBm: 10 | 20 dBm: 15 |
| 2g4 | wifi_20dBm_100m_30pct | 50 Hz | 12 dBm: 0 | 20 dBm: 0 |
| 2g4 | wifi_20dBm_100m_30pct | 31 Hz | 12 dBm: 0 | 20 dBm: 0.5 |
| 2g4 | wifi_20dBm_100m_30pct | 19 Hz | 12 dBm: 0 | 20 dBm: 0.5 |
| 2g4 | wifi_20dBm_100m_30pct | FLRC 111 Hz | 12 dBm: 0 | 20 dBm: 0 |
| 2g4 | wifi_20dBm_20m_30pct | 50 Hz | 12 dBm: 0 | 20 dBm: 0 |
| 2g4 | wifi_20dBm_20m_30pct | 31 Hz | 12 dBm: 0 | 20 dBm: 0 |
| 2g4 | wifi_20dBm_20m_30pct | 19 Hz | 12 dBm: 0 | 20 dBm: 0 |
| 2g4 | wifi_20dBm_20m_30pct | FLRC 111 Hz | 12 dBm: 0 | 20 dBm: 0 |
| 2g4 | mlrs_12dBm_500m | 50 Hz | 12 dBm: 12.5 | 20 dBm: 17.5 |
| 2g4 | mlrs_12dBm_500m | 31 Hz | 12 dBm: 12.5 | 20 dBm: 20 |
| 2g4 | mlrs_12dBm_500m | 19 Hz | 12 dBm: 15 | 20 dBm: 22.5 |
| 2g4 | mlrs_12dBm_500m | FLRC 111 Hz | 12 dBm: 10 | 20 dBm: 15 |
