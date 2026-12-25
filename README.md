# Waveshare ESP32-P4-WIFI6 – Demos (ESP-IDF 6.1)

Demos für das **Waveshare ESP32-P4-WIFI6** (Kit A, SKU 32021): ESP32-P4 (getestet: Rev. v3.2,
32 MB Flash) mit einem ESP32-C6 als WLAN-Chip über SDIO (ESP-Hosted).

Der C6 hängt an denselben Pins wie beim Guition JC8012P4A1C_I_W_Y (laut Schaltplan):

| Signal | P4 | C6 |
|---|---|---|
| SDIO CLK | GPIO18 | IO19 |
| SDIO CMD | GPIO19 | IO18 |
| SDIO D0–D3 | GPIO14–17 | IO20–23 |
| C6 Reset (CHIP_PU) | GPIO54 | – |

## Projekte

| Ordner | Inhalt |
|---|---|
| `wifi_hosted_c6/` | WLAN über den C6: Version des C6 auslesen, C6 per OTA vom P4 aus auf ESP-Hosted 2.11.7 bringen, WLAN-Scan |
| `wifi_camera_ov5647/` | Funkkamera: OV5647 (Kamera aus dem Kit) an MIPI-CSI → ISP → Hardware-JPEG-Encoder des P4 → MJPEG über HTTP |

Beide Projekte bringen die C6-Firmware (`c6_firmware/esp_hosted_c6_slave_2.11.7.bin`) mit.
`idf.py flash` schreibt sie in die Partition `slave_fw`. Beim Start vergleicht der P4 die
Version und aktualisiert den C6 bei Bedarf selbst. Ein Adapter am C6-UART ist nicht nötig.

## Bauen und flashen

```sh
. ~/.espressif/tools/activate_idf_v6.1.1.sh
cd wifi_camera_ov5647
idf.py menuconfig          # optional, Menü "Wi-Fi camera"
idf.py -p /dev/ttyACM0 flash monitor
```

Der USB-Anschluss des Boards ist ein CH343-UART (`1a86:55d3`).

## Funkkamera `wifi_camera_ov5647`

```
OV5647 (1280x960 RAW10, 2 CSI-Lanes)
  └─ CSI → ISP (Demosaic, AE/AWB) → RGB565
  └─ Hardware-JPEG-Encoder des P4 (Qualität 60)
  └─ HTTP:  /stream (MJPEG)   /jpg (Einzelbild)   / (Seite zum Anschauen)
        │  WLAN über den C6
        ▼
Empfänger, z. B. JC8012P4A1C_I_W_Y (Repo JC8012P4A1C_I_W_Y_WiFi_Camera, display_p4)
```

Gemessen auf dem Board: Der Encoder schafft **43 fps** bei 1280x960 und braucht rund 13 ms
pro Bild. Je nach Motiv sind es 25–140 KB pro Bild. Über WLAN gehen realistisch
25–30 Mbit/s. Bei großen Bildern begrenzt deshalb die Funkstrecke die Bildrate, nicht der
Encoder. Die JPEG-Qualität ist im menuconfig einstellbar.

### WLAN-Modus (menuconfig, Menü **Wi-Fi camera**)

- **Eigener Access Point** (Standard): WLAN `JC8012-CAM`, Passwort `jc8012cam`, Kanal 1.
  Der Stream liegt unter `http://192.168.4.1/stream`. Name, Passwort und Adresse sind
  dieselben wie bei der Freenove-Kamera. Der JC8012-Empfänger zeigt diese Kamera also ohne
  Änderung an. Beide Kameras dürfen nicht gleichzeitig laufen. Als Access Point kann der C6
  nur 802.11b/g/n, also Wi-Fi 4.
- **Client am Router**: Die Kamera verbindet sich mit einem vorhandenen WLAN. Nur so kann der
  C6 **802.11ax (Wi-Fi 6, 2,4 GHz)** nutzen. Router-Name und -Passwort nur in menuconfig
  eintragen, nie eine fertige `sdkconfig` committen. Im Log stehen danach der ausgehandelte
  Standard und die IP-Adresse:
  ```
  wifi_cam: Joined "…" (802.11ax (Wi-Fi 6), channel 6, RSSI -48 dBm), IP 192.168.8.123
  ```

In beiden Modi meldet die Kamera per mDNS ihren Namen `p4cam.local` (einstellbar). Der
JC8012-Empfänger findet sie damit im Router-Modus, ohne dass er ihre IP-Adresse kennt.

Ein Handy oder Laptop im selben WLAN zeigt das Bild unter `http://p4cam.local/` bzw.
`http://192.168.4.1/` an.

## Lizenz

Apache-2.0, siehe `LICENSE` in den Projektordnern. `ota_partition.c` und die C6-Firmware
stammen aus [ESP-Hosted](https://github.com/espressif/esp-hosted-mcu) (Apache-2.0).
