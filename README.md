# ESP32 Fan Controller (ESP32 FAN CTRL v1.2)

Platine und Firmware für dezentrale Lüfter mit reversierender 0–10-V-Ansteuerung, zum Beispiel den LUNOS ego. Das Gerät meldet sich per MQTT Discovery in Home Assistant. Auf Wunsch pendelt es synchron mit den Limodor AirOdor, sodass sich Zu- und Abluft im Geschoss ausgleichen (Pendelverbund).

| Ordner | Inhalt |
|---|---|
| [`firmware/FanCtrl_ESP32_v0.2.0_OTA`](firmware/FanCtrl_ESP32_v0.2.0_OTA/) | Arduino-Sketch für den ESP32, Anleitung, `secrets.example.h` |
| [`hardware/ESP32_FAN_CTRL_v1.2`](hardware/ESP32_FAN_CTRL_v1.2/) | Schaltplan, KiCad-Projekt, Gerber, Stückliste, Bestückungsdaten |

Die Regelung in Home Assistant (Paket `lueftungssteuerung.yaml` ab V3.16) und die AirOdor-Firmware ab v0.6.2 liegen im Repository [Limodor-Airodor-HomeAssistant-Integration](https://github.com/Husky449/Limodor-Airodor-HomeAssistant-Integration).

## Geräte im Haus

| Gerät | Etage | Rolle | Sync-Gruppe |
|---|---|---|---|
| LUNOS Küche | EG | Slave | wie die AirOdor (Pendelverbund mit Büro und Esszimmer) |
| LUNOS Kinderzimmer | OG | Master | `og` |
| LUNOS Bad | OG | Slave | `og` |

Jedes Gerät bekommt eine eigene `secrets.h` mit eigenem Gerätenamen und OTA-Hostnamen. Details in der [Firmware-Anleitung](firmware/FanCtrl_ESP32_v0.2.0_OTA/README.md#geräte-im-haus).

## Firmware v0.2.0

- WLAN, MQTT, Home Assistant MQTT Discovery, OTA-Updates
- Betriebsarten Pendel, Pendel_Single (beide Lüfter gegenläufig, Gerät für sich ausgeglichen), Abluft und Zuluft
- Pendelzeiten wie AirOdor: 70 / 60 / 50 s je Richtung bei Stufe 1 / 2 / 3, jeweils 2 s Neutralpause
- Master/Slave-Synchronisierung, kompatibel zum Sync-Protokoll der AirOdor-Firmware v0.6.x
- Pendelverbund mit Volumenausgleich: Der Slave meldet seine Teilnahme, die AirOdor stellen ihre Stufen dann so ein, dass die Summe der Volumenströme 0 bleibt
- Volumenstrom je Stufe in m³/h einstellbar, Rampe in V/s, Kalibrierung je Kanal
- 12-V-Versorgung der Lüfter und Klappe mit Vor- und Nachlauf, sichere Ein-/Ausschaltfolge (erst 5 V, dann 12 V)
- DS18B20 je Kanal, SGP40 (VOC-Index), optional SHT4x (Temperatur, Feuchte)
- Automatiken P1 Feuchte, P2 Temperatur, P3 VOC
- Messung der Wärmerückgewinnung, Filterüberwachung, Watchdog

## Schnellstart

1. Sketch-Ordner [`firmware/FanCtrl_ESP32_v0.2.0_OTA`](firmware/FanCtrl_ESP32_v0.2.0_OTA/) in der Arduino IDE öffnen.
2. `secrets.example.h` als `secrets.h` kopieren und WLAN, MQTT, Gerätename, Rolle, Sync-Gruppe und OTA eintragen.
3. Boardpaket „esp32“ von Espressif 3.x, Board „ESP32 Dev Module“. Bibliotheken: `PubSubClient`, `OneWire`, `DallasTemperature`, `Adafruit SGP40 Sensor`.
4. Einmal seriell hochladen, danach per OTA.
5. Vor dem Anschluss der Lüfter die Analogausgänge kalibrieren und die Richtung prüfen (siehe Anleitung, „Erste Inbetriebnahme“).

`secrets.h` wird absichtlich nicht versioniert (`.gitignore`). Die Datei enthält Zugangsdaten.

## Lizenz

Noch keine Lizenzdatei. Bis eine Lizenz ergänzt wird, gelten die üblichen urheberrechtlichen Beschränkungen.
