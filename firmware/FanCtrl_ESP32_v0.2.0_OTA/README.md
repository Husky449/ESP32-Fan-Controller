# Firmware v0.2.0 OTA

Arduino-Firmware für die Platine **ESP32 FAN CTRL v1.2** (ESP32 DevKit V1, 30 Pin) mit reversierenden 0–10-V-Lüftern wie dem LUNOS ego. Aufbau, MQTT-Topics und Pendel-Zeitschema folgen der Airodor-Firmware v0.6.x. Diese Fassung enthält MQTT/Home Assistant Discovery, OTA, die Betriebsarten Pendel, Pendel_Single, Abluft und Zuluft, Master/Slave-Synchronisierung (kompatibel zur AirOdor), den Pendelverbund mit Volumenausgleich, 12-V-Versorgung und Klappe mit Vor- und Nachlauf, DS18B20 je Kanal, SGP40 (VOC), optional SHT4x, Filterüberwachung und die Messung der Wärmerückgewinnung.

## Geräte im Haus

| Gerät | Etage | `DEVICE_ROLE` | `SYNC_GROUP` | Pendelverbund |
|---|---|---|---|---|
| AirOdor Büro | EG | MASTER | wie bisher (z. B. `Airodor-Pair`) | Stufe im Pendelverbund = 2 |
| AirOdor Esszimmer | EG | SLAVE | wie Büro | Stufe im Pendelverbund = 1 |
| LUNOS Küche | EG | SLAVE | wie Büro | Schalter in HA, Volumenstrom im Pendelverbund = 10 m³/h |
| LUNOS Kinderzimmer | OG | MASTER | `og` | – |
| LUNOS Bad | OG | SLAVE | `og` | Volumenstrom im Pendelverbund = 0 (wie Master) |

Jedes Gerät bekommt eine eigene `secrets.h` mit eigenem `DEVICE_NAME` und `OTA_HOSTNAME` (z. B. `lunos-kueche`, `lunos-kinderzimmer`, `lunos-bad`).

## Einrichtung

1. Öffne diesen Ordner in der Arduino IDE.
2. Erstelle aus `secrets.example.h` eine lokale Datei namens `secrets.h`.
3. Trage WLAN, MQTT-Broker und -Zugangsdaten, Gerätename, Rolle, Sync-Gruppe und OTA-Zugang ein (Tabelle oben). `OTA_HOSTNAME` ist auch der WLAN-Name des Geräts und darf nur Buchstaben, Ziffern und `-` enthalten. **Die Küche braucht genau die `SYNC_GROUP` der beiden AirOdor** (steht in deren `secrets.h`).
4. Boardpaket „esp32“ von Espressif 3.x (getestet mit 3.3.12), Board „ESP32 Dev Module“.
5. Bibliotheken über den Bibliotheksverwalter: `PubSubClient`, `OneWire`, `DallasTemperature`, `Adafruit SGP40 Sensor` (liefert den Sensirion-VOC-Algorithmus, zieht `Adafruit BusIO` mit). `WiFi`, `ArduinoOTA`, `Wire` und `Preferences` gehören zum ESP32 Core.
6. Erst seriell hochladen. Spätere Updates gehen per OTA (*Werkzeuge → Port → lunos-kueche*).

`secrets.h` ist durch `.gitignore` ausgeschlossen und darf nicht committet werden.

### Erste Inbetriebnahme

Nach dem ersten Flashen steht die Lüfterstufe auf **0**. Die Lüfter laufen erst, wenn du in HA eine Stufe wählst. Am Slave „Pendelverbund“ erst nach der Kalibrierung einschalten, sonst läuft er mit, sobald der Master pendelt.

1. **Noch ohne Lüfter an J3/J5:** Betriebsart „Abluft“, „Volumenstrom Stufe 3“ = 40 m³/h, Stufe 3 wählen. Nach der Klappen-Vorlaufzeit liegen an J3 und J5 rechnerisch 10,0 V.
2. **Kalibrieren:** „Kalibrierung Kanal 1“ = gemessene Spannung / 10,0, bei 10,25 V also 1,025. Ebenso Kanal 2. Danach nachmessen: Abluft 10,0 V, Zuluft 0 V, in der Pendelpause 5,0 V. „Volumenstrom Stufe 3“ wieder zurückstellen.
3. **Klappe Vorlaufzeit** auf die Laufzeit des Klappenantriebs setzen, ohne Klappe auf 0.
4. Stufe 0 wählen, Lüfter anschließen und die Richtung prüfen: Bei „Zuluft“ muss Luft hereinkommen. Sonst in `secrets.h` `DIRECTION_INVERT 1` setzen.

Achtung: Die Platine hat keinen Unterschied zwischen „0 V“ und „aus“. Ein reversierender Lüfter läuft bei 0 V mit voller Drehzahl. Deshalb schaltet die Firmware die 12 V der Lüfter nur ein, wenn vorher 5 V anliegen, und schaltet sie ab, bevor sie die Steuerspannung wegnimmt.

## Belegung und Funktionen

| Funktion | GPIO | Platine |
|---|---|---|
| 12 V für beide Lüfter (High-Side Q1/Q2, Pull-down R24) | 23 | J2, J4 |
| Klappe 12 V (Low-Side Q3, Freilaufdiode D6, Pull-down R26) | 4 | J13 |
| Kanal 1, 0–10 V (DAC1) | 25 | J3 |
| Kanal 2, 0–10 V (DAC2) | 26 | J5 |
| DS18B20 Kanal 1 / Kanal 2 (je ein eigener Bus) | 32 / 33 | J6 / J7 |
| I²C SDA / SCL (SGP40 0x59, SHT4x 0x44) | 21 / 22 | J8, J9 |

- Analogkette: DAC → 2 × 10 kΩ / 1 µF → OPV mit Verstärkung 3,2, rechnerisch 10,35 V Vollausschlag. Bei 0 V wird der DAC abgeschaltet und R19 zieht den Eingang auf 0 V.
- Einschalten: Klappe auf → Vorlaufzeit → 5 V anlegen → 12 V ein → nach 1 s folgen die Lüfter der Steuerung. Ausschalten (Stufe 0 oder „Lüftung“ aus): Rampe auf 5 V → 2 s → 12 V aus → 5 s → Klappe zu.
- Filteralarm nach mehr als 90 Tagen (129.600 min) Lüfterlaufzeit. Gezählt wird, solange die 12 V eingeschaltet sind.
- Watchdog: Hängt `loop()` länger als 30 s, startet der ESP32 neu. Die Pull-downs halten Lüfter und Klappe bis zum Start aus.

### Volumenstrom und Kennlinie

- Kennlinie wie im HA-Paket (angenommen), je Lüfter: **5 V = Stillstand**, 0 V bzw. 10 V = 20 m³/h, dazwischen linear. Zuluft unter 5 V, Abluft darüber (`DIRECTION_INVERT` tauscht das).
- Alle Volumenströme in HA gelten für das **Gerät**, also die Summe beider Lüfter (höchstens 40 m³/h). Jeder Lüfter bekommt die Hälfte. Beispiel 10 m³/h: je Lüfter 5 m³/h, 1,25 V Abstand zu 5 V.
- „Volumenstrom Stufe 1/2/3“: Standard 10 / 20 / 30 m³/h, gilt in allen Betriebsarten.
- Der Sensor „Volumenstrom“ zeigt den Nettowert aus den ausgegebenen Spannungen: Zuluft positiv, Abluft negativ, Pendel_Single 0.
- Die Spannung ändert sich höchstens mit der „Rampe“ (Standard 2,5 V/s: 5 V in 2 s, so lang wie die Pendelpause). Würde ein Kanal direkt die Drehrichtung wechseln, fährt er zuerst auf 5 V und bleibt dort 1 s.

### Betriebsarten

| Betriebsart | Kanal 1 | Kanal 2 | Gerät allein |
|---|---|---|---|
| Pendel | Phase A Abluft, Phase B Zuluft | wie Kanal 1 | nicht ausgeglichen, braucht einen Partner |
| Pendel_Single | Phase A Abluft, Phase B Zuluft | gegenläufig zu Kanal 1 | ausgeglichen |
| Abluft | Abluft | Abluft | – |
| Zuluft | Zuluft | Zuluft | – |

Zeitschema in Pendel und Pendel_Single wie bei der AirOdor: Laufzeit je Richtung **Stufe 1 = 70 s, Stufe 2 = 60 s, Stufe 3 = 50 s**, jeweils mit 2 s Neutralpause.

### Master/Slave und Pendelverbund

- Nur „Pendel“ wird synchronisiert. Der Master sendet jede Sekunde `seq,Pendel,stufe,phase,zyklusMs` an `airodor/sync/<SYNC_GROUP>`, nicht retained. In Pendel_Single, Abluft, Zuluft und Stufe 0 sendet er `seq,FREE,0,Neutral`.
- Protokoll und Zeitschema sind dieselben wie bei der AirOdor. Ein LUNOS kann also einer AirOdor folgen und umgekehrt.
- Am Slave gibt es den Schalter **„Pendelverbund“**. Nur wenn er an ist, folgt der Slave dem pendelnden Master: Zeitschema nach der Stufe des Masters, Phase invers, beide Lüfter gleichläufig, Volumenstrom nach **„Volumenstrom im Pendelverbund“** (0 = „Volumenstrom Stufe n“ zur Stufe des Masters). Ist der Schalter aus, gelten die eigenen Einstellungen, etwa Pendel_Single.
- Läuft der Slave tatsächlich mit (Versorgung an, Sync da), meldet er jede Sekunde `ON` an `airodor/sync/<SYNC_GROUP>/verbund`, beim Ende einmal `OFF`. Die AirOdor ab v0.6.2 schalten daraufhin auf ihre „Stufe im Pendelverbund“.
- Fällt der Sync aus, pendelt der Slave mit seiner eigenen Uhr weiter. „Pendel Synchronisation“ geht nach 5 s auf aus, nach 5 min gelten wieder die eigenen Einstellungen.
- Ohne WLAN oder MQTT läuft alles mit den gespeicherten Einstellungen weiter.

**EG mit Küche im Verbund** (Schalter „Pendelverbund“ der Küche an, Büro im Pendel):

| | Phase A des Büros | Phase B des Büros |
|---|---|---|
| Büro, Stufe 2 | −20 m³/h (Abluft) | +20 m³/h (Zuluft) |
| Esszimmer, Stufe 1 | +10 m³/h | −10 m³/h |
| Küche, 10 m³/h | +10 m³/h | −10 m³/h |
| **Summe** | **0** | **0** |

Alle drei laufen mit dem Zeitschema der Stufe 2 (60 s je Richtung). Die Stufe des Büros aus HA gilt dann nicht; die Anzeige „Aktive Regelung“ zeigt „Pendelverbund“. Ist der Schalter aus, laufen Büro und Esszimmer wie bisher gegeneinander mit derselben Stufe, und die Küche nach ihren eigenen Einstellungen.

Der Ausgleich stimmt nur, wenn die AirOdor in Stufe 1/2 wirklich 10/20 m³/h fördern. Bei anderen Werten „Volumenstrom im Pendelverbund“ der Küche anpassen: Büro − Esszimmer.

**OG:** Kinderzimmer (Master) und Bad (Slave) in der Gruppe `og` pendeln im Betrieb „Pendel“ gegeneinander mit gleicher Stufe und gleichem Volumenstrom. Allein läuft jedes Gerät in Pendel_Single.

### Automatik P1/P2/P3

Wie bei der AirOdor, ergänzt um VOC. Ist eine Schwelle überschritten, gelten deren Stufe und Betriebsart.

| | Messwert | Sensor | Hysterese |
|---|---|---|---|
| P1 | Feuchte | SHT4x | 2 %rF |
| P2 | Temperatur | SHT4x | 1 °C |
| P3 | VOC-Index | SGP40 | 30 Punkte |

Priorität P1 > P2 > P3 > Normalbetrieb. Schwelle 0 schaltet die Automatik aus (Standard). Regelt HA selbst, alle Schwellen auf 0 lassen. Im Pendelverbund hat das Master-Pendel Vorrang.

### Messwerte

- DS18B20 je Kanal alle 5 s. Ein später angesteckter Fühler wird automatisch erkannt.
- SGP40 und SHT4x jede Sekunde (der VOC-Algorithmus braucht diesen Takt). Der SGP40 wird mit Temperatur und Feuchte des SHT4x kompensiert, ohne ihn mit 25 °C / 50 %. Die ersten 45 s gibt es keinen VOC-Wert, eingelernt ist der Algorithmus nach etwa 12 h. Fehlende Sensoren sucht die Firmware alle 30 s.
- Entitäten für SGP40 und SHT4x (samt P1/P2/P3) legt die Firmware erst an, wenn der Sensor einmal gefunden wurde.
- Home Assistant erhält die Messwerte alle 90 s. Nach 10 min ohne neuen Wert sind sie „nicht verfügbar“ (`expire_after`).

### Wärmerückgewinnung (WRG)

In Pendel und Pendel_Single misst die Firmware je Kanal mit dessen DS18B20:

**WRG = (T<sub>Zuluft</sub> − T<sub>außen</sub>) / (T<sub>Abluft</sub> − T<sub>außen</sub>)**

- Pendel: Beide Kanäle blasen in Phase A Raumluft hinaus (Ablufttemperatur) und holen in Phase B Außenluft durch den Wärmespeicher (Zulufttemperatur). Pendel_Single: Kanal 2 umgekehrt.
- Die ersten 10 s jeder Phase werden verworfen. Es zählen nur vollständige Phasen ohne Stufen- oder Betriebsartwechsel und nur, wenn innen und außen mindestens 8 K auseinanderliegen. Der Wert wird über mehrere Zyklen geglättet, HA zeigt das Mittel beider Kanäle.
- Die Außentemperatur kommt aus HA über `airodor/outdoor_temperature` (sendet das HA-Paket bereits für die AirOdor) oder je Gerät über `lueftung/<geraet>/set/outdoor_temperature`. Sie darf höchstens 30 min alt sein.

Der Wert ist ein Richtwert. Steht im seriellen Log „WRG Kanal x: unplausibel“, sitzt der Fühler an der falschen Stelle oder die Richtung ist vertauscht.

### Speichern

- Einstellungen werden 10 s nach der letzten Änderung in den Flash (NVS) geschrieben, und nur wenn sich etwas geändert hat. Ein wiederholter gleicher Befehl schreibt nicht.
- Die Filterlaufzeit wird alle 6 h, bei jeder anderen Speicherung und vor einem OTA-Update gesichert.
- Der Ein/Aus-Zustand („Lüftung“) wird bewusst nicht gespeichert. Nach einem Neustart läuft die Lüftung wieder. Der Schalter „Pendelverbund“ wird gespeichert.

## Home Assistant

Gerät aus `DEVICE_NAME` (z. B. „Lunos Küche“), Hersteller „Eigenbau“, Modell „ESP32 Fan Controller v1.2“.

- **Bedienung:** Lüftung (Ein/Aus), Lüfterstufe (0–3), Betriebsart, Pendelverbund (nur Slave)
- **Messwerte:** Temperatur Kanal 1/2, Temperatur, Luftfeuchtigkeit, VOC-Index, Volumenstrom, Wärmerückgewinnung, Zuluft-/Ablufttemperatur
- **Zustand:** Aktive Regelung, Wirksame Lüfterstufe, Wirksame Betriebsart, Rolle, Pendelphase, Pendel Synchronisation, Klappe, Filter wechseln, Filter Laufzeit
- **Einstellungen:** P1/P2/P3 (Schwelle, Stufe, Betriebsart), Filter zurücksetzen; Konfiguration: Volumenstrom Stufe 1/2/3, Volumenstrom im Pendelverbund (nur Slave), Rampe, Klappe Vorlaufzeit, Kalibrierung Kanal 1/2
- **Diagnose:** Steuerspannung Kanal 1/2, Lüfterversorgung, WLAN Signal

### MQTT-Topics

Basis `lueftung/lueftung_xxxxxx` (die letzten 6 Stellen der MAC, steht beim Start im seriellen Monitor).

| Topic | Inhalt |
|---|---|
| `…/status/availability` | `online` / `offline` (Last Will) |
| `…/status/<wert>` | ein Wert je Topic, retained, nur bei Änderung (vollständig alle 5 min) |
| `…/set/power`, `…/set/verbund` | `ON` / `OFF` |
| `…/set/fan_level` | `0` … `3` |
| `…/set/mode` | `Pendel` / `Pendel_Single` / `Abluft` / `Zuluft` |
| `…/set/flow_1` … `flow_3`, `verbund_flow` | m³/h (Gerät) |
| `…/set/p1_threshold` usw. | P1/P2/P3, `ramp`, `damper_lead`, `cal_1`, `cal_2`, `filter_reset` |
| `airodor/sync/<SYNC_GROUP>` | Pendel-Sync (Master sendet, Slave liest) |
| `airodor/sync/<SYNC_GROUP>/verbund` | `ON` / `OFF` vom Slave im Pendelverbund |
| `airodor/outdoor_temperature` | Außentemperatur aus HA |

## Versionshistorie

- **0.1.0:** Erste Fassung im Aufbau der Airodor-Firmware v0.6.1 (nicht in Betrieb genommen).
- **0.2.0:**
  - Neue Betriebsarten: „Pendel“ mit beiden Lüftern gleichläufig (wie eine AirOdor, wird synchronisiert) und „Pendel_Single“ mit gegenläufigen Lüftern (das bisherige Pendel). „Querlüftung“ entfällt.
  - Volumenstrom je Stufe in m³/h statt fester Spannungen, Sensor „Volumenstrom“.
  - Pendelverbund: Schalter am Slave, eigener Volumenstrom im Verbund, Meldung an die AirOdor (v0.6.2) für den Volumenausgleich.
  - Rampe in HA einstellbar (Standard 2,5 V/s statt 2 V/s).
  - Neues Speicherformat: Einstellungen aus 0.1.0 werden nicht übernommen.

Die enthaltene Sketchdatei ist der maßgebliche Stand v0.2.0. Bei einer späteren Bearbeitung sollte diese Historie mit dem Code abgeglichen werden.
