# Platine ESP32 FAN CTRL v1.2

Steuerplatine für zwei reversierende 0–10-V-Lüfter (z. B. LUNOS ego) mit ESP32 DevKit V1 (30 Pin), 135 × 35 mm, zwei Lagen. Belegung der Anschlüsse und GPIOs: siehe [Firmware-Anleitung](../../firmware/FanCtrl_ESP32_v0.2.0_OTA/README.md#belegung-und-funktionen).

![Oberseite](Vorschau_Oberseite.png)

## Dateien

| Datei | Inhalt |
|---|---|
| [`Schaltplan.pdf`](Schaltplan.pdf) | Schaltplan |
| [`Netzliste.net`](Netzliste.net) | Netzliste aus KiCad |
| [`ESP32_Fan_Controller.step`](ESP32_Fan_Controller.step) | 3D-Modell der bestückten Platine |
| `Vorschau_Oberseite.png`, `Vorschau_Unterseite.png` | Ansichten |
| [`kicad/`](kicad/) | KiCad-Projekt: Schaltplan, Layout, Projektdatei, eigene Footprint-Bibliothek `FanCtrl.pretty` mit `fp-lib-table` |
| [`fertigung/Gerber_ESP32_Fan_Controller.zip`](fertigung/Gerber_ESP32_Fan_Controller.zip) | Gerber und Bohrdaten, so beim Platinenhersteller hochladen |
| [`fertigung/gerber/`](fertigung/gerber/) | dieselben Dateien einzeln |
| [`fertigung/Stueckliste_BOM.csv`](fertigung/Stueckliste_BOM.csv) | Stückliste mit LCSC-Nummern |
| [`fertigung/Bestueckung_CPL.csv`](fertigung/Bestueckung_CPL.csv) | Bestückungsdaten (Positionen) |
| [`fertigung/DRC_Bericht.rpt`](fertigung/DRC_Bericht.rpt) | Designregelprüfung: 0 Verstöße, 0 offene Pads |
| [`lagen-pdf/`](lagen-pdf/) | Kupfer-, Bestückungsdruck- und Umrisslagen als PDF |

Die Fertigungsdaten wurden am 02.12.2026 mit KiCad 10 exportiert.

## KiCad-Projekt öffnen

`kicad/ESP32_Fan_Controller.kicad_pro` öffnen. Die Footprints sind im Layout eingebettet; für Änderungen bindet `fp-lib-table` die Bibliothek `FanCtrl.pretty` aus demselben Ordner ein (`${KIPRJMOD}`). Die Schaltplansymbole stecken im Schaltplan selbst.
