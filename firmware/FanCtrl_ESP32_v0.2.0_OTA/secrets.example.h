#pragma once

// Kopieren als secrets.h und anpassen. secrets.h nie ins Repository einchecken.

#define WIFI_SSID     "DEIN_WLAN"
#define WIFI_PASSWORD "DEIN_WLAN_PASSWORT"

#define MQTT_HOST     "192.168.1.10"
#define MQTT_PORT     1883
#define MQTT_USER     "mqtt_user"        // "" = ohne Anmeldung
#define MQTT_PASSWORD "mqtt_passwort"

// Gerätename in Home Assistant. Daraus bildet HA die Entity-IDs,
// z. B. "Lunos Küche" -> select.lunos_kuche_lufterstufe
#define DEVICE_NAME   "Lunos Küche"

// "MASTER" oder "SLAVE". Nur der Pendelbetrieb wird synchronisiert (Slave invers).
// Protokoll wie in der Airodor-Firmware v0.6.x: Topic airodor/sync/<SYNC_GROUP>.
// Küche: SLAVE in der Gruppe der beiden AirOdor (deren SYNC_GROUP übernehmen).
// OG: Kinderzimmer MASTER, Bad SLAVE, Gruppe "og".
// Zwei Master in derselben Gruppe stören sich gegenseitig.
#define DEVICE_ROLE   "SLAVE"
#define SYNC_GROUP    "Airodor-Pair"

// Netzwerkname für WLAN/DHCP und OTA: nur Buchstaben, Ziffern und '-'.
#define OTA_HOSTNAME  "lunos-kueche"
#define OTA_PASSWORD  ""                 // leer = ohne Passwort (besser eins setzen)

// 1 = Zuluft und Abluft vertauscht (wie "Richtung invertieren" im HA-Paket).
// Standard: Zuluft unter 5 V, Abluft über 5 V.
#define DIRECTION_INVERT 0
