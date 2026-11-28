// Copy this file to secrets.h (which git ignores) and fill it in.

#define WIFI_SSID  "your-network"
#define WIFI_PASS  "your-password"

// Your MQTT broker. Port 1883 = plain, 8883 = TLS (then MQTT_CA must be the broker's CA).
#define MQTT_HOST  "192.168.1.10"
#define MQTT_PORT  1883
#define MQTT_USER  "layout-node"
#define MQTT_PASS  "change-me"

// The broker's CA certificate (PEM), only used with port 8883.
static const char MQTT_CA[] = R"PEM(
-----BEGIN CERTIFICATE-----
paste your CA certificate here
-----END CERTIFICATE-----
)PEM";
