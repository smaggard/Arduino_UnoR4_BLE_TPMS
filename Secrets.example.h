#pragma once
#define WIFI_NAME "your-ssid"
#define WIFI_PASSWORD "your-passphrase"
#define UPDATE_URL "https://example.invalid/tpms.ota"
static const char UPDATE_CA[] = R"PEM(-----BEGIN CERTIFICATE-----
REPLACE WITH THE HTTPS SERVER ROOT CA IN PEM FORMAT
-----END CERTIFICATE-----
)PEM";
#define EDIT_PASSWORD "" // Set a unique 8-64 character password to enable address changes.