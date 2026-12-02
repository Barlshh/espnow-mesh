// Copy to secrets.h (git-ignored) to let the hub join your Wi-Fi.
//
// With secrets.h:    the hub connects to your router, the mesh runs on the
//                    router's channel, and the web UI is served on port 80.
// Without secrets.h: the hub stays offline on MESH_CHANNEL and you use the
//                    serial console instead.
#pragma once

#define WIFI_SSID "your-network"
#define WIFI_PASSWORD "your-password"

// Login for the dashboard and /api/* (HTTP digest auth). The web UI stays
// off until you replace "change-me".
#define HUB_WEB_USER "admin"
#define HUB_WEB_PASS "change-me"
