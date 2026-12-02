#ifdef RAVLIGHT_MODULE_ETHERNET
  #ifndef RAVLIGHT_HAS_ETHERNET
    #error "RAVLIGHT_MODULE_ETHERNET requires a board with RAVLIGHT_HAS_ETHERNET (define it in the board file)"
  #endif
#include <ETH.h>
#endif

#include <WiFi.h>
#include <esp_arduino_version.h>
#if ESP_ARDUINO_VERSION_MAJOR >= 3
#include <Network.h>
#endif
#include "webserver_manager.h"
#include "network_manager.h"
#include "core/ethernet_boot_trace.h"
#include <config.h>
#include <ESPmDNS.h>
#include "runtime.h"
#include "discovery_espnow.h"
#include "dmx_manager.h"
#include "fixture_config.h"
#include <esp_wifi.h>
#include <ESP32Ping.h>

std::atomic<bool> WifiAPMode{false};
static std::atomic<uint32_t> activeAddress{0};
static std::atomic<bool> interfaceChanged{false};
static std::atomic<bool> mdnsRefresh{false};
static std::atomic<bool> wifiScanReconnect{false};
static void refreshMDNSHost(const String& fixtureID);

uint32_t networkIPv4() { return activeAddress.load(); }

String networkAddress() {
  const uint32_t address = networkIPv4();
  return address ? IPAddress(address).toString() : String();
}

void publishNetworkAddress(IPAddress address) {
  const auto value = static_cast<uint32_t>(address);
  if (activeAddress.exchange(value) != value) {
    interfaceChanged.store(true);
    if (value) mdnsRefresh.store(true);
  }
}

#ifdef RAVLIGHT_MODULE_ETHERNET
std::atomic<bool> ethConnected{false};
// Applied at boot alongside the other network settings.
static bool s_ethernetOnly = false;
// Deferred-reconnect state. ETH_DISCONNECTED fires from the WiFi/lwIP task
// and we must not block it with initWiFi()'s 10-second connect loop. Set a
// timestamp here and let checkNetwork() (main loop) start WiFi after the
// debounce window — short cable wiggles never reach a reconnect attempt.
static std::atomic<uint32_t> s_eth_lost_ms{0};
#define ETH_FALLBACK_DEBOUNCE_MS  1500
#endif

bool wifiRadioAllowed() {
#ifdef RAVLIGHT_MODULE_ETHERNET
  return !s_ethernetOnly;
#else
  return true;
#endif
}

int16_t WiFiScanStatus = 0;
String ScannedSSID;

#ifdef RAVLIGHT_MODULE_ETHERNET
void WiFiEvent(WiFiEvent_t event) {
  switch (event) {
    case ARDUINO_EVENT_ETH_START:
      TRACE_ETH_EVENT(START);
      break;
    case ARDUINO_EVENT_ETH_CONNECTED:
      TRACE_ETH_EVENT(LINK_UP);
      TRACE_ETH_MILESTONE(LINK_UP);
      ethConnected = true;
      WifiAPMode = false;
      s_eth_lost_ms = 0;    // cancel any pending WiFi fallback — ETH is back
      break;
    case ARDUINO_EVENT_ETH_GOT_IP:
      TRACE_ETH_EVENT(GOT_IP);
      TRACE_ETH_MILESTONE(GOT_IP);
      publishNetworkAddress(ETH.localIP());
      TRACE_ETH_EVENT(READY);
      break;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    case ARDUINO_EVENT_ETH_LOST_IP:
      TRACE_ETH_EVENT(LOST_IP);
      if (ethConnected) publishNetworkAddress(IPAddress());
      break;
#endif
    case ARDUINO_EVENT_ETH_DISCONNECTED:
      TRACE_ETH_EVENT(LINK_DOWN);
      ethConnected = false;
      // Drop the stale ETH-DHCP'd IP so the UI/OLED don't keep advertising
      // an address that's no longer routable. Reset to empty string —
      // getConnectionMode() and the OLED both treat that as "no link",
      // until WIFI_STA_GOT_IP repopulates it.
      publishNetworkAddress(IPAddress());
      // Defer the WiFi fallback to checkNetwork() in the main loop —
      // initWiFi() blocks for ~10 s and must never run from a WiFi event.
      s_eth_lost_ms = millis();
      break;
    case ARDUINO_EVENT_ETH_STOP:
      TRACE_ETH_EVENT(STOP);
      ethConnected = false;
      publishNetworkAddress(IPAddress());
      break;
    case ARDUINO_EVENT_WIFI_STA_START:
      Serial.println("WiFi STA started");
      WifiAPMode = false;
      break;
    case ARDUINO_EVENT_WIFI_STA_CONNECTED:
      Serial.println("WiFi STA connected");
      break;
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      WifiAPMode = false;
      if (!ethConnected) publishNetworkAddress(WiFi.localIP());
      break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
      Serial.println("WiFi STA disconnected");
      if (!ethConnected && !WifiAPMode) publishNetworkAddress(IPAddress());
      break;
    case ARDUINO_EVENT_WIFI_STA_STOP:
      Serial.println("WiFi STA stopped");
      break;
    case ARDUINO_EVENT_WIFI_AP_START:
      Serial.println("WiFi AP started");
      if (!ethConnected && WifiAPMode) publishNetworkAddress(WiFi.softAPIP());
      break;
    case ARDUINO_EVENT_WIFI_AP_STACONNECTED:
      Serial.println("WiFi AP client connected");
      break;
    case ARDUINO_EVENT_WIFI_AP_STADISCONNECTED:
      Serial.println("WiFi AP client disconnected");
      break;
    case ARDUINO_EVENT_WIFI_AP_STOP:
      Serial.println("WiFi AP stopped");
      break;
    case ARDUINO_EVENT_SC_SCAN_DONE:
      wifiScanReconnect.store(true);
      break;
    default:
      break;
  }
}
#endif // RAVLIGHT_MODULE_ETHERNET

#if defined(RAVLIGHT_MODULE_ETHERNET) && defined(BOARD_ETH_OSC_ENABLE_PIN)
static void resetEthernetPhy() {
  TRACE_STARTUP(PHY_CLOCK_RESET);
  // LED Lifter v6: keep the external clock off while the PHY reset capacitor
  // discharges, then enable it and wait until the delayed reset has released.
  // GPIO0 is the RMII clock input, not a clock output on this board.
  digitalWrite(BOARD_ETH_OSC_ENABLE_PIN, LOW);
  pinMode(BOARD_ETH_OSC_ENABLE_PIN, OUTPUT);
  delay(BOARD_ETH_OSC_LOW_HOLD_MS);
  digitalWrite(BOARD_ETH_OSC_ENABLE_PIN, HIGH);
  delay(BOARD_ETH_OSC_READY_MS);
}
#endif

void initEthernet() {
  fixtureSetNetStatus(NET_STATUS_CONNECTING);
#ifdef RAVLIGHT_MODULE_ETHERNET
  s_ethernetOnly = netConfig.ethernetOnly;
  if (s_ethernetOnly) {
    Serial.println("Ethernet-only mode: WiFi radio off");
    WiFi.mode(WIFI_OFF);
  }
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  Network.onEvent(WiFiEvent);
#else
  WiFi.onEvent(WiFiEvent);
#endif
#ifdef BOARD_ETH_OSC_ENABLE_PIN
  resetEthernetPhy();
#endif
#ifdef BOARD_ETH_POWER_REQUIRES_BOOT
  // QuinLED-ESP32-AE (and a few similar modules) ship the PHY regulator
  // disabled — the Arduino ETH driver expects the rail to be live before
  // it talks SMI, so we drive the pin HIGH here and give the regulator a
  // moment to stabilise before ETH.begin() probes the PHY.
  pinMode(BOARD_ETH_POWER_REQUIRES_BOOT, OUTPUT);
  digitalWrite(BOARD_ETH_POWER_REQUIRES_BOOT, HIGH);
  delay(50);
#endif
  TRACE_STARTUP(ETH_BEGIN);
  bool started = ETH.begin();
  if (started) {
    TRACE_ETH_MILESTONE(BEGIN_OK);
  } else {
    TRACE_ETH_MILESTONE(BEGIN_FAILED);
  }
  if (!started) {
    Serial.println("Ethernet driver startup failed (ETH.begin returned false)");
#if ESP_ARDUINO_VERSION_MAJOR >= 3 && defined(BOARD_ETH_OSC_ENABLE_PIN)
    // begin() can fail after allocating driver resources. Only repeat the
    // hardware reset and probe once the failed attempt has been torn down.
    TRACE_STARTUP(ETH_END);
    ETH.end();
    TRACE_ETH_MILESTONE(CLEANUP_RETURNED);
    if (ETH.handle() == nullptr && ETH.netif() == nullptr) {
      Serial.println("Resetting Ethernet PHY and retrying driver startup once");
      resetEthernetPhy();
      TRACE_STARTUP(ETH_RETRY);
      started = ETH.begin();
      if (started) {
        TRACE_ETH_MILESTONE(RETRY_OK);
      } else {
        TRACE_ETH_MILESTONE(RETRY_FAILED);
        Serial.println("Ethernet driver retry failed");
      }
    } else {
      Serial.println("Ethernet cleanup incomplete; skipping driver retry");
    }
#endif
    if (!started) {
      Serial.println("Ethernet driver unavailable");
      initWiFi(netConfig.wifiSSID.c_str(), netConfig.wifiPassword.c_str());
      return;
    }
  }

  if (!netConfig.dhcp) {
    TRACE_STARTUP(ETH_CONFIG);
    IPAddress localIP, subnet, gateway;
    localIP.fromString(netConfig.ip.c_str());
    subnet.fromString(netConfig.subnet.c_str());
    gateway.fromString(netConfig.gateway.c_str());
    ETH.config(localIP, gateway, subnet);
  }
  Serial.println("Ethernet initialized, waiting for link...");
  String hostname = "Ravlight-" + setConfig.ID_fixture;
  ETH.setHostname(hostname.c_str());
  // ETH.begin() is async — ARDUINO_EVENT_ETH_CONNECTED fires seconds later.
  // Boards with ETH_CLOCK_GPIO17_OUT (Octa, QuinLED-ESP32-AE, XDMX v1.4)
  // generate the PHY reference clock from the ESP32 itself and the PHY
  // needs 3–4 seconds after power to negotiate link with the switch.
  // The previous 2 s window was borderline: a cable that was even
  // slightly late linking at boot would time out and the device would
  // fall back to WiFi, staying on WiFi for the whole session.
  // 2026-07-21: trimmed 5000→3500 ms for faster boot. Still above the
  // documented 3–4 s PHY negotiation floor above, but with less margin
  // than before — if Axon/Octa/QuinLED-ESP32-AE units start falling back
  // to WiFi on cold boot with a good cable, raise this back toward 5000.
  unsigned long ethWaitStart = millis();
  TRACE_STARTUP(ETH_LINK_WAIT);
  while (!ethConnected && millis() - ethWaitStart < 3500) {
    // setup() hasn't returned yet — the main loop() (and handleDMX(), which
    // normally drives the status LED) isn't running. Pump it directly here
    // so a fixture with a status overlay actually animates "connecting"
    // during this wait instead of only starting once the main loop takes over.
    fixtureTickStatus();
    delay(100);
  }
  if (!ethConnected) {
    Serial.println("Ethernet link timeout");
    initWiFi(netConfig.wifiSSID.c_str(), netConfig.wifiPassword.c_str());
  }
#else
  // WiFi-only board: skip Ethernet, go directly to WiFi
  initWiFi(netConfig.wifiSSID.c_str(), netConfig.wifiPassword.c_str());
#endif
}


void initWiFi(const char* ssid, const char* password) {
  if (!wifiRadioAllowed()) return;
  fixtureSetNetStatus(NET_STATUS_CONNECTING);
  if (netConfig.wifiSSID.length() > 0 && netConfig.wifiPassword.length() > 0) {
    Serial.println("WiFi STA starting");
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid, password);
    String hostname = "Ravlight-" + setConfig.ID_fixture;
    WiFi.setHostname(hostname.c_str());
    if (netConfig.dhcp) {
      WiFi.config(INADDR_NONE, INADDR_NONE, INADDR_NONE);
    } else {
      IPAddress localIP, subnet, gateway;
      localIP.fromString(netConfig.ip.c_str());
      subnet.fromString(netConfig.subnet.c_str());
      gateway.fromString(netConfig.gateway.c_str());
      WiFi.config(localIP, gateway, subnet);
    }
    Serial.println("WiFi STA initialized");

    // 2026-07-21: trimmed 10000→6000 ms — typical AP association takes
    // 1–3 s; this is the fallback-of-a-fallback (ETH already timed out),
    // so a slow/flaky AP now reaches AP-mode sooner instead of blocking
    // boot for up to 10 s.
    unsigned long startAttemptTime = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - startAttemptTime < 6000) {
      fixtureTickStatus();   // see the matching comment in initEthernet()
      delay(500);
      Serial.print(".");
    }

    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("\nWiFi STA failed, starting AP");
      initWifiAP();
      return;
    }

    IPAddress ip = WiFi.localIP();
    IPAddress gw = WiFi.gatewayIP();
    IPAddress mask = WiFi.subnetMask();

    bool subnetMatch = true;
    for (int i = 0; i < 4; i++) {
      if ((ip[i] & mask[i]) != (gw[i] & mask[i])) { subnetMatch = false; break; }
    }
    if (!subnetMatch) {
      Serial.printf("[NET] Subnet mismatch: IP %s GW %s — switching to DHCP\n",
                    ip.toString().c_str(), gw.toString().c_str());
      netConfig.dhcp = true;
      saveConfig();
      delay(500);
      ESP.restart();
    }
    if (!Ping.ping(gw, 2)) {
      Serial.printf("[NET] Gateway %s not reachable — switching to DHCP\n", gw.toString().c_str());
      netConfig.dhcp = true;
      saveConfig();
      delay(500);
      ESP.restart();
    }

  } else if (!WifiAPMode) {
    Serial.println("Starting WiFi AP");
    initWifiAP();
  }
}


void initWifiAP() {
  if (!wifiRadioAllowed()) return;
  if (!WifiAPMode) {
    fixtureSetNetStatus(NET_STATUS_AP_MODE);
    WiFi.mode(WIFI_AP_STA);
    WiFi.disconnect(false);
    char apName[20];
    snprintf(apName, sizeof(apName), "%s-%s", PROJECT_NAME, setConfig.ID_fixture.c_str());
    WiFi.softAP(apName, "123456789", AP_CHANNEL);
    publishNetworkAddress(WiFi.softAPIP());
    Serial.printf("WiFi AP: %s, IP: %s\n", apName, networkAddress().c_str());
    WifiAPMode = true;
    setMDNSHost(setConfig.ID_fixture);
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(AP_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);
#ifdef RAVLIGHT_MODULE_ESPNOW
    initESPNow();
#endif
  }
}

void checkNetwork() {
  const bool changed = interfaceChanged.exchange(false);
  serviceDmxTransport(changed);
  if (changed) fixtureSetNetStatus(networkIPv4() ? NET_STATUS_CONNECTED : NET_STATUS_CONNECTING);
  if (mdnsRefresh.exchange(false) && networkIPv4()) refreshMDNSHost(configAnnouncement().id);
#ifdef RAVLIGHT_MODULE_ETHERNET
  if (wifiScanReconnect.exchange(false) && wifiRadioAllowed() && !ethConnected && !WifiAPMode)
    initWiFi(netConfig.wifiSSID.c_str(), netConfig.wifiPassword.c_str());
  // Deferred WiFi fallback after ETH cable unplug. The event handler only
  // sets a timestamp; we wait the debounce window to ride out cable
  // wiggles, then bring up WiFi STA. If WiFi STA is already up (e.g. the
  // device booted on WiFi and ETH just dropped without ever being primary)
  // we skip — it's already serving requests.
  uint32_t lost = s_eth_lost_ms.load();
  if (wifiRadioAllowed() && lost && !ethConnected &&
      millis() - lost > ETH_FALLBACK_DEBOUNCE_MS && s_eth_lost_ms.compare_exchange_strong(lost, 0)) {
    if (WiFi.status() != WL_CONNECTED && !WifiAPMode) {
      Serial.printf("[NET] ETH down %u ms — falling back to WiFi STA\n",
                    (unsigned)(millis() - lost));
      initWiFi(netConfig.wifiSSID.c_str(), netConfig.wifiPassword.c_str());
    }
  }
#endif

  if (WiFiScanStatus == WIFI_SCAN_RUNNING) {
    WiFiScanStatus = WiFi.scanComplete();
    if (WiFiScanStatus == 0) Serial.println("No networks found");
  } else if (WiFiScanStatus > 0) {
    printScannedNetworks(WiFiScanStatus);
  } else if (WiFiScanStatus == WIFI_SCAN_FAILED) {
    Serial.println("WiFi scan failed");
  }
}

void scanWiFiNetworks() {
  if (!wifiRadioAllowed()) return;
  Serial.println("Scanning for WiFi networks...");
  WiFi.scanNetworks(true, false, true);
  WiFiScanStatus = WiFi.scanComplete();
}

void printScannedNetworks(uint16_t networksFound) {
  Serial.printf("\n%d networks found\n", networksFound);
  ScannedSSID = "[";
  for (int i = 0; i < networksFound; ++i) {
    if (i) ScannedSSID += ",";
    ScannedSSID += "\"" + WiFi.SSID(i) + "\"";
    Serial.printf("%2d | %-32.32s | %4ld | %2ld\n",
                  i + 1, WiFi.SSID(i).c_str(), WiFi.RSSI(i), WiFi.channel(i));
    delay(10);
  }
  ScannedSSID += "]";
  WiFi.scanDelete();
  WiFiScanStatus = 0;
}

void setMDNSHost(const String&) {
  mdnsRefresh.store(true);
}

static void refreshMDNSHost(const String& fixtureID) {
  String mdnsName = "rav" + fixtureID;
  // Called again on every link event (ETH up, WiFi up, AP up) and after a
  // rename. The responder keeps its service records across begin(), so
  // without the teardown the device ends up advertising the old name too.
  MDNS.end();
  if (!MDNS.begin(mdnsName.c_str())) {
    Serial.println("[NET] mDNS setup failed");
    return;
  }
  // A hostname A-record on its own is not browsable: zeroconf clients (Home
  // Assistant, Bonjour browsers) look for a service type, so publishing only
  // rav<id>.local made the device invisible to all of them. Identity goes in
  // TXT so a discovery flow can size itself up without an HTTP round-trip.
  if (MDNS.addService("ravlight", "tcp", 80)) {
    MDNS.addServiceTxt("ravlight", "tcp", "id",      fixtureID.c_str());
    MDNS.addServiceTxt("ravlight", "tcp", "mac",     getSerialNumber().c_str());
    MDNS.addServiceTxt("ravlight", "tcp", "fixture", PROJECT_NAME);
    MDNS.addServiceTxt("ravlight", "tcp", "board",   BOARD_NAME);
    MDNS.addServiceTxt("ravlight", "tcp", "fw",      FW_VERSION);
    MDNS.addServiceTxt("ravlight", "tcp", "fw_base", RAVLIGHT_FW_BASE);
  }
  MDNS.addService("http", "tcp", 80);   // generic browsers, same web UI
  Serial.printf("mDNS: %s.local (_ravlight._tcp)\n", mdnsName.c_str());
}

void suspendWiFiSTA() {
  if (WiFi.status() == WL_CONNECTED) {
    WiFi.disconnect(false);
    Serial.println("[NET] WiFi STA suspended for ESP-NOW scan");
  }
}

void resumeWiFiSTA() {
  if (!wifiRadioAllowed()) return;
  WiFi.reconnect();
  Serial.println("[NET] WiFi STA reconnecting after ESP-NOW scan");
}

const char* getConnectionMode() {
#ifdef RAVLIGHT_MODULE_ETHERNET
  if (ethConnected) return "ETH";
#endif
  if (WifiAPMode) return "AP-WiFi";
  if (WiFi.status() == WL_CONNECTED) return "WiFi";
  return "not connected";
}
