// Slave discovery — compiled for all fixture environments (not Master)
#ifndef RAVLIGHT_MASTER
#include "discovery_udp.h"
#include "config.h"
#include "core/ethernet_boot_trace.h"
#include "network_manager.h"
#include "runtime.h"
#include "dmx_manager.h"
#include <ArduinoJson.h>
#include <WiFi.h>
#include <esp_timer.h>
#include <lwip/sockets.h>

#ifdef RAVLIGHT_MODULE_TEMP
#include "temp_sensor.h"
#endif

namespace {
int openDiscoverySocket(uint16_t port) {
  const int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (fd < 0) return -1;
  sockaddr_in local{};
  local.sin_family = AF_INET;
  local.sin_port = htons(port);
  local.sin_addr.s_addr = INADDR_ANY;
  if (bind(fd, reinterpret_cast<sockaddr*>(&local), sizeof(local)) == 0) return fd;
  close(fd);
  return -1;
}

void replyToDiscovery(int fd, sockaddr_in peer) {
  DynamicJsonDocument doc(DISC_UDP_JSON_DOC_SIZE);
  const auto identity = configAnnouncement();
  doc["id"] = identity.id;
  doc["mode"] = getConnectionMode();
  doc["ip"] = networkAddress();
  doc["mac"] = getSerialNumber();
  doc["mdns"] = "rav" + identity.id + ".local";
  doc["fw"] = FW_VERSION;
  doc["fw_base"] = RAVLIGHT_FW_BASE;
  doc["cfg_rev"] = identity.revision;
  doc["cfg_hash"] = identity.hash;
  doc["fixture"] = PROJECT_NAME;
#ifdef RAVLIGHT_MODULE_TEMP
  doc["temp"] = readTemperature();
#else
  doc["temp"] = 0.0;
#endif
  doc["rssi"] = WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0;
  doc["fps"] = dmxSourceFps();
  doc["uptime_sec"] = static_cast<uint32_t>(esp_timer_get_time() / 1000000ULL);
  doc["total_hours"] = totalRuntime / 60;
  doc["uptime"] = currentRuntime;
  String response;
  serializeJson(doc, response);
  peer.sin_port = htons(DISC_UDP_RESPONSE_PORT);
  sendto(fd, response.c_str(), response.length(), MSG_DONTWAIT,
         reinterpret_cast<const sockaddr*>(&peer), sizeof(peer));
}

void applyUdpCommand(const char* data, size_t length) {
  StaticJsonDocument<DISC_UDP_JSON_DOC_SIZE> doc;
  if (deserializeJson(doc, data, length)) return;
  const String cmd = doc["cmd"] | "";
  if (!wifiRadioAllowed() && (cmd == "APMODE" || cmd == "CONNECT")) return;
  if (cmd == "RESET") {
    delay(200);
    loadDefaultConfig();
    TRACE_RESTART(UDP_RESET);
    ESP.restart();
  } else if (cmd == "APMODE") {
    initWifiAP();
  } else if (cmd == "CONNECT") {
    const String ssid = doc["ssid"] | "";
    if (!ssid.isEmpty()) {
      netConfig.wifiSSID = ssid;
      netConfig.wifiPassword = doc["pwd"] | "";
      netConfig.dhcp = true;
      saveConfig();
      delay(300);
      TRACE_RESTART(UDP_WIFI);
      ESP.restart();
    }
  } else if (cmd == "HIGHLIGHT") {
    fixtureHighlight();
  }
}

void discoveryTask(void*) {
  const int discover = openDiscoverySocket(DISC_UDP_DISCOVER_PORT);
  const int command = openDiscoverySocket(DISC_UDP_COMMAND_PORT);
  if (discover < 0) ESP_LOGW("UDP", "Discovery socket unavailable");
  if (command < 0) ESP_LOGW("UDP", "Command socket unavailable");
  if (discover >= 0 || command >= 0) {
    const int maxFd = discover > command ? discover : command;
    constexpr char probe[] = DISC_UDP_DISCOVER_MSG;
    char buffer[DISC_UDP_JSON_DOC_SIZE + 1];
    for (;;) {
      fd_set readSet;
      FD_ZERO(&readSet);
      if (discover >= 0) FD_SET(discover, &readSet);
      if (command >= 0) FD_SET(command, &readSet);
      if (select(maxFd + 1, &readSet, nullptr, nullptr, nullptr) <= 0) {
        vTaskDelay(pdMS_TO_TICKS(100));
        continue;
      }
      if (discover >= 0 && FD_ISSET(discover, &readSet)) {
        sockaddr_in peer{};
        socklen_t peerSize = sizeof(peer);
        const int length = recvfrom(discover, buffer, sizeof(buffer), MSG_DONTWAIT,
                                    reinterpret_cast<sockaddr*>(&peer), &peerSize);
        if (length == sizeof(probe) - 1 && memcmp(buffer, probe, length) == 0)
          replyToDiscovery(discover, peer);
      }
      if (command >= 0 && FD_ISSET(command, &readSet)) {
        const int length = recv(command, buffer, sizeof(buffer), MSG_DONTWAIT);
        if (length > 0 && length <= DISC_UDP_JSON_DOC_SIZE) applyUdpCommand(buffer, length);
      }
    }
  }
  vTaskDelete(nullptr);
}
}

void initUDP() {
  // Socket receive buffers bound discovery traffic independently of AsyncUDP.
  if (xTaskCreatePinnedToCore(discoveryTask, "fixture_udp", 5120, nullptr, 2, nullptr, 0) != pdPASS)
    ESP_LOGE("UDP", "Discovery task allocation failed");
}

#endif // !RAVLIGHT_MASTER

#if defined(RAVLIGHT_MASTER) || defined(RAVLIGHT_MODULE_DISCOVERY)
#include <AsyncUDP.h>
#include <ArduinoJson.h>
#include <esp_log.h>
#include <esp_timer.h>
#include "config.h"
#include "network_manager.h"
#include "discovery_shared.h"
#include "discovery_udp.h"
#include <vector>

// Separate variable names from the slave-section AsyncUDP objects to avoid
// symbol collision when both sections compile (MODULE_DISCOVERY + !MASTER).
// s_rxUDP is ONLY used for listen(4211) + onPacket — never for sending,
// so the lwIP PCB state is never changed by broadcastTo/writeTo and unicast
// replies from any device are always accepted.
static AsyncUDP s_rxUDP;    // listens on DISC_UDP_RESPONSE_PORT — collects discovery responses (RX only)
static AsyncUDP s_txUDP;    // sends R_DISCOVER broadcasts (TX only)
static AsyncUDP s_cmdUDP;   // sends commands to DISC_UDP_COMMAND_PORT

static bool s_rxArmed = false;

void resetUDPDiscoveryListener() {
    s_rxArmed = false;
}

void updateUDPDiscovery() {
    if (s_rxArmed) return;  // already listening, don't re-arm on every wave
    s_rxArmed = s_rxUDP.listen(DISC_UDP_RESPONSE_PORT);
    if (!s_rxArmed) {
        ESP_LOGW("UDP", "Failed to listen on port %d", DISC_UDP_RESPONSE_PORT);
        return;
    }
    s_rxUDP.onPacket([](AsyncUDPPacket packet) {
        DynamicJsonDocument doc(DISC_UDP_JSON_DOC_SIZE);
        if (deserializeJson(doc, packet.data(), packet.length())) return;
        String mac = doc["mac"] | "";
        if (mac.isEmpty()) return;
        if (mac == getSerialNumber()) return;  // skip self
        DeviceInfo info;
        info.id       = doc["id"]      | "n/a";
        info.ip       = doc["ip"]      | "n/a";
        info.mac      = mac;
        info.mode     = doc["mode"]    | "n/a";
        info.fixture  = doc["fixture"] | "";
        info.fw       = doc["fw"]      | "n/a";
        info.temp     = doc["temp"]   | 0.0f;
        info.uptime   = doc["uptime"] | (uint32_t)0;
        info.lastSeen = (uint32_t)(esp_timer_get_time() / 1000ULL);
        if (!addDiscoveredDevice(info)) return;
        ESP_LOGI("UDP", "Device added: %s @ %s", info.id.c_str(), info.ip.c_str());
    });
    ESP_LOGI("UDP", "Listening for responses on port %d", DISC_UDP_RESPONSE_PORT);
}

void startUDPDiscovery() {
    s_txUDP.listen(0);  // bind to ephemeral port so the PCB is valid before sending
    size_t sent = s_txUDP.broadcastTo(DISC_UDP_DISCOVER_MSG, DISC_UDP_DISCOVER_PORT);
    ESP_LOGI("UDP", "Discovery broadcast sent (%d bytes)", (int)sent);
}

bool sendUDPCommand(const IPAddress& targetIP, const String& commandType,
                    const String& ssid, const String& password) {
    if (!s_cmdUDP.listen(0)) return false;
    DynamicJsonDocument doc(DISC_UDP_JSON_DOC_SIZE);
    doc["cmd"] = commandType;
    if (commandType == "CONNECT") { doc["ssid"] = ssid; doc["pwd"] = password; }
    String payload;
    serializeJson(doc, payload);
    bool ok = s_cmdUDP.writeTo((const uint8_t*)payload.c_str(), payload.length(), targetIP, DISC_UDP_COMMAND_PORT);
    ESP_LOGI("UDP", "Command '%s' to %s: %s", commandType.c_str(),
             targetIP.toString().c_str(), ok ? "sent" : "failed");
    return ok;
}
#endif // RAVLIGHT_MASTER || RAVLIGHT_MODULE_DISCOVERY
