#ifndef NETWORK_MANAGER_H
#define NETWORK_MANAGER_H
#include <Arduino.h>
#include <atomic>

#define AP_CHANNEL 12

void initEthernet();
bool wifiRadioAllowed();
void checkNetwork();
uint32_t networkIPv4();
String networkAddress();
void publishNetworkAddress(IPAddress address);
void initWiFi(const char* ssid, const char* password);
void initWifiAP();
void setMDNSHost(const String& fixtureID);
void scanWiFiNetworks();
void printScannedNetworks(uint16_t networksFound);
const char* getConnectionMode();
void suspendWiFiSTA();   // disconnect from AP, keep WIFI_STA mode (for ESP-NOW scan)
void resumeWiFiSTA();    // reconnect to saved AP after ESP-NOW scan

#ifdef RAVLIGHT_MODULE_ETHERNET
extern std::atomic<bool> ethConnected;
#endif

extern std::atomic<bool> WifiAPMode;

#endif
