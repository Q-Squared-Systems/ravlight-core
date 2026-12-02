#pragma once

#ifdef RAVLIGHT_ORION_ETH_BOOT_TRACE
#include <cstdint>

enum class StartupStage : uint8_t {
    CONFIG, FIXTURE, ETHERNET, PHY_CLOCK_RESET, ETH_BEGIN, ETH_END,
    ETH_RETRY, ETH_CONFIG, ETH_LINK_WAIT, DMX, WEB_SERVER, RUNNING
};

enum class EthernetEventStage : uint8_t {
    START, LINK_UP, GOT_IP, MDNS, DMX_REINIT, READY, LOST_IP, LINK_DOWN, STOP
};

enum class EthernetMilestone : uint8_t {
    BEGIN_OK, BEGIN_FAILED, CLEANUP_RETURNED, RETRY_OK, RETRY_FAILED,
    LINK_UP, GOT_IP, ARTNET_BOUND, ARTNET_BIND_FAILED
};

enum class RestartSource : uint8_t { HTTP, UDP_RESET, UDP_WIFI };

struct EthernetBootTrace {
    const char* previousStartup;
    const char* previousEthernetEvent;
    const char* startup;
    const char* ethernetEvent;
    int cpu0Reset;
    int cpu1Reset;
    const char* requestedRestart;
};

void initEthernetBootTrace();
void recordEthernetBootTrace();
void traceStartup(StartupStage stage);
void traceEthernetEvent(EthernetEventStage stage);
void traceEthernetMilestone(EthernetMilestone milestone);
void traceRequestedRestart(RestartSource source);
void serviceEthernetTrace();
uint32_t ethernetEventCount(EthernetEventStage stage);
uint32_t ethernetMilestoneCount(EthernetMilestone milestone);
EthernetBootTrace ethernetBootTrace();
const char* ethernetStartupStageName(uint8_t stage);
const char* ethernetEventStageName(uint8_t stage);
const char* ethernetMilestoneName(uint16_t milestone);
#define TRACE_STARTUP(stage) traceStartup(StartupStage::stage)
#define TRACE_ETH_EVENT(stage) traceEthernetEvent(EthernetEventStage::stage)
#define TRACE_ETH_MILESTONE(stage) traceEthernetMilestone(EthernetMilestone::stage)
#define TRACE_RESTART(source) traceRequestedRestart(RestartSource::source)
#else
#define TRACE_STARTUP(stage) ((void)0)
#define TRACE_ETH_EVENT(stage) ((void)0)
#define TRACE_ETH_MILESTONE(stage) ((void)0)
#define TRACE_RESTART(source) ((void)0)
#endif
