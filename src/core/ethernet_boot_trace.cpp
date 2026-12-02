#include "core/ethernet_boot_trace.h"

#ifdef RAVLIGHT_ORION_ETH_BOOT_TRACE
#include <esp_attr.h>
#include <esp_rom_sys.h>
#include <esp_system.h>
#include <Arduino.h>
#include <atomic>
#include "fixtures/orion/motor_event_log.h"

namespace {
constexpr uint32_t TraceVersion = 0x4F460000;
constexpr uint32_t GenerationMask = 0xFFFFFF00;
constexpr uint8_t MissingStage = 0xF;
// The two stage words publish independently. Each includes the boot generation
// and a complemented stage nibble so an uninitialized or mixed word is ignored.
RTC_NOINIT_ATTR uint32_t bootGeneration;
RTC_NOINIT_ATTR uint32_t startupStage;
RTC_NOINIT_ATTR uint32_t ethernetEventStage;
RTC_NOINIT_ATTR uint32_t requestedRestartStage;
uint32_t generation;
uint8_t previousStartup = MissingStage;
uint8_t previousEvent = MissingStage;
uint8_t previousRestart = MissingStage;
uint8_t cpu0Reset;
uint8_t cpu1Reset;
std::atomic<uint32_t> milestones{0};

constexpr const char* StartupNames[] = {
    "config", "fixture", "ethernet", "phy_clock_reset", "eth_begin", "eth_end",
    "eth_retry", "eth_config", "wait_link", "dmx_init", "web_server", "running"
};
constexpr const char* EventNames[] = {
    "start", "link_up", "got_ip", "mdns", "dmx_reinit", "callback_complete", "lost_ip", "link_down", "stop"
};
constexpr const char* MilestoneNames[] = {
    "eth_begin_ok", "eth_begin_failed", "eth_cleanup_returned", "eth_retry_ok",
    "eth_retry_failed", "link_up", "got_ip", "artnet_bound", "artnet_bind_failed"
};
constexpr const char* RestartNames[] = {"http", "udp_reset", "udp_wifi"};
std::atomic<uint32_t> eventCounts[sizeof(EventNames) / sizeof(*EventNames)]{};
std::atomic<uint32_t> milestoneCounts[sizeof(MilestoneNames) / sizeof(*MilestoneNames)]{};
std::atomic<uint16_t> pendingEdges{0};
std::atomic<bool> runtimeStarted{false};
static_assert(sizeof(StartupNames) / sizeof(*StartupNames) < MissingStage);
static_assert(sizeof(EventNames) / sizeof(*EventNames) < MissingStage);

uint32_t encode(uint32_t prefix, uint8_t stage) {
    return prefix | (static_cast<uint32_t>(stage ^ 0xF) << 4) | stage;
}

uint8_t decode(uint32_t word, uint32_t prefix) {
    const uint8_t stage = word & 0xF;
    return word == encode(prefix, stage) ? stage : MissingStage;
}

template <unsigned N>
const char* lookup(unsigned index, const char* const (&names)[N]) {
    return index < N ? names[index] : nullptr;
}

}

void initEthernetBootTrace() {
    cpu0Reset = esp_rom_get_reset_reason(0);
    cpu1Reset = esp_rom_get_reset_reason(1);
    const auto reason = esp_reset_reason();
    const uint32_t oldGeneration = bootGeneration & GenerationMask;
    const bool validGeneration = (oldGeneration & 0xFFFF0000) == TraceVersion &&
                                 bootGeneration == encode(oldGeneration, 0);
    // Raw 0x10 resets the RTC domain on the Orion v6 ESP32.
    if (validGeneration && reason != ESP_RST_POWERON && reason != ESP_RST_BROWNOUT && cpu0Reset != 0x10) {
        previousStartup = decode(__atomic_load_n(&startupStage, __ATOMIC_RELAXED), oldGeneration);
        previousEvent = decode(__atomic_load_n(&ethernetEventStage, __ATOMIC_RELAXED), oldGeneration);
        if (reason == ESP_RST_SW) previousRestart = decode(requestedRestartStage, oldGeneration);
    }
    generation = TraceVersion | ((oldGeneration + 0x100) & 0xFF00);
    __atomic_store_n(&startupStage, encode(generation, MissingStage), __ATOMIC_RELAXED);
    __atomic_store_n(&ethernetEventStage, encode(generation, MissingStage), __ATOMIC_RELAXED);
    requestedRestartStage = encode(generation, MissingStage);
    bootGeneration = encode(generation, 0);
}

void recordEthernetBootTrace() {
    // Keep the existing disk record size. Two raw bytes and two stage nibbles
    // are decoded into named fields by the motor-events API.
    OrionMotorEvents::record(OrionMotorEvents::Kind::ETH_BOOT_TRACE,
                           (static_cast<uint16_t>(cpu0Reset) << 8) | cpu1Reset,
                           (previousStartup << 4) | previousEvent);
}

void traceStartup(StartupStage stage) {
    __atomic_store_n(&startupStage, encode(generation, static_cast<uint8_t>(stage)), __ATOMIC_RELAXED);
    if (stage == StartupStage::RUNNING) runtimeStarted.store(true);
}

void traceEthernetEvent(EthernetEventStage stage) {
    __atomic_store_n(&ethernetEventStage, encode(generation, static_cast<uint8_t>(stage)), __ATOMIC_RELEASE);
    const auto index = static_cast<uint8_t>(stage);
    eventCounts[index].fetch_add(1, std::memory_order_relaxed);
    if (runtimeStarted.load() && stage != EthernetEventStage::READY)
        pendingEdges.fetch_or(1u << index, std::memory_order_relaxed);
}

void traceEthernetMilestone(EthernetMilestone milestone) {
    // Log each outcome at most once per boot so a flapping link cannot flood the ring.
    const uint32_t bit = 1u << static_cast<unsigned>(milestone);
    milestoneCounts[static_cast<unsigned>(milestone)].fetch_add(1, std::memory_order_relaxed);
    if (!(milestones.fetch_or(bit, std::memory_order_relaxed) & bit)) {
        OrionMotorEvents::record(OrionMotorEvents::Kind::ETH_MILESTONE, static_cast<uint16_t>(milestone));
    }
}

void traceRequestedRestart(RestartSource source) {
    requestedRestartStage = encode(generation, static_cast<uint8_t>(source));
}

void serviceEthernetTrace() {
    static uint32_t lastRecorded = 0;
    const uint32_t now = millis();
    if (!pendingEdges.load() || (lastRecorded && now - lastRecorded < 30000)) return;
    lastRecorded = now;
    OrionMotorEvents::record(OrionMotorEvents::Kind::ETH_RUNTIME_EDGES, pendingEdges.exchange(0));
}

uint32_t ethernetEventCount(EthernetEventStage stage) {
    return eventCounts[static_cast<uint8_t>(stage)].load(std::memory_order_relaxed);
}

uint32_t ethernetMilestoneCount(EthernetMilestone milestone) {
    return milestoneCounts[static_cast<uint8_t>(milestone)].load(std::memory_order_relaxed);
}

const char* ethernetStartupStageName(uint8_t stage) { return lookup(stage, StartupNames); }
const char* ethernetEventStageName(uint8_t stage) { return lookup(stage, EventNames); }
const char* ethernetMilestoneName(uint16_t milestone) { return lookup(milestone, MilestoneNames); }
EthernetBootTrace ethernetBootTrace() {
    return {ethernetStartupStageName(previousStartup), ethernetEventStageName(previousEvent),
            ethernetStartupStageName(decode(__atomic_load_n(&startupStage, __ATOMIC_RELAXED), generation)),
            ethernetEventStageName(decode(__atomic_load_n(&ethernetEventStage, __ATOMIC_RELAXED), generation)),
            cpu0Reset, cpu1Reset, lookup(previousRestart, RestartNames)};
}
#endif
