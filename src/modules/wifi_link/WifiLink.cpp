/**
 * @file WifiLink.cpp
 * @brief ESP-IDF compile-time integration probe for the Wi-Fi application core.
 *
 * T7.1 provides a host-testable MAVLink policy layer. The production DTLS/UDP
 * server and runtime task are implemented by T8.4; this translation unit keeps
 * the policy headers in the ESP32-S3 firmware build so toolchain incompatibility
 * cannot be hidden by Host-only tests.
 */
#include <type_traits>

#include "shahbaz/modules/wifi_link/WifiLink.hpp"
#include "shahbaz/modules/wifi_link/MavlinkTelemetryEncoder.hpp"

namespace shahbaz::modules::wifi_link {

static_assert(std::is_nothrow_default_constructible<WifiLink>::value,
              "Wi-Fi link core must remain nothrow-constructible");
static_assert(!std::is_copy_constructible<WifiLink>::value,
              "Wi-Fi link core owns per-peer parser state and must not be copied");
static_assert(!std::is_copy_constructible<DtlsPeerSession>::value,
              "DTLS peer capabilities must not be copied");
static_assert(std::is_nothrow_move_constructible<DtlsPeerSession>::value,
              "DTLS peer capabilities must be nothrow movable");
static_assert(!std::is_move_assignable<DtlsPeerSession>::value,
              "Active DTLS peer capabilities must not be overwritten");
static_assert(sizeof(WifiLink) <= 2048U,
              "Wi-Fi link core must remain within its fixed memory budget");

// Compiles the telemetry encoder and outbound routing path with the ESP-IDF
// compiler/linker. This function is deliberately not called at runtime.
[[maybe_unused]] void esp32s3_compile_probe() noexcept
{
    WifiLink link{};
    const msg::VehicleStatus status{};
    mavlink_message_t heartbeat{};
    (void)MavlinkTelemetryEncoder::heartbeat(
        status, 1U, MavlinkIdentity{}, heartbeat);
    const WifiLinkCallbacks callbacks{};
    (void)link.broadcast_telemetry(heartbeat, 1U, callbacks);
}

} // namespace shahbaz::modules::wifi_link
