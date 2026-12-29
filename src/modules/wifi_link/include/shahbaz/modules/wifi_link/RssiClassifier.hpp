/**
 * @file RssiClassifier.hpp
 * @brief Configurable three-level RSSI classification for Wi-Fi link status.
 */
#pragma once

#include <cstdint>

#include "messages.hpp"

namespace shahbaz::modules::wifi_link {

struct RssiThresholds final {
    std::int8_t good_min_dbm{0};
    std::int8_t weak_min_dbm{0};

    [[nodiscard]] bool valid() const noexcept {
        return good_min_dbm >= -127 && good_min_dbm <= 0 &&
               weak_min_dbm >= -127 && weak_min_dbm < good_min_dbm;
    }
};

/**
 * @brief Classifies measured RSSI. Thresholds must be configured from board
 *        measurements; no unverified radio-specific defaults are supplied.
 */
class RssiClassifier final {
public:
    [[nodiscard]] static msg::SignalQuality classify(
        const std::int8_t rssi_dbm,
        const bool rssi_valid,
        const RssiThresholds& thresholds) noexcept {
        if (!rssi_valid || !thresholds.valid() ||
            rssi_dbm < -127 || rssi_dbm > 0) {
            return msg::SignalQuality::Unknown;
        }
        if (rssi_dbm >= thresholds.good_min_dbm) {
            return msg::SignalQuality::Good;
        }
        if (rssi_dbm >= thresholds.weak_min_dbm) {
            return msg::SignalQuality::Weak;
        }
        return msg::SignalQuality::Critical;
    }
};

} // namespace shahbaz::modules::wifi_link
