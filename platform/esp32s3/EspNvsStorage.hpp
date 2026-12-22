#pragma once

#include <atomic>

#include "nvs.h"
#include "shahbaz/platform/storage.hpp"

namespace shahbaz::esp32s3 {

/** Parameter NVS namespace. Never erases or reformats flash on init failure. */
class EspNvsStorage final : public platform::Storage {
public:
    EspNvsStorage() = default;
    ~EspNvsStorage() override;
    EspNvsStorage(const EspNvsStorage&) = delete;
    EspNvsStorage& operator=(const EspNvsStorage&) = delete;

    [[nodiscard]] esp_err_t init() noexcept;
    void set_armed(bool armed) noexcept { armed_.store(armed, std::memory_order_release); }
    platform::StorageStatus read_u32(const char* key, std::uint32_t& value) const noexcept override;
    platform::StorageStatus write_u32(const char* key, std::uint32_t value) noexcept override;
    platform::StorageStatus read_float(const char* key, float& value) const noexcept override;
    platform::StorageStatus write_float(const char* key, float value) noexcept override;
    platform::StorageStatus commit() noexcept override;

private:
    static platform::StorageStatus status(esp_err_t error) noexcept;
    nvs_handle_t handle_{0};
    std::atomic<bool> armed_{false};
};

} // namespace shahbaz::esp32s3
