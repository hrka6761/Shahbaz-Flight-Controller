#include "EspNvsStorage.hpp"

#include <cstring>

#include "nvs_flash.h"

namespace shahbaz::esp32s3 {

EspNvsStorage::~EspNvsStorage()
{
    if (handle_ != 0) nvs_close(handle_);
}

esp_err_t EspNvsStorage::init() noexcept
{
    if (handle_ != 0) return ESP_ERR_INVALID_STATE;
    const esp_err_t error = nvs_flash_init();
    if (error != ESP_OK) return error;
    return nvs_open("shahbaz_params", NVS_READWRITE, &handle_);
}

platform::StorageStatus EspNvsStorage::read_u32(const char* key, std::uint32_t& value) const noexcept
{
    if (handle_ == 0 || key == nullptr) return platform::StorageStatus::InvalidArgument;
    return status(nvs_get_u32(handle_, key, &value));
}

platform::StorageStatus EspNvsStorage::write_u32(const char* key, std::uint32_t value) noexcept
{
    if (handle_ == 0 || key == nullptr) return platform::StorageStatus::InvalidArgument;
    if (armed_.load(std::memory_order_acquire)) return platform::StorageStatus::IoError;
    return status(nvs_set_u32(handle_, key, value));
}

platform::StorageStatus EspNvsStorage::read_float(const char* key, float& value) const noexcept
{
    static_assert(sizeof(float) == sizeof(std::uint32_t), "NVS float storage requires 32-bit float");
    if (handle_ == 0 || key == nullptr) return platform::StorageStatus::InvalidArgument;

    std::size_t stored_size = 0U;
    esp_err_t error = nvs_get_blob(handle_, key, nullptr, &stored_size);
    if (error == ESP_ERR_NVS_TYPE_MISMATCH) {
        // Previous firmware stored float bit patterns through nvs_set_u32().
        std::uint32_t legacy_bits = 0U;
        error = nvs_get_u32(handle_, key, &legacy_bits);
        if (error != ESP_OK) return status(error);
        std::memcpy(&value, &legacy_bits, sizeof(value));
        return platform::StorageStatus::Ok;
    }
    if (error != ESP_OK) return status(error);
    if (stored_size != sizeof(float)) return platform::StorageStatus::InvalidArgument;

    float stored_value = 0.0F;
    error = nvs_get_blob(handle_, key, &stored_value, &stored_size);
    if (error != ESP_OK) return status(error);
    value = stored_value;
    return platform::StorageStatus::Ok;
}

platform::StorageStatus EspNvsStorage::write_float(const char* key, const float value) noexcept
{
    static_assert(sizeof(float) == sizeof(std::uint32_t), "NVS float storage requires 32-bit float");
    if (handle_ == 0 || key == nullptr) return platform::StorageStatus::InvalidArgument;
    if (armed_.load(std::memory_order_acquire)) return platform::StorageStatus::IoError;
    return status(nvs_set_blob(handle_, key, &value, sizeof(value)));
}

platform::StorageStatus EspNvsStorage::commit() noexcept
{
    if (handle_ == 0) return platform::StorageStatus::InvalidArgument;
    if (armed_.load(std::memory_order_acquire)) return platform::StorageStatus::IoError;
    return status(nvs_commit(handle_));
}

platform::StorageStatus EspNvsStorage::status(esp_err_t error) noexcept
{
    if (error == ESP_OK) return platform::StorageStatus::Ok;
    if (error == ESP_ERR_NVS_NOT_FOUND) return platform::StorageStatus::NotFound;
    if (error == ESP_ERR_NVS_NOT_ENOUGH_SPACE || error == ESP_ERR_NVS_NO_FREE_PAGES)
        return platform::StorageStatus::Full;
    if (error == ESP_ERR_INVALID_ARG || error == ESP_ERR_NVS_INVALID_NAME ||
        error == ESP_ERR_NVS_TYPE_MISMATCH)
        return platform::StorageStatus::InvalidArgument;
    return platform::StorageStatus::IoError;
}

} // namespace shahbaz::esp32s3
