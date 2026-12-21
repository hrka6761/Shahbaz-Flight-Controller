/**
 * @file storage.hpp
 * @brief Fixed-type key/value storage contract, independent of ESP-IDF NVS.
 */

#pragma once

#include <cstdint>

namespace shahbaz::platform {

enum class StorageStatus : std::uint8_t { Ok, NotFound, InvalidArgument, Full, IoError };

/** @brief Key strings are caller-owned and must remain valid for the duration of a call. */
class Storage {
public:
    virtual ~Storage() = default;
    virtual StorageStatus read_u32(const char* key, std::uint32_t& value) const noexcept = 0;
    virtual StorageStatus write_u32(const char* key, std::uint32_t value) noexcept = 0;
    virtual StorageStatus read_float(const char* key, float& value) const noexcept = 0;
    virtual StorageStatus write_float(const char* key, float value) noexcept = 0;
    virtual StorageStatus commit() noexcept = 0;
};

} // namespace shahbaz::platform
