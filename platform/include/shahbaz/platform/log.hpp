/**
 * @file log.hpp
 * @brief Allocation-free severity-based logging sink contract.
 */

#pragma once

#include <cstdint>

namespace shahbaz::platform {

enum class LogLevel : std::uint8_t { Error, Warn, Info, Debug };

/** @brief Writes one already-formatted message; implementations bound work and output size. */
class LogSink {
public:
    virtual ~LogSink() = default;
    virtual void write(LogLevel level, const char* tag, const char* message) noexcept = 0;
};

} // namespace shahbaz::platform
