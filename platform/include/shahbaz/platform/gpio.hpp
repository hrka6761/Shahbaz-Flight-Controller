/**
 * @file gpio.hpp
 * @brief Hardware-independent GPIO and interrupt callback contract.
 */

#pragma once

#include <cstdint>

namespace shahbaz::platform {

enum class GpioStatus : std::uint8_t { Ok, InvalidPin, InvalidState, ResourceError };
enum class GpioDirection : std::uint8_t { Input, Output };
enum class GpioEdge : std::uint8_t { Rising, Falling, Any };
using GpioIsr = void (*)(void* context);

/** @brief ISR callback must be short, nonblocking and safe for the target interrupt context. */
class Gpio {
public:
    virtual ~Gpio() = default;
    virtual GpioStatus configure(std::uint8_t pin, GpioDirection direction) noexcept = 0;
    virtual GpioStatus write(std::uint8_t pin, bool high) noexcept = 0;
    virtual GpioStatus read(std::uint8_t pin, bool& high) const noexcept = 0;
    virtual GpioStatus register_isr(std::uint8_t pin, GpioEdge edge, GpioIsr callback, void* context) noexcept = 0;
    /** @brief Disables and removes a previously registered interrupt callback. */
    virtual GpioStatus unregister_isr(std::uint8_t pin) noexcept = 0;
};

} // namespace shahbaz::platform
