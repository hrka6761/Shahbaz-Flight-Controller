#pragma once

#include <array>
#include <cstdint>

#include "esp_attr.h"
#include "driver/gpio.h"
#include "shahbaz/platform/gpio.hpp"

namespace shahbaz::esp32s3 {

/** Board GPIO backend for LEDs, IMU interrupt and optional range shutdown. */
class EspGpio final : public platform::Gpio {
public:
    EspGpio() = default;
    ~EspGpio() override;
    EspGpio(const EspGpio&) = delete;
    EspGpio& operator=(const EspGpio&) = delete;

    platform::GpioStatus configure(std::uint8_t pin, platform::GpioDirection direction) noexcept override;
    platform::GpioStatus write(std::uint8_t pin, bool high) noexcept override;
    platform::GpioStatus read(std::uint8_t pin, bool& high) const noexcept override;
    platform::GpioStatus register_isr(std::uint8_t pin, platform::GpioEdge edge,
                                      platform::GpioIsr callback, void* context) noexcept override;
    platform::GpioStatus unregister_isr(std::uint8_t pin) noexcept override;

private:
    struct IsrSlot { platform::GpioIsr callback{nullptr}; void* context{nullptr}; bool registered{false}; };
    static void IRAM_ATTR dispatch(void* argument);
    static constexpr std::size_t kPinSlots = 49;
    static bool supported(std::uint8_t pin) noexcept;
    std::array<platform::GpioDirection, kPinSlots> directions_{};
    std::array<bool, kPinSlots> configured_{};
    std::array<IsrSlot, kPinSlots> isr_slots_{};
};

} // namespace shahbaz::esp32s3
