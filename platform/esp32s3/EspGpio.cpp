#include "EspGpio.hpp"

#include "shahbaz/board_config.hpp"

namespace shahbaz::esp32s3 {

EspGpio::~EspGpio()
{
    for (std::size_t pin = 0; pin < isr_slots_.size(); ++pin)
        if (isr_slots_[pin].registered)
            (void)gpio_isr_handler_remove(static_cast<gpio_num_t>(pin));
}

bool EspGpio::supported(std::uint8_t pin) noexcept
{
    return pin == board::Pins::kLedGreen || pin == board::Pins::kLedRed ||
           pin == board::Pins::kImuInterrupt || pin == board::Pins::kVl53l0xXshut;
}

platform::GpioStatus EspGpio::configure(std::uint8_t pin, platform::GpioDirection direction) noexcept
{
    if (!supported(pin)) return platform::GpioStatus::InvalidPin;
    if ((pin == board::Pins::kImuInterrupt && direction != platform::GpioDirection::Input) ||
        (pin != board::Pins::kImuInterrupt && direction != platform::GpioDirection::Output))
        return platform::GpioStatus::InvalidState;
    if (isr_slots_[pin].registered) return platform::GpioStatus::InvalidState;
    const auto gpio = static_cast<gpio_num_t>(pin);
    if (direction == platform::GpioDirection::Output && gpio_set_level(gpio, 0) != ESP_OK)
        return platform::GpioStatus::ResourceError;
    gpio_config_t config{};
    config.pin_bit_mask = 1ULL << pin;
    config.mode = direction == platform::GpioDirection::Output ? GPIO_MODE_OUTPUT : GPIO_MODE_INPUT;
    config.pull_up_en = GPIO_PULLUP_DISABLE;
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_DISABLE;
    if (gpio_config(&config) != ESP_OK) return platform::GpioStatus::ResourceError;
    directions_[pin] = direction;
    configured_[pin] = true;
    return platform::GpioStatus::Ok;
}

platform::GpioStatus EspGpio::write(std::uint8_t pin, bool high) noexcept
{
    if (!supported(pin)) return platform::GpioStatus::InvalidPin;
    if (!configured_[pin] || directions_[pin] != platform::GpioDirection::Output)
        return platform::GpioStatus::InvalidState;
    return gpio_set_level(static_cast<gpio_num_t>(pin), high ? 1 : 0) == ESP_OK
               ? platform::GpioStatus::Ok : platform::GpioStatus::ResourceError;
}

platform::GpioStatus EspGpio::read(std::uint8_t pin, bool& high) const noexcept
{
    if (!supported(pin)) return platform::GpioStatus::InvalidPin;
    if (!configured_[pin]) return platform::GpioStatus::InvalidState;
    high = gpio_get_level(static_cast<gpio_num_t>(pin)) != 0;
    return platform::GpioStatus::Ok;
}

platform::GpioStatus EspGpio::register_isr(std::uint8_t pin, platform::GpioEdge edge,
                                            platform::GpioIsr callback, void* context) noexcept
{
    if (!supported(pin)) return platform::GpioStatus::InvalidPin;
    if (callback == nullptr || !configured_[pin] ||
        directions_[pin] != platform::GpioDirection::Input || isr_slots_[pin].registered)
        return platform::GpioStatus::InvalidState;
    gpio_int_type_t type = GPIO_INTR_ANYEDGE;
    if (edge == platform::GpioEdge::Rising) type = GPIO_INTR_POSEDGE;
    if (edge == platform::GpioEdge::Falling) type = GPIO_INTR_NEGEDGE;
    const esp_err_t service = gpio_install_isr_service(0);
    if (service != ESP_OK && service != ESP_ERR_INVALID_STATE)
        return platform::GpioStatus::ResourceError;
    const auto gpio = static_cast<gpio_num_t>(pin);
    if (gpio_set_intr_type(gpio, type) != ESP_OK) return platform::GpioStatus::ResourceError;
    auto& slot = isr_slots_[pin];
    slot.callback = callback;
    slot.context = context;
    if (gpio_isr_handler_add(gpio, &dispatch, &slot) != ESP_OK) {
        slot = {};
        (void)gpio_set_intr_type(gpio, GPIO_INTR_DISABLE);
        return platform::GpioStatus::ResourceError;
    }
    slot.registered = true;
    return platform::GpioStatus::Ok;
}

platform::GpioStatus EspGpio::unregister_isr(std::uint8_t pin) noexcept
{
    if (!supported(pin)) return platform::GpioStatus::InvalidPin;
    auto& slot = isr_slots_[pin];
    if (!slot.registered) return platform::GpioStatus::InvalidState;

    const auto gpio = static_cast<gpio_num_t>(pin);
    if (gpio_set_intr_type(gpio, GPIO_INTR_DISABLE) != ESP_OK)
        return platform::GpioStatus::ResourceError;
    if (gpio_isr_handler_remove(gpio) != ESP_OK)
        return platform::GpioStatus::ResourceError;
    slot = {};
    return platform::GpioStatus::Ok;
}

void IRAM_ATTR EspGpio::dispatch(void* argument)
{
    auto* slot = static_cast<IsrSlot*>(argument);
    if (slot->callback != nullptr) slot->callback(slot->context);
}

} // namespace shahbaz::esp32s3
