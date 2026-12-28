/**
 * @file EspHrt.cpp
 * @brief ESP-IDF implementation of the monotonic high-resolution time contract.
 */
#include "shahbaz/platform/hrt.hpp"
#include "esp_timer.h"
namespace shahbaz::platform {
hrt_abstime hrt_absolute_time() noexcept
{
    const std::int64_t now_us = esp_timer_get_time();
    return now_us >= 0 ? static_cast<hrt_abstime>(now_us) : 0U;
}
} // namespace shahbaz::platform
