/**
 * @file hrt.hpp
 * @brief Monotonic high-resolution time contract, expressed in microseconds.
 */

#pragma once

#include <cstdint>

#ifdef ESP_PLATFORM
#include "esp_timer.h"
#else
#include <chrono>
#endif

namespace shahbaz::platform {

using hrt_abstime = std::uint64_t;

/** @brief Returns monotonic time since an unspecified steady-clock epoch, in us. */
[[nodiscard]] inline hrt_abstime hrt_absolute_time() noexcept
{
#ifdef ESP_PLATFORM
    return static_cast<hrt_abstime>(esp_timer_get_time());
#else
    using Microseconds = std::chrono::microseconds;
    return static_cast<hrt_abstime>(
        std::chrono::duration_cast<Microseconds>(std::chrono::steady_clock::now().time_since_epoch())
            .count());
#endif
}

/** @brief Returns elapsed microseconds, or zero if now precedes the sample time. */
[[nodiscard]] constexpr hrt_abstime hrt_elapsed_time(
    const hrt_abstime timestamp_us,
    const hrt_abstime now_us) noexcept
{
    return now_us >= timestamp_us ? now_us - timestamp_us : 0U;
}

/** @brief Convenience overload that samples the monotonic clock once. */
[[nodiscard]] inline hrt_abstime hrt_elapsed_time(const hrt_abstime timestamp_us) noexcept
{
    return hrt_elapsed_time(timestamp_us, hrt_absolute_time());
}

} // namespace shahbaz::platform
