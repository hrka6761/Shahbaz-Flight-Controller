/**
 * @file hrt.hpp
 * @brief Hardware-independent monotonic high-resolution time contract.
 */
#pragma once
#include <cstdint>
namespace shahbaz::platform {
using hrt_abstime = std::uint64_t;
[[nodiscard]] hrt_abstime hrt_absolute_time() noexcept;
[[nodiscard]] constexpr hrt_abstime hrt_elapsed_time(
    const hrt_abstime timestamp_us, const hrt_abstime now_us) noexcept
{
    return now_us >= timestamp_us ? now_us - timestamp_us : 0U;
}
[[nodiscard]] inline hrt_abstime hrt_elapsed_time(const hrt_abstime timestamp_us) noexcept
{
    return hrt_elapsed_time(timestamp_us, hrt_absolute_time());
}
} // namespace shahbaz::platform
