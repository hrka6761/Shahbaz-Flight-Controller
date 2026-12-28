/**
 * @file Hrt.cpp
 * @brief Host implementation of the monotonic high-resolution time contract.
 */
#include "shahbaz/platform/hrt.hpp"
#include <chrono>
namespace shahbaz::platform {
hrt_abstime hrt_absolute_time() noexcept
{
    using Microseconds = std::chrono::microseconds;
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<hrt_abstime>(
        std::chrono::duration_cast<Microseconds>(now).count());
}
} // namespace shahbaz::platform
