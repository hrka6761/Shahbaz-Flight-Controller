#include "EspRandom.hpp"
#include "esp_random.h"

namespace shahbaz::platform {
bool EspRandomSource::fill(
    std::uint8_t* output, const std::size_t length) noexcept
{
    if (output == nullptr || length == 0U) return false;
    esp_fill_random(output, length);
    return true;
}
} // namespace shahbaz::platform
