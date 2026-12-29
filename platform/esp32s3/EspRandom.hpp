#pragma once
#include "shahbaz/platform/random.hpp"

namespace shahbaz::platform {
class EspRandomSource final : public RandomSource {
public:
    bool fill(std::uint8_t* output, std::size_t length) noexcept override;
};
} // namespace shahbaz::platform
