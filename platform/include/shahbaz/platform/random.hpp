/**
 * @file random.hpp
 * @brief Hardware-independent source of cryptographic random bytes.
 */
#pragma once
#include <cstddef>
#include <cstdint>

namespace shahbaz::platform {
class RandomSource {
public:
    virtual ~RandomSource() = default;
    virtual bool fill(std::uint8_t* output, std::size_t length) noexcept = 0;
};
} // namespace shahbaz::platform
