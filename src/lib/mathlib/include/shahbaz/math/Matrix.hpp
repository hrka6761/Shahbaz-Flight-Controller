/**
 * @file Matrix.hpp
 * @brief Fixed-size row-major float matrices for deterministic flight math.
 */

#pragma once

#include <array>
#include <cstddef>

#include "shahbaz/math/Vector.hpp"

namespace shahbaz::math {

/** @brief Fixed-size row-major matrix; storage is inline and never heap-allocated. */
template <typename T, std::size_t Rows, std::size_t Cols>
class Matrix {
public:
    constexpr Matrix() noexcept = default;
    constexpr Matrix(const std::array<T, Rows * Cols>& values) noexcept : values_(values) {}

    [[nodiscard]] constexpr T& operator()(const std::size_t row, const std::size_t col) noexcept
    {
        return values_[row * Cols + col];
    }
    [[nodiscard]] constexpr const T& operator()(const std::size_t row, const std::size_t col) const noexcept
    {
        return values_[row * Cols + col];
    }
    [[nodiscard]] constexpr const std::array<T, Rows * Cols>& data() const noexcept { return values_; }

    [[nodiscard]] static constexpr Matrix identity() noexcept
    {
        static_assert(Rows == Cols, "Identity is only defined for square matrices");
        Matrix result{};
        for (std::size_t i = 0U; i < Rows; ++i) {
            result(i, i) = static_cast<T>(1);
        }
        return result;
    }

    template <std::size_t OtherCols>
    [[nodiscard]] constexpr Matrix<T, Rows, OtherCols> operator*(
        const Matrix<T, Cols, OtherCols>& rhs) const noexcept
    {
        Matrix<T, Rows, OtherCols> result{};
        for (std::size_t row = 0U; row < Rows; ++row) {
            for (std::size_t col = 0U; col < OtherCols; ++col) {
                T sum{};
                for (std::size_t inner = 0U; inner < Cols; ++inner) {
                    sum += (*this)(row, inner) * rhs(inner, col);
                }
                result(row, col) = sum;
            }
        }
        return result;
    }

private:
    std::array<T, Rows * Cols> values_{};
};

template <typename T, std::size_t N>
using SquareMatrix = Matrix<T, N, N>;
using Matrix3f = Matrix<float, 3U, 3U>;

[[nodiscard]] constexpr inline Vector3f operator*(const Matrix3f& matrix, const Vector3f& vector) noexcept
{
    return {
        matrix(0U, 0U) * vector.x + matrix(0U, 1U) * vector.y + matrix(0U, 2U) * vector.z,
        matrix(1U, 0U) * vector.x + matrix(1U, 1U) * vector.y + matrix(1U, 2U) * vector.z,
        matrix(2U, 0U) * vector.x + matrix(2U, 1U) * vector.y + matrix(2U, 2U) * vector.z,
    };
}

} // namespace shahbaz::math
