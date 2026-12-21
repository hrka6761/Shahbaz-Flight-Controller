/**
 * @file RingBuffer.hpp
 * @brief Fixed-capacity FIFO with explicit full and overwrite behavior.
 */

#pragma once

#include <array>
#include <cstddef>

namespace shahbaz::system {

/** @brief Static FIFO; push rejects on full and push_overwrite replaces the oldest item. */
template <typename T, std::size_t Capacity>
class RingBuffer final {
    static_assert(Capacity > 0U, "RingBuffer capacity must be nonzero");

public:
    [[nodiscard]] constexpr bool empty() const noexcept { return size_ == 0U; }
    [[nodiscard]] constexpr bool full() const noexcept { return size_ == Capacity; }
    [[nodiscard]] constexpr std::size_t size() const noexcept { return size_; }
    [[nodiscard]] static constexpr std::size_t capacity() noexcept { return Capacity; }

    /** @brief Adds an item unless full; false means the buffer was unchanged. */
    [[nodiscard]] bool push(const T& value) noexcept
    {
        if (full()) {
            return false;
        }
        data_[tail_] = value;
        tail_ = next(tail_);
        ++size_;
        return true;
    }

    /** @brief Adds an item and overwrites the oldest one if the buffer is full. */
    [[nodiscard]] bool push_overwrite(const T& value) noexcept
    {
        const bool overwrote = full();
        if (overwrote) {
            data_[tail_] = value;
            tail_ = next(tail_);
            head_ = next(head_);
            return true;
        }
        return push(value);
    }

    /** @brief Removes the oldest item; false leaves output unchanged when empty. */
    [[nodiscard]] bool pop(T& value) noexcept
    {
        if (empty()) {
            return false;
        }
        value = data_[head_];
        head_ = next(head_);
        --size_;
        return true;
    }

    [[nodiscard]] const T* oldest() const noexcept { return empty() ? nullptr : &data_[head_]; }
    [[nodiscard]] const T* newest() const noexcept
    {
        return empty() ? nullptr : &data_[tail_ == 0U ? Capacity - 1U : tail_ - 1U];
    }

    void clear() noexcept
    {
        head_ = 0U;
        tail_ = 0U;
        size_ = 0U;
    }

private:
    [[nodiscard]] static constexpr std::size_t next(const std::size_t index) noexcept
    {
        return index + 1U == Capacity ? 0U : index + 1U;
    }

    std::array<T, Capacity> data_{};
    std::size_t head_{0U};
    std::size_t tail_{0U};
    std::size_t size_{0U};
};

} // namespace shahbaz::system
