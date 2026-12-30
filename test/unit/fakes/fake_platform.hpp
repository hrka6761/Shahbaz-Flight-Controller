/**
 * @file fake_platform.hpp
 * @brief Deterministic, fixed-capacity Host implementations of platform contracts.
 */

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <mutex>

#include "shahbaz/platform/gpio.hpp"
#include "shahbaz/platform/hrt.hpp"
#include "shahbaz/platform/i2c_bus.hpp"
#include "shahbaz/platform/rtos.hpp"
#include "shahbaz/platform/storage.hpp"

namespace shahbaz::test {

/** @brief Manually advanced monotonic clock; advances saturate instead of wrapping. */
class FakeClock final {
public:
    [[nodiscard]] constexpr platform::hrt_abstime now() const noexcept { return now_us_; }

    constexpr void advance_us(const platform::hrt_abstime delta_us) noexcept
    {
        const auto max = std::numeric_limits<platform::hrt_abstime>::max();
        now_us_ = delta_us > (max - now_us_) ? max : now_us_ + delta_us;
    }

private:
    platform::hrt_abstime now_us_{0U};
};

/** @brief Host mutex used to exercise the platform LockGuard contract. */
class HostMutex final : public platform::Mutex {
public:
    void lock() noexcept override
    {
        mutex_.lock();
        locked_.store(true, std::memory_order_release);
    }
    void unlock() noexcept override
    {
        locked_.store(false, std::memory_order_release);
        mutex_.unlock();
    }
    [[nodiscard]] bool try_lock() noexcept
    {
        if (!mutex_.try_lock()) {
            return false;
        }
        locked_.store(true, std::memory_order_release);
        return true;
    }
    [[nodiscard]] bool is_locked() const noexcept { return locked_.load(std::memory_order_acquire); }

private:
    std::mutex mutex_;
    std::atomic<bool> locked_{false};
};

/** @brief Host model of the platform critical section shared with simulated ISR callbacks. */
class HostIsrCriticalSection final : public platform::IsrCriticalSection {
public:
    void enter() noexcept override { mutex_.lock(); }
    void exit() noexcept override { mutex_.unlock(); }
    void enter_from_isr() noexcept override { mutex_.lock(); }
    void exit_from_isr() noexcept override { mutex_.unlock(); }

private:
    std::mutex mutex_;
};

/** @brief Host binary semaphore with bounded waits and no heap use in its API. */
class HostBinarySemaphore final : public platform::BinarySemaphore {
public:
    explicit HostBinarySemaphore(const bool initially_available = false) noexcept
        : available_(initially_available)
    {
    }

    platform::RtosStatus take(const std::uint32_t timeout_us) noexcept override
    {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!condition_.wait_for(lock, std::chrono::microseconds(timeout_us), [this] { return available_; })) {
            return platform::RtosStatus::Timeout;
        }
        available_ = false;
        return platform::RtosStatus::Ok;
    }

    platform::RtosStatus give() noexcept override
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            available_ = true;
        }
        condition_.notify_one();
        return platform::RtosStatus::Ok;
    }

private:
    std::mutex mutex_;
    std::condition_variable condition_;
    bool available_;
};

/** @brief Counting task notification with bounded, deterministic Host waits. */
class HostTaskNotify final : public platform::TaskNotify {
public:
    platform::RtosStatus notify() noexcept override
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (pending_ == std::numeric_limits<std::uint32_t>::max())
                return platform::RtosStatus::ResourceError;
            ++pending_;
        }
        condition_.notify_one();
        return platform::RtosStatus::Ok;
    }
    platform::RtosStatus notify_from_isr() noexcept override
    {
        isr_notifications_.fetch_add(1U, std::memory_order_relaxed);
        // Host fake models delivery semantics; it is not used from a real ISR.
        return notify();
    }
    [[nodiscard]] std::uint32_t isr_notification_count() const noexcept
    {
        return isr_notifications_.load(std::memory_order_relaxed);
    }
    platform::RtosStatus wait(
        const std::uint32_t timeout_us, std::uint32_t& value) noexcept override
    {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!condition_.wait_for(lock, std::chrono::microseconds(timeout_us),
                                 [this] { return pending_ != 0U; }))
            return platform::RtosStatus::Timeout;
        value = pending_;
        pending_ = 0U;
        return platform::RtosStatus::Ok;
    }
private:
    std::atomic<std::uint32_t> isr_notifications_{0U};
    std::mutex mutex_;
    std::condition_variable condition_;
    std::uint32_t pending_{0U};
};

/** @brief Deterministic task factory; tests explicitly execute recorded entries with run(). */
class HostRtos final : public platform::Rtos {
public:
    static constexpr std::size_t kMaxTasks = 8U;
    platform::RtosStatus create_task(
        const platform::TaskEntry entry, void* const context,
        const platform::TaskConfig& config, platform::TaskHandle& handle) noexcept override
    {
        handle = nullptr;
        if (entry == nullptr || config.name == nullptr || config.name[0] == '\0' ||
            config.stack_size_bytes == 0U || config.core_id < -1)
            return platform::RtosStatus::InvalidArgument;
        for (TaskSlot& slot : tasks_) {
            if (!slot.used) {
                slot.used = true;
                slot.entry = entry;
                slot.context = context;
                slot.config = config;
                handle = &slot;
                return platform::RtosStatus::Ok;
            }
        }
        return platform::RtosStatus::ResourceError;
    }
    platform::RtosStatus run(const platform::TaskHandle handle) noexcept
    {
        if (handle == nullptr) return platform::RtosStatus::InvalidArgument;
        for (TaskSlot& slot : tasks_) {
            if (handle == &slot) {
                if (!slot.used || slot.entry == nullptr)
                    return platform::RtosStatus::InvalidArgument;
                slot.entry(slot.context);
                return platform::RtosStatus::Ok;
            }
        }
        return platform::RtosStatus::InvalidArgument;
    }
    [[nodiscard]] const platform::TaskConfig* task_config(
        const platform::TaskHandle handle) const noexcept
    {
        if (handle == nullptr) return nullptr;
        for (const TaskSlot& slot : tasks_)
            if (handle == &slot && slot.used) return &slot.config;
        return nullptr;
    }
private:
    struct TaskSlot final {
        bool used{false};
        platform::TaskEntry entry{nullptr};
        void* context{nullptr};
        platform::TaskConfig config{nullptr, 0U, 0U, -1};
    };
    std::array<TaskSlot, kMaxTasks> tasks_{};
};

/** @brief I2C fake supporting one-shot status injection and a fixed receive buffer. */
class FakeI2CBus final : public platform::I2cBus {
public:
    void set_next_status(const platform::I2cStatus status) noexcept { next_status_ = status; }
    void set_read_data(const std::uint8_t* data, const std::size_t length) noexcept
    {
        if (data == nullptr || length > read_data_.size()) {
            read_length_ = 0U;
            return;
        }
        for (std::size_t i = 0U; i < length; ++i) {
            read_data_[i] = data[i];
        }
        read_length_ = length;
    }

    platform::I2cStatus write(
        const std::uint8_t address,
        const std::uint8_t* data,
        const std::size_t length,
        const std::uint32_t timeout_us) noexcept override
    {
        (void)timeout_us;
        if (!valid(address, data, length)) {
            return platform::I2cStatus::InvalidArgument;
        }
        return consume_status();
    }

    platform::I2cStatus read(
        const std::uint8_t address,
        std::uint8_t* data,
        const std::size_t length,
        const std::uint32_t timeout_us) noexcept override
    {
        (void)timeout_us;
        if (address > 0x7FU || (length > 0U && data == nullptr)) {
            return platform::I2cStatus::InvalidArgument;
        }
        const auto status = consume_status();
        if (status != platform::I2cStatus::Ok) {
            return status;
        }
        for (std::size_t i = 0U; i < length; ++i) {
            data[i] = i < read_length_ ? read_data_[i] : 0U;
        }
        return platform::I2cStatus::Ok;
    }

    platform::I2cStatus write_read(
        const std::uint8_t address,
        const std::uint8_t* tx_data,
        const std::size_t tx_length,
        std::uint8_t* rx_data,
        const std::size_t rx_length,
        const std::uint32_t timeout_us) noexcept override
    {
        if (!valid(address, tx_data, tx_length) || (rx_length > 0U && rx_data == nullptr)) {
            return platform::I2cStatus::InvalidArgument;
        }
        const auto status = write(address, tx_data, tx_length, timeout_us);
        if (status != platform::I2cStatus::Ok) {
            return status;
        }
        return read(address, rx_data, rx_length, timeout_us);
    }

private:
    [[nodiscard]] static bool valid(
        const std::uint8_t address,
        const std::uint8_t* data,
        const std::size_t length) noexcept
    {
        return address <= 0x7FU && (length == 0U || data != nullptr);
    }

    platform::I2cStatus consume_status() noexcept
    {
        const auto result = next_status_;
        next_status_ = platform::I2cStatus::Ok;
        return result;
    }

    std::array<std::uint8_t, 32U> read_data_{};
    std::size_t read_length_{0U};
    platform::I2cStatus next_status_{platform::I2cStatus::Ok};
};

/** @brief GPIO fake with deterministic input/output state and explicit ISR triggering. */
class FakeGpio final : public platform::Gpio {
public:
    static constexpr std::size_t kPinCount = 49U;

    platform::GpioStatus configure(const std::uint8_t pin, const platform::GpioDirection direction) noexcept override
    {
        if (pin >= kPinCount) {
            return platform::GpioStatus::InvalidPin;
        }
        configured_[pin] = true;
        direction_[pin] = direction;
        return platform::GpioStatus::Ok;
    }

    platform::GpioStatus configure_output(const std::uint8_t pin) noexcept
    {
        return configure(pin, platform::GpioDirection::Output);
    }

    platform::GpioStatus configure_input(const std::uint8_t pin) noexcept
    {
        return configure(pin, platform::GpioDirection::Input);
    }

    /** @brief Drives a configured input and dispatches a matching registered edge. */
    platform::GpioStatus set_input_level(const std::uint8_t pin, const bool high) noexcept
    {
        if (pin >= kPinCount) return platform::GpioStatus::InvalidPin;
        if (!is_configured(pin) || direction_[pin] != platform::GpioDirection::Input)
            return platform::GpioStatus::InvalidState;
        const bool previous = levels_[pin];
        levels_[pin] = high;
        const bool rising = !previous && high;
        const bool falling = previous && !high;
        const bool matching_edge =
            isr_edge_[pin] == platform::GpioEdge::Any ||
            (isr_edge_[pin] == platform::GpioEdge::Rising && rising) ||
            (isr_edge_[pin] == platform::GpioEdge::Falling && falling);
        if (isr_[pin] != nullptr && previous != high && matching_edge)
            isr_[pin](isr_context_[pin]);
        return platform::GpioStatus::Ok;
    }

    platform::GpioStatus write(const std::uint8_t pin, const bool high) noexcept override
    {
        if (!is_configured(pin)) {
            return pin >= kPinCount ? platform::GpioStatus::InvalidPin : platform::GpioStatus::InvalidState;
        }
        if (direction_[pin] != platform::GpioDirection::Output) {
            return platform::GpioStatus::InvalidState;
        }
        levels_[pin] = high;
        return platform::GpioStatus::Ok;
    }

    platform::GpioStatus read(const std::uint8_t pin, bool& high) const noexcept override
    {
        if (!is_configured(pin)) {
            return pin >= kPinCount ? platform::GpioStatus::InvalidPin : platform::GpioStatus::InvalidState;
        }
        high = levels_[pin];
        return platform::GpioStatus::Ok;
    }

    platform::GpioStatus register_isr(
        const std::uint8_t pin,
        const platform::GpioEdge edge,
        const platform::GpioIsr callback,
        void* const context) noexcept override
    {
        if (pin >= kPinCount) {
            return platform::GpioStatus::InvalidPin;
        }
        if (callback == nullptr || !is_configured(pin) ||
            direction_[pin] != platform::GpioDirection::Input || isr_[pin] != nullptr) {
            return platform::GpioStatus::InvalidState;
        }
        isr_[pin] = callback;
        isr_context_[pin] = context;
        isr_edge_[pin] = edge;
        return platform::GpioStatus::Ok;
    }

    platform::GpioStatus trigger_isr(const std::uint8_t pin) noexcept
    {
        if (pin >= kPinCount) {
            return platform::GpioStatus::InvalidPin;
        }
        if (isr_[pin] == nullptr) {
            return platform::GpioStatus::InvalidState;
        }
        isr_[pin](isr_context_[pin]);
        return platform::GpioStatus::Ok;
    }

    platform::GpioStatus unregister_isr(const std::uint8_t pin) noexcept override
    {
        if (pin >= kPinCount) {
            return platform::GpioStatus::InvalidPin;
        }
        if (isr_[pin] == nullptr) {
            return platform::GpioStatus::InvalidState;
        }
        isr_[pin] = nullptr;
        isr_context_[pin] = nullptr;
        isr_edge_[pin] = platform::GpioEdge::Any;
        return platform::GpioStatus::Ok;
    }

private:
    [[nodiscard]] bool is_configured(const std::uint8_t pin) const noexcept
    {
        return pin < kPinCount && configured_[pin];
    }

    std::array<bool, kPinCount> configured_{};
    std::array<bool, kPinCount> levels_{};
    std::array<platform::GpioDirection, kPinCount> direction_{};
    std::array<platform::GpioIsr, kPinCount> isr_{};
    std::array<void*, kPinCount> isr_context_{};
    std::array<platform::GpioEdge, kPinCount> isr_edge_{};
};

/** @brief Fixed-capacity NVS fake for unsigned integers and float parameters. */
class FakeNvs final : public platform::Storage {
public:
    static constexpr std::size_t kMaxKeyLength = 24U;

    platform::StorageStatus read_u32(const char* key, std::uint32_t& value) const noexcept override
    {
        const Entry* entry = find(key);
        if (entry == nullptr) {
            return key_valid(key) ? platform::StorageStatus::NotFound : platform::StorageStatus::InvalidArgument;
        }
        if (entry->type != ValueType::U32) {
            return platform::StorageStatus::InvalidArgument;
        }
        value = entry->value.u32;
        return platform::StorageStatus::Ok;
    }

    platform::StorageStatus write_u32(const char* key, const std::uint32_t value) noexcept override
    {
        Entry* entry = get_or_create(key);
        if (entry == nullptr) {
            return key_valid(key) ? platform::StorageStatus::Full : platform::StorageStatus::InvalidArgument;
        }
        entry->type = ValueType::U32;
        entry->value.u32 = value;
        return platform::StorageStatus::Ok;
    }

    platform::StorageStatus read_float(const char* key, float& value) const noexcept override
    {
        const Entry* entry = find(key);
        if (entry == nullptr) {
            return key_valid(key) ? platform::StorageStatus::NotFound : platform::StorageStatus::InvalidArgument;
        }
        if (entry->type != ValueType::Float) {
            return platform::StorageStatus::InvalidArgument;
        }
        value = entry->value.floating;
        return platform::StorageStatus::Ok;
    }

    platform::StorageStatus write_float(const char* key, const float value) noexcept override
    {
        Entry* entry = get_or_create(key);
        if (entry == nullptr) {
            return key_valid(key) ? platform::StorageStatus::Full : platform::StorageStatus::InvalidArgument;
        }
        entry->type = ValueType::Float;
        entry->value.floating = value;
        return platform::StorageStatus::Ok;
    }

    platform::StorageStatus commit() noexcept override { return platform::StorageStatus::Ok; }

private:
    enum class ValueType : std::uint8_t { U32, Float };
    union Value {
        std::uint32_t u32;
        float floating;
        constexpr Value() : u32(0U) {}
    };
    struct Entry final {
        bool occupied{false};
        char key[kMaxKeyLength]{};
        ValueType type{ValueType::U32};
        Value value{};
    };

    [[nodiscard]] static bool key_valid(const char* key) noexcept
    {
        return key != nullptr && key[0] != '\0' && std::strlen(key) < kMaxKeyLength;
    }

    [[nodiscard]] const Entry* find(const char* key) const noexcept
    {
        if (!key_valid(key)) {
            return nullptr;
        }
        for (const Entry& entry : entries_) {
            if (entry.occupied && std::strcmp(entry.key, key) == 0) {
                return &entry;
            }
        }
        return nullptr;
    }

    Entry* get_or_create(const char* key) noexcept
    {
        if (!key_valid(key)) {
            return nullptr;
        }
        for (Entry& entry : entries_) {
            if (entry.occupied && std::strcmp(entry.key, key) == 0) {
                return &entry;
            }
        }
        for (Entry& entry : entries_) {
            if (!entry.occupied) {
                entry.occupied = true;
                const std::size_t length = std::strlen(key) + 1U;
                std::memcpy(entry.key, key, length);
                return &entry;
            }
        }
        return nullptr;
    }

    std::array<Entry, 16U> entries_{};
};

/** @brief Collection of the deterministic fakes used by Host tests. */
struct FakePlatform final {
    FakeClock clock;
    HostMutex mutex;
    HostBinarySemaphore semaphore;
    HostTaskNotify task_notify;
    HostRtos rtos;
    FakeI2CBus i2c;
    FakeGpio gpio;
    FakeNvs storage;
};

} // namespace shahbaz::test
