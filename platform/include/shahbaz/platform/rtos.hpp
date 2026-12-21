/**
 * @file rtos.hpp
 * @brief Hardware-independent RTOS synchronization and task creation contracts.
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace shahbaz::platform {

/** @brief Basic non-exception status shared by platform synchronization APIs. */
enum class RtosStatus : std::uint8_t { Ok, Timeout, InvalidArgument, ResourceError };

/** @brief Mutex interface; implementations must define their task/ISR restrictions. */
class Mutex {
public:
    virtual ~Mutex() = default;
    virtual void lock() noexcept = 0;
    virtual void unlock() noexcept = 0;
};

/** @brief Scoped mutex ownership. The referenced mutex must outlive the guard. */
class LockGuard final {
public:
    explicit LockGuard(Mutex& mutex) noexcept : mutex_(mutex) { mutex_.lock(); }
    ~LockGuard() { mutex_.unlock(); }

    LockGuard(const LockGuard&) = delete;
    LockGuard& operator=(const LockGuard&) = delete;
    LockGuard(LockGuard&&) = delete;
    LockGuard& operator=(LockGuard&&) = delete;

private:
    Mutex& mutex_;
};

/** @brief Binary semaphore contract; timeout is measured in microseconds. */
class BinarySemaphore {
public:
    virtual ~BinarySemaphore() = default;
    virtual RtosStatus take(std::uint32_t timeout_us) noexcept = 0;
    virtual RtosStatus give() noexcept = 0;
};

/** @brief Task notification contract for a single receiving task. */
class TaskNotify {
public:
    virtual ~TaskNotify() = default;
    virtual RtosStatus notify() noexcept = 0;
    virtual RtosStatus wait(std::uint32_t timeout_us, std::uint32_t& value) noexcept = 0;
};

using TaskEntry = void (*)(void* context);
using TaskHandle = void*;

/** @brief Stack size is bytes; core_id is platform-neutral and may be -1 for no affinity. */
struct TaskConfig final {
    const char* name;
    std::uint32_t stack_size_bytes;
    std::uint32_t priority;
    std::int8_t core_id;
};

/** @brief RTOS task factory. The caller owns task context for the task lifetime. */
class Rtos {
public:
    virtual ~Rtos() = default;
    virtual RtosStatus create_task(
        TaskEntry entry,
        void* context,
        const TaskConfig& config,
        TaskHandle& handle) noexcept = 0;
};

} // namespace shahbaz::platform
