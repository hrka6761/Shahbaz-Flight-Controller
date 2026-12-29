/**
 * @file rtos.hpp
 * @brief Hardware-independent RTOS synchronization and task creation contracts.
 */
#pragma once
#include <cstddef>
#include <cstdint>
namespace shahbaz::platform {
enum class RtosStatus : std::uint8_t { Ok, Timeout, InvalidArgument, ResourceError };
class Mutex {
public:
    virtual ~Mutex() = default;
    virtual void lock() noexcept = 0;
    virtual void unlock() noexcept = 0;
};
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
class BinarySemaphore {
public:
    virtual ~BinarySemaphore() = default;
    virtual RtosStatus take(std::uint32_t timeout_us) noexcept = 0;
    virtual RtosStatus give() noexcept = 0;
};
/** @brief Single-task notification counter; wait returns and clears the accumulated count. */
class TaskNotify {
public:
    virtual ~TaskNotify() = default;
    virtual RtosStatus notify() noexcept = 0;
    /**
     * @brief Nonblocking notification from interrupt context.
     *
     * The safe default fails closed. A platform backend must override this
     * with its native ISR-safe primitive before using ISR-driven scheduling.
     */
    virtual RtosStatus notify_from_isr() noexcept { return RtosStatus::ResourceError; }
    virtual RtosStatus wait(std::uint32_t timeout_us, std::uint32_t& value) noexcept = 0;
};
using TaskEntry = void (*)(void* context);
using TaskHandle = void*;
/** @brief Stack size is bytes; core_id may be -1 for no affinity or a nonnegative logical core. */
struct TaskConfig final {
    const char* name;
    std::uint32_t stack_size_bytes;
    std::uint32_t priority;
    std::int8_t core_id;
};
/** @brief RTOS task factory. On failure, handle must be set to nullptr. The caller owns context for the task lifetime. */
class Rtos {
public:
    virtual ~Rtos() = default;
    virtual RtosStatus create_task(
        TaskEntry entry, void* context, const TaskConfig& config,
        TaskHandle& handle) noexcept = 0;
};
} // namespace shahbaz::platform
