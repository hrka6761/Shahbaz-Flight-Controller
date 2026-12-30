/**
 * @file EspRtos.hpp
 * @brief ESP-IDF FreeRTOS implementations of the platform RTOS contracts.
 */
#pragma once

#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "shahbaz/platform/rtos.hpp"

namespace shahbaz::esp32s3 {

/** @brief ESP-IDF portMUX critical section shared safely by task and ISR contexts. */
class EspIsrCriticalSection final : public platform::IsrCriticalSection {
public:
    EspIsrCriticalSection() noexcept = default;
    EspIsrCriticalSection(const EspIsrCriticalSection&) = delete;
    EspIsrCriticalSection& operator=(const EspIsrCriticalSection&) = delete;

    void enter() noexcept override;
    void exit() noexcept override;
    void enter_from_isr() noexcept override;
    void exit_from_isr() noexcept override;

private:
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
};

class EspMutex final : public platform::Mutex {
public:
    EspMutex() noexcept : handle_(xSemaphoreCreateMutex()) {}
    ~EspMutex() override
    {
        if (handle_ != nullptr) {
            vSemaphoreDelete(handle_);
            handle_ = nullptr;
        }
    }
    EspMutex(const EspMutex&) = delete;
    EspMutex& operator=(const EspMutex&) = delete;

    [[nodiscard]] bool valid() const noexcept { return handle_ != nullptr; }
    void lock() noexcept override
    {
        if (handle_ != nullptr) {
            (void)xSemaphoreTake(handle_, portMAX_DELAY);
        }
    }
    void unlock() noexcept override
    {
        if (handle_ != nullptr) {
            (void)xSemaphoreGive(handle_);
        }
    }

private:
    SemaphoreHandle_t handle_{nullptr};
};

class EspBinarySemaphore final : public platform::BinarySemaphore {
public:
    EspBinarySemaphore() noexcept : handle_(xSemaphoreCreateBinary()) {}
    ~EspBinarySemaphore() override
    {
        if (handle_ != nullptr) {
            vSemaphoreDelete(handle_);
            handle_ = nullptr;
        }
    }
    EspBinarySemaphore(const EspBinarySemaphore&) = delete;
    EspBinarySemaphore& operator=(const EspBinarySemaphore&) = delete;

    [[nodiscard]] bool valid() const noexcept { return handle_ != nullptr; }
    platform::RtosStatus take(std::uint32_t timeout_us) noexcept override;
    platform::RtosStatus give() noexcept override;

private:
    SemaphoreHandle_t handle_{nullptr};
};

class EspTaskNotify final : public platform::TaskNotify {
public:
    EspTaskNotify() = default;
    EspTaskNotify(const EspTaskNotify&) = delete;
    EspTaskNotify& operator=(const EspTaskNotify&) = delete;

    void set_target(TaskHandle_t target) noexcept { target_ = target; }
    void clear_target() noexcept { target_ = nullptr; }

    platform::RtosStatus notify() noexcept override;
    platform::RtosStatus notify_from_isr() noexcept override;
    platform::RtosStatus wait(
        std::uint32_t timeout_us, std::uint32_t& value) noexcept override;

private:
    TaskHandle_t target_{nullptr};
};

class EspRtos final : public platform::Rtos {
public:
    platform::RtosStatus create_task(
        platform::TaskEntry entry,
        void* context,
        const platform::TaskConfig& config,
        platform::TaskHandle& handle) noexcept override;
};

} // namespace shahbaz::esp32s3
