/**
 * @file EspRtos.cpp
 * @brief FreeRTOS synchronization and task creation backend.
 */
#include "EspRtos.hpp"

#include <limits>

namespace shahbaz::esp32s3 {

void EspIsrCriticalSection::enter() noexcept
{
    portENTER_CRITICAL(&mux_);
}

void EspIsrCriticalSection::exit() noexcept
{
    portEXIT_CRITICAL(&mux_);
}

void EspIsrCriticalSection::enter_from_isr() noexcept
{
    portENTER_CRITICAL_ISR(&mux_);
}

void EspIsrCriticalSection::exit_from_isr() noexcept
{
    portEXIT_CRITICAL_ISR(&mux_);
}

namespace {

[[nodiscard]] TickType_t timeout_ticks(const std::uint32_t timeout_us) noexcept
{
    if (timeout_us == std::numeric_limits<std::uint32_t>::max()) {
        return portMAX_DELAY;
    }
    const std::uint64_t milliseconds =
        (static_cast<std::uint64_t>(timeout_us) + 999U) / 1000U;
    TickType_t ticks = pdMS_TO_TICKS(milliseconds);
    if (timeout_us != 0U && ticks == 0U) {
        ticks = 1U;
    }
    return ticks;
}

} // namespace

platform::RtosStatus EspBinarySemaphore::take(
    const std::uint32_t timeout_us) noexcept
{
    if (handle_ == nullptr) {
        return platform::RtosStatus::ResourceError;
    }
    return xSemaphoreTake(handle_, timeout_ticks(timeout_us)) == pdPASS
        ? platform::RtosStatus::Ok
        : platform::RtosStatus::Timeout;
}

platform::RtosStatus EspBinarySemaphore::give() noexcept
{
    if (handle_ == nullptr) {
        return platform::RtosStatus::ResourceError;
    }
    return xSemaphoreGive(handle_) == pdPASS
        ? platform::RtosStatus::Ok
        : platform::RtosStatus::ResourceError;
}

platform::RtosStatus EspTaskNotify::notify() noexcept
{
    if (target_ == nullptr) {
        return platform::RtosStatus::ResourceError;
    }
    return xTaskNotifyGive(target_) != 0U
        ? platform::RtosStatus::Ok
        : platform::RtosStatus::ResourceError;
}

platform::RtosStatus EspTaskNotify::notify_from_isr() noexcept
{
    if (target_ == nullptr) {
        return platform::RtosStatus::ResourceError;
    }
    BaseType_t higher_priority_task_woken = pdFALSE;
    vTaskNotifyGiveFromISR(target_, &higher_priority_task_woken);
    if (higher_priority_task_woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
    return platform::RtosStatus::Ok;
}

platform::RtosStatus EspTaskNotify::wait(
    const std::uint32_t timeout_us,
    std::uint32_t& value) noexcept
{
    value = ulTaskNotifyTake(pdTRUE, timeout_ticks(timeout_us));
    return value != 0U
        ? platform::RtosStatus::Ok
        : platform::RtosStatus::Timeout;
}

platform::RtosStatus EspRtos::create_task(
    const platform::TaskEntry entry,
    void* const context,
    const platform::TaskConfig& config,
    platform::TaskHandle& handle) noexcept
{
    handle = nullptr;
    if (entry == nullptr || config.name == nullptr ||
        config.stack_size_bytes < 1024U ||
        config.priority >= static_cast<std::uint32_t>(configMAX_PRIORITIES) ||
        config.core_id < -1 ||
        (config.core_id >= 0 &&
         config.core_id >= static_cast<std::int8_t>(portNUM_PROCESSORS))) {
        return platform::RtosStatus::InvalidArgument;
    }

    TaskHandle_t task = nullptr;
    const BaseType_t core_id = config.core_id < 0
        ? tskNO_AFFINITY
        : static_cast<BaseType_t>(config.core_id);
    const BaseType_t result = xTaskCreatePinnedToCore(
        entry,
        config.name,
        static_cast<uint32_t>(config.stack_size_bytes),
        context,
        static_cast<UBaseType_t>(config.priority),
        &task,
        core_id);
    if (result != pdPASS || task == nullptr) {
        return platform::RtosStatus::ResourceError;
    }
    handle = static_cast<platform::TaskHandle>(task);
    return platform::RtosStatus::Ok;
}

} // namespace shahbaz::esp32s3
