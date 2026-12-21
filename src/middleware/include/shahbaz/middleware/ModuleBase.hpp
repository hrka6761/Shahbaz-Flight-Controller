/** @file ModuleBase.hpp @brief Minimal explicit lifecycle for flight modules. */
#pragma once

#include <cstdint>

namespace shahbaz::middleware {

enum class ModuleStatus : std::uint8_t { Ok, InvalidState, StartFailed };

/** @brief Base lifecycle; derived modules own their resources and implement bounded start/stop. */
class ModuleBase {
public:
    virtual ~ModuleBase() = default;
    [[nodiscard]] ModuleStatus start() noexcept
    {
        if (running_) return ModuleStatus::InvalidState;
        const ModuleStatus result = on_start();
        running_ = result == ModuleStatus::Ok;
        return result;
    }
    [[nodiscard]] ModuleStatus stop() noexcept
    {
        if (!running_) return ModuleStatus::InvalidState;
        on_stop(); running_ = false; return ModuleStatus::Ok;
    }
    [[nodiscard]] bool running() const noexcept { return running_; }
    virtual void print_status() const noexcept = 0;
protected:
    virtual ModuleStatus on_start() noexcept = 0;
    virtual void on_stop() noexcept = 0;
private:
    bool running_{false};
};

} // namespace shahbaz::middleware
