/** @file ModuleParams.hpp @brief Callback-driven module parameter refresh contract. */
#pragma once

#include "shahbaz/middleware/parameters/ParameterRegistry.hpp"

namespace shahbaz::middleware::parameters {

/**
 * @brief Calls updateParams synchronously for each valid ParameterUpdate publication.
 *
 * updateParams() may read parameter handles after the registry releases its state mutex.
 * It must not mutate the registry, invoke persistence, or republish the same update topic:
 * topic callbacks are synchronous and serialized.
 */
class ModuleParams {
public:
    explicit ModuleParams(uorb::Topic<msg::ParameterUpdate>& topic) noexcept
        : topic_(topic), status_(topic_.subscribe(&on_update, this, handle_))
    {
    }

    virtual ~ModuleParams()
    {
        if (status_ == uorb::TopicStatus::Ok) {
            (void)topic_.unsubscribe(handle_);
        }
    }

    ModuleParams(const ModuleParams&) = delete;
    ModuleParams& operator=(const ModuleParams&) = delete;

    [[nodiscard]] uorb::TopicStatus subscription_status() const noexcept { return status_; }

protected:
    virtual void updateParams() noexcept = 0;

private:
    static void on_update(void* context) noexcept
    {
        auto* self = static_cast<ModuleParams*>(context);
        msg::ParameterUpdate update{};
        std::uint64_t generation = 0U;
        if (self->topic_.copy(update, generation) == uorb::TopicStatus::Ok && update.valid) {
            self->updateParams();
        }
    }

    uorb::Topic<msg::ParameterUpdate>& topic_;
    uorb::CallbackHandle handle_{};
    uorb::TopicStatus status_;
};

} // namespace shahbaz::middleware::parameters
