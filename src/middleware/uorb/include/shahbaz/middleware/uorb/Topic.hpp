/**
 * @file Topic.hpp
 * @brief Fixed-storage, mutex-protected uORB topic with generation and callbacks.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "messages.hpp"
#include "shahbaz/platform/rtos.hpp"

namespace shahbaz::middleware::uorb {

enum class TopicStatus : std::uint8_t {
    Ok,
    NotPublished,
    InvalidArgument,
    Full,
    AlreadyRegistered,
    NotFound,
    TypeMismatch,
    CallbackNotFound,
};

/** @brief Opaque callback token; slot generation prevents stale-token reuse. */
struct CallbackHandle final {
    std::uint16_t slot{0xFFFFU};
    std::uint16_t generation{0U};
    [[nodiscard]] constexpr bool valid() const noexcept { return slot != 0xFFFFU; }
};

using TopicCallback = void (*)(void* context) noexcept;

template <typename Message>
inline constexpr std::uint8_t kTopicTypeTag = 0U;

template <typename Message>
[[nodiscard]] constexpr const void* topic_type_tag() noexcept
{
    return &kTopicTypeTag<Message>;
}

/** @brief Non-owning registry base; each registered Topic must outlive the registry entry. */
class TopicBase {
public:
    virtual ~TopicBase() = default;
    [[nodiscard]] virtual std::uint16_t id_value() const noexcept = 0;
    [[nodiscard]] virtual const void* type_tag() const noexcept = 0;
};

/**
 * @brief One latest-value topic. Data copies are protected from C++ data races by data_mutex.
 *
 * Publish serializes callback dispatch separately from data access. A callback may read this topic,
 * but must not publish to it or modify its callback registrations, because dispatch is serialized.
 */
template <typename Message, std::size_t MaxCallbacks = 8U>
class Topic final : public TopicBase {
    static_assert(std::is_trivially_copyable<Message>::value, "uORB messages must be trivially copyable");
    static_assert(MaxCallbacks > 0U && MaxCallbacks <= 0xFFFFU, "Callback capacity must fit callback handles");

public:
    Topic(
        const msg::TopicId topic_id,
        platform::Mutex& data_mutex,
        platform::Mutex& callback_mutex) noexcept
        : topic_id_(topic_id), data_mutex_(data_mutex), callback_mutex_(callback_mutex)
    {
    }

    [[nodiscard]] std::uint16_t id_value() const noexcept override
    {
        return static_cast<std::uint16_t>(topic_id_);
    }
    [[nodiscard]] const void* type_tag() const noexcept override { return topic_type_tag<Topic<Message, MaxCallbacks>>(); }

    /** @brief Publishes one complete snapshot and invokes registered callbacks synchronously. */
    [[nodiscard]] std::uint64_t publish(const Message& message) noexcept
    {
        platform::LockGuard callback_guard(callback_mutex_);
        std::uint64_t next_generation = 0U;
        {
            platform::LockGuard data_guard(data_mutex_);
            message_ = message;
            ++generation_;
            if (generation_ == 0U) {
                ++generation_;
            }
            next_generation = generation_;
            published_ = true;
        }
        for (const CallbackSlot& slot : callbacks_) {
            if (slot.occupied && slot.callback != nullptr) {
                slot.callback(slot.context);
            }
        }
        return next_generation;
    }

    /** @brief Copies a consistent snapshot; NotPublished leaves output and generation unchanged. */
    [[nodiscard]] TopicStatus copy(Message& output, std::uint64_t& generation) const noexcept
    {
        platform::LockGuard data_guard(data_mutex_);
        if (!published_) {
            return TopicStatus::NotPublished;
        }
        output = message_;
        generation = generation_;
        return TopicStatus::Ok;
    }

    /** @brief Copies only if a newer generation exists for this subscriber. */
    [[nodiscard]] bool copy_if_updated(
        const std::uint64_t previous_generation,
        Message& output,
        std::uint64_t& generation) const noexcept
    {
        platform::LockGuard data_guard(data_mutex_);
        if (!published_ || generation_ == previous_generation) {
            return false;
        }
        output = message_;
        generation = generation_;
        return true;
    }

    [[nodiscard]] std::uint64_t generation() const noexcept
    {
        platform::LockGuard data_guard(data_mutex_);
        return generation_;
    }

    /** @brief Reports stale/unpublished data using timestamp_sample and a caller-supplied now. */
    [[nodiscard]] bool is_stale(const std::uint64_t max_age_us, const std::uint64_t now_us) const noexcept
    {
        platform::LockGuard data_guard(data_mutex_);
        if (!published_ || now_us < message_.timestamp_sample) {
            return true;
        }
        return now_us - message_.timestamp_sample > max_age_us;
    }

    /** @brief Registers a callback in fixed storage; callback/context pairs must be unique. */
    [[nodiscard]] TopicStatus subscribe(TopicCallback callback, void* context, CallbackHandle& handle) noexcept
    {
        if (callback == nullptr) {
            return TopicStatus::InvalidArgument;
        }
        platform::LockGuard callback_guard(callback_mutex_);
        for (std::size_t i = 0U; i < MaxCallbacks; ++i) {
            CallbackSlot& slot = callbacks_[i];
            if (slot.occupied && slot.callback == callback && slot.context == context) {
                return TopicStatus::AlreadyRegistered;
            }
            if (!slot.occupied) {
                slot.occupied = true;
                slot.callback = callback;
                slot.context = context;
                ++slot.generation;
                if (slot.generation == 0U) {
                    ++slot.generation;
                }
                handle = {static_cast<std::uint16_t>(i), slot.generation};
                return TopicStatus::Ok;
            }
        }
        return TopicStatus::Full;
    }

    /** @brief Removes a callback and waits for any in-flight serialized dispatch to finish. */
    [[nodiscard]] TopicStatus unsubscribe(const CallbackHandle handle) noexcept
    {
        if (!handle.valid() || handle.slot >= MaxCallbacks) {
            return TopicStatus::InvalidArgument;
        }
        platform::LockGuard callback_guard(callback_mutex_);
        CallbackSlot& slot = callbacks_[handle.slot];
        if (!slot.occupied || slot.generation != handle.generation) {
            return TopicStatus::CallbackNotFound;
        }
        slot.occupied = false;
        slot.callback = nullptr;
        slot.context = nullptr;
        return TopicStatus::Ok;
    }

private:
    struct CallbackSlot final {
        TopicCallback callback{nullptr};
        void* context{nullptr};
        std::uint16_t generation{0U};
        bool occupied{false};
    };

    msg::TopicId topic_id_;
    platform::Mutex& data_mutex_;
    platform::Mutex& callback_mutex_;
    mutable Message message_{};
    mutable std::uint64_t generation_{0U};
    mutable bool published_{false};
    CallbackSlot callbacks_[MaxCallbacks]{};
};

/** @brief A latest-value subscription tracks its own last-copied generation. */
template <typename Message>
class Subscription final {
public:
    explicit Subscription(Topic<Message>& topic) noexcept : topic_(topic) {}

    [[nodiscard]] bool updated() const noexcept { return topic_.generation() != last_generation_; }

    /** @brief Copies a new message once; false means there was no unseen publication. */
    [[nodiscard]] bool update(Message& output) noexcept
    {
        std::uint64_t generation = last_generation_;
        if (!topic_.copy_if_updated(last_generation_, output, generation)) {
            return false;
        }
        last_generation_ = generation;
        return true;
    }

    [[nodiscard]] bool is_stale(const std::uint64_t max_age_us, const std::uint64_t now_us) const noexcept
    {
        return topic_.is_stale(max_age_us, now_us);
    }
    [[nodiscard]] std::uint64_t last_generation() const noexcept { return last_generation_; }

private:
    Topic<Message>& topic_;
    std::uint64_t last_generation_{0U};
};

/** @brief Subscription gate that retains unseen data until its minimum receive interval elapses. */
template <typename Message>
class SubscriptionInterval final {
public:
    SubscriptionInterval(Topic<Message>& topic, const std::uint64_t interval_us) noexcept
        : subscription_(topic), interval_us_(interval_us)
    {
    }

    [[nodiscard]] bool update(Message& output, const std::uint64_t now_us) noexcept
    {
        if (has_received_ && (now_us < last_receive_us_ || now_us - last_receive_us_ < interval_us_)) {
            return false;
        }
        if (!subscription_.update(output)) {
            return false;
        }
        last_receive_us_ = now_us;
        has_received_ = true;
        return true;
    }

private:
    Subscription<Message> subscription_;
    std::uint64_t interval_us_;
    std::uint64_t last_receive_us_{0U};
    bool has_received_{false};
};

/** @brief Registers ScheduleNow as a synchronous topic callback for an existing work item. */
template <typename Message, typename WorkItem>
class SubscriptionCallbackWorkItem final {
public:
    SubscriptionCallbackWorkItem(Topic<Message>& topic, WorkItem& work_item) noexcept
        : topic_(topic), work_item_(work_item), status_(topic_.subscribe(&schedule_callback, this, handle_))
    {
    }

    ~SubscriptionCallbackWorkItem()
    {
        if (status_ == TopicStatus::Ok) {
            (void)topic_.unsubscribe(handle_);
        }
    }

    SubscriptionCallbackWorkItem(const SubscriptionCallbackWorkItem&) = delete;
    SubscriptionCallbackWorkItem& operator=(const SubscriptionCallbackWorkItem&) = delete;
    [[nodiscard]] TopicStatus status() const noexcept { return status_; }

private:
    static void schedule_callback(void* context) noexcept
    {
        auto* self = static_cast<SubscriptionCallbackWorkItem*>(context);
        (void)self->work_item_.ScheduleNow();
    }

    Topic<Message>& topic_;
    WorkItem& work_item_;
    CallbackHandle handle_{};
    TopicStatus status_;
};

} // namespace shahbaz::middleware::uorb

