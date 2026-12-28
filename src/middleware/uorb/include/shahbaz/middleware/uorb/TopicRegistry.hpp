/**
 * @file TopicRegistry.hpp
 * @brief Fixed-capacity non-owning registry for typed uORB topics.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "shahbaz/middleware/uorb/Topic.hpp"

namespace shahbaz::middleware::uorb {

/** @brief Static registry; topics and its mutex must outlive all registry users. */
template <std::size_t Capacity>
class TopicRegistry final {
    static_assert(Capacity > 0U && Capacity <= 0xFFFFU, "Registry capacity must fit callback/slot indices");

public:
    explicit TopicRegistry(platform::Mutex& mutex) noexcept : mutex_(mutex) {}

    /** @brief Registers a topic pointer without allocation; duplicate IDs are rejected. */
    [[nodiscard]] TopicStatus register_topic(TopicBase& topic) noexcept
    {
        platform::LockGuard guard(mutex_);
        for (TopicBase* const registered : topics_) {
            if (registered != nullptr && registered->id_value() == topic.id_value()) {
                return TopicStatus::AlreadyRegistered;
            }
        }
        for (TopicBase*& registered : topics_) {
            if (registered == nullptr) {
                registered = &topic;
                ++size_;
                return TopicStatus::Ok;
            }
        }
        return TopicStatus::Full;
    }

    /** @brief Finds a topic only when both TopicId and compile-time message type match. */
    template <typename Message, std::size_t MaxCallbacks = 8U>
    [[nodiscard]] Topic<Message, MaxCallbacks>* find(const msg::TopicId topic_id) const noexcept
    {
        platform::LockGuard guard(mutex_);
        for (TopicBase* const registered : topics_) {
            if (registered != nullptr && registered->id_value() == static_cast<std::uint16_t>(topic_id)) {
                if (registered->type_tag() != topic_type_tag<Topic<Message, MaxCallbacks>>()) {
                    return nullptr;
                }
                return static_cast<Topic<Message, MaxCallbacks>*>(registered);
            }
        }
        return nullptr;
    }

    [[nodiscard]] std::size_t size() const noexcept
    {
        platform::LockGuard guard(mutex_);
        return size_;
    }

private:
    platform::Mutex& mutex_;
    std::array<TopicBase*, Capacity> topics_{};
    std::size_t size_{0U};
};

} // namespace shahbaz::middleware::uorb

