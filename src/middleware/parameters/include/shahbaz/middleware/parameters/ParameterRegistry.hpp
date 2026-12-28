/** @file ParameterRegistry.hpp @brief Fixed-capacity typed parameters and versioned persistence. */
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "messages.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/platform/hrt.hpp"
#include "shahbaz/platform/rtos.hpp"
#include "shahbaz/platform/storage.hpp"

namespace shahbaz::middleware::parameters {

enum class ParamStatus : std::uint8_t {
    Ok,
    NotFound,
    Duplicate,
    Full,
    InvalidArgument,
    OutOfRange,
    NotFinite,
    VersionMismatch,
    DeferredWhileArmed,
    StorageError
};

enum class ParamType : std::uint8_t { Int32, Float };

/** @brief Non-owning typed handle. It is valid while its registry lives. */
template <typename T>
class ParamHandle final {
public:
    ParamHandle() noexcept = default;

    [[nodiscard]] bool valid() const noexcept { return context_ != nullptr; }

    [[nodiscard]] ParamStatus get(T& value) const noexcept
    {
        return get_ == nullptr ? ParamStatus::InvalidArgument : get_(context_, index_, value);
    }

    [[nodiscard]] ParamStatus set(T value) const noexcept
    {
        return set_ == nullptr ? ParamStatus::InvalidArgument : set_(context_, index_, value);
    }

private:
    template <std::size_t>
    friend class ParameterRegistry;

    using Access = ParamStatus (*)(void*, std::size_t, T&) noexcept;
    using Mutate = ParamStatus (*)(void*, std::size_t, T) noexcept;

    ParamHandle(void* context, const std::size_t index, Access getter, Mutate setter) noexcept
        : context_(context), index_(index), get_(getter), set_(setter)
    {
    }

    void* context_{nullptr};
    std::size_t index_{0U};
    Access get_{nullptr};
    Mutate set_{nullptr};
};

using ParamFloat = ParamHandle<float>;
using ParamInt = ParamHandle<std::int32_t>;

/**
 * @brief Fixed-capacity typed registry with serialized updates and versioned persistence.
 *
 * The registry performs no dynamic allocation. state_mutex protects entries and flags.
 * update_mutex serializes definitions, mutations, persistence operations, and synchronous
 * ParameterUpdate publication. Both mutexes must be distinct from each other and from the
 * update topic's data and callback mutexes.
 */
template <std::size_t Capacity = 64U>
class ParameterRegistry final {
    static_assert(Capacity > 0U, "parameter capacity must be positive");
    static_assert(sizeof(float) == sizeof(std::uint32_t),
                  "parameter persistence requires 32-bit float");

    static constexpr std::size_t kNvsMaxKeyLength = 15U;
    static constexpr char kVersionKey[] = "__param_version";

    struct Entry final {
        char key[kNvsMaxKeyLength + 1U]{};
        ParamType type{ParamType::Int32};
        bool occupied{false};
        std::int32_t int_value{0};
        std::int32_t int_default{0};
        std::int32_t int_min{0};
        std::int32_t int_max{0};
        float float_value{0.0F};
        float float_default{0.0F};
        float float_min{0.0F};
        float float_max{0.0F};
    };

public:
    using Clock = platform::hrt_abstime (*)(void*) noexcept;

    ParameterRegistry(
        platform::Storage& storage,
        uorb::Topic<msg::ParameterUpdate>& update_topic,
        platform::Mutex& state_mutex,
        platform::Mutex& update_mutex,
        Clock clock,
        void* clock_context,
        std::uint32_t version) noexcept
        : storage_(storage),
          update_topic_(update_topic),
          state_mutex_(state_mutex),
          update_mutex_(update_mutex),
          clock_(clock),
          clock_context_(clock_context),
          version_(version)
    {
    }

    ParameterRegistry(const ParameterRegistry&) = delete;
    ParameterRegistry& operator=(const ParameterRegistry&) = delete;
    ParameterRegistry(ParameterRegistry&&) = delete;
    ParameterRegistry& operator=(ParameterRegistry&&) = delete;

    [[nodiscard]] ParamStatus define_int(
        const char* key,
        const std::int32_t default_value,
        const std::int32_t min_value,
        const std::int32_t max_value,
        ParamHandle<std::int32_t>& handle) noexcept
    {
        handle = {};
        if (!valid_key(key) || min_value > max_value ||
            default_value < min_value || default_value > max_value) {
            return ParamStatus::InvalidArgument;
        }

        platform::LockGuard update_guard(update_mutex_);
        platform::LockGuard state_guard(state_mutex_);

        if (key_exists(key)) {
            return ParamStatus::Duplicate;
        }

        const std::size_t index = free_index();
        if (index == Capacity) {
            return ParamStatus::Full;
        }

        Entry& entry = entries_[index];
        copy_key(entry, key);
        entry.type = ParamType::Int32;
        entry.int_value = default_value;
        entry.int_default = default_value;
        entry.int_min = min_value;
        entry.int_max = max_value;
        handle = ParamHandle<std::int32_t>{this, index, &get_int, &set_int};
        return ParamStatus::Ok;
    }

    [[nodiscard]] ParamStatus define_float(
        const char* key,
        const float default_value,
        const float min_value,
        const float max_value,
        ParamHandle<float>& handle) noexcept
    {
        handle = {};
        if (!valid_key(key) || !std::isfinite(default_value) ||
            !std::isfinite(min_value) || !std::isfinite(max_value) ||
            min_value > max_value || default_value < min_value || default_value > max_value) {
            return ParamStatus::InvalidArgument;
        }

        platform::LockGuard update_guard(update_mutex_);
        platform::LockGuard state_guard(state_mutex_);

        if (key_exists(key)) {
            return ParamStatus::Duplicate;
        }

        const std::size_t index = free_index();
        if (index == Capacity) {
            return ParamStatus::Full;
        }

        Entry& entry = entries_[index];
        copy_key(entry, key);
        entry.type = ParamType::Float;
        entry.float_value = default_value;
        entry.float_default = default_value;
        entry.float_min = min_value;
        entry.float_max = max_value;
        handle = ParamHandle<float>{this, index, &get_float, &set_float};
        return ParamStatus::Ok;
    }

    [[nodiscard]] ParamStatus set(const std::size_t index, const std::int32_t value) noexcept
    {
        platform::LockGuard update_guard(update_mutex_);
        msg::ParameterUpdate notification{};
        bool changed = false;

        {
            platform::LockGuard state_guard(state_mutex_);
            if (index >= Capacity || !entries_[index].occupied ||
                entries_[index].type != ParamType::Int32) {
                return ParamStatus::InvalidArgument;
            }

            Entry& entry = entries_[index];
            if (value < entry.int_min || value > entry.int_max) {
                return ParamStatus::OutOfRange;
            }

            if (entry.int_value != value) {
                entry.int_value = value;
                prepare_update(notification);
                changed = true;
            }
        }

        if (changed) {
            (void)update_topic_.publish(notification);
        }
        return ParamStatus::Ok;
    }

    [[nodiscard]] ParamStatus set(const std::size_t index, const float value) noexcept
    {
        if (!std::isfinite(value)) {
            return ParamStatus::NotFinite;
        }

        platform::LockGuard update_guard(update_mutex_);
        msg::ParameterUpdate notification{};
        bool changed = false;

        {
            platform::LockGuard state_guard(state_mutex_);
            if (index >= Capacity || !entries_[index].occupied ||
                entries_[index].type != ParamType::Float) {
                return ParamStatus::InvalidArgument;
            }

            Entry& entry = entries_[index];
            if (value < entry.float_min || value > entry.float_max) {
                return ParamStatus::OutOfRange;
            }

            if (entry.float_value != value) {
                entry.float_value = value;
                prepare_update(notification);
                changed = true;
            }
        }

        if (changed) {
            (void)update_topic_.publish(notification);
        }
        return ParamStatus::Ok;
    }

    [[nodiscard]] ParamStatus get(
        const std::size_t index,
        std::int32_t& value) const noexcept
    {
        platform::LockGuard state_guard(state_mutex_);
        if (index >= Capacity || !entries_[index].occupied ||
            entries_[index].type != ParamType::Int32) {
            return ParamStatus::InvalidArgument;
        }
        value = entries_[index].int_value;
        return ParamStatus::Ok;
    }

    [[nodiscard]] ParamStatus get(const std::size_t index, float& value) const noexcept
    {
        platform::LockGuard state_guard(state_mutex_);
        if (index >= Capacity || !entries_[index].occupied ||
            entries_[index].type != ParamType::Float) {
            return ParamStatus::InvalidArgument;
        }
        value = entries_[index].float_value;
        return ParamStatus::Ok;
    }

    [[nodiscard]] ParamStatus find(const char* key, ParamHandle<float>& handle) noexcept
    {
        handle = {};
        if (!valid_key(key)) {
            return ParamStatus::InvalidArgument;
        }

        platform::LockGuard state_guard(state_mutex_);
        const std::size_t index = find_index(key, ParamType::Float);
        if (index == Capacity) {
            return ParamStatus::NotFound;
        }
        handle = ParamHandle<float>{this, index, &get_float, &set_float};
        return ParamStatus::Ok;
    }

    [[nodiscard]] ParamStatus find(
        const char* key,
        ParamHandle<std::int32_t>& handle) noexcept
    {
        handle = {};
        if (!valid_key(key)) {
            return ParamStatus::InvalidArgument;
        }

        platform::LockGuard state_guard(state_mutex_);
        const std::size_t index = find_index(key, ParamType::Int32);
        if (index == Capacity) {
            return ParamStatus::NotFound;
        }
        handle = ParamHandle<std::int32_t>{this, index, &get_int, &set_int};
        return ParamStatus::Ok;
    }

    /**
     * @brief Save one consistent snapshot. A failed write/commit remains retryable.
     *
     * The update mutex prevents concurrent setters or definitions from interleaving with
     * the storage transaction. The state mutex is not held during storage I/O.
     */
    [[nodiscard]] ParamStatus save_all(const bool armed) noexcept
    {
        platform::LockGuard update_guard(update_mutex_);
        if (armed) {
            platform::LockGuard state_guard(state_mutex_);
            save_pending_ = true;
            return ParamStatus::DeferredWhileArmed;
        }

        // update_mutex_ excludes writers and definitions; concurrent get() calls are read-only.
        if (storage_.write_u32(kVersionKey, version_) != platform::StorageStatus::Ok) {
            mark_save_pending();
            return ParamStatus::StorageError;
        }

        for (const Entry& entry : entries_) {
            if (!entry.occupied) {
                continue;
            }

            const platform::StorageStatus result =
                entry.type == ParamType::Int32
                    ? storage_.write_u32(entry.key, static_cast<std::uint32_t>(entry.int_value))
                    : storage_.write_float(entry.key, entry.float_value);
            if (result != platform::StorageStatus::Ok) {
                mark_save_pending();
                return ParamStatus::StorageError;
            }
        }

        if (storage_.commit() != platform::StorageStatus::Ok) {
            mark_save_pending();
            return ParamStatus::StorageError;
        }

        {
            platform::LockGuard state_guard(state_mutex_);
            save_pending_ = false;
        }
        return ParamStatus::Ok;
    }

    [[nodiscard]] ParamStatus on_disarmed() noexcept
    {
        if (!save_pending()) {
            return ParamStatus::Ok;
        }
        return save_all(false);
    }

    [[nodiscard]] bool save_pending() const noexcept
    {
        platform::LockGuard state_guard(state_mutex_);
        return save_pending_;
    }

    /**
     * @brief Load a complete version-matched snapshot.
     *
     * Values are staged in fixed local storage and become visible together only after every
     * storage read succeeds. Missing, wrong-type, non-finite, and out-of-range values retain
     * their defaults. A missing/mismatched version applies defaults and returns VersionMismatch.
     */
    [[nodiscard]] ParamStatus load_all() noexcept
    {
        platform::LockGuard update_guard(update_mutex_);

        // Keep only staged value bits on the task stack; the update mutex keeps definitions
        // and keys stable until the full snapshot has been validated and applied.
        std::array<std::uint32_t, Capacity> staged_values{};
        for (std::size_t i = 0U; i < Capacity; ++i) {
            const Entry& entry = entries_[i];
            if (!entry.occupied) {
                continue;
            }
            if (entry.type == ParamType::Int32) {
                staged_values[i] = static_cast<std::uint32_t>(entry.int_default);
            } else {
                std::memcpy(&staged_values[i], &entry.float_default, sizeof(float));
            }
        }

        std::uint32_t stored_version = 0U;
        const platform::StorageStatus version_status =
            storage_.read_u32(kVersionKey, stored_version);
        if (version_status == platform::StorageStatus::NotFound) {
            apply_loaded_values(staged_values);
            return ParamStatus::VersionMismatch;
        }
        if (version_status != platform::StorageStatus::Ok) {
            return ParamStatus::StorageError;
        }
        if (stored_version != version_) {
            apply_loaded_values(staged_values);
            return ParamStatus::VersionMismatch;
        }

        for (std::size_t i = 0U; i < Capacity; ++i) {
            const Entry& entry = entries_[i];
            if (!entry.occupied) {
                continue;
            }

            if (entry.type == ParamType::Int32) {
                std::uint32_t stored_value = 0U;
                const platform::StorageStatus result =
                    storage_.read_u32(entry.key, stored_value);
                if (result == platform::StorageStatus::NotFound ||
                    result == platform::StorageStatus::InvalidArgument) {
                    continue;
                }
                if (result != platform::StorageStatus::Ok) {
                    return ParamStatus::StorageError;
                }

                std::int32_t decoded_value = 0;
                static_assert(sizeof(decoded_value) == sizeof(stored_value),
                              "int32 persistence requires 32-bit storage");
                std::memcpy(&decoded_value, &stored_value, sizeof(decoded_value));
                if (decoded_value >= entry.int_min && decoded_value <= entry.int_max) {
                    staged_values[i] = stored_value;
                }
            } else {
                float stored_value = 0.0F;
                const platform::StorageStatus result =
                    storage_.read_float(entry.key, stored_value);
                if (result == platform::StorageStatus::NotFound ||
                    result == platform::StorageStatus::InvalidArgument) {
                    continue;
                }
                if (result != platform::StorageStatus::Ok) {
                    return ParamStatus::StorageError;
                }

                if (std::isfinite(stored_value) &&
                    stored_value >= entry.float_min && stored_value <= entry.float_max) {
                    std::memcpy(&staged_values[i], &stored_value, sizeof(float));
                }
            }
        }

        apply_loaded_values(staged_values);
        return ParamStatus::Ok;
    }

private:
    static ParamStatus get_int(void* context, const std::size_t index, std::int32_t& value) noexcept
    {
        return static_cast<ParameterRegistry*>(context)->get(index, value);
    }

    static ParamStatus set_int(void* context, const std::size_t index, const std::int32_t value) noexcept
    {
        return static_cast<ParameterRegistry*>(context)->set(index, value);
    }

    static ParamStatus get_float(void* context, const std::size_t index, float& value) noexcept
    {
        return static_cast<ParameterRegistry*>(context)->get(index, value);
    }

    static ParamStatus set_float(void* context, const std::size_t index, const float value) noexcept
    {
        return static_cast<ParameterRegistry*>(context)->set(index, value);
    }

    [[nodiscard]] static bool valid_key(const char* key) noexcept
    {
        if (key == nullptr || key[0] == '\0' || std::strcmp(key, kVersionKey) == 0) {
            return false;
        }

        const std::size_t length = std::strlen(key);
        if (length > kNvsMaxKeyLength) {
            return false;
        }

        for (std::size_t i = 0U; i < length; ++i) {
            if (static_cast<unsigned char>(key[i]) > 0x7FU) {
                return false;
            }
        }
        return true;
    }

    [[nodiscard]] bool key_exists(const char* key) const noexcept
    {
        for (const Entry& entry : entries_) {
            if (entry.occupied && std::strcmp(entry.key, key) == 0) {
                return true;
            }
        }
        return false;
    }

    [[nodiscard]] std::size_t free_index() const noexcept
    {
        for (std::size_t i = 0U; i < Capacity; ++i) {
            if (!entries_[i].occupied) {
                return i;
            }
        }
        return Capacity;
    }

    [[nodiscard]] std::size_t find_index(const char* key, const ParamType type) const noexcept
    {
        for (std::size_t i = 0U; i < Capacity; ++i) {
            if (entries_[i].occupied && entries_[i].type == type &&
                std::strcmp(entries_[i].key, key) == 0) {
                return i;
            }
        }
        return Capacity;
    }

    static void copy_key(Entry& entry, const char* key) noexcept
    {
        const std::size_t length = std::strlen(key);
        std::memcpy(entry.key, key, length + 1U);
        entry.occupied = true;
    }

    void prepare_update(msg::ParameterUpdate& notification) noexcept
    {
        ++generation_;
        if (generation_ == 0U) {
            ++generation_;
        }
        notification.timestamp = clock_ != nullptr ? clock_(clock_context_) : 0U;
        notification.timestamp_sample = notification.timestamp;
        notification.generation = generation_;
        notification.valid = true;
    }

    void mark_save_pending() noexcept
    {
        platform::LockGuard state_guard(state_mutex_);
        save_pending_ = true;
    }

    void apply_loaded_values(const std::array<std::uint32_t, Capacity>& staged_values) noexcept
    {
        msg::ParameterUpdate notification{};
        bool changed = false;
        {
            platform::LockGuard state_guard(state_mutex_);
            for (std::size_t i = 0U; i < Capacity; ++i) {
                if (!entries_[i].occupied) {
                    continue;
                }

                Entry& current = entries_[i];
                if (current.type == ParamType::Int32) {
                    std::int32_t loaded_value = 0;
                    std::memcpy(&loaded_value, &staged_values[i], sizeof(loaded_value));
                    if (current.int_value != loaded_value) {
                        current.int_value = loaded_value;
                        changed = true;
                    }
                } else {
                    float loaded_value = 0.0F;
                    std::memcpy(&loaded_value, &staged_values[i], sizeof(loaded_value));
                    if (current.float_value != loaded_value) {
                        current.float_value = loaded_value;
                        changed = true;
                    }
                }
            }

            if (changed) {
                prepare_update(notification);
            }
        }

        if (changed) {
            (void)update_topic_.publish(notification);
        }
    }

    platform::Storage& storage_;
    uorb::Topic<msg::ParameterUpdate>& update_topic_;
    platform::Mutex& state_mutex_;
    platform::Mutex& update_mutex_;
    Clock clock_;
    void* clock_context_;
    std::uint32_t version_;
    std::uint32_t generation_{0U};
    bool save_pending_{false};
    std::array<Entry, Capacity> entries_{};
};

} // namespace shahbaz::middleware::parameters
