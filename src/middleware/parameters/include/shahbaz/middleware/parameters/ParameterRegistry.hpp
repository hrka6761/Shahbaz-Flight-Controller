/** @file ParameterRegistry.hpp @brief Fixed-capacity typed parameters and versioned persistence. */
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "messages.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/platform/hrt.hpp"
#include "shahbaz/platform/storage.hpp"

namespace shahbaz::middleware::parameters {

enum class ParamStatus : std::uint8_t { Ok, NotFound, Duplicate, Full, InvalidArgument, OutOfRange, NotFinite, VersionMismatch, DeferredWhileArmed, StorageError };
enum class ParamType : std::uint8_t { Int32, Float };

/** @brief Non-owning typed handle. It is valid while its registry lives. */
template <typename T> class ParamHandle final {
public:
    ParamHandle() noexcept = default;
    [[nodiscard]] bool valid() const noexcept { return context_ != nullptr; }
    [[nodiscard]] ParamStatus get(T& value) const noexcept { return get_ == nullptr ? ParamStatus::InvalidArgument : get_(context_, index_, value); }
    [[nodiscard]] ParamStatus set(T value) const noexcept { return set_ == nullptr ? ParamStatus::InvalidArgument : set_(context_, index_, value); }
private:
    template <std::size_t> friend class ParameterRegistry;
    using Access = ParamStatus (*)(void*, std::size_t, T&) noexcept;
    using Mutate = ParamStatus (*)(void*, std::size_t, T) noexcept;
ParamHandle(void* context, std::size_t index, Access getter, Mutate setter) noexcept : context_(context), index_(index), get_(getter), set_(setter) {}
    void* context_{nullptr};
    std::size_t index_{0U};
    Access get_{nullptr};
    Mutate set_{nullptr};
};

using ParamFloat = ParamHandle<float>;
using ParamInt = ParamHandle<std::int32_t>;

/** @brief Fixed-capacity registry; definitions and values require no heap allocation. */
template <std::size_t Capacity = 64U>
class ParameterRegistry final {
    static_assert(Capacity > 0U, "parameter capacity must be positive");
    struct Entry final {
        char key[24]{}; ParamType type{ParamType::Int32}; bool occupied{false};
        std::int32_t int_value{0}, int_default{0}, int_min{0}, int_max{0};
        float float_value{0.0F}, float_default{0.0F}, float_min{0.0F}, float_max{0.0F};
    };
public:
    using Clock = platform::hrt_abstime (*)(void*) noexcept;
    ParameterRegistry(platform::Storage& storage, uorb::Topic<msg::ParameterUpdate>& update_topic,
                      Clock clock, void* clock_context, std::uint32_t version) noexcept
        : storage_(storage), update_topic_(update_topic), clock_(clock), clock_context_(clock_context), version_(version) {}

    [[nodiscard]] ParamStatus define_int(const char* key, std::int32_t default_value, std::int32_t min_value,
                                         std::int32_t max_value, ParamHandle<std::int32_t>& handle) noexcept
    {
        if (!valid_key(key) || min_value > max_value || default_value < min_value || default_value > max_value) return ParamStatus::InvalidArgument;
        const std::size_t index = allocate(key); if (index == Capacity) return key_exists(key) ? ParamStatus::Duplicate : ParamStatus::Full;
        Entry& e = entries_[index]; e.type = ParamType::Int32; e.int_value = e.int_default = default_value; e.int_min = min_value; e.int_max = max_value;
        handle = ParamHandle<std::int32_t>{this, index, &get_int, &set_int}; return ParamStatus::Ok;
    }
    [[nodiscard]] ParamStatus define_float(const char* key, float default_value, float min_value, float max_value,
                                           ParamHandle<float>& handle) noexcept
    {
        if (!valid_key(key) || !std::isfinite(default_value) || !std::isfinite(min_value) || !std::isfinite(max_value) ||
            min_value > max_value || default_value < min_value || default_value > max_value) return ParamStatus::InvalidArgument;
        const std::size_t index = allocate(key); if (index == Capacity) return key_exists(key) ? ParamStatus::Duplicate : ParamStatus::Full;
        Entry& e = entries_[index]; e.type = ParamType::Float; e.float_value = e.float_default = default_value; e.float_min = min_value; e.float_max = max_value;
        handle = ParamHandle<float>{this, index, &get_float, &set_float}; return ParamStatus::Ok;
    }
    [[nodiscard]] ParamStatus set(std::size_t index, std::int32_t value) noexcept
    {
        if (index >= Capacity || !entries_[index].occupied || entries_[index].type != ParamType::Int32) return ParamStatus::InvalidArgument;
        Entry& e = entries_[index]; if (value < e.int_min || value > e.int_max) return ParamStatus::OutOfRange;
        if (e.int_value != value) { e.int_value = value; publish_update(); } return ParamStatus::Ok;
    }
    [[nodiscard]] ParamStatus set(std::size_t index, float value) noexcept
    {
        if (index >= Capacity || !entries_[index].occupied || entries_[index].type != ParamType::Float) return ParamStatus::InvalidArgument;
        if (!std::isfinite(value)) return ParamStatus::NotFinite;
        Entry& e = entries_[index]; if (value < e.float_min || value > e.float_max) return ParamStatus::OutOfRange;
        if (e.float_value != value) { e.float_value = value; publish_update(); } return ParamStatus::Ok;
    }
    [[nodiscard]] ParamStatus get(std::size_t index, std::int32_t& value) const noexcept
    { if (index >= Capacity || !entries_[index].occupied || entries_[index].type != ParamType::Int32) return ParamStatus::InvalidArgument; value = entries_[index].int_value; return ParamStatus::Ok; }
    [[nodiscard]] ParamStatus get(std::size_t index, float& value) const noexcept
    { if (index >= Capacity || !entries_[index].occupied || entries_[index].type != ParamType::Float) return ParamStatus::InvalidArgument; value = entries_[index].float_value; return ParamStatus::Ok; }
    [[nodiscard]] ParamStatus find(const char* key, ParamHandle<float>& handle) noexcept
    { const auto i = find_index(key, ParamType::Float); if (i == Capacity) return ParamStatus::NotFound; handle = ParamHandle<float>{this, i, &get_float, &set_float}; return ParamStatus::Ok; }
    [[nodiscard]] ParamStatus find(const char* key, ParamHandle<std::int32_t>& handle) noexcept
    { const auto i = find_index(key, ParamType::Int32); if (i == Capacity) return ParamStatus::NotFound; handle = ParamHandle<std::int32_t>{this, i, &get_int, &set_int}; return ParamStatus::Ok; }

    [[nodiscard]] ParamStatus save_all(bool armed) noexcept
    {
        if (armed) { save_pending_ = true; return ParamStatus::DeferredWhileArmed; }
        if (storage_.write_u32("__param_version", version_) != platform::StorageStatus::Ok) return ParamStatus::StorageError;
        for (const Entry& e : entries_) if (e.occupied) {
            const auto result = e.type == ParamType::Int32
                ? storage_.write_u32(e.key, static_cast<std::uint32_t>(e.int_value))
                : storage_.write_float(e.key, e.float_value);
            if (result != platform::StorageStatus::Ok) return ParamStatus::StorageError;
        }
        save_pending_ = false;
        return storage_.commit() == platform::StorageStatus::Ok ? ParamStatus::Ok : ParamStatus::StorageError;
    }
    [[nodiscard]] ParamStatus on_disarmed() noexcept { return save_pending_ ? save_all(false) : ParamStatus::Ok; }
    [[nodiscard]] bool save_pending() const noexcept { return save_pending_; }
    [[nodiscard]] ParamStatus load_all() noexcept
    {
        for (Entry& e : entries_) if (e.occupied) {
            if (e.type == ParamType::Int32) e.int_value = e.int_default; else e.float_value = e.float_default;
        }
        std::uint32_t stored_version = 0U;
        if (storage_.read_u32("__param_version", stored_version) != platform::StorageStatus::Ok || stored_version != version_) return ParamStatus::VersionMismatch;
        for (std::size_t i = 0U; i < Capacity; ++i) if (entries_[i].occupied) {
            Entry& e = entries_[i];
            if (e.type == ParamType::Int32) { std::uint32_t v = 0U; const auto s = storage_.read_u32(e.key, v); if (s == platform::StorageStatus::Ok) { const auto signed_v = static_cast<std::int32_t>(v); if (signed_v >= e.int_min && signed_v <= e.int_max) e.int_value = signed_v; } else if (s != platform::StorageStatus::NotFound) return ParamStatus::StorageError; }
            else { float v = 0.0F; const auto s = storage_.read_float(e.key, v); if (s == platform::StorageStatus::Ok) { if (std::isfinite(v) && v >= e.float_min && v <= e.float_max) e.float_value = v; } else if (s != platform::StorageStatus::NotFound) return ParamStatus::StorageError; }
        }
        return ParamStatus::Ok;
    }
private:
    static ParamStatus get_int(void* context, std::size_t i, std::int32_t& v) noexcept { return static_cast<ParameterRegistry*>(context)->get(i, v); }
    static ParamStatus set_int(void* context, std::size_t i, std::int32_t v) noexcept { return static_cast<ParameterRegistry*>(context)->set(i, v); }
    static ParamStatus get_float(void* context, std::size_t i, float& v) noexcept { return static_cast<ParameterRegistry*>(context)->get(i, v); }
    static ParamStatus set_float(void* context, std::size_t i, float v) noexcept { return static_cast<ParameterRegistry*>(context)->set(i, v); }
    [[nodiscard]] static bool valid_key(const char* key) noexcept { return key != nullptr && key[0] != '\0' && std::strlen(key) < 24U; }
    [[nodiscard]] bool key_exists(const char* key) const noexcept { for (const Entry& e : entries_) if (e.occupied && std::strcmp(e.key, key) == 0) return true; return false; }
    [[nodiscard]] std::size_t allocate(const char* key) noexcept { if (key_exists(key)) return Capacity; for (std::size_t i=0U;i<Capacity;++i) if (!entries_[i].occupied) { Entry& e=entries_[i]; std::memcpy(e.key,key,std::strlen(key)+1U); e.occupied=true; return i; } return Capacity; }
    [[nodiscard]] std::size_t find_index(const char* key, ParamType type) const noexcept { if (!valid_key(key)) return Capacity; for (std::size_t i=0U;i<Capacity;++i) if (entries_[i].occupied && entries_[i].type==type && std::strcmp(entries_[i].key,key)==0) return i; return Capacity; }
    void publish_update() noexcept { ++generation_; if (generation_ == 0U) ++generation_; msg::ParameterUpdate m{}; m.timestamp = clock_(clock_context_); m.timestamp_sample = m.timestamp; m.generation = generation_; m.valid = true; (void)update_topic_.publish(m); }
    platform::Storage& storage_; uorb::Topic<msg::ParameterUpdate>& update_topic_; Clock clock_; void* clock_context_; std::uint32_t version_; std::uint32_t generation_{0U}; bool save_pending_{false}; std::array<Entry, Capacity> entries_{};
};

} // namespace shahbaz::middleware::parameters
