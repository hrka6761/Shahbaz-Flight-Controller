/**
 * @file ManualControl.hpp
 * @brief Freshness, replay and conscious-takeover gate for stick input.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "messages.hpp"

namespace shahbaz::modules::manual_control {

struct Config final {
    float deadzone{0.05F};
    float expo{0.3F};
    float slew_per_s{4.0F};
    std::uint64_t timeout_us{250000U};
    std::uint64_t link_status_timeout_us{250000U};
    std::uint64_t link_loss_latch_us{3000000U};
};

class ManualControl final {
public:
    explicit ManualControl(const Config config = {}) noexcept
        : config_(config)
    {
        last_.roll = 0.0F;
        last_.pitch = 0.0F;
        last_.yaw = 0.0F;
    }

    [[nodiscard]] bool set_config(const Config& config) noexcept
    {
        if (!std::isfinite(config.deadzone) || config.deadzone < 0.0F ||
            config.deadzone >= 0.5F || !std::isfinite(config.expo) ||
            config.expo < 0.0F || config.expo > 1.0F ||
            !std::isfinite(config.slew_per_s) || config.slew_per_s <= 0.0F ||
            config.timeout_us == 0U || config.link_status_timeout_us == 0U ||
            config.link_loss_latch_us == 0U) {
            return false;
        }
        config_ = config;
        last_ = msg::ManualControlSetpoint{};
        last_.roll = 0.0F;
        last_.pitch = 0.0F;
        last_.yaw = 0.0F;
        last_seq_ = 0U;
        last_lease_generation_ = 0U;
        last_time_ = 0U;
        awaiting_takeover_ = false;
        takeover_pending_seen_ = false;
        return true;
    }

    [[nodiscard]] bool process(
        const msg::ManualControlInput& input,
        const msg::LinkStatus& link,
        const std::uint64_t now_us,
        msg::ManualControlSetpoint& output) noexcept
    {
        output = msg::ManualControlSetpoint{};

        // LinkStatus is a periodically refreshed snapshot. A stale snapshot
        // must never authorize stick input, even if its last flags were good.
        if (!link.valid || link.timestamp == 0U ||
            link.timestamp > now_us ||
            (now_us - link.timestamp) > config_.link_status_timeout_us) {
            return false;
        }

        if (link.awaiting_takeover) {
            awaiting_takeover_ = true;
            takeover_pending_seen_ = true;
            return false;
        }

        if (!link.connected || !link.heartbeat_valid ||
            link.active_client_id == 0U) {
            if (link.comms_lost_ms * 1000ULL > config_.link_loss_latch_us) {
                awaiting_takeover_ = true;
            }
            return false;
        }

        // Bind the command to the authenticated peer that currently owns
        // the control lease. A different peer cannot reuse a valid LinkStatus.
        if (input.client_id == 0U ||
            input.client_id != link.active_client_id) {
            return false;
        }

        if (!input.valid || input.timestamp_sample == 0U ||
            input.timestamp_sample > now_us ||
            (now_us - input.timestamp_sample) > config_.timeout_us ||
            input.seq == 0U) {
            return false;
        }

        if (!std::isfinite(input.roll) || !std::isfinite(input.pitch) ||
            !std::isfinite(input.yaw) || !std::isfinite(input.throttle) ||
            input.roll < -1.0F || input.roll > 1.0F ||
            input.pitch < -1.0F || input.pitch > 1.0F ||
            input.yaw < -1.0F || input.yaw > 1.0F ||
            input.throttle < 0.0F || input.throttle > 1.0F) {
            return false;
        }

        // WifiLink increments this generation only after an explicit,
        // accepted control-lease claim. It is authoritative even if a brief
        // awaiting_takeover snapshot was coalesced before this module ran.
        const bool new_control_lease =
            link.control_lease_generation != 0U &&
            link.control_lease_generation != last_lease_generation_;
        if (new_control_lease) {
            last_lease_generation_ = link.control_lease_generation;
            last_seq_ = 0U;
            last_time_ = 0U;
            last_ = msg::ManualControlSetpoint{};
            last_.roll = 0.0F;
            last_.pitch = 0.0F;
            last_.yaw = 0.0F;
            awaiting_takeover_ = false;
            takeover_pending_seen_ = false;
        } else if (awaiting_takeover_) {
            // Compatibility fallback for Host fixtures without a lease
            // generation: require the observed pending -> accepted transition.
            if (!takeover_pending_seen_) {
                return false;
            }
            awaiting_takeover_ = false;
            takeover_pending_seen_ = false;
            last_seq_ = 0U;
            last_time_ = 0U;
            last_ = msg::ManualControlSetpoint{};
            last_.roll = 0.0F;
            last_.pitch = 0.0F;
            last_.yaw = 0.0F;
        }

        if (input.seq == 0U || input.seq <= last_seq_) {
            return false;
        }

        if (last_time_ != 0U && now_us < last_time_) {
            return false;
        }

        const float dt = last_time_ == 0U
            ? 0.02F
            : std::clamp(
                static_cast<float>(now_us - last_time_) * 1.0e-6F,
                0.0F,
                0.1F);

        const float shaped[3]{
            shape(input.roll),
            shape(input.pitch),
            shape(input.yaw)};

        float* previous[3]{
            &last_.roll,
            &last_.pitch,
            &last_.yaw};

        for (std::size_t axis = 0U; axis < 3U; ++axis) {
            const float max_delta = config_.slew_per_s * dt;
            *previous[axis] = std::clamp(
                shaped[axis],
                *previous[axis] - max_delta,
                *previous[axis] + max_delta);
        }

        last_.timestamp = now_us;
        last_.timestamp_sample = input.timestamp_sample;
        last_.roll = *previous[0];
        last_.pitch = *previous[1];
        last_.yaw = *previous[2];
        last_.throttle = input.throttle;
        last_.seq = input.seq;
        last_.valid = true;

        last_seq_ = input.seq;
        last_time_ = now_us;
        output = last_;
        return true;
    }

    [[nodiscard]] bool awaiting_takeover() const noexcept
    {
        return awaiting_takeover_;
    }

private:
    [[nodiscard]] float shape(const float value) const noexcept
    {
        const float magnitude = std::fabs(value);
        if (magnitude <= config_.deadzone) {
            return 0.0F;
        }

        const float normalized = std::clamp(
            (magnitude - config_.deadzone) / (1.0F - config_.deadzone),
            0.0F,
            1.0F);
        const float curved =
            (1.0F - config_.expo) * normalized +
            config_.expo * normalized * normalized * normalized;
        return std::copysign(curved, value);
    }

    Config config_{};
    msg::ManualControlSetpoint last_{};
    std::uint32_t last_seq_{0U};
    std::uint32_t last_lease_generation_{0U};
    std::uint64_t last_time_{0U};
    bool awaiting_takeover_{false};
    bool takeover_pending_seen_{false};
};

} // namespace shahbaz::modules::manual_control
