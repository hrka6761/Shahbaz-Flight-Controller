/**
 * @file MavlinkMessageMapper.hpp
 * @brief Map standard MAVLink common messages into Shahbaz internal topics.
 */
#pragma once

#include <cmath>
#include <cstdint>

#include "common/mavlink.h"
#include "messages.hpp"

namespace shahbaz::modules::wifi_link {

enum class MappingStatus : std::uint8_t {
    Accepted,
    WrongMessage,
    WrongTarget,
    InvalidPeer,
    InvalidAxis,
    InvalidParameter,
    UnsupportedCommand
};

struct MavlinkTarget final {
    std::uint8_t system_id{1U};
    std::uint8_t component_id{MAV_COMP_ID_AUTOPILOT1};
};

/**
 * @brief Stateless mapping from MAVLink common messages to internal contracts.
 *
 * Only call these functions for messages delivered by MavlinkParser from an
 * authenticated DTLS peer. The peer token must be supplied by that transport;
 * MAVLink source IDs are not treated as an authentication credential.
 */
class MavlinkMessageMapper final {
public:
    [[nodiscard]] static MappingStatus manual_control(
        const mavlink_message_t& message,
        const MavlinkTarget& target,
        const std::uint32_t authenticated_peer_id,
        const std::uint32_t extended_sequence,
        const std::uint64_t received_at_us,
        msg::ManualControlInput& output) noexcept {
        output = msg::ManualControlInput{};

        if (message.msgid != MAVLINK_MSG_ID_MANUAL_CONTROL) {
            return MappingStatus::WrongMessage;
        }
        if (authenticated_peer_id == 0U) {
            return MappingStatus::InvalidPeer;
        }

        mavlink_manual_control_t input{};
        mavlink_msg_manual_control_decode(&message, &input);

        if (input.target != target.system_id) {
            return MappingStatus::WrongTarget;
        }

        // For this multicopter, all four control axes are required. The
        // MAVLink INT16_MAX invalid sentinel and values outside the documented
        // [-1000,1000] range are rejected rather than silently neutralized.
        if (!axis_valid(input.x) || !axis_valid(input.y) ||
            !axis_valid(input.r) || input.z < 0 || input.z > 1000) {
            return MappingStatus::InvalidAxis;
        }

        output.timestamp = received_at_us;
        output.timestamp_sample = received_at_us;
        output.pitch = static_cast<float>(input.x) / 1000.0F;
        output.roll = static_cast<float>(input.y) / 1000.0F;
        output.yaw = static_cast<float>(input.r) / 1000.0F;
        output.throttle = static_cast<float>(input.z) / 1000.0F;
        output.seq = extended_sequence;
        output.client_id = authenticated_peer_id;
        output.takeover_requested = false;
        output.valid = true;
        return MappingStatus::Accepted;
    }

    [[nodiscard]] static MappingStatus command_long(
        const mavlink_message_t& message,
        const MavlinkTarget& target,
        const std::uint32_t authenticated_peer_id,
        const std::uint32_t extended_sequence,
        const std::uint64_t received_at_us,
        msg::VehicleCommand& output) noexcept {
        output = msg::VehicleCommand{};

        if (message.msgid != MAVLINK_MSG_ID_COMMAND_LONG) {
            return MappingStatus::WrongMessage;
        }
        if (authenticated_peer_id == 0U) {
            return MappingStatus::InvalidPeer;
        }

        mavlink_command_long_t input{};
        mavlink_msg_command_long_decode(&message, &input);
        if (input.target_system != target.system_id ||
            (input.target_component != 0U &&
             input.target_component != target.component_id)) {
            return MappingStatus::WrongTarget;
        }

        msg::VehicleCommandId mapped{};
        bool has_takeoff_height = false;
        float takeoff_height = msg::kInvalidFloat;

        switch (input.command) {
        case MAV_CMD_COMPONENT_ARM_DISARM:
            // Forced arm/disarm (param2 == 21196) is intentionally not exposed:
            // Commander health checks must never be bypassed by the link layer.
            if (!std::isfinite(input.param1) ||
                (input.param1 != 0.0F && input.param1 != 1.0F) ||
                !zero_or_nan(input.param2) ||
                !unused_parameters_default(input, 1U)) {
                return MappingStatus::InvalidParameter;
            }
            mapped = input.param1 == 1.0F
                ? msg::VehicleCommandId::Arm
                : msg::VehicleCommandId::Disarm;
            break;

        case MAV_CMD_NAV_TAKEOFF:
            // MAV_CMD_NAV_TAKEOFF param7 is the target altitude in metres.
            // Zero/NaN means use the FC's configured default; negative heights
            // are not meaningful for the v1 local takeoff contract.
            if (!zero_or_nan(input.param1) ||
                !zero_or_nan(input.param2) ||
                !zero_or_nan(input.param3) ||
                !zero_or_nan(input.param4) ||
                !zero_or_nan(input.param5) ||
                !zero_or_nan(input.param6)) {
                return MappingStatus::InvalidParameter;
            }
            if (!std::isnan(input.param7)) {
                if (!std::isfinite(input.param7) || input.param7 < 0.0F) {
                    return MappingStatus::InvalidParameter;
                }
                if (input.param7 > 0.0F) {
                    has_takeoff_height = true;
                    takeoff_height = input.param7;
                }
            }
            mapped = msg::VehicleCommandId::Takeoff;
            break;

        case MAV_CMD_NAV_LAND:
            if (!unused_parameters_default(input, 0U)) {
                return MappingStatus::InvalidParameter;
            }
            mapped = msg::VehicleCommandId::Land;
            break;

        case MAV_CMD_USER_1:
            // MAV_CMD_USER_1 is the standard reserved application command used
            // for explicit ownership claim/takeover; param1 must equal 1.
            if (!std::isfinite(input.param1) || input.param1 != 1.0F ||
                !unused_parameters_default(input, 1U)) {
                return MappingStatus::InvalidParameter;
            }
            mapped = msg::VehicleCommandId::TakeoverControl;
            break;

        default:
            return MappingStatus::UnsupportedCommand;
        }

        output.timestamp = received_at_us;
        output.timestamp_sample = received_at_us;
        output.command = mapped;
        if (has_takeoff_height) {
            output.param[0U] = takeoff_height;
        }
        output.source_client_id = authenticated_peer_id;
        output.sequence = extended_sequence;
        output.valid = true;
        return MappingStatus::Accepted;
    }

private:
    [[nodiscard]] static bool axis_valid(const std::int16_t value) noexcept
    {
        return value >= -1000 && value <= 1000;
    }

    [[nodiscard]] static bool zero_or_nan(const float value) noexcept
    {
        return std::isnan(value) || value == 0.0F;
    }

    [[nodiscard]] static bool unused_parameters_default(
        const mavlink_command_long_t& input,
        const std::size_t first_parameter_index) noexcept
    {
        const float parameters[7U]{
            input.param1, input.param2, input.param3, input.param4,
            input.param5, input.param6, input.param7};
        for (std::size_t index = first_parameter_index; index < 7U; ++index) {
            if (!zero_or_nan(parameters[index])) {
                return false;
            }
        }
        return true;
    }
};

} // namespace shahbaz::modules::wifi_link
