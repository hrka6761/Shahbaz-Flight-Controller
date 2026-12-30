#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include <gtest/gtest.h>

#include "shahbaz/modules/wifi_link/MavlinkParser.hpp"

namespace {

struct MessageCapture final {
    std::uint32_t count{0U};
    std::uint32_t last_message_id{0U};
    std::uint8_t last_system_id{0U};
    std::uint8_t last_component_id{0U};
};

void capture_message(void* context, const mavlink_message_t& message) noexcept {
    auto* capture = static_cast<MessageCapture*>(context);
    if (capture == nullptr) {
        return;
    }
    ++capture->count;
    capture->last_message_id = message.msgid;
    capture->last_system_id = message.sysid;
    capture->last_component_id = message.compid;
}

std::uint16_t make_heartbeat(std::uint8_t system_id, std::uint8_t component_id,
                             std::uint8_t* output, std::size_t capacity) {
    mavlink_message_t message{};
    mavlink_msg_heartbeat_pack(
        system_id,
        component_id,
        &message,
        MAV_TYPE_GCS,
        MAV_AUTOPILOT_INVALID,
        0U,
        0U,
        MAV_STATE_ACTIVE);
    const auto length = mavlink_msg_to_send_buffer(output, &message);
    if (length > capacity) {
        return 0U;
    }
    return length;
}

} // namespace

TEST(MavlinkParser, ParsesFragmentedMavlink2Heartbeat) {
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> wire{};
    const auto length = make_heartbeat(255U, MAV_COMP_ID_MISSIONPLANNER,
                                       wire.data(), wire.size());
    ASSERT_GT(length, 0U);

    shahbaz::modules::wifi_link::MavlinkParser parser;
    MessageCapture capture{};

    EXPECT_EQ(parser.feed(wire.data(), 3U, capture_message, &capture), 0U);
    EXPECT_EQ(capture.count, 0U);

    EXPECT_EQ(parser.feed(wire.data() + 3U, length - 3U,
                          capture_message, &capture), 1U);
    EXPECT_EQ(capture.count, 1U);
    EXPECT_EQ(capture.last_message_id, MAVLINK_MSG_ID_HEARTBEAT);
    EXPECT_EQ(capture.last_system_id, 255U);
    EXPECT_EQ(capture.last_component_id, MAV_COMP_ID_MISSIONPLANNER);
    EXPECT_EQ(parser.stats().accepted_frames, 1U);
}

TEST(MavlinkParser, ParsesMultipleFramesFromOneDatagram) {
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> frame{};
    const auto frame_length = make_heartbeat(255U, MAV_COMP_ID_MISSIONPLANNER,
                                             frame.data(), frame.size());
    ASSERT_GT(frame_length, 0U);

    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN * 2U> datagram{};
    std::copy_n(frame.data(), frame_length, datagram.data());
    std::copy_n(frame.data(), frame_length, datagram.data() + frame_length);

    shahbaz::modules::wifi_link::MavlinkParser parser;
    MessageCapture capture{};
    EXPECT_EQ(parser.feed(datagram.data(), frame_length * 2U,
                          capture_message, &capture), 2U);
    EXPECT_EQ(capture.count, 2U);
}

TEST(MavlinkParser, RejectsCorruptChecksum) {
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> wire{};
    const auto length = make_heartbeat(255U, MAV_COMP_ID_MISSIONPLANNER,
                                       wire.data(), wire.size());
    ASSERT_GT(length, 2U);
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> valid_wire = wire;
    wire[length - 1U] ^= 0x80U;

    shahbaz::modules::wifi_link::MavlinkParser parser;
    MessageCapture capture{};
    EXPECT_EQ(parser.feed(wire.data(), length, capture_message, &capture), 0U);
    EXPECT_EQ(capture.count, 0U);
    EXPECT_EQ(parser.stats().parse_errors, 1U);

    // The official parser must resynchronize after the rejected frame and
    // must not count its successful counter reset as another parse error.
    EXPECT_EQ(parser.feed(valid_wire.data(), length, capture_message, &capture), 1U);
    EXPECT_EQ(capture.count, 1U);
    EXPECT_EQ(parser.stats().parse_errors, 1U);
}

TEST(MavlinkParser, RejectsZeroSourceSystemId) {
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> wire{};
    const auto length = make_heartbeat(0U, MAV_COMP_ID_MISSIONPLANNER,
                                       wire.data(), wire.size());
    ASSERT_GT(length, 0U);

    shahbaz::modules::wifi_link::MavlinkParser parser;
    MessageCapture capture{};
    EXPECT_EQ(parser.feed(wire.data(), length, capture_message, &capture), 0U);
    EXPECT_EQ(capture.count, 0U);
    EXPECT_EQ(parser.stats().invalid_source_ids, 1U);
}

TEST(MavlinkParser, ResetClearsPartialFrameAndStatistics) {
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> wire{};
    const auto length = make_heartbeat(255U, MAV_COMP_ID_MISSIONPLANNER,
                                       wire.data(), wire.size());
    ASSERT_GT(length, 4U);

    shahbaz::modules::wifi_link::MavlinkParser parser;
    MessageCapture capture{};
    EXPECT_EQ(parser.feed(wire.data(), 4U, capture_message, &capture), 0U);
    parser.reset();

    EXPECT_EQ(parser.feed(wire.data(), length, capture_message, &capture), 1U);
    EXPECT_EQ(capture.count, 1U);
    EXPECT_EQ(parser.stats().accepted_frames, 1U);
}
