#include <cmath>
#include <gtest/gtest.h>

#include "shahbaz/modules/manual_control/ManualControl.hpp"

namespace {

using shahbaz::modules::manual_control::ManualControl;
using shahbaz::msg::LinkStatus;
using shahbaz::msg::ManualControlInput;
using shahbaz::msg::ManualControlSetpoint;

LinkStatus connected_link(const std::uint64_t now_us = 100U)
{
    LinkStatus link{};
    link.timestamp = now_us;
    link.timestamp_sample = now_us;
    link.active_client_id = 7U;
    link.connected = true;
    link.heartbeat_valid = true;
    link.valid = true;
    return link;
}

ManualControlInput command(
    const std::uint32_t sequence,
    const std::uint64_t sample_time,
    const float roll = 0.0F)
{
    ManualControlInput input{};
    input.timestamp_sample = sample_time;
    input.roll = roll;
    input.pitch = 0.0F;
    input.yaw = 0.0F;
    input.throttle = 0.5F;
    input.seq = sequence;
    input.client_id = 7U;
    input.valid = true;
    return input;
}

} // namespace

TEST(ManualControl, ShapesDeadzoneAndRejectsDuplicateOrStale)
{
    ManualControl control;
    LinkStatus link = connected_link();
    ManualControlInput input = command(1U, 100U, 0.01F);
    ManualControlSetpoint output{};

    ASSERT_TRUE(control.process(input, link, 110U, output));
    EXPECT_FLOAT_EQ(output.roll, 0.0F);
    EXPECT_FALSE(control.process(input, link, 120U, output));
    EXPECT_FALSE(output.valid);

    input = command(2U, 1U);
    link.timestamp = 300000U;
    EXPECT_FALSE(control.process(input, link, 300000U, output));
    EXPECT_FALSE(output.valid);
}

TEST(ManualControl, RejectsStaleOrFutureLinkSnapshots)
{
    ManualControl control;
    ManualControlInput input = command(1U, 100U);
    ManualControlSetpoint output{};

    LinkStatus stale = connected_link(100U);
    EXPECT_FALSE(control.process(input, stale, 250101U, output));
    EXPECT_FALSE(control.awaiting_takeover());

    ManualControl another;
    LinkStatus future = connected_link(200U);
    EXPECT_FALSE(another.process(input, future, 199U, output));
    EXPECT_FALSE(another.awaiting_takeover());
}

TEST(ManualControl, RejectsCommandFromNonOwnerPeer)
{
    ManualControl control;
    LinkStatus link = connected_link();
    ManualControlInput input = command(1U, 100U);
    input.client_id = 8U;
    ManualControlSetpoint output{};

    EXPECT_FALSE(control.process(input, link, 110U, output));
    EXPECT_FALSE(output.valid);
}

TEST(ManualControl, RejectsOutOfRangeAxesAndThrottle)
{
    ManualControl control;
    LinkStatus link = connected_link();
    ManualControlSetpoint output{};

    ManualControlInput input = command(1U, 100U, 1.01F);
    EXPECT_FALSE(control.process(input, link, 110U, output));

    input = command(2U, 100U);
    input.throttle = -0.01F;
    EXPECT_FALSE(control.process(input, link, 110U, output));
}

TEST(ManualControl, RequiresFreshConsciousTakeoverAfterLongLinkLoss)
{
    ManualControl control;
    ManualControlInput input = command(1U, 100U);
    LinkStatus lost{};
    lost.timestamp = 110U;
    lost.comms_lost_ms = 3100U;
    lost.awaiting_takeover = true;
    lost.valid = true;
    ManualControlSetpoint output{};

    EXPECT_FALSE(control.process(input, lost, 110U, output));
    EXPECT_TRUE(control.awaiting_takeover());

    LinkStatus good = connected_link(130U);
    good.awaiting_takeover = true;
    good.active_client_id = 0U;
    input = command(2U, 120U);
    EXPECT_FALSE(control.process(input, good, 130U, output));
    EXPECT_TRUE(control.awaiting_takeover());

    good.awaiting_takeover = false;
    good.active_client_id = 7U;
    input = command(3U, 140U);
    good.timestamp = 140U;
    EXPECT_TRUE(control.process(input, good, 140U, output));
    EXPECT_TRUE(output.valid);
    EXPECT_FALSE(control.awaiting_takeover());
}

TEST(ManualControl, FiftyNonzeroCommandsCannotBypassTakeoverLatch)
{
    ManualControl control;
    ManualControlInput input{};
    LinkStatus lost{};
    lost.timestamp = 100U;
    lost.comms_lost_ms = 3101U;
    lost.awaiting_takeover = true;
    lost.valid = true;
    ManualControlSetpoint output{};

    EXPECT_FALSE(control.process(input, lost, 100U, output));
    EXPECT_TRUE(control.awaiting_takeover());

    LinkStatus good = connected_link(200U);
    good.awaiting_takeover = true;
    good.active_client_id = 0U;
    for (std::uint32_t sequence = 1U; sequence <= 50U; ++sequence) {
        input = command(sequence, 200U + sequence, 0.8F);
        EXPECT_FALSE(control.process(input, good, 200U + sequence, output));
        EXPECT_FALSE(output.valid);
        EXPECT_TRUE(control.awaiting_takeover());
    }
}

TEST(ManualControl, RejectsRegressingMonotonicClock)
{
    ManualControl control;
    LinkStatus link = connected_link(100U);
    ManualControlInput input = command(1U, 100U);
    ManualControlSetpoint output{};

    ASSERT_TRUE(control.process(input, link, 110U, output));

    link.timestamp = 105U;
    input = command(2U, 105U);
    EXPECT_FALSE(control.process(input, link, 105U, output));
    EXPECT_FALSE(control.awaiting_takeover());
}

TEST(ManualControl, NewOwnerStartsWithIndependentSequenceWindow)
{
    ManualControl control;
    LinkStatus link = connected_link(100U);
    ManualControlSetpoint output{};

    ManualControlInput previous_owner = command(1000U, 100U);
    ASSERT_TRUE(control.process(previous_owner, link, 110U, output));

    LinkStatus lost{};
    lost.timestamp = 120U;
    lost.comms_lost_ms = 3101U;
    lost.awaiting_takeover = true;
    lost.valid = true;
    EXPECT_FALSE(control.process(previous_owner, lost, 120U, output));

    LinkStatus new_owner = connected_link(130U);
    new_owner.active_client_id = 9U;
    ManualControlInput first_new_command = command(1U, 140U);
    first_new_command.client_id = 9U;

    EXPECT_TRUE(control.process(first_new_command, new_owner, 140U, output));
    EXPECT_TRUE(output.valid);
    EXPECT_EQ(output.seq, 1U);
}

TEST(ManualControl, FirstNonzeroCommandStartsFromNeutralSlewState)
{
    ManualControl control;
    LinkStatus link = connected_link(100U);
    ManualControlInput input = command(1U, 100U, 1.0F);
    ManualControlSetpoint output{};

    ASSERT_TRUE(control.process(input, link, 110U, output));
    EXPECT_TRUE(output.valid);
    EXPECT_TRUE(std::isfinite(output.roll));
    EXPECT_NEAR(output.roll, 0.08F, 1.0e-6F);
}

TEST(ManualControl, LeaseGenerationResetsSequenceForSameReconnectedClient)
{
    ManualControl control;
    LinkStatus link = connected_link(100U);
    link.control_lease_generation = 1U;
    ManualControlSetpoint output{};

    ManualControlInput first = command(1000U, 100U);
    ASSERT_TRUE(control.process(first, link, 110U, output));

    // The peer ID is intentionally unchanged. The lease generation, not the
    // client ID, identifies a new authenticated session/control lease.
    link.timestamp = 130U;
    link.control_lease_generation = 2U;
    ManualControlInput reconnected = command(1U, 130U);
    ASSERT_TRUE(control.process(reconnected, link, 140U, output));
    EXPECT_EQ(output.seq, 1U);
    EXPECT_TRUE(output.valid);
}
