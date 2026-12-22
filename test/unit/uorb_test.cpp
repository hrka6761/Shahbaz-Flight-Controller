/**
 * @file uorb_test.cpp
 * @brief Publication, subscription, callback, age and concurrency tests.
 */

#include <atomic>
#include <cstdint>
#include <functional>
#include <thread>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/middleware/uorb/Topic.hpp"
#include "shahbaz/middleware/uorb/TopicRegistry.hpp"

namespace {

struct StressMessage final {
    std::uint64_t timestamp{0U};
    std::uint64_t timestamp_sample{0U};
    std::uint32_t sequence{0U};
    std::uint32_t inverse_sequence{0U};
};

struct ScheduledProbe final {
    std::atomic<std::uint32_t> calls{0U};
    void ScheduleNow() noexcept { calls.fetch_add(1U, std::memory_order_relaxed); }
};

} // namespace

TEST(UorbTopic, StartsUnpublishedThenDeliversLatestGeneration)
{
    shahbaz::test::HostMutex data_mutex;
    shahbaz::test::HostMutex callback_mutex;
    shahbaz::middleware::uorb::Topic<shahbaz::msg::ParameterUpdate> topic{
        shahbaz::msg::TopicId::ParameterUpdate, data_mutex, callback_mutex};
    shahbaz::middleware::uorb::Subscription<shahbaz::msg::ParameterUpdate> subscription{topic};

    EXPECT_FALSE(subscription.updated());
    shahbaz::msg::ParameterUpdate published{};
    published.timestamp = 110U;
    published.timestamp_sample = 100U;
    published.generation = 9U;
    published.valid = true;
    EXPECT_EQ(topic.publish(published), 1U);

    shahbaz::msg::ParameterUpdate received{};
    ASSERT_TRUE(subscription.updated());
    ASSERT_TRUE(subscription.update(received));
    EXPECT_EQ(received.generation, 9U);
    EXPECT_FALSE(subscription.updated());
}

TEST(UorbTopic, StaleCheckUsesSampleTimestampAndRejectsFutureTime)
{
    shahbaz::test::HostMutex data_mutex;
    shahbaz::test::HostMutex callback_mutex;
    shahbaz::middleware::uorb::Topic<shahbaz::msg::ParameterUpdate> topic{
        shahbaz::msg::TopicId::ParameterUpdate, data_mutex, callback_mutex};
    shahbaz::middleware::uorb::Subscription<shahbaz::msg::ParameterUpdate> subscription{topic};
    EXPECT_TRUE(subscription.is_stale(100U, 150U));

    shahbaz::msg::ParameterUpdate published{};
    published.timestamp = 120U;
    published.timestamp_sample = 100U;
    published.valid = true;
    (void)topic.publish(published);
    EXPECT_TRUE(subscription.is_stale(100U, 99U));
    EXPECT_FALSE(subscription.is_stale(100U, 200U));
    EXPECT_TRUE(subscription.is_stale(100U, 201U));
}

TEST(UorbSubscriptionInterval, DefersUntilMinimumReceiveInterval)
{
    shahbaz::test::HostMutex data_mutex;
    shahbaz::test::HostMutex callback_mutex;
    shahbaz::middleware::uorb::Topic<shahbaz::msg::ParameterUpdate> topic{
        shahbaz::msg::TopicId::ParameterUpdate, data_mutex, callback_mutex};
    shahbaz::middleware::uorb::SubscriptionInterval<shahbaz::msg::ParameterUpdate> subscription{topic, 50U};
    shahbaz::msg::ParameterUpdate message{};
    message.valid = true;
    message.generation = 1U;
    (void)topic.publish(message);

    shahbaz::msg::ParameterUpdate received{};
    EXPECT_TRUE(subscription.update(received, 100U));
    message.generation = 2U;
    (void)topic.publish(message);
    EXPECT_FALSE(subscription.update(received, 149U));
    EXPECT_TRUE(subscription.update(received, 150U));
    EXPECT_EQ(received.generation, 2U);
}

TEST(UorbRegistry, RegistersUniqueTypeAndFindsByTopicId)
{
    shahbaz::test::HostMutex registry_mutex;
    shahbaz::test::HostMutex data_mutex;
    shahbaz::test::HostMutex callback_mutex;
    shahbaz::middleware::uorb::TopicRegistry<2U> registry{registry_mutex};
    shahbaz::middleware::uorb::Topic<shahbaz::msg::ParameterUpdate> topic{
        shahbaz::msg::TopicId::ParameterUpdate, data_mutex, callback_mutex};
    EXPECT_EQ(registry.register_topic(topic), shahbaz::middleware::uorb::TopicStatus::Ok);
    EXPECT_EQ(registry.register_topic(topic), shahbaz::middleware::uorb::TopicStatus::AlreadyRegistered);
    EXPECT_EQ(registry.find<shahbaz::msg::ParameterUpdate>(shahbaz::msg::TopicId::ParameterUpdate), &topic);
    EXPECT_EQ(registry.find<shahbaz::msg::VehicleStatus>(shahbaz::msg::TopicId::ParameterUpdate), nullptr);
}

TEST(UorbCallback, SchedulesWorkItemImmediatelyAndUnregistersSafely)
{
    shahbaz::test::HostMutex data_mutex;
    shahbaz::test::HostMutex callback_mutex;
    shahbaz::middleware::uorb::Topic<shahbaz::msg::ParameterUpdate> topic{
        shahbaz::msg::TopicId::ParameterUpdate, data_mutex, callback_mutex};
    ScheduledProbe probe;
    {
        shahbaz::middleware::uorb::SubscriptionCallbackWorkItem<shahbaz::msg::ParameterUpdate, ScheduledProbe>
            callback{topic, probe};
        ASSERT_EQ(callback.status(), shahbaz::middleware::uorb::TopicStatus::Ok);
        shahbaz::msg::ParameterUpdate message{};
        (void)topic.publish(message);
        EXPECT_EQ(probe.calls.load(std::memory_order_relaxed), 1U);
    }
    shahbaz::msg::ParameterUpdate message{};
    (void)topic.publish(message);
    EXPECT_EQ(probe.calls.load(std::memory_order_relaxed), 1U);
}

TEST(UorbConcurrency, OneProducerAndMultipleConsumersSeeCoherent100kPublications)
{
    shahbaz::test::HostMutex data_mutex;
    shahbaz::test::HostMutex callback_mutex;
    shahbaz::middleware::uorb::Topic<StressMessage> topic{
        shahbaz::msg::TopicId::VehicleStatus, data_mutex, callback_mutex};
    shahbaz::middleware::uorb::Subscription<StressMessage> first{topic};
    shahbaz::middleware::uorb::Subscription<StressMessage> second{topic};
    constexpr std::uint32_t kPublicationCount = 100000U;
    std::atomic<bool> finished{false};
    std::atomic<bool> coherent{true};

    const auto consume = [&coherent, &finished](
                             shahbaz::middleware::uorb::Subscription<StressMessage>& subscription) {
        StressMessage message{};
        while (!finished.load(std::memory_order_acquire) || subscription.updated()) {
            if (subscription.update(message) && message.inverse_sequence != ~message.sequence) {
                coherent.store(false, std::memory_order_relaxed);
            }
        }
    };
    std::thread consumer_one(consume, std::ref(first));
    std::thread consumer_two(consume, std::ref(second));
    for (std::uint32_t sequence = 0U; sequence < kPublicationCount; ++sequence) {
        StressMessage message{};
        message.sequence = sequence;
        message.inverse_sequence = ~sequence;
        (void)topic.publish(message);
    }
    finished.store(true, std::memory_order_release);
    consumer_one.join();
    consumer_two.join();

    EXPECT_TRUE(coherent.load(std::memory_order_relaxed));
    EXPECT_EQ(topic.generation(), kPublicationCount);
}
