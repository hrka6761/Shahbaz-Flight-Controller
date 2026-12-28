#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <thread>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/middleware/parameters/ModuleParams.hpp"

namespace {

using shahbaz::middleware::parameters::ParamStatus;
using shahbaz::middleware::parameters::ParameterRegistry;
using shahbaz::platform::StorageStatus;

shahbaz::platform::hrt_abstime now(void* context) noexcept
{
    return static_cast<shahbaz::test::FakeClock*>(context)->now();
}

class RefreshProbe final : public shahbaz::middleware::parameters::ModuleParams {
public:
    using ModuleParams::ModuleParams;
    std::uint32_t updates{0U};

protected:
    void updateParams() noexcept override { ++updates; }
};

class MonotonicRefreshProbe final : public shahbaz::middleware::parameters::ModuleParams {
public:
    explicit MonotonicRefreshProbe(
        shahbaz::middleware::uorb::Topic<shahbaz::msg::ParameterUpdate>& topic) noexcept
        : ModuleParams(topic), topic_(topic)
    {
    }

    std::uint32_t updates{0U};
    bool monotonic{true};

protected:
    void updateParams() noexcept override
    {
        shahbaz::msg::ParameterUpdate update{};
        std::uint64_t topic_generation = 0U;
        if (topic_.copy(update, topic_generation) !=
                shahbaz::middleware::uorb::TopicStatus::Ok ||
            !update.valid) {
            monotonic = false;
            return;
        }

        if (updates != 0U && update.generation <= last_generation_) {
            monotonic = false;
        }
        last_generation_ = update.generation;
        ++updates;
    }

private:
    shahbaz::middleware::uorb::Topic<shahbaz::msg::ParameterUpdate>& topic_;
    std::uint32_t last_generation_{0U};
};

class CommitFailOnceStorage final : public shahbaz::platform::Storage {
public:
    explicit CommitFailOnceStorage(shahbaz::test::FakeNvs& backing) noexcept
        : backing_(backing)
    {
    }

    StorageStatus read_u32(const char* key, std::uint32_t& value) const noexcept override
    {
        return backing_.read_u32(key, value);
    }

    StorageStatus write_u32(const char* key, const std::uint32_t value) noexcept override
    {
        return backing_.write_u32(key, value);
    }

    StorageStatus read_float(const char* key, float& value) const noexcept override
    {
        return backing_.read_float(key, value);
    }

    StorageStatus write_float(const char* key, const float value) noexcept override
    {
        return backing_.write_float(key, value);
    }

    StorageStatus commit() noexcept override
    {
        if (fail_commit_) {
            fail_commit_ = false;
            return StorageStatus::IoError;
        }
        return backing_.commit();
    }

private:
    shahbaz::test::FakeNvs& backing_;
    bool fail_commit_{true};
};

class FailModeReadStorage final : public shahbaz::platform::Storage {
public:
    explicit FailModeReadStorage(shahbaz::test::FakeNvs& backing) noexcept
        : backing_(backing)
    {
    }

    StorageStatus read_u32(const char* key, std::uint32_t& value) const noexcept override
    {
        if (key != nullptr && std::strcmp(key, "MODE") == 0) {
            return StorageStatus::IoError;
        }
        return backing_.read_u32(key, value);
    }

    StorageStatus write_u32(const char* key, const std::uint32_t value) noexcept override
    {
        return backing_.write_u32(key, value);
    }

    StorageStatus read_float(const char* key, float& value) const noexcept override
    {
        return backing_.read_float(key, value);
    }

    StorageStatus write_float(const char* key, const float value) noexcept override
    {
        return backing_.write_float(key, value);
    }

    StorageStatus commit() noexcept override { return backing_.commit(); }

private:
    shahbaz::test::FakeNvs& backing_;
};

struct ParameterTestContext final {
    shahbaz::test::HostMutex topic_data;
    shahbaz::test::HostMutex topic_callbacks;
    shahbaz::test::HostMutex registry_state;
    shahbaz::test::HostMutex registry_updates;

    shahbaz::middleware::uorb::Topic<shahbaz::msg::ParameterUpdate> topic{
        shahbaz::msg::TopicId::ParameterUpdate, topic_data, topic_callbacks};

    shahbaz::test::FakeClock clock;
    shahbaz::test::FakeNvs nvs;

    ParameterRegistry<> registry{
        nvs, topic, registry_state, registry_updates, &now, &clock, 3U};
};

} // namespace

TEST(Parameters, DefaultsLookupRangeAndNanValidation)
{
    ParameterTestContext state;
    shahbaz::middleware::parameters::ParamHandle<float> gain;

    EXPECT_EQ(state.registry.define_float("RATE_P", 0.2F, 0.0F, 2.0F, gain), ParamStatus::Ok);
    float value = 0.0F;
    EXPECT_EQ(gain.get(value), ParamStatus::Ok);
    EXPECT_FLOAT_EQ(value, 0.2F);

    EXPECT_EQ(gain.set(2.1F), ParamStatus::OutOfRange);
    EXPECT_EQ(gain.set(NAN), ParamStatus::NotFinite);
    EXPECT_EQ(gain.get(value), ParamStatus::Ok);
    EXPECT_FLOAT_EQ(value, 0.2F);

    EXPECT_EQ(gain.set(0.5F), ParamStatus::Ok);
    EXPECT_EQ(state.registry.find("RATE_P", gain), ParamStatus::Ok);
    EXPECT_EQ(gain.get(value), ParamStatus::Ok);
    EXPECT_FLOAT_EQ(value, 0.5F);
}

TEST(Parameters, NvsKeyLengthAndReservedVersionKeyAreEnforced)
{
    ParameterTestContext state;
    shahbaz::middleware::parameters::ParamHandle<float> value;

    EXPECT_EQ(state.registry.define_float(
                  "__param_version", 0.0F, -1.0F, 1.0F, value),
              ParamStatus::InvalidArgument);
    EXPECT_EQ(state.registry.define_float(
                  "PARAMETER_123456", 0.0F, -1.0F, 1.0F, value),
              ParamStatus::InvalidArgument);
    EXPECT_EQ(state.registry.define_float(
                  "PARAMETER_12345", 0.0F, -1.0F, 1.0F, value),
              ParamStatus::Ok);
}

TEST(Parameters, SaveDefersWhileArmedAndLoadChecksVersion)
{
    ParameterTestContext state;
    shahbaz::middleware::parameters::ParamHandle<std::int32_t> mode;

    ASSERT_EQ(state.registry.define_int("MODE", 1, 0, 4, mode), ParamStatus::Ok);
    EXPECT_EQ(state.registry.load_all(), ParamStatus::VersionMismatch);

    std::int32_t value = 0;
    ASSERT_EQ(mode.get(value), ParamStatus::Ok);
    EXPECT_EQ(value, 1);

    EXPECT_EQ(mode.set(3), ParamStatus::Ok);
    EXPECT_EQ(state.registry.save_all(true), ParamStatus::DeferredWhileArmed);
    EXPECT_TRUE(state.registry.save_pending());
    EXPECT_EQ(state.registry.on_disarmed(), ParamStatus::Ok);
    EXPECT_FALSE(state.registry.save_pending());

    EXPECT_EQ(mode.set(0), ParamStatus::Ok);
    EXPECT_EQ(state.registry.load_all(), ParamStatus::Ok);
    ASSERT_EQ(mode.get(value), ParamStatus::Ok);
    EXPECT_EQ(value, 3);
}

TEST(Parameters, FailedCommitKeepsSavePendingAndCanRetry)
{
    shahbaz::test::HostMutex topic_data;
    shahbaz::test::HostMutex topic_callbacks;
    shahbaz::test::HostMutex registry_state;
    shahbaz::test::HostMutex registry_updates;
    shahbaz::middleware::uorb::Topic<shahbaz::msg::ParameterUpdate> topic{
        shahbaz::msg::TopicId::ParameterUpdate, topic_data, topic_callbacks};
    shahbaz::test::FakeClock clock;
    shahbaz::test::FakeNvs backing;
    CommitFailOnceStorage storage{backing};
    ParameterRegistry<> registry{
        storage, topic, registry_state, registry_updates, &now, &clock, 7U};
    shahbaz::middleware::parameters::ParamHandle<std::int32_t> mode;

    ASSERT_EQ(registry.define_int("MODE", 1, 0, 4, mode), ParamStatus::Ok);
    ASSERT_EQ(mode.set(3), ParamStatus::Ok);

    EXPECT_EQ(registry.save_all(false), ParamStatus::StorageError);
    EXPECT_TRUE(registry.save_pending());
    EXPECT_EQ(registry.on_disarmed(), ParamStatus::Ok);
    EXPECT_FALSE(registry.save_pending());

    ASSERT_EQ(mode.set(0), ParamStatus::Ok);
    EXPECT_EQ(registry.load_all(), ParamStatus::Ok);
    std::int32_t value = 0;
    ASSERT_EQ(mode.get(value), ParamStatus::Ok);
    EXPECT_EQ(value, 3);
}

TEST(Parameters, FailedLoadLeavesEveryCurrentValueUnchanged)
{
    shahbaz::test::HostMutex topic_data;
    shahbaz::test::HostMutex topic_callbacks;
    shahbaz::test::HostMutex registry_state;
    shahbaz::test::HostMutex registry_updates;
    shahbaz::middleware::uorb::Topic<shahbaz::msg::ParameterUpdate> topic{
        shahbaz::msg::TopicId::ParameterUpdate, topic_data, topic_callbacks};
    shahbaz::test::FakeClock clock;
    shahbaz::test::FakeNvs backing;

    ASSERT_EQ(backing.write_u32("__param_version", 9U), StorageStatus::Ok);
    ASSERT_EQ(backing.write_float("GAIN", 0.9F), StorageStatus::Ok);
    ASSERT_EQ(backing.write_u32("MODE", 4U), StorageStatus::Ok);

    FailModeReadStorage storage{backing};
    ParameterRegistry<> registry{
        storage, topic, registry_state, registry_updates, &now, &clock, 9U};
    shahbaz::middleware::parameters::ParamHandle<float> gain;
    shahbaz::middleware::parameters::ParamHandle<std::int32_t> mode;

    ASSERT_EQ(registry.define_float("GAIN", 0.1F, 0.0F, 1.0F, gain), ParamStatus::Ok);
    ASSERT_EQ(registry.define_int("MODE", 1, 0, 5, mode), ParamStatus::Ok);
    ASSERT_EQ(gain.set(0.2F), ParamStatus::Ok);
    ASSERT_EQ(mode.set(2), ParamStatus::Ok);

    EXPECT_EQ(registry.load_all(), ParamStatus::StorageError);

    float gain_value = 0.0F;
    std::int32_t mode_value = 0;
    ASSERT_EQ(gain.get(gain_value), ParamStatus::Ok);
    ASSERT_EQ(mode.get(mode_value), ParamStatus::Ok);
    EXPECT_FLOAT_EQ(gain_value, 0.2F);
    EXPECT_EQ(mode_value, 2);
}

TEST(Parameters, InvalidPersistedValuesKeepSafeDefaults)
{
    shahbaz::test::HostMutex topic_data;
    shahbaz::test::HostMutex topic_callbacks;
    shahbaz::test::HostMutex registry_state;
    shahbaz::test::HostMutex registry_updates;
    shahbaz::middleware::uorb::Topic<shahbaz::msg::ParameterUpdate> topic{
        shahbaz::msg::TopicId::ParameterUpdate, topic_data, topic_callbacks};
    shahbaz::test::FakeClock clock;
    shahbaz::test::FakeNvs storage;

    ASSERT_EQ(storage.write_u32("__param_version", 11U), StorageStatus::Ok);
    ASSERT_EQ(storage.write_float("GAIN", NAN), StorageStatus::Ok);
    ASSERT_EQ(storage.write_u32("MODE", 99U), StorageStatus::Ok);

    ParameterRegistry<> registry{
        storage, topic, registry_state, registry_updates, &now, &clock, 11U};
    shahbaz::middleware::parameters::ParamHandle<float> gain;
    shahbaz::middleware::parameters::ParamHandle<std::int32_t> mode;
    ASSERT_EQ(registry.define_float("GAIN", 0.25F, 0.0F, 1.0F, gain), ParamStatus::Ok);
    ASSERT_EQ(registry.define_int("MODE", 2, 0, 5, mode), ParamStatus::Ok);

    EXPECT_EQ(registry.load_all(), ParamStatus::Ok);
    float gain_value = 0.0F;
    std::int32_t mode_value = 0;
    ASSERT_EQ(gain.get(gain_value), ParamStatus::Ok);
    ASSERT_EQ(mode.get(mode_value), ParamStatus::Ok);
    EXPECT_FLOAT_EQ(gain_value, 0.25F);
    EXPECT_EQ(mode_value, 2);
}

TEST(Parameters, SetPublishesAndRefreshesModuleParamsImmediately)
{
    ParameterTestContext state;
    RefreshProbe module{state.topic};
    ASSERT_EQ(module.subscription_status(), shahbaz::middleware::uorb::TopicStatus::Ok);

    shahbaz::middleware::parameters::ParamHandle<float> value;
    ASSERT_EQ(state.registry.define_float("TEST", 0.0F, -1.0F, 1.0F, value), ParamStatus::Ok);
    EXPECT_EQ(value.set(0.25F), ParamStatus::Ok);
    EXPECT_EQ(module.updates, 1U);
}

TEST(Parameters, ConcurrentSetAndGetAreSerializedAndPublishInOrder)
{
    ParameterTestContext state;
    MonotonicRefreshProbe module{state.topic};
    ASSERT_EQ(module.subscription_status(), shahbaz::middleware::uorb::TopicStatus::Ok);

    shahbaz::middleware::parameters::ParamHandle<float> gain;
    ASSERT_EQ(state.registry.define_float("RATE_P", 0.1F, 0.0F, 1.0F, gain), ParamStatus::Ok);

    std::atomic<bool> failed{false};
    constexpr std::uint32_t kIterations = 10000U;

    const auto writer = [&gain, &failed](const bool reverse) {
        for (std::uint32_t i = 0U; i < kIterations; ++i) {
            const std::uint32_t step = (i % 99U) + 1U;
            const float value = static_cast<float>(reverse ? (100U - step) : step) / 100.0F;
            if (gain.set(value) != ParamStatus::Ok) {
                failed.store(true, std::memory_order_release);
            }
        }
    };

    const auto reader = [&gain, &failed] {
        for (std::uint32_t i = 0U; i < kIterations; ++i) {
            float value = 0.0F;
            if (gain.get(value) != ParamStatus::Ok || !std::isfinite(value) ||
                value < 0.0F || value > 1.0F) {
                failed.store(true, std::memory_order_release);
            }
        }
    };

    std::thread writer_a{writer, false};
    std::thread writer_b{writer, true};
    std::thread reader_a{reader};
    std::thread reader_b{reader};
    writer_a.join();
    writer_b.join();
    reader_a.join();
    reader_b.join();

    EXPECT_FALSE(failed.load(std::memory_order_acquire));
    EXPECT_TRUE(module.monotonic);
    EXPECT_GT(module.updates, 0U);
}
