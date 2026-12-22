#include <cmath>
#include <cstdint>

#include <gtest/gtest.h>

#include "fake_platform.hpp"
#include "shahbaz/middleware/parameters/ModuleParams.hpp"

namespace {

shahbaz::platform::hrt_abstime now(void* context) noexcept
{ return static_cast<shahbaz::test::FakeClock*>(context)->now(); }

class RefreshProbe final : public shahbaz::middleware::parameters::ModuleParams {
public:
    using ModuleParams::ModuleParams;
    std::uint32_t updates{0U};
protected:
    void updateParams() noexcept override { ++updates; }
};

struct ParameterTestContext final {
    shahbaz::test::HostMutex topic_data, topic_callbacks;
    shahbaz::middleware::uorb::Topic<shahbaz::msg::ParameterUpdate> topic{
        shahbaz::msg::TopicId::ParameterUpdate, topic_data, topic_callbacks};
    shahbaz::test::FakeClock clock;
    shahbaz::test::FakeNvs nvs;
    shahbaz::middleware::parameters::ParameterRegistry<> registry{nvs, topic, &now, &clock, 3U};
};

} // namespace

TEST(Parameters, DefaultsLookupRangeAndNanValidation)
{
    ParameterTestContext s;
    shahbaz::middleware::parameters::ParamHandle<float> gain;
    EXPECT_EQ(s.registry.define_float("RATE_P", 0.2F, 0.0F, 2.0F, gain), shahbaz::middleware::parameters::ParamStatus::Ok);
    float value = 0.0F;
    EXPECT_EQ(gain.get(value), shahbaz::middleware::parameters::ParamStatus::Ok);
    EXPECT_FLOAT_EQ(value, 0.2F);
    EXPECT_EQ(gain.set(2.1F), shahbaz::middleware::parameters::ParamStatus::OutOfRange);
    EXPECT_EQ(gain.set(NAN), shahbaz::middleware::parameters::ParamStatus::NotFinite);
    EXPECT_EQ(gain.set(0.5F), shahbaz::middleware::parameters::ParamStatus::Ok);
    EXPECT_EQ(s.registry.find("RATE_P", gain), shahbaz::middleware::parameters::ParamStatus::Ok);
}

TEST(Parameters, SaveDefersWhileArmedAndLoadChecksVersion)
{
    ParameterTestContext s;
    shahbaz::middleware::parameters::ParamHandle<std::int32_t> mode;
    ASSERT_EQ(s.registry.define_int("MODE", 1, 0, 4, mode), shahbaz::middleware::parameters::ParamStatus::Ok);
    EXPECT_EQ(s.registry.load_all(), shahbaz::middleware::parameters::ParamStatus::VersionMismatch);
    EXPECT_EQ(mode.set(3), shahbaz::middleware::parameters::ParamStatus::Ok);
    EXPECT_EQ(s.registry.save_all(true), shahbaz::middleware::parameters::ParamStatus::DeferredWhileArmed);
    EXPECT_TRUE(s.registry.save_pending());
    EXPECT_EQ(s.registry.on_disarmed(), shahbaz::middleware::parameters::ParamStatus::Ok);
    EXPECT_EQ(mode.set(0), shahbaz::middleware::parameters::ParamStatus::Ok);
    EXPECT_EQ(s.registry.load_all(), shahbaz::middleware::parameters::ParamStatus::Ok);
    std::int32_t value = 0;
    ASSERT_EQ(mode.get(value), shahbaz::middleware::parameters::ParamStatus::Ok);
    EXPECT_EQ(value, 3);
}

TEST(Parameters, SetPublishesAndRefreshesModuleParamsImmediately)
{
    ParameterTestContext s;
    RefreshProbe module{s.topic};
    ASSERT_EQ(module.subscription_status(), shahbaz::middleware::uorb::TopicStatus::Ok);
    shahbaz::middleware::parameters::ParamHandle<float> value;
    ASSERT_EQ(s.registry.define_float("TEST", 0.0F, -1.0F, 1.0F, value), shahbaz::middleware::parameters::ParamStatus::Ok);
    EXPECT_EQ(value.set(0.25F), shahbaz::middleware::parameters::ParamStatus::Ok);
    EXPECT_EQ(module.updates, 1U);
}
