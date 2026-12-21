/**
 * @file smoke_test.cpp
 * @brief Verifies the Host GoogleTest/CTest path and selected C++ standard.
 */

#include <cstdint>

#include <gtest/gtest.h>

static_assert(sizeof(std::uint32_t) == 4U, "uint32_t must be 32 bits");
static_assert(__cplusplus >= 201703L, "Shahbaz host tests require C++17");

TEST(HostBuild, SmokeAssertionPasses)
{
    EXPECT_EQ(sizeof(std::uint32_t), 4U);
}
