#include <gtest/gtest.h>

#include "shahbaz/platform/wifi_credentials.hpp"

namespace shahbaz::platform {
namespace {

TEST(WifiCredentials, AcceptsProvisionedAsciiCredentials)
{
    constexpr char ssid[] = "Shahbaz-Test";
    constexpr char passphrase[] =
        "r4Nd0m-Strong-Ascii-Passphrase-0123456789ABCDE";
    constexpr char device_id[] = "shahbaz-esp32s3-0001";
    const WifiCredentialsView credentials{
        ssid, sizeof(ssid) - 1U,
        passphrase, sizeof(passphrase) - 1U,
        device_id, sizeof(device_id) - 1U};

    EXPECT_TRUE(valid_wifi_credentials(credentials));
}

TEST(WifiCredentials, RejectsPassphraseOutsideConfiguredLength)
{
    constexpr char ssid[] = "Shahbaz";
    constexpr char short_passphrase[] = "0123456789012345678901234567890";
    constexpr char long_passphrase[] =
        "0123456789012345678901234567890123456789012345678901234567890123";
    constexpr char device_id[] = "unit-1";

    EXPECT_FALSE(valid_wifi_credentials({
        ssid, sizeof(ssid) - 1U,
        short_passphrase, sizeof(short_passphrase) - 1U,
        device_id, sizeof(device_id) - 1U}));
    EXPECT_FALSE(valid_wifi_credentials({
        ssid, sizeof(ssid) - 1U,
        long_passphrase, sizeof(long_passphrase) - 1U,
        device_id, sizeof(device_id) - 1U}));
}

TEST(WifiCredentials, RejectsMissingAndNonAsciiCredentialData)
{
    constexpr char ssid[] = "Shahbaz";
    constexpr char passphrase[] =
        "012345678901234567890123456789012345678901234567890123456789012";
    constexpr char device_id[] = "unit-1";
    constexpr char invalid_id[] = "unit id";
    const char invalid_ssid[] = {'S', 'H', static_cast<char>(0x7F)};

    EXPECT_FALSE(valid_wifi_credentials({
        nullptr, sizeof(ssid) - 1U,
        passphrase, sizeof(passphrase) - 1U,
        device_id, sizeof(device_id) - 1U}));
    EXPECT_FALSE(valid_wifi_credentials({
        invalid_ssid, sizeof(invalid_ssid),
        passphrase, sizeof(passphrase) - 1U,
        device_id, sizeof(device_id) - 1U}));
    EXPECT_FALSE(valid_wifi_credentials({
        ssid, sizeof(ssid) - 1U,
        passphrase, sizeof(passphrase) - 1U,
        invalid_id, sizeof(invalid_id) - 1U}));
}

} // namespace
} // namespace shahbaz::platform
