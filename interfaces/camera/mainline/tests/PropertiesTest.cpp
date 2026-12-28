/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include <map>

#include <gtest/gtest.h>

#include "Properties.h"

namespace aidl::android::hardware::camera::mainline {
namespace {

class DevicePropertiesTest : public ::testing::Test {
  protected:
    Properties::DeviceProperties Load(const std::vector<std::string>& selectors) {
        return Properties::LoadDeviceProperties(selectors, [this](const std::string& name) {
            auto it = values_.find(name);
            return it == values_.end() ? std::string() : it->second;
        });
    }

    std::map<std::string, std::string> values_;
};

TEST_F(DevicePropertiesTest, NothingSet) {
    const auto props = Load({"video0", "usb:046d:082d"});
    EXPECT_FALSE(props.enabled.has_value());
    EXPECT_FALSE(props.internal.has_value());
}

TEST_F(DevicePropertiesTest, AeTargetPercent) {
    auto& value = values_["vendor.camera.device.sensor.ae_target_percent"];
    for (const char* invalid : {"", "0", "101", "bad"}) {
        value = invalid;
        EXPECT_FALSE(Load({"sensor"}).ae_target.has_value());
    }
    value = "20";
    EXPECT_EQ(Load({"sensor"}).ae_target, 0.20);
    EXPECT_FALSE(Load({"other"}).ae_target.has_value());
}

TEST_F(DevicePropertiesTest, Optics) {
    values_["vendor.camera.device.sensor.focal_length_mm"] = "5.4";
    values_["vendor.camera.device.sensor.aperture"] = "1.8";
    values_["vendor.camera.device.sensor.physical_width_mm"] = "7.26";
    values_["vendor.camera.device.sensor.physical_height_mm"] = "-5.44";
    const auto props = Load({"sensor"});
    EXPECT_EQ(props.focal_length_mm, 5.4);
    EXPECT_EQ(props.aperture, 1.8);
    EXPECT_EQ(props.physical_width_mm, 7.26);
    EXPECT_FALSE(props.physical_height_mm.has_value());
    values_["vendor.camera.device.sensor.focal_length_mm"] = "5.4mm";
    EXPECT_FALSE(Load({"sensor"}).focal_length_mm.has_value());
}

TEST_F(DevicePropertiesTest, Ccm) {
    auto& value = values_["vendor.camera.device.sensor.ccm"];
    value = "1.8,-0.5,-0.3,-0.2,1.4,-0.2,0.1,-0.6,1.5";
    const auto props = Load({"sensor"});
    ASSERT_TRUE(props.ccm.has_value());
    EXPECT_EQ((*props.ccm)[0], 1.8);
    EXPECT_EQ((*props.ccm)[8], 1.5);
    for (const char* invalid : {"1,0,0,0,1,0,0,0", "2,0,0,0,1,0,0,0,1", "a,0,0,0,1,0,0,0,1"}) {
        value = invalid;
        EXPECT_FALSE(Load({"sensor"}).ccm.has_value()) << invalid;
    }
}

TEST_F(DevicePropertiesTest, Tuning) {
    auto& value = values_["vendor.camera.device.sensor.tuning"];
    value = "/vendor/etc/camera/sensor.conf";
    EXPECT_EQ(Load({"sensor"}).tuning, value);
    value = "sensor.conf";
    EXPECT_FALSE(Load({"sensor"}).tuning.has_value());
}

TEST_F(DevicePropertiesTest, AnySelectorMatches) {
    values_["vendor.camera.device.usb:046d:082d.internal"] = "true";
    values_["vendor.camera.device.video0.enabled"] = "0";
    const auto props = Load({"video0", "usb:046d:082d"});
    EXPECT_EQ(props.internal, true);
    EXPECT_EQ(props.enabled, false);
}

TEST_F(DevicePropertiesTest, MostSpecificSelectorWins) {
    values_["vendor.camera.device.video0.internal"] = "false";
    values_["vendor.camera.device.usb:046d:082d.internal"] = "true";
    EXPECT_EQ(Load({"video0", "usb:046d:082d"}).internal, false);
    EXPECT_EQ(Load({"usb:046d:082d", "video0"}).internal, true);
}

TEST_F(DevicePropertiesTest, InvalidValueFallsThrough) {
    values_["vendor.camera.device.video0.internal"] = "maybe";
    values_["vendor.camera.device.card.internal"] = "yes";
    EXPECT_EQ(Load({"video0", "card"}).internal, true);
}

TEST_F(DevicePropertiesTest, FlashLed) {
    values_["vendor.camera.device.a.flash_led"] = "white:flash, yellow:flash";
    values_["vendor.camera.device.b.flash_led"] = "none";
    values_["vendor.camera.device.c.flash_led"] = "../../brightness";
    EXPECT_EQ(Load({"a"}).flash_led, (std::vector<std::string>{"white:flash", "yellow:flash"}));
    EXPECT_EQ(Load({"b"}).flash_led, std::vector<std::string>{});
    EXPECT_FALSE(Load({"c"}).flash_led.has_value());
    EXPECT_FALSE(Load({"d"}).flash_led.has_value());
}

TEST_F(DevicePropertiesTest, EmptySelectorIgnored) {
    values_["vendor.camera.device..internal"] = "true";
    EXPECT_FALSE(Load({""}).internal.has_value());
}

TEST(SanitizeSelectorTest, KeepsLegalCharacters) {
    EXPECT_EQ(Properties::SanitizeSelector("video0"), "video0");
    EXPECT_EQ(Properties::SanitizeSelector("usb:046d:082d"), "usb:046d:082d");
    EXPECT_EQ(Properties::SanitizeSelector("a-b@c"), "a-b@c");
}

TEST(SanitizeSelectorTest, ReplacesEverythingElse) {
    EXPECT_EQ(Properties::SanitizeSelector("HD Pro Webcam C920"), "HD_Pro_Webcam_C920");
    EXPECT_EQ(Properties::SanitizeSelector("usb-0000:00:14.0-6"), "usb-0000:00:14_0-6");
    EXPECT_EQ(Properties::SanitizeSelector("a..b/c"), "a__b_c");
    EXPECT_EQ(Properties::SanitizeSelector("Integrated Camera: Integrated C"),
              "Integrated_Camera:_Integrated_C");
}

}  // namespace
}  // namespace aidl::android::hardware::camera::mainline
