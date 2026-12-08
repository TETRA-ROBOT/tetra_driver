#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "../src/joystick_profiles.hpp"

using motion_guard::DualSenseLimits;
using motion_guard::DualSenseMapper;
using motion_guard::JoyProfile;
using motion_guard::JoystickInput;
using motion_guard::JoystickLimits;
namespace ds = motion_guard::dualsense;

namespace
{
// game_controller_node 배치: 축 6 개(SDL_CONTROLLER_AXIS_MAX), 버튼 21 개(SDL_CONTROLLER_BUTTON_MAX)
std::vector<float> Stick(float forward = 0.0f, float left = 0.0f)
{
	std::vector<float> axes(6, 0.0f);
	axes[ds::kAxisLeftY] = forward;
	axes[ds::kAxisLeftX] = left;
	return axes;
}

std::vector<int32_t> Buttons(std::vector<int> pressed = {})
{
	std::vector<int32_t> buttons(21, 0);
	for(int index : pressed) buttons[index] = 1;
	return buttons;
}

const std::vector<int32_t> kNone = Buttons();
const std::vector<int32_t> kL1 = Buttons({ds::kButtonL1});
const std::vector<int32_t> kL1R1 = Buttons({ds::kButtonL1, ds::kButtonR1});

DualSenseMapper ArmedMapper(const DualSenseLimits & limits = DualSenseLimits())
{
	DualSenseMapper mapper(limits);
	mapper.Update(Stick(), kNone);
	return mapper;
}
}  // namespace

TEST(JoyProfile, ParsesKnownNamesCaseInsensitive)
{
	JoyProfile profile = JoyProfile::kLogitech;
	EXPECT_TRUE(motion_guard::ParseJoyProfile("DualSense", profile));
	EXPECT_EQ(profile, JoyProfile::kDualSense);
	EXPECT_TRUE(motion_guard::ParseJoyProfile("logitech", profile));
	EXPECT_EQ(profile, JoyProfile::kLogitech);
	EXPECT_FALSE(motion_guard::ParseJoyProfile("auto", profile));
	EXPECT_EQ(profile, JoyProfile::kLogitech);
}

TEST(DualSense, StickDoesNothingWithoutDeadman)
{
	DualSenseMapper mapper = ArmedMapper();
	const auto result = mapper.Update(Stick(1.0f, 1.0f), kNone);
	EXPECT_FALSE(result.publish);
	EXPECT_FALSE(mapper.Active());
}

TEST(DualSense, DeadmanAndLeftStickDrive)
{
	DualSenseMapper mapper = ArmedMapper();
	const auto result = mapper.Update(Stick(1.0f, -0.5f), kL1);
	ASSERT_TRUE(result.publish);
	EXPECT_DOUBLE_EQ(result.command.linear, 0.4);
	EXPECT_DOUBLE_EQ(result.command.angular, -0.4);
}

TEST(DualSense, ReverseDoesNotFlipTurn)
{
	DualSenseMapper mapper = ArmedMapper();
	const auto result = mapper.Update(Stick(-1.0f, 1.0f), kL1);
	EXPECT_DOUBLE_EQ(result.command.linear, -0.4);
	EXPECT_DOUBLE_EQ(result.command.angular, 0.8);
}

TEST(DualSense, ReleasingDeadmanSendsOneZero)
{
	DualSenseMapper mapper = ArmedMapper();
	mapper.Update(Stick(1.0f), kL1);
	const auto released = mapper.Update(Stick(1.0f), kNone);
	EXPECT_TRUE(released.publish);
	EXPECT_TRUE(released.command.IsZero());
	// 그 뒤로는 다른 명령(Nav2·웹 조그)을 덮지 않는다
	EXPECT_FALSE(mapper.Update(Stick(1.0f), kNone).publish);
}

TEST(DualSense, NeutralWithDeadmanSendsOneZeroThenStopsOverriding)
{
	DualSenseMapper mapper = ArmedMapper();
	mapper.Update(Stick(0.5f), kL1);
	EXPECT_TRUE(mapper.Update(Stick(), kL1).publish);
	EXPECT_FALSE(mapper.Update(Stick(), kL1).publish);
}

TEST(DualSense, TurboIsBoundedByScaleAndMaxVelocity)
{
	DualSenseLimits limits;
	limits.linear_speed = 0.8;
	limits.angular_speed = 1.0;
	limits.turbo_scale = 10.0;  // 3 으로 잘린다
	limits.max_linear = 1.5;
	limits.max_angular = 2.0;
	DualSenseMapper mapper = ArmedMapper(limits);
	EXPECT_DOUBLE_EQ(mapper.Limits().turbo_scale, motion_guard::kMaxTurboScale);
	const auto turbo = mapper.Update(Stick(1.0f, 1.0f), kL1R1);
	EXPECT_DOUBLE_EQ(turbo.command.linear, 1.5);
	EXPECT_DOUBLE_EQ(turbo.command.angular, 2.0);
	// R1 만으로는 움직이지 않는다
	EXPECT_TRUE(mapper.Update(Stick(1.0f), Buttons({ds::kButtonR1})).command.IsZero());
}

TEST(DualSense, SpeedParametersAreClampedToMaxVelocity)
{
	DualSenseLimits limits;
	limits.linear_speed = 5.0;
	limits.angular_speed = -3.0;
	limits.turbo_scale = 0.2;
	limits.max_linear = 1.0;
	limits.max_angular = 1.0;
	const DualSenseMapper mapper(limits);
	EXPECT_DOUBLE_EQ(mapper.Limits().linear_speed, 1.0);
	EXPECT_DOUBLE_EQ(mapper.Limits().angular_speed, 1.0);
	EXPECT_DOUBLE_EQ(mapper.Limits().turbo_scale, 1.0);
}

TEST(DualSense, NeedsDeadmanReleaseBeforeFirstUse)
{
	DualSenseMapper mapper;
	// 시작 때 이미 L1 이 눌려 있으면(남은 값) 떼었다 누를 때까지 움직이지 않는다
	EXPECT_FALSE(mapper.Update(Stick(1.0f), kL1).publish);
	EXPECT_FALSE(mapper.Armed());
	mapper.Update(Stick(), kNone);
	EXPECT_TRUE(mapper.Armed());
	EXPECT_TRUE(mapper.Update(Stick(1.0f), kL1).publish);
}

TEST(DualSense, NonFiniteAndShortAxesAreNeutral)
{
	DualSenseMapper mapper = ArmedMapper();
	const std::vector<float> nan_axes{std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()};
	EXPECT_FALSE(mapper.Update(nan_axes, kL1).publish);
	EXPECT_FALSE(mapper.Update({}, {}).publish);
}

TEST(JoystickInput, StaleJoyWhileDrivingExpiresOnceAndDisarms)
{
	JoystickInput input(JoyProfile::kDualSense, JoystickLimits(), DualSenseLimits(), 0.5);
	input.Update(Stick(), kNone, 0.0);
	EXPECT_TRUE(input.Update(Stick(1.0f), kL1, 0.1).publish);
	EXPECT_FALSE(input.Expired(0.5));
	EXPECT_TRUE(input.Expired(0.7));
	EXPECT_FALSE(input.Expired(0.8));
	// 다시 붙은 컨트롤러가 눌린 L1 을 그대로 내도 떼었다 누를 때까지 움직이지 않는다
	EXPECT_FALSE(input.Update(Stick(1.0f), kL1, 2.0).publish);
	input.Update(Stick(), kNone, 2.05);
	EXPECT_TRUE(input.Update(Stick(1.0f), kL1, 2.1).publish);
}

TEST(JoystickInput, GapWithoutDrivingStillDisarmsDualSense)
{
	JoystickInput input(JoyProfile::kDualSense, JoystickLimits(), DualSenseLimits(), 0.5);
	input.Update(Stick(), kNone, 0.0);
	input.Update(Stick(), kL1, 0.1);
	// 1초 끊겼다가 L1 이 눌린 채로 다시 온다
	EXPECT_FALSE(input.Update(Stick(1.0f), kL1, 1.2).publish);
}

TEST(JoystickInput, NotDrivingNeverExpires)
{
	JoystickInput input(JoyProfile::kDualSense, JoystickLimits(), DualSenseLimits(), 0.5);
	input.Update(Stick(), kNone, 0.0);
	EXPECT_FALSE(input.Expired(10.0));
}

TEST(JoystickInput, LogitechProfileKeepsLegacyLayout)
{
	JoystickInput input(JoyProfile::kLogitech, JoystickLimits(), DualSenseLimits(), 0.5);
	// Logitech: 버튼 9 켜기, 축 1 앞뒤. 배율 1 이면 1/3 m/s
	std::vector<float> axes(6, 0.0f);
	std::vector<int32_t> buttons(12, 0);
	buttons[9] = 1;
	input.Update(axes, buttons, 0.0);
	buttons[9] = 0;
	axes[1] = 1.0f;
	const auto result = input.Update(axes, buttons, 0.05);
	ASSERT_TRUE(result.publish);
	EXPECT_NEAR(result.command.linear, 1.0 / 3.0, 1e-9);
	EXPECT_TRUE(input.Expired(1.0));
}

TEST(JoystickInput, ZeroTimeoutDisablesWatchdog)
{
	JoystickInput input(JoyProfile::kDualSense, JoystickLimits(), DualSenseLimits(), 0.0);
	input.Update(Stick(), kNone, 0.0);
	input.Update(Stick(1.0f), kL1, 0.1);
	EXPECT_FALSE(input.Expired(100.0));
}
