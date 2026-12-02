#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "../src/motion_guard.hpp"

using motion_guard::BumperGuard;
using motion_guard::Command;
using motion_guard::EmergencyHold;
using motion_guard::JoystickLimits;
using motion_guard::JoystickMapper;

namespace
{
const Command kForward{0.3, 0.1};
const Command kBackward{-0.2, 0.0};
const Command kStop{};

// Logitech DirectInput 배치: 축 0~5, 버튼 0~11
std::vector<float> Axes(float stick_forward = 0.0f, float stick_turn = 0.0f, float pad_turn = 0.0f, float pad_forward = 0.0f)
{
	return {0.0f, stick_forward, stick_turn, 0.0f, pad_turn, pad_forward};
}

std::vector<int32_t> Buttons(std::vector<int> pressed = {})
{
	std::vector<int32_t> buttons(12, 0);
	for(int index : pressed) buttons[index] = 1;
	return buttons;
}

JoystickMapper EnabledJoystick(const JoystickLimits & limits = JoystickLimits())
{
	JoystickMapper joystick(limits);
	joystick.Update(Axes(), Buttons({9}));
	joystick.Update(Axes(), Buttons());
	return joystick;
}
}  // namespace

TEST(EmergencyHold, HoldsUntilZeroCommandAfterRelease)
{
	EmergencyHold hold;
	EXPECT_EQ(hold.Update(false, kForward), EmergencyHold::Change::kNone);
	EXPECT_FALSE(hold.Holding());

	EXPECT_EQ(hold.Update(true, kForward), EmergencyHold::Change::kEngaged);
	EXPECT_EQ(hold.Update(true, kStop), EmergencyHold::Change::kNone);  // 누른 동안은 0 이 와도 계속 막는다
	EXPECT_TRUE(hold.Holding());

	// 풀렸지만 같은 명령이 계속 오면 출발하지 않는다
	EXPECT_EQ(hold.Update(false, kForward), EmergencyHold::Change::kNone);
	EXPECT_TRUE(hold.Holding());
	EXPECT_EQ(hold.Update(false, kStop), EmergencyHold::Change::kReleased);
	EXPECT_FALSE(hold.Holding());
}

TEST(EmergencyHold, ReleasesAtOnceWhenNoCommandIsPending)
{
	EmergencyHold hold;
	hold.Update(true, kStop);
	EXPECT_EQ(hold.Update(false, kStop), EmergencyHold::Change::kReleased);
}

TEST(BumperGuard, FrontBumperBlocksForwardOnly)
{
	BumperGuard guard;
	const auto events = guard.Update(motion_guard::kFrontBumperMask, kForward);
	EXPECT_TRUE(events.front_engaged);
	EXPECT_TRUE(guard.Filter(kForward).IsZero());
	EXPECT_DOUBLE_EQ(guard.Filter(kBackward).linear, kBackward.linear);
	const Command spin{0.0, 0.5};
	EXPECT_DOUBLE_EQ(guard.Filter(spin).angular, 0.5);
	EXPECT_DOUBLE_EQ(guard.FilterRamped(0.25), 0.0);
	EXPECT_DOUBLE_EQ(guard.FilterRamped(-0.1), -0.1);
	// 누른 채로 있는 동안 다시 알리지 않는다
	EXPECT_FALSE(guard.Update(motion_guard::kFrontBumperMask, kForward).front_engaged);
}

TEST(BumperGuard, StaysLatchedAfterReleaseUntilZeroOrOppositeCommand)
{
	BumperGuard guard;
	guard.Update(motion_guard::kFrontBumperMask, kForward);
	guard.Update(0, kForward);
	EXPECT_TRUE(guard.BlockingForward());
	EXPECT_TRUE(guard.Filter(kForward).IsZero());

	const auto events = guard.Update(0, kStop);
	EXPECT_TRUE(events.front_released);
	EXPECT_FALSE(guard.BlockingForward());

	guard.Update(motion_guard::kFrontBumperMask, kForward);
	guard.Update(0, kBackward);
	EXPECT_FALSE(guard.BlockingForward());
}

TEST(BumperGuard, ZeroCommandWhilePressedKeepsBlock)
{
	BumperGuard guard;
	guard.Update(motion_guard::kFrontBumperMask, kStop);
	EXPECT_TRUE(guard.BlockingForward());
	EXPECT_TRUE(guard.Filter(kForward).IsZero());
}

TEST(BumperGuard, BackBumperBlocksReverseAndServoBitIsIgnored)
{
	BumperGuard guard;
	const auto events = guard.Update(motion_guard::kBackBumperMask | motion_guard::kServoSwitchOffMask, kBackward);
	EXPECT_TRUE(events.back_engaged);
	EXPECT_FALSE(guard.BlockingForward());
	EXPECT_TRUE(guard.Filter(kBackward).IsZero());
	EXPECT_DOUBLE_EQ(guard.Filter(kForward).linear, kForward.linear);

	BumperGuard servo_only;
	servo_only.Update(motion_guard::kServoSwitchOffMask, kForward);
	EXPECT_FALSE(servo_only.BlockingForward());
	EXPECT_FALSE(servo_only.BlockingBackward());
}

TEST(RampLinear, MatchesPreviousLoopRamp)
{
	EXPECT_DOUBLE_EQ(motion_guard::RampLinear(0.3, 0.0), 0.05);
	EXPECT_DOUBLE_EQ(motion_guard::RampLinear(0.3, 0.28), 0.3);
	EXPECT_DOUBLE_EQ(motion_guard::RampLinear(0.0, 0.3), 0.25);
	EXPECT_DOUBLE_EQ(motion_guard::RampLinear(0.0, -0.02), 0.0);
	EXPECT_NEAR(motion_guard::RampLinear(0.1, 0.3), 0.24, 1e-12);
	EXPECT_NEAR(motion_guard::RampLinear(-0.3, -0.1), -0.11, 1e-12);
}

TEST(Joystick, IgnoredUntilEnabled)
{
	JoystickMapper joystick;
	const auto result = joystick.Update(Axes(1.0f), Buttons());
	EXPECT_FALSE(result.publish);
	EXPECT_TRUE(joystick.Update(Axes(), Buttons({9})).enabled_changed);
	EXPECT_TRUE(joystick.Enabled());
}

// 예전에는 십자키를 메시지마다 누적해 손을 떼도 계속 달렸다
TEST(Joystick, DpadIsMomentary)
{
	JoystickMapper joystick = EnabledJoystick();
	for(int i = 0; i < 20; i++)
	{
		const auto held = joystick.Update(Axes(0.0f, 0.0f, 0.0f, 1.0f), Buttons());
		ASSERT_TRUE(held.publish);
		EXPECT_NEAR(held.command.linear, 1.0 / 3.0, 1e-9);
	}
	const auto released = joystick.Update(Axes(), Buttons());
	EXPECT_TRUE(released.publish);
	EXPECT_TRUE(released.command.IsZero());
}

TEST(Joystick, NeutralSendsOneZeroThenStopsOverriding)
{
	JoystickMapper joystick = EnabledJoystick();
	EXPECT_FALSE(joystick.Update(Axes(), Buttons()).publish);  // 켜기만 하고 움직이지 않으면 다른 명령을 덮지 않는다
	EXPECT_TRUE(joystick.Update(Axes(0.5f), Buttons()).publish);
	const auto stop = joystick.Update(Axes(), Buttons());
	EXPECT_TRUE(stop.publish);
	EXPECT_TRUE(stop.command.IsZero());
	for(int i = 0; i < 5; i++) EXPECT_FALSE(joystick.Update(Axes(), Buttons()).publish);
}

TEST(Joystick, DisablingWhileMovingSendsZero)
{
	JoystickMapper joystick = EnabledJoystick();
	joystick.Update(Axes(1.0f), Buttons());
	const auto result = joystick.Update(Axes(1.0f), Buttons({8}));
	EXPECT_TRUE(result.publish);
	EXPECT_TRUE(result.command.IsZero());
	EXPECT_FALSE(joystick.Update(Axes(1.0f), Buttons()).publish);
}

TEST(Joystick, ScaleCountsPressesAndIsClampedToMaxVelocity)
{
	JoystickLimits limits;
	limits.max_linear = 1.0;
	limits.max_angular = 1.5;
	JoystickMapper joystick = EnabledJoystick(limits);
	// 누르고 있는 동안 같은 메시지가 계속 와도 한 번으로 센다
	for(int i = 0; i < 10; i++) joystick.Update(Axes(), Buttons({3}));
	joystick.Update(Axes(), Buttons());
	EXPECT_DOUBLE_EQ(joystick.LinearScale(), 2.0);
	for(int i = 0; i < 20; i++)
	{
		joystick.Update(Axes(), Buttons({3, 2}));
		joystick.Update(Axes(), Buttons());
	}
	const auto full = joystick.Update(Axes(1.0f, 1.0f), Buttons());
	EXPECT_NEAR(full.command.linear, 1.0, 1e-9);
	EXPECT_NEAR(full.command.angular, 1.5, 1e-9);
	joystick.Update(Axes(), Buttons({5}));
	EXPECT_DOUBLE_EQ(joystick.LinearScale(), 1.0);
	EXPECT_DOUBLE_EQ(joystick.AngularScale(), 1.0);
}

TEST(Joystick, DeadmanButtonGatesMotion)
{
	JoystickLimits limits;
	limits.deadman_button = 4;
	JoystickMapper joystick = EnabledJoystick(limits);
	EXPECT_FALSE(joystick.Update(Axes(1.0f), Buttons()).publish);
	EXPECT_TRUE(joystick.Update(Axes(1.0f), Buttons({4})).publish);
	const auto let_go = joystick.Update(Axes(1.0f), Buttons());
	EXPECT_TRUE(let_go.publish);
	EXPECT_TRUE(let_go.command.IsZero());
	// 버튼 배열이 짧아 데드맨 버튼이 없으면 누르지 않은 것으로 본다
	EXPECT_FALSE(joystick.Update(Axes(1.0f), std::vector<int32_t>{}).publish);
}

TEST(Joystick, ShortAxesAreTreatedAsNeutral)
{
	JoystickMapper joystick = EnabledJoystick();
	EXPECT_FALSE(joystick.Update(std::vector<float>{0.5f}, Buttons()).publish);
}

TEST(BoardRestart, JumpToOriginIsRestart)
{
	const odom_scale::Pose2D far{3.2, -1.0, 1.0};
	EXPECT_TRUE(motion_guard::LooksLikeBoardRestart(far, odom_scale::Pose2D{}));
	const odom_scale::Pose2D turned{0.0, 0.0, 1.2};
	EXPECT_TRUE(motion_guard::LooksLikeBoardRestart(turned, odom_scale::Pose2D{0.003, 0.0, 0.0}));
}

TEST(BoardRestart, NormalMotionIsNotRestart)
{
	// 원점 근처를 지나가거나 359.9° → 0° 로 넘어가는 것은 재시작이 아니다
	EXPECT_FALSE(motion_guard::LooksLikeBoardRestart(odom_scale::Pose2D{0.03, 0.0, 0.0}, odom_scale::Pose2D{0.0, 0.0, 0.0}));
	const double almost_full_turn = 2.0 * M_PI - 0.001;
	EXPECT_FALSE(motion_guard::LooksLikeBoardRestart(odom_scale::Pose2D{0.0, 0.0, almost_full_turn}, odom_scale::Pose2D{}));
	EXPECT_FALSE(motion_guard::LooksLikeBoardRestart(odom_scale::Pose2D{3.0, 0.0, 0.0}, odom_scale::Pose2D{2.9, 0.0, 0.0}));
}
