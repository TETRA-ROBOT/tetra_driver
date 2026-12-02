// 바퀴 명령 안전 장치: 비상정지 뒤 명령 잠금, 범퍼 방향 정지, 조이스틱 해석, 보드 재시작 감지.
// ROS·시리얼에 기대지 않는 계산만 모아 test/test_motion_guard.cpp 로 고정한다. 노드(tetra_wheel_driver.cpp)는 상태를 넣고 결과를 쓴다
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "odom_scale.hpp"

namespace motion_guard
{
// 구동보드 'AA' 응답에서 만든 bumper_data 비트 (tetra_util bumper_guard.cpp, 웹 API dock-safety.ts 와 같다)
constexpr int kFrontBumperMask = 0x01;
constexpr int kServoSwitchOffMask = 0x02;  // 켜져 있으면 뒤쪽 서보 스위치가 OFF
constexpr int kBackBumperMask = 0x08;

struct Command
{
	double linear = 0.0;
	double angular = 0.0;

	bool IsZero() const { return linear == 0.0 && angular == 0.0; }
};

// 비상정지 동안, 그리고 풀린 뒤 0 명령을 받기 전까지 주행 명령을 막는다.
// 예전에는 비상정지 중에도 램프가 명령을 따라 올라가고(서보 버튼이 있는 모델은 HandleMotorErrors 가 1초마다 서보를 다시 켬)
// 버튼을 푸는 순간 마지막 명령 속도로 바로 출발했다
class EmergencyHold
{
public:
	enum class Change { kNone, kEngaged, kReleased };

	// 매 주기. received 는 마지막으로 받은 명령이다 (명령이 끊기면 cmd_vel_timeout 이 0 으로 만든다)
	Change Update(bool emergency_active, const Command & received)
	{
		if(emergency_active)
		{
			const bool was_holding = holding_;
			holding_ = true;
			return was_holding ? Change::kNone : Change::kEngaged;
		}
		if(!holding_ || !received.IsZero()) return Change::kNone;
		holding_ = false;
		return Change::kReleased;
	}

	bool Holding() const { return holding_; }

private:
	bool holding_ = false;
};

// 진행 방향 범퍼가 눌리면 그쪽으로 가는 명령을 막는다 (bumper_stop). 반대 방향과 제자리 회전은 허용한다.
// 범퍼가 풀려도 0 이나 반대 방향 명령이 올 때까지 막아 둔다: 장애물이 잠깐 떨어졌다고 같은 명령으로 다시 들이받지 않게 한다
class BumperGuard
{
public:
	struct Events
	{
		bool front_engaged = false;
		bool back_engaged = false;
		bool front_released = false;
		bool back_released = false;
	};

	// 범퍼 상태를 새로 읽은 주기에만 부른다
	Events Update(int bumper_data, const Command & received)
	{
		Events events;
		UpdateSide((bumper_data & kFrontBumperMask) != 0, received.linear <= 0.0, block_forward_,
			events.front_engaged, events.front_released);
		UpdateSide((bumper_data & kBackBumperMask) != 0, received.linear >= 0.0, block_backward_,
			events.back_engaged, events.back_released);
		return events;
	}

	// 막힌 쪽으로 가는 명령은 회전까지 버린다. 전진+회전에서 회전만 남기면 명령한 적 없는 제자리 회전이 된다
	Command Filter(const Command & command) const
	{
		if(IsBlocked(command.linear)) return Command{};
		return command;
	}

	// 램프 중인 제어값이 막힌 쪽이면 감속을 기다리지 않고 바로 0 으로 둔다
	double FilterRamped(double control_linear) const
	{
		return IsBlocked(control_linear) ? 0.0 : control_linear;
	}

	bool BlockingForward() const { return block_forward_; }
	bool BlockingBackward() const { return block_backward_; }

	void Clear()
	{
		block_forward_ = false;
		block_backward_ = false;
	}

private:
	bool IsBlocked(double linear) const
	{
		return (block_forward_ && linear > 0.0) || (block_backward_ && linear < 0.0);
	}

	static void UpdateSide(bool pressed, bool command_allows_release, bool & blocked, bool & engaged, bool & released)
	{
		if(pressed)
		{
			engaged = !blocked;
			blocked = true;
			return;
		}
		if(!blocked || !command_allows_release) return;
		blocked = false;
		released = true;
	}

	bool block_forward_ = false;
	bool block_backward_ = false;
};

// 선속도 램프 (예전 메인 루프 그대로). 가속 0.05, 0 으로 갈 때 감속 0.05, 0 이 아닌 값으로 줄일 때 0.01 (앞으로 가는 중이면 0.06) m/s / 주기
inline double RampLinear(double input, double control)
{
	if(input > control) return std::min(input, control + 0.05);
	if(input == control) return input;
	if(input == 0.0) return std::max(input, control - 0.05);
	control = std::max(input, control - 0.01);
	if(control > 0.0) control = std::max(input, control - 0.05);
	return control;
}

struct JoystickLimits
{
	double max_linear = 2.0;
	double max_angular = 2.0;
	// 이 버튼을 누르고 있을 때만 움직인다. -1 이면 쓰지 않는다 (컨트롤러 배치를 모르면 켤 수 없어 기본은 끔)
	int deadman_button = -1;
};

// joy_node 입력을 속도 명령으로 바꾼다. 버튼·축 번호는 예전 코드(Logitech DirectInput 배치)를 그대로 따른다:
// 버튼 9 켜기·8 끄기, 축 1 앞뒤·2 좌우, 축 5·4 십자키 앞뒤·좌우, 버튼 3·1 직진 배율 +/-, 2·0 회전 배율 +/-, 5 배율 처음으로.
// 출력 = 배율 × 축 / 3 (배율 1 이면 스틱 끝까지 1/3 m/s).
// 예전에는 십자키를 Joy 메시지마다 누적해(최대 2 m/s) 손을 떼도 계속 달렸고, 버튼 5 를 누르기 전까지 멈추지 않았다.
// 또 켜 둔 동안 입력이 없어도 매 메시지 0 을 써서 Nav2·웹 조그 명령을 덮고 cmd_vel_timeout 도 막았다
class JoystickMapper
{
public:
	struct Result
	{
		bool publish = false;  // true 면 command 를 바퀴 명령으로 쓴다 (손을 뗀 순간의 0 한 번 포함)
		Command command;
		bool enabled_changed = false;
	};

	explicit JoystickMapper(const JoystickLimits & limits = JoystickLimits()) : limits_(limits) {}

	Result Update(const std::vector<float> & axes, const std::vector<int32_t> & buttons)
	{
		Result result;
		result.enabled_changed = UpdateEnabled(buttons);
		if(enabled_) UpdateScales(buttons);
		previous_buttons_ = buttons;

		const Command command = (enabled_ && DeadmanHeld(buttons)) ? Map(axes) : Command{};
		if(!command.IsZero())
		{
			active_ = true;
			result.publish = true;
			result.command = command;
			return result;
		}
		// 입력이 없으면 다른 명령(Nav2, 웹 조그)을 덮지 않는다. 움직이던 중이면 멈추도록 0 을 한 번만 낸다
		result.publish = active_;
		active_ = false;
		return result;
	}

	bool Enabled() const { return enabled_; }
	double LinearScale() const { return linear_scale_; }
	double AngularScale() const { return angular_scale_; }

private:
	static constexpr double kScaleDivisor = 3.0;

	static double Axis(const std::vector<float> & axes, size_t index)
	{
		return index < axes.size() && std::isfinite(axes[index]) ? static_cast<double>(axes[index]) : 0.0;
	}

	static bool Held(const std::vector<int32_t> & buttons, int index)
	{
		return index >= 0 && static_cast<size_t>(index) < buttons.size() && buttons[index] != 0;
	}

	// 누르는 순간만 센다. joy_node 는 누르고 있는 동안 같은 메시지를 계속 보내 배율이 메시지마다 올라갔다
	bool Pressed(const std::vector<int32_t> & buttons, int index) const
	{
		return Held(buttons, index) && !Held(previous_buttons_, index);
	}

	bool DeadmanHeld(const std::vector<int32_t> & buttons) const
	{
		return limits_.deadman_button < 0 || Held(buttons, limits_.deadman_button);
	}

	bool UpdateEnabled(const std::vector<int32_t> & buttons)
	{
		const bool was_enabled = enabled_;
		if(Held(buttons, 8)) enabled_ = false;
		if(Held(buttons, 9)) enabled_ = true;
		return enabled_ != was_enabled;
	}

	void UpdateScales(const std::vector<int32_t> & buttons)
	{
		if(Pressed(buttons, 0)) angular_scale_ -= 1.0;
		if(Pressed(buttons, 1)) linear_scale_ -= 1.0;
		if(Pressed(buttons, 2)) angular_scale_ += 1.0;
		if(Pressed(buttons, 3)) linear_scale_ += 1.0;
		if(Pressed(buttons, 5))
		{
			linear_scale_ = 1.0;
			angular_scale_ = 1.0;
		}
		// 스틱 끝까지 밀어도 설정한 최대 속도를 넘지 않게 한다 (예전에는 상한이 없었다)
		linear_scale_ = std::clamp(linear_scale_, 0.0, kScaleDivisor * limits_.max_linear);
		angular_scale_ = std::clamp(angular_scale_, 0.0, kScaleDivisor * limits_.max_angular);
	}

	Command Map(const std::vector<float> & axes) const
	{
		const double forward = std::clamp(Axis(axes, 1) + Axis(axes, 5), -1.0, 1.0);
		// 스틱으로 후진할 때는 자동차처럼 좌우를 뒤집는다 (예전 동작). 십자키 좌우는 그대로
		const double stick_turn = Axis(axes, 1) >= 0.0 ? Axis(axes, 2) : -Axis(axes, 2);
		const double turn = std::clamp(stick_turn + Axis(axes, 4), -1.0, 1.0);
		return Command{linear_scale_ * forward / kScaleDivisor, angular_scale_ * turn / kScaleDivisor};
	}

	JoystickLimits limits_;
	bool enabled_ = false;
	bool active_ = false;
	double linear_scale_ = 1.0;
	double angular_scale_ = 1.0;
	std::vector<int32_t> previous_buttons_;
};

// 구동보드가 순간 정전으로 다시 켜졌는가. 0.5초 안에 돌아오면 통신 끊김으로 잡히지 않고 오도메트리만 0 으로 돌아가,
// 다음 주기 twist 가 (0 - x) / dt 로 튀고 보드는 서보가 꺼진 채(속도 모드도 풀림) 남는다.
// 한 주기에 갈 수 없을 만큼 떨어진 곳에서 원점으로 왔으면 재시작으로 본다. 위치(m), 각도(rad)
inline bool LooksLikeBoardRestart(const odom_scale::Pose2D & previous, const odom_scale::Pose2D & now)
{
	constexpr double kOriginTolerance = 0.02;
	constexpr double kHeadingTolerance = 2.0 * M_PI / 180.0;
	constexpr double kMinPositionJump = 0.2;   // 2 m/s 로 0.1 초
	constexpr double kMinHeadingJump = 20.0 * M_PI / 180.0;
	const bool at_origin = std::fabs(now.x) < kOriginTolerance && std::fabs(now.y) < kOriginTolerance
		&& std::fabs(odom_scale::NormalizeAngle(now.theta)) < kHeadingTolerance;
	if(!at_origin) return false;
	const double position_jump = std::hypot(now.x - previous.x, now.y - previous.y);
	const double heading_jump = std::fabs(odom_scale::NormalizeAngle(now.theta - previous.theta));
	return position_jump > kMinPositionJump || heading_jump > kMinHeadingJump;
}
}  // namespace motion_guard
