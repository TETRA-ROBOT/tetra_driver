// 조이스틱 종류(joy_profile)별 해석과 /joy 끊김 감시.
// Logitech 은 motion_guard::JoystickMapper(예전 배치) 그대로 쓰고, DualSense(PS5)는 Clearpath Husky 처럼
// L1 을 누르고 있는 동안만 왼쪽 스틱으로 움직이고 R1 을 같이 누르면 빠르게(터보) 간다.
// ROS·시리얼에 기대지 않는 계산만 모아 test/test_joystick_profiles.cpp 로 고정한다
#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "motion_guard.hpp"

namespace motion_guard
{
enum class JoyProfile { kLogitech, kDualSense };

// "logitech" | "dualsense" (대소문자 무시). 모르는 값이면 false 를 돌려주고 profile 은 그대로 둔다.
// auto(장치를 보고 고르기)는 두지 않았다: 두 컨트롤러는 /joy 를 내는 노드부터 달라(joy_node · game_controller_node)
// 드라이버가 메시지만 보고는 구분할 수 없고, 잘못 고르면 다른 버튼이 데드맨이 된다
inline bool ParseJoyProfile(const std::string & name, JoyProfile & profile)
{
	std::string lower(name);
	std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	if(lower == "logitech") profile = JoyProfile::kLogitech;
	else if(lower == "dualsense") profile = JoyProfile::kDualSense;
	else return false;
	return true;
}

inline const char * JoyProfileName(JoyProfile profile)
{
	return profile == JoyProfile::kDualSense ? "dualsense" : "logitech";
}

// DualSense 는 joy 패키지의 game_controller_node(SDL GameController API)로 읽는다. 번호는 SDL_GameControllerButton·Axis 순서다
// (/usr/include/SDL2/SDL_gamecontroller.h). joy_node(SDL Joystick API)는 SDL 이 hidraw(HIDAPI)로 읽느냐 evdev(hid-playstation)로
// 읽느냐에 따라 같은 버튼의 번호가 달라져(L1: HIDAPI 9, evdev 4) 쓰지 않는다. 축은 game_controller_node 가 부호를 뒤집어 위·왼쪽이 + 다
namespace dualsense
{
constexpr size_t kAxisLeftX = 0;   // 왼쪽 스틱 좌우 (왼쪽 +) → 회전 (반시계 +)
constexpr size_t kAxisLeftY = 1;   // 왼쪽 스틱 앞뒤 (앞 +) → 직진
constexpr int kButtonCross = 0;
constexpr int kButtonCircle = 1;
constexpr int kButtonSquare = 2;
constexpr int kButtonTriangle = 3;
constexpr int kButtonCreate = 4;
constexpr int kButtonPs = 5;
constexpr int kButtonOptions = 6;
constexpr int kButtonL1 = 9;       // 데드맨: 누르고 있어야 움직인다
constexpr int kButtonR1 = 10;      // 터보: L1 과 같이 누르면 turbo_scale 배
}  // namespace dualsense

struct DualSenseLimits
{
	double linear_speed = 0.4;   // 스틱 끝까지 밀었을 때 (m/s)
	double angular_speed = 0.8;  // 스틱 끝까지 밀었을 때 (rad/s)
	double turbo_scale = 2.0;    // R1 배율. 1~kMaxTurboScale 로 자른다
	double max_linear = 2.0;     // 드라이버 max_linear_velocity. 터보여도 넘지 않는다
	double max_angular = 2.0;
};

constexpr double kMaxTurboScale = 3.0;

// DualSense: L1(데드맨)을 누르고 있을 때만 왼쪽 스틱으로 움직인다. 놓으면 0 을 한 번 내고 다른 명령(Nav2·웹 조그)을 덮지 않는다.
// 처음과 /joy 가 끊겼다 다시 온 뒤에는 L1 이 떼어진 메시지를 한 번 본 뒤에야 데드맨을 믿는다(armed):
// game_controller_node 는 컨트롤러가 다시 붙을 때 버튼 값을 지우지 않아, 끊기기 직전에 누르던 L1 이 눌린 채로 남는다
class DualSenseMapper
{
public:
	using Result = JoystickMapper::Result;

	explicit DualSenseMapper(const DualSenseLimits & limits = DualSenseLimits()) : limits_(Sanitized(limits)) {}

	Result Update(const std::vector<float> & axes, const std::vector<int32_t> & buttons)
	{
		Result result;
		const bool deadman = Held(buttons, dualsense::kButtonL1);
		const bool was_armed = armed_;
		if(!deadman) armed_ = true;
		result.enabled_changed = armed_ != was_armed;
		const Command command = (armed_ && deadman) ? Map(axes, Held(buttons, dualsense::kButtonR1)) : Command{};
		if(!command.IsZero())
		{
			active_ = true;
			result.publish = true;
			result.command = command;
			return result;
		}
		result.publish = active_;
		active_ = false;
		return result;
	}

	// /joy 가 끊긴 뒤: 다시 L1 을 뗐다 눌러야 움직인다
	void Reset()
	{
		armed_ = false;
		active_ = false;
	}

	bool Armed() const { return armed_; }
	bool Active() const { return active_; }
	const DualSenseLimits & Limits() const { return limits_; }

private:
	static DualSenseLimits Sanitized(DualSenseLimits limits)
	{
		limits.max_linear = std::fabs(limits.max_linear);
		limits.max_angular = std::fabs(limits.max_angular);
		limits.linear_speed = std::clamp(std::isfinite(limits.linear_speed) ? std::fabs(limits.linear_speed) : 0.0, 0.0, limits.max_linear);
		limits.angular_speed = std::clamp(std::isfinite(limits.angular_speed) ? std::fabs(limits.angular_speed) : 0.0, 0.0, limits.max_angular);
		limits.turbo_scale = std::clamp(std::isfinite(limits.turbo_scale) ? limits.turbo_scale : 1.0, 1.0, kMaxTurboScale);
		return limits;
	}

	static double Axis(const std::vector<float> & axes, size_t index)
	{
		if(index >= axes.size() || !std::isfinite(axes[index])) return 0.0;
		return std::clamp(static_cast<double>(axes[index]), -1.0, 1.0);
	}

	static bool Held(const std::vector<int32_t> & buttons, int index)
	{
		return index >= 0 && static_cast<size_t>(index) < buttons.size() && buttons[index] != 0;
	}

	Command Map(const std::vector<float> & axes, bool turbo) const
	{
		const double scale = turbo ? limits_.turbo_scale : 1.0;
		// 후진할 때 좌우를 뒤집지 않는다 (teleop_twist_joy·Husky 와 같다). Logitech 은 예전대로 자동차처럼 뒤집는다
		return Command{
			std::clamp(Axis(axes, dualsense::kAxisLeftY) * limits_.linear_speed * scale, -limits_.max_linear, limits_.max_linear),
			std::clamp(Axis(axes, dualsense::kAxisLeftX) * limits_.angular_speed * scale, -limits_.max_angular, limits_.max_angular),
		};
	}

	DualSenseLimits limits_;
	bool armed_ = false;
	bool active_ = false;
};

// 드라이버가 쓰는 조이스틱 입력: 프로파일로 해석기를 고르고 /joy 가 끊긴 것을 본다.
// joy_node·game_controller_node 는 컨트롤러가 빠지면(블루투스 끊김·USB 뽑힘) 0 을 내지 않고 그냥 발행을 멈춘다.
// 움직이던 중에 timeout 초 동안 /joy 가 없으면 Expired() 가 한 번 true 를 돌려 드라이버가 바퀴 명령을 0 으로 둔다.
// cmd_vel_timeout 도 같은 일을 하지만 0 이하로 끌 수 있고 다른 명령과 같이 쓰는 값이라 조이스틱 몫은 따로 둔다
class JoystickInput
{
public:
	JoystickInput() = default;
	JoystickInput(JoyProfile profile, const JoystickLimits & logitech, const DualSenseLimits & dualsense, double timeout_sec)
	: profile_(profile), logitech_(logitech), dualsense_(dualsense), timeout_sec_(timeout_sec) {}

	JoystickMapper::Result Update(const std::vector<float> & axes, const std::vector<int32_t> & buttons, double now_sec)
	{
		// 끊겼다 다시 온 첫 메시지: 남아 있던 버튼 값을 믿지 않는다
		if(received_ && TimedOut(now_sec)) dualsense_.Reset();
		received_ = true;
		last_message_sec_ = now_sec;
		const JoystickMapper::Result result = profile_ == JoyProfile::kDualSense
			? dualsense_.Update(axes, buttons) : logitech_.Update(axes, buttons);
		if(result.publish) driving_ = !result.command.IsZero();
		return result;
	}

	// 움직이게 한 뒤 /joy 가 timeout 초 동안 없으면 한 번 true. 그 뒤 다시 L1 을 뗐다 눌러야 한다 (DualSense)
	bool Expired(double now_sec)
	{
		if(!driving_ || !TimedOut(now_sec)) return false;
		driving_ = false;
		dualsense_.Reset();
		return true;
	}

	JoyProfile Profile() const { return profile_; }
	bool Driving() const { return driving_; }
	// 로그용: Logitech 은 켜기(9)·끄기(8) 상태, DualSense 는 L1 을 믿는 상태(armed)
	bool Enabled() const { return profile_ == JoyProfile::kDualSense ? dualsense_.Armed() : logitech_.Enabled(); }

private:
	bool TimedOut(double now_sec) const
	{
		return timeout_sec_ > 0.0 && now_sec - last_message_sec_ >= timeout_sec_;
	}

	JoyProfile profile_ = JoyProfile::kLogitech;
	JoystickMapper logitech_;
	DualSenseMapper dualsense_;
	double timeout_sec_ = 0.5;
	double last_message_sec_ = 0.0;
	bool received_ = false;
	bool driving_ = false;
};
}  // namespace motion_guard
