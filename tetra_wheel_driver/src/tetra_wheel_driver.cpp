#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/bool.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/LinearMath/Quaternion.h"

// Custom Service
#include "interfaces/srv/parameter_read.hpp"
#include "interfaces/srv/parameter_write.hpp"
#include "interfaces/srv/set_move_mode.hpp"
#include "interfaces/srv/linear_position_move.hpp"
#include "interfaces/srv/angular_position_move.hpp"
#include "interfaces/srv/servo.hpp"
// 버전 응답 필드(보드 종류·날짜·버전)가 같아 전원 보드용 타입을 함께 쓴다
#include "interfaces/srv/power_version_read.hpp"
#include "interfaces/srv/board_raw_command.hpp"
#include "tetra_serial/raw_command_service.hpp"
#include "tetra_serial/renamed_parameter.hpp"
#include "tetra_serial/rs232_common.h"

#ifdef __cplusplus
extern "C"
{
#endif
	#include "drive_module.h"
	#include "dssp_rs232_drive_module.h"
#ifdef __cplusplus
}
#endif

#include <chrono>
#include <thread>
#include <time.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include <atomic>
#include <mutex>
#include <condition_variable>
#include <string>
#include <algorithm>
#include "motion_guard.hpp"
#include "joystick_profiles.hpp"
#include "odom_scale.hpp"

using namespace std;
using std::placeholders::_1;
using namespace std::chrono_literals;

// Dynamic Physical Parameters
double m_dWheel_Radius = 0.1033;   // m
double m_dWheel_Distance = 0.4330; // m
double m_dTread_Width = 0.04;      // m

// serial
char port[64] = {0,};

// calc
bool first = true;
// 보드 오도메트리가 0 으로 돌아갔다 (pose_reset, 재연결). 보정 오도메트리도 보드 값에서 다시 시작한다
bool odom_scale_restart = true;
double prev_coordinates[3] = {0.0, };
double coordinates[3] = {0.0, }; // x, y, theta
double dt = 0.0;
double velocity[3] = {0.0, };

// cmd_vel: linear·angular 는 마지막으로 받은 명령, control_* 은 보드로 보내는 값 (램프·비상정지·범퍼를 거친 값)
double control_linear = 0.0, control_angular = 0.0;
double linear = 0.0, angular = 0.0;
int m_old_accel_data = 50;

// Pose
double m_dX_pos = 0.0;
double m_dY_pos = 0.0;
double m_dTheta = 0.0;

// bumper & emg
int m_bumper_data = 0;
int m_emg_state = 0;
bool m_bflag_bumper = false;

// Error Code
int m_left_error_code = 0;
int m_right_error_code = 0;

// 에러 정보를 담을 구조체
struct MotorError {
	std::string contents;
	std::string cause;
	std::string measures;
};

// 에러 코드(int)를 받아 해당하는 에러 정보를 반환하는 함수
MotorError GetMotorErrorInfo(int error_code) {
	switch(error_code) {
		case 48: // 0x30 ('0')
			return {"Normal state", "-", "-"};
			
		case 49: // 0x31 ('1')
			return {"Emergency Stop", 
					"1) Emergency stop switch pressed", 
					"Release emergency stop switch"};
					
		case 50: // 0x32 ('2')
			return {"Motor hall sensor error", 
					"1) Hall sensor receiver error\n2) Motor line disconnected", 
					"Check motor / Check motor line"};
					
		case 51: // 0x33 ('3')
			return {"Encoder error", 
					"1) Encoder line error\n2) Motor line disconnected or miswired\n3) Driver gain setting error\n4) Power module damaged\n5) Encoder receiver error", 
					"Check encoder wiring\nCheck motor line system\nGain tuning"};
					
		case 52: // 0x34 ('4')
			return {"Detect Over Voltage", 
					"1) Power voltage exceeded rating\n2) Power module damaged\n3) Accel/decel setting error", 
					"Check power voltage\nCheck driver board\nChange parameter settings"};
					
		case 53: // 0x35 ('5')
			return {"Detect Under Voltage", 
					"1) Power voltage below rating", 
					"Check power voltage"};
					
		case 54: // 0x36 ('6')
			return {"Detect Over Load", 
					"1) Motor rated torque exceeds driver max output\n2) Torque limit setting error\n3) Operating speed/accel/decel setting error\n4) Obstacle in operating area", 
					"Check motor rated torque\nChange torque limit setting\nChange speed/accel/decel setting\nRemove obstacle"};
					
		case 55: // 0x37 ('7')
			return {"Detect Over Speed", 
					"1) Speed command exceeds rated speed", 
					"Change driver max speed setting"};
					
		case 56: // 0x38 ('8')
			return {"Detect Following Error", 
					"1) Following parameter setting error\n2) Driver gain setting error", 
					"Change parameter settings\nCheck encoder/motor line"};
					
		default:
			return {"Unknown Error", 
					"Undefined error code", 
					"Check manual"};
	}
}

// 에러 로그를 포맷팅하여 출력하는 함수
void PrintMotorErrorLog(const char* side, int error_code) {
	if (error_code == 48) return; // 정상 상태는 무시

	MotorError err = GetMotorErrorInfo(error_code);
	
	printf("\n==================================================\n");
	printf("[Motor Driver Error - %s Wheel]\n", side);
	printf(" - Code     : 0x%X ('%c')\n", error_code, error_code);
	printf(" - Contents : %s\n", err.contents.c_str());
	printf(" - Cause    : %s\n", err.cause.c_str());
	printf(" - Measures : %s\n", err.measures.c_str());
	printf("==================================================\n\n");
}

// 뒤쪽 서보 스위치 (bumper_data 0x02 가 꺼져 있으면 ON). 서보 스위치가 없는 구형 M 은 이 비트가 늘 0 이다
bool IsServoEnabled(int data)
{
	return (data & motion_guard::kServoSwitchOffMask) == 0;
}

// Position move
bool bPosition_mode_flag = false;

// Parameter data
int m_iParam = 0;

// ekf_localization
bool m_bEKF_option = false;

// Flags to control callback execution
bool m_bpending_ = true;
std::mutex mutex_;

std::atomic<bool> stop_requested(false);

// 시그널 핸들러 안에서는 printf 같은 함수를 쓰면 안 되므로 플래그만 세운다. 종료 로그는 루프를 빠져나간 뒤 남긴다
void signal_handler(int signal) 
{
    (void)signal;
    stop_requested = true;
}

// /odom 공분산 발행 여부 (publish_odom_covariance)
bool m_bPublishOdomCovariance = false;

// 모터 드라이버 에러 코드: '0'(48) 정상, '1'(49) 비상정지, '5'(53) 저전압
constexpr int kMotorErrorNone = 48;
constexpr int kMotorErrorEmergencyStop = 49;
constexpr int kMotorErrorUnderVoltage = 53;
// tetra_power_driver 가 전원 보드를 읽지 못하면 /power_status 에 보내는 값
constexpr int kPowerBoardNoResponse = -10;

class TETRAWheelDriver: public rclcpp::Node
{
public:
	TETRAWheelDriver() : Node("tetra_wheel_driver")
	{
		// Declare parameters
		this->declare_parameter("robot_model", "m");
		this->declare_parameter("port", "/dev/ttyS0");
		this->declare_parameter("wheel_radius", 0.0);
		this->declare_parameter("wheel_distance", 0.0);
		this->declare_parameter("tread_width", 0.0);
		this->declare_parameter("cmd_vel_timeout", 0.5);
		// 속도 상한. 기본값은 Nav2 velocity smoother 의 최대값(2.0 m/s, 2.0 rad/s)이라 평소 주행에는 영향이 없고,
		// 잘못된 명령이 보드 한계(약 32 m/s)까지 그대로 가는 것만 막는다. 조이스틱 배율도 이 값까지만 올라간다
		this->declare_parameter("max_linear_velocity", 2.0);
		this->declare_parameter("max_angular_velocity", 2.0);
		// Nav2 명령은 cmd_vel_nav → velocity_smoother → collision_monitor → cmd_vel_nav2 로 온다.
		// cmd_vel_nav 를 직접 받으면 collision_monitor 가 0(정지)을 보낸 직후 원본 명령으로 다시 움직이므로 기본은 받지 않는다.
		// true 는 예전 동작(cmd_vel_nav2 가 없을 때 cmd_vel_nav 사용)으로 되돌릴 때만 쓴다
		this->declare_parameter("use_raw_nav_cmd", false);
		// 구형 M 은 뒤쪽 서보 ON/OFF 버튼이 없어, 비상정지 버튼을 누르면 서보를 풀어 손으로 밀 수 있게 한다.
		// 서보 버튼이 따로 있는 모델은 false 로 두면 비상정지 동안 서보 상태를 드라이버가 바꾸지 않는다
		this->declare_parameter("emg_releases_servo", false);
		// /odom 에 공분산을 싣는다 (FillOdometryCovariance). EKF 가 바퀴와 IMU 를 섞어 쓰는 모델에서만 켠다
		this->declare_parameter("publish_odom_covariance", false);

		// Get parameters
		std::string robot_model = this->get_parameter("robot_model").as_string();
		std::string port_str = this->get_parameter("port").as_string();
		strncpy(port, port_str.c_str(), sizeof(port) - 1);
		m_bEKF_option = tetra_serial::DeclareRenamedBool(*this, "ekf_option", "m_bEKF_option", false);
		m_dCmdVelTimeout = this->get_parameter("cmd_vel_timeout").as_double();
		const bool use_raw_nav_cmd = this->get_parameter("use_raw_nav_cmd").as_bool();
		emg_releases_servo_ = this->get_parameter("emg_releases_servo").as_bool();
		m_bPublishOdomCovariance = this->get_parameter("publish_odom_covariance").as_bool();
		m_dMaxLinearVelocity = std::fabs(this->get_parameter("max_linear_velocity").as_double());
		m_dMaxAngularVelocity = std::fabs(this->get_parameter("max_angular_velocity").as_double());

		// Configure physical parameters based on robot_model
		if(robot_model == "h" || robot_model == "H")
		{
			m_dWheel_Radius = 0.0850;
			m_dWheel_Distance = 0.5194;
			m_dTread_Width = 0.04;
		}
		else if(robot_model == "edu" || robot_model == "EDU")
		{
			m_dWheel_Radius = 0.0750;
			m_dWheel_Distance = 0.3950;
			m_dTread_Width = 0.04;
		}
		else if(robot_model == "mh" || robot_model == "MH")
		{
			m_dWheel_Radius = 0.0850;
			m_dWheel_Distance = 0.5194;
			m_dTread_Width = 0.04;
		}
		else if(robot_model == "s" || robot_model == "S")
		{
			m_dWheel_Radius = 0.1015;
			m_dWheel_Distance = 0.3770;
			m_dTread_Width = 0.04;
		}
		else if(robot_model == "sm" || robot_model == "SM")
		{
			m_dWheel_Radius = 0.0735;
			m_dWheel_Distance = 0.3884;
			m_dTread_Width = 0.04;
		}
		else // default "m"
		{
			m_dWheel_Radius = 0.1033;
			m_dWheel_Distance = 0.4330;
			m_dTread_Width = 0.04;
		}

		// User overrides
		double custom_wheel_radius = this->get_parameter("wheel_radius").as_double();
		double custom_wheel_distance = this->get_parameter("wheel_distance").as_double();
		double custom_tread_width = this->get_parameter("tread_width").as_double();
		if(custom_wheel_radius > 0.0) m_dWheel_Radius = custom_wheel_radius;
		if(custom_wheel_distance > 0.0) m_dWheel_Distance = custom_wheel_distance;
		if(custom_tread_width > 0.0) m_dTread_Width = custom_tread_width;

		SetupOdomScale();
		SetupSafetyParameters();

		RCLCPP_INFO(this->get_logger(), "TETRA Wheel Driver Initialized (Model: %s, Wheel Radius: %.4fm, Wheel Dist: %.4fm, EKF: %d)",
			robot_model.c_str(), m_dWheel_Radius, m_dWheel_Distance, m_bEKF_option);

		// tf2_ros
		tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

		// publish list
		odom_publisher = this->create_publisher<nav_msgs::msg::Odometry>("odom", 30);
		bumper_publisher = this->create_publisher<std_msgs::msg::Int32>("bumper_data", 10);
		emg_publisher = this->create_publisher<std_msgs::msg::Int32>("emg_state", 1);
		left_error_code_publisher = this->create_publisher<std_msgs::msg::Int32>("left_error_code", 1);
		right_error_code_publisher = this->create_publisher<std_msgs::msg::Int32>("right_error_code", 1);
		// 상태 변화 시에만 발행하므로 transient_local 로 래치해서 늦게 붙는 관제 서버도 현재 상태를 받게 한다.
		drive_board_incompatible_publisher = this->create_publisher<std_msgs::msg::Bool>(
			"drive_board_incompatible", rclcpp::QoS(1).transient_local().reliable());

		// subscribe list
		joy_subscriber = this->create_subscription<sensor_msgs::msg::Joy>("joy", rclcpp::SensorDataQoS(), std::bind(&TETRAWheelDriver::joyCallback, this, _1));
		// 속도 명령은 reliable 로 받는다. best effort 로 받으면 정지(0) 명령 하나를 잃었을 때 cmd_vel_timeout 동안 마지막 명령으로 계속 간다.
		// 보내는 쪽이 모두 reliable 이라 짝이 맞는다 (2026-12-02 확인: collision_monitor·docking_server 실측, 웹 API rclnodejs 기본 QoS,
		// tetra_docking 의 QoS(1), 오도메트리 보정 노드). best effort 로 보내는 노드를 새로 붙이면 이 토픽을 받지 못한다.
		// 깊이는 1 이다: spin_some 은 주기마다 토픽당 메시지 하나만 꺼내므로, 30Hz 보다 빨리 보내는 쪽(도킹 서버 50Hz)이 있으면 큐에 쌓인
		// 지난 명령을 차례로 쓰느라 정지 명령이 늦는다 (깊이 10 에서 가상 보드 정지가 0.2초 늦었다)
		const rclcpp::QoS velocity_command_qos = rclcpp::QoS(1).reliable();
		if(use_raw_nav_cmd)
		{
			RCLCPP_WARN(this->get_logger(), "use_raw_nav_cmd=true: collision_monitor 를 거치지 않은 cmd_vel_nav 도 받습니다");
			cmd_vel_subscriber = this->create_subscription<geometry_msgs::msg::Twist>("cmd_vel_nav", velocity_command_qos, std::bind(&TETRAWheelDriver::velCallback, this, _1));
		}
		cmd_vel_subscriber2 = this->create_subscription<geometry_msgs::msg::Twist>("cmd_vel_nav2", velocity_command_qos, std::bind(&TETRAWheelDriver::velCallback2, this, _1));
		cmd_vel_manual_subscriber = this->create_subscription<geometry_msgs::msg::Twist>("cmd_vel_manual", velocity_command_qos, std::bind(&TETRAWheelDriver::Manual_velCallback, this, _1));
		acc_subscriber = this->create_subscription<std_msgs::msg::Int32>("accel_vel", 10, std::bind(&TETRAWheelDriver::accelCallback, this, _1));
		pose_reset_subscriber = this->create_subscription<std_msgs::msg::Int32>("pose_reset", 10, std::bind(&TETRAWheelDriver::pose_resetCallback, this, _1));
		servo_on_subscriber = this->create_subscription<std_msgs::msg::Int32>("servo_on", 10, std::bind(&TETRAWheelDriver::servo_onCallback, this, _1));
		power_status_subscriber = this->create_subscription<std_msgs::msg::Int32>("power_status", 10, std::bind(&TETRAWheelDriver::power_statusCallback, this, _1));

		// service list
		drive_version_read_srv = create_service<interfaces::srv::PowerVersionRead>(
			"drive_version_read_cmd",
			std::bind(&TETRAWheelDriver::Drive_Version_Read_Command, this, std::placeholders::_1, std::placeholders::_2));

		parameter_read_srv = create_service<interfaces::srv::ParameterRead>(
        	"param_read_cmd", 
			std::bind(&TETRAWheelDriver::Parameter_Read_Command, this, std::placeholders::_1, std::placeholders::_2));

		parameter_write_srv = create_service<interfaces::srv::ParameterWrite>(
        	"param_write_cmd", 
			std::bind(&TETRAWheelDriver::Parameter_Write_Command, this, std::placeholders::_1, std::placeholders::_2));

		set_move_mode_srv = create_service<interfaces::srv::SetMoveMode>(
        	"mode_change_cmd", 
			std::bind(&TETRAWheelDriver::Movemode_Change_Command, this, std::placeholders::_1, std::placeholders::_2));

		linear_position_move_srv = create_service<interfaces::srv::LinearPositionMove>(
        	"linear_move_cmd", 
			std::bind(&TETRAWheelDriver::Linear_Move_Command, this, std::placeholders::_1, std::placeholders::_2));

		angular_position_move_srv = create_service<interfaces::srv::AngularPositionMove>(
        	"angular_move_cmd", 
			std::bind(&TETRAWheelDriver::Angular_Move_Command, this, std::placeholders::_1, std::placeholders::_2));

		servo_srv = create_service<interfaces::srv::Servo>(
        	"servo_cmd", 
			std::bind(&TETRAWheelDriver::Servo_Command, this, std::placeholders::_1, std::placeholders::_2));

		// 관리자 "보드 명령 테스트". 다른 서비스와 달리 노드 이름 아래(/tetra_wheel_driver/raw_command)에 둬 전원 보드 것과 구분한다
		raw_command_srv = create_service<interfaces::srv::BoardRawCommand>(
			"~/raw_command",
			std::bind(&TETRAWheelDriver::Raw_Command, this, std::placeholders::_1, std::placeholders::_2));
	}

	rclcpp::Time current_time, last_time;
	std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

	// Publishers
	rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher;
	rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr bumper_publisher;
	rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr emg_publisher;
	rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr left_error_code_publisher;
	rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr right_error_code_publisher;
	rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr drive_board_incompatible_publisher;

	// 웹 관제 연결이 끊기거나 내비게이션이 죽어도 마지막 속도 명령으로 계속 주행하지 않도록,
	// cmd_vel_timeout 초 동안 새 명령이 없으면 정지한다 (0 이하면 비활성).
	double m_dCmdVelTimeout = 0.5;
	std::chrono::steady_clock::time_point m_lastVelocityCommandTime = std::chrono::steady_clock::now();

	void MarkVelocityCommand()
	{
		m_lastVelocityCommandTime = std::chrono::steady_clock::now();
	}

	void StopIfVelocityCommandStale()
	{
		if(m_dCmdVelTimeout <= 0.0 || (linear == 0.0 && angular == 0.0)) return;
		std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - m_lastVelocityCommandTime;
		if(elapsed.count() < m_dCmdVelTimeout) return;

		std::lock_guard<std::mutex> lock(mutex_);
		linear = 0.0;
		angular = 0.0;
		m_bpending_ = false;
		RCLCPP_WARN(this->get_logger(), "속도 명령이 %.1f초 동안 없어 정지합니다", elapsed.count());
	}

	double m_dMaxLinearVelocity = 2.0;
	double m_dMaxAngularVelocity = 2.0;

	double ClampLinear(double value) const { return std::clamp(value, -m_dMaxLinearVelocity, m_dMaxLinearVelocity); }
	double ClampAngular(double value) const { return std::clamp(value, -m_dMaxAngularVelocity, m_dMaxAngularVelocity); }

	// 모터 드라이버 에러 처리.
	// 예전에는 에러가 보이면 매 주기(30Hz) 리셋하고 서보를 다시 켜서, 과부하·엔코더 고장이 계속돼도 모터에 힘을 계속 줬다.
	// 비상정지·저전압은 원인이 풀리면 다시 달려야 하므로 1초마다 리셋을 시도하고,
	// 그 밖의 고장은 3번까지만 시도한 뒤 서보를 끈 채 멈춰 두고 운영자가 서보를 다시 켤 때까지 기다린다.
	static constexpr double kFaultResetIntervalSec = 1.0;
	static constexpr double kFaultClearSec = 10.0;
	static constexpr int kMaxHardFaultResets = 3;
	int fault_reset_count_ = 0;
	bool fault_latched_ = false;
	int last_reported_left_error_ = kMotorErrorNone;
	int last_reported_right_error_ = kMotorErrorNone;
	// time_point::min() 으로 두면 now() - min() 이 넘쳐 음수가 되므로 충분히 지난 시각으로 시작한다
	std::chrono::steady_clock::time_point last_fault_reset_ = std::chrono::steady_clock::now() - std::chrono::hours(1);
	std::chrono::steady_clock::time_point last_fault_seen_ = std::chrono::steady_clock::now() - std::chrono::hours(1);

	static bool IsSelfClearingFault(int code)
	{
		return code == kMotorErrorNone || code == kMotorErrorEmergencyStop || code == kMotorErrorUnderVoltage;
	}

	static double SecondsSince(std::chrono::steady_clock::time_point since)
	{
		return std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count();
	}

	void HandleMotorErrors(int left, int right)
	{
		if(left != last_reported_left_error_ || right != last_reported_right_error_)
		{
			PrintMotorErrorLog("Left", left);
			PrintMotorErrorLog("Right", right);
			last_reported_left_error_ = left;
			last_reported_right_error_ = right;
		}

		if(left == kMotorErrorNone && right == kMotorErrorNone)
		{
			// 리셋하면 보드가 에러를 잠시 지우므로, 한동안 깨끗해야 시도 횟수를 되돌린다
			if(fault_reset_count_ > 0 && SecondsSince(last_fault_seen_) > kFaultClearSec) fault_reset_count_ = 0;
			return;
		}

		last_fault_seen_ = std::chrono::steady_clock::now();
		if(fault_latched_ || SecondsSince(last_fault_reset_) < kFaultResetIntervalSec) return;

		const bool hard_fault = !IsSelfClearingFault(left) || !IsSelfClearingFault(right);
		if(hard_fault && fault_reset_count_ >= kMaxHardFaultResets)
		{
			fault_latched_ = true;
			dssp_rs232_drv_module_set_servo(0);
			RCLCPP_ERROR(this->get_logger(),
				"모터 드라이버 에러가 리셋 %d번 뒤에도 남아 서보를 끈 채 멈춥니다 (L 0x%X, R 0x%X). 원인을 해결한 뒤 서보를 다시 켜세요 (servo_on 1).",
				kMaxHardFaultResets, left, right);
			return;
		}

		dssp_rs232_drv_module_set_drive_err_reset();
		usleep(1000);
		// 켜면 안 되는 상태(서보 스위치 OFF, 웹 비상정지 등 서보 OFF 요청, 전원 보드 끊김)면 에러만 지우고 서보는 켜지 않는다.
		// 예전에는 비상정지 '1' 이 보이면 그런 상태에서도 1초마다 서보를 켰다
		if(ServoBlockedReason() == nullptr) dssp_rs232_drv_module_set_servo(1);
		last_fault_reset_ = std::chrono::steady_clock::now();
		if(hard_fault) fault_reset_count_++;
	}

	// 운영자가 서보를 켜면 멈춰 둔 고장 상태를 풀고 다시 시도한다
	void ClearFaultLatch()
	{
		if(fault_latched_) RCLCPP_INFO(this->get_logger(), "서보 ON 요청으로 모터 에러 정지 상태를 해제합니다");
		fault_latched_ = false;
		fault_reset_count_ = 0;
	}

	bool IsFaultLatched() const { return fault_latched_; }

	// 전원 보드가 끊겼다 (tetra_power_driver 가 /power_status -10 을 보냄). 비상정지·배터리 상태를 모르므로 드라이버가 서보를 켜지 않는다
	bool power_board_down_ = false;
	// 운영자(servo_on 2, servo_cmd 0, 웹 비상정지)나 전원 드라이버가 서보를 껐다. servo_on 1 / servo_cmd 1 로만 풀린다
	bool servo_off_requested_ = false;

	// 드라이버가 스스로(보드 초기화·재연결·보드 재시작·에러 리셋·파라미터 쓰기 뒤·서보 스위치) 서보를 켜도 되는가.
	// 안 되면 그 이유, 되면 nullptr. 운영자의 서보 ON(servo_on 1, servo_cmd 1)은 이것과 상관없이 따른다
	const char * ServoBlockedReason() const
	{
		if(fault_latched_) return "모터 에러로 멈춘 상태 (servo_on 1 로 해제)";
		if(servo_released_by_emg_) return "비상정지 버튼으로 서보를 푼 상태";
		if(power_board_down_) return "전원 보드 통신 끊김";
		if(servo_off_requested_) return "서보 OFF 요청 상태 (servo_on 1 또는 servo_cmd 1 로 켬)";
		if(!IsServoEnabled(m_bumper_data)) return "서보 스위치 OFF";
		return nullptr;
	}

	// 바퀴에 속도를 주고 있지 않다 (보낸 명령 기준)
	static bool AreWheelsIdle()
	{
		return linear == 0.0 && angular == 0.0 && control_linear == 0.0 && control_angular == 0.0;
	}

	// 비상정지 버튼으로 서보를 푸는 동작 (emg_releases_servo).
	// 누르면 바로 서보를 끄고, 버튼이 풀린 상태가 kEmgReleaseCycles 주기 이어지면 에러를 지우고 서보를 다시 켠다.
	// 접점이 떨리는 한두 주기에 서보가 켜졌다 꺼지지 않게 풀림 쪽에만 여유를 둔다
	static constexpr int kEmgReleaseCycles = 6;
	bool emg_releases_servo_ = false;
	bool servo_released_by_emg_ = false;
	int emg_clear_cycles_ = 0;

	static bool IsEmergencyStopActive()
	{
		return m_emg_state != 0 || m_left_error_code == kMotorErrorEmergencyStop || m_right_error_code == kMotorErrorEmergencyStop;
	}

	bool IsServoReleasedByEmergencyStop() const { return servo_released_by_emg_; }

	void UpdateEmergencyServoRelease()
	{
		if(!emg_releases_servo_) return;

		if(m_emg_state != 0)
		{
			emg_clear_cycles_ = 0;
			if(servo_released_by_emg_) return;
			// 풀린 뒤 예전 명령으로 다시 출발하지 않는 것은 emergency_hold_ 가 맡는다
			dssp_rs232_drv_module_set_servo(0);
			servo_released_by_emg_ = true;
			RCLCPP_WARN(this->get_logger(), "비상정지 버튼이 눌려 서보를 풉니다");
			return;
		}

		if(!servo_released_by_emg_ || ++emg_clear_cycles_ < kEmgReleaseCycles) return;
		servo_released_by_emg_ = false;
		emg_clear_cycles_ = 0;
		dssp_rs232_drv_module_set_drive_err_reset();
		usleep(1000);
		// 모터 에러로 멈춰 둔 상태, 서보 스위치 OFF, 전원 보드 끊김이면 비상정지가 풀려도 켜지 않는다
		const char * blocked = ServoBlockedReason();
		if(blocked != nullptr)
		{
			RCLCPP_WARN(this->get_logger(), "비상정지가 풀렸지만 서보를 켜지 않습니다: %s", blocked);
			return;
		}
		dssp_rs232_drv_module_set_velocitymode();
		usleep(10000);
		dssp_rs232_drv_module_set_servo(1);
		RCLCPP_INFO(this->get_logger(), "비상정지가 풀려 서보를 다시 켭니다");
	}

	// 비상정지 뒤 명령 잠금과 범퍼 정지 (motion_guard.hpp)
	motion_guard::EmergencyHold emergency_hold_;
	motion_guard::BumperGuard bumper_guard_;
	motion_guard::JoystickInput joystick_;
	// 진행 방향 범퍼가 눌리면 그쪽 명령을 막는다. 구동 보드는 범퍼로 서보를 끄지 않는다 (tetra_util bumper_guard.cpp)
	bool bumper_stop_ = true;
	rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr safety_parameter_callback_;

	void SetupSafetyParameters()
	{
		bumper_stop_ = this->declare_parameter("bumper_stop", true);
		motion_guard::JoystickLimits limits;
		limits.max_linear = m_dMaxLinearVelocity;
		limits.max_angular = m_dMaxAngularVelocity;
		limits.deadman_button = static_cast<int>(this->declare_parameter("joy_deadman_button", -1));
		const motion_guard::JoyProfile profile = DeclareJoyProfile();
		motion_guard::DualSenseLimits dualsense;
		// DualSense 속도: 스틱 끝까지 밀었을 때 값. 터보(R1)는 joy_turbo_scale 배(1~3). 모두 max_*_velocity 를 넘지 않는다
		dualsense.linear_speed = this->declare_parameter("joy_linear_speed", dualsense.linear_speed);
		dualsense.angular_speed = this->declare_parameter("joy_angular_speed", dualsense.angular_speed);
		dualsense.turbo_scale = this->declare_parameter("joy_turbo_scale", dualsense.turbo_scale);
		dualsense.max_linear = m_dMaxLinearVelocity;
		dualsense.max_angular = m_dMaxAngularVelocity;
		// 컨트롤러가 빠지면 joy 노드는 0 을 내지 않고 발행을 멈춘다. 이만큼 /joy 가 없으면 조이스틱 명령을 0 으로 둔다
		const double joy_timeout = this->declare_parameter("joy_timeout", 0.5);
		joystick_ = motion_guard::JoystickInput(profile, limits, dualsense, joy_timeout);
		// 도킹 등에서 잠깐 끌 수 있게 실행 중에도 바꿀 수 있다 (ros2 param set /tetra_wheel_driver bumper_stop false)
		safety_parameter_callback_ = this->add_post_set_parameters_callback(
			std::bind(&TETRAWheelDriver::OnSafetyParametersSet, this, std::placeholders::_1));
		const std::string deadman = profile == motion_guard::JoyProfile::kDualSense ? "L1"
			: (limits.deadman_button < 0 ? "끔" : std::to_string(limits.deadman_button));
		RCLCPP_INFO(this->get_logger(), "범퍼 정지: %s, 조이스틱: %s (데드맨 %s, /joy 가 %.1f초 끊기면 정지)", bumper_stop_ ? "켬" : "끔",
			motion_guard::JoyProfileName(profile), deadman.c_str(), joy_timeout);
	}

	// joy_profile: logitech(기본, joy_node·예전 배치) | dualsense(game_controller_node, L1 데드맨). 모르는 값이면 logitech
	motion_guard::JoyProfile DeclareJoyProfile()
	{
		const std::string name = this->declare_parameter("joy_profile", std::string("logitech"));
		motion_guard::JoyProfile profile = motion_guard::JoyProfile::kLogitech;
		if(!motion_guard::ParseJoyProfile(name, profile))
		{
			RCLCPP_WARN(this->get_logger(), "joy_profile '%s' 을 모릅니다 (logitech | dualsense). logitech 으로 읽습니다", name.c_str());
		}
		return profile;
	}

	// 움직이던 조이스틱의 /joy 가 끊기면(컨트롤러 꺼짐·블루투스 끊김·joy 노드 종료) 바퀴 명령을 0 으로 둔다
	void StopIfJoystickStale()
	{
		if(!joystick_.Expired(SteadySeconds())) return;
		std::lock_guard<std::mutex> lock(mutex_);
		linear = 0.0;
		angular = 0.0;
		RCLCPP_WARN(this->get_logger(), "조이스틱 입력(/joy)이 끊겨 정지합니다. DualSense 는 L1 을 뗐다 다시 눌러야 움직입니다");
	}

	static double SteadySeconds()
	{
		return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
	}

	void OnSafetyParametersSet(const std::vector<rclcpp::Parameter> & parameters)
	{
		for(const rclcpp::Parameter & parameter : parameters)
		{
			if(parameter.get_name() != "bumper_stop") continue;
			bumper_stop_ = parameter.as_bool();
			if(!bumper_stop_) bumper_guard_.Clear();
			RCLCPP_WARN(this->get_logger(), "범퍼 정지를 %s", bumper_stop_ ? "켭니다" : "끕니다");
		}
	}

	// 받은 명령(linear, angular)에서 이번 주기 보드로 보낼 값(control_*)을 만든다.
	// 비상정지 동안과 풀린 뒤 0 명령 전까지는 0, 눌린 범퍼 쪽 명령은 0, 나머지는 상한을 자르고 선속도만 램프를 거친다
	void UpdateControlCommand()
	{
		const motion_guard::Command received{linear, angular};
		switch(emergency_hold_.Update(IsEmergencyStopActive(), received))
		{
			case motion_guard::EmergencyHold::Change::kEngaged:
				RCLCPP_WARN(this->get_logger(), "비상정지: 바퀴 명령을 0 으로 둡니다. 풀린 뒤 0 속도 명령을 받아야 다시 움직입니다");
				break;
			case motion_guard::EmergencyHold::Change::kReleased:
				RCLCPP_INFO(this->get_logger(), "비상정지가 풀리고 0 속도 명령을 받아 주행 명령을 다시 받습니다");
				break;
			default:
				break;
		}
		if(emergency_hold_.Holding())
		{
			control_linear = 0.0;
			control_angular = 0.0;
			return;
		}
		const motion_guard::Command allowed = bumper_guard_.Filter({ClampLinear(linear), ClampAngular(angular)});
		control_linear = motion_guard::RampLinear(allowed.linear, bumper_guard_.FilterRamped(control_linear));
		control_angular = allowed.angular;
	}

	// 범퍼 상태를 새로 읽은 주기에 부른다 ('AA' 응답이 온 주기)
	void UpdateBumperGuard()
	{
		if(!bumper_stop_) return;
		const motion_guard::BumperGuard::Events events = bumper_guard_.Update(m_bumper_data, {linear, angular});
		if(events.front_engaged)
		{
			RCLCPP_WARN(this->get_logger(), "앞 범퍼가 눌려 전진 명령을 막습니다 (bumper_data 0x%X). 범퍼가 풀린 뒤 0 이나 후진 명령을 받으면 풉니다", m_bumper_data);
		}
		if(events.back_engaged)
		{
			RCLCPP_WARN(this->get_logger(), "뒤 범퍼가 눌려 후진 명령을 막습니다 (bumper_data 0x%X). 범퍼가 풀린 뒤 0 이나 전진 명령을 받으면 풉니다", m_bumper_data);
		}
		if(events.front_released) RCLCPP_INFO(this->get_logger(), "앞 범퍼 정지를 풉니다");
		if(events.back_released) RCLCPP_INFO(this->get_logger(), "뒤 범퍼 정지를 풉니다");
	}

	// 일시적인 노이즈로 오탐하지 않도록 구형 ACK 가 연속으로 들어올 때만 비호환으로 판정한다.
	static constexpr int kLegacyAckThreshold = 20;
	int legacy_ack_streak_ = 0;
	bool drive_board_incompatible_ = false;
	bool drive_board_state_published_ = false;

	void PublishDriveBoardIncompatible(bool incompatible)
	{
		if(drive_board_state_published_ && drive_board_incompatible_ == incompatible) return;
		drive_board_incompatible_ = incompatible;
		drive_board_state_published_ = true;

		std_msgs::msg::Bool msg;
		msg.data = incompatible;
		drive_board_incompatible_publisher->publish(msg);
		if(incompatible) {
			RCLCPP_ERROR(this->get_logger(),
				"구동보드가 velocity2 주행 명령을 처리하지 못했습니다 (FLAG_FAIL 응답 02 32 03). 구동보드 모드·에러 상태와 펌웨어 버전을 확인하세요.");
		} else {
			RCLCPP_INFO(this->get_logger(), "구동보드 velocity2 응답 정상");
		}
	}

	void UpdateDriveBoardCompatibility()
	{
		switch(drvm_get_velocity2_response()) {
			case DRVM_RESP_OK:
				legacy_ack_streak_ = 0;
				PublishDriveBoardIncompatible(false);
				break;
			case DRVM_RESP_LEGACY_ACK:
				// 비상정지 동안에는 보드가 주행 명령을 FLAG_FAIL 로 거부하는 것이 정상이다. 이를 세면 버튼을 누를 때마다
				// 관제에 "구동보드가 주행 명령을 처리하지 못합니다" 가 뜬다
				if(IsEmergencyStopActive()) legacy_ack_streak_ = 0;
				else if(++legacy_ack_streak_ >= kLegacyAckThreshold) PublishDriveBoardIncompatible(true);
				break;
			default:
				// 무응답(보드 분리 등)은 보드 버전과 무관하므로 판정을 바꾸지 않는다.
				break;
		}
	}

	// Subscriptions
	rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_subscriber;
	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscriber;
	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscriber2;
	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_manual_subscriber;
	rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr acc_subscriber;
	rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr pose_reset_subscriber;
	rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr servo_on_subscriber;
	rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr power_status_subscriber;

	odom_scale::Scale odom_scale_;
	odom_scale::ScaledOdometry scaled_odometry_;
	std::string odom_scale_file_;
	rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr odom_scale_callback_;

	// 보드 오도메트리에 로봇별 보정 배율을 곱한다 (odom_scale.hpp). 관리자 화면의 보정이 파라미터로 바꾸고 여기서 파일에 남긴다
	void SetupOdomScale()
	{
		const char* home = getenv("HOME");
		odom_scale_file_ = this->declare_parameter("odom_scale_file", std::string(home ? home : "") + "/.config/tetra/wheel_odom_scale.txt");
		if(!odom_scale_file_.empty() && odom_scale::Load(odom_scale_file_, odom_scale_))
		{
			RCLCPP_INFO(this->get_logger(), "바퀴 오도메트리 보정 배율: 직진 %.5f, 회전 %.5f (%s)",
				odom_scale_.linear, odom_scale_.angular, odom_scale_file_.c_str());
		}
		this->declare_parameter("odom_linear_scale", odom_scale_.linear);
		this->declare_parameter("odom_angular_scale", odom_scale_.angular);
		odom_scale_callback_ = this->add_on_set_parameters_callback(
			std::bind(&TETRAWheelDriver::OnOdomScaleParameters, this, std::placeholders::_1));
	}

	rcl_interfaces::msg::SetParametersResult OnOdomScaleParameters(const std::vector<rclcpp::Parameter> & parameters)
	{
		rcl_interfaces::msg::SetParametersResult result;
		result.successful = true;
		odom_scale::Scale next = odom_scale_;
		for(const rclcpp::Parameter & parameter : parameters)
		{
			if(parameter.get_name() != "odom_linear_scale" && parameter.get_name() != "odom_angular_scale") continue;
			const double value = parameter.as_double();
			if(!odom_scale::IsValidScale(value))
			{
				result.successful = false;
				result.reason = "배율은 0.8 ~ 1.2 사이여야 합니다";
				return result;
			}
			(parameter.get_name() == "odom_linear_scale" ? next.linear : next.angular) = value;
		}
		if(next.linear == odom_scale_.linear && next.angular == odom_scale_.angular) return result;
		odom_scale_ = next;
		const bool saved = odom_scale_file_.empty() || odom_scale::Save(odom_scale_file_, odom_scale_);
		RCLCPP_INFO(this->get_logger(), "바퀴 오도메트리 보정 배율을 바꿨습니다: 직진 %.5f, 회전 %.5f%s",
			odom_scale_.linear, odom_scale_.angular, saved ? "" : " (파일에 저장하지 못해 다시 켜면 사라집니다)");
		return result;
	}

	// 보드 좌표(x, y, θ)를 보정 배율을 곱한 좌표로 바꾼다
	void ApplyOdomScale(double * pose)
	{
		const odom_scale::Pose2D board{pose[0], pose[1], pose[2]};
		if(odom_scale_restart)
		{
			scaled_odometry_.Reset(board);
			odom_scale_restart = false;
		}
		const odom_scale::Pose2D scaled = scaled_odometry_.Update(board, odom_scale_);
		pose[0] = scaled.x;
		pose[1] = scaled.y;
		pose[2] = scaled.theta;
	}

	// Kinematics functions
	double distance_to_wheelrotation(double wheel_diameter, double distance)
	{
		return (distance / (M_PI * wheel_diameter));
	}

	double direction_to_diwheelrotation_diff(double wheel_distance, double wheel_diameter, double rad)
	{
		return (wheel_distance / (wheel_diameter * M_PI)) * rad;
	}

	void speed_to_diwheel_rpm(double meter_per_sec, double rad_per_sec, double * left_rpm, double * right_rpm)
	{
		double linearRotate = distance_to_wheelrotation(2.0 * m_dWheel_Radius, meter_per_sec);
		double angularRorate = direction_to_diwheelrotation_diff(m_dWheel_Distance / 2.0, 2.0 * m_dWheel_Radius, rad_per_sec);

		*left_rpm = (linearRotate - angularRorate) * 60.0;
		*right_rpm = (linearRotate + angularRorate) * 60.0;
	}

	double RPM_to_ms(double d_rpm)
	{
		return m_dWheel_Radius * 2.0 * M_PI * (d_rpm / 60.0);
	}

	// 바퀴 속도를 보낸다. 반환: 보드가 아무 응답도 하지 않았으면 false (그 주기의 나머지 읽기를 건너뛴다)
	bool SetMoveCommand(double fLinear_vel, double fAngular_vel)
	{
		double Left_Wheel_vel = 0.0;
		double Right_Wheel_vel = 0.0;
		speed_to_diwheel_rpm(fLinear_vel, fAngular_vel, &Left_Wheel_vel, &Right_Wheel_vel);

		int iData1 = 1000.0 * RPM_to_ms(Left_Wheel_vel);
		int iData2 = 1000.0 * RPM_to_ms(Right_Wheel_vel);
		// 보드가 재는 바퀴 속도. 응답 형식상 받기만 하고 쓰지 않는다
		double measured_left = 0.0, measured_right = 0.0;
		int ret = dssp_rs232_drv_module_set_velocity2(iData1, iData2, &m_dX_pos, &m_dY_pos, &m_dTheta, &measured_left, &measured_right, &m_bumper_data, &m_emg_state);
		UpdateDriveBoardCompatibility();
		if(ret == RS232_NO_REPLY) return false;
		if(ret != -2) return true;
		if(dssp_rs232_drv_module_read_bumper_emg(&m_bumper_data, &m_emg_state, &m_left_error_code, &m_right_error_code) == RS232_NO_REPLY) return false;
		
		// 에러가 있으면 일단 서보를 끈다. 다시 켤지는 메인 루프의 HandleMotorErrors 가 정한다
		if(m_left_error_code != kMotorErrorNone || m_right_error_code != kMotorErrorNone)
		{
			usleep(1000);
			dssp_rs232_drv_module_set_servo(0); // Servo Off
		}
		return true;
	}
	
	// Callbacks
	void velCallback(const geometry_msgs::msg::Twist::SharedPtr vel)
	{
		std::unique_lock<std::mutex> lock(mutex_);
		if(m_bpending_) return;
		linear = vel->linear.x;
		angular = vel->angular.z;
		MarkVelocityCommand();
	}

	void velCallback2(const geometry_msgs::msg::Twist::SharedPtr vel)
	{
		std::lock_guard<std::mutex> lock(mutex_);
		m_bpending_ = true;
		linear = vel->linear.x;
		angular = vel->angular.z;
		MarkVelocityCommand();

		if(linear == 0.0 && angular == 0.0)
		{
			m_bpending_ = false;
		}
	}

	void Manual_velCallback(const geometry_msgs::msg::Twist::SharedPtr vel)
	{
		linear = vel->linear.x;
		angular = vel->angular.z;
		MarkVelocityCommand();
	}
	
	void accelCallback(const std_msgs::msg::Int32::SharedPtr msg)
	{
		int m_iAccel_data = msg->data;
		if(m_old_accel_data != m_iAccel_data)
		{
			dssp_rs232_drv_module_set_parameter(6, m_iAccel_data);
			m_old_accel_data = m_iAccel_data;
		}
	}

	// 조이스틱 (joystick_profiles.hpp: Logitech JoystickMapper | DualSense). 움직일 때만 다른 명령을 덮고, 손을 떼면 0 을 한 번 보낸 뒤 손을 놓는다
	void joyCallback(const sensor_msgs::msg::Joy::SharedPtr joy)
	{
		const motion_guard::JoystickMapper::Result result = joystick_.Update(joy->axes, joy->buttons, SteadySeconds());
		if(result.enabled_changed)
		{
			RCLCPP_INFO(this->get_logger(), "조이스틱 주행을 %s", joystick_.Enabled() ? "켭니다" : "끕니다");
		}
		if(!result.publish) return;
		linear = result.command.linear;
		angular = result.command.angular;
		MarkVelocityCommand();
	}

	void pose_resetCallback(const std_msgs::msg::Int32::SharedPtr msg)
	{
		if(msg->data != 1) return;
		dssp_rs232_drv_module_reset_odometry();
		// 보드 오도메트리가 0 으로 돌아가므로 속도 계산 기준도 새로 잡는다.
		// 예전에는 first 를 세우지 않아 다음 주기 twist 가 (0 - 이전 위치) / dt 로 튀었다 (5 m 에서 리셋하면 약 -150 m/s)
		RestartOdometryBaseline();
	}

	// 보드 오도메트리가 0 부터 다시 시작한다 (pose_reset, 보드 초기화·재시작). 다음 주기는 기준만 잡고 /odom 을 내지 않는다
	void RestartOdometryBaseline()
	{
		first = true;
		odom_scale_restart = true;
		board_pose_valid_ = false;
	}

	// 보드가 순간 정전으로 다시 켜졌는지 (motion_guard::LooksLikeBoardRestart). 보드 좌표(m, rad)로 본다
	bool DetectBoardRestart(const odom_scale::Pose2D & board)
	{
		const odom_scale::Pose2D previous = last_board_pose_;
		const bool restarted = board_pose_valid_ && motion_guard::LooksLikeBoardRestart(previous, board);
		last_board_pose_ = board;
		board_pose_valid_ = true;
		if(restarted)
		{
			RCLCPP_WARN(this->get_logger(), "구동보드 오도메트리가 (%.2f m, %.2f m, %.0f°) 에서 원점으로 돌아갔습니다. 보드가 다시 켜진 것으로 보고 다시 초기화합니다",
				previous.x, previous.y, previous.theta * 180.0 / M_PI);
		}
		return restarted;
	}

	odom_scale::Pose2D last_board_pose_;
	bool board_pose_valid_ = false;

	// /servo_on: 1 = 속도 모드로 서보 ON, 2 = 서보 OFF, 3 = 위치 모드로 서보 ON (웹 서보 버튼, 전원 드라이버가 끊김 동안 2)
	void servo_onCallback(const std_msgs::msg::Int32::SharedPtr msg)
	{
		if(msg->data == 1 || msg->data == 3) EnergizeServoOnRequest(msg->data == 3);
		else if(msg->data == 2) ReleaseServoOnRequest();
	}

	// 운영자가 서보를 켰다: 멈춰 둔 고장·서보 OFF 요청을 풀고 켠다. 반환: 보드 응답 (servo 명령)
	int EnergizeServoOnRequest(bool position_mode)
	{
		ClearFaultLatch();
		servo_off_requested_ = false;
		bPosition_mode_flag = position_mode;
		if(position_mode) dssp_rs232_drv_module_set_positionmode();
		else dssp_rs232_drv_module_set_velocitymode();
		usleep(10000);
		return dssp_rs232_drv_module_set_servo(1);
	}

	// 운영자(웹 서보 버튼·웹 비상정지)나 전원 드라이버가 서보를 껐다. 다시 켜라는 요청이 올 때까지 드라이버가 스스로 켜지 않는다
	int ReleaseServoOnRequest()
	{
		servo_off_requested_ = true;
		return dssp_rs232_drv_module_set_servo(0);
	}

	void power_statusCallback(const std_msgs::msg::Int32::SharedPtr msg)
	{
		if(msg->data == kPowerBoardNoResponse)
		{
			if(!power_board_down_) RCLCPP_ERROR(this->get_logger(), "전원 보드가 응답하지 않아 서보를 끕니다. 다시 붙어도 서보는 운영자가 켤 때까지 꺼 둡니다");
			power_board_down_ = true;
			dssp_rs232_drv_module_set_servo(0);
			return;
		}
		// 전원 드라이버는 보드를 읽은 주기에만 0 이상을 보낸다
		if(msg->data >= 0 && power_board_down_)
		{
			power_board_down_ = false;
			RCLCPP_INFO(this->get_logger(), "전원 보드가 다시 응답합니다");
		}
	}

	// 보드 초기화. 펌웨어를 새로 올린 보드는 속도 모드가 아닌 상태로 부팅해 velocity2 를 FLAG_FAIL(02 32 03)로 거부하므로 서보 ON 전에 모드를 명시한다.
	// 서보는 켜도 될 때만 켠다 (ServoBlockedReason). 예전에는 재연결할 때마다 무조건 켜서 모터 고장으로 멈춰 둔 서보, 꺼 둔 서보 스위치,
	// 비상정지로 푼 서보, 전원 보드 끊김·웹 비상정지로 끈 서보가 다시 켜졌다.
	// 반환: 보드가 응답했으면 true. 응답이 없으면(꺼짐) 나머지 명령을 보내지 않는다 (명령마다 0.2초씩 기다린다)
	bool InitDriveBoard()
	{
		const int reset_ret = dssp_rs232_drv_module_set_drive_err_reset();
		if(reset_ret == RS232_NO_REPLY || reset_ret == -2) return false;
		usleep(10000);
		dssp_rs232_drv_module_set_parameter(6, m_old_accel_data);
		usleep(10000);
		dssp_rs232_drv_module_set_velocitymode();
		bPosition_mode_flag = false;
		usleep(10000);
		// 서보 스위치 상태를 먼저 읽는다. 예전 m_bflag_bumper(스위치로 서보를 끈 상태)가 남아 있으면 스위치 처리가 어긋난다
		if(dssp_rs232_drv_module_read_bumper_emg(&m_bumper_data, &m_emg_state, &m_left_error_code, &m_right_error_code) != 0)
		{
			// 스위치를 모르면 켜지 않는다. 다음에 스위치가 ON 으로 읽히면 FollowServoSwitch 가 켠다
			m_bflag_bumper = true;
			RCLCPP_WARN(this->get_logger(), "보드 초기화: 서보 스위치 상태를 읽지 못해 서보를 아직 켜지 않습니다");
			return true;
		}
		m_bflag_bumper = !IsServoEnabled(m_bumper_data);
		const char * blocked = ServoBlockedReason();
		if(blocked != nullptr)
		{
			RCLCPP_WARN(this->get_logger(), "보드 초기화: 서보를 켜지 않습니다 (%s)", blocked);
			return true;
		}
		dssp_rs232_drv_module_set_servo(1);
		usleep(10000);
		return true;
	}

	// 뒤쪽 서보 스위치(bumper_data 0x02)를 따른다: 스위치를 끄면 서보를 끄고 에러를 지우며, 켜면 서보를 켠다 (켜도 될 때만)
	void FollowServoSwitch()
	{
		// 비상정지로 서보를 푼 동안(emg_releases_servo)은 스위치 처리를 풀린 뒤로 미룬다
		if(IsServoReleasedByEmergencyStop()) return;
		if(!IsServoEnabled(m_bumper_data))
		{
			if(m_bflag_bumper) return;
			printf("!! SERVO OFF !! \n");
			dssp_rs232_drv_module_set_servo(0);
			usleep(1000);
			dssp_rs232_drv_module_set_drive_err_reset();
			usleep(1000);
			m_bflag_bumper = true;
			return;
		}
		if(!m_bflag_bumper) return;
		m_bflag_bumper = false;
		const char * blocked = ServoBlockedReason();
		if(blocked != nullptr)
		{
			RCLCPP_WARN(this->get_logger(), "서보 스위치가 켜졌지만 서보를 켜지 않습니다: %s", blocked);
			return;
		}
		printf("!! SERVO ON !! \n");
		dssp_rs232_drv_module_set_servo(1);
	}

	// 파라미터 쓰기·모드 바꾸기는 서보를 껐다 켠다. 바퀴에 속도를 주는 중이면 그 사이 바퀴가 풀렸다 다시 잡히므로 받지 않는다
	bool RefuseServoToggle(const char * service_name, bool must_be_idle)
	{
		if(!must_be_idle || AreWheelsIdle()) return false;
		RCLCPP_WARN(this->get_logger(), "%s 거부: 바퀴에 속도를 주는 중입니다. 로봇을 세운 뒤 다시 요청하세요", service_name);
		return true;
	}

	// 서보를 껐다가 켜도 될 때만 다시 켠다
	void RestoreServoAfterToggle(const char * service_name)
	{
		const char * blocked = ServoBlockedReason();
		if(blocked == nullptr)
		{
			dssp_rs232_drv_module_set_servo(1);
			return;
		}
		RCLCPP_WARN(this->get_logger(), "%s 뒤 서보를 다시 켜지 않습니다: %s", service_name, blocked);
	}

private:
	rclcpp::Service<interfaces::srv::ParameterRead>::SharedPtr parameter_read_srv;
	rclcpp::Service<interfaces::srv::PowerVersionRead>::SharedPtr drive_version_read_srv;
	rclcpp::Service<interfaces::srv::ParameterWrite>::SharedPtr parameter_write_srv;
	rclcpp::Service<interfaces::srv::SetMoveMode>::SharedPtr set_move_mode_srv;
	rclcpp::Service<interfaces::srv::LinearPositionMove>::SharedPtr linear_position_move_srv;
	rclcpp::Service<interfaces::srv::AngularPositionMove>::SharedPtr angular_position_move_srv;
	rclcpp::Service<interfaces::srv::Servo>::SharedPtr servo_srv;
	rclcpp::Service<interfaces::srv::BoardRawCommand>::SharedPtr raw_command_srv;

	// spin_some 으로 폴링 루프 안에서 불리므로 폴링 패킷과 섞이지 않는다 (tetra_serial/raw_command_service.hpp).
	// 바퀴에 속도를 주는 중이면 거부한다: 응답을 기다리는 동안(최대 2초) 속도 명령이 나가지 않아 마지막 속도로 계속 간다
	void Raw_Command(const std::shared_ptr<interfaces::srv::BoardRawCommand::Request> request, const std::shared_ptr<interfaces::srv::BoardRawCommand::Response> response)
	{
		const bool wheels_idle = linear == 0.0 && angular == 0.0 && control_linear == 0.0 && control_angular == 0.0;
		tetra_serial::HandleRawCommand(*request, *response, dssp_rs232_drv_module_raw_exchange,
			wheels_idle, "wheels are being driven; stop the robot first");
		RCLCPP_WARN(this->get_logger(), "raw_command: %zu bytes sent, %zu bytes received, %s",
			response->sent.size(), response->reply.size(), response->message.c_str());
	}

	// 응답 문자열 "12605130" = 보드 종류 1, 2026-05-13, 버전 0 → 필드마다 숫자 한 자리씩 담는다
	bool Drive_Version_Read_Command(const std::shared_ptr<interfaces::srv::PowerVersionRead::Request> request, const std::shared_ptr<interfaces::srv::PowerVersionRead::Response> response)
	{
		(void)request;
		char version[DRVM_VERSION_LENGTH + 1] = {0};
		response->command_result = (dssp_rs232_drv_module_read_version(version) == 0);
		if(!response->command_result) return true;

		response->d0_board_type = version[0] - '0';
		response->d1_year2 = version[1] - '0';
		response->d2_year1 = version[2] - '0';
		response->d3_month2 = version[3] - '0';
		response->d4_month1 = version[4] - '0';
		response->d5_day2 = version[5] - '0';
		response->d6_day1 = version[6] - '0';
		response->d7_ver = version[7] - '0';
		return true;
	}

	bool Parameter_Read_Command(const std::shared_ptr<interfaces::srv::ParameterRead::Request> request, const std::shared_ptr<interfaces::srv::ParameterRead::Response> response)
	{
		response->command_result = (dssp_rs232_drv_module_read_parameter(request->num, &m_iParam) == 0);
		// 읽기에 실패하면 이전 값이 남아 있으므로 돌려주지 않는다
		response->data = response->command_result ? m_iParam : 0;
		return true;
	}

	bool Parameter_Write_Command(const std::shared_ptr<interfaces::srv::ParameterWrite::Request> request, const std::shared_ptr<interfaces::srv::ParameterWrite::Response> response)
	{
		response->command_result = false;
		if(RefuseServoToggle("param_write_cmd", true)) return true;
		dssp_rs232_drv_module_set_servo(0);
		usleep(10000);
		const int ret = dssp_rs232_drv_module_set_parameter(request->num, request->data);
		usleep(10000);
		// 서보를 켜면 안 되는 상태(모터 에러 정지, 서보 스위치 OFF, 서보 OFF 요청 등)면 파라미터만 쓰고 꺼 둔다
		RestoreServoAfterToggle("param_write_cmd");
		usleep(10000);
		response->command_result = (ret == 0);
		return true;
	}

	// 웹 API 는 보드 위치 제어 이동(linear_move_cmd)을 멈출 때 mode 0(속도 모드)을 보낸다 (board-position-move.ts).
	// 그래서 위치 모드에서 속도 모드로 돌아가는 요청은 받는다: 위치 이동 중 바퀴가 도는 것은 이 드라이버의 속도 명령과 무관하다
	bool Movemode_Change_Command(const std::shared_ptr<interfaces::srv::SetMoveMode::Request> request, const std::shared_ptr<interfaces::srv::SetMoveMode::Response> response)
	{
		const bool to_position_mode = (request->mode == 1);
		response->command_result = false;
		if(RefuseServoToggle("mode_change_cmd", !bPosition_mode_flag)) return true;
		const char * blocked = ServoBlockedReason();
		if(to_position_mode && blocked != nullptr)
		{
			// 위치 모드는 서보가 켜져야 쓸 수 있다
			RCLCPP_WARN(this->get_logger(), "mode_change_cmd 거부: 위치 모드로 바꾸려면 서보를 켤 수 있어야 합니다 (%s)", blocked);
			return true;
		}
		bPosition_mode_flag = to_position_mode;
		dssp_rs232_drv_module_set_servo(0);
		usleep(10000);
		const int ret = to_position_mode ? dssp_rs232_drv_module_set_positionmode() : dssp_rs232_drv_module_set_velocitymode();
		usleep(10000);
		RestoreServoAfterToggle("mode_change_cmd");
		usleep(10000);
		response->command_result = (ret == 0);
		return true;
	}

	bool Linear_Move_Command(const std::shared_ptr<interfaces::srv::LinearPositionMove::Request> request, const std::shared_ptr<interfaces::srv::LinearPositionMove::Response> response)
	{
		response->command_result = (dssp_rs232_drv_module_set_position(0, 0, request->linear_position) == 0);
		return true;
	}

	bool Angular_Move_Command(const std::shared_ptr<interfaces::srv::AngularPositionMove::Request> request, const std::shared_ptr<interfaces::srv::AngularPositionMove::Response> response)
	{
		response->command_result = (dssp_rs232_drv_module_set_position(2, 0, request->angular_degree) == 0);
		return true;
	}

	bool Servo_Command(const std::shared_ptr<interfaces::srv::Servo::Request> request, const std::shared_ptr<interfaces::srv::Servo::Response> response)
	{
		const int ret = (request->data == 1) ? EnergizeServoOnRequest(false) : ReleaseServoOnRequest();
		response->command_result = (ret == 0);
		return true;
	}
};

// EKF(ekf_m.yaml)가 바퀴와 IMU 의 회전 속도를 섞을 때 쓰는 공분산.
// 실측(2026-11-17 자동 탐사 5분, 누적 회전 2000°)에서 주행 중 바퀴 회전은 SLAM 대비 RMS 3.8° 로 정확했고,
// iAHRS 자이로는 주행 진동으로 0.2~0.4°/s 흐르고 반시계 회전을 2.5% 적게 재 같은 구간에서 57° 틀어졌다.
// 그래서 주행 중 회전 분산을 IMU(약 1e-4)보다 100배 작게 줘 방향은 바퀴가 잡고, 바퀴가 끊기면(발행 중단) IMU 로 이어 간다.
// 바닥이 미끄러워 바퀴가 헛도는 현장에서는 이 값을 키워 IMU 비중을 올린다.
// 바퀴가 서 있을 때는 로봇이 돌고 있지 않은 것이 확실하므로 더 작게 줘, 자이로 영점 오차로 방향이 흘러가지 않게 한다.
// publish_odom_covariance 를 켠 모델만 쓴다 (EKF 설정이 이 값에 맞춰져 있어야 한다. tetra_bringup/params/ekf_m.yaml)
static void FillOdometryCovariance(nav_msgs::msg::Odometry & odom)
{
	if(!m_bPublishOdomCovariance) return;
	constexpr double kStandstillVelocity = 1e-4;
	constexpr double kStandstillYawRateVariance = 1e-9;
	const bool standing_still = std::fabs(odom.twist.twist.linear.x) < kStandstillVelocity
		&& std::fabs(odom.twist.twist.angular.z) < kStandstillVelocity;
	constexpr double kPositionVariance = 1e-3;       // (m)^2
	constexpr double kYawVariance = 3e-2;            // (rad)^2
	constexpr double kLinearVelocityVariance = 1e-3; // (m/s)^2
	constexpr double kLateralVelocityVariance = 1e-4; // 차동 구동은 옆으로 가지 않는다
	constexpr double kYawRateVariance = 1e-6;        // (rad/s)^2
	constexpr double kUnusedVariance = 1e6;          // z, roll, pitch 는 재지 않는다

	odom.pose.covariance.fill(0.0);
	odom.pose.covariance[0] = kPositionVariance;
	odom.pose.covariance[7] = kPositionVariance;
	odom.pose.covariance[14] = kUnusedVariance;
	odom.pose.covariance[21] = kUnusedVariance;
	odom.pose.covariance[28] = kUnusedVariance;
	odom.pose.covariance[35] = kYawVariance;

	odom.twist.covariance.fill(0.0);
	odom.twist.covariance[0] = kLinearVelocityVariance;
	odom.twist.covariance[7] = kLateralVelocityVariance;
	odom.twist.covariance[14] = kUnusedVariance;
	odom.twist.covariance[21] = kUnusedVariance;
	odom.twist.covariance[28] = kUnusedVariance;
	odom.twist.covariance[35] = standing_still ? kStandstillYawRateVariance : kYawRateVariance;
}

static double NormalizeAngle(double angle)
{
	return std::atan2(std::sin(angle), std::cos(angle));
}

// 노드가 어떤 경로로 끝나든(정상 종료, 예외) 바퀴를 세운 뒤 서보를 끈다.
// 서보만 끄면 모터가 풀려 경사에서 굴러갈 수 있으므로 먼저 0 속도를 보낸다
struct StopMotorsOnExit
{
	~StopMotorsOnExit()
	{
		double x = 0.0, y = 0.0, theta = 0.0, vl = 0.0, vr = 0.0;
		int bumper = 0, emg = 0;
		dssp_rs232_drv_module_set_velocity2(0, 0, &x, &y, &theta, &vl, &vr, &bumper, &emg);
		usleep(10000);
		dssp_rs232_drv_module_set_servo(0);
		printf("Servo Off ! \n");
		usleep(10000);
		dssp_rs232_drv_module_destroy();
		printf("RS232 Disconnect ! \n");
	}
};

// 연속으로 이만큼 읽기에 실패하면 보드가 끊긴 것으로 보고 포트를 다시 연다.
// 읽기가 바로 실패하면(USB 분리) 30Hz 로 약 0.5초, 보드가 꺼져 읽기마다 0.2초를 기다리면 약 3.5초
constexpr int kDisconnectedReadFailures = 15;
constexpr double kReconnectIntervalSec = 2.0;

// 구동보드 연결 상태
struct DriveBoardLink
{
	int consecutive_read_failures = 0;
	bool disconnected = false;
	// 보드 초기화(InitDriveBoard)를 다시 해야 한다: 시작할 때 보드가 답하지 않았거나, 끊겼다 돌아왔거나, 보드가 다시 켜졌다
	bool init_pending = false;
	std::chrono::steady_clock::time_point last_reconnect_attempt = std::chrono::steady_clock::now();
	std::chrono::steady_clock::time_point last_init_attempt = std::chrono::steady_clock::now();
};

static void PublishBoardState(TETRAWheelDriver & node)
{
	std_msgs::msg::Int32 emg_state;
	emg_state.data = m_emg_state;
	node.emg_publisher->publish(emg_state);

	std_msgs::msg::Int32 bumper_data;
	bumper_data.data = m_bumper_data;
	node.bumper_publisher->publish(bumper_data);

	std_msgs::msg::Int32 left_error_code;
	std_msgs::msg::Int32 right_error_code;
	left_error_code.data = m_left_error_code;
	right_error_code.data = m_right_error_code;
	node.left_error_code_publisher->publish(left_error_code);
	node.right_error_code_publisher->publish(right_error_code);
}

// 오도메트리를 읽은 주기. 끊김에서 돌아왔거나 보드가 다시 켜졌으면 오도메트리 기준을 새로 잡고 보드를 다시 초기화한다.
// 예전에는 포트를 다시 연 순간에만 초기화해서, 그때 보드가 꺼져 있었으면 나중에 켜져도 서보·속도 모드가 설정되지 않았다
static void OnBoardAnswered(TETRAWheelDriver & node, DriveBoardLink & link, const odom_scale::Pose2D & board_pose)
{
	bool restart_odometry = false;
	if(link.disconnected)
	{
		RCLCPP_INFO(node.get_logger(), "구동보드 통신이 복구되었습니다. 보드를 다시 초기화합니다");
		link.init_pending = true;
		restart_odometry = true;
	}
	link.consecutive_read_failures = 0;
	link.disconnected = false;
	if(node.DetectBoardRestart(board_pose))
	{
		link.init_pending = true;
		restart_odometry = true;
	}
	if(restart_odometry) node.RestartOdometryBaseline();

	if(!link.init_pending || TETRAWheelDriver::SecondsSince(link.last_init_attempt) < kReconnectIntervalSec) return;
	link.last_init_attempt = std::chrono::steady_clock::now();
	link.init_pending = !node.InitDriveBoard();
}

// 오도메트리를 못 읽은 주기. 이어지면 끊김으로 보고 포트를 다시 연다 (초기화는 보드가 다시 답할 때 OnBoardAnswered 가 한다)
static void OnBoardReadFailed(TETRAWheelDriver & node, DriveBoardLink & link)
{
	if(++link.consecutive_read_failures < kDisconnectedReadFailures) return;
	if(!link.disconnected)
	{
		RCLCPP_ERROR(node.get_logger(), "구동보드 응답이 없습니다 (%s). 오도메트리 발행을 멈추고 포트를 다시 엽니다", port);
		link.disconnected = true;
	}
	if(TETRAWheelDriver::SecondsSince(link.last_reconnect_attempt) < kReconnectIntervalSec) return;
	link.last_reconnect_attempt = std::chrono::steady_clock::now();
	// USB 를 뺐다 꽂으면 예전 fd 로는 계속 실패하므로 포트를 새로 연다
	dssp_rs232_drv_module_create(port, 200);
}

// 바퀴 명령을 보내고 범퍼·비상정지·에러 상태를 읽은 뒤, 그에 따라 범퍼 정지와 서보를 처리한다
static void DriveAndFollowBoardState(TETRAWheelDriver & node)
{
	bool state_read = false;
	if(node.IsServoReleasedByEmergencyStop())
	{
		// 서보를 푼 동안에는 주행 명령을 보내지 않는다 (보드가 거부하고, 구형 보드는 그 응답을 기다리느라 루프가 느려진다).
		// 버튼 상태만 계속 읽는다
		control_linear = 0.0;
		control_angular = 0.0;
		state_read = (dssp_rs232_drv_module_read_bumper_emg(&m_bumper_data, &m_emg_state, &m_left_error_code, &m_right_error_code) == 0);
	}
	else if(!bPosition_mode_flag)
	{
		// 보드가 답하지 않았으면 나머지 명령도 0.2초씩 기다리기만 하므로 이번 주기는 여기서 끝낸다
		if(!node.SetMoveCommand(control_linear, control_angular)) return;
		state_read = (dssp_rs232_drv_module_read_bumper_emg(&m_bumper_data, &m_emg_state, &m_left_error_code, &m_right_error_code) == 0);
	}
	// 'AA' 를 못 읽은 주기의 bumper_data 는 velocity2 응답 값이라 범퍼 판단에 쓰지 않는다
	if(state_read) node.UpdateBumperGuard();

	node.UpdateEmergencyServoRelease();
	// 비상정지로 서보를 푼 동안 에러를 리셋하고 서보를 다시 켜면 버튼을 누른 채로 모터에 힘이 들어간다
	if(!node.IsServoReleasedByEmergencyStop()) node.HandleMotorErrors(m_left_error_code, m_right_error_code);
	node.FollowServoSwitch();
}

// 오도메트리를 읽은 주기에만 부른다. 읽지 못한 주기에 예전 위치를 새 시각으로 내보내면 EKF 가 멈춰 있는 것으로 착각한다
static void PublishOdometry(TETRAWheelDriver & node)
{
	if(first)
	{
		node.current_time = node.now();
		node.last_time = node.current_time;
		for(int i = 0; i < 3; i++) prev_coordinates[i] = coordinates[i];
		first = false;
	}
	else 
	{
		node.current_time = node.now();
		dt = (node.current_time - node.last_time).seconds();
		if(dt > 0.0001)
		{
			// twist 는 child_frame_id(base_footprint) 기준이어야 한다. odom 좌표 변화량을 로봇 기준으로 돌린다.
			// 예전에는 odom 기준 dx/dt, dy/dt 를 그대로 넣어 로봇이 90° 방향일 때 EKF 가 옆으로 가는 것으로 받았다
			const double dx = coordinates[0] - prev_coordinates[0];
			const double dy = coordinates[1] - prev_coordinates[1];
			// 각도가 359.9° → 0° 로 넘어갈 때 한 주기 각속도가 튀지 않도록 차이를 -π~π 로 맞춘다
			const double dtheta = NormalizeAngle(coordinates[2] - prev_coordinates[2]);
			const double heading = coordinates[2];
			velocity[0] = (std::cos(heading) * dx + std::sin(heading) * dy) / dt;
			velocity[1] = (-std::sin(heading) * dx + std::cos(heading) * dy) / dt;
			velocity[2] = dtheta / dt;
			for(int i = 0; i < 3; i++) prev_coordinates[i] = coordinates[i];
		}

		tf2::Quaternion q;
		q.setRPY(0.0, 0.0, coordinates[2]);

		if(!m_bEKF_option)
		{
			geometry_msgs::msg::TransformStamped odom_trans;
			odom_trans.header.stamp = node.current_time;
			odom_trans.header.frame_id = "odom";
			odom_trans.child_frame_id = "base_footprint";
			odom_trans.transform.translation.x = coordinates[0];
			odom_trans.transform.translation.y = coordinates[1];
			odom_trans.transform.translation.z = 0.0;
			odom_trans.transform.rotation.x = q.x();
			odom_trans.transform.rotation.y = q.y();
			odom_trans.transform.rotation.z = q.z();
			odom_trans.transform.rotation.w = q.w();
			node.tf_broadcaster_->sendTransform(odom_trans);
		}
	
		nav_msgs::msg::Odometry odom;
		odom.header.stamp = node.current_time;
		odom.header.frame_id = "odom";
		odom.child_frame_id = "base_footprint";
		odom.pose.pose.position.x = coordinates[0];
		odom.pose.pose.position.y = coordinates[1];
		odom.pose.pose.position.z = 0.0;
		odom.pose.pose.orientation.x = q.x();
		odom.pose.pose.orientation.y = q.y();
		odom.pose.pose.orientation.z = q.z();
		odom.pose.pose.orientation.w = q.w();
		odom.twist.twist.linear.x = velocity[0];
		odom.twist.twist.linear.y = velocity[1];
		odom.twist.twist.linear.z = 0.0;
		odom.twist.twist.angular.z = velocity[2];
		FillOdometryCovariance(odom);
		node.odom_publisher->publish(odom);

		node.last_time = node.current_time;
	}

}

int main(int argc, char * argv[])
{
	rclcpp::init(argc, argv);
	std::signal(SIGINT, signal_handler);
	setvbuf(stdout, NULL, _IONBF, BUFSIZ);
	auto node = std::make_shared<TETRAWheelDriver>();

	if(port[0] == '\0')
	{
		sprintf(port, "/dev/ttyS0");
	}

	if(dssp_rs232_drv_module_create(port, 200) == 0)
	{
		printf("TETRA_Driver_rs232 Port (%s) Open Success\n", port);
	}
	else
	{
		printf("TETRA_Driver_rs232 Port (%s) Open Error!\n", port);
		return -1;
	}

	StopMotorsOnExit stop_motors_on_exit;
	DriveBoardLink link;
	link.init_pending = !node->InitDriveBoard();
	if(link.init_pending) RCLCPP_WARN(node->get_logger(), "구동보드가 응답하지 않습니다. 응답하면 초기화합니다");
	dssp_rs232_drv_module_reset_odometry();
	usleep(10000);
	rclcpp::WallRate loop_rate(30);

	printf("======================================\n");
	printf(" TETRA Wheel Driver Node Started (%s)\n", port);
	printf("======================================\n");

	// 루프 안에서 예외가 나도 스택이 풀려 StopMotorsOnExit 가 바퀴를 세우도록 main 밖으로 내보내지 않는다
	try
	{
		while (rclcpp::ok() && !stop_requested)
		{
			rclcpp::spin_some(node);
			node->StopIfVelocityCommandStale();
			node->StopIfJoystickStale();
			node->UpdateControlCommand();
			PublishBoardState(*node);

			const int odometry_ret = dssp_rs232_drv_module_read_odometry(&m_dX_pos, &m_dY_pos, &m_dTheta);
			const bool odometry_ok = (odometry_ret == 0);
			coordinates[0] = (m_dX_pos / 1000.0);
			coordinates[1] = (m_dY_pos / 1000.0);
			coordinates[2] = m_dTheta * (M_PI / 1800.0);
			if(odometry_ok)
			{
				OnBoardAnswered(*node, link, odom_scale::Pose2D{coordinates[0], coordinates[1], coordinates[2]});
				node->ApplyOdomScale(coordinates);
			}
			else
			{
				OnBoardReadFailed(*node, link);
			}

			// 보드가 답하지 않은 주기(0.2초 타임아웃)는 나머지 읽기를 건너뛴다.
			// 예전에는 꺼진 보드에 읽기마다 0.2초씩 4번 기다려 루프가 약 1Hz 로 떨어지고 spin·끊김 판정도 그만큼 늦었다
			const bool board_silent = (odometry_ret == RS232_NO_REPLY || odometry_ret == -2);
			if(!board_silent) DriveAndFollowBoardState(*node);

			if(odometry_ok) PublishOdometry(*node);
			loop_rate.sleep();
	    }
	}
	catch(const std::exception & e)
	{
		RCLCPP_FATAL(node->get_logger(), "예외로 주행 루프를 멈춥니다: %s", e.what());
	}

	printf("Shutting down TETRA Wheel Driver...\n");
	rclcpp::shutdown();
    return 0;
}
