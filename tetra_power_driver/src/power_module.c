#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include <unistd.h>
#include <termios.h>
#include "power_module.h"
#include "tetra_serial/rs232_common.h"

/* 전원 보드의 ASCII 응답을 읽는다. 성공 0, 실패 -1.
 * 전원 보드는 FLAG 자리에 데이터를 싣는 응답이 있어 FLAG·LRC 는 검사하지 않는다 (예전 동작 유지).
 * get_response_raw 는 읽은 길이를 주는데, 예전에는 그 길이를 그대로 돌려줘서
 * "0 이 성공" 으로 검사하는 호출부(파라미터 저장의 flash 쓰기 등)가 항상 실패로 빠졌다 */
static int read_ascii_reply(int fd, unsigned char *data, size_t size)
{
	return get_response_raw(fd, data, size) > 0 ? 0 : -1;
}

#define COMMAND_REPLY_FLAG_INDEX 1
#define COMMAND_REPLY_MIN_LENGTH 4 /* STX FLAG ETX LRC */

static void log_unexpected_reply(const char *command, const unsigned char *data, int length)
{
	int i;

	printf("[PowerBoard] %s unexpected reply:", command);
	for(i = 0; i < length; i++) printf(" %02X", data[i]);
	printf("\n");
}

/* 값 없이 처리 결과(FLAG)만 오는 명령의 응답을 읽는다. 성공은 02 30 03 33 이다 (실기 M CN 2026-12-14).
 * strict 이면 FLAG_OK 가 아니거나 LRC 가 틀린 응답을 실패(-1)로 돌려준다.
 * 응답 모양을 실기로 확인하지 못한 명령은 strict = 0 으로 두어 예전처럼 성공으로 보되, 다른 응답이 오면 그대로 찍는다.
 * 찍힌 것이 없음을 확인한 명령부터 strict 로 바꾼다 (예전 보드가 다르게 답하면 바퀴 전원·충전 같은 명령이 갑자기 실패가 된다) */
static int read_command_reply(int fd, const char *command, int strict)
{
	unsigned char data[255] = {0};
	int length = get_response_raw(fd, data, sizeof(data));

	if(length <= 0) return -1;
	if(length >= COMMAND_REPLY_MIN_LENGTH && data[COMMAND_REPLY_FLAG_INDEX] == FLAG_OK
		&& data[length - 1] == make_lrc(&data[1], length - 2)) return 0;

	log_unexpected_reply(command, data, length);
	return strict ? -1 : 0;
}

DATA m_data;

int power_init(const char *device, int time_out)
{
	int fd;

	if((fd = open_port(device)) < 0)
	{
		return -1;
	}

	if(set_terminal(fd, 115200, (int)(time_out/100)) != 0)
	{
		close_port(fd);
		return -1;
	}

	memset(&m_data, 0, sizeof(DATA)); //initialize struct

	return fd;
}

void power_deinit(int fd)
{
	close_port(fd);
}

int power_set_light(int fd, int id, int brightness)
{
	int ret;
	int index;
	unsigned char packet_buf[255] = {STX, 'L', 'I'};

	if(fd < 0) return -1;

	index = 3;
	ret = int2str(&packet_buf[index], id);
	if(id == 0)
	{
		ret = 1;
	}
	index += ret;
	packet_buf[index] = ';';
	index++;

	ret = int2str(&packet_buf[index], brightness);
	if(brightness == 0)
	{
		ret = 1;
	}
	index += ret;

	packet_buf[index] = ETX;
	index++;

	packet_buf[index] = make_lrc(&packet_buf[1], index-1);
	index++;

	ret = send_packet(fd, packet_buf, index);
	if(ret <= 0) return -2;
	
	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = read_command_reply(fd, "power_set_light", 0);

	return ret;
}

int power_set_Single_OutputPort(int fd, int id, int value)
{
	int ret;
	int index;
	unsigned char packet_buf[255] = {STX, 'P', 'o'};

	if(fd < 0) return -1;

	index = 3;
	ret = int2str(&packet_buf[index], id);
	if(id == 0)
	{
		ret = 1;
	}
	index += ret;
	packet_buf[index] = ';';
	index++;

	ret = int2str(&packet_buf[index], value);
	if(value == 0)
	{
		ret = 1;
	}
	index += ret;

	packet_buf[index] = ETX;
	index++;

	packet_buf[index] = make_lrc(&packet_buf[1], index-1);
	index++;

	ret = send_packet(fd, packet_buf, index);
	if(ret <= 0) return -2;
	
	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = read_command_reply(fd, "power_set_Single_OutputPort", 0);

	return ret;
}

int power_set_Single_Enable(int fd, int id, int value)
{
	int ret;
	int index;
	unsigned char packet_buf[255] = {STX, 'P', 'e'};

	if(fd < 0) return -1;

	index = 3;
	ret = int2str(&packet_buf[index], id);
	if(id == 0)
	{
		ret = 1;
	}
	index += ret;
	packet_buf[index] = ';';
	index++;

	ret = int2str(&packet_buf[index], value);
	if(value == 0)
	{
		ret = 1;
	}
	index += ret;

	packet_buf[index] = ETX;
	index++;

	packet_buf[index] = make_lrc(&packet_buf[1], index-1);
	index++;

	ret = send_packet(fd, packet_buf, index);
	if(ret <= 0) return -2;
	
	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = read_command_reply(fd, "power_set_Single_Enable", 0);

	return ret;
}

int power_toggle_on(int fd, int id)
{
	int ret;
	int index;
	unsigned char packet_buf[255] = {STX, 'L', 'T'};

	if(fd < 0) return -1;

	index = 3;
	ret = int2str(&packet_buf[index], id);
	if(id == 0)
	{
		ret = 1;
	}
	index += ret;
	
	packet_buf[index] = ETX;
	index++;

	packet_buf[index] = make_lrc(&packet_buf[1], index-1);
	index++;

	ret = send_packet(fd, packet_buf, index);
	if(ret <= 0) return -2;
	
	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = read_command_reply(fd, "power_toggle_on", 0);

	return ret;
}

int power_set_light_toggle(int fd, int de_index, int lightAcc1, int H_brightness, 
							int lightAcc2, int L_brightness)
{
	int ret;
	int index;
	unsigned char packet_buf[255] = {STX, 'L', 'D'};

	if(fd < 0) return -1;

	index = 3;
	ret = int2str(&packet_buf[index], de_index);
	if(de_index == 0)
	{
		ret = 1;
	}
	index += ret;
	packet_buf[index] = ';';
	index++;

	ret = int2str(&packet_buf[index], lightAcc1);
	if(lightAcc1 == 0)
	{
		ret = 1;
	}
	index += ret;
	packet_buf[index] = ';';
	index++;

	ret = int2str(&packet_buf[index], H_brightness);
	if(H_brightness == 0)
	{
		ret = 1;
	}
	index += ret;
	packet_buf[index] = ';';
	index++;

	ret = int2str(&packet_buf[index], lightAcc2);
	if(lightAcc2 == 0)
	{
		ret = 1;
	}
	index += ret;
	packet_buf[index] = ';';
	index++;

	ret = int2str(&packet_buf[index], L_brightness);
	if(L_brightness == 0)
	{
		ret = 1;
	}
	index += ret;
	packet_buf[index] = ETX;
	index++;

	packet_buf[index] = make_lrc(&packet_buf[1], index-1);
	index++;

	ret = send_packet(fd, packet_buf, index);
	if(ret <= 0) return -2;
	
	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = read_command_reply(fd, "power_set_light_toggle", 0);

	return ret;
}

int power_read_bumper(int fd, int *bumper)
{
	int ret;
	unsigned char packet_buf[255] = {STX, 'P', 'B', ETX};
	int bumper_val;
	int binary[16] = {0};

	if(fd < 0) return -1;
	packet_buf[4] = make_lrc(&packet_buf[1], 3);
	ret = send_packet(fd, packet_buf, 5);

	if(ret <= 0) return -2;
	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = read_ascii_reply(fd, packet_buf, sizeof(packet_buf));
	if(ret !=0 ) return ret;

	memset(binary, 0, sizeof(int)*16);
	bumper_val = packet_buf[3];
	decimal2binary(bumper_val, binary);
	bumper[0] = binary[0];
	bumper[1] = binary[1];
	bumper[2] = binary[2];
	bumper[3] = binary[3];
	bumper[4] = binary[4];
	bumper[5] = binary[5];
	bumper[6] = binary[6];
	bumper[7] = binary[7];

	return ret;
}

int power_read_Battery(int fd, double *dbattery, double *dVoltage, double *dCurrent, int *mode_status, int *Input, int *Output)
{
	unsigned char packet_buf[255] = {STX, 'P','V', ETX};
	int ret;
	int  Input_binary[8] = {0,};
	int Output_binary[8] = {0,};

	if(fd < 0) return -1;

	packet_buf[4] = make_lrc(&packet_buf[1], 3);

	ret = send_packet(fd, packet_buf, 5);
	//fflush(fd);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = get_response_length_prefixed(fd, packet_buf, sizeof(packet_buf));
	// 실패한 응답을 해석하면 0·쓰레기 값이 실제 측정값처럼 나간다
	if(ret != 0) return ret;
	
	//Battery Level
	int ibattery = (packet_buf[4] & 0xff) | ((packet_buf[3] << 8) & 0xff00);
	*dbattery = ibattery;

	int iVoltage = (packet_buf[6] & 0xff) | ((packet_buf[5] << 8) & 0xff00);
	*dVoltage = iVoltage / 10.0;

	int iCurrent = (packet_buf[8] & 0xff) | ((packet_buf[7] << 8) & 0xff00);
	*dCurrent = iCurrent / 10.0;
	
	// Charging Mode Status
	*mode_status = (packet_buf[10] & 0xff) | ((packet_buf[9] << 8) & 0xff00);

	//GPIO _add 2021.10.22 wbjin
	int iInput = (packet_buf[12] & 0xff) | ((packet_buf[11] << 8) & 0xff00);
	decimal2binary(iInput, Input_binary);
	int iOutput = (packet_buf[14] & 0xff) | ((packet_buf[13] << 8) & 0xff00);
	decimal2binary(iOutput, Output_binary);
	for(int i=0; i<8; i++)
	{
		Input[i]  = Input_binary[i];
		Output[i] = Output_binary[i];
	}

	return ret;
}

int power_read_tetra(int fd, double *dbattery, double *dVoltage, double *dCurrent, int *mode_status, int *Input, int *Output,double *Ultrasonic)
{
	unsigned char packet_buf[255] = {STX, 'P','Q', ETX};
	int ret;
	int  Input_binary[8] = {0,};
	int Output_binary[8] = {0,};

	if(fd < 0) return -1;

	packet_buf[4] = make_lrc(&packet_buf[1], 3);

	ret = send_packet(fd, packet_buf, 5);
	//fflush(fd);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = get_response_length_prefixed(fd, packet_buf, sizeof(packet_buf));
	// 실패한 응답을 해석하면 0·쓰레기 값이 실제 측정값처럼 나간다
	if(ret != 0) return ret;
	
	//Battery Level
	int ibattery = (packet_buf[4] & 0xff) | ((packet_buf[3] << 8) & 0xff00);
	*dbattery = ibattery;

	int iVoltage = (packet_buf[6] & 0xff) | ((packet_buf[5] << 8) & 0xff00);
	*dVoltage = iVoltage / 10.0;

	int iCurrent = (packet_buf[8] & 0xff) | ((packet_buf[7] << 8) & 0xff00);
	*dCurrent = iCurrent / 10.0;
	
	// Charging Mode Status
	*mode_status = (packet_buf[10] & 0xff) | ((packet_buf[9] << 8) & 0xff00);

	//GPIO _add 2021.10.22 wbjin
	int iInput = (packet_buf[12] & 0xff) | ((packet_buf[11] << 8) & 0xff00);
	decimal2binary(iInput, Input_binary);
	int iOutput = (packet_buf[14] & 0xff) | ((packet_buf[13] << 8) & 0xff00);
	decimal2binary(iOutput, Output_binary);
	for(int i=0; i<8; i++)
	{
		Input[i]  = Input_binary[i];
		Output[i] = Output_binary[i];
	}
	int _m_Sonar_1 = (packet_buf[16] & 0xff) | ((packet_buf[15] << 8) & 0xff00);
	Ultrasonic[1] = _m_Sonar_1 / 1000.0;
	int _m_Sonar_2 = (packet_buf[18] & 0xff) | ((packet_buf[17] << 8) & 0xff00);
	Ultrasonic[2] = _m_Sonar_2 / 1000.0;
	int _m_Sonar_3 = (packet_buf[20] & 0xff) | ((packet_buf[19] << 8) & 0xff00);
	Ultrasonic[3] = _m_Sonar_3 / 1000.0;
	int _m_Sonar_0= (packet_buf[22] & 0xff) | ((packet_buf[21] << 8) & 0xff00);
	Ultrasonic[0] = _m_Sonar_0 / 1000.0;


	return ret;
}

int  power_read_Ultrasonic(int fd,  double *Ultrasonic)
{
	unsigned char packet_buf[255] = {STX, 'P','N', ETX};
	int ret;
	if(fd < 0) return -1;
	packet_buf[4] = make_lrc(&packet_buf[1], 3);
	ret = send_packet(fd, packet_buf, 5);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = get_response_length_prefixed(fd, packet_buf, sizeof(packet_buf));
	// 실패한 응답을 해석하면 0·쓰레기 값이 실제 측정값처럼 나간다
	if(ret != 0) return ret;

	int _m_Sonar_1 = (packet_buf[6] & 0xff) | ((packet_buf[5] << 8) & 0xff00);
	Ultrasonic[1] = _m_Sonar_1 / 1000.0;
	int _m_Sonar_2 = (packet_buf[8] & 0xff) | ((packet_buf[7] << 8) & 0xff00);
	Ultrasonic[2] = _m_Sonar_2 / 1000.0;
	int _m_Sonar_3 = (packet_buf[10] & 0xff) | ((packet_buf[9] << 8) & 0xff00);
	Ultrasonic[3] = _m_Sonar_3 / 1000.0;
	int _m_Sonar_0= (packet_buf[12] & 0xff) | ((packet_buf[11] << 8) & 0xff00);
	Ultrasonic[0] = _m_Sonar_0 / 1000.0;

	return ret;
}


int power_set_Ultrasonic(int fd, int mode)
{
	int ret;
	unsigned char packet_buf[255] = {STX, 'P', 'S'};
	
	if(fd < 0) return -1;

	if(mode == 1)//On
	{
		packet_buf[3] = '1';
	}
	else//Off
	{
		packet_buf[3] = '0';
	}
	packet_buf[4] = ETX;
	packet_buf[5] = make_lrc(&packet_buf[1], 4);

	ret = send_packet(fd, packet_buf, 6);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = read_command_reply(fd, "power_set_Ultrasonic", 0);
	return ret;
}


int  power_data_read(int fd, int *idata_0, int *idata_1, int *idata_2, int *idata_3,int *idata_4, int *idata_5, int *idata_6, int *idata_7, 
                          int *idata_8, int *idata_9, int *idata_10, int *idata_11)
{
	unsigned char packet_buf[255] = {STX, 'P','D', ETX};
	int ret;
	if(fd < 0) return -1;
	packet_buf[4] = make_lrc(&packet_buf[1], 3);
	ret = send_packet(fd, packet_buf, 5);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = get_response_length_prefixed(fd, packet_buf, sizeof(packet_buf));
	// 실패한 응답을 해석하면 0·쓰레기 값이 실제 측정값처럼 나간다
	if(ret != 0) return ret;

	int m_data0 = (packet_buf[4] & 0xff) | ((packet_buf[3] << 8) & 0xff00);
	*idata_0 = m_data0;
	int m_data1 = (packet_buf[6] & 0xff) | ((packet_buf[5] << 8) & 0xff00);
	*idata_1 = m_data1;
	int m_data2 = (packet_buf[8] & 0xff) | ((packet_buf[7] << 8) & 0xff00);
	*idata_2 = m_data2;
	int m_data3 = (packet_buf[10] & 0xff) | ((packet_buf[9] << 8) & 0xff00);
	*idata_3 = m_data3;
	int m_data4 = (packet_buf[12] & 0xff) | ((packet_buf[11] << 8) & 0xff00);
	*idata_4 = m_data4;
	int m_data5 = (packet_buf[14] & 0xff) | ((packet_buf[13] << 8) & 0xff00);
	*idata_5 = m_data5;
	int m_data6 = (packet_buf[16] & 0xff) | ((packet_buf[15] << 8) & 0xff00);
	*idata_6 = m_data6;
	int m_data7 = (packet_buf[18] & 0xff) | ((packet_buf[17] << 8) & 0xff00);
	*idata_7 = m_data7;
	int m_data8 = (packet_buf[20] & 0xff) | ((packet_buf[19] << 8) & 0xff00);
	*idata_8 = m_data8;
	int m_data9 = (packet_buf[22] & 0xff) | ((packet_buf[21] << 8) & 0xff00);
	*idata_9 = m_data9;
	int m_data10 = (packet_buf[24] & 0xff) | ((packet_buf[23] << 8) & 0xff00);
	*idata_10 = m_data10;
	int m_data11 = (packet_buf[26] & 0xff) | ((packet_buf[25] << 8) & 0xff00);
	*idata_11 = m_data11;
	return ret;
}

int  power_adc_read(int fd, int *iADB_0, int *iADB_1, int *iADB_2, int *iADB_3,
							int *iADB_4, int *iADB_5, int *iADB_6, int *iADB_7 )
{
	unsigned char packet_buf[255] = {STX, 'P','A', ETX};
	int ret;
	if(fd < 0) return -1;
	packet_buf[4] = make_lrc(&packet_buf[1], 3);
	ret = send_packet(fd, packet_buf, 5);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = get_response_length_prefixed(fd, packet_buf, sizeof(packet_buf));
	// 실패한 응답을 해석하면 0·쓰레기 값이 실제 측정값처럼 나간다
	if(ret != 0) return ret;

	*iADB_0 = (packet_buf[4] & 0xff) | ((packet_buf[3] << 8) & 0xff00);
	*iADB_1 = (packet_buf[6] & 0xff) | ((packet_buf[5] << 8) & 0xff00);
	*iADB_2 = (packet_buf[8] & 0xff) | ((packet_buf[7] << 8) & 0xff00);
	*iADB_3 = (packet_buf[10] & 0xff) | ((packet_buf[9] << 8) & 0xff00);
	*iADB_4 = (packet_buf[12] & 0xff) | ((packet_buf[11] << 8) & 0xff00);
	*iADB_5 = (packet_buf[14] & 0xff) | ((packet_buf[13] << 8) & 0xff00);
	*iADB_6 = (packet_buf[16] & 0xff) | ((packet_buf[15] << 8) & 0xff00);
	*iADB_7 = (packet_buf[18] & 0xff) | ((packet_buf[17] << 8) & 0xff00);

	return ret;
}

/* 버전 응답은 길이 필드 없이 STX + ASCII 8글자(보드 종류, 연도 2, 월 2, 일 2, 버전) + ETX + LRC 로 온다 (예: "22512300").
 * 예전에는 get_response2 가 앞 두 글자를 길이로 해석해 "512300" 만 남았다. 각 글자를 숫자 한 자리씩 돌려준다. */
/* VR 응답 한 프레임: STX + ASCII 8글자(보드 종류, 연도 2, 월 2, 일 2, 버전) + ETX + LRC.
 * FLAG 가 없어 get_response_raw 로 읽고 LRC 를 직접 본다. 예전에는 STX 를 기다리는 반복을 따로 두어 잡음이 계속 들어오면 끝나지 않았다 */
static int read_version_frame(int fd, int digits[POWER_VERSION_DIGITS])
{
	unsigned char packet_buf[32] = {0};
	int length = get_response_raw(fd, packet_buf, sizeof(packet_buf));

	if(length < 0) return -3;
	if(packet_buf[length - 1] != make_lrc(&packet_buf[1], length - 2)) return -4;
	if(length - 3 != POWER_VERSION_DIGITS) return -5;

	for(int i = 0; i < POWER_VERSION_DIGITS; i++) {
		digits[i] = packet_buf[1 + i] - '0';
	}
	return 0;
}

int power_version_read_all(int fd, int main_digits[POWER_VERSION_DIGITS], int option_digits[POWER_VERSION_DIGITS], int *option_present)
{
	unsigned char packet_buf[5] = {STX, 'V','R', ETX};
	int ret;

	*option_present = 0;
	if(fd < 0) return -1;
	packet_buf[4] = make_lrc(&packet_buf[1], 3);
	if(send_packet(fd, packet_buf, 5) <= 0) return -2;

	ret = read_version_frame(fd, main_digits);
	if(ret != 0) return ret;
	// 옵션 보드(리프트·컨베이어)가 달려 있으면 전원 보드가 같은 응답 뒤에 옵션 보드 프레임을 하나 더 보낸다 (실기 2026-12-01 H: "42609190" 다음 "52605280").
	// 없으면 읽기 시간 초과(0.2초)로 끝난다. 시작할 때 한 번만 읽으므로 기다려도 된다
	*option_present = (read_version_frame(fd, option_digits) == 0);
	return 0;
}

int  power_version_read(int fd, int *idata_0, int *idata_1, int *idata_2, int *idata_3,int *idata_4, int *idata_5, int *idata_6, int *idata_7)
{
	int main_digits[POWER_VERSION_DIGITS] = {0};
	int option_digits[POWER_VERSION_DIGITS] = {0};
	int option_present = 0;
	int *digits[POWER_VERSION_DIGITS] = {idata_0, idata_1, idata_2, idata_3, idata_4, idata_5, idata_6, idata_7};
	int ret = power_version_read_all(fd, main_digits, option_digits, &option_present);

	if(ret != 0) return ret;
	for(int i = 0; i < POWER_VERSION_DIGITS; i++) {
		*digits[i] = main_digits[i];
	}
	return 0;
}

int  power_sonar_read(int fd, int *idata_0, int *idata_1, int *idata_2, int *idata_3,int *idata_4, int *idata_5) 
{
	unsigned char packet_buf[255] = {STX, 'P','N', ETX};
	int ret;
	if(fd < 0) return -1;
	packet_buf[4] = make_lrc(&packet_buf[1], 3);
	ret = send_packet(fd, packet_buf, 5);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = get_response_length_prefixed(fd, packet_buf, sizeof(packet_buf));
	// 실패한 응답을 해석하면 0·쓰레기 값이 실제 측정값처럼 나간다
	if(ret != 0) return ret;

	int m_data0 = (packet_buf[4] & 0xff) | ((packet_buf[3] << 8) & 0xff00);
	*idata_0 = m_data0;
	int m_data1 = (packet_buf[6] & 0xff) | ((packet_buf[5] << 8) & 0xff00);
	*idata_1 = m_data1;
	int m_data2 = (packet_buf[8] & 0xff) | ((packet_buf[7] << 8) & 0xff00);
	*idata_2 = m_data2;
	int m_data3 = (packet_buf[10] & 0xff) | ((packet_buf[9] << 8) & 0xff00);
	*idata_3 = m_data3;
	int m_data4 = (packet_buf[12] & 0xff) | ((packet_buf[11] << 8) & 0xff00);
	*idata_4 = m_data4;
	int m_data5 = (packet_buf[14] & 0xff) | ((packet_buf[13] << 8) & 0xff00);
	*idata_5 = m_data5;
		
	return ret;
}

int power_flash_write(int fd)
{
	int ret;
	unsigned char packet_buf[255] = {STX, 'P', 'F', ETX};
	if(fd < 0) return -1;

	packet_buf[4] = make_lrc(&packet_buf[1], 3);

	ret = send_packet(fd, packet_buf, 5);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = read_command_reply(fd, "power_flash_write", 0);

	return ret;
}

int  power_parameter_write(int fd, int id, int data)
{
	int ret;
	int index;
	unsigned char packet_buf[255] = {STX, 'P', 'W'};
	unsigned char packet_buf2[255] = {STX, 'P', 'F', ETX};

	if(fd < 0) return -1;

	index = 3;
	ret = int2str(&packet_buf[index], id);
	if(id == 0)
	{
		ret = 1;
	}
	index += ret;
	packet_buf[index] = ';';
	index++;

	ret = int2str(&packet_buf[index], data);
	if(data == 0)
	{
		ret = 1;
	}
	index += ret;
	packet_buf[index] = ETX;
	index++;

	packet_buf[index] = make_lrc(&packet_buf[1], index-1);
	index++;

	ret = send_packet(fd, packet_buf, index);
	if(ret <= 0) return -2;
	
	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = read_command_reply(fd, "power_parameter_write", 0);
	if(ret) return -1;

	packet_buf2[4] = make_lrc(&packet_buf2[1], 3);
	ret = send_packet(fd, packet_buf2, 5);
	
	if(ret <= 0) return -2;

	
	memset(packet_buf2, 0, sizeof(unsigned char)*255);
	ret = read_command_reply(fd, "power_parameter_write", 0);
	if(packet_buf2[1] == 0x30) ret = 0;
	

	if(ret) return -1;
	return ret;
}

int  conveyor_parameter_write(int fd, int id, int data)
{
	int ret;
	int index;
	unsigned char packet_buf[255] = {STX, 'C', 'W'};
	unsigned char packet_buf2[255] = {STX, 'C', 'F', ETX};

	if(fd < 0) return -1;

	index = 3;
	ret = int2str(&packet_buf[index], id);
	if(id == 0)
	{
		ret = 1;
	}
	index += ret;
	packet_buf[index] = ';';
	index++;

	ret = int2str(&packet_buf[index], data);
	if(data == 0)
	{
		ret = 1;
	}
	index += ret;
	packet_buf[index] = ETX;
	index++;

	packet_buf[index] = make_lrc(&packet_buf[1], index-1);
	index++;

	ret = send_packet(fd, packet_buf, index);
	    
	if(ret <= 0) return -2;
		
	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = read_command_reply(fd, "conveyor_parameter_write", 0);
	
	    
    if(ret) return -1;

	packet_buf2[4] = make_lrc(&packet_buf2[1], 3);
	ret = send_packet(fd, packet_buf2, 5);
	if(ret <= 0) return -2;

	
	memset(packet_buf2, 0, sizeof(unsigned char)*255);
	ret = read_command_reply(fd, "conveyor_parameter_write", 0);
	if(packet_buf2[1] == 0x30) ret = 0;

	if(ret) return -1;

	return ret;
}

int  power_parameter_read(int fd, int *idata_0, int *idata_1, int *idata_2, int *idata_3,int *idata_4, int *idata_5, int *idata_6, int *idata_7, 
                          int *idata_8, int *idata_9, int *idata_10, int *idata_11, int *idata_12, int *idata_13, int *idata_14, int *idata_15, 
                          int *idata_16,int *idata_17, int *idata_18, int *idata_19, int *idata_20, int *idata_21, int *idata_22, int *idata_23, 
                          int *idata_24, int *idata_25, int *idata_26, int *idata_27, int *idata_28, int *idata_29, int *idata_30, int *idata_31)
{
	unsigned char packet_buf[255] = {STX, 'P','R', ETX};
	int ret;
	if(fd < 0) return -1;
	packet_buf[4] = make_lrc(&packet_buf[1], 3);
	ret = send_packet(fd, packet_buf, 5);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = get_response_length_prefixed(fd, packet_buf, sizeof(packet_buf));
	// 실패한 응답을 해석하면 0·쓰레기 값이 실제 측정값처럼 나간다
	if(ret != 0) return ret;

	int m_data0 = (packet_buf[4] & 0xff) | ((packet_buf[3] << 8) & 0xff00);
	*idata_0 = m_data0;
	int m_data1 = (packet_buf[6] & 0xff) | ((packet_buf[5] << 8) & 0xff00);
	*idata_1 = m_data1;
	int m_data2 = (packet_buf[8] & 0xff) | ((packet_buf[7] << 8) & 0xff00);
	*idata_2 = m_data2;
	int m_data3 = (packet_buf[10] & 0xff) | ((packet_buf[9] << 8) & 0xff00);
	*idata_3 = m_data3;
	int m_data4 = (packet_buf[12] & 0xff) | ((packet_buf[11] << 8) & 0xff00);
	*idata_4 = m_data4;
	int m_data5 = (packet_buf[14] & 0xff) | ((packet_buf[13] << 8) & 0xff00);
	*idata_5 = m_data5;
	int m_data6 = (packet_buf[16] & 0xff) | ((packet_buf[15] << 8) & 0xff00);
	*idata_6 = m_data6;
	int m_data7 = (packet_buf[18] & 0xff) | ((packet_buf[17] << 8) & 0xff00);
	*idata_7 = m_data7;
	int m_data8 = (packet_buf[20] & 0xff) | ((packet_buf[19] << 8) & 0xff00);
	*idata_8 = m_data8;
	int m_data9 = (packet_buf[22] & 0xff) | ((packet_buf[21] << 8) & 0xff00);
	*idata_9 = m_data9;
	int m_data10 = (packet_buf[24] & 0xff) | ((packet_buf[23] << 8) & 0xff00);
	*idata_10 = m_data10;
	int m_data11 = (packet_buf[26] & 0xff) | ((packet_buf[25] << 8) & 0xff00);
	*idata_11 = m_data11;
	int m_data12 = (packet_buf[28] & 0xff) | ((packet_buf[27] << 8) & 0xff00);
	*idata_12 = m_data12;
	int m_data13 = (packet_buf[30] & 0xff) | ((packet_buf[29] << 8) & 0xff00);
	*idata_13 = m_data13;
	int m_data14 = (packet_buf[32] & 0xff) | ((packet_buf[31] << 8) & 0xff00);
	*idata_14 = m_data14;
	int m_data15 = (packet_buf[34] & 0xff) | ((packet_buf[33] << 8) & 0xff00);
	*idata_15 = m_data15;
	int m_data16 = (packet_buf[36] & 0xff) | ((packet_buf[35] << 8) & 0xff00);
	*idata_16 = m_data16;
	int m_data17 = (packet_buf[38] & 0xff) | ((packet_buf[37] << 8) & 0xff00);
	*idata_17 = m_data17;
	int m_data18 = (packet_buf[40] & 0xff) | ((packet_buf[39] << 8) & 0xff00);
	*idata_18 = m_data18;
	int m_data19 = (packet_buf[42] & 0xff) | ((packet_buf[41] << 8) & 0xff00);
	*idata_19 = m_data19;
	int m_data20 = (packet_buf[44] & 0xff) | ((packet_buf[43] << 8) & 0xff00);
	*idata_20 = m_data20;
	int m_data21 = (packet_buf[46] & 0xff) | ((packet_buf[45] << 8) & 0xff00);
	*idata_21 = m_data21;
	int m_data22 = (packet_buf[48] & 0xff) | ((packet_buf[47] << 8) & 0xff00);
	*idata_22 = m_data22;
	int m_data23 = (packet_buf[50] & 0xff) | ((packet_buf[49] << 8) & 0xff00);
	*idata_23 = m_data23;
	int m_data24 = (packet_buf[52] & 0xff) | ((packet_buf[51] << 8) & 0xff00);
	*idata_24 = m_data24;
	int m_data25 = (packet_buf[54] & 0xff) | ((packet_buf[53] << 8) & 0xff00);
	*idata_25 = m_data25;
	int m_data26 = (packet_buf[56] & 0xff) | ((packet_buf[55] << 8) & 0xff00);
	*idata_26 = m_data26;
	int m_data27 = (packet_buf[58] & 0xff) | ((packet_buf[57] << 8) & 0xff00);
	*idata_27 = m_data27;
	int m_data28 = (packet_buf[60] & 0xff) | ((packet_buf[59] << 8) & 0xff00);
	*idata_28 = m_data28;
	int m_data29 = (packet_buf[62] & 0xff) | ((packet_buf[61] << 8) & 0xff00);
	*idata_29 = m_data29;
	int m_data30 = (packet_buf[64] & 0xff) | ((packet_buf[63] << 8) & 0xff00);
	*idata_30 = m_data30;
	int m_data31 = (packet_buf[66] & 0xff) | ((packet_buf[65] << 8) & 0xff00);
	*idata_31 = m_data31;
	
	return ret;
}

int  conveyor_parameter_read(int fd, int *idata_0, int *idata_1, int *idata_2, int *idata_3,int *idata_4, int *idata_5, int *idata_6, int *idata_7, 
                          int *idata_8, int *idata_9, int *idata_10, int *idata_11, int *idata_12, int *idata_13, int *idata_14, int *idata_15, 
                          int *idata_16,int *idata_17, int *idata_18, int *idata_19,int *idata_20)
{
	unsigned char packet_buf[255] = {STX, 'C','R', ETX};
	int ret;
	if(fd < 0) return -1;
	packet_buf[4] = make_lrc(&packet_buf[1], 3);
	ret = send_packet(fd, packet_buf, 5);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = get_response_length_prefixed(fd, packet_buf, sizeof(packet_buf));
	// 실패한 응답을 해석하면 0·쓰레기 값이 실제 측정값처럼 나간다
	if(ret != 0) return ret;

	int m_data0 = (packet_buf[4] & 0xff) | ((packet_buf[3] << 8) & 0xff00);
	*idata_0 = m_data0;
	int m_data1 = (packet_buf[6] & 0xff) | ((packet_buf[5] << 8) & 0xff00);
	*idata_1 = m_data1;
	int m_data2 = (packet_buf[8] & 0xff) | ((packet_buf[7] << 8) & 0xff00);
	*idata_2 = m_data2;
	int m_data3 = (packet_buf[10] & 0xff) | ((packet_buf[9] << 8) & 0xff00);
	*idata_3 = m_data3;
	int m_data4 = (packet_buf[12] & 0xff) | ((packet_buf[11] << 8) & 0xff00);
	*idata_4 = m_data4;
	int m_data5 = (packet_buf[14] & 0xff) | ((packet_buf[13] << 8) & 0xff00);
	*idata_5 = m_data5;
	int m_data6 = (packet_buf[16] & 0xff) | ((packet_buf[15] << 8) & 0xff00);
	*idata_6 = m_data6;
	int m_data7 = (packet_buf[18] & 0xff) | ((packet_buf[17] << 8) & 0xff00);
	*idata_7 = m_data7;
	int m_data8 = (packet_buf[20] & 0xff) | ((packet_buf[19] << 8) & 0xff00);
	*idata_8 = m_data8;
	int m_data9 = (packet_buf[22] & 0xff) | ((packet_buf[21] << 8) & 0xff00);
	*idata_9 = m_data9;
	int m_data10 = (packet_buf[24] & 0xff) | ((packet_buf[23] << 8) & 0xff00);
	*idata_10 = m_data10;
	int m_data11 = (packet_buf[26] & 0xff) | ((packet_buf[25] << 8) & 0xff00);
	*idata_11 = m_data11;
	int m_data12 = (packet_buf[28] & 0xff) | ((packet_buf[27] << 8) & 0xff00);
	*idata_12 = m_data12;
	int m_data13 = (packet_buf[30] & 0xff) | ((packet_buf[29] << 8) & 0xff00);
	*idata_13 = m_data13;
	int m_data14 = (packet_buf[32] & 0xff) | ((packet_buf[31] << 8) & 0xff00);
	*idata_14 = m_data14;
	int m_data15 = (packet_buf[34] & 0xff) | ((packet_buf[33] << 8) & 0xff00);
	*idata_15 = m_data15;
	int m_data16 = (packet_buf[36] & 0xff) | ((packet_buf[35] << 8) & 0xff00);
	*idata_16 = m_data16;
	int m_data17 = (packet_buf[38] & 0xff) | ((packet_buf[37] << 8) & 0xff00);
	*idata_17 = m_data17;
	int m_data18 = (packet_buf[40] & 0xff) | ((packet_buf[39] << 8) & 0xff00);
	*idata_18 = m_data18;
	int m_data19 = (packet_buf[42] & 0xff) | ((packet_buf[41] << 8) & 0xff00);
	*idata_19 = m_data19;
	int m_data20 = (packet_buf[44] & 0xff) | ((packet_buf[43] << 8) & 0xff00);
	*idata_20 = m_data20;

	return ret;
}

int  conveyor_data_read(int fd, int *idata_0, int *idata_1, int *idata_2, int *idata_3,int *idata_4, int *idata_5, int *idata_6, int *idata_7, 
                          int *idata_8, int *idata_9, int *idata_10, int *idata_11, int *idata_12, int *idata_13)
{
	unsigned char packet_buf[255] = {STX, 'C','D', ETX};
	int ret;
	if(fd < 0) return -1;
	packet_buf[4] = make_lrc(&packet_buf[1], 3);
	ret = send_packet(fd, packet_buf, 5);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = get_response_length_prefixed(fd, packet_buf, sizeof(packet_buf));
	// 실패한 응답을 해석하면 0·쓰레기 값이 실제 측정값처럼 나간다
	if(ret != 0) return ret;

	int m_data0 = (packet_buf[4] & 0xff) | ((packet_buf[3] << 8) & 0xff00);
	*idata_0 = m_data0;
	int m_data1 = (packet_buf[6] & 0xff) | ((packet_buf[5] << 8) & 0xff00);
	*idata_1 = m_data1;
	int m_data2 = (packet_buf[8] & 0xff) | ((packet_buf[7] << 8) & 0xff00);
	*idata_2 = m_data2;
	int m_data3 = (packet_buf[10] & 0xff) | ((packet_buf[9] << 8) & 0xff00);
	*idata_3 = m_data3;
	int m_data4 = (packet_buf[12] & 0xff) | ((packet_buf[11] << 8) & 0xff00);
	*idata_4 = m_data4;
	int m_data5 = (packet_buf[14] & 0xff) | ((packet_buf[13] << 8) & 0xff00);
	*idata_5 = m_data5;
	int m_data6 = (packet_buf[16] & 0xff) | ((packet_buf[15] << 8) & 0xff00);
	*idata_6 = m_data6;
	int m_data7 = (packet_buf[18] & 0xff) | ((packet_buf[17] << 8) & 0xff00);
	*idata_7 = m_data7;
	int m_data8 = (packet_buf[20] & 0xff) | ((packet_buf[19] << 8) & 0xff00);
	*idata_8 = m_data8;
	int m_data9 = (packet_buf[22] & 0xff) | ((packet_buf[21] << 8) & 0xff00);
	*idata_9 = m_data9;
	int m_data10 = (packet_buf[24] & 0xff) | ((packet_buf[23] << 8) & 0xff00);
	*idata_10 = m_data10;
	int m_data11 = (packet_buf[26] & 0xff) | ((packet_buf[25] << 8) & 0xff00);
	*idata_11 = m_data11;
	int m_data12 = (packet_buf[28] & 0xff) | ((packet_buf[27] << 8) & 0xff00);
	*idata_12 = m_data12;
	int m_data13 = (packet_buf[30] & 0xff) | ((packet_buf[29] << 8) & 0xff00);
	*idata_13 = m_data13;
		
	return ret;
}


int power_charging_ready(int fd, int on)
{
	int ret;
	unsigned char packet_buf[255] = {STX, 'P', 'C'};
	
	if(fd < 0) return -1;

	if(on == 1)//On
	{
		packet_buf[3] = '1';
	}
	else//Off
	{
		packet_buf[3] = '0';
	}
	packet_buf[4] = ETX;
	packet_buf[5] = make_lrc(&packet_buf[1], 4);

	ret = send_packet(fd, packet_buf, 6);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = read_command_reply(fd, "power_charging_ready", 0);
	return ret;
}

///Add Function //////////////////////////////////////////////////////////////////////////////
int power_read_Integral_Voltage(int fd, int *V_value)
{
	unsigned char packet_buf[1024] = {STX, 'I','V', ETX};
	int ret;

	if(fd < 0) return -1;
	packet_buf[4] = make_lrc(&packet_buf[1], 3);
	ret = send_packet(fd, packet_buf, 5);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*1024);
	ret = get_response_length_prefixed(fd, packet_buf, sizeof(packet_buf));
	// 성공이 0 인데 예전에는 ret <= 0 이면 실패로 빠져 로그가 항상 0 으로만 채워졌다
	if(ret != 0) return -3;

	for(int i=0, j=0; i< 500; i++, j+= 2)
	{
		V_value[i] = (packet_buf[4+j] & 0xff) | ((packet_buf[3+j] << 8) & 0xff00);
		//printf("V_value[%d]: %d \n",i,V_value[i]);
	}


	return ret;
}

int power_read_Integral_Current(int fd, int *I_value)
{
	unsigned char packet_buf[1024] = {STX, 'I','C', ETX};
	int ret;

	if(fd < 0) return -1;
	packet_buf[4] = make_lrc(&packet_buf[1], 3);
	ret = send_packet(fd, packet_buf, 5);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*1024);
	ret = get_response_length_prefixed(fd, packet_buf, sizeof(packet_buf));
	if(ret != 0) return ret;

	for(int i=0, j=0; i< 500; i++, j+= 2)
	{
		I_value[i] = (packet_buf[4+j] & 0xff) | ((packet_buf[3+j] << 8) & 0xff00);
		//printf("I_value[%d]: %d \n",i,I_value[i]);
	}


	return ret;
}


static int port_mask(int port0, int port1, int port2, int port3, int port4, int port5, int port6, int port7)
{
	return (port0 != 0) | (port1 != 0) << 1 | (port2 != 0) << 2 | (port3 != 0) << 3
		| (port4 != 0) << 4 | (port5 != 0) << 5 | (port6 != 0) << 6 | (port7 != 0) << 7;
}

// Function to convert binary to decimal
int binaryToDecimal(long binarynum)
{
    int decimalnum = 0, temp = 0, remainder;
    while (binarynum!=0)
    {
        remainder = binarynum % 10;
        binarynum = binarynum / 10;
        decimalnum = decimalnum + remainder*pow(2,temp);
        temp++;
    }
    return decimalnum;
}

///GPIO//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//Digital Output Control//
int power_set_OutputPort(int fd, int port0, int port1, int port2, int port3, int port4, int port5, int port6, int port7)
{
	int ret;
	unsigned char packet_buf[255] = { STX, 'P', 'O' };

	if(fd < 0) return -1;
	// 포트 8개를 비트로 묶는다. 예전에는 "%d" 8개를 char[10] 에 sprintf 해서 0·1 이 아닌 값이 오면 넘쳤다
	packet_buf[3] = (unsigned char)(port_mask(port0, port1, port2, port3, port4, port5, port6, port7) + '0');
	packet_buf[4] = ETX;
	packet_buf[5] = make_lrc(&packet_buf[1], 4);

	ret = send_packet(fd, packet_buf, 6);
	if (ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char) * 255);
	ret = read_command_reply(fd, "power_set_OutputPort", 0);

	return ret;
}

///POWER ENABLE//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//POWER Control//
int power_set_Enable(int fd, int port0, int port1, int port2, int port3, int port4, int port5, int port6, int port7)
{
	int ret;
	unsigned char packet_buf[255] = { STX, 'P', 'E' };

	if(fd < 0) return -1;
	// 포트 8개를 비트로 묶는다. 예전에는 "%d" 8개를 char[10] 에 sprintf 해서 0·1 이 아닌 값이 오면 넘쳤다
	packet_buf[3] = (unsigned char)(port_mask(port0, port1, port2, port3, port4, port5, port6, port7) + '0');
	packet_buf[4] = ETX;
	packet_buf[5] = make_lrc(&packet_buf[1], 4);

	ret = send_packet(fd, packet_buf, 6);
	if (ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char) * 255);
	ret = read_command_reply(fd, "power_set_Enable", 0);

	return ret;
}

int power_wheel_enable(int fd, int mode)
{
	int ret;
	unsigned char packet_buf[255] = {STX, 'P', 'M'};
	
	if(fd < 0) return -1;

	if(mode == 1) //Start 
	{
		packet_buf[3] = '1';
	}
	else //Stop
	{
		packet_buf[3] = '0';
	}
	packet_buf[4] = ETX;
	packet_buf[5] = make_lrc(&packet_buf[1], 4);

	ret = send_packet(fd, packet_buf, 6);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = read_command_reply(fd, "power_wheel_enable", 0);
	//printf("packet_buf[1]: %02x \n", packet_buf[1]);
	return ret;
}


//Digital Input & Output Read//
int power_read_GPIO(int fd,  int *Input, int *Output)
{
	int  Input_binary[8] = {0,};
	int Output_binary[8] = {0,};

	unsigned char packet_buf2[255] = {STX, 'P','I', ETX};
	int ret;
	if(fd < 0) return -1;
	packet_buf2[4] = make_lrc(&packet_buf2[1], 3);
	ret = send_packet(fd, packet_buf2, 5);
	if(ret <= 0) return -2;

	memset(packet_buf2, 0, sizeof(unsigned char)*255);
	ret = get_response_length_prefixed(fd, packet_buf2, sizeof(packet_buf2));
	// 실패한 응답을 해석하면 0·쓰레기 값이 실제 측정값처럼 나간다
	if(ret != 0) return ret;


	int iInput = (packet_buf2[4] & 0xff) | ((packet_buf2[3] << 8) & 0xff00);
	decimal2binary(iInput, Input_binary);
	int iOutput = (packet_buf2[6] & 0xff) | ((packet_buf2[5] << 8) & 0xff00);
	decimal2binary(iOutput, Output_binary);

	for(int i=0; i<8; i++)
	{
		Input[i]  = Input_binary[i];
		Output[i] = Output_binary[i];
	}


	return ret;
}

///CONVEYOR//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//Conveyor Function//
int power_conveyor_movement(int fd, int mode)
{
	int ret;
	unsigned char packet_buf[255] = {STX, 'C', 'N'};
	
	if(fd < 0) return -1;

	packet_buf[3]= mode+'0';
	packet_buf[4] = ETX;
	packet_buf[5] = make_lrc(&packet_buf[1], 4);

	ret = send_packet(fd, packet_buf, 6);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = read_command_reply(fd, "lift CN", 1);
	return ret;
}

int  power_read_loadcell(int fd,  double *weight)
{
	unsigned char packet_buf[255] = {STX, 'C','L', ETX};
	int ret;
	if(fd < 0) return -1;

	packet_buf[4] = make_lrc(&packet_buf[1], 3);

	ret = send_packet(fd, packet_buf, 5);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = get_response_length_prefixed(fd, packet_buf, sizeof(packet_buf));
	// 실패한 응답을 해석하면 0·쓰레기 값이 실제 측정값처럼 나간다
	if(ret != 0) return ret;

	
	int _mWeight = (packet_buf[4] & 0xff) | ((packet_buf[3] << 8) & 0xff00);
	*weight = _mWeight / 10.0;
	

	return ret;
}

int power_loadcell_callibration(int fd)
{
	int ret;
	unsigned char packet_buf[255] = {STX, 'C', 'A', ETX};
	if(fd < 0) return -1;

	packet_buf[4] = make_lrc(&packet_buf[1], 3);

	ret = send_packet(fd, packet_buf, 5);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = read_command_reply(fd, "power_loadcell_callibration", 0);

	return ret;
}

int power_read_conveyor_sensor(int fd,  int *Input)
{
	unsigned char packet_buf[255] = {STX, 'C','P', ETX};
	int ret;
	if(fd < 0) return -1;
	packet_buf[4] = make_lrc(&packet_buf[1], 3);
	ret = send_packet(fd, packet_buf, 5);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = read_ascii_reply(fd, packet_buf, sizeof(packet_buf));
	if(ret != 0) return ret;

	int iInput = (packet_buf[4] & 0xff) | ((packet_buf[3] << 8) & 0xff00);
	*Input = iInput;

	return ret;
}

int power_conveyor_manual_movement(int fd, int on)
{
	int ret;
	unsigned char packet_buf[255] = {STX, 'C', 'C'};
	
	if(fd < 0) return -1;

	if(on == 1) //CW 
	{
		packet_buf[3] = '1';
	}
	else if(on == 2)//CCW
	{
		packet_buf[3] = '2';
	}
	else //Stop
	{
		packet_buf[3] = '0';
	}
	packet_buf[4] = ETX;
	packet_buf[5] = make_lrc(&packet_buf[1], 4);

	ret = send_packet(fd, packet_buf, 6);
	if(ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char)*255);
	ret = read_command_reply(fd, "power_conveyor_manual_movement", 0);
	return ret;
}

int power_read_conveyor_movement(int fd, int* result)
{
	unsigned char packet_buf[255] = { STX, 'C','S', ETX };
	int ret;
	if(fd < 0) return -1;
	packet_buf[4] = make_lrc(&packet_buf[1], 3);
	ret = send_packet(fd, packet_buf, 5);
	if (ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char) * 255);
	ret = read_ascii_reply(fd, packet_buf, sizeof(packet_buf));
	if(ret != 0) return ret;

	int iInput = packet_buf[4] & 0x07;
	*result = iInput;

	return ret;
}


int power_read_motor_position(int fd, int* result)
{
	unsigned char packet_buf[255] = { STX, 'M','L', ETX };
	int ret;
	if(fd < 0) return -1;
	packet_buf[4] = make_lrc(&packet_buf[1], 3);
	ret = send_packet(fd, packet_buf, 5);
	if (ret <= 0) return -2;

	memset(packet_buf, 0, sizeof(unsigned char) * 255);
	ret = read_ascii_reply(fd, packet_buf, sizeof(packet_buf));
	if(ret != 0) return ret;

	int combined = (packet_buf[3] << 8) | packet_buf[4];

	*result = combined;

	return ret;
}

int flexible_command(int fd, const char* cmd_str, char* out_str)
{
    unsigned char packet_buf[255];
    int cmd_len = strlen(cmd_str);
    int ret;

    if (fd < 0 || cmd_str == NULL || out_str == NULL) return -1;

    // 1. 송신 패킷 구성 (STX + CMD + ETX + LRC)
    packet_buf[0] = STX; 
    memcpy(&packet_buf[1], cmd_str, cmd_len); // 명령어 복사
    packet_buf[1 + cmd_len] = ETX;            // 명령어 바로 뒤에 ETX
    
    // LRC 계산 (STX 이후부터 ETX까지)
    // 계산 범위: cmd_str (cmd_len개) + ETX (1개) = cmd_len + 1
    packet_buf[2 + cmd_len] = make_lrc(&packet_buf[1], cmd_len + 1);

    int send_len = cmd_len + 3; // STX(1) + CMD(n) + ETX(1) + LRC(1)
    
    // 데이터 전송
    ret = send_packet(fd, packet_buf, send_len);
    if (ret <= 0) return -2;

    // 2. 응답 수신 대기
    memset(packet_buf, 0, sizeof(packet_buf));
    // 받은 패킷을 그대로 16진수로 보여 주므로 FLAG·LRC 를 검사하지 않고 길이만 받는다
    ret = get_response_raw(fd, packet_buf, sizeof(packet_buf));
    if (ret <= 0) return -3;

    // 3. 수신 패킷 LRC 검증
    // 수신 데이터: [STX] [DATA...] [ETX] [LRC]
    // 마지막 바이트가 LRC, 그 앞이 ETX라고 가정
    unsigned char received_lrc = packet_buf[ret - 1];
    unsigned char calculated_lrc = make_lrc(&packet_buf[1], ret - 2);

    if (received_lrc != calculated_lrc) {
        fprintf(stderr, "LRC Checksum Error! (Recv: %02X, Calc: %02X)\n", received_lrc, calculated_lrc);
        // 에러가 나더라도 어떤 데이터가 왔는지 확인하기 위해 문자열 변환은 계속 진행합니다.
    }

    // 4. 수신된 패킷을 16진수 문자열로 변환
    out_str[0] = '\0'; // 결과 문자열 초기화
    char temp[8];
    for (int i = 0; i < ret; i++) {
        sprintf(temp, "%02X%s", packet_buf[i], (i == ret - 1) ? "" : " ");
        strcat(out_str, temp);
    }

    return (received_lrc == calculated_lrc) ? 0 : -4;
}
