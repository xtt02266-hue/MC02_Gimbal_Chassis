#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include "bsp_usart.h"
#include "seasky_protocol.h"

#define VISION_RECV_SIZE 16u // auto_aim_rps26 HeroSendPacket: 16字节 (0xBE ... 0xED)
#define VISION_SEND_SIZE 23u // auto_aim_rps26 HeroReceivePacket: 23字节 (0xBE ... CRC16)
#define VISION_FRAME_HEADER 0xBEu
#define VISION_FRAME_TAIL   0xEDu

#pragma pack(1)
// 下位机 -> 上位机 (对应 auto_aim_rps26 的 HeroReceivePacket, 23字节)
typedef struct
{
	uint8_t header;        // 0xBE
	float pitch;           // 度, 抬头为正
	float yaw;             // 度, 左转为正
	float roll;            // 度
	float shoot_speed;     // 弹速 m/s
	uint8_t current_color; // 0:识别蓝方, 1:识别红方
	uint8_t mode;          // 0:AUTO_AIM, 1:SMALL_BUFF, 2:BIG_BUFF
	uint8_t game_state;    // 0~5 比赛阶段
	uint8_t on_shoot;      // 射击标志
	uint16_t checksum;     // CRC16 (对前21字节计算)
} Hero_Vision_Tx_Packet_s;

// 上位机 -> 下位机 (对应 auto_aim_rps26 的 HeroSendPacket, 16字节)
typedef struct
{
	uint8_t header;       // 0xBE
	float pitch;          // 目标Pitch (度)
	float yaw;            // 目标Yaw (度)
	uint8_t enable_shoot; // 火控允许开火
	uint8_t state;        // 0:无目标/超时, 1:自瞄在线, 2:自瞄锁定
	uint8_t enemy_number; // 追踪目标编号
	uint8_t edgemode;     // 边缘/前哨站模式
	uint16_t checksum;    // CRC16 (对前13字节计算, 不含tail)
	uint8_t tail;         // 0xED
} Hero_Vision_Rx_Packet_s;

typedef enum
{
	NO_FIRE = 0,
	AUTO_FIRE = 1,
	AUTO_AIM = 2
} Fire_Mode_e;

typedef enum
{
	NO_TARGET = 0,
	TARGET_CONVERGING = 1,
	READY_TO_FIRE = 2
} Target_State_e;

typedef enum
{
	NO_TARGET_NUM = 0,
	HERO1 = 1,
	ENGINEER2 = 2,
	INFANTRY3 = 3,
	INFANTRY4 = 4,
	INFANTRY5 = 5,
	OUTPOST = 6,
	SENTRY = 7,
	BASE = 8
} Target_Type_e;

typedef struct
{
	Fire_Mode_e fire_mode;
	Target_State_e target_state;
	Target_Type_e target_type;

	float pitch;
	float yaw;
	uint8_t enable_shoot;
	uint8_t state;        // 0:无目标, 1:在线, 2:锁定
	uint8_t enemy_number; // 目标编号
	uint8_t edgemode;
	uint32_t rx_count;    // 收到合法包计数(便于调试查看)
} Vision_Recv_s;

typedef enum
{
	COLOR_NONE = 0,
	COLOR_BLUE = 1,
	COLOR_RED = 2,
} Enemy_Color_e;

typedef enum
{
	VISION_MODE_AIM = 0,
	VISION_MODE_SMALL_BUFF = 1,
	VISION_MODE_BIG_BUFF = 2
} Work_Mode_e;

typedef enum
{
	BULLET_SPEED_NONE = 0,
	BIG_AMU_10 = 10,
	SMALL_AMU_15 = 15,
	BIG_AMU_16 = 16,
	SMALL_AMU_18 = 18,
	SMALL_AMU_30 = 30,
} Bullet_Speed_e;

typedef struct
{
	Enemy_Color_e enemy_color;
	Work_Mode_e work_mode;
	Bullet_Speed_e bullet_speed;

	float yaw;
	float pitch;
	float roll;
} Vision_Send_s;
#pragma pack()

/**
 * @brief 调用此函数初始化和视觉的串口通信
 *
 * @param handle 用于和视觉通信的串口handle(C板上一般为USART1,丝印为USART2,4pin)
 */
Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle);

/**
 * @brief 发送视觉数据
 *
 */
void VisionSend();

/**
 * @brief 设置视觉发送标志位
 *
 * @param enemy_color
 * @param work_mode
 * @param bullet_speed
 */
void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, Bullet_Speed_e bullet_speed);

/**
 * @brief 设置发送数据的姿态部分
 *
 * @param yaw
 * @param pitch
 */
void VisionSetAltitude(float yaw, float pitch, float roll);

/**
 * @brief 判断视觉上位机是否在线
 * @return uint8_t 1:在线 0:离线
 */
uint8_t VisionIsOnline(void);

#endif // !MASTER_PROCESS_H