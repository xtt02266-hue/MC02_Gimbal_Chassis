/**
 * @file master_process.c
 * @author neozng
 * @brief  module for recv&send vision data
 * @version beta
 * @date 2022-11-03
 * @todo 增加对串口调试助手协议的支持,包括vofa和serial debug
 * @copyright Copyright (c) 2022
 *
 */
#include "master_process.h"
#include "seasky_protocol.h"
#include "crc_ref.h"
#include "daemon.h"
#include "bsp_log.h"
#include "robot_def.h"
#include <math.h>
#include <string.h>

#ifdef VISION_USE_UART
static USARTInstance *vision_usart_instance;
#endif

static Vision_Recv_s recv_data;
static Vision_Send_s send_data = {
    .enemy_color = COLOR_RED,      // 默认打红方(与auto_aim_rps26默认一致), 接入裁判系统后动态更新
    .work_mode = VISION_MODE_AIM,  // 默认自瞄模式
    .bullet_speed = BIG_AMU_16,    // 英雄默认弹速 16 m/s
};
static DaemonInstance *vision_daemon_instance;

void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, Bullet_Speed_e bullet_speed)
{
    send_data.enemy_color = enemy_color;
    send_data.work_mode = work_mode;
    send_data.bullet_speed = bullet_speed;
}

void VisionSetAltitude(float yaw, float pitch, float roll)
{
    send_data.yaw = yaw;
    send_data.pitch = pitch;
    send_data.roll = roll;
}

uint8_t VisionIsOnline(void)
{
    if (vision_daemon_instance == NULL)
        return 0;
    return DaemonIsOnline(vision_daemon_instance);
}

/**
 * @brief 离线回调函数,将在daemon.c中被daemon task调用
 */
static void VisionOfflineCallback(void *id)
{
    (void)id;
    recv_data.state = 0;
    recv_data.target_state = NO_TARGET;
    recv_data.enable_shoot = 0;
    recv_data.fire_mode = NO_FIRE;
#ifdef VISION_USE_UART
    USARTServiceInit(vision_usart_instance);
#endif // !VISION_USE_UART
    LOGWARNING("[vision] vision offline, restart communication.");
}

#ifdef VISION_USE_UART

#include "bsp_usart.h"



/**
 * @brief 接收解包回调函数,将在bsp_usart.c中被usart rx callback调用
 * @todo  1.提高可读性,将get_protocol_info的第四个参数增加一个float类型buffer
 *        2.添加标志位解码
 */
static void DecodeVision()
{
    uint16_t flag_register;
    DaemonReload(vision_daemon_instance); // 喂狗
    get_protocol_info(vision_usart_instance->recv_buff, &flag_register, (uint8_t *)&recv_data.pitch);
    // TODO: code to resolve flag_register;
}

Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = DecodeVision;
    conf.recv_buff_size = VISION_RECV_SIZE;
    conf.usart_handle = _handle;
    vision_usart_instance = USARTRegister(&conf);

    // 为master process注册daemon,用于判断视觉通信是否离线
    Daemon_Init_Config_s daemon_conf = {
        .callback = VisionOfflineCallback, // 离线时调用的回调函数,会重启串口接收
        .owner_id = vision_usart_instance,
        .reload_count = 10,
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &recv_data;
}

/**
 * @brief 发送函数
 *
 * @param send 待发送数据
 *
 */
void VisionSend()
{
    // buff和txlen必须为static,才能保证在函数退出后不被释放,使得DMA正确完成发送
    // 析构后的陷阱需要特别注意!
    static uint16_t flag_register;
    static uint8_t send_buff[VISION_SEND_SIZE];
    static uint16_t tx_len;
    // TODO: code to set flag_register
    flag_register = 30 << 8 | 0b00000001;
    // 将数据转化为seasky协议的数据包
    get_protocol_send_data(0x02, flag_register, &send_data.yaw, 3, send_buff, &tx_len);
    USARTSend(vision_usart_instance, send_buff, tx_len, USART_TRANSFER_DMA); // 和视觉通信使用IT,防止和接收使用的DMA冲突
    // 此处为HAL设计的缺陷,DMASTOP会停止发送和接收,导致再也无法进入接收中断.
    // 也可在发送完成中断中重新启动DMA接收,但较为复杂.因此,此处使用IT发送.
    // 若使用了daemon,则也可以使用DMA发送.
}

#endif // VISION_USE_UART

#ifdef VISION_USE_VCP

#include "bsp_usb.h"
static uint8_t *vis_recv_buff;
static Hero_Vision_Tx_Packet_s hero_tx_packet;
static Hero_Vision_Rx_Packet_s hero_rx_packet;
static uint8_t rx_frame_buf[VISION_RECV_SIZE];
static uint8_t rx_frame_idx = 0;

static void ParseHeroRxFrame(const uint8_t *frame)
{
    // 上位机 HeroSendPacket: 16字节, CRC16校验前15字节(0..12数据 + 13..14CRC), 字节15为帧尾0xED
    if (frame[0] != VISION_FRAME_HEADER || frame[VISION_RECV_SIZE - 1] != VISION_FRAME_TAIL)
        return;

    if (!Verify_CRC16_Check_Sum((uint8_t *)frame, VISION_RECV_SIZE - 1))
        return;

    Hero_Vision_Rx_Packet_s rx_pkt;
    memcpy(&rx_pkt, frame, sizeof(Hero_Vision_Rx_Packet_s));
    // 拦截 NaN / Inf 异常浮点, 防止非法目标角注入云台 PID 导致飞车
    if (!isfinite(rx_pkt.pitch) || !isfinite(rx_pkt.yaw))
        return;

    hero_rx_packet = rx_pkt;
    DaemonReload(vision_daemon_instance);

    recv_data.pitch = hero_rx_packet.pitch;
    recv_data.yaw = hero_rx_packet.yaw;
    recv_data.enable_shoot = hero_rx_packet.enable_shoot;
    recv_data.state = hero_rx_packet.state;
    recv_data.enemy_number = hero_rx_packet.enemy_number;
    recv_data.edgemode = hero_rx_packet.edgemode;
    recv_data.fire_mode = hero_rx_packet.enable_shoot ? AUTO_FIRE : NO_FIRE;
    if (hero_rx_packet.state == 2)
        recv_data.target_state = READY_TO_FIRE;
    else if (hero_rx_packet.state == 1)
        recv_data.target_state = TARGET_CONVERGING;
    else
        recv_data.target_state = NO_TARGET;
    recv_data.rx_count++;
}

static void DecodeVision(uint16_t recv_len)
{
    if (vis_recv_buff == NULL || recv_len == 0)
        return;

    // 逐字节帧同步，兼容USB CDC粘包/拆包
    for (uint16_t i = 0; i < recv_len; ++i)
    {
        uint8_t byte = vis_recv_buff[i];
        if (rx_frame_idx == 0)
        {
            if (byte == VISION_FRAME_HEADER)
                rx_frame_buf[rx_frame_idx++] = byte;
        }
        else
        {
            rx_frame_buf[rx_frame_idx++] = byte;
            if (rx_frame_idx >= VISION_RECV_SIZE)
            {
                if (rx_frame_buf[VISION_RECV_SIZE - 1] == VISION_FRAME_TAIL &&
                    Verify_CRC16_Check_Sum(rx_frame_buf, VISION_RECV_SIZE - 1))
                {
                    ParseHeroRxFrame(rx_frame_buf);
                    rx_frame_idx = 0;
                }
                else
                {
                    // 校验失败时在当前缓冲中寻找下一个0xBE重新同步
                    uint8_t next_hdr = 0;
                    for (uint8_t j = 1; j < VISION_RECV_SIZE; ++j)
                    {
                        if (rx_frame_buf[j] == VISION_FRAME_HEADER)
                        {
                            next_hdr = j;
                            break;
                        }
                    }
                    if (next_hdr > 0)
                    {
                        uint8_t remain = VISION_RECV_SIZE - next_hdr;
                        memmove(rx_frame_buf, rx_frame_buf + next_hdr, remain);
                        rx_frame_idx = remain;
                    }
                    else
                    {
                        rx_frame_idx = 0;
                    }
                }
            }
        }
    }
}

/* 视觉通信初始化 (USB CDC VCP) */
Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle)
{
    UNUSED(_handle); // VCP模式不使用硬件UART句柄
    USB_Init_Config_s conf = {.tx_cbk = NULL, .rx_cbk = DecodeVision};
    vis_recv_buff = USBInit(conf);

    // 为master process注册daemon, 用于判断视觉通信是否离线 (50 * 10ms = 500ms)
    Daemon_Init_Config_s daemon_conf = {
        .callback = VisionOfflineCallback,
        .owner_id = NULL,
        .reload_count = 50,
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &recv_data;
}

void VisionSend()
{
    // 先检查USB CDC配置及TxState, 避免上帧未发完时覆写hero_tx_packet导致并发撕裂
    if (!USBIsTxReady())
        return;

    hero_tx_packet.header = VISION_FRAME_HEADER;
    hero_tx_packet.pitch = send_data.pitch; // 度, 抬头为正 (+INS.Roll)
    hero_tx_packet.yaw = send_data.yaw;     // 度, 左转为正 (+INS.Yaw)
    hero_tx_packet.roll = send_data.roll;   // 度, 右倾为正 (-INS.Pitch)
    hero_tx_packet.shoot_speed = (send_data.bullet_speed > 0) ? (float)send_data.bullet_speed : 15.5f;
    // auto_aim_rps26约定: current_color 0=识别蓝方, 1=识别红方
    hero_tx_packet.current_color = (send_data.enemy_color == COLOR_BLUE) ? 0u : 1u;
    hero_tx_packet.mode = (uint8_t)send_data.work_mode;
    hero_tx_packet.game_state = 4u; // 默认比赛中, 接裁判系统后动态同步
    hero_tx_packet.on_shoot = 0u;
    Append_CRC16_Check_Sum((uint8_t *)&hero_tx_packet, sizeof(Hero_Vision_Tx_Packet_s));
    USBTransmit((uint8_t *)&hero_tx_packet, sizeof(Hero_Vision_Tx_Packet_s));
}

#endif // VISION_USE_VCP
