#ifndef __USB_UPPER_H__
#define __USB_UPPER_H__

#include <stdint.h>

/* R1 底盘串口协议 v2.0 帧常量 */
#define HOST_FRAME_HEAD0          0xAAu
#define HOST_FRAME_DIR_DOWN       0x55u   /* 上位机 -> 电控 */
#define HOST_FRAME_DIR_UP         0x56u   /* 电控 -> 上位机 */

#define HOST_CMD_VEL              0x01u   /* 下行：速度 (len=12, total=18) */
#define HOST_CMD_ESTOP            0x02u   /* 下行：急停 (len=0,  total=6)  */
#define HOST_CMD_STATUS           0x10u   /* 上行：状态 (len=15, total=21) */

#define HOST_LEN_VEL              12u
#define HOST_LEN_ESTOP            0u
#define HOST_LEN_STATUS           15u
#define HOST_FRAME_OVERHEAD       6u      /* head(2) + cmd(1) + len(1) + crc(2) */

#define HOST_RX_FRAME_MAX         (HOST_FRAME_OVERHEAD + HOST_LEN_VEL)    /* 18 B */
#define HOST_STATUS_FRAME_SIZE    (HOST_FRAME_OVERHEAD + HOST_LEN_STATUS) /* 21 B */

/* 协议 v2.0 安全与周期参数 */
#define HOST_WD_TIMEOUT_MS        300u
#define HOST_VX_LIMIT             3.0f
#define HOST_VY_LIMIT             3.0f
#define HOST_OMEGA_LIMIT          5.0f

#ifndef HOST_STATUS_TX_MS
#define HOST_STATUS_TX_MS         20u     /* 50 Hz（20~50 Hz 合法区间） */
#endif

#ifndef HOST_TASK_PERIOD_MS
#define HOST_TASK_PERIOD_MS       10u
#endif

typedef struct
{
    float    vx;
    float    vy;
    float    omega;
    uint32_t sequence;
    uint32_t last_rx_tick;
    uint8_t  valid;
} HostVelocity_t;

typedef struct
{
    HostVelocity_t velocity;
    uint8_t        estop;
    uint8_t        timeout;
} HostVelocitySnapshot_t;

extern volatile HostVelocity_t g_host_vel;
extern volatile uint8_t        g_host_estop;
extern volatile uint8_t        g_host_timeout;
extern volatile uint8_t        g_host_start;
extern volatile uint8_t        g_host_start_override;

extern volatile uint32_t       g_host_rx_ok;
extern volatile uint32_t       g_host_rx_bad;
extern volatile uint32_t       g_host_estop_cnt;
extern volatile uint32_t       g_host_timeout_cnt;
extern volatile uint32_t       g_host_tx_ok;
extern volatile uint32_t       g_host_tx_fail;

void    UsbUpper_Init(void);
void    UsbUpper_OnUsbRx(uint8_t *src, uint16_t size);
void    UsbUpper_OnUsbTxComplete(void);

void    UsbUpper_SetStartState(uint8_t start);
uint8_t UsbUpper_GetStartState(void);
void    UsbUpper_SetStartColor(uint8_t blue);

void    UsbUpper_SetMeasuredVel(float vx, float vy, float wz);

uint8_t UsbUpper_GetVelocitySnapshot(HostVelocitySnapshot_t *out);
uint8_t UsbUpper_WatchdogTick1ms(void);

uint8_t Chassis_HostUnsafe(const HostVelocitySnapshot_t *host, uint32_t now);
void    Chassis_SendDriveCurrent(uint8_t index);

#endif /* __USB_UPPER_H__ */
