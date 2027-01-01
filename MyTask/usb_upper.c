/**
 * @file    usb_upper.c
 * @brief   R1 底盘串口协议 v2.0（USB CDC）
 *          下行 AA 55: 0x01(12B 速度/喂狗), 0x02(0B 急停)
 *          上行 AA 56: 0x10(15B 状态, 20~50 Hz + start 翻转即发)
 */
#include "usb_upper.h"
#include "config.h"
#include "usb_trans.h"
#include "usbd_cdc_if.h"
#include "app.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

#ifndef HOST_WD_TIMEOUT_MS
#define HOST_WD_TIMEOUT_MS     300u
#endif
#ifndef HOST_VX_LIMIT
#define HOST_VX_LIMIT          3.0f
#endif
#ifndef HOST_VY_LIMIT
#define HOST_VY_LIMIT          3.0f
#endif
#ifndef HOST_OMEGA_LIMIT
#define HOST_OMEGA_LIMIT       5.0f
#endif
#ifndef HOST_STATUS_TX_MS
#define HOST_STATUS_TX_MS      20u
#endif
#ifndef HOST_TASK_PERIOD_MS
#define HOST_TASK_PERIOD_MS    10u
#endif

/* ------------------------------------------------------------------ */
/* 对外变量                                                            */
/* ------------------------------------------------------------------ */
volatile HostVelocity_t g_host_vel;
volatile uint8_t        g_host_estop          = 0u;
volatile uint8_t        g_host_timeout        = 1u;
volatile uint8_t        g_host_start          = 0u;
volatile uint8_t        g_host_start_override = 0u;

volatile uint32_t       g_host_rx_ok          = 0u;
volatile uint32_t       g_host_rx_bad         = 0u;
volatile uint32_t       g_host_estop_cnt      = 0u;
volatile uint32_t       g_host_timeout_cnt    = 0u;
volatile uint32_t       g_host_tx_ok          = 0u;
volatile uint32_t       g_host_tx_fail        = 0u;

/* ------------------------------------------------------------------ */
/* 解析状态机                                                          */
/* ------------------------------------------------------------------ */
typedef enum
{
    RX_WAIT_AA = 0,
    RX_WAIT_55,
    RX_WAIT_CMD,
    RX_WAIT_LEN,
    RX_WAIT_DATA_CRC
} RxState_t;

static RxState_t  s_rx_state = RX_WAIT_AA;
static uint8_t    s_rx_cmd   = 0u;
static uint8_t    s_rx_len   = 0u;
static uint8_t    s_rx_idx   = 0u;
static uint8_t    s_rx_buf[HOST_LEN_VEL + 2u];
static uint32_t   s_rx_gen   = 0u;

/* 上行状态缓存 */
static volatile float    s_meas_vx     = 0.0f;
static volatile float    s_meas_vy     = 0.0f;
static volatile float    s_meas_wz     = 0.0f;
static volatile uint8_t  s_start_state = 0u;
static volatile uint8_t  s_start_dirty = 0u;
static volatile uint8_t  s_wd_inited   = 0u;

static uint8_t    s_tx_buf[HOST_STATUS_FRAME_SIZE];
static TickType_t s_last_tx_tick = 0u;

static uint16_t crc16_modbus(const uint8_t *d, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    for (uint16_t i = 0u; i < len; i++)
    {
        crc ^= (uint16_t)d[i];
        for (uint8_t b = 0u; b < 8u; b++)
        {
            crc = ((crc & 1u) != 0u)
                ? (uint16_t)((crc >> 1) ^ 0xA001u)
                : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

static uint8_t float_is_finite_safe(float v)
{
    return ((v == v) && (v <= 3.0e38f) && (v >= -3.0e38f)) ? 1u : 0u;
}

static float clamp_f(float v, float lo, float hi)
{
    if (v > hi) { return hi; }
    if (v < lo) { return lo; }
    return v;
}

static void host_handle_frame(uint8_t cmd, const uint8_t *data, uint8_t len)
{
    uint32_t primask;

    if (cmd == HOST_CMD_ESTOP)
    {
        if (len != HOST_LEN_ESTOP)
        {
            g_host_rx_bad++;
            return;
        }
        primask = __get_PRIMASK();
        __disable_irq();
        g_host_estop    = 1u;
        g_host_vel.vx   = 0.0f;
        g_host_vel.vy   = 0.0f;
        g_host_vel.omega = 0.0f;
        __set_PRIMASK(primask);

        g_host_estop_cnt++;
        g_host_rx_ok++;
        return;
    }

    if (cmd == HOST_CMD_VEL)
    {
        float   vx, vy, wz;
        uint8_t nonzero;

        if (len != HOST_LEN_VEL)
        {
            g_host_rx_bad++;
            return;
        }

        memcpy(&vx, &data[0], 4u);
        memcpy(&vy, &data[4], 4u);
        memcpy(&wz, &data[8], 4u);

        if (!float_is_finite_safe(vx) || !float_is_finite_safe(vy) || !float_is_finite_safe(wz))
        {
            g_host_rx_bad++;
            return;
        }

        vx = clamp_f(vx, -HOST_VX_LIMIT, HOST_VX_LIMIT);
        vy = clamp_f(vy, -HOST_VY_LIMIT, HOST_VY_LIMIT);
        wz = clamp_f(wz, -HOST_OMEGA_LIMIT, HOST_OMEGA_LIMIT);
        nonzero = ((vx != 0.0f) || (vy != 0.0f) || (wz != 0.0f)) ? 1u : 0u;

        primask = __get_PRIMASK();
        __disable_irq();

        g_host_vel.last_rx_tick = HAL_GetTick();
        g_host_vel.valid        = 1u;
        g_host_vel.sequence++;
        g_host_timeout          = 0u;

        if (g_host_estop != 0u)
        {
            if (nonzero != 0u)
            {
                /* 协议 v2.0：急停闭锁期间收到非零 0x01 自动解除闭锁 */
                g_host_estop     = 0u;
                g_host_vel.vx    = vx;
                g_host_vel.vy    = vy;
                g_host_vel.omega = wz;
            }
            else
            {
                g_host_vel.vx    = 0.0f;
                g_host_vel.vy    = 0.0f;
                g_host_vel.omega = 0.0f;
            }
        }
        else
        {
            g_host_vel.vx    = vx;
            g_host_vel.vy    = vy;
            g_host_vel.omega = wz;
        }

        __set_PRIMASK(primask);
        g_host_rx_ok++;
        return;
    }

    g_host_rx_bad++;
}

static void rx_feed_byte(uint8_t b)
{
    switch (s_rx_state)
    {
    case RX_WAIT_AA:
        if (b == HOST_FRAME_HEAD0) { s_rx_state = RX_WAIT_55; }
        break;

    case RX_WAIT_55:
        if (b == HOST_FRAME_DIR_DOWN) { s_rx_state = RX_WAIT_CMD; }
        else if (b == HOST_FRAME_HEAD0) { s_rx_state = RX_WAIT_55; }
        else { s_rx_state = RX_WAIT_AA; }
        break;

    case RX_WAIT_CMD:
        s_rx_cmd   = b;
        s_rx_state = RX_WAIT_LEN;
        break;

    case RX_WAIT_LEN:
        s_rx_len = b;
        if ((s_rx_cmd == HOST_CMD_ESTOP && s_rx_len == HOST_LEN_ESTOP) ||
            (s_rx_cmd == HOST_CMD_VEL   && s_rx_len == HOST_LEN_VEL))
        {
            s_rx_idx   = 0u;
            s_rx_state = RX_WAIT_DATA_CRC;
        }
        else
        {
            g_host_rx_bad++;
            s_rx_state = (b == HOST_FRAME_HEAD0) ? RX_WAIT_55 : RX_WAIT_AA;
        }
        break;

    case RX_WAIT_DATA_CRC:
        s_rx_buf[s_rx_idx++] = b;
        if (s_rx_idx >= (uint8_t)(s_rx_len + 2u))
        {
            uint8_t  crc_buf[1u + 1u + HOST_LEN_VEL];
            uint16_t calc_crc, recv_crc;

            crc_buf[0] = s_rx_cmd;
            crc_buf[1] = s_rx_len;
            if (s_rx_len > 0u)
            {
                memcpy(&crc_buf[2], s_rx_buf, s_rx_len);
            }

            calc_crc = crc16_modbus(crc_buf, (uint16_t)(2u + s_rx_len));
            recv_crc = (uint16_t)s_rx_buf[s_rx_len] | ((uint16_t)s_rx_buf[s_rx_len + 1u] << 8);

            if (calc_crc == recv_crc)
            {
                host_handle_frame(s_rx_cmd, s_rx_buf, s_rx_len);
            }
            else
            {
                g_host_rx_bad++;
            }

            s_rx_state = RX_WAIT_AA;
            s_rx_idx   = 0u;
        }
        break;

    default:
        s_rx_state = RX_WAIT_AA;
        s_rx_idx   = 0u;
        break;
    }
}

void UsbUpper_OnUsbRx(uint8_t *src, uint16_t size)
{
    uint32_t gen;

    if ((src == NULL) || (size == 0u)) { return; }

    gen = USB_CDC_GetDeliveryGeneration();
    if (gen != s_rx_gen)
    {
        s_rx_gen   = gen;
        s_rx_state = RX_WAIT_AA;
        s_rx_idx   = 0u;
    }

    for (uint16_t i = 0u; i < size; i++)
    {
        rx_feed_byte(src[i]);
    }
}

static void host_send_status_now(TickType_t now)
{
    float    vx, vy, wz;
    uint8_t  start, estop, wd;
    uint16_t crc;
    uint32_t primask;

    if ((USB_CDC_IsConfigured() == 0u) || (CDC_TransmitBusy_FS() != 0u)) { return; }

    primask = __get_PRIMASK();
    __disable_irq();
    vx    = s_meas_vx;
    vy    = s_meas_vy;
    wz    = s_meas_wz;
    start = s_start_state;
    estop = g_host_estop;
    wd    = g_host_timeout;
    __set_PRIMASK(primask);

    if (!float_is_finite_safe(vx)) { vx = 0.0f; }
    if (!float_is_finite_safe(vy)) { vy = 0.0f; }
    if (!float_is_finite_safe(wz)) { wz = 0.0f; }

    s_tx_buf[0] = HOST_FRAME_HEAD0;
    s_tx_buf[1] = HOST_FRAME_DIR_UP;
    s_tx_buf[2] = HOST_CMD_STATUS;
    s_tx_buf[3] = (uint8_t)HOST_LEN_STATUS;

    memcpy(&s_tx_buf[4],  &vx, 4u);
    memcpy(&s_tx_buf[8],  &vy, 4u);
    memcpy(&s_tx_buf[12], &wz, 4u);
    s_tx_buf[16] = (start != 0u) ? 1u : 0u;
    s_tx_buf[17] = (estop != 0u) ? 1u : 0u;
    s_tx_buf[18] = (wd    != 0u) ? 1u : 0u;

    crc = crc16_modbus(&s_tx_buf[2], 1u + 1u + HOST_LEN_STATUS);
    s_tx_buf[19] = (uint8_t)(crc & 0xFFu);
    s_tx_buf[20] = (uint8_t)(crc >> 8);

    if (CDC_Transmit_FS(s_tx_buf, HOST_STATUS_FRAME_SIZE) == USBD_OK)
    {
        s_last_tx_tick = now;
        s_start_dirty  = 0u;
        g_host_tx_ok++;
    }
    else
    {
        g_host_tx_fail++;
    }
}

void UsbUpper_SetMeasuredVel(float vx, float vy, float wz)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_meas_vx = vx;
    s_meas_vy = vy;
    s_meas_wz = wz;
    __set_PRIMASK(primask);
}

void UsbUpper_SetStartState(uint8_t start)
{
    uint8_t  next    = (start != 0u) ? 1u : 0u;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (next != s_start_state)
    {
        s_start_state = next;
        g_host_start  = next;
        s_start_dirty = 1u;
    }
    __set_PRIMASK(primask);
}

uint8_t UsbUpper_GetStartState(void)
{
    return s_start_state;
}

void UsbUpper_SetStartColor(uint8_t blue)
{
    (void)blue;
}

void UsbUpper_OnUsbTxComplete(void)
{
}

static uint8_t host_wd_update(uint32_t now)
{
    if (s_wd_inited == 0u) { return 0u; }

    if (g_host_vel.valid == 0u)
    {
        g_host_timeout = 1u;
    }
    else if ((uint32_t)(now - g_host_vel.last_rx_tick) > HOST_WD_TIMEOUT_MS)
    {
        if (g_host_timeout == 0u)
        {
            g_host_timeout = 1u;
            g_host_timeout_cnt++;
        }
    }

    return ((g_host_estop != 0u) || (g_host_timeout != 0u)) ? 1u : 0u;
}

uint8_t UsbUpper_WatchdogTick1ms(void)
{
    return host_wd_update(HAL_GetTick());
}

uint8_t UsbUpper_GetVelocitySnapshot(HostVelocitySnapshot_t *out)
{
    uint32_t primask;
    if (out == NULL) { return 0u; }

    primask = __get_PRIMASK();
    __disable_irq();
    out->velocity.vx           = g_host_vel.vx;
    out->velocity.vy           = g_host_vel.vy;
    out->velocity.omega        = g_host_vel.omega;
    out->velocity.sequence     = g_host_vel.sequence;
    out->velocity.last_rx_tick = g_host_vel.last_rx_tick;
    out->velocity.valid        = g_host_vel.valid;
    out->estop                 = g_host_estop;
    out->timeout               = g_host_timeout;
    __set_PRIMASK(primask);
    return 1u;
}

uint8_t Chassis_HostUnsafe(const HostVelocitySnapshot_t *host, uint32_t now)
{
    if (host == NULL) { return 1u; }
    if (host->estop != 0u) { return 1u; }
    if (host->velocity.valid == 0u) { return 1u; }
    if (host->timeout != 0u) { return 1u; }
    if ((uint32_t)(now - host->velocity.last_rx_tick) > HOST_WD_TIMEOUT_MS) { return 1u; }
    return 0u;
}

void Chassis_SendDriveCurrent(uint8_t index)
{
    HostVelocitySnapshot_t host;
    uint32_t primask;
    VESC_t *drive = &swerve[index].drive;

    primask = __get_PRIMASK();
    __disable_irq();
    (void)UsbUpper_GetVelocitySnapshot(&host);
    if ((s_drive_configured != 0u) && (drive->hcan != NULL) && (drive->motor_id != 0u) &&
        (drive->hcan->State == HAL_CAN_STATE_LISTENING))
    {
        if ((chassis_src_host != 0u) && (Chassis_HostUnsafe(&host, HAL_GetTick()) != 0u))
        {
            /* 急停/超时期间持续下发 0 A 保护，避免仅发一次丢帧后滑行 */
            (void)VESC_SetCurrent(drive, 0.0f);
        }
        else
        {
            (void)VESC_SetCurrent(drive, swerve[index].drive_current);
        }
    }
    __set_PRIMASK(primask);
}

static void UsbUpper_Task(void *argument)
{
    uint8_t    inited    = 0u;
    TickType_t last_wake = xTaskGetTickCount();

    (void)argument;

    for (;;)
    {
        TickType_t now = xTaskGetTickCount();

        if ((inited == 0u) && (USB_CDC_IsConfigured() != 0u))
        {
            if (USB_CDC_Init(UsbUpper_OnUsbRx, NULL, NULL) == pdPASS)
            {
                inited = 1u;
            }
        }

        if (inited != 0u)
        {
            uint8_t need_immediate = s_start_dirty;
            uint8_t period_due     = ((uint32_t)(now - s_last_tx_tick) >= pdMS_TO_TICKS(HOST_STATUS_TX_MS)) ? 1u : 0u;
            if ((need_immediate != 0u) || (period_due != 0u))
            {
                host_send_status_now(now);
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(HOST_TASK_PERIOD_MS));
    }
}

void UsbUpper_Init(void)
{
    memset((void *)&g_host_vel, 0, sizeof(g_host_vel));
    g_host_estop          = 0u;
    g_host_timeout        = 1u;
    g_host_start          = 0u;
    g_host_start_override = 0u;

    g_host_rx_ok          = 0u;
    g_host_rx_bad         = 0u;
    g_host_estop_cnt      = 0u;
    g_host_timeout_cnt    = 0u;
    g_host_tx_ok          = 0u;
    g_host_tx_fail        = 0u;

    s_rx_state            = RX_WAIT_AA;
    s_rx_idx              = 0u;
    s_start_state         = 0u;
    s_start_dirty         = 0u;
    s_last_tx_tick        = 0u;
    s_wd_inited           = 1u;

    configASSERT(xTaskCreate(UsbUpper_Task, "usb_upper", 256, NULL, 3, NULL) == pdPASS);
}
