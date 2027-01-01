#include "app.h"
#include "swerve.h"
#include "swerve_config.h"
#include "usb_upper.h"
#include <math.h>

#ifndef RC_TIMEOUT_MS
#define RC_TIMEOUT_MS 200u
#endif

TaskHandle_t Remote_Handle;
TaskHandle_t Remote_Analysis_Handle;
float Vx = 0;
float Vy = 0;
float Wz = 0;

void Remote(void *pvParameters)
{
    (void)pvParameters;
    g_comm_handle = Comm_Init(&huart5);
    RemoteCommInit(NULL);
    register_comm_recv_cb(recv_cb, 0x01, &recv_pack);

    portTickType xLastWakeTime = xTaskGetTickCount();
    for (;;)
    {
        vTaskDelayUntil(&xLastWakeTime, 2);
    }
}

void Remote_Analysis_Task(void *pvParameters)
{
    (void)pvParameters;
    for (;;)
    {
        Remote_Analysis();
    }
}

RcCmd_t      rc_cmd;
TaskHandle_t Chassis_Task_Handle;
TaskHandle_t Climbber_Task_Handle;

SwerveModule_t swerve[SWERVE_COUNT];

volatile uint32_t    can_tx_skip_cnt    = 0;
volatile uint8_t     chassis_stage      = 0;
volatile uint32_t    reset_loop_cnt     = 0;
volatile uint8_t     reset_done_mask    = 0;
volatile uint32_t    chassis_loop_cnt   = 0;
volatile UBaseType_t chassis_stack_free = 0;

volatile float g_chas_odom_x   = 0.0f;
volatile float g_chas_odom_y   = 0.0f;
volatile float g_chas_odom_yaw = 0.0f;

uint8_t           s_host_unsafe       = 0u;
uint8_t           s_host_stop_pending = 0u;
volatile uint8_t  s_drive_configured  = 0u;
volatile uint8_t  chassis_src_host    = 0u;

void Chassis_ToggleCtrlSrc(void)
{
    uint32_t primask = __get_PRIMASK();

    chassis_src_host = (chassis_src_host == 0u) ? 1u : 0u;

    rc_cmd.vx = 0.0f;
    rc_cmd.vy = 0.0f;
    rc_cmd.wz = 0.0f;

    __disable_irq();
    s_host_unsafe       = 0u;
    s_host_stop_pending = 0u;
    __set_PRIMASK(primask);
}

volatile uint8_t g_key_lvl[SWERVE_COUNT] = {0};

static void Chassis_KeyMirror(void)
{
    for (uint8_t i = 0; i < SWERVE_COUNT; i++)
    {
        g_key_lvl[i] = Swerve_KeyLevel(&swerve[i]);
    }
}

static void Chassis_ZeroDriveIntegrals(void)
{
    for (uint8_t i = 0u; i < SWERVE_COUNT; i++)
    {
        swerve[i].drive_pid.error_inter = 0.0f;
    }
}

static void Chassis_SetSteerLimits(float out_lim)
{
    for (uint8_t i = 0u; i < SWERVE_COUNT; i++)
    {
        swerve[i].steer.vel_pid.output_limit = out_lim;
    }
}

static void Chassis_SendZeroAll(int16_t *cur, uint8_t phase)
{
    uint8_t i;

    for (i = 0u; i < ((SWERVE_COUNT + 3u) / 4u) * 4u; i++)
    {
        cur[i] = 0;
    }
    MotorSend(&hcan1, 0x200, cur);
    MotorSend(&hcan2, 0x200, cur);
    if (SWERVE_COUNT > 4u)
    {
        MotorSend(&hcan1, 0x1FF, &cur[4]);
        MotorSend(&hcan2, 0x1FF, &cur[4]);
    }

    if (phase == 0u)
    {
        for (i = 0u; i < (uint8_t)((SWERVE_COUNT + 1u) / 2u); i++)
        {
            if (swerve[i].drive.hcan != NULL && swerve[i].drive.motor_id != 0u)
            {
                (void)VESC_SetCurrent(&swerve[i].drive, 0.0f);
            }
        }
    }
    else
    {
        for (i = (uint8_t)((SWERVE_COUNT + 1u) / 2u); i < SWERVE_COUNT; i++)
        {
            if (swerve[i].drive.hcan != NULL && swerve[i].drive.motor_id != 0u)
            {
                (void)VESC_SetCurrent(&swerve[i].drive, 0.0f);
            }
        }
    }
}

static void Chassis_EnsureCanStarted(void)
{
    if (hcan1.State != HAL_CAN_STATE_LISTENING)
    {
        (void)HAL_CAN_Start(&hcan1);
        (void)HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    }
    if (hcan2.State != HAL_CAN_STATE_LISTENING)
    {
        (void)HAL_CAN_Start(&hcan2);
        (void)HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);
    }
}

static void Chassis_GetCmd(float *vx, float *vy, float *wz)
{
    HostVelocitySnapshot_t host;
    TickType_t now = xTaskGetTickCount();
    (void)UsbUpper_GetVelocitySnapshot(&host);

    if (chassis_src_host != 0u)
    {
        if ((host.velocity.valid != 0u) && (Chassis_HostUnsafe(&host, HAL_GetTick()) == 0u))
        {
            /* 协议 v2.0 统一符号：前正 / 左正 / 逆时针正 */
            *vx = host.velocity.vx;
            *vy = host.velocity.vy;
            *wz = host.velocity.omega;
            return;
        }
        *vx = 0.0f;
        *vy = 0.0f;
        *wz = 0.0f;
        return;
    }

    /* 遥控模式失联保护：超时或未收到首帧强制归零 */
    if ((rc_cmd.tick == 0u) || ((uint32_t)(now - rc_cmd.tick) > pdMS_TO_TICKS(RC_TIMEOUT_MS)))
    {
        *vx = 0.0f;
        *vy = 0.0f;
        *wz = 0.0f;
        return;
    }

    *vy = rc_cmd.vx;
    *vx = rc_cmd.vy;
    *wz = rc_cmd.wz;
}

void Chassis_HostStopFromISR(uint8_t unsafe)
{
    (void)unsafe;
}

RobStride_t  left;
RobStride_t  right;
RobStride_t  back;
Motor3508Ex_t left_motor  = { .ID = 0x205, .hcan = &hcan2 };
Motor3508Ex_t right_motor = { .ID = 0x206, .hcan = &hcan2 };
Motor3508Ex_t back_motor  = { .ID = 0x207, .hcan = &hcan2 };

void Climbber_Task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    (void)pvParameters;
    for (;;)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CLIMBBER_TASK_PERIOD_MS));
    }
}

void Chassis_Task(void *pvParameters)
{
    TickType_t t0;
    TickType_t last_wake;
    int16_t    cur[((SWERVE_COUNT + 3u) / 4u) * 4u] = {0};
    static uint8_t tx_phase = 0u;
    uint8_t    i;
    uint8_t    reset_ok = 0u;

    (void)pvParameters;

    chassis_stage      = 0;
    s_drive_configured = 0u;
    Swerve_Config(swerve);
    s_drive_configured = 1u;
    Chassis_EnsureCanStarted();

    chassis_stage = 1;
    t0 = xTaskGetTickCount();
    while (!Swerve_AllReady(swerve) && ((xTaskGetTickCount() - t0) < pdMS_TO_TICKS(3000)))
    {
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    chassis_stage   = 2;
    reset_done_mask = 0u;
    Chassis_SetSteerLimits(SWERVE_RESET_CUR_LIMIT);
    t0              = xTaskGetTickCount();
    last_wake       = t0;
    while (!Swerve_ResetStep(swerve, cur))
    {
        reset_loop_cnt++;
        Chassis_KeyMirror();
        for (i = 0u; i < SWERVE_COUNT; i++)
        {
            if (Swerve_IsResetDone(&swerve[i]) != 0u)
            {
                reset_done_mask |= (uint8_t)(1u << i);
            }
        }
        MotorSend(&hcan1, 0x200, cur);
        MotorSend(&hcan2, 0x200, cur);
        if (SWERVE_COUNT > 4u)
        {
            MotorSend(&hcan1, 0x1FF, &cur[4]);
            MotorSend(&hcan2, 0x1FF, &cur[4]);
        }
        if ((xTaskGetTickCount() - t0) > pdMS_TO_TICKS(8000))
        {
            break;
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CHASSIS_TASK_PERIOD_MS));
    }

    for (i = 0u; i < SWERVE_COUNT; i++)
    {
        if (Swerve_IsResetDone(&swerve[i]) != 0u)
        {
            reset_done_mask |= (uint8_t)(1u << i);
        }
    }
    reset_ok = (reset_done_mask == (uint8_t)((1u << SWERVE_COUNT) - 1u)) ? 1u : 0u;

    if (reset_ok == 0u)
    {
        /* 复位失败硬锁死：禁止进入运行态，持续零输出并上报 start=0 */
        chassis_stage = 4;
        Chassis_SetSteerLimits(0.0f);
        Chassis_ZeroDriveIntegrals();
        UsbUpper_SetStartState(0u);
        last_wake = xTaskGetTickCount();
        for (;;)
        {
            chassis_loop_cnt++;
            Chassis_KeyMirror();
            chassis_stack_free = uxTaskGetStackHighWaterMark(NULL);
            UsbUpper_SetStartState(0u);
            UsbUpper_SetMeasuredVel(0.0f, 0.0f, 0.0f);
            Chassis_SendZeroAll(cur, tx_phase);
            tx_phase ^= 1u;
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CHASSIS_TASK_PERIOD_MS));
        }
    }

    Chassis_SetSteerLimits(SWERVE_STEER_CUR_LIMIT);
    chassis_stage = 3;
    Swerve_OdomReset();
    g_chas_odom_x   = 0.0f;
    g_chas_odom_y   = 0.0f;
    g_chas_odom_yaw = 0.0f;
    last_wake       = xTaskGetTickCount();

    for (;;)
    {
        float vx, vy, wz;
        HostVelocitySnapshot_t host;
        uint8_t host_unsafe;
        uint8_t start_flag;

        chassis_loop_cnt++;
        Chassis_KeyMirror();
        chassis_stack_free = uxTaskGetStackHighWaterMark(NULL);

        Chassis_GetCmd(&vx, &vy, &wz);

        /* 无陀螺仪模式：跳过 WzLoop，直接按运动学解算 */
        Swerve_ControlStep(swerve, vx, vy, wz, cur);
        (void)Swerve_OdomStep(swerve, vx, vy, wz, CHASSIS_TASK_PERIOD_MS * 0.001f);

        (void)UsbUpper_GetVelocitySnapshot(&host);
        host_unsafe = (chassis_src_host != 0u) ? Chassis_HostUnsafe(&host, HAL_GetTick()) : 0u;
        if ((chassis_src_host != 0u) && (host_unsafe != 0u))
        {
            Chassis_ZeroDriveIntegrals();
        }

        /* 仅在自动模式、复位到位且无急停/看门狗闭锁时上报 start=1 */
        start_flag = ((chassis_src_host != 0u) && (reset_ok != 0u) && (host_unsafe == 0u)) ? 1u : 0u;
        UsbUpper_SetStartState(start_flag);
        UsbUpper_SetMeasuredVel(g_chas_act_vx_now, g_chas_act_vy_now, g_chas_act_wz_now);

        MotorSend(&hcan1, 0x200, cur);
        MotorSend(&hcan2, 0x200, cur);
        if (SWERVE_COUNT > 4u)
        {
            MotorSend(&hcan1, 0x1FF, &cur[4]);
            MotorSend(&hcan2, 0x1FF, &cur[4]);
        }

        if (tx_phase == 0u)
        {
            for (i = 0u; i < (uint8_t)((SWERVE_COUNT + 1u) / 2u); i++)
            {
                Chassis_SendDriveCurrent(i);
            }
        }
        else
        {
            for (i = (uint8_t)((SWERVE_COUNT + 1u) / 2u); i < SWERVE_COUNT; i++)
            {
                Chassis_SendDriveCurrent(i);
            }
        }
        tx_phase ^= 1u;

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CHASSIS_TASK_PERIOD_MS));
    }
}

uint32_t ID = 0;

static void Can_RxDispatch(CAN_HandleTypeDef *hcan, uint32_t id, uint8_t *data)
{
    uint8_t i;
    if (hcan == NULL) { return; }
    for (i = 0u; i < SWERVE_COUNT; i++)
    {
        if (swerve[i].steer.hcan != NULL)
        {
            Motor2006Recv(&swerve[i].steer, hcan, id, data);
        }
        if (swerve[i].drive.hcan != NULL)
        {
            VESC_ReceiveHandler(&swerve[i].drive, hcan, id, data);
        }
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    uint8_t  Recv[8] = {0};
    uint32_t id      = CAN_Receive_DataFrame(hcan, Recv);
    ID = id;
    Can_RxDispatch(hcan, id, Recv);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    uint8_t  Recv[8] = {0};
    uint32_t id      = CAN_Receive_DataFrame(hcan, Recv);
    Can_RxDispatch(hcan, id, Recv);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart->Instance == UART5)
    {
        HAL_UART_DMAStop(&huart5);
        Comm_UART_IRQ_Handle(g_comm_handle, &huart5, usart5_dma_buff, size);
        HAL_UARTEx_ReceiveToIdle_DMA(&huart5, usart5_dma_buff, sizeof(usart5_dma_buff));
        __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART4)
    {
        uint32_t isrflags;
        HAL_UART_DMAStop(&huart4);
        isrflags = READ_REG(huart4.Instance->SR);
        if (isrflags & (USART_SR_ORE | USART_SR_NE | USART_SR_FE))
        {
            volatile uint32_t tmp_sr = READ_REG(huart4.Instance->SR);
            volatile uint32_t tmp_dr = READ_REG(huart4.Instance->DR);
            (void)tmp_sr;
            (void)tmp_dr;
        }
        huart4.ErrorCode = HAL_UART_ERROR_NONE;
        huart4.RxState   = HAL_UART_STATE_READY;
        huart4.gState    = HAL_UART_STATE_READY;
        __HAL_UART_ENABLE_IT(&huart4, UART_IT_IDLE);
        HAL_UARTEx_ReceiveToIdle_DMA(&huart4, usart4_dma_buff, sizeof(usart4_dma_buff));
        __HAL_DMA_DISABLE_IT(huart4.hdmarx, DMA_IT_HT);
        return;
    }

    if (huart->Instance == UART5)
    {
        uint32_t isrflags = READ_REG(huart5.Instance->SR);
        HAL_UART_DMAStop(huart);
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        huart->RxState   = HAL_UART_STATE_READY;
        huart->gState    = HAL_UART_STATE_READY;
        if (isrflags & (USART_SR_ORE | USART_SR_NE | USART_SR_FE))
        {
            volatile uint32_t temp_sr = READ_REG(huart5.Instance->SR);
            volatile uint32_t temp_dr = READ_REG(huart5.Instance->DR);
            (void)temp_sr;
            (void)temp_dr;
        }
        Comm_UART_IRQ_Handle(g_comm_handle, &huart5, usart5_dma_buff, 0);
        HAL_UARTEx_ReceiveToIdle_DMA(&huart5, usart5_dma_buff, sizeof(usart5_dma_buff));
        __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT);
    }
}
