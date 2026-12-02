/*
 * ssctrl_1.c  (RTOS version - corrected)
 */
#include "ssctrl.h"
#include <string.h>

/* ---------------- Types ---------------- */
typedef struct
{
    uint32_t id;
    uint8_t  data[8];
} CanFrame_t;

/* ---------------- Globals ---------------- */
Flexcan_Ip_MsgBuffType aRxDataBuffer[FLEXCAN_NUMBER_OF_MSG];
uint8 rxResp[8] = {0};
uint8_t TF_Distance[5] = {0x55, 0xAA, 0x81, 0x00, 0xFA};

QueueHandle_t      uartDataQueue;
QueueHandle_t      canRxQueue;
SemaphoreHandle_t  canDataMutex;

volatile uint32_t g_canRxCount = 0U;          /* Debug: should increase when frames arrive */
static volatile uint16_t g_currentDistance = 0U;
static uint8_t g_targetHeight  = 60U;         /* Persistent state */
static uint8_t g_prevLumbarVal = 48U;

Flexcan_Ip_DataInfoType TxInfo = {
    .msg_id_type = FLEXCAN_MSG_ID_EXT,
    .data_length = 8U,
    .is_polling  = TRUE,
    .is_remote   = FALSE
};

Flexcan_Ip_DataInfoType RxInfo = {
    .msg_id_type = FLEXCAN_MSG_ID_EXT,
    .data_length = 8U,
    .is_polling  = FALSE,
    .is_remote   = FALSE
};

/* ---------------- ISR Callbacks ---------------- */

void FlexCAN_UserCallback(uint8 instance, Flexcan_Ip_EventType eventType,
                          uint32 buffIdx, const struct FlexCANState *driverState)
{
    BaseType_t hpw = pdFALSE;
    CanFrame_t frame;

    (void)instance;
    (void)buffIdx;
    (void)driverState;

    if (eventType == FLEXCAN_EVENT_RX_COMPLETE)
    {
        g_canRxCount++;

        /* Copy the frame out of the driver buffer before it can be overwritten */
        frame.id = aRxDataBuffer[RX_MB_IDX].msgId;
        memcpy(frame.data, aRxDataBuffer[RX_MB_IDX].data, sizeof(frame.data));
        (void)xQueueSendFromISR(canRxQueue, &frame, &hpw);

        /* Re-arm the receive buffer for the next frame */
        (void)FlexCAN_Ip_Receive(INST_FLEXCAN_0, RX_MB_IDX, &aRxDataBuffer[RX_MB_IDX], FALSE);
    }

    portYIELD_FROM_ISR(hpw);
}

void UART_UserCallback(const uint8 HwInstance, const Lpuart_Uart_Ip_EventType Event,
                       const void *UserData)
{
    BaseType_t hpw = pdFALSE;
    UART_Data_t msg;

    (void)HwInstance;
    (void)UserData;

    if (Event == LPUART_UART_IP_EVENT_RX_FULL)
    {
        memcpy(msg.rxResp, rxResp, sizeof(rxResp));
        (void)xQueueSendFromISR(uartDataQueue, &msg, &hpw);
    }

    /* Always re-arm so reception continues after errors too */
    (void)Lpuart_Uart_Ip_AsyncReceive(LPUART_UART_IP_INSTANCE_USING_0, rxResp, 8U);

    portYIELD_FROM_ISR(hpw);
}

/* ---------------- Init ---------------- */

/* Call FIRST in main(): creates objects before any interrupt can fire */
void App_CreateObjects(void)
{
    uartDataQueue = xQueueCreate(10U, sizeof(UART_Data_t));
    canRxQueue    = xQueueCreate(16U, sizeof(CanFrame_t));
    canDataMutex  = xSemaphoreCreateMutex();

    if ((uartDataQueue == NULL) || (canRxQueue == NULL) || (canDataMutex == NULL))
    {
        while (1) {}
    }
}

/* NOTE: clocks/pins/IntCtrl are initialised in init() before the scheduler starts */
boolean init(void)
{
    /* 1) Init clocks */

    if (Clock_Ip_Init(&Clock_Ip_aClockConfig[0]) != CLOCK_IP_SUCCESS) /* generated */
    {
        return false;
    }

    if (Port_Ci_Port_Ip_Init(NUM_OF_CONFIGURED_PINS_PortContainer_0_BOARD_InitPeripherals,
                             g_pin_mux_InitConfigArr_PortContainer_0_BOARD_InitPeripherals) != PORT_CI_PORT_SUCCESS)
    {
        return false;
    }

    if (IntCtrl_Ip_Init(&IntCtrlConfig_0) != INTCTRL_IP_STATUS_SUCCESS)
    {
        return false;
    }

    return TRUE;
}

void uart0_Init(void)
{
    /* No vTaskDelay here: this runs before the scheduler */
    (void)Lpuart_Uart_Ip_Init(LPUART_UART_IP_INSTANCE_USING_0, &Lpuart_Uart_Ip_xHwConfigPB_0);
    (void)Lpuart_Uart_Ip_AsyncReceive(LPUART_UART_IP_INSTANCE_USING_0, rxResp, 8U);
}

boolean Can0_Init(void)
{
    if (FlexCAN_Ip_Init(INST_FLEXCAN_0, &FlexCAN_State0, &FlexCAN_Config0) != E_OK)
        return FALSE;
    if (FlexCAN_Ip_SetRxMaskType(INST_FLEXCAN_0, FLEXCAN_RX_MASK_INDIVIDUAL) != E_OK)
        return FALSE;
    /* 0 = accept all IDs while debugging. Tighten to 0x1FFFFFFF later. */
    if (FlexCAN_Ip_SetRxIndividualMask(INST_FLEXCAN_0, RX_MB_IDX, 0x00000000U) != E_OK)
        return FALSE;
    if (FlexCAN_Ip_SetStartMode(INST_FLEXCAN_0) != E_OK)
        return FALSE;
    if (FlexCAN_Ip_ConfigRxMb(INST_FLEXCAN_0, RX_MB_IDX, &RxInfo, 0x00000000U) != E_OK)
        return FALSE;
    /* Arm RX now; the ISR re-arms it after every frame */
    if (FlexCAN_Ip_Receive(INST_FLEXCAN_0, RX_MB_IDX, &aRxDataBuffer[RX_MB_IDX], FALSE) != E_OK)
        return FALSE;

    return TRUE;
}

/* ---------------- J1939 helpers ---------------- */

uint32_t J1939_BuildId(uint8_t priority, uint32_t pgn, uint8_t srcAddr)
{
    uint8_t dp = (uint8_t)((pgn >> 16) & 0x01U);
    uint8_t pf = (uint8_t)((pgn >> 8) & 0xFFU);
    uint8_t ps = (pf < 240U) ? 0xFFU : (uint8_t)(pgn & 0xFFU);

    return (((uint32_t)(priority & 0x07U)) << 26) |
           (((uint32_t)dp) << 24) |
           (((uint32_t)pf) << 16) |
           (((uint32_t)ps) << 8)  |
           ((uint32_t)srcAddr);
}

/* outSrcAddr is OPTIONAL. Passing NULL must NOT return 0. */
uint32_t J1939_ParseId(uint32_t canId, uint8_t *outSrcAddr)
{
    uint8_t dp = (uint8_t)((canId >> 24) & 0x01U);
    uint8_t pf = (uint8_t)((canId >> 16) & 0xFFU);
    uint8_t ps = (uint8_t)((canId >> 8) & 0xFFU);
    uint32_t pgn;

    if (outSrcAddr != NULL)
    {
        *outSrcAddr = (uint8_t)(canId & 0xFFU);
    }

    pgn = (((uint32_t)dp) << 16) | (((uint32_t)pf) << 8);
    if (pf >= 240U)
    {
        pgn |= (uint32_t)ps;
    }
    return pgn;
}

/* Thread-safe send. Always 8 bytes (J1939 pads with 0xFF). */
boolean J1939_CAN_Send(uint8_t source_address, uint32_t pgn, uint8_t *data, uint8_t len)
{
    uint8_t txBuf[8];
    uint32_t canId;
    uint8_t  retry;
    boolean  ok = FALSE;

    if ((data == NULL) || (len == 0U) || (len > 8U))
    {
        return FALSE;
    }

    memset(txBuf, 0xFF, sizeof(txBuf));
    memcpy(txBuf, data, len);
    canId = J1939_BuildId(6U, pgn, source_address);

    if (xSemaphoreTake(canDataMutex, pdMS_TO_TICKS(100U)) != pdTRUE)
    {
        return FALSE;
    }

    if (FlexCAN_Ip_GetTransferStatus(INST_FLEXCAN_0, TX_MB_IDX) == FLEXCAN_STATUS_BUSY)
    {
        /* Previous frame still pending: abort so the MB cannot stay stuck */
        FlexCAN_Ip_AbortTransfer(INST_FLEXCAN_0, TX_MB_IDX);
    }

    if (FlexCAN_Ip_Send(INST_FLEXCAN_0, TX_MB_IDX, &TxInfo, canId, txBuf) == FLEXCAN_STATUS_SUCCESS)
    {
        /* Poll with a bounded wait; yield so other tasks run */
        for (retry = 0U; retry < 50U; retry++)
        {
            FlexCAN_Ip_MainFunctionWrite(INST_FLEXCAN_0, TX_MB_IDX);
            if (FlexCAN_Ip_GetTransferStatus(INST_FLEXCAN_0, TX_MB_IDX) != FLEXCAN_STATUS_BUSY)
            {
                ok = TRUE;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(1U));
        }

        if (!ok)
        {
            /* No ACK or bus error: abort so the next send is not blocked */
            FlexCAN_Ip_AbortTransfer(INST_FLEXCAN_0, TX_MB_IDX);
        }
    }

    xSemaphoreGive(canDataMutex);
    return ok;
}

/* ---------------- Control helpers (called only from CAN_Rx_Task) ---------------- */

static void Suspension_Handle(uint8_t val)
{
    int32_t err;

    if (val <= 1U)
    {
        g_targetHeight = 60U;
        return;
    }

    err = (int32_t)g_targetHeight - (int32_t)g_currentDistance;  /* >0: too low */

    if (err > 5)                       /* inflate */
    {
        Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_SUSP, 0);
        Gpio_Dio_Ip_WritePin(PORTB_BASE, SUSP_AIR_F, 1);
    }
    else if (err < -5)                 /* release */
    {
        Gpio_Dio_Ip_WritePin(PORTB_BASE, SUSP_AIR_F, 0);
        Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_SUSP, 1);
    }
    else                               /* hold (hysteresis band) */
    {
        Gpio_Dio_Ip_WritePin(PORTB_BASE, SUSP_AIR_F, 0);
        Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_SUSP, 0);
    }
}

static void Lumbar_Handle(uint8_t val)
{
    int16_t  delta;
    uint16_t absDelta;

    if (val == g_prevLumbarVal)
    {
        return;
    }

    /* int16_t avoids overflow when the difference is larger than 127 */
    delta    = (int16_t)val - (int16_t)g_prevLumbarVal;
    absDelta = (delta < 0) ? (uint16_t)(-delta) : (uint16_t)delta;

    if (delta > 0)                     /* inflate: 1 s per step */
    {
        Gpio_Dio_Ip_WritePin(PORTB_BASE, LUMB_AIR_F, 1);
        vTaskDelay(pdMS_TO_TICKS((uint32_t)absDelta * 1000U));
        Gpio_Dio_Ip_WritePin(PORTB_BASE, LUMB_AIR_F, 0);
        Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_LUMB, 0);
    }
    else                               /* release: 1 s per step */
    {
        Gpio_Dio_Ip_WritePin(PORTB_BASE, LUMB_AIR_F, 0);
        Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_LUMB, 1);
        vTaskDelay(pdMS_TO_TICKS((uint32_t)absDelta * 1000U));
        Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_LUMB, 0);
    }

    g_prevLumbarVal = val;
}

static void Emergency_Handle(uint8_t id)
{
    uint8_t fb[8] = {0};

    /* Feedback first, without holding any other lock */
    fb[0] = 2U;
    fb[1] = id;
    fb[2] = 0U;
    (void)J1939_CAN_Send(0x81U, 0xF106UL, fb, 8U);

    switch (id)
    {
        case 1U:   /* V1: Release suspension */
            Gpio_Dio_Ip_WritePin(PORTB_BASE, SUSP_AIR_F, 0);
            Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_SUSP, 1);
            vTaskDelay(pdMS_TO_TICKS(4000U));
            Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_SUSP, 0);
            break;

        case 2U:   /* V2: Release lumbar */
            Gpio_Dio_Ip_WritePin(PORTB_BASE, LUMB_AIR_F, 0);
            Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_LUMB, 1);
            vTaskDelay(pdMS_TO_TICKS(4000U));
            Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_LUMB, 0);
            break;

        case 3U:   /* V3: Release lumbar V2 */
            Gpio_Dio_Ip_WritePin(PORTB_BASE, LUMB_AIR_F, 0);
            Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_LUMB_V2, 1);
            vTaskDelay(pdMS_TO_TICKS(4000U));
            Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_LUMB_V2, 0);
            break;

        default:
            break;
    }
}

/* ---------------- Tasks ---------------- */

/* Single dispatcher: the only consumer of CAN frames */
static void CAN_Rx_Task(void *pvParameters)
{
    CanFrame_t frame;
    uint8_t    srcAddr;

    (void)pvParameters;

    for (;;)
    {
        if (xQueueReceive(canRxQueue, &frame, portMAX_DELAY) == pdTRUE)
        {
            if (J1939_ParseId(frame.id, &srcAddr) != 0xF104UL)
            {
                continue;   /* Not for this node */
            }

            uint8_t type = frame.data[0];
            uint8_t id   = frame.data[1];
            uint8_t val  = frame.data[2];

            if ((type == 1U) && (val == 1U))
            {
                Emergency_Handle(id);
            }
            else if ((type == 2U) && (id == 1U))
            {
                Suspension_Handle(val);
            }
            else if ((type == 2U) && (id == 2U))
            {
                Lumbar_Handle(val);
            }
        }
    }
}

/* Reads distance from the lidar UART queue and broadcasts it on CAN */
static void CAN_send_distance_Task2(void *pvParameters)
{
    UART_Data_t uartData;
    uint8_t     dist[2];

    (void)pvParameters;

    for (;;)
    {
        if (xQueueReceive(uartDataQueue, &uartData, portMAX_DELAY) == pdTRUE)
        {
            dist[0] = uartData.rxResp[4];
            dist[1] = uartData.rxResp[5];
            g_currentDistance = (uint16_t)(((uint16_t)dist[0] << 8) | dist[1]);

            (void)J1939_CAN_Send(0x81U, 0xF107UL, dist, 2U);
        }
    }
}

/* Requests a distance reading from the lidar periodically */
static void Lidar_Tx_Task(void *pvParameters)
{
    (void)pvParameters;

    for (;;)
    {
        (void)Lpuart_Uart_Ip_SyncSend(LPUART_UART_IP_INSTANCE_USING_0, TF_Distance, 5U, 100U);
        vTaskDelay(pdMS_TO_TICKS(50U));
    }
}

/* ---------------- Start-up ---------------- */

void App_StartTasks(void)
{
    xTaskCreate(CAN_Rx_Task,             "CanRx",   512, NULL, 4, NULL);  /* Highest: commands */
    xTaskCreate(CAN_send_distance_Task2, "CanDist", 256, NULL, 2, NULL);
    xTaskCreate(Lidar_Tx_Task,           "LidarTx", 256, NULL, 2, NULL);

    vTaskStartScheduler();
}
