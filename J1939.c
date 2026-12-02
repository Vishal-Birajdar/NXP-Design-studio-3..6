#include "J1939.h"

/* Real backing storage array to hold incoming FlexCAN message payload data */
uint8 rxPayloadBuffers[FLEXCAN_NUMBER_OF_MSG][8];

Flexcan_Ip_MsgBuffType aRxDataBuffer[FLEXCAN_NUMBER_OF_MSG];
Flexcan_Ip_StatusType status;
Flexcan_Ip_StatusType Rxstatus;
volatile boolean bRxFlag;
uint8 rxResp[8] = {0};
uint8_t TxData[8];
uint8 aliveData[8] = {0};
uint8_t LidarHeight[8] = {0};

uint8_t g_targetHeight = 0;         // Persistent target for suspension
static uint8_t g_prevLumbarVal = 48; // Remember last lumbar position

Lpuart_Uart_Ip_StatusType lpuartStatus;
uint8_t TF_Distance[5] = {0x55, 0xAA, 0x81, 0, 0xFA};
volatile uint8_t currentVal = 0;
uint32_t g_lumbarStartTime = 0U; // Snapshot of time when action started
uint32_t g_lumbarDurationTicks = 0U;

static int8_t delta;
static uint8_t abs_delta;

/* FIX 1: Port pointer must match the SDK base address structure type (GPIO_Type*) */
static GPIO_Type* g_TimedPort = NULL;
static uint16_t  g_TimedPin = 0 ;
volatile uint16_t distance;
static uint32_t g_lastAliveTick = 0;

const uint32_t ALIVE_INTERVAL_TICKS = 5000000U;

Flexcan_Ip_DataInfoType TxInfo = {
    .msg_id_type = FLEXCAN_MSG_ID_EXT,
    .data_length = 8U,
    .is_polling = TRUE,
    .is_remote = FALSE};
Flexcan_Ip_DataInfoType RxInfo = {
    .msg_id_type = FLEXCAN_MSG_ID_EXT,
    .data_length = 8U,
    .is_polling = FALSE,
    .is_remote = FALSE
};

void OsIfDelay(uint32 timeoutMs)
{
    uint32 curTime = 0u;
    uint32 endTime = 0u;
    uint32 timeoutCnt = 0u;

    curTime = OsIf_GetCounter(OSIF_COUNTER_SYSTEM);
    timeoutCnt = OsIf_MicrosToTicks(timeoutMs * 1000u, OSIF_COUNTER_SYSTEM);

    while(1)
    {
        endTime += OsIf_GetElapsed(&curTime, OSIF_COUNTER_SYSTEM);

        if(timeoutCnt <= endTime)
        {
            break;
        }
    }
}

void FlexCAN_UserCallback(uint8 instance, Flexcan_Ip_EventType eventType, uint32 buffIdx, const struct FlexCANState *driverState)
{
    if (FLEXCAN_EVENT_RX_COMPLETE == eventType)
    {
        bRxFlag = TRUE;
        Gpio_Dio_Ip_WritePin(IP_PTD, 15U, 1);

        /* Re-arm CAN controller */
        (void)FlexCAN_Ip_Receive(INST_FLEXCAN_0,
                                 RX_MB_IDX,
                                 &aRxDataBuffer[0],
                                 FALSE);
    }

    (void)instance;
    (void)buffIdx;
    (void)driverState;
}
void LpitNotification(void)
{
    /* TIME IS UP! Turn off the valve we were timing */
    if (g_TimedPort != 0)
    {
        Gpio_Dio_Ip_WritePin(g_TimedPort, g_TimedPin, 0);
    }

    /* Stop the timer and clear state */
    Lpit_Gpt_Ip_StopTimer(0U, 0U);
    g_TimedPort = 0;
    g_TimedPin = 0;
}

 uint32_t J1939_BuildId(uint8_t priority, uint32_t pgn, uint8_t srcAddr)
{
    uint8_t dp = (uint8_t)((pgn >> 16) & 0x01U);
    uint8_t pf = (uint8_t)((pgn >> 8) & 0xFFU);
    uint8_t ps;

    if (pf < 240U)
    {
        ps = 0xFFU;
    }
    else
    {
        ps = (uint8_t)(pgn & 0xFFU);
    }

    return (((uint32_t)(priority & 0x07U)) << 26) |
           (((uint32_t)(dp & 0x01U)) << 24) |
           (((uint32_t)pf) << 16) |
           (((uint32_t)ps) << 8) |
           ((uint32_t)srcAddr);
}

/* FIX 2: Corrected function parameters to receive output memory pointers safely */
 void J1939_ParseId(uint32_t canId, uint32_t *outPgn, uint8_t *outSrcAddr)
{
    if ((outPgn == NULL) || (outSrcAddr == NULL))
    {
        return;
    }

    uint8_t dp = (uint8_t)((canId >> 24) & 0x01U);
    uint8_t pf = (uint8_t)((canId >> 16) & 0xFFU);
    uint8_t ps = (uint8_t)((canId >> 8) & 0xFFU);
    *outSrcAddr = (uint8_t)(canId & 0xFFU);

    if (pf < 240U)
    {
        *outPgn = (((uint32_t)dp) << 16) |
                  (((uint32_t)pf) << 8);
    }
    else
    {
        *outPgn = (((uint32_t)dp) << 16) |
                  (((uint32_t)pf) << 8) |
                  ((uint32_t)ps);
    }
}

void Init(void)
{
    Clock_Ip_Init(&Clock_Ip_aClockConfig[0]);
    Port_Ci_Port_Ip_Init(NUM_OF_CONFIGURED_PINS_PortContainer_0_BOARD_InitPeripherals,
            g_pin_mux_InitConfigArr_PortContainer_0_BOARD_InitPeripherals);

    /* Initialize Interrupt */
    IntCtrl_Ip_Init(&IntCtrlConfig_0);
    OsIf_Init(NULL_PTR);
    /* FIX 3: Assign a valid physical RAM storage buffer to prevent MB NULL-pointer writes */
//    for (uint8_t i = 0; i < FLEXCAN_NUMBER_OF_MSG; i++)
//    {
//        aRxDataBuffer[i].data = &rxPayloadBuffers[i][0];
//    }

    /* FIX 4: Ensure GPT/LPIT timer is initialized here (or elsewhere before use) */
    /* Lpit_Gpt_Ip_Init(LPIT_INST_0, &Lpit_Gpt_Ip_Config0); */
    Lpit_Gpt_Ip_Init(LPIT_INST_0, &LPIT_0_InitConfig_PB);
	/* Initial channel 0 */
	Lpit_Gpt_Ip_InitChannel(LPIT_INST_0, LPIT_0_CH_0);
	/* Enable channel interrupt LPIT_0 - CH_0 */
	Lpit_Gpt_Ip_EnableChInterrupt(LPIT_INST_0, CH_0);
    /* Initialize FlexCAN driver */
	// Lpit_Gpt_Ip_StopTimer(LPIT_INST_0, CH_0);
}
void J1939_CAN_Init(void){
    FlexCAN_Ip_Init(INST_FLEXCAN_0, &FlexCAN_State0, &FlexCAN_Config0);

    /* Set Rx filter mask type */
    FlexCAN_Ip_SetRxMaskType(INST_FLEXCAN_0, FLEXCAN_RX_MASK_INDIVIDUAL);

    /* Set Rx individual mask value (29-bit mask for extended identifier, J1939 standard) */
    FlexCAN_Ip_SetRxIndividualMask(INST_FLEXCAN_0, RX_MB_IDX, 0x1FFFFFFF);

    /* Start FlexCAN controller */
    status = FlexCAN_Ip_SetStartMode(INST_FLEXCAN_0);

    /* Configure Rx message buffer */
    Rxstatus = FlexCAN_Ip_ConfigRxMb(INST_FLEXCAN_0, RX_MB_IDX, &RxInfo, 0x0CF10481);
//    if(Rxstatus == E_OK)
//    {
//    	Gpio_Dio_Ip_WritePin(IP_PTD, 0U, 1);
//    	OsIfDelay(100);
//    	Gpio_Dio_Ip_WritePin(IP_PTD, 0U, 0);
//    }
}

void uart0_Init(void)
{
    // Lpuart_Uart_Ip_StatusType lpuart_status;
    Lpuart_Uart_Ip_Init(LPUART_UART_IP_INSTANCE_USING_0, &Lpuart_Uart_Ip_xHwConfigPB_0);
    OsIfDelay(200);
    // lpuart_status = Lpuart_Uart_Ip_AsyncReceive(LPUART_UART_IP_INSTANCE_USING_0, rxResp, 8);
    // return lpuart_status;
}

Lpuart_Uart_Ip_StatusType lidar_SendCommand()
{
    Lpuart_Uart_Ip_SyncSend(LPUART_UART_IP_INSTANCE_USING_0, TF_Distance, 5, 500);
    OsIfDelay(35);
    return lpuartStatus;
}

Lpuart_Uart_Ip_StatusType Read_Distance()
{

    /* Example: if LiDAR responds with 9 bytes, set respLen = 9 */
    // boolean ok = Lpuart_SendCmd_RecvResp(UART_LPUART_INTERNAL_CHANNEL,TF_Distance, sizeof(TF_Distance),rxResp, 8);
    lidar_SendCommand();
    lpuartStatus = Lpuart_Uart_Ip_AsyncReceive(LPUART_UART_IP_INSTANCE_USING_0, rxResp, 8);
    OsIfDelay(100);
    distance = ((uint16_t)rxResp[4] << 8) | (uint16_t)rxResp[5];
    // dist_mm = (rxResp[4]<<8)| rxResp[5];
    // TFLC02_ParseDistance(rxResp,&distance,&st);
    // TFLC02_ParseDistance(rxResp);
    return lpuartStatus;
}

uint8_t Read_ops()
{
    Gpio_Dio_Ip_PinsLevelType status;

    status = Gpio_Dio_Ip_ReadPin(PORTA_BASE, OPS_PIN);
    return status;
}

void CAN_send_distance(void)
{
    uint8_t buffer[8] = {0};

    // sprintf(buffer,"D:%hu",distance);
    //snprintf(buffer, sizeof(buffer), "%u%uD:%hu",2,1,distance);
   // memcpy(LidarHeight, buffer, sizeof(buffer));
    LidarHeight[0] = 1;
    LidarHeight[1] = 1;
    LidarHeight[2] = (uint8_t)distance >255U ? 255 : distance;

    //TxInfo.data_length = alen;
    // aliveData[2] = 1;
    J1939_CAN_Send(0X81U, 0XF107, LidarHeight,sizeof(LidarHeight));
}
void CAN_RX_ArmReceive(void)
{
    //if (bufferIndex < FLEXCAN_NUMBER_OF_MSG)

        FlexCAN_Ip_Receive(INST_FLEXCAN_0,
                           RX_MB_IDX,
                           &aRxDataBuffer[0],
                           FALSE);

}

void CAN_RX_WaitComplete(void)
{
    uint32 u32TimeOut = (uint32)(TIMEOUT_VALUE * 100U);

    while ((bRxFlag == FALSE) && (u32TimeOut > 0U))
    {
        u32TimeOut--;
    }
}

void J1939_CAN_Send(uint8_t source_address, uint32_t pgn, uint8_t *data, uint8_t len)
{
    uint32_t canId;

    if ((data == NULL) || (len > 8U))
    {
        return;
    }

    canId = J1939_BuildId(6U, pgn, source_address);
    if (FlexCAN_Ip_GetTransferStatus(INST_FLEXCAN_0, TX_MB_IDX) != FLEXCAN_STATUS_BUSY)
    {
        /* FIX 5: Sent the actual variable parameter 'data' instead of 'aliveData' */
        status = FlexCAN_Ip_Send(INST_FLEXCAN_0,
                                 TX_MB_IDX,
                                 &TxInfo,
                                 canId,
                                 data);

        if (status == FLEXCAN_STATUS_SUCCESS)
        {
            while (FlexCAN_Ip_GetTransferStatus(INST_FLEXCAN_0, TX_MB_IDX) == FLEXCAN_STATUS_BUSY)
            {
                FlexCAN_Ip_MainFunctionWrite(INST_FLEXCAN_0, TX_MB_IDX);
            }
        }
    }
    OsIfDelay(50);
}
boolean hardware_status()
{
	//uint8_t aliveMsg[8] = {5,1,1,0xff,0xff,0xff,0xff,0xff};

	    uint32_t currentTime = OsIf_GetCounter(OSIF_COUNTER_SYSTEM);
	    uint32_t intervalTicks = OsIf_MicrosToTicks(ALIVE_INTERVAL_TICKS, OSIF_COUNTER_SYSTEM);

	    /* --- 1. HEARTBEAT SECTION --- */
	    if (g_lastAliveTick == 0 || (currentTime - g_lastAliveTick >= intervalTicks))
	    {
	        //(void)snprintf(aliveMsg, sizeof(aliveMsg), "HW%u:1", 2);
	        //J1939_CAN_Send(0X81, 0XF105, aliveMsg,sizeof(aliveMsg) ); //sizeof(aliveMsg)
	        //Gpio_Dio_Ip_WritePin(IP_PTD, 0U, 1);	//blue led
			//OsIfDelay(100);
			//Gpio_Dio_Ip_WritePin(IP_PTD, 0U, 0);
	        g_lastAliveTick = currentTime;
	        return true;
	    }
   return false;
}

static uint32_t g_lastHwStatusTick = 0;

static uint32_t g_hwRefTime = 0;           // Tracks the hardware counter
static uint32_t g_hwAccumulatedTicks = 0;  // Adds up time safely
static boolean  g_hwTimerInit = false;

boolean hardware_status1(void)
{
    // 1. On the very first run, initialize the reference time
    if (g_hwTimerInit == false)
    {
        g_hwRefTime = OsIf_GetCounter(OSIF_COUNTER_SYSTEM);
        g_hwTimerInit = TRUE;
        return TRUE; // Return TRUE here if you want it to send immediately on boot
    }

    // 2. Get the number of ticks required for 10 seconds (10,000,000 microseconds)
    uint32_t intervalTicks = OsIf_MicrosToTicks(1800000U, OSIF_COUNTER_SYSTEM);

    // 3. Safely calculate elapsed time.
    // NOTE: OsIf_GetElapsed() automatically updates g_hwRefTime to the new time!
    g_hwAccumulatedTicks += OsIf_GetElapsed(&g_hwRefTime, OSIF_COUNTER_SYSTEM);

    // 4. Check if 10 seconds have accumulated
    if (g_hwAccumulatedTicks >= intervalTicks)
    {
        g_hwAccumulatedTicks = 0; // Reset the accumulator
        return true;              // Time is up, send CAN message!
    }

    return false; // Still waiting
}


void ProcessRxData2(void)
{


    if (bRxFlag == TRUE)
    {
        bRxFlag = FALSE;
        Gpio_Dio_Ip_WritePin(IP_PTD, 15U, 0);

        /* FIX 6: Valid check to prevent NULL-pointer evaluation of buffers */
        if (aRxDataBuffer[0].data == NULL)
            return;

        uint8_t type = aRxDataBuffer[0].data[0];
        uint8_t id = aRxDataBuffer[0].data[1];
        uint8_t val = aRxDataBuffer[0].data[2];

        if (type == 2 && id == 1)
        {
            if (val == 0 )
            {
                g_targetHeight = 0;
            }
            else if(val == 1)
            {
            	g_targetHeight = 60;
            }
            else if (( val >= 60) && (val <= 185))
            {
                g_targetHeight = val;

            }
        }
        // Command C2:2 (Lumbar Target)
        else if (type == 02 && id == 02)
        {
            currentVal = val;

            if (currentVal != g_prevLumbarVal)
            {
                delta = (int8_t)currentVal - (int8_t)g_prevLumbarVal;
                abs_delta = (delta < 0) ? -delta : delta;
                uint32_t timeoutTicks = (uint32_t)abs_delta * 8000000U;

                Lpit_Gpt_Ip_StopTimer(LPIT_INST_0, CH_0);
               // Lpit_Gpt_Ip_ClearChannelInterruptFlag(LPIT_INST_0, CH_0);
              if (delta > 0)
                {
                    g_TimedPort = PORTB_BASE;
                    g_TimedPin = LUMB_AIR_F;
                    Gpio_Dio_Ip_WritePin(PORTB_BASE, LUMB_AIR_F, 1);
                    Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_LUMB, 0);

                    Lpit_Gpt_Ip_StartTimer(LPIT_INST_0, CH_0, timeoutTicks);
                }
                else //if (delta < 0)
                {
                    g_TimedPort = PORTA_BASE;
                    g_TimedPin = RELEASE_LUMB;
                    Gpio_Dio_Ip_WritePin(PORTB_BASE, LUMB_AIR_F, 0);
                    Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_LUMB, 1);

                    Lpit_Gpt_Ip_StartTimer(LPIT_INST_0, CH_0, timeoutTicks);
                }
               // Lpit_Gpt_Ip_StartTimer(LPIT_INST_0, CH_0, timeoutTicks);
                g_prevLumbarVal = currentVal;
            }
        }
        // Command V:1 Manual Emergency Stop (ASCII 86 = V)
        else if (type == 01 && val == 1)
        {
            Lpit_Gpt_Ip_StopTimer(LPIT_INST_0, CH_0);

            uint8_t len;
            if (id == 1) // V1: Release Suspension
            {
                g_TimedPort = PORTA_BASE;
                g_TimedPin = RELEASE_SUSP;
                Gpio_Dio_Ip_WritePin(PORTB_BASE, SUSP_AIR_F, 0);
                Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_SUSP, 1);
                Lpit_Gpt_Ip_StartTimer(LPIT_INST_0, CH_0, 4U * 8000000U);

                //len =snprintf(TxData, sizeof(TxData), "%u%uV%u:0",2,1, 1);
                TxData[0] = 2;
				TxData[1] = 1;
				TxData[2] = 0;
                J1939_CAN_Send(0X81, 0XF106, TxData, len);
            }
            else if (id == 2) // V2: Release Lumbar
            {
                g_TimedPort = PORTA_BASE;
                g_TimedPin = RELEASE_LUMB;
                Gpio_Dio_Ip_WritePin(PORTB_BASE, LUMB_AIR_F, 0);
                Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_LUMB, 1);
                Lpit_Gpt_Ip_StartTimer(LPIT_INST_0, CH_0, 4U * 8000000U);
                Gpio_Dio_Ip_WritePin(IP_PTD, 0U, 1);
				OsIfDelay(100);
				Gpio_Dio_Ip_WritePin(IP_PTD, 0U, 0);
                //len = snprintf(TxData, sizeof(TxData), "%u%uV%u:0",2,2, 2);
				TxData[0] = 2;
				TxData[1] = 2;
				TxData[2] = 0;
                J1939_CAN_Send(0X81, 0XF106,  TxData, 8);
            }
            else if (id == 3) // V3: Release Lumbar V2
            {
                g_TimedPort = PORTA_BASE;
                g_TimedPin = RELEASE_LUMB_V2;
                Gpio_Dio_Ip_WritePin(PORTB_BASE, LUMB_AIR_F, 0);
                Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_LUMB_V2, 1);
                Lpit_Gpt_Ip_StartTimer(LPIT_INST_0, CH_0, 4U * 8000000U);

               // len = snprintf(TxData, sizeof(TxData), "%u%uV%u:0",2,3, 3);
                TxData[0] = 2;
                TxData[1] = 3;
                TxData[2] = 0;
                J1939_CAN_Send(0X81, 0XF106,  TxData, 8);
            }
        }
    }

    /* --- 3. ACTUATOR SECTION --- */
    if ((g_targetHeight == 0))
    {
        Gpio_Dio_Ip_WritePin(PORTB_BASE, SUSP_AIR_F, 0);
        if (g_TimedPin != RELEASE_SUSP)
        {
            Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_SUSP, 0);
        }
    }
    else
    {
        if (g_targetHeight > (distance + 5))
        {
            Gpio_Dio_Ip_WritePin(PORTB_BASE, SUSP_AIR_F, 1);
            Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_SUSP, 0);
        }
        else if (g_targetHeight < (distance - 5))
        {
            Gpio_Dio_Ip_WritePin(PORTB_BASE, SUSP_AIR_F, 0);
            Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_SUSP, 1);
        }
        else
        {
            if (!(g_TimedPin == RELEASE_SUSP))
            {
                Gpio_Dio_Ip_WritePin(PORTB_BASE, SUSP_AIR_F, 0);
                Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_SUSP, 0);
            }
        }
    }
}

void ProcessRxData3(void)
{
    char aliveMsg[8] = {2,1,1,0xff,0xff,0xff,0xff,0xff};

    uint32_t currentTime = OsIf_GetCounter(OSIF_COUNTER_SYSTEM);
    uint32_t intervalTicks = OsIf_MicrosToTicks(ALIVE_INTERVAL_TICKS, OSIF_COUNTER_SYSTEM);

    /* --- 1. HEARTBEAT SECTION --- */
    if (g_lastAliveTick == 0 || (currentTime - g_lastAliveTick >= intervalTicks))
    {
        //(void)snprintf(aliveMsg, sizeof(aliveMsg), "HW%u:1", 2);
        J1939_CAN_Send(0X81, 0XF105, (uint8_t*)aliveMsg,sizeof(aliveMsg) ); //sizeof(aliveMsg)
        g_lastAliveTick = currentTime;
    }

    if (bRxFlag == TRUE)
    {
        bRxFlag = FALSE;
        Gpio_Dio_Ip_WritePin(IP_PTD, 15U, 0);

        /* FIX 6: Valid check to prevent NULL-pointer evaluation of buffers */
        if (aRxDataBuffer[0].data == NULL)
            return;

        uint8_t type = aRxDataBuffer[0].data[0];
        uint8_t id = aRxDataBuffer[0].data[1];
        uint8_t val = aRxDataBuffer[0].data[2];

        if (type == 2 && id == 1)
        {
            if (val == 0 )
            {
                g_targetHeight = 0;
            }
            else if(val == 1)
            {
            	g_targetHeight = 60;
            }
            else if (( val >= 60) && (val <= 185))
            {
                g_targetHeight = val;

            }
        }
        // Command C2:2 (Lumbar Target)
         if (type == 02 && id == 02)
        {
           uint8_t currentVal = val;

            if (currentVal != g_prevLumbarVal)
            {
              int8_t  delta = (int8_t)currentVal - (int8_t)g_prevLumbarVal;
              uint8_t  abs_delta = (delta < 0) ? -delta : delta;
             //uint32_t timeoutTicks = (uint32_t)abs_delta * 8000000U;

                Lpit_Gpt_Ip_StopTimer(LPIT_INST_0, CH_0);
                //Lpit_Gpt_Ip_ClearChannelInterruptFlag(LPIT_INST_0, CH_0);
//                if (delta > 0) {
//					g_TimedPort = PORTB_BASE; // (IP_PTB)
//					g_TimedPin = LUMB_AIR_F;
//				} else {
//					g_TimedPort = PORTA_BASE; // (IP_PTA)(uint32_t)abs_delta * 8000000U
//					g_TimedPin = RELEASE_LUMB;
//				}
                if (delta > 0)
                {
                    g_TimedPort = PORTB_BASE;
                    g_TimedPin = LUMB_AIR_F;
                    Gpio_Dio_Ip_WritePin(PORTB_BASE, LUMB_AIR_F, 1);
                    Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_LUMB, 0);

                    Lpit_Gpt_Ip_StartTimer(LPIT_INST_0, CH_0, (uint32_t)abs_delta * 8000000U);
                }
                else if (delta < 0)
                {
                    g_TimedPort = PORTA_BASE;
                    g_TimedPin = RELEASE_LUMB;
                    Gpio_Dio_Ip_WritePin(PORTB_BASE, LUMB_AIR_F, 0);
                    Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_LUMB, 1);

                    Lpit_Gpt_Ip_StartTimer(LPIT_INST_0, CH_0, (uint32_t)abs_delta * 8000000U);
                }

                g_prevLumbarVal = currentVal;
            }
        }
        // Command V:1 Manual Emergency Stop (ASCII 86 = V)
        else if (type == 01 && val == 1)
        {
            Lpit_Gpt_Ip_StopTimer(LPIT_INST_0, CH_0);
           // char TxData[10];
            uint8_t len;
            if (id == 1) // V1: Release Suspension
            {
                g_TimedPort = PORTA_BASE;
                g_TimedPin = RELEASE_SUSP;
                Gpio_Dio_Ip_WritePin(PORTB_BASE, SUSP_AIR_F, 0);
                Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_SUSP, 1);
                Lpit_Gpt_Ip_StartTimer(LPIT_INST_0, CH_0, 4U * 8000000U);

                //len =snprintf(TxData, sizeof(TxData), "%u%uV%u:0",2,1, 1);
                TxData[0] = 2;
				TxData[1] = 1;
				TxData[2] = 0;
                J1939_CAN_Send(0X81, 0XF106, TxData, len);
            }
            else if (id == 2) // V2: Release Lumbar
            {
                g_TimedPort = PORTA_BASE;
                g_TimedPin = RELEASE_LUMB;
                Gpio_Dio_Ip_WritePin(PORTB_BASE, LUMB_AIR_F, 0);
                Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_LUMB, 1);
                Lpit_Gpt_Ip_StartTimer(LPIT_INST_0, CH_0, 4U * 8000000U);
                Gpio_Dio_Ip_WritePin(IP_PTD, 0U, 1);
				OsIfDelay(100);
				Gpio_Dio_Ip_WritePin(IP_PTD, 0U, 0);
                //len = snprintf(TxData, sizeof(TxData), "%u%uV%u:0",2,2, 2);
				TxData[0] = 2;
				TxData[1] = 2;
				TxData[2] = 0;
                J1939_CAN_Send(0X81, 0XF106,  TxData, 8);
            }
            else if (id == 3) // V3: Release Lumbar V2
            {
                g_TimedPort = PORTA_BASE;
                g_TimedPin = RELEASE_LUMB_V2;
                Gpio_Dio_Ip_WritePin(PORTB_BASE, LUMB_AIR_F, 0);
                Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_LUMB_V2, 1);
                Lpit_Gpt_Ip_StartTimer(LPIT_INST_0, CH_0, 4U * 8000000U);

               // len = snprintf(TxData, sizeof(TxData), "%u%uV%u:0",2,3, 3);
                TxData[0] = 2;
                TxData[1] = 3;
                TxData[2] = 0;
                J1939_CAN_Send(0X81, 0XF106,  TxData, 8);
            }
        }
    }

    /* --- 3. ACTUATOR SECTION --- */
    if ((g_targetHeight == 0))
    {
        Gpio_Dio_Ip_WritePin(PORTB_BASE, SUSP_AIR_F, 0);
        if (g_TimedPin != RELEASE_SUSP)
        {
            Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_SUSP, 0);
        }
    }
    else
    {
        if (g_targetHeight > (distance + 5))
        {
            Gpio_Dio_Ip_WritePin(PORTB_BASE, SUSP_AIR_F, 1);
            Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_SUSP, 0);
        }
        else if (g_targetHeight < (distance - 5))
        {
            Gpio_Dio_Ip_WritePin(PORTB_BASE, SUSP_AIR_F, 0);
            Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_SUSP, 1);
        }
        else
        {
            if (!(g_TimedPin == RELEASE_SUSP))
            {
                Gpio_Dio_Ip_WritePin(PORTB_BASE, SUSP_AIR_F, 0);
                Gpio_Dio_Ip_WritePin(PORTA_BASE, RELEASE_SUSP, 0);
            }
        }
    }
}

