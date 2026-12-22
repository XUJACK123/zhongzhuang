#include "fdcan.h"
#include "chassis.h"
#include "can_tx_age.h"
#include "robot_config.h"
#include "can_command_allowed.h"
FDCAN_HandleTypeDef hfdcan2;
volatile uint32_t g_can_tx_fail, g_can_rx_overflow;
static CanTxAge tx_age;
volatile CanMonitor g_can_monitor={.node={{.id=0x304},{.id=0x303},{.id=0x203},
                                        {.id=0x301},{.id=0x302},{.id=0x202}}};
bool can2_init(void) {
    hfdcan2.Instance=FDCAN2;
    hfdcan2.Init.FrameFormat=FDCAN_FRAME_CLASSIC;
    hfdcan2.Init.Mode=FDCAN_MODE_NORMAL;
    /* Arbitration loss is not an error: retain the request, while expiring
     * pending nonzero torques explicitly in can2_healthy(). */
    hfdcan2.Init.AutoRetransmission=ENABLE;
    hfdcan2.Init.TransmitPause=DISABLE;
    hfdcan2.Init.ProtocolException=DISABLE;
    hfdcan2.Init.NominalPrescaler=3; /* 96MHz / 3 / (1+23+8) = 1Mbps */
    hfdcan2.Init.NominalSyncJumpWidth=1;
    hfdcan2.Init.NominalTimeSeg1=23; hfdcan2.Init.NominalTimeSeg2=8;
    hfdcan2.Init.DataPrescaler=3; hfdcan2.Init.DataSyncJumpWidth=1;
    hfdcan2.Init.DataTimeSeg1=23; hfdcan2.Init.DataTimeSeg2=8;
    hfdcan2.Init.MessageRAMOffset=0; /* only CAN2 is initialized */
    hfdcan2.Init.StdFiltersNbr=1; hfdcan2.Init.ExtFiltersNbr=0;
    hfdcan2.Init.RxFifo0ElmtsNbr=24; hfdcan2.Init.RxFifo0ElmtSize=FDCAN_DATA_BYTES_8;
    hfdcan2.Init.RxFifo1ElmtsNbr=0; hfdcan2.Init.RxFifo1ElmtSize=FDCAN_DATA_BYTES_8;
    hfdcan2.Init.RxBuffersNbr=0; hfdcan2.Init.RxBufferSize=FDCAN_DATA_BYTES_8;
    hfdcan2.Init.TxEventsNbr=0; hfdcan2.Init.TxBuffersNbr=0;
    hfdcan2.Init.TxFifoQueueElmtsNbr=8; hfdcan2.Init.TxFifoQueueMode=FDCAN_TX_FIFO_OPERATION;
    hfdcan2.Init.TxElmtSize=FDCAN_DATA_BYTES_8;
    if (HAL_FDCAN_Init(&hfdcan2)!=HAL_OK) return false;
    FDCAN_FilterTypeDef f={0};
    f.IdType=FDCAN_STANDARD_ID; f.FilterType=FDCAN_FILTER_RANGE;
    f.FilterConfig=FDCAN_FILTER_TO_RXFIFO0; f.FilterID1=0x201; f.FilterID2=0x304;
    return HAL_FDCAN_ConfigFilter(&hfdcan2,&f)==HAL_OK &&
        HAL_FDCAN_ConfigGlobalFilter(&hfdcan2,FDCAN_REJECT,FDCAN_REJECT,FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE)==HAL_OK &&
        HAL_FDCAN_ActivateNotification(&hfdcan2,FDCAN_IT_RX_FIFO0_NEW_MESSAGE|FDCAN_IT_RX_FIFO0_MESSAGE_LOST,0)==HAL_OK &&
        HAL_FDCAN_Start(&hfdcan2)==HAL_OK;
}
bool can2_send(uint16_t id, const uint8_t d[8]) {
    if (!can_command_allowed(id,d)) return false;
    FDCAN_TxHeaderTypeDef h={0};
    h.Identifier=id; h.IdType=FDCAN_STANDARD_ID; h.TxFrameType=FDCAN_DATA_FRAME;
    h.DataLength=FDCAN_DLC_BYTES_8; h.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
    h.BitRateSwitch=FDCAN_BRS_OFF; h.FDFormat=FDCAN_CLASSIC_CAN;
    h.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2,&h,d)!=HAL_OK) { ++g_can_tx_fail; return false; }
    bool nonzero=false;
    if(id==0x3fe || id==0x200)for(unsigned i=0;i<8;++i)nonzero=nonzero || d[i]!=0;
    can_tx_age_record(&tx_age,HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan2),HAL_GetTick(),nonzero);
    ++g_can_monitor.tx_queued;
    if (id==0x3fe || id==0x200) {
        for (unsigned i=0;i<8;++i) if (d[i]) { ++g_can_monitor.nonzero_torque_frames; break; }
    } else if (id>=1 && id<=4 && d[0]==0xff && d[7]==0xfc) ++g_can_monitor.enable_commands;
    return true;
}
static bool abort_slots(uint32_t mask) {
    return HAL_FDCAN_AbortTxRequest(&hfdcan2,mask)==HAL_OK;
}
static void request_cancel(uint32_t mask) {
    bool submitted=can_tx_cancel(&tx_age,mask,abort_slots);
    g_can_monitor.cancel_pending = tx_age.cancel_mask;
    if (!submitted) {
        ++g_can_monitor.cancel_errors;
        ++g_can_tx_fail;
    }
}
void can2_cancel_pending(void) {
    uint32_t pending=hfdcan2.Instance->TXBRP;
    can_tx_reconcile(&tx_age,pending);
    request_cancel(pending);
}
bool can2_healthy(void) {
    uint32_t pending=hfdcan2.Instance->TXBRP;
    uint32_t cancel=can_tx_reconcile(&tx_age,pending);
    cancel |= can_tx_age_expired(&tx_age,pending,HAL_GetTick());
    g_can_monitor.cancel_pending=cancel;
    if (cancel) {
        request_cancel(cancel);
        return false;
    }
    FDCAN_ProtocolStatusTypeDef s={0}; FDCAN_ErrorCountersTypeDef c={0};
    if (HAL_FDCAN_GetProtocolStatus(&hfdcan2,&s)!=HAL_OK ||
        HAL_FDCAN_GetErrorCounters(&hfdcan2,&c)!=HAL_OK) return false;
    g_can_monitor.tx_error=c.TxErrorCnt; g_can_monitor.rx_error=c.RxErrorCnt;
    g_can_monitor.bus_off=s.BusOff; g_can_monitor.last_error=s.LastErrorCode;
    ++g_can_monitor.status_samples;
    return !s.BusOff && !s.ErrorPassive && c.TxErrorCnt<32 && c.RxErrorCnt<32;
}
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *h, uint32_t flags) {
    if (flags&FDCAN_IT_RX_FIFO0_MESSAGE_LOST) ++g_can_rx_overflow;
    if (h->Instance!=FDCAN2) return;
    while (HAL_FDCAN_GetRxFifoFillLevel(h,FDCAN_RX_FIFO0)>0) {
        FDCAN_RxHeaderTypeDef rx; uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(h,FDCAN_RX_FIFO0,&rx,data)!=HAL_OK) break;
        if (rx.IdType==FDCAN_STANDARD_ID && rx.RxFrameType==FDCAN_DATA_FRAME &&
            rx.FDFormat==FDCAN_CLASSIC_CAN && rx.DataLength==FDCAN_DLC_BYTES_8) {
            ++g_can_monitor.received;
            bool found=false;
            for (unsigned i=0;i<6;++i) if (rx.Identifier==g_can_monitor.node[i].id) {
                ++g_can_monitor.node[i].received; g_can_monitor.node[i].last_ms=HAL_GetTick();
                for (unsigned j=0;j<8;++j) g_can_monitor.node[i].data[j]=data[j];
                found=true; break;
            }
            if (!found) ++g_can_monitor.other;
            chassis_receive((uint16_t)rx.Identifier,data,HAL_GetTick());
        }
    }
}
void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef *h) {
    if (h->Instance!=FDCAN2) return;
    __HAL_RCC_FDCAN_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef g={0}; g.Pin=GPIO_PIN_5|GPIO_PIN_6; g.Mode=GPIO_MODE_AF_PP;
    g.Pull=GPIO_NOPULL; g.Speed=GPIO_SPEED_FREQ_VERY_HIGH; g.Alternate=GPIO_AF9_FDCAN2;
    HAL_GPIO_Init(GPIOB,&g);
    HAL_NVIC_SetPriority(FDCAN2_IT0_IRQn,3,0); HAL_NVIC_EnableIRQ(FDCAN2_IT0_IRQn);
}
