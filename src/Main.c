#include "CH59x_common.h"
#include "HAL.h"

#include "link_ble.h"
#include "link_board.h"
#include "link_usb.h"
#include "target_arm_swd.h"

__attribute__((aligned(4))) uint32_t MEM_BUF[BLE_MEMHEAP_SIZE / 4];

static void link_main_loop(void)
{
    while (1) {
        TMOS_SystemProcess();
        link_ble_poll();
        link_usb_poll();
    }
}

int main(void)
{
#if (defined(DCDC_ENABLE)) && (DCDC_ENABLE == TRUE)
    PWR_DCDCCfg(ENABLE);
#endif

    SetSysClock(CLK_SOURCE_PLL_60MHz);

#ifdef DEBUG
    GPIOA_SetBits(bTXD1);
    GPIOA_ModeCfg(bTXD1, GPIO_ModeOut_PP_5mA);
    UART1_DefInit();
    PRINT("CH592 LINK V1 boot\r\n");
#endif

    link_board_init();
    target_arm_swd_init();

    CH59x_BLEInit();
    HAL_Init();
    GAPRole_PeripheralInit();
    link_ble_init();

    link_usb_init();

    link_main_loop();
}
