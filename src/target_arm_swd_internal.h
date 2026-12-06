#ifndef CH592_LINK_TARGET_ARM_SWD_INTERNAL_H
#define CH592_LINK_TARGET_ARM_SWD_INTERNAL_H

#include <stdint.h>

#include "target_arm_swd.h"

/* ARM ADIv5 DP/AP register addresses and bit masks shared between
 * target_arm_swd.c (wire + CMSIS-DAP) and target_arm_swd_ble.c (cooperative BLE). */
#define ARM_SWD_ACK_OK                    0x01u
#define ARM_SWD_ACK_WAIT                  0x02u
#define ARM_SWD_ACK_FAULT                 0x04u

#define ARM_SWD_DP_ABORT_CLR_STKCMP       0x00000002u
#define ARM_SWD_DP_ABORT_CLR_STKERR       0x00000004u
#define ARM_SWD_DP_ABORT_CLR_WDATAERR     0x00000008u
#define ARM_SWD_DP_ABORT_CLR_ORUNERR      0x00000010u
#define ARM_SWD_DP_ABORT_CLR_ALL \
    (ARM_SWD_DP_ABORT_CLR_STKCMP | ARM_SWD_DP_ABORT_CLR_STKERR | \
     ARM_SWD_DP_ABORT_CLR_WDATAERR | ARM_SWD_DP_ABORT_CLR_ORUNERR)
#define ARM_SWD_DP_ABORT_DAP_AND_CLR_ALL  0x0000001Fu

#define ARM_SWD_DP_CTRL_STAT              0x04u
#define ARM_SWD_DP_SELECT                 0x08u
#define ARM_SWD_DP_RDBUFF                 0x0Cu
#define ARM_SWD_DP_SELECT_APBANKSEL_MASK  0x000000F0u
#define ARM_SWD_DP_POWER_REQ              0x50000000u
#define ARM_SWD_DP_POWER_ACK              0xA0000000u
#define ARM_SWD_DP_CTRL_STICKYORUN        0x00000002u
#define ARM_SWD_DP_CTRL_STICKYCMP         0x00000010u
#define ARM_SWD_DP_CTRL_STICKYERR         0x00000020u
#define ARM_SWD_DP_CTRL_WDATAERR          0x00000080u
#define ARM_SWD_DP_CTRL_STICKY_MASK \
    (ARM_SWD_DP_CTRL_STICKYORUN | ARM_SWD_DP_CTRL_STICKYCMP | \
     ARM_SWD_DP_CTRL_STICKYERR | ARM_SWD_DP_CTRL_WDATAERR)

#define ARM_SWD_AP_CSW                    0x00u
#define ARM_SWD_AP_TAR                    0x04u
#define ARM_SWD_AP_DRW                    0x0Cu
#define ARM_SWD_AP_CSW_SIZE_MASK          0x00000007u
#define ARM_SWD_AP_CSW_SIZE_16            0x00000001u
#define ARM_SWD_AP_CSW_SIZE_32            0x00000002u
#define ARM_SWD_AP_CSW_ADDRINC_MASK       0x00000030u
#define ARM_SWD_AP_CSW_ADDRINC_SINGLE     0x00000010u
#define ARM_SWD_AP_CSW_ADDRINC_PACKED     0x00000020u
#define ARM_SWD_AP_CSW_VERIFY_MASK        0x00000077u
#define ARM_SWD_MEM_AP_CSW_32             0x23000052u
#define ARM_SWD_MEM_AP_CSW_16             0x23000051u
#define ARM_SWD_MEM_AP_BANK0              0x00000000u
#define ARM_SWD_MEM_AP_BANK1              0x00000010u

#define ARM_SWD_POST_ABORT_IDLE_CYCLES    32u
#define ARM_SWD_POST_CONNECT_DELAY_MS     5u

typedef enum {
    ARM_SWD_MEM_STAGE_NONE = 0,
    ARM_SWD_MEM_STAGE_READ_ID = 1,
    ARM_SWD_MEM_STAGE_ABORT = 2,
    ARM_SWD_MEM_STAGE_POWER_REQ = 3,
    ARM_SWD_MEM_STAGE_POWER_ACK = 4,
    ARM_SWD_MEM_STAGE_SELECT = 5,
    ARM_SWD_MEM_STAGE_CSW = 6,
    ARM_SWD_MEM_STAGE_TAR = 7,
    ARM_SWD_MEM_STAGE_DRW = 8,
    ARM_SWD_MEM_STAGE_RDBUFF = 9
} arm_swd_mem_stage_t;

/* Shared DAP/SWD wire context owned by target_arm_swd.c */
typedef struct {
    uint8_t turnaround_cycles;
    uint8_t write_data_turnaround_cycles;
    uint8_t dap_calibration_enabled;
    uint8_t dap_write_phase_valid;
    uint8_t dap_write_phase;
    uint8_t dap_power_ready;
    uint8_t dap_select_valid;
    uint8_t dap_csw_valid;
    uint8_t dap_tar_valid;
    uint8_t dp_ready;
    uint32_t dp_select;
    uint32_t mem_ap_tar;
    uint32_t mem_ap_csw;
} arm_swd_ctx_t;

extern arm_swd_ctx_t arm_swd_ctx;

void arm_swd_dap_invalidate_context(void);
void arm_swd_set_mem_diag(uint8_t stage, uint32_t detail);
void arm_swd_sync_sequence(void);
void arm_swd_idle_low_cycles(uint8_t cycle_count);
link_target_status_t arm_swd_read_dp_once(uint8_t addr, uint32_t *value, uint8_t *raw_ack);
link_target_status_t arm_swd_write_dp_once(uint8_t addr, uint32_t value, uint8_t *raw_ack);
link_target_status_t arm_swd_read_ap_once(uint8_t addr, uint32_t *value, uint8_t *raw_ack);
link_target_status_t arm_swd_write_ap_once(uint8_t addr, uint32_t value, uint8_t *raw_ack);

#endif
