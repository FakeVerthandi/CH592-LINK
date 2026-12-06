/* Cooperative non-blocking SWD attach and memory state machines.
 * Each poll executes at most one raw SWD transaction so TMOS never starves.
 * ACK WAIT retries only the unaccepted transaction, never an accepted DRW write. */
#include "link_ble.h"
#include "link_target_loader_layout.h"
#include "target_arm_swd.h"
#include "target_arm_swd_internal.h"

/* =========================================================================
 * 1. Cooperative SWD attach state machine
 * ========================================================================= */

static uint8_t ble_attach_step;
static uint32_t ble_attach_due;
static target_arm_swd_ble_attach_diag_t ble_attach_diag;

void target_arm_swd_ble_attach_cancel(void)
{
    ble_attach_step = 0;
}

void target_arm_swd_ble_get_attach_diag(target_arm_swd_ble_attach_diag_t *diag)
{
    if (diag) {
        *diag = ble_attach_diag;
    }
}

link_target_status_t target_arm_swd_ble_attach(uint32_t *idcode)
{
    uint32_t value = 0;
    link_target_status_t status;

    if (!idcode) {
        return LINK_TARGET_BAD_PARAM;
    }
    if (ble_attach_step == 0) {
        target_arm_swd_init();
        target_arm_swd_set_clock(250000u);
        arm_swd_ctx.turnaround_cycles = 0;
        arm_swd_ctx.write_data_turnaround_cycles = 2;
        arm_swd_ctx.dap_write_phase = 2;
        arm_swd_ctx.dap_write_phase_valid = 1;
        arm_swd_ctx.dap_calibration_enabled = 1;

        ble_attach_diag.idcode = 0;
        ble_attach_diag.ctrl_stat = 0;
        ble_attach_diag.csw = 0;
        ble_attach_diag.step = 1;
        ble_attach_diag.status = LINK_TARGET_WAIT;

        arm_swd_sync_sequence();
        ble_attach_due = link_ble_now_ms() + ARM_SWD_POST_CONNECT_DELAY_MS;
        ble_attach_step = 1;
        return LINK_TARGET_WAIT;
    }
    if (ble_attach_step == 1) {
        if ((int32_t)(link_ble_now_ms() - ble_attach_due) < 0) {
            return LINK_TARGET_WAIT;
        }
        ble_attach_step = 2;
    }

    ble_attach_diag.step = ble_attach_step;
    switch (ble_attach_step) {
    case 2:
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_READ_ID, 0);
        status = arm_swd_read_dp_once(0, &ble_attach_diag.idcode, 0);
        if (status == LINK_TARGET_OK) {
            arm_swd_ctx.dp_ready = 1;
        }
        break;
    case 3:
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_ABORT, 0);
        status = arm_swd_write_dp_once(0, ARM_SWD_DP_ABORT_CLR_ALL, 0);
        if (status == LINK_TARGET_OK || status == LINK_TARGET_FAULT) {
            /* ABORT data phase already completed even on FAULT; verify CTRL/STAT next. */
            arm_swd_idle_low_cycles(ARM_SWD_POST_ABORT_IDLE_CYCLES);
            status = LINK_TARGET_OK;
        }
        break;
    case 4:
        status = arm_swd_read_dp_once(ARM_SWD_DP_CTRL_STAT, &value, 0);
        if (status == LINK_TARGET_OK) {
            ble_attach_diag.ctrl_stat = value;
            if (value & ARM_SWD_DP_CTRL_STICKY_MASK) {
                status = LINK_TARGET_FAULT;
            }
        }
        break;
    case 5:
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_SELECT, 0);
        status = arm_swd_write_dp_once(ARM_SWD_DP_SELECT, 0, 0);
        break;
    case 6:
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_POWER_REQ, 0);
        status = arm_swd_write_dp_once(ARM_SWD_DP_CTRL_STAT, ARM_SWD_DP_POWER_REQ, 0);
        break;
    case 7:
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_POWER_ACK, 0);
        status = arm_swd_read_dp_once(ARM_SWD_DP_CTRL_STAT, &value, 0);
        if (status == LINK_TARGET_OK) {
            ble_attach_diag.ctrl_stat = value;
            if (value & ARM_SWD_DP_CTRL_STICKY_MASK) {
                status = LINK_TARGET_FAULT;
            } else if ((value & ARM_SWD_DP_POWER_ACK) != ARM_SWD_DP_POWER_ACK) {
                status = LINK_TARGET_WAIT;
            }
        }
        break;
    case 8:
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_CSW, ARM_SWD_MEM_AP_CSW_32);
        status = arm_swd_write_ap_once(ARM_SWD_AP_CSW, ARM_SWD_MEM_AP_CSW_32, 0);
        break;
    case 9:
        status = arm_swd_read_ap_once(ARM_SWD_AP_CSW, &value, 0);
        break;
    case 10:
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_RDBUFF, ARM_SWD_AP_CSW);
        status = arm_swd_read_dp_once(ARM_SWD_DP_RDBUFF, &value, 0);
        if (status == LINK_TARGET_OK) {
            ble_attach_diag.csw = value;
            if ((value & ARM_SWD_AP_CSW_VERIFY_MASK) !=
                (ARM_SWD_MEM_AP_CSW_32 & ARM_SWD_AP_CSW_VERIFY_MASK)) {
                status = LINK_TARGET_FAULT;
            } else {
                arm_swd_ctx.mem_ap_csw = value;
            }
        }
        break;
    default:
        status = arm_swd_read_dp_once(ARM_SWD_DP_CTRL_STAT, &value, 0);
        if (status == LINK_TARGET_OK) {
            ble_attach_diag.ctrl_stat = value;
            if (value & ARM_SWD_DP_CTRL_STICKY_MASK) {
                status = LINK_TARGET_FAULT;
            }
        }
        if (status == LINK_TARGET_OK) {
            arm_swd_ctx.dap_power_ready = 1;
            arm_swd_ctx.dap_select_valid = 1;
            arm_swd_ctx.dap_csw_valid = 1;
            arm_swd_ctx.dp_select = 0;
            *idcode = ble_attach_diag.idcode;
            arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_NONE, 0);
        }
        ble_attach_diag.status = status;
        if (status != LINK_TARGET_WAIT) {
            ble_attach_step = 0;
        }
        return status;
    }

    ble_attach_diag.status = status;
    if (status == LINK_TARGET_WAIT) {
        return status;
    }
    if (status != LINK_TARGET_OK) {
        ble_attach_step = 0;
        return status;
    }
    ble_attach_step++;
    return LINK_TARGET_WAIT;
}

/* =========================================================================
 * 2. Cooperative SWD memory transaction engine
 * ========================================================================= */

enum {
    BLE_MEM_NONE = 0,
    BLE_MEM_READ32 = 1,
    BLE_MEM_WRITE32 = 2,
    BLE_MEM_READ_FLASH = 3,
    BLE_MEM_WRITE_SRAM = 4
};

enum {
    BLE_MEM_SELECT = 0,
    BLE_MEM_CSW,
    BLE_MEM_TAR,
    BLE_MEM_DRW,
    BLE_MEM_RDBUFF,
    BLE_MEM_STATUS
};

#define BLE_MEM_FLASH_BASE_DEFAULT 0x08000000u
#define BLE_MEM_FLASH_SIZE_DEFAULT 0x00010000u
#define BLE_MEM_FLASH_SIZE_MAX     0x00200000u
#define BLE_MEM_TAR_MASK           0x3ffu

static uint32_t ble_mem_flash_base = BLE_MEM_FLASH_BASE_DEFAULT;
static uint32_t ble_mem_flash_end = BLE_MEM_FLASH_BASE_DEFAULT + BLE_MEM_FLASH_SIZE_DEFAULT;

static struct {
    uint8_t op;
    uint8_t step;
    uint8_t posted;
    uint32_t addr;
    uint32_t value;
    uint32_t csw;
    uint32_t result;
    uint32_t deadline;
    uint8_t *block_data;
    const uint8_t *write_data;
    uint32_t next_word;
    uint16_t count;
    uint16_t offset;
} ble_mem;

void target_arm_swd_ble_set_flash_bounds(uint32_t base, uint32_t size)
{
    if (!size || size > BLE_MEM_FLASH_SIZE_MAX) {
        ble_mem_flash_base = BLE_MEM_FLASH_BASE_DEFAULT;
        ble_mem_flash_end = BLE_MEM_FLASH_BASE_DEFAULT + BLE_MEM_FLASH_SIZE_DEFAULT;
        return;
    }
    ble_mem_flash_base = base;
    ble_mem_flash_end = base + size;
}

void target_arm_swd_ble_mem_reset(void)
{
    ble_mem.op = BLE_MEM_NONE;
}

void target_arm_swd_ble_mem_cancel(void)
{
    if (ble_mem.op == BLE_MEM_READ_FLASH || ble_mem.op == BLE_MEM_WRITE_SRAM) {
        ble_mem.block_data = 0;
        ble_mem.write_data = 0;
        if (ble_mem.posted) {
            ble_mem.step = BLE_MEM_RDBUFF;
            return;
        }
    }
    /* A pending read or write already accepted by DRW drains via RDBUFF/STATUS. */
    if (ble_mem.step <= BLE_MEM_DRW) {
        ble_mem.op = BLE_MEM_NONE;
    }
}

static void arm_swd_ble_store_flash_word(uint32_t word)
{
    uint8_t lane = (uint8_t)((ble_mem.addr + ble_mem.offset) & 3u);

    if (!ble_mem.block_data) {
        return;
    }
    for (; lane < 4u && ble_mem.offset < ble_mem.count; ++lane) {
        ble_mem.block_data[ble_mem.offset++] = (uint8_t)(word >> (8u * lane));
    }
}

static link_target_status_t arm_swd_ble_mem_advance(uint32_t *read_data)
{
    uint32_t value = 0;
    link_target_status_t status;
    const uint8_t block = (ble_mem.op == BLE_MEM_READ_FLASH) || (ble_mem.op == BLE_MEM_WRITE_SRAM);

    if ((int32_t)(link_ble_now_ms() - ble_mem.deadline) >= 0) {
        if (block) {
            arm_swd_dap_invalidate_context();
        }
        ble_mem.op = BLE_MEM_NONE;
        return LINK_SWD_TIMEOUT;
    }

    switch (ble_mem.step) {
    case BLE_MEM_SELECT:
        if (arm_swd_ctx.dap_select_valid && arm_swd_ctx.dp_select == 0) {
            ble_mem.step++;
            return LINK_SWD_PENDING;
        }
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_SELECT, 0);
        status = arm_swd_write_dp_once(ARM_SWD_DP_SELECT, 0, 0);
        if (status == LINK_TARGET_OK) {
            arm_swd_ctx.dp_select = 0;
            arm_swd_ctx.dap_select_valid = 1;
            arm_swd_ctx.dap_csw_valid = 0;
        }
        break;
    case BLE_MEM_CSW:
        if (arm_swd_ctx.dap_csw_valid && arm_swd_ctx.mem_ap_csw == ble_mem.csw) {
            ble_mem.step++;
            return LINK_SWD_PENDING;
        }
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_CSW, ble_mem.csw);
        status = arm_swd_write_ap_once(ARM_SWD_AP_CSW, ble_mem.csw, 0);
        if (status == LINK_TARGET_OK) {
            arm_swd_ctx.mem_ap_csw = ble_mem.csw;
            arm_swd_ctx.dap_csw_valid = 1;
        }
        break;
    case BLE_MEM_TAR: {
        uint32_t addr = block ? ble_mem.next_word : ble_mem.addr;
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_TAR, addr);
        status = arm_swd_write_ap_once(ARM_SWD_AP_TAR, addr, 0);
        if (status == LINK_TARGET_OK) {
            arm_swd_ctx.mem_ap_tar = addr;
        }
        break;
    }
    case BLE_MEM_DRW:
        if (ble_mem.op == BLE_MEM_WRITE_SRAM) {
            unsigned off = ble_mem.next_word - ble_mem.addr;
            unsigned lane;
            value = 0xffffffffu;
            for (lane = 0; lane < 4u && off + lane < ble_mem.count; ++lane) {
                unsigned shift = 8u * lane;
                value = (value & ~(0xffu << shift)) |
                        ((uint32_t)ble_mem.write_data[off + lane] << shift);
            }
            arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_DRW, ble_mem.next_word);
            status = arm_swd_write_ap_once(ARM_SWD_AP_DRW, value, 0);
            if (status != LINK_TARGET_OK) {
                break;
            }
            /* Advance only when accepted; RDBUFF drains before CTRL/STAT. */
            ble_mem.posted = 1;
            ble_mem.next_word += 4u;
            if ((ble_mem.next_word & BLE_MEM_TAR_MASK) == 0u ||
                ble_mem.next_word >= ble_mem.addr + ble_mem.count) {
                ble_mem.step = BLE_MEM_RDBUFF;
            }
            return LINK_SWD_PENDING;
        }
        if (ble_mem.op == BLE_MEM_READ_FLASH) {
            arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_DRW, ble_mem.next_word);
            status = arm_swd_read_ap_once(ARM_SWD_AP_DRW, &value, 0);
            if (status != LINK_TARGET_OK) {
                break;
            }
            if (ble_mem.posted) {
                arm_swd_ble_store_flash_word(value);
            }
            ble_mem.posted = 1;
            ble_mem.next_word += 4u;
            if ((ble_mem.next_word & BLE_MEM_TAR_MASK) == 0u ||
                ble_mem.next_word >= ble_mem.addr + ble_mem.count) {
                ble_mem.step = BLE_MEM_RDBUFF;
            }
            return LINK_SWD_PENDING;
        }
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_DRW, ble_mem.addr);
        if (ble_mem.op == BLE_MEM_READ32) {
            status = arm_swd_read_ap_once(ARM_SWD_AP_DRW, &value, 0);
        } else {
            status = arm_swd_write_ap_once(ARM_SWD_AP_DRW, ble_mem.value, 0);
        }
        break;
    case BLE_MEM_RDBUFF:
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_RDBUFF,
                             block ? ble_mem.next_word - 4u : ble_mem.addr);
        status = arm_swd_read_dp_once(ARM_SWD_DP_RDBUFF, &value, 0);
        if (status == LINK_TARGET_OK) {
            if (block) {
                if (ble_mem.op == BLE_MEM_READ_FLASH) {
                    arm_swd_ble_store_flash_word(value);
                }
                ble_mem.posted = 0;
            } else {
                ble_mem.result = value;
            }
        }
        break;
    default:
        status = arm_swd_read_dp_once(ARM_SWD_DP_CTRL_STAT, &value, 0);
        if (status == LINK_TARGET_OK && (value & ARM_SWD_DP_CTRL_STICKY_MASK)) {
            arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_DRW, value);
            status = LINK_TARGET_FAULT;
        }
        if (status == LINK_TARGET_OK) {
            if ((ble_mem.op == BLE_MEM_READ_FLASH &&
                 ble_mem.block_data && ble_mem.offset < ble_mem.count) ||
                (ble_mem.op == BLE_MEM_WRITE_SRAM &&
                 ble_mem.write_data && ble_mem.next_word < ble_mem.addr + ble_mem.count)) {
                /* TAR carry across a 1KiB boundary is implementation defined. */
                ble_mem.step = BLE_MEM_TAR;
                return LINK_SWD_PENDING;
            }
            if (read_data) {
                *read_data = ble_mem.result;
            }
            arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_NONE, ble_mem.addr);
            ble_mem.op = BLE_MEM_NONE;
            return LINK_TARGET_OK;
        }
        break;
    }

    if (status == LINK_TARGET_WAIT) {
        return LINK_SWD_PENDING;
    }
    if (status != LINK_TARGET_OK) {
        ble_mem.op = BLE_MEM_NONE;
        arm_swd_dap_invalidate_context();
        return status;
    }
    ble_mem.step++;
    return LINK_SWD_PENDING;
}

link_target_status_t target_arm_swd_ble_mem_cancel_poll(void)
{
    if (!ble_mem.op) {
        return LINK_TARGET_OK;
    }
    return arm_swd_ble_mem_advance(0);
}

static void arm_swd_ble_mem_start(uint8_t op, uint32_t addr, uint32_t value)
{
    ble_mem.op = op;
    ble_mem.addr = addr;
    ble_mem.value = value;
    ble_mem.csw = ARM_SWD_MEM_AP_CSW_32;
    ble_mem.result = 0;
    ble_mem.step = BLE_MEM_SELECT;
    ble_mem.deadline = link_ble_now_ms() + 500u;
}

static uint8_t arm_swd_ble_mem_ready(void)
{
    return arm_swd_ctx.dp_ready && arm_swd_ctx.dap_power_ready && arm_swd_ctx.dap_write_phase_valid;
}

static link_target_status_t arm_swd_ble_mem_start_step(uint8_t op, uint32_t addr,
                                                       uint32_t value, uint32_t *result)
{
    if ((op == BLE_MEM_READ32 && !result) || (addr & 3u)) {
        return LINK_TARGET_BAD_PARAM;
    }
    if (!ble_mem.op) {
        if (!arm_swd_ble_mem_ready()) {
            return LINK_TARGET_NOT_CONNECTED;
        }
        arm_swd_ble_mem_start(op, addr, value);
    } else if (ble_mem.op != op || ble_mem.addr != addr || ble_mem.value != value) {
        return LINK_TARGET_BAD_PARAM;
    }
    return arm_swd_ble_mem_advance(result);
}

link_target_status_t target_arm_swd_ble_read_flash(uint32_t addr, uint8_t *data, uint16_t count)
{
    if (!data || !count || count > 256u ||
        addr < ble_mem_flash_base || addr >= ble_mem_flash_end ||
        count > ble_mem_flash_end - addr) {
        return LINK_TARGET_BAD_PARAM;
    }

    if (!ble_mem.op) {
        if (!arm_swd_ble_mem_ready()) {
            return LINK_TARGET_NOT_CONNECTED;
        }
        arm_swd_ble_mem_start(BLE_MEM_READ_FLASH, addr, 0);
        ble_mem.block_data = data;
        ble_mem.next_word = addr & ~3u;
        ble_mem.count = count;
        ble_mem.offset = 0;
        ble_mem.posted = 0;
    } else if (ble_mem.op != BLE_MEM_READ_FLASH || ble_mem.addr != addr ||
               ble_mem.block_data != data || ble_mem.count != count) {
        return LINK_TARGET_BAD_PARAM;
    }
    return arm_swd_ble_mem_advance(0);
}

link_target_status_t target_arm_swd_ble_write_sram(uint32_t addr, const uint8_t *data, uint16_t count)
{
    const uint8_t in_code = (addr >= TARGET_LOADER_BASE &&
                             addr < TARGET_LOADER_BASE + TARGET_LOADER_CODE_MAX &&
                             count <= (TARGET_LOADER_BASE + TARGET_LOADER_CODE_MAX) - addr);
    const uint8_t in_data = (addr >= TARGET_LOADER_DATA &&
                             addr < TARGET_LOADER_DATA_END &&
                             count <= TARGET_LOADER_DATA_END - addr);

    if (!data || !count || (addr & 3u) || (!in_code && !in_data)) {
        return LINK_TARGET_BAD_PARAM;
    }

    if (!ble_mem.op) {
        if (!arm_swd_ble_mem_ready()) {
            return LINK_TARGET_NOT_CONNECTED;
        }
        arm_swd_ble_mem_start(BLE_MEM_WRITE_SRAM, addr, 0);
        ble_mem.write_data = data;
        ble_mem.next_word = addr;
        ble_mem.count = count;
        ble_mem.posted = 0;
    } else if (ble_mem.op != BLE_MEM_WRITE_SRAM || ble_mem.addr != addr ||
               ble_mem.write_data != data || ble_mem.count != count) {
        return LINK_TARGET_BAD_PARAM;
    }
    return arm_swd_ble_mem_advance(0);
}

link_target_status_t target_arm_swd_ble_write_sram_drain(uint32_t addr, const uint8_t *data, uint16_t count)
{
    link_target_status_t status;

    if (!ble_mem.op && count >= 8u && (count & 3u) == 0u && (addr & 3u) == 0u &&
        addr >= TARGET_LOADER_DATA && addr < TARGET_LOADER_DATA_END &&
        count <= TARGET_LOADER_DATA_END - addr && arm_swd_ble_mem_ready()) {
        uint16_t done = 0;
        uint16_t words = (uint16_t)(count >> 2);

        if (!arm_swd_ctx.dap_select_valid || arm_swd_ctx.dp_select != 0u) {
            status = arm_swd_write_dp_once(ARM_SWD_DP_SELECT, 0u, 0);
            if (status != LINK_TARGET_OK) {
                goto fallback;
            }
            arm_swd_ctx.dp_select = 0u;
            arm_swd_ctx.dap_select_valid = 1u;
            arm_swd_ctx.dap_csw_valid = 0u;
        }
        if (!arm_swd_ctx.dap_csw_valid || arm_swd_ctx.mem_ap_csw != ARM_SWD_MEM_AP_CSW_32) {
            status = arm_swd_write_ap_once(ARM_SWD_AP_CSW, ARM_SWD_MEM_AP_CSW_32, 0);
            if (status != LINK_TARGET_OK) {
                goto fallback;
            }
            arm_swd_ctx.mem_ap_csw = ARM_SWD_MEM_AP_CSW_32;
            arm_swd_ctx.dap_csw_valid = 1u;
        }
        if (!arm_swd_ctx.dap_tar_valid || arm_swd_ctx.mem_ap_tar != addr) {
            arm_swd_ctx.mem_ap_tar = addr;
            arm_swd_ctx.dap_tar_valid = 0u;
        }
        status = target_arm_swd_dap_write_block(0x0Du, data, words, 100u, &done);
        if (status == LINK_TARGET_OK && done == words) {
            return LINK_TARGET_OK;
        }
        if (status != LINK_TARGET_NOT_IMPLEMENTED) {
            return status;
        }
    }

fallback:
    do {
        status = target_arm_swd_ble_write_sram(addr, data, count);
    } while (status == LINK_SWD_PENDING);
    return status;
}

link_target_status_t target_arm_swd_ble_read32(uint32_t addr, uint32_t *value)
{
    return arm_swd_ble_mem_start_step(BLE_MEM_READ32, addr, 0, value);
}

link_target_status_t target_arm_swd_ble_write32(uint32_t addr, uint32_t value)
{
    return arm_swd_ble_mem_start_step(BLE_MEM_WRITE32, addr, value, 0);
}
