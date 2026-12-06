#include "CH59x_common.h"

#include "link_board.h"
#include "link_config.h"
#include "link_perf.h"
#include "link_session.h"
#include "link_swd_delay.h"
#include "target_arm_swd.h"
#include "target_arm_swd_internal.h"

#define ARM_SWD_LINE_RESET_CYCLES                64u
#define ARM_SWD_IDLE_CYCLES                      4u
#define ARM_SWD_MAX_TURNAROUND_CYCLES            4u
#define ARM_SWD_MAX_WRITE_DATA_TURNAROUND_CYCLES 2u

#define ARM_SWD_SAMPLE_EARLY                     1u

#define ARM_SWD_DAP_TRANSFER_APNDP               0x01u
#define ARM_SWD_DAP_TRANSFER_RNW                 0x02u
#define ARM_SWD_DAP_TRANSFER_A2                  0x04u
#define ARM_SWD_DAP_TRANSFER_A3                  0x08u

arm_swd_ctx_t arm_swd_ctx;

static uint8_t arm_swd_half_cycle_delay_us;
static uint8_t arm_swd_sample_mode;
static uint8_t arm_swd_pins;

static uint8_t arm_swd_last_ack_window;
static uint8_t arm_swd_last_mem_stage;
static uint32_t arm_swd_last_mem_detail;
static uint8_t arm_swd_last_dp_port;
static uint8_t arm_swd_last_dp_rnw;
static uint8_t arm_swd_last_dp_addr;
static uint8_t arm_swd_last_dp_status;
static uint8_t arm_swd_last_dp_ack;
static uint8_t arm_swd_last_dp_request;
static uint32_t arm_swd_last_dp_data;
static uint32_t arm_swd_last_ap_read_tar;
static uint8_t arm_swd_last_ap_post_addr;
static uint8_t arm_swd_last_ap_post_status;
static uint8_t arm_swd_last_ap_post_ack;
static uint8_t arm_swd_last_ap_post_request;
static uint32_t arm_swd_last_ap_post_data;

/* Software posted-read buffer for completed Bank1 BDn reads and cached non-32-bit CSW reads. */
static uint8_t arm_swd_cached_rdbuff_valid;
static uint32_t arm_swd_cached_rdbuff_data;

static uint8_t arm_swd_make_request(uint8_t ap_ndp, uint8_t rnw, uint8_t addr);
static link_target_status_t arm_swd_dap_write_ap_with_retry(uint8_t addr, uint32_t value);
static link_target_status_t arm_swd_write32(uint32_t addr, uint32_t value);
static link_target_status_t arm_swd_write16(uint32_t addr, uint16_t value);

/* =========================================================================
 * 1. Diagnostics & shared DAP context helpers
 * ========================================================================= */

void arm_swd_dap_invalidate_context(void)
{
    arm_swd_ctx.dap_power_ready = 0;
    arm_swd_ctx.dap_select_valid = 0;
    arm_swd_ctx.dap_csw_valid = 0;
    arm_swd_ctx.dap_tar_valid = 0;
}

void arm_swd_set_mem_diag(uint8_t stage, uint32_t detail)
{
    arm_swd_last_mem_stage = stage;
    arm_swd_last_mem_detail = detail;
}

static void arm_swd_set_transfer_diag(uint8_t ap_ndp, uint8_t rnw, uint8_t addr,
                                      uint8_t ack, link_target_status_t status,
                                      uint32_t data)
{
    if ((status != LINK_TARGET_OK) && arm_swd_ctx.dap_calibration_enabled) {
        arm_swd_dap_invalidate_context();
    }
    arm_swd_last_dp_port = ap_ndp;
    arm_swd_last_dp_rnw = rnw;
    arm_swd_last_dp_addr = (uint8_t)(addr & 0x0Cu);
    arm_swd_last_dp_status = (uint8_t)status;
    arm_swd_last_dp_ack = ack;
    arm_swd_last_dp_request = arm_swd_make_request(ap_ndp, rnw, addr);
    arm_swd_last_dp_data = data;
}

static void arm_swd_capture_ap_post_diag(uint8_t addr)
{
    arm_swd_last_ap_post_addr = (uint8_t)(addr & 0x0Cu);
    arm_swd_last_ap_post_status = arm_swd_last_dp_status;
    arm_swd_last_ap_post_ack = arm_swd_last_dp_ack;
    arm_swd_last_ap_post_request = arm_swd_last_dp_request;
    arm_swd_last_ap_post_data = arm_swd_last_dp_data;
}

/* =========================================================================
 * 2. Low-level SWD wire primitives (BLE-safe: global IRQs remain enabled)
 * ========================================================================= */

LINK_SWD_RAM_CODE static void arm_swd_delay_half_cycle(void)
{
    link_swd_half_delay(arm_swd_half_cycle_delay_us);
}

LINK_SWD_RAM_CODE static void arm_swd_clk_low(void)
{
    link_board_swd_clk_set(0);
}

LINK_SWD_RAM_CODE static void arm_swd_clk_high(void)
{
    link_board_swd_clk_set(1);
}

LINK_SWD_RAM_CODE static void arm_swd_dio_drive_high(void)
{
    link_board_swd_dio_drive_high();
}

LINK_SWD_RAM_CODE static void arm_swd_dio_drive_low(void)
{
    link_board_swd_dio_drive_low();
}

LINK_SWD_RAM_CODE static void arm_swd_dio_release(void)
{
    link_board_swd_dio_release();
}

LINK_SWD_RAM_CODE static void arm_swd_write_bit(uint8_t bit_val)
{
    if (bit_val) {
        arm_swd_dio_drive_high();
    } else {
        arm_swd_dio_drive_low();
    }
    arm_swd_delay_half_cycle();
    arm_swd_clk_high();
    arm_swd_delay_half_cycle();
    arm_swd_clk_low();
}

LINK_SWD_RAM_CODE static uint8_t arm_swd_read_bit(void)
{
    uint8_t bit_val;

    if (arm_swd_sample_mode == ARM_SWD_SAMPLE_EARLY) {
        arm_swd_delay_half_cycle();
        arm_swd_clk_high();
        bit_val = link_board_swd_dio_get();
        arm_swd_delay_half_cycle();
    } else {
        arm_swd_delay_half_cycle();
        arm_swd_clk_high();
        arm_swd_delay_half_cycle();
        bit_val = link_board_swd_dio_get();
    }
    arm_swd_clk_low();
    return bit_val;
}

LINK_SWD_RAM_CODE static void arm_swd_write_bits(uint32_t value, uint8_t bit_count)
{
#if CONFIG_SWD_HW_SPI
    if (bit_count == 8u) {
        link_board_swd_spi_write_byte((uint8_t)value);
        return;
    }
    if (bit_count == 16u) {
        uint8_t pair[2];
        pair[0] = (uint8_t)value;
        pair[1] = (uint8_t)(value >> 8);
        link_board_swd_spi_write_bytes(pair, 2u);
        return;
    }
    if (bit_count == 32u) {
        link_board_swd_spi_write_u32(value);
        return;
    }
#endif
    link_board_swd_write_bits_fast(value, bit_count, arm_swd_half_cycle_delay_us);
}

LINK_SWD_RAM_CODE static uint32_t arm_swd_read_bits(uint8_t bit_count)
{
    uint8_t bit_index;
    uint32_t value = 0;

    for (bit_index = 0; bit_index < bit_count; bit_index++) {
        value |= ((uint32_t)arm_swd_read_bit() << bit_index);
    }
    return value;
}

LINK_SWD_RAM_CODE static void arm_swd_turnaround_clock_cycles(uint8_t cycle_count)
{
    uint8_t cycle_index;

    for (cycle_index = 0; cycle_index < cycle_count; cycle_index++) {
        arm_swd_delay_half_cycle();
        arm_swd_clk_high();
        arm_swd_delay_half_cycle();
        arm_swd_clk_low();
    }
}

LINK_SWD_RAM_CODE static void arm_swd_turnaround_to_target(void)
{
    arm_swd_dio_release();
    arm_swd_turnaround_clock_cycles(arm_swd_ctx.turnaround_cycles);
}

LINK_SWD_RAM_CODE static void arm_swd_turnaround_to_host(void)
{
    arm_swd_dio_release();
    arm_swd_turnaround_clock_cycles(arm_swd_ctx.turnaround_cycles);
}

LINK_SWD_RAM_CODE static void arm_swd_turnaround_to_write_data(void)
{
    arm_swd_dio_release();
    arm_swd_turnaround_clock_cycles(arm_swd_ctx.write_data_turnaround_cycles);
}

static void arm_swd_line_reset(void)
{
    uint8_t cycle_index;

    arm_swd_dio_release();
    for (cycle_index = 0; cycle_index < ARM_SWD_LINE_RESET_CYCLES; cycle_index++) {
        arm_swd_write_bit(1);
    }
}

static void arm_swd_jtag_to_swd(void)
{
    arm_swd_dio_release();
    arm_swd_write_bits(0xE79Eu, 16);
}

LINK_SWD_RAM_CODE void arm_swd_idle_low_cycles(uint8_t cycle_count)
{
#if CONFIG_SWD_HW_SPI
    uint8_t full_bytes = (uint8_t)(cycle_count >> 3);
    uint8_t rem_bits = (uint8_t)(cycle_count & 0x07u);

    if (full_bytes) {
        link_board_swd_spi_write_zeros(full_bytes);
    }
    if (rem_bits) {
        link_board_swd_idle_low_fast(rem_bits, arm_swd_half_cycle_delay_us);
    }
#else
    link_board_swd_idle_low_fast(cycle_count, arm_swd_half_cycle_delay_us);
#endif
}

void arm_swd_sync_sequence(void)
{
    arm_swd_line_reset();
    arm_swd_jtag_to_swd();
    arm_swd_line_reset();
    /* Leave line reset with >=2 SWDIO LOW clocks before the first DPIDR request. */
    arm_swd_idle_low_cycles(ARM_SWD_IDLE_CYCLES);
}

static uint8_t arm_swd_make_request(uint8_t ap_ndp, uint8_t rnw, uint8_t addr)
{
    uint8_t request = 0x81u;
    uint8_t a2 = (addr >> 2) & 0x01u;
    uint8_t a3 = (addr >> 3) & 0x01u;
    uint8_t parity = (uint8_t)(ap_ndp ^ rnw ^ a2 ^ a3);

    request |= (uint8_t)(ap_ndp << 1);
    request |= (uint8_t)(rnw << 2);
    request |= (uint8_t)(a2 << 3);
    request |= (uint8_t)(a3 << 4);
    request |= (uint8_t)(parity << 5);
    return request;
}

LINK_SWD_RAM_CODE static uint32_t arm_swd_read_payload32(void)
{
#if CONFIG_SWD_HW_SPI
    if (arm_swd_sample_mode == ARM_SWD_SAMPLE_EARLY) {
        return link_board_swd_spi_read_u32();
    }
#else
    if (arm_swd_sample_mode == ARM_SWD_SAMPLE_EARLY && arm_swd_ctx.dap_power_ready) {
        return link_board_swd_read_word_early(arm_swd_half_cycle_delay_us);
    }
#endif
    return arm_swd_read_bits(32);
}

LINK_SWD_RAM_CODE static void arm_swd_write_payload32(uint32_t value)
{
#if CONFIG_SWD_HW_SPI
    link_board_swd_spi_write_u32(value);
#else
    if (arm_swd_ctx.dap_power_ready) {
        uint8_t owner = link_session_owner();
        if (owner == LINK_OWNER_BLE ||
            (owner == LINK_OWNER_USB && arm_swd_ctx.dap_write_phase_valid)) {
            link_board_swd_write_word(value, arm_swd_half_cycle_delay_us);
            return;
        }
    }
    arm_swd_write_bits(value, 32);
#endif
}

static link_target_status_t arm_swd_ack_to_status(uint8_t ack)
{
    if (ack == ARM_SWD_ACK_WAIT) {
        return LINK_TARGET_WAIT;
    }
    if (ack == ARM_SWD_ACK_FAULT) {
        return LINK_TARGET_FAULT;
    }
    return LINK_TARGET_IO_ERROR;
}

link_target_status_t arm_swd_read_dp_once(uint8_t addr, uint32_t *value, uint8_t *raw_ack)
{
    uint8_t ack;
    uint32_t data_val;
    uint8_t parity;
    link_target_status_t status;

    if (value == 0) {
        return LINK_TARGET_IO_ERROR;
    }

    arm_swd_dio_release();
    arm_swd_write_bits(arm_swd_make_request(0, 1, addr), 8);
    arm_swd_turnaround_to_target();

    ack = (uint8_t)arm_swd_read_bits(3);
    arm_swd_last_ack_window = ack;
    if (raw_ack != 0) {
        *raw_ack = ack;
    }

    if (ack == ARM_SWD_ACK_OK) {
        data_val = arm_swd_read_payload32();
        parity = (uint8_t)arm_swd_read_bit();
        arm_swd_turnaround_to_host();
        arm_swd_idle_low_cycles(8);
        arm_swd_dio_release();

        if ((__builtin_parity(data_val) & 0x01) != parity) {
            link_perf_note_swd(0, 1, ack, 1u);
            arm_swd_set_transfer_diag(0, 1, addr, ack, LINK_TARGET_PARITY, data_val);
            return LINK_TARGET_PARITY;
        }

        *value = data_val;
        link_perf_note_swd(0, 1, ack, 0u);
        arm_swd_set_transfer_diag(0, 1, addr, ack, LINK_TARGET_OK, data_val);
        return LINK_TARGET_OK;
    }

    arm_swd_turnaround_to_host();
    arm_swd_idle_low_cycles(8);
    arm_swd_dio_release();

    status = arm_swd_ack_to_status(ack);
    link_perf_note_swd(0, 1, ack, status == LINK_TARGET_IO_ERROR);
    arm_swd_set_transfer_diag(0, 1, addr, ack, status, 0);
    return status;
}

link_target_status_t arm_swd_write_dp_once(uint8_t addr, uint32_t value, uint8_t *raw_ack)
{
    uint8_t ack;
    uint8_t parity;
    link_target_status_t status;

    if (arm_swd_ctx.dap_write_phase_valid) {
        arm_swd_ctx.write_data_turnaround_cycles = arm_swd_ctx.dap_write_phase;
    }

    arm_swd_dio_release();
    arm_swd_write_bits(arm_swd_make_request(0, 0, addr), 8);
    arm_swd_turnaround_to_target();

    ack = (uint8_t)arm_swd_read_bits(3);
    arm_swd_last_ack_window = ack;
    if (raw_ack != 0) {
        *raw_ack = ack;
    }

    if (ack == ARM_SWD_ACK_OK) {
        arm_swd_turnaround_to_write_data();
        arm_swd_write_payload32(value);
        parity = (uint8_t)(__builtin_parity(value) & 0x01);
        arm_swd_write_bit(parity);
        arm_swd_idle_low_cycles(8);
        arm_swd_dio_release();
        link_perf_note_swd(0, 0, ack, 0u);
        arm_swd_set_transfer_diag(0, 0, addr, ack, LINK_TARGET_OK, value);
        return LINK_TARGET_OK;
    }

    /* Per ARM IHI0031, ABORT (addr=0x00) still completes its write data phase on FAULT. */
    if (addr == 0x00u && ack == ARM_SWD_ACK_FAULT) {
        arm_swd_turnaround_to_write_data();
        arm_swd_write_bits(value, 32);
        parity = (uint8_t)(__builtin_parity(value) & 0x01);
        arm_swd_write_bit(parity);
        arm_swd_idle_low_cycles(8);
        arm_swd_dio_release();
        link_perf_note_swd(0, 0, ack, 0u);
        arm_swd_set_transfer_diag(0, 0, addr, ack, LINK_TARGET_FAULT, value);
        return LINK_TARGET_FAULT;
    }

    arm_swd_turnaround_to_host();
    arm_swd_idle_low_cycles(8);
    arm_swd_dio_release();

    status = arm_swd_ack_to_status(ack);
    link_perf_note_swd(0, 0, ack, status == LINK_TARGET_IO_ERROR);
    arm_swd_set_transfer_diag(0, 0, addr, ack, status, value);
    return status;
}

LINK_SWD_RAM_CODE link_target_status_t arm_swd_read_ap_once(uint8_t addr, uint32_t *value, uint8_t *raw_ack)
{
    uint8_t ack;
    uint32_t data_val;
    uint8_t parity;
    link_target_status_t status;

    if (value == 0) {
        return LINK_TARGET_IO_ERROR;
    }

    arm_swd_dio_release();
    arm_swd_write_bits(arm_swd_make_request(1, 1, addr), 8);
    arm_swd_turnaround_to_target();

    ack = (uint8_t)arm_swd_read_bits(3);
    arm_swd_last_ack_window = ack;
    if (raw_ack != 0) {
        *raw_ack = ack;
    }

    if (ack == ARM_SWD_ACK_OK) {
        data_val = arm_swd_read_payload32();
        parity = (uint8_t)arm_swd_read_bit();
        arm_swd_turnaround_to_host();
        arm_swd_idle_low_cycles(8);
        arm_swd_dio_release();

        if ((__builtin_parity(data_val) & 0x01) != parity) {
            link_perf_note_swd(1, 1, ack, 1u);
            arm_swd_set_transfer_diag(1, 1, addr, ack, LINK_TARGET_PARITY, data_val);
            return LINK_TARGET_PARITY;
        }

        *value = data_val;
        link_perf_note_swd(1, 1, ack, 0u);
        arm_swd_set_transfer_diag(1, 1, addr, ack, LINK_TARGET_OK, data_val);
        return LINK_TARGET_OK;
    }

    arm_swd_turnaround_to_host();
    arm_swd_idle_low_cycles(8);
    arm_swd_dio_release();

    status = arm_swd_ack_to_status(ack);
    link_perf_note_swd(1, 1, ack, status == LINK_TARGET_IO_ERROR);
    arm_swd_set_transfer_diag(1, 1, addr, ack, status, 0);
    return status;
}

LINK_SWD_RAM_CODE link_target_status_t arm_swd_write_ap_once(uint8_t addr, uint32_t value, uint8_t *raw_ack)
{
    uint8_t ack;
    uint8_t parity;
    link_target_status_t status;

    if (arm_swd_ctx.dap_write_phase_valid) {
        arm_swd_ctx.write_data_turnaround_cycles = arm_swd_ctx.dap_write_phase;
    }

    arm_swd_dio_release();
    arm_swd_write_bits(arm_swd_make_request(1, 0, addr), 8);
    arm_swd_turnaround_to_target();

    ack = (uint8_t)arm_swd_read_bits(3);
    arm_swd_last_ack_window = ack;
    if (raw_ack != 0) {
        *raw_ack = ack;
    }

    if (ack == ARM_SWD_ACK_OK) {
        arm_swd_turnaround_to_write_data();
        arm_swd_write_payload32(value);
        parity = (uint8_t)(__builtin_parity(value) & 0x01);
        arm_swd_write_bit(parity);
        arm_swd_idle_low_cycles(8);
        arm_swd_dio_release();
        link_perf_note_swd(1, 0, ack, 0u);
        arm_swd_set_transfer_diag(1, 0, addr, ack, LINK_TARGET_OK, value);
        return LINK_TARGET_OK;
    }

    arm_swd_turnaround_to_host();
    arm_swd_idle_low_cycles(8);
    arm_swd_dio_release();

    status = arm_swd_ack_to_status(ack);
    link_perf_note_swd(1, 0, ack, status == LINK_TARGET_IO_ERROR);
    arm_swd_set_transfer_diag(1, 0, addr, ack, status, value);
    return status;
}

/* =========================================================================
 * 3. CMSIS-DAP v2 MEM-AP / DP state & helper routines
 * ========================================================================= */

static link_target_status_t arm_swd_select_ap_bank(uint32_t select_value)
{
    link_target_status_t status;

    if (arm_swd_ctx.dap_write_phase_valid && arm_swd_ctx.dap_select_valid &&
        (arm_swd_ctx.dp_select == select_value)) {
        return LINK_TARGET_OK;
    }
    status = arm_swd_write_dp_once(ARM_SWD_DP_SELECT, select_value, 0);
    if (status == LINK_TARGET_OK) {
        if ((arm_swd_ctx.dp_select ^ select_value) & 0xFF000000u) {
            arm_swd_ctx.dap_csw_valid = 0;
        }
        arm_swd_ctx.dp_select = select_value;
        arm_swd_ctx.dap_select_valid = arm_swd_ctx.dap_write_phase_valid;
    }
    return status;
}

static link_target_status_t arm_swd_read_ap_reg(uint8_t addr, uint32_t *value)
{
    uint32_t posted = 0;
    link_target_status_t status;
    uint8_t stage = ARM_SWD_MEM_STAGE_DRW;
    uint8_t bank0 = ((arm_swd_ctx.dp_select & ARM_SWD_DP_SELECT_APBANKSEL_MASK) == ARM_SWD_MEM_AP_BANK0);

    if (addr == ARM_SWD_AP_CSW) {
        stage = ARM_SWD_MEM_STAGE_CSW;
    } else if (addr == ARM_SWD_AP_TAR) {
        stage = ARM_SWD_MEM_STAGE_TAR;
    }

    if (bank0 && (addr == ARM_SWD_AP_CSW) &&
        ((arm_swd_ctx.mem_ap_csw & (ARM_SWD_AP_CSW_ADDRINC_MASK | ARM_SWD_AP_CSW_SIZE_MASK)) !=
         (ARM_SWD_AP_CSW_ADDRINC_SINGLE | ARM_SWD_AP_CSW_SIZE_32))) {
        *value = arm_swd_ctx.mem_ap_csw;
        arm_swd_set_transfer_diag(1, 1, ARM_SWD_AP_CSW, ARM_SWD_ACK_OK, LINK_TARGET_OK, *value);
        return LINK_TARGET_OK;
    }

    status = arm_swd_read_ap_once(addr, &posted, 0);
    if (status != LINK_TARGET_OK) {
        arm_swd_set_mem_diag(stage, addr);
        return status;
    }

    status = arm_swd_read_dp_once(ARM_SWD_DP_RDBUFF, value, 0);
    if (status != LINK_TARGET_OK) {
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_RDBUFF, addr);
    }
    return status;
}

static link_target_status_t arm_swd_write_ap_reg(uint8_t addr, uint32_t value)
{
    link_target_status_t status = arm_swd_write_ap_once(addr, value, 0);

    if ((status == LINK_TARGET_OK) &&
        ((arm_swd_ctx.dp_select & ARM_SWD_DP_SELECT_APBANKSEL_MASK) == ARM_SWD_MEM_AP_BANK0)) {
        if (addr == ARM_SWD_AP_TAR) {
            arm_swd_ctx.mem_ap_tar = value;
            arm_swd_ctx.dap_tar_valid = arm_swd_ctx.dap_write_phase_valid;
        } else if (addr == ARM_SWD_AP_CSW) {
            arm_swd_ctx.mem_ap_csw = value;
            arm_swd_ctx.dap_csw_valid = arm_swd_ctx.dap_write_phase_valid;
        }
    }
    return status;
}

static link_target_status_t arm_swd_dap_check_drw_write(uint8_t drain_rdbuff)
{
    uint32_t value = 0;
    link_target_status_t status;

    if (drain_rdbuff) {
        status = arm_swd_read_dp_once(ARM_SWD_DP_RDBUFF, &value, 0);
        if (status != LINK_TARGET_OK) {
            return status;
        }
    }
    status = arm_swd_read_dp_once(ARM_SWD_DP_CTRL_STAT, &value, 0);
    if (status != LINK_TARGET_OK) {
        return status;
    }
    if (value & ARM_SWD_DP_CTRL_STICKY_MASK) {
        arm_swd_dap_invalidate_context();
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_DRW, value);
        return LINK_TARGET_FAULT;
    }
    return LINK_TARGET_OK;
}

static uint8_t arm_swd_dap_is_bank0_csw(uint8_t addr)
{
    return (addr == ARM_SWD_AP_CSW) &&
           ((arm_swd_ctx.dp_select & ARM_SWD_DP_SELECT_APBANKSEL_MASK) == 0u);
}

static uint32_t arm_swd_dap_normalize_csw(uint32_t value)
{
    if ((value & (ARM_SWD_AP_CSW_ADDRINC_MASK | ARM_SWD_AP_CSW_SIZE_MASK)) ==
        (ARM_SWD_AP_CSW_ADDRINC_PACKED | ARM_SWD_AP_CSW_SIZE_16)) {
        value = (value & ~ARM_SWD_AP_CSW_ADDRINC_MASK) | ARM_SWD_AP_CSW_ADDRINC_SINGLE;
    }
    return value;
}

static uint8_t arm_swd_dap_can_use_mem32_write(void)
{
    return ((arm_swd_ctx.dp_select & ARM_SWD_DP_SELECT_APBANKSEL_MASK) == ARM_SWD_MEM_AP_BANK0) &&
           ((arm_swd_ctx.mem_ap_csw & ARM_SWD_AP_CSW_SIZE_MASK) == ARM_SWD_AP_CSW_SIZE_32) &&
           ((arm_swd_ctx.mem_ap_csw & ARM_SWD_AP_CSW_ADDRINC_MASK) == ARM_SWD_AP_CSW_ADDRINC_SINGLE);
}

static link_target_status_t arm_swd_dap_write_drw_mem32(uint32_t addr, uint32_t value)
{
    link_target_status_t status = arm_swd_write32(addr, value);

    if (status == LINK_TARGET_OK) {
        arm_swd_ctx.mem_ap_tar = addr + 4u;
        arm_swd_ctx.mem_ap_csw = ARM_SWD_MEM_AP_CSW_32;
    }
    return status;
}

static uint8_t arm_swd_dap_is_bank1_word(void)
{
    return ((arm_swd_ctx.dp_select & ARM_SWD_DP_SELECT_APBANKSEL_MASK) == ARM_SWD_MEM_AP_BANK1) &&
           ((arm_swd_ctx.mem_ap_csw & ARM_SWD_AP_CSW_SIZE_MASK) == ARM_SWD_AP_CSW_SIZE_32);
}

static link_target_status_t arm_swd_dap_bank1_read32(uint8_t ap_addr, uint32_t *value)
{
    uint32_t posted;
    link_target_status_t status;

    if ((value == 0) || !arm_swd_dap_is_bank1_word()) {
        return LINK_TARGET_BAD_PARAM;
    }
    status = arm_swd_read_ap_once(ap_addr, &posted, 0);
    arm_swd_capture_ap_post_diag(ap_addr);
    if (status == LINK_TARGET_OK) {
        status = arm_swd_read_dp_once(ARM_SWD_DP_RDBUFF, value, 0);
    }
    return status;
}

static link_target_status_t arm_swd_dap_bank1_write32(uint8_t ap_addr, uint32_t value)
{
    uint32_t posted;
    link_target_status_t status;

    if (!arm_swd_dap_is_bank1_word()) {
        return LINK_TARGET_BAD_PARAM;
    }
    status = arm_swd_write_ap_once(ap_addr, value, 0);
    if (status == LINK_TARGET_OK) {
        status = arm_swd_read_dp_once(ARM_SWD_DP_RDBUFF, &posted, 0);
    }
    return status;
}

static link_target_status_t arm_swd_dap_write_dp_with_retry(uint8_t addr, uint32_t value)
{
    uint8_t write_turnaround;
    link_target_status_t status = LINK_TARGET_IO_ERROR;

    if ((addr == ARM_SWD_DP_CTRL_STAT) && ((value & ARM_SWD_DP_POWER_REQ) == ARM_SWD_DP_POWER_REQ)) {
        LINK_PERF_INC(dp_power_req_calls);
    }

    if (arm_swd_ctx.dap_calibration_enabled) {
        uint8_t retry;

        if (!arm_swd_ctx.dap_write_phase_valid) {
            return LINK_TARGET_IO_ERROR;
        }
        if ((addr == ARM_SWD_DP_SELECT) && arm_swd_ctx.dap_select_valid && (arm_swd_ctx.dp_select == value)) {
            return LINK_TARGET_OK;
        }
        arm_swd_ctx.write_data_turnaround_cycles = arm_swd_ctx.dap_write_phase;
        status = arm_swd_write_dp_once(addr, value, 0);
        if (status != LINK_TARGET_OK) {
            return status;
        }
        if (addr == ARM_SWD_DP_SELECT) {
            if ((arm_swd_ctx.dp_select ^ value) & 0xFF000000u) {
                arm_swd_ctx.dap_csw_valid = 0;
            }
            arm_swd_ctx.dp_select = value;
            arm_swd_ctx.dap_select_valid = 1;
        } else if (addr == ARM_SWD_DP_CTRL_STAT) {
            if ((value & ARM_SWD_DP_POWER_REQ) != ARM_SWD_DP_POWER_REQ) {
                arm_swd_dap_invalidate_context();
                return LINK_TARGET_OK;
            }
            for (retry = 0; retry < 5u; retry++) {
                uint32_t ctrl_stat = 0;

                LINK_PERF_INC(dp_power_req_polls);
                status = arm_swd_read_dp_once(ARM_SWD_DP_CTRL_STAT, &ctrl_stat, 0);
                if (status != LINK_TARGET_OK) {
                    return status;
                }
                if ((ctrl_stat & ARM_SWD_DP_POWER_ACK) == ARM_SWD_DP_POWER_ACK) {
                    arm_swd_ctx.dap_power_ready = 1;
                    return LINK_TARGET_OK;
                }
                DelayUs(200);
            }
            arm_swd_dap_invalidate_context();
            return LINK_TARGET_WAIT;
        }
        return LINK_TARGET_OK;
    }

    for (write_turnaround = 0; write_turnaround <= ARM_SWD_MAX_WRITE_DATA_TURNAROUND_CYCLES; write_turnaround++) {
        uint8_t raw_ack = 0;

        arm_swd_ctx.write_data_turnaround_cycles = write_turnaround;
        status = arm_swd_write_dp_once(addr, value, &raw_ack);
        if ((addr == 0x00u) && (status == LINK_TARGET_FAULT)) {
            return status;
        }
        if (status != LINK_TARGET_OK) {
            (void)arm_swd_write_dp_once(0x00, ARM_SWD_DP_ABORT_DAP_AND_CLR_ALL, 0);
            arm_swd_idle_low_cycles(ARM_SWD_POST_ABORT_IDLE_CYCLES);
            continue;
        }

        if ((addr == ARM_SWD_DP_CTRL_STAT) && ((value & ARM_SWD_DP_POWER_REQ) == ARM_SWD_DP_POWER_REQ)) {
            uint8_t retry;

            for (retry = 0; retry < 5u; retry++) {
                uint32_t ctrl_stat = 0;
                link_target_status_t read_status;

                LINK_PERF_INC(dp_power_req_polls);
                read_status = arm_swd_read_dp_once(ARM_SWD_DP_CTRL_STAT, &ctrl_stat, 0);
                if ((read_status == LINK_TARGET_OK) &&
                    ((ctrl_stat & ARM_SWD_DP_POWER_ACK) == ARM_SWD_DP_POWER_ACK)) {
                    return LINK_TARGET_OK;
                }
                DelayUs(200);
            }
            (void)arm_swd_write_dp_once(0x00, ARM_SWD_DP_ABORT_DAP_AND_CLR_ALL, 0);
            arm_swd_idle_low_cycles(ARM_SWD_POST_ABORT_IDLE_CYCLES);
            continue;
        }

        if (addr == ARM_SWD_DP_SELECT) {
            arm_swd_ctx.dp_select = value;
        }
        return LINK_TARGET_OK;
    }

    return status;
}

static link_target_status_t arm_swd_dap_write_ap_with_retry(uint8_t addr, uint32_t value)
{
    uint8_t write_turnaround;
    link_target_status_t status = LINK_TARGET_IO_ERROR;
    uint8_t bank0 = ((arm_swd_ctx.dp_select & ARM_SWD_DP_SELECT_APBANKSEL_MASK) == ARM_SWD_MEM_AP_BANK0);
    uint8_t verify_csw = arm_swd_dap_is_bank0_csw(addr);
    uint32_t write_value = verify_csw ? arm_swd_dap_normalize_csw(value) : value;

    if (arm_swd_ctx.dap_calibration_enabled && !arm_swd_ctx.dap_write_phase_valid) {
        return LINK_TARGET_IO_ERROR;
    }
    if ((arm_swd_ctx.dp_select & ARM_SWD_DP_SELECT_APBANKSEL_MASK) == ARM_SWD_MEM_AP_BANK1) {
        status = arm_swd_dap_bank1_write32(addr, write_value);
        if ((status == LINK_TARGET_OK) && arm_swd_ctx.dap_write_phase_valid) {
            status = arm_swd_dap_check_drw_write(0);
        }
        return status;
    }

    if (arm_swd_ctx.dap_write_phase_valid) {
        uint32_t write_addr = arm_swd_ctx.mem_ap_tar;
        uint32_t size = arm_swd_ctx.mem_ap_csw & ARM_SWD_AP_CSW_SIZE_MASK;
        uint32_t inc = arm_swd_ctx.mem_ap_csw & ARM_SWD_AP_CSW_ADDRINC_MASK;
        uint8_t used_mem_write = 0;

        arm_swd_ctx.write_data_turnaround_cycles = arm_swd_ctx.dap_write_phase;
        if (bank0 && (addr == ARM_SWD_AP_DRW) && arm_swd_dap_can_use_mem32_write()) {
            status = arm_swd_dap_write_drw_mem32(write_addr, write_value);
            used_mem_write = 1;
        } else if (bank0 && (addr == ARM_SWD_AP_DRW) &&
                   (size == ARM_SWD_AP_CSW_SIZE_16) && (inc == ARM_SWD_AP_CSW_ADDRINC_SINGLE)) {
            uint16_t halfword = (uint16_t)(write_value >> ((write_addr & 2u) * 8u));

            status = arm_swd_write16(write_addr, halfword);
            used_mem_write = 1;
        } else {
            status = arm_swd_write_ap_once(addr, write_value, 0);
        }
        if (status != LINK_TARGET_OK) {
            return status;
        }
        if (bank0 && (addr == ARM_SWD_AP_TAR)) {
            arm_swd_ctx.mem_ap_tar = write_value;
            arm_swd_ctx.dap_tar_valid = 1;
        } else if (bank0 && (addr == ARM_SWD_AP_CSW)) {
            arm_swd_ctx.mem_ap_csw = write_value;
            arm_swd_ctx.dap_csw_valid = 1;
        } else if (bank0 && (addr == ARM_SWD_AP_DRW)) {
            status = arm_swd_dap_check_drw_write(!used_mem_write);
            if (status != LINK_TARGET_OK) {
                arm_swd_ctx.mem_ap_tar = write_addr;
                return status;
            }
            if (inc == ARM_SWD_AP_CSW_ADDRINC_SINGLE) {
                arm_swd_ctx.mem_ap_tar = write_addr + (1u << size);
            }
        }
        return LINK_TARGET_OK;
    }

    if (bank0 && (addr == ARM_SWD_AP_DRW) && arm_swd_dap_can_use_mem32_write()) {
        uint32_t write_addr = arm_swd_ctx.mem_ap_tar;

        for (write_turnaround = 0; write_turnaround <= ARM_SWD_MAX_WRITE_DATA_TURNAROUND_CYCLES; write_turnaround++) {
            arm_swd_ctx.write_data_turnaround_cycles = write_turnaround;
            arm_swd_ctx.mem_ap_tar = write_addr;
            status = arm_swd_dap_write_drw_mem32(write_addr, write_value);
            if (status == LINK_TARGET_OK) {
                return LINK_TARGET_OK;
            }
            arm_swd_ctx.mem_ap_tar = write_addr;
            (void)arm_swd_dap_write_dp_with_retry(0x00, ARM_SWD_DP_ABORT_CLR_ALL);
            arm_swd_idle_low_cycles(ARM_SWD_POST_ABORT_IDLE_CYCLES);
        }
        return status;
    }

    for (write_turnaround = 0; write_turnaround <= ARM_SWD_MAX_WRITE_DATA_TURNAROUND_CYCLES; write_turnaround++) {
        uint8_t raw_ack = 0;

        arm_swd_ctx.write_data_turnaround_cycles = write_turnaround;
        status = arm_swd_write_ap_once(addr, write_value, &raw_ack);
        if (status == LINK_TARGET_OK) {
            if (bank0 && (addr == ARM_SWD_AP_TAR)) {
                arm_swd_ctx.mem_ap_tar = write_value;
            }
            if (bank0 && (addr == ARM_SWD_AP_CSW)) {
                arm_swd_ctx.mem_ap_csw = write_value;
            }
            if (bank0 && (addr == ARM_SWD_AP_DRW)) {
                uint32_t size = arm_swd_ctx.mem_ap_csw & ARM_SWD_AP_CSW_SIZE_MASK;
                uint32_t inc = arm_swd_ctx.mem_ap_csw & ARM_SWD_AP_CSW_ADDRINC_MASK;

                if (inc == ARM_SWD_AP_CSW_ADDRINC_SINGLE) {
                    if (size == ARM_SWD_AP_CSW_SIZE_32) {
                        arm_swd_ctx.mem_ap_tar += 4u;
                    } else if (size == ARM_SWD_AP_CSW_SIZE_16) {
                        arm_swd_ctx.mem_ap_tar += 2u;
                    }
                }
            }
            return LINK_TARGET_OK;
        }

        (void)arm_swd_write_dp_once(0x00, ARM_SWD_DP_ABORT_DAP_AND_CLR_ALL, 0);
        arm_swd_idle_low_cycles(ARM_SWD_POST_ABORT_IDLE_CYCLES);
    }

    return status;
}

static link_target_status_t arm_swd_power_up_debug(void)
{
    uint8_t retry;
    uint8_t ack = 0;
    uint32_t ctrl_stat = 0;
    link_target_status_t status;

    LINK_PERF_INC(powerup_calls);

    if (arm_swd_ctx.dap_write_phase_valid) {
        arm_swd_ctx.write_data_turnaround_cycles = arm_swd_ctx.dap_write_phase;
        if (arm_swd_ctx.dap_power_ready) {
            return LINK_TARGET_OK;
        }
    }
    status = arm_swd_write_dp_once(0x00, ARM_SWD_DP_ABORT_CLR_ALL, &ack);
    if ((status != LINK_TARGET_OK) && (status != LINK_TARGET_FAULT)) {
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_ABORT, ack);
        return status;
    }
    arm_swd_idle_low_cycles(ARM_SWD_POST_ABORT_IDLE_CYCLES);

    ack = 0;
    status = arm_swd_write_dp_once(ARM_SWD_DP_SELECT, 0x00000000u, &ack);
    if (status == LINK_TARGET_FAULT) {
        uint8_t abort_ack = 0;

        arm_swd_write_dp_once(0x00, ARM_SWD_DP_ABORT_DAP_AND_CLR_ALL, &abort_ack);
        arm_swd_idle_low_cycles(ARM_SWD_POST_ABORT_IDLE_CYCLES);
        ack = 0;
        status = arm_swd_write_dp_once(ARM_SWD_DP_SELECT, 0x00000000u, &ack);
    }
    if (status != LINK_TARGET_OK) {
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_SELECT, ack);
        return status;
    }
    if (arm_swd_ctx.dap_write_phase_valid) {
        arm_swd_ctx.dp_select = 0;
        arm_swd_ctx.dap_select_valid = 1;
    }
    arm_swd_idle_low_cycles(8);

    ack = 0;
    status = arm_swd_write_dp_once(ARM_SWD_DP_CTRL_STAT, ARM_SWD_DP_POWER_REQ, &ack);
    if (status != LINK_TARGET_OK) {
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_POWER_REQ, ack);
        return status;
    }

    for (retry = 0; retry < 20; retry++) {
        LINK_PERF_INC(powerup_polls);
        status = arm_swd_read_dp_once(ARM_SWD_DP_CTRL_STAT, &ctrl_stat, 0);
        if (status != LINK_TARGET_OK) {
            arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_POWER_ACK, status);
            return status;
        }
        if ((ctrl_stat & ARM_SWD_DP_POWER_ACK) == ARM_SWD_DP_POWER_ACK) {
            arm_swd_ctx.dp_ready = 1;
            arm_swd_ctx.dap_power_ready = arm_swd_ctx.dap_write_phase_valid;
            return LINK_TARGET_OK;
        }
        DelayUs(200);
    }

    arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_POWER_ACK, ctrl_stat >> 24);
    return LINK_TARGET_WAIT;
}

static link_target_status_t arm_swd_mem_ap_prepare_size(uint32_t csw)
{
    link_target_status_t status = arm_swd_power_up_debug();

    if (status != LINK_TARGET_OK) {
        return status;
    }

    status = arm_swd_select_ap_bank(ARM_SWD_MEM_AP_BANK0);
    if (status != LINK_TARGET_OK) {
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_SELECT, status);
        return status;
    }

    if (arm_swd_ctx.dap_write_phase_valid && arm_swd_ctx.dap_csw_valid &&
        (arm_swd_ctx.mem_ap_csw == csw)) {
        return LINK_TARGET_OK;
    }
    status = arm_swd_write_ap_reg(ARM_SWD_AP_CSW, csw);
    if (status != LINK_TARGET_OK) {
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_CSW, status);
    }
    return status;
}

static link_target_status_t arm_swd_mem_ap_prepare_with_retry(uint32_t csw)
{
    link_target_status_t status = LINK_TARGET_IO_ERROR;
    uint8_t write_turnaround;

    if (arm_swd_ctx.dap_calibration_enabled) {
        if (!arm_swd_ctx.dap_write_phase_valid) {
            return LINK_TARGET_IO_ERROR;
        }
        arm_swd_ctx.write_data_turnaround_cycles = arm_swd_ctx.dap_write_phase;
        return arm_swd_mem_ap_prepare_size(csw);
    }
    for (write_turnaround = 0; write_turnaround <= ARM_SWD_MAX_WRITE_DATA_TURNAROUND_CYCLES; write_turnaround++) {
        arm_swd_ctx.write_data_turnaround_cycles = write_turnaround;
        status = arm_swd_mem_ap_prepare_size(csw);
        if (status == LINK_TARGET_OK) {
            return LINK_TARGET_OK;
        }
    }
    return status;
}

static link_target_status_t arm_swd_ensure_dp_ready(void)
{
    if (arm_swd_ctx.dp_ready) {
        return LINK_TARGET_OK;
    }
    arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_READ_ID, 0);
    return LINK_TARGET_NOT_CONNECTED;
}

static link_target_status_t arm_swd_check_sticky(link_target_status_t status)
{
    uint32_t ctrl;

    if (status != LINK_TARGET_OK) {
        return status;
    }
    status = arm_swd_read_dp_once(ARM_SWD_DP_CTRL_STAT, &ctrl, 0);
    if (status == LINK_TARGET_OK && (ctrl & ARM_SWD_DP_CTRL_STICKY_MASK)) {
        return LINK_TARGET_FAULT;
    }
    return status;
}

static link_target_status_t arm_swd_write32_prepared(uint32_t addr, uint32_t value)
{
    uint32_t posted;
    link_target_status_t status;

    status = arm_swd_write_ap_reg(ARM_SWD_AP_TAR, addr);
    if (status != LINK_TARGET_OK) {
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_TAR, addr);
        return status;
    }

    status = arm_swd_write_ap_reg(ARM_SWD_AP_DRW, value);
    if (status != LINK_TARGET_OK) {
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_DRW, addr);
        return status;
    }

    status = arm_swd_read_dp_once(ARM_SWD_DP_RDBUFF, &posted, 0);
    if (status != LINK_TARGET_OK) {
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_RDBUFF, status);
    } else {
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_NONE, value);
    }
    return arm_swd_check_sticky(status);
}

static link_target_status_t arm_swd_write16_prepared(uint32_t addr, uint16_t value)
{
    uint32_t posted;
    uint32_t drw_value;
    link_target_status_t status;

    status = arm_swd_write_ap_reg(ARM_SWD_AP_TAR, addr);
    if (status != LINK_TARGET_OK) {
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_TAR, addr);
        return status;
    }

    drw_value = (uint32_t)value;
    if ((addr & 0x02u) != 0) {
        drw_value <<= 16;
    }

    status = arm_swd_write_ap_reg(ARM_SWD_AP_DRW, drw_value);
    if (status != LINK_TARGET_OK) {
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_DRW, addr);
        return status;
    }

    status = arm_swd_read_dp_once(ARM_SWD_DP_RDBUFF, &posted, 0);
    if (status != LINK_TARGET_OK) {
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_RDBUFF, status);
    } else {
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_NONE, value);
    }
    return arm_swd_check_sticky(status);
}

static link_target_status_t arm_swd_write32(uint32_t addr, uint32_t value)
{
    link_target_status_t status;

    if ((addr & 0x03u) != 0) {
        return LINK_TARGET_BAD_PARAM;
    }

    if (arm_swd_ctx.dap_write_phase_valid && arm_swd_ctx.dap_power_ready &&
        arm_swd_ctx.dap_select_valid && arm_swd_ctx.dap_csw_valid &&
        (arm_swd_ctx.dp_select == 0u) &&
        (arm_swd_ctx.mem_ap_csw == ARM_SWD_MEM_AP_CSW_32)) {
        return arm_swd_write32_prepared(addr, value);
    }

    status = arm_swd_ensure_dp_ready();
    if (status != LINK_TARGET_OK) {
        return status;
    }

    status = arm_swd_mem_ap_prepare_with_retry(ARM_SWD_MEM_AP_CSW_32);
    if (status != LINK_TARGET_OK) {
        return status;
    }

    return arm_swd_write32_prepared(addr, value);
}

static link_target_status_t arm_swd_write16(uint32_t addr, uint16_t value)
{
    link_target_status_t status;

    if ((addr & 0x01u) != 0) {
        return LINK_TARGET_BAD_PARAM;
    }

    status = arm_swd_ensure_dp_ready();
    if (status != LINK_TARGET_OK) {
        return status;
    }

    status = arm_swd_mem_ap_prepare_with_retry(ARM_SWD_MEM_AP_CSW_16);
    if (status != LINK_TARGET_OK) {
        return status;
    }

    return arm_swd_write16_prepared(addr, value);
}

/* =========================================================================
 * 4. Public lifecycle, SWJ/SWD pin & sequence API
 * ========================================================================= */

link_target_status_t target_arm_swd_dap_calibrate_write_phase(void)
{
    static const uint32_t csw_probe[] = { ARM_SWD_MEM_AP_CSW_16, ARM_SWD_MEM_AP_CSW_32 };
    uint8_t phase;
    link_target_status_t status = LINK_TARGET_IO_ERROR;

    arm_swd_ctx.dap_calibration_enabled = 1;
    arm_swd_ctx.dap_write_phase_valid = 0;
    arm_swd_dap_invalidate_context();
    arm_swd_cached_rdbuff_valid = 0;

    for (phase = 0; phase <= ARM_SWD_MAX_WRITE_DATA_TURNAROUND_CYCLES; phase++) {
        uint8_t probe;
        uint8_t retry;
        uint32_t ctrl_stat = 0;
        uint32_t actual_csw = 0;
        uint32_t actual_tar = 0;
        uint32_t posted = 0;

        if (phase != 0u) {
            LINK_PERF_INC(write_phase_retries);
        }
        arm_swd_ctx.write_data_turnaround_cycles = phase;
        status = arm_swd_write_dp_once(0x00, ARM_SWD_DP_ABORT_CLR_ALL, 0);
        if ((status != LINK_TARGET_OK) && (status != LINK_TARGET_FAULT)) {
            continue;
        }
        arm_swd_idle_low_cycles(ARM_SWD_POST_ABORT_IDLE_CYCLES);
        status = arm_swd_read_dp_once(ARM_SWD_DP_CTRL_STAT, &ctrl_stat, 0);
        if ((status != LINK_TARGET_OK) || (ctrl_stat & ARM_SWD_DP_CTRL_STICKY_MASK)) {
            status = LINK_TARGET_FAULT;
            continue;
        }
        status = arm_swd_write_dp_once(ARM_SWD_DP_SELECT, 0, 0);
        if (status != LINK_TARGET_OK) {
            continue;
        }
        status = arm_swd_write_dp_once(ARM_SWD_DP_CTRL_STAT, ARM_SWD_DP_POWER_REQ, 0);
        if (status != LINK_TARGET_OK) {
            continue;
        }
        for (retry = 0; retry < 20u; retry++) {
            status = arm_swd_read_dp_once(ARM_SWD_DP_CTRL_STAT, &ctrl_stat, 0);
            if ((status != LINK_TARGET_OK) || (ctrl_stat & ARM_SWD_DP_CTRL_STICKY_MASK) ||
                ((ctrl_stat & ARM_SWD_DP_POWER_ACK) == ARM_SWD_DP_POWER_ACK)) {
                break;
            }
            DelayUs(200);
        }
        if ((status != LINK_TARGET_OK) || (ctrl_stat & ARM_SWD_DP_CTRL_STICKY_MASK) ||
            ((ctrl_stat & ARM_SWD_DP_POWER_ACK) != ARM_SWD_DP_POWER_ACK)) {
            status = LINK_TARGET_FAULT;
            continue;
        }
        for (probe = 0; probe < sizeof(csw_probe) / sizeof(csw_probe[0]); probe++) {
            status = arm_swd_write_ap_once(ARM_SWD_AP_CSW, csw_probe[probe], 0);
            if (status != LINK_TARGET_OK) {
                break;
            }
            status = arm_swd_read_ap_once(ARM_SWD_AP_CSW, &posted, 0);
            if (status != LINK_TARGET_OK) {
                break;
            }
            status = arm_swd_read_dp_once(ARM_SWD_DP_RDBUFF, &actual_csw, 0);
            if (status != LINK_TARGET_OK) {
                break;
            }
            status = arm_swd_read_dp_once(ARM_SWD_DP_CTRL_STAT, &ctrl_stat, 0);
            if ((status != LINK_TARGET_OK) || (ctrl_stat & ARM_SWD_DP_CTRL_STICKY_MASK) ||
                ((actual_csw & 0x37u) != (csw_probe[probe] & 0x37u))) {
                status = LINK_TARGET_FAULT;
                break;
            }
        }
        if (status != LINK_TARGET_OK) {
            continue;
        }
        status = arm_swd_read_ap_once(ARM_SWD_AP_TAR, &posted, 0);
        if (status != LINK_TARGET_OK) {
            continue;
        }
        status = arm_swd_read_dp_once(ARM_SWD_DP_RDBUFF, &actual_tar, 0);
        if (status != LINK_TARGET_OK) {
            continue;
        }
        status = arm_swd_read_dp_once(ARM_SWD_DP_CTRL_STAT, &ctrl_stat, 0);
        if ((status != LINK_TARGET_OK) || (ctrl_stat & ARM_SWD_DP_CTRL_STICKY_MASK)) {
            status = LINK_TARGET_FAULT;
            continue;
        }
        arm_swd_ctx.dap_write_phase = phase;
        arm_swd_ctx.dap_write_phase_valid = 1;
        arm_swd_ctx.dap_power_ready = 1;
        arm_swd_ctx.dap_select_valid = 1;
        arm_swd_ctx.dap_csw_valid = 1;
        arm_swd_ctx.dap_tar_valid = 1;
        arm_swd_ctx.dp_select = 0;
        arm_swd_ctx.mem_ap_csw = actual_csw;
        arm_swd_ctx.mem_ap_tar = actual_tar;
        arm_swd_ctx.dp_ready = 1;
        return LINK_TARGET_OK;
    }

    arm_swd_dap_invalidate_context();
    /* Keep the default CH592 write phase usable when the host configures SWD
     * before waking the target (e.g. OpenOCD connect_assert_srst). */
    arm_swd_ctx.dap_write_phase = 2;
    arm_swd_ctx.write_data_turnaround_cycles = 2;
    arm_swd_ctx.dap_write_phase_valid = 1;
    return status;
}

void target_arm_swd_init(void)
{
    arm_swd_last_ack_window = 0;
    arm_swd_last_mem_stage = 0;
    arm_swd_last_mem_detail = 0;
    arm_swd_half_cycle_delay_us = 2;
    arm_swd_sample_mode = ARM_SWD_SAMPLE_EARLY;

    arm_swd_ctx.turnaround_cycles = 1;
    arm_swd_ctx.write_data_turnaround_cycles = 0;
    arm_swd_ctx.dap_calibration_enabled = 0;
    arm_swd_ctx.dap_write_phase_valid = 0;
    arm_swd_ctx.dap_write_phase = 0;
    arm_swd_dap_invalidate_context();
    arm_swd_ctx.dp_ready = 0;
    arm_swd_ctx.dp_select = 0;
    arm_swd_ctx.mem_ap_tar = 0;
    arm_swd_ctx.mem_ap_csw = 0;

    arm_swd_pins = 0x80;
    arm_swd_last_dp_port = 0;
    arm_swd_last_dp_rnw = 0;
    arm_swd_last_dp_addr = 0;
    arm_swd_last_dp_status = 0;
    arm_swd_last_dp_ack = 0;
    arm_swd_last_dp_request = 0;
    arm_swd_last_dp_data = 0;
    arm_swd_cached_rdbuff_valid = 0;
    arm_swd_cached_rdbuff_data = 0;
    arm_swd_last_ap_post_addr = 0;
    arm_swd_last_ap_post_status = 0;
    arm_swd_last_ap_post_ack = 0;
    arm_swd_last_ap_post_request = 0;
    arm_swd_last_ap_post_data = 0;

    arm_swd_clk_low();
    arm_swd_dio_release();
#if CONFIG_SWD_HW_SPI
    link_board_swd_spi_set_clock(250000u);
#endif
    link_board_target_nrst_set(1);
}

void target_arm_swd_disconnect(void)
{
    arm_swd_ctx.dap_calibration_enabled = 0;
    arm_swd_ctx.dap_write_phase_valid = 0;
    arm_swd_dap_invalidate_context();
    arm_swd_ctx.dp_ready = 0;
    arm_swd_ctx.dp_select = 0;
    arm_swd_ctx.mem_ap_tar = 0;
    arm_swd_ctx.mem_ap_csw = 0;

    arm_swd_last_dp_port = 0;
    arm_swd_last_dp_rnw = 0;
    arm_swd_last_dp_addr = 0;
    arm_swd_last_dp_status = 0;
    arm_swd_last_dp_ack = 0;
    arm_swd_last_dp_request = 0;
    arm_swd_last_dp_data = 0;
    arm_swd_cached_rdbuff_valid = 0;
    arm_swd_cached_rdbuff_data = 0;
    arm_swd_last_ap_post_addr = 0;
    arm_swd_last_ap_post_status = 0;
    arm_swd_last_ap_post_ack = 0;
    arm_swd_last_ap_post_request = 0;
    arm_swd_last_ap_post_data = 0;

    arm_swd_clk_low();
    arm_swd_dio_release();
}

void target_arm_swd_set_clock(uint32_t clock_hz)
{
#if CONFIG_SWD_HW_SPI
    link_board_swd_spi_set_clock(clock_hz);
#endif
    if (clock_hz >= 1000000u) {
        arm_swd_half_cycle_delay_us = (clock_hz >= 4000000u) ? LINK_SWD_PAD_5MHZ : LINK_SWD_PAD_2MHZ;
        return;
    }
    if (clock_hz >= 500000u) {
        arm_swd_half_cycle_delay_us = 1;
    } else if (clock_hz >= 250000u) {
        arm_swd_half_cycle_delay_us = 2;
    } else if (clock_hz >= 100000u) {
        arm_swd_half_cycle_delay_us = 5;
    } else if (clock_hz >= 50000u) {
        arm_swd_half_cycle_delay_us = 10;
    } else {
        arm_swd_half_cycle_delay_us = 20;
    }
}

void target_arm_swd_configure(uint8_t config)
{
    uint8_t turnaround = (uint8_t)(config & 0x03u);

    if (turnaround > ARM_SWD_MAX_TURNAROUND_CYCLES) {
        turnaround = ARM_SWD_MAX_TURNAROUND_CYCLES;
    }
    if (arm_swd_ctx.dap_calibration_enabled && (turnaround != arm_swd_ctx.turnaround_cycles)) {
        arm_swd_ctx.dap_write_phase_valid = 0;
        arm_swd_dap_invalidate_context();
    }
    arm_swd_ctx.turnaround_cycles = turnaround;
}

void target_arm_swd_swj_sequence(uint16_t bit_count, const uint8_t *data)
{
    uint16_t bit_index;

    if ((data == 0) || (bit_count == 0)) {
        return;
    }

    arm_swd_dap_invalidate_context();
#if CONFIG_SWD_HW_SPI
    {
        uint16_t full_bytes = (uint16_t)(bit_count >> 3);
        uint16_t start_bit = (uint16_t)(full_bytes << 3);

        if (full_bytes) {
            link_board_swd_spi_write_bytes(data, full_bytes);
        }
        for (bit_index = start_bit; bit_index < bit_count; bit_index++) {
            uint8_t bit_val = (uint8_t)((data[bit_index >> 3] >> (bit_index & 0x07u)) & 0x01u);
            arm_swd_write_bit(bit_val);
        }
    }
#else
    for (bit_index = 0; bit_index < bit_count; bit_index++) {
        uint8_t bit_val = (uint8_t)((data[bit_index >> 3] >> (bit_index & 0x07u)) & 0x01u);
        arm_swd_write_bit(bit_val);
    }
#endif
    arm_swd_dio_release();
}

void target_arm_swd_swd_sequence(uint8_t output, uint16_t bit_count, const uint8_t *out_data, uint8_t *in_data)
{
    uint16_t bit_index;
    uint16_t byte_count;

    if (bit_count == 0) {
        return;
    }

    arm_swd_dap_invalidate_context();
    byte_count = (uint16_t)((bit_count + 7u) >> 3);
    if (!output && (in_data != 0)) {
        uint16_t byte_index;

        for (byte_index = 0; byte_index < byte_count; byte_index++) {
            in_data[byte_index] = 0;
        }
    }

    if (output) {
        if (out_data == 0) {
            return;
        }
        for (bit_index = 0; bit_index < bit_count; bit_index++) {
            uint8_t bit_val = (uint8_t)((out_data[bit_index >> 3] >> (bit_index & 0x07u)) & 0x01u);
            arm_swd_write_bit(bit_val);
        }
    } else {
        if (in_data == 0) {
            return;
        }
        arm_swd_dio_release();
        for (bit_index = 0; bit_index < bit_count; bit_index++) {
            uint8_t bit_val = arm_swd_read_bit();
            if (bit_val) {
                in_data[bit_index >> 3] |= (uint8_t)(1u << (bit_index & 0x07u));
            }
        }
    }
}

uint8_t target_arm_swd_swj_pins(uint8_t pin_out, uint8_t pin_select)
{
    if (pin_select & 0x01u) {
        link_board_swd_clk_set(pin_out & 0x01u);
        if (pin_out & 0x01u) {
            arm_swd_pins |= 0x01u;
        } else {
            arm_swd_pins &= (uint8_t)~0x01u;
        }
    }

    if (pin_select & 0x02u) {
        if (pin_out & 0x02u) {
            arm_swd_dio_drive_high();
            arm_swd_pins |= 0x02u;
        } else {
            arm_swd_dio_drive_low();
            arm_swd_pins &= (uint8_t)~0x02u;
        }
    }

    if (pin_select & 0x80u) {
        arm_swd_dap_invalidate_context();
        link_board_target_nrst_set(pin_out & 0x80u);
        if (pin_out & 0x80u) {
            arm_swd_pins |= 0x80u;
        } else {
            arm_swd_pins &= (uint8_t)~0x80u;
        }
    }

    if (link_board_swd_dio_get()) {
        arm_swd_pins |= 0x02u;
    } else {
        arm_swd_pins &= (uint8_t)~0x02u;
    }

    return arm_swd_pins;
}

/* =========================================================================
 * 5. CMSIS-DAP transfer & fast block burst API
 * ========================================================================= */

link_target_status_t target_arm_swd_dap_transfer(uint8_t request, uint32_t write_data, uint32_t *read_data)
{
    uint8_t addr = (uint8_t)(request & (ARM_SWD_DAP_TRANSFER_A2 | ARM_SWD_DAP_TRANSFER_A3));

    if (arm_swd_ctx.dap_calibration_enabled && !arm_swd_ctx.dap_write_phase_valid) {
        return LINK_TARGET_IO_ERROR;
    }
    if ((request & ARM_SWD_DAP_TRANSFER_RNW) && (read_data == 0)) {
        return LINK_TARGET_BAD_PARAM;
    }

    if (request & ARM_SWD_DAP_TRANSFER_APNDP) {
        if (request & ARM_SWD_DAP_TRANSFER_RNW) {
            return arm_swd_read_ap_reg(addr, read_data);
        }
        return arm_swd_dap_write_ap_with_retry(addr, write_data);
    }

    if (request & ARM_SWD_DAP_TRANSFER_RNW) {
        return arm_swd_read_dp_once(addr, read_data, 0);
    }
    return arm_swd_dap_write_dp_with_retry(addr, write_data);
}

static link_target_status_t arm_swd_block_write_ap_wait(uint8_t addr, uint32_t value, uint16_t wait_retry)
{
    uint32_t retry;
    link_target_status_t status = LINK_TARGET_IO_ERROR;

    for (retry = 0; retry <= wait_retry; retry++) {
        status = arm_swd_write_ap_once(addr, value, 0);
        if (status != LINK_TARGET_WAIT) {
            break;
        }
    }
    return status;
}

static link_target_status_t arm_swd_block_read_dp_wait(uint8_t addr, uint32_t *value, uint16_t wait_retry)
{
    uint32_t retry;
    link_target_status_t status = LINK_TARGET_IO_ERROR;

    for (retry = 0; retry <= wait_retry; retry++) {
        status = arm_swd_read_dp_once(addr, value, 0);
        if (status != LINK_TARGET_WAIT) {
            break;
        }
    }
    return status;
}

static link_target_status_t arm_swd_block_read_ap_wait(uint32_t *value, uint16_t wait_retry)
{
    uint32_t retry;
    link_target_status_t status = LINK_TARGET_IO_ERROR;

    for (retry = 0; retry <= wait_retry; retry++) {
        status = arm_swd_read_ap_once(ARM_SWD_AP_DRW, value, 0);
        if (status != LINK_TARGET_WAIT) {
            break;
        }
    }
    arm_swd_capture_ap_post_diag(ARM_SWD_AP_DRW);
    return status;
}

static uint8_t arm_swd_fast_burst_enabled(void)
{
#if CONFIG_SWD_HW_SPI
    return ((arm_swd_half_cycle_delay_us == LINK_SWD_PAD_5MHZ) ||
            (arm_swd_half_cycle_delay_us == LINK_SWD_PAD_2MHZ)) &&
           (arm_swd_sample_mode == ARM_SWD_SAMPLE_EARLY);
#else
    return (arm_swd_half_cycle_delay_us == LINK_SWD_PAD_5MHZ) &&
           (arm_swd_sample_mode == ARM_SWD_SAMPLE_EARLY);
#endif
}

link_target_status_t target_arm_swd_dap_write_block(uint8_t request,
                                                    const uint8_t *data,
                                                    uint16_t word_count,
                                                    uint16_t wait_retry,
                                                    uint16_t *done)
{
    const uint32_t sram_base = 0x20000000u;
    const uint32_t sram_end = 0x20040000u; /* Common STM32F1/F3/F4 SRAM window (up to 256KiB). */
    uint32_t addr = arm_swd_ctx.mem_ap_tar;
    uint32_t last_value = 0;
    uint32_t detail = addr;
    uint8_t stage = ARM_SWD_MEM_STAGE_TAR;
    link_target_status_t status;

    if ((data == 0) || (done == 0)) {
        return LINK_TARGET_BAD_PARAM;
    }
    *done = 0;

    if ((request != 0x0Du) || (word_count < 2u) ||
        !arm_swd_ctx.dap_write_phase_valid || !arm_swd_ctx.dap_power_ready ||
        !arm_swd_ctx.dap_select_valid || !arm_swd_ctx.dap_csw_valid ||
        (arm_swd_ctx.dp_select != 0u) ||
        ((arm_swd_ctx.mem_ap_csw & (ARM_SWD_AP_CSW_ADDRINC_MASK | ARM_SWD_AP_CSW_SIZE_MASK)) !=
         (ARM_SWD_AP_CSW_ADDRINC_SINGLE | ARM_SWD_AP_CSW_SIZE_32)) ||
        ((addr & 3u) != 0u) || (addr < sram_base) || (addr >= sram_end) ||
        ((uint32_t)word_count * 4u > sram_end - addr)) {
        return LINK_TARGET_NOT_IMPLEMENTED;
    }

    while (*done < word_count) {
        uint32_t segment_words = (1024u - (addr & 1023u)) / 4u;
        uint32_t remaining = (uint32_t)word_count - *done;
        uint32_t i;
        uint32_t rdbuff_val = 0;

        if (segment_words > remaining) {
            segment_words = remaining;
        }
        if (!arm_swd_ctx.dap_tar_valid || ((addr & 1023u) == 0u)) {
            stage = ARM_SWD_MEM_STAGE_TAR;
            detail = addr;
            status = arm_swd_block_write_ap_wait(ARM_SWD_AP_TAR, addr, wait_retry);
            if (status != LINK_TARGET_OK) {
                goto failed;
            }
            arm_swd_ctx.dap_tar_valid = 1;
        }

        if (arm_swd_fast_burst_enabled()) {
            uint8_t trn = arm_swd_ctx.turnaround_cycles;
            uint8_t wtrn = arm_swd_ctx.dap_write_phase;

            for (i = 0; i < segment_words; i++) {
                uint32_t offset = (uint32_t)*done * 4u;
                uint32_t retry;
                uint8_t ack = 0;

                last_value = ((uint32_t)data[offset]) |
                             ((uint32_t)data[offset + 1u] << 8) |
                             ((uint32_t)data[offset + 2u] << 16) |
                             ((uint32_t)data[offset + 3u] << 24);
                for (retry = 0; retry <= wait_retry; retry++) {
                    ack = link_board_swd_fast_ap_write(0xBBu, last_value, trn, wtrn);
                    if (ack != ARM_SWD_ACK_WAIT) {
                        break;
                    }
                    LINK_PERF_INC(ack_wait);
                }
                if (ack != ARM_SWD_ACK_OK) {
                    stage = ARM_SWD_MEM_STAGE_DRW;
                    detail = addr;
                    status = arm_swd_ack_to_status(ack);
                    link_perf_note_swd(1, 0, ack, status == LINK_TARGET_IO_ERROR);
                    arm_swd_set_transfer_diag(1, 0, ARM_SWD_AP_DRW, ack, status, last_value);
                    goto failed;
                }
                (*done)++;
                addr += 4u;
                arm_swd_ctx.mem_ap_tar = addr;
            }
            link_perf_counters.ap_write_attempts += segment_words;
            /* Clock idle cycles before draining RDBUFF so the final posted AP write
             * settles cleanly across the target AHB-AP synchronizer on fast links. */
            arm_swd_idle_low_cycles(8);
            arm_swd_dio_release();
            stage = ARM_SWD_MEM_STAGE_RDBUFF;
            detail = addr;
            status = arm_swd_block_read_dp_wait(ARM_SWD_DP_RDBUFF, &rdbuff_val, wait_retry);
            if (status != LINK_TARGET_OK) {
                goto failed;
            }
        } else {
            for (i = 0; i < segment_words; i++) {
                uint32_t offset = (uint32_t)*done * 4u;

                last_value = ((uint32_t)data[offset]) |
                             ((uint32_t)data[offset + 1u] << 8) |
                             ((uint32_t)data[offset + 2u] << 16) |
                             ((uint32_t)data[offset + 3u] << 24);
                stage = ARM_SWD_MEM_STAGE_DRW;
                detail = addr;
                status = arm_swd_block_write_ap_wait(ARM_SWD_AP_DRW, last_value, wait_retry);
                if (status != LINK_TARGET_OK) {
                    goto failed;
                }
                (*done)++;
                addr += 4u;
                arm_swd_ctx.mem_ap_tar = addr;
            }
            stage = ARM_SWD_MEM_STAGE_RDBUFF;
            detail = addr;
            status = arm_swd_block_read_dp_wait(ARM_SWD_DP_RDBUFF, &rdbuff_val, wait_retry);
            if (status != LINK_TARGET_OK) {
                goto failed;
            }
        }
    }
    arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_NONE, last_value);
    return LINK_TARGET_OK;

failed:
    arm_swd_dap_invalidate_context();
    arm_swd_set_mem_diag(stage, detail);
    return status;
}

link_target_status_t target_arm_swd_dap_read_block(uint8_t request,
                                                   uint8_t *data,
                                                   uint16_t word_count,
                                                   uint16_t wait_retry,
                                                   uint16_t *done)
{
    uint32_t addr = arm_swd_ctx.mem_ap_tar;
    uint32_t region_end = 0;
    uint32_t detail = addr;
    uint8_t stage = ARM_SWD_MEM_STAGE_TAR;
    link_target_status_t status;

    if ((data == 0) || (done == 0)) {
        return LINK_TARGET_BAD_PARAM;
    }
    *done = 0;
    if ((addr >= 0x20000000u) && (addr < 0x20040000u)) {
        region_end = 0x20040000u;
    } else if ((addr >= 0x08000000u) && (addr < 0x08200000u)) {
        region_end = 0x08200000u;
    }
    if ((request != 0x0Fu) || (word_count < 2u) ||
        !arm_swd_ctx.dap_write_phase_valid || !arm_swd_ctx.dap_power_ready ||
        !arm_swd_ctx.dap_select_valid || !arm_swd_ctx.dap_csw_valid ||
        arm_swd_cached_rdbuff_valid || (arm_swd_ctx.dp_select != 0u) ||
        ((arm_swd_ctx.mem_ap_csw & (ARM_SWD_AP_CSW_ADDRINC_MASK | ARM_SWD_AP_CSW_SIZE_MASK)) !=
         (ARM_SWD_AP_CSW_ADDRINC_SINGLE | ARM_SWD_AP_CSW_SIZE_32)) ||
        ((addr & 3u) != 0u) || (region_end == 0u) ||
        ((uint32_t)word_count * 4u > region_end - addr)) {
        return LINK_TARGET_NOT_IMPLEMENTED;
    }

    while (*done < word_count) {
        uint32_t segment_words = (1024u - (addr & 1023u)) / 4u;
        uint32_t remaining = (uint32_t)word_count - *done;
        uint32_t i;
        uint32_t value = 0;

        if (segment_words > remaining) {
            segment_words = remaining;
        }
        if (!arm_swd_ctx.dap_tar_valid || ((addr & 1023u) == 0u)) {
            stage = ARM_SWD_MEM_STAGE_TAR;
            detail = addr;
            status = arm_swd_block_write_ap_wait(ARM_SWD_AP_TAR, addr, wait_retry);
            if (status != LINK_TARGET_OK) {
                goto failed;
            }
            arm_swd_ctx.dap_tar_valid = 1;
        }

        if (arm_swd_fast_burst_enabled()) {
            uint8_t trn = arm_swd_ctx.turnaround_cycles;

            for (i = 0; i < segment_words; i++) {
                uint32_t retry;
                uint8_t ack = 0;

                arm_swd_last_ap_read_tar = addr;
                for (retry = 0; retry <= wait_retry; retry++) {
                    ack = link_board_swd_fast_ap_read(0x9Fu, &value, trn);
                    if (ack != ARM_SWD_ACK_WAIT) {
                        break;
                    }
                    LINK_PERF_INC(ack_wait);
                }
                if (ack != ARM_SWD_ACK_OK) {
                    stage = ARM_SWD_MEM_STAGE_DRW;
                    detail = addr;
                    status = (ack == 0xFEu) ? LINK_TARGET_PARITY : arm_swd_ack_to_status(ack);
                    link_perf_note_swd(1, 1, ack, (status == LINK_TARGET_IO_ERROR) || (status == LINK_TARGET_PARITY));
                    arm_swd_set_transfer_diag(1, 1, ARM_SWD_AP_DRW, ack, status, 0);
                    goto failed;
                }
                addr += 4u;
                arm_swd_ctx.mem_ap_tar = addr;
                if (i != 0u) {
                    uint32_t offset = (uint32_t)*done * 4u;
                    data[offset] = (uint8_t)value;
                    data[offset + 1u] = (uint8_t)(value >> 8);
                    data[offset + 2u] = (uint8_t)(value >> 16);
                    data[offset + 3u] = (uint8_t)(value >> 24);
                    (*done)++;
                }
            }
            link_perf_counters.ap_read_attempts += segment_words;
            {
                uint32_t retry;
                uint8_t ack = 0;

                for (retry = 0; retry <= wait_retry; retry++) {
                    ack = link_board_swd_fast_ap_read(0xBDu, &value, trn);
                    if (ack != ARM_SWD_ACK_WAIT) {
                        break;
                    }
                    LINK_PERF_INC(ack_wait);
                }
                arm_swd_idle_low_cycles(8);
                arm_swd_dio_release();
                if (ack != ARM_SWD_ACK_OK) {
                    stage = ARM_SWD_MEM_STAGE_RDBUFF;
                    detail = arm_swd_last_ap_read_tar;
                    status = (ack == 0xFEu) ? LINK_TARGET_PARITY : arm_swd_ack_to_status(ack);
                    link_perf_note_swd(0, 1, ack, (status == LINK_TARGET_IO_ERROR) || (status == LINK_TARGET_PARITY));
                    arm_swd_set_transfer_diag(0, 1, ARM_SWD_DP_RDBUFF, ack, status, 0);
                    goto failed;
                }
                link_perf_counters.dp_read_attempts++;
            }
        } else {
            for (i = 0; i < segment_words; i++) {
                stage = ARM_SWD_MEM_STAGE_DRW;
                detail = addr;
                arm_swd_last_ap_read_tar = addr;
                status = arm_swd_block_read_ap_wait(&value, wait_retry);
                if (status != LINK_TARGET_OK) {
                    goto failed;
                }
                addr += 4u;
                arm_swd_ctx.mem_ap_tar = addr;
                if (i != 0u) {
                    uint32_t offset = (uint32_t)*done * 4u;
                    data[offset] = (uint8_t)value;
                    data[offset + 1u] = (uint8_t)(value >> 8);
                    data[offset + 2u] = (uint8_t)(value >> 16);
                    data[offset + 3u] = (uint8_t)(value >> 24);
                    (*done)++;
                }
            }
            stage = ARM_SWD_MEM_STAGE_RDBUFF;
            detail = arm_swd_last_ap_read_tar;
            status = arm_swd_block_read_dp_wait(ARM_SWD_DP_RDBUFF, &value, wait_retry);
            if (status != LINK_TARGET_OK) {
                goto failed;
            }
        }

        {
            uint32_t offset = (uint32_t)*done * 4u;
            data[offset] = (uint8_t)value;
            data[offset + 1u] = (uint8_t)(value >> 8);
            data[offset + 2u] = (uint8_t)(value >> 16);
            data[offset + 3u] = (uint8_t)(value >> 24);
            (*done)++;
        }
    }
    arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_NONE, arm_swd_last_ap_read_tar);
    return LINK_TARGET_OK;

failed:
    arm_swd_dap_invalidate_context();
    arm_swd_set_mem_diag(stage, detail);
    return status;
}

static uint8_t arm_swd_try_cached_csw_read(uint8_t ap_addr, uint32_t *value)
{
    if ((arm_swd_ctx.dp_select & ARM_SWD_DP_SELECT_APBANKSEL_MASK) != ARM_SWD_MEM_AP_BANK0) {
        return 0;
    }
    if ((ap_addr == ARM_SWD_AP_CSW) &&
        ((arm_swd_ctx.mem_ap_csw & (ARM_SWD_AP_CSW_ADDRINC_MASK | ARM_SWD_AP_CSW_SIZE_MASK)) !=
         (ARM_SWD_AP_CSW_ADDRINC_SINGLE | ARM_SWD_AP_CSW_SIZE_32))) {
        *value = arm_swd_ctx.mem_ap_csw;
        return 1;
    }
    return 0;
}

link_target_status_t target_arm_swd_dap_ap_read_post(uint8_t addr, uint32_t *posted_data)
{
    uint8_t ap_addr = (uint8_t)(addr & (ARM_SWD_DAP_TRANSFER_A2 | ARM_SWD_DAP_TRANSFER_A3));
    uint8_t had_cached = arm_swd_cached_rdbuff_valid;
    uint32_t prev_cached_data = arm_swd_cached_rdbuff_data;
    uint8_t current_is_cached;
    uint8_t real_mem32_drw_read;
    uint32_t current_cached_data = 0;
    link_target_status_t status;

    if (arm_swd_ctx.dap_calibration_enabled && !arm_swd_ctx.dap_write_phase_valid) {
        return LINK_TARGET_IO_ERROR;
    }

    if (arm_swd_dap_is_bank1_word()) {
        status = arm_swd_dap_bank1_read32(ap_addr, &current_cached_data);
        if (status != LINK_TARGET_OK) {
            return status;
        }
        current_is_cached = 1;
    } else {
        current_is_cached = arm_swd_try_cached_csw_read(ap_addr, &current_cached_data);
    }

    real_mem32_drw_read = (((arm_swd_ctx.dp_select & ARM_SWD_DP_SELECT_APBANKSEL_MASK) == ARM_SWD_MEM_AP_BANK0) &&
                           (ap_addr == ARM_SWD_AP_DRW) &&
                           ((arm_swd_ctx.mem_ap_csw & ARM_SWD_AP_CSW_SIZE_MASK) == ARM_SWD_AP_CSW_SIZE_32) &&
                           ((arm_swd_ctx.mem_ap_csw & ARM_SWD_AP_CSW_ADDRINC_MASK) == ARM_SWD_AP_CSW_ADDRINC_SINGLE));

    if (had_cached && (posted_data != 0)) {
        *posted_data = prev_cached_data;
    } else if (posted_data != 0) {
        status = arm_swd_read_dp_once(ARM_SWD_DP_RDBUFF, posted_data, 0);
        if (status != LINK_TARGET_OK) {
            arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_RDBUFF, ARM_SWD_DP_RDBUFF);
            if (current_is_cached) {
                arm_swd_cached_rdbuff_valid = 0;
            }
            return status;
        }
    }

    if (current_is_cached) {
        arm_swd_cached_rdbuff_data = current_cached_data;
        if (((arm_swd_ctx.dp_select & ARM_SWD_DP_SELECT_APBANKSEL_MASK) == ARM_SWD_MEM_AP_BANK0) &&
            (ap_addr == ARM_SWD_AP_DRW)) {
            arm_swd_ctx.mem_ap_tar += 4u;
        }
        arm_swd_cached_rdbuff_valid = 1;
        arm_swd_set_transfer_diag(1, 1, ap_addr, ARM_SWD_ACK_OK, LINK_TARGET_OK, current_cached_data);
        return LINK_TARGET_OK;
    }

    arm_swd_cached_rdbuff_valid = 0;
    if (real_mem32_drw_read) {
        uint32_t read_tar = arm_swd_ctx.mem_ap_tar;
        link_target_status_t prep_status;

        (void)arm_swd_dap_write_dp_with_retry(0x00, ARM_SWD_DP_ABORT_CLR_STKCMP);
        arm_swd_idle_low_cycles(ARM_SWD_POST_ABORT_IDLE_CYCLES);
        prep_status = arm_swd_dap_write_ap_with_retry(ARM_SWD_AP_TAR, read_tar);
        if (prep_status != LINK_TARGET_OK) {
            arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_TAR, read_tar);
            return prep_status;
        }
        arm_swd_last_ap_read_tar = arm_swd_ctx.mem_ap_tar;
    }

    status = arm_swd_read_ap_once(ap_addr, &arm_swd_last_dp_data, 0);
    arm_swd_capture_ap_post_diag(ap_addr);
    if (status != LINK_TARGET_OK) {
        uint8_t stage = ARM_SWD_MEM_STAGE_DRW;
        if (ap_addr == ARM_SWD_AP_CSW) {
            stage = ARM_SWD_MEM_STAGE_CSW;
        } else if (ap_addr == ARM_SWD_AP_TAR) {
            stage = ARM_SWD_MEM_STAGE_TAR;
        }
        arm_swd_set_mem_diag(stage, ap_addr);
    } else if (real_mem32_drw_read) {
        arm_swd_ctx.mem_ap_tar += 4u;
    }
    return status;
}

link_target_status_t target_arm_swd_dap_read_rdbuff(uint32_t *read_data)
{
    link_target_status_t status;
    uint8_t retry_mem_read = 0;
    uint32_t retry_tar = arm_swd_last_ap_read_tar;

    if (read_data == 0) {
        return LINK_TARGET_BAD_PARAM;
    }
    if (arm_swd_ctx.dap_calibration_enabled && !arm_swd_ctx.dap_write_phase_valid) {
        return LINK_TARGET_IO_ERROR;
    }
    if (arm_swd_cached_rdbuff_valid) {
        arm_swd_cached_rdbuff_valid = 0;
        *read_data = arm_swd_cached_rdbuff_data;
        arm_swd_set_transfer_diag(0, 1, ARM_SWD_DP_RDBUFF, ARM_SWD_ACK_OK, LINK_TARGET_OK, *read_data);
        return LINK_TARGET_OK;
    }

    status = arm_swd_read_dp_once(ARM_SWD_DP_RDBUFF, read_data, 0);
    if ((status != LINK_TARGET_OK) &&
        ((arm_swd_ctx.dp_select & ARM_SWD_DP_SELECT_APBANKSEL_MASK) == ARM_SWD_MEM_AP_BANK0) &&
        ((arm_swd_ctx.mem_ap_csw & ARM_SWD_AP_CSW_SIZE_MASK) == ARM_SWD_AP_CSW_SIZE_32)) {
        LINK_PERF_INC(rdbuff_recoveries);
        (void)arm_swd_dap_write_dp_with_retry(0x00, ARM_SWD_DP_ABORT_CLR_STKCMP);
        arm_swd_idle_low_cycles(ARM_SWD_POST_ABORT_IDLE_CYCLES);
        if (arm_swd_dap_write_ap_with_retry(ARM_SWD_AP_TAR, retry_tar) == LINK_TARGET_OK) {
            uint32_t posted = 0;

            arm_swd_ctx.mem_ap_tar = retry_tar;
            status = arm_swd_read_ap_once(ARM_SWD_AP_DRW, &posted, 0);
            arm_swd_capture_ap_post_diag(ARM_SWD_AP_DRW);
            if (status == LINK_TARGET_OK) {
                status = arm_swd_read_dp_once(ARM_SWD_DP_RDBUFF, read_data, 0);
                retry_mem_read = 1;
            }
        }
    }
    if (status != LINK_TARGET_OK) {
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_RDBUFF, ARM_SWD_DP_RDBUFF);
    } else if (retry_mem_read) {
        arm_swd_set_mem_diag(ARM_SWD_MEM_STAGE_NONE, *read_data);
    }
    return status;
}

void target_arm_swd_get_debug_diag(target_arm_swd_debug_diag_t *diag)
{
    if (diag == 0) {
        return;
    }

    diag->mem_stage = arm_swd_last_mem_stage;
    diag->ack_window = arm_swd_last_ack_window;
    diag->turnaround = arm_swd_ctx.turnaround_cycles;
    diag->write_turnaround = arm_swd_ctx.write_data_turnaround_cycles;
    diag->dp_port = arm_swd_last_dp_port;
    diag->dp_rnw = arm_swd_last_dp_rnw;
    diag->dp_addr = arm_swd_last_dp_addr;
    diag->dp_status = arm_swd_last_dp_status;
    diag->dp_ack = arm_swd_last_dp_ack;
    diag->dp_request = arm_swd_last_dp_request;
    diag->mem_detail = arm_swd_last_mem_detail;
    diag->dp_select = arm_swd_ctx.dp_select;
    diag->mem_ap_tar = arm_swd_ctx.mem_ap_tar;
    diag->mem_ap_csw = arm_swd_ctx.mem_ap_csw;
    diag->dp_data = arm_swd_last_dp_data;
    diag->ap_post_addr = arm_swd_last_ap_post_addr;
    diag->ap_post_status = arm_swd_last_ap_post_status;
    diag->ap_post_ack = arm_swd_last_ap_post_ack;
    diag->ap_post_request = arm_swd_last_ap_post_request;
    diag->ap_post_data = arm_swd_last_ap_post_data;
}
