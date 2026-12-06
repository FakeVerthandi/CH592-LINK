#include <string.h>

#include "link_ble.h"
#include "link_ble_programmer.h"
#include "link_codec.h"
#include "link_config.h"
#include "link_session.h"
#include "link_target_db.h"
#include "link_target_loader.h"
#include "link_target_loader_layout.h"
#include "target_arm_swd.h"

#define DHCSR          0xe000edf0u
#define DEMCR          0xe000edfcu
#define AIRCR          0xe000ed0cu
#define DBGMCU_ID      0xe0042000u

#define F1_FLASH_SR    0x4002200cu
#define F1_FLASH_CR    0x40022010u
#define F1_FLASH_BSY   1u
#define F1_FLASH_LOCK  0x80u

#define F4_FLASH_SR    0x40023c0cu
#define F4_FLASH_CR    0x40023c10u
#define F4_FLASH_BSY   (1u << 16)
#define F4_FLASH_LOCK  (1u << 31)

enum {
    CMD_INFO = 1,
    CMD_ATTACH,
    CMD_ERASE,
    CMD_WRITE,
    CMD_READ,
    CMD_RUN,
    CMD_RELEASE,
    CMD_ABORT,
    CMD_DIAG,
    CMD_CAPS = 12,
    CMD_PAGE_CRC,
    CMD_WRITE_PROFILE,
    CMD_STREAM_START = 16,
    CMD_STREAM_COMMIT = 17,
    CMD_STREAM_END = 18
};

#define CAP_PAGE_CRC      1u
#define CAP_MULTI_TARGET  2u
#define CAP_LOADER_ERASE  4u
#define CAP_STREAM_WRITE  8u

#define STREAM_SLOT_CAP   504u

enum {
    STREAM_ERR_NONE = 0,
    STREAM_ERR_INACTIVE = 1,
    STREAM_ERR_BUSY = 2,
    STREAM_ERR_BLOCK_ID = 3,
    STREAM_ERR_OFFSET = 4,
    STREAM_ERR_LEN = 5,
    STREAM_ERR_CRC = 6,
    STREAM_ERR_SWD = 7
};

enum {
    RES_OK = 0,
    RES_PARAM,
    RES_BUSY,
    RES_DETACHED,
    RES_TARGET,
    RES_SWD,
    RES_FLASH,
    RES_TIMEOUT,
    RES_ABORTED,
    RES_STREAM_RETRY
};

typedef enum {
    ST_IDLE,
    ST_ATTACH,
    ST_HALT,
    ST_HALT_POLL,
    ST_DEVICE,
    ST_SIZE,
    ST_CHECK_CLOCK_PROFILE,
    ST_READ,
    ST_LOADER,
    ST_LOADER_STOP,
    ST_CLEAN_POLL,
    ST_CLEAN_LOCK,
    ST_CLEAN_VERIFY,
    ST_RUN_DEMCR_READ,
    ST_RUN_DEMCR_WRITE,
    ST_RUN_RESET,
    ST_RUN_WAIT,
    ST_RUN_RESUME,
    ST_CANCEL_DRAIN
} programmer_state_t;

typedef struct {
    uint16_t off;
    uint16_t len;
    uint8_t data[STREAM_SLOT_CAP];
} stream_slot_t;

static struct {
    programmer_state_t state;
    uint8_t cmd, ready, attached, valid_target, detach_after, suppress;
    uint8_t status, large_notify_req;
    uint16_t count, offset, response_len;
    uint32_t address, deadline, detail, dpid, device, demcr;
    const link_target_chip_desc_t *pending_desc;
    link_target_active_t target;
    /* A WRITE owns data until completion/cleanup; streaming owns stream_q only
     * while ST_IDLE && !ready. Only then does finish() construct its response. */
    union {
        uint8_t data[256];
        uint8_t response[262];
        stream_slot_t stream_slot;
    } buffer;
} p;

static struct {
    uint32_t crc;
    uint32_t expected_crc;
    uint32_t blocks;
    uint32_t t_block_start_ms;
    uint32_t t_loader_start_ms;
    uint32_t t_air_ms;
    uint32_t t_swd_ms;
    uint32_t t_loader_ms;
    uint16_t max_block;
    uint16_t rx_off;
    uint16_t retries;
    uint16_t drops;
    uint8_t active;
    uint8_t block_id;
    uint8_t q_count;
    uint8_t err;
    uint8_t last_err;
} stream;

static volatile uint8_t disconnect_pending;
/* Frozen before detach/cleanup overwrites live SWD diagnostics. Pure RAM. */
static uint8_t failure_diag[36];

/* =========================================================================
 * 1. CRC32 & Stream Receive Buffer Helpers
 * ========================================================================= */

static const uint32_t crc32_nib[16] = {
    0x00000000u, 0x1db71064u, 0x3b6e20c8u, 0x26d930acu,
    0x76dc4190u, 0x6b6b51f4u, 0x4db26158u, 0x5005713cu,
    0xedb88320u, 0xf00f9344u, 0xd6d6a3e8u, 0xcb61b38cu,
    0x9b64c2b0u, 0x86d3d2d4u, 0xa00ae278u, 0xbdbdf21cu
};

static uint32_t stream_crc32_step(uint32_t c, const uint8_t *data, uint16_t n)
{
    while (n--) {
        c ^= *data++;
        c = (c >> 4) ^ crc32_nib[c & 0xfu];
        c = (c >> 4) ^ crc32_nib[c & 0xfu];
    }
    return c;
}

static void stream_reset_block(void)
{
    stream.crc = 0xffffffffu;
    stream.rx_off = 0;
    stream.q_count = 0;
    stream.err = STREAM_ERR_NONE;
}

static void stream_stop(void)
{
    stream.active = 0;
    stream_reset_block();
}

static void deadline(uint32_t ms)
{
    p.deadline = link_ble_now_ms() + ms;
}

static uint8_t expired(void)
{
    return (int32_t)(link_ble_now_ms() - p.deadline) >= 0;
}

static uint8_t target_is_f4(void)
{
    return p.target.desc && p.target.desc->family == LINK_FAMILY_STM32F4;
}

/* =========================================================================
 * 2. Diagnostics, Cleanup & Error Handling
 * ========================================================================= */

static void fill_attach_response(void)
{
    uint16_t erase_unit = (p.target.desc->erase_model == LINK_ERASE_UNIFORM_PAGE)
                          ? p.target.desc->page_bytes : 0u;

    link_put_u32(p.buffer.response + 6, p.dpid);
    link_put_u32(p.buffer.response + 10, p.device);
    p.buffer.response[14] = p.target.desc->family;
    p.buffer.response[15] = p.target.desc->erase_model;
    p.buffer.response[16] = p.target.sector_count;
    p.buffer.response[17] = 0u;
    link_put_u32(p.buffer.response + 18, p.target.flash_base);
    link_put_u16(p.buffer.response + 22, p.target.flash_kb);
    link_put_u16(p.buffer.response + 24, p.target.sram_kb);
    link_put_u16(p.buffer.response + 26, erase_unit);
    p.response_len = 28;
}

static void capture_failure(link_target_status_t status)
{
    target_arm_swd_debug_diag_t wire;
    target_arm_swd_ble_attach_diag_t attach;

    target_arm_swd_get_debug_diag(&wire);
    target_arm_swd_ble_get_attach_diag(&attach);
    failure_diag[0] = 1;
    failure_diag[1] = (uint8_t)p.state;
    failure_diag[2] = attach.step;
    failure_diag[3] = (uint8_t)(status == LINK_TARGET_OK ? wire.dp_status : status);
    failure_diag[4] = wire.dp_ack;
    failure_diag[5] = wire.dp_port;
    failure_diag[6] = wire.dp_rnw;
    failure_diag[7] = wire.dp_addr;
    failure_diag[8] = wire.turnaround;
    failure_diag[9] = wire.write_turnaround;
    failure_diag[10] = wire.mem_stage;
    failure_diag[11] = 1;
    link_put_u32(failure_diag + 12, p.detail);
    link_put_u32(failure_diag + 16, attach.idcode);
    link_put_u32(failure_diag + 20, attach.ctrl_stat);
    link_put_u32(failure_diag + 24, attach.csw);
    link_put_u32(failure_diag + 28, wire.dp_data);
    link_put_u32(failure_diag + 32, wire.mem_detail);
}

static void detach(void)
{
    stream_stop();
    link_target_loader_reset();
    target_arm_swd_ble_attach_cancel();
    target_arm_swd_ble_mem_reset();
    target_arm_swd_ble_set_flash_bounds(LINK_TARGET_FLASH_BASE, 65536u);
    target_arm_swd_set_clock(250000u);
    target_arm_swd_disconnect();
    link_session_release(LINK_OWNER_BLE);
    p.attached = p.valid_target = 0;
    p.pending_desc = 0;
    memset(&p.target, 0, sizeof(p.target));
}

static void stream_drain_one(void)
{
    stream_slot_t *slot;
    link_target_status_t s;
    uint32_t t0;

    if (!stream.q_count) {
        return;
    }
    slot = &p.buffer.stream_slot;
    stream.q_count = 0;

    if (stream.err != STREAM_ERR_NONE) {
        return;
    }
    t0 = link_ble_now_ms();
    s = target_arm_swd_ble_write_sram_drain(TARGET_LOADER_DATA + slot->off, slot->data, slot->len);
    stream.t_swd_ms += link_ble_now_ms() - t0;
    if (s != LINK_TARGET_OK) {
        stream.err = STREAM_ERR_SWD;
        stream.last_err = STREAM_ERR_SWD;
        capture_failure(s);
    }
}

static void stream_drain_all(void)
{
    if (stream.q_count) {
        stream_drain_one();
    }
}

void link_ble_programmer_stream_rx(uint8_t block_id, uint8_t flags, uint16_t offset,
                                   const uint8_t *data, uint16_t len)
{
    stream_slot_t *slot;

    (void)flags;
    if (!stream.active || !p.attached || link_session_owner() != LINK_OWNER_BLE) {
        stream.drops++;
        stream.last_err = STREAM_ERR_INACTIVE;
        return;
    }
    if (p.state != ST_IDLE || p.ready || disconnect_pending) {
        stream.drops++;
        if (stream.err == STREAM_ERR_NONE) {
            stream.err = STREAM_ERR_BUSY;
            stream.last_err = STREAM_ERR_BUSY;
        }
        return;
    }
    if (stream.err != STREAM_ERR_NONE) {
        stream.drops++;
        return;
    }
    if (block_id != stream.block_id) {
        stream.drops++;
        stream.err = STREAM_ERR_BLOCK_ID;
        stream.last_err = STREAM_ERR_BLOCK_ID;
        return;
    }
    if (!data || !len || len > STREAM_SLOT_CAP || (offset & 3u) ||
        offset != stream.rx_off || (uint32_t)offset + len > stream.max_block) {
        stream.drops++;
        stream.err = (offset != stream.rx_off) ? STREAM_ERR_OFFSET : STREAM_ERR_LEN;
        stream.last_err = stream.err;
        return;
    }

    if (stream.rx_off == 0u) {
        stream.t_block_start_ms = link_ble_now_ms();
    }
    if (stream.q_count) {
        stream_drain_one();
        if (stream.err != STREAM_ERR_NONE) {
            stream.drops++;
            return;
        }
    }

    slot = &p.buffer.stream_slot;
    slot->off = offset;
    slot->len = len;
    memcpy(slot->data, data, len);
    stream.q_count = 1u;
    stream.rx_off = (uint16_t)(stream.rx_off + len);
    stream.crc = stream_crc32_step(stream.crc, data, len);
}

void link_ble_programmer_get_stream_stats(uint32_t *blocks, uint16_t *retries,
                                          uint16_t *drops, uint8_t *last_err)
{
    if (blocks)   *blocks = stream.blocks;
    if (retries)  *retries = stream.retries;
    if (drops)    *drops = stream.drops;
    if (last_err) *last_err = stream.last_err;
}

static void finish(void)
{
    if (p.detach_after && link_session_owner() == LINK_OWNER_BLE) {
        detach();
    }
    p.buffer.response[0] = (uint8_t)(p.cmd | 0x80u);
    p.buffer.response[1] = p.status;
    link_put_u32(p.buffer.response + 2, p.detail);
    if (p.status != RES_OK) {
        p.response_len = 6;
    }
    p.ready = !p.suppress;
    p.state = ST_IDLE;
}

/* Preserve the first failure. Cleanup never turns a failure into success. */
static void record_error(uint8_t status, uint32_t detail)
{
    if (p.status == RES_OK) {
        p.status = status;
        p.detail = detail;
        capture_failure(LINK_TARGET_OK);
    }
}

static void cleanup(uint8_t detach_after)
{
    p.detach_after = detach_after;
    if (p.valid_target && link_session_owner() == LINK_OWNER_BLE) {
        deadline(target_is_f4() ? 5000u : 500u);
        p.state = ST_CLEAN_POLL;
    } else {
        finish();
    }
}

static void fail(uint8_t status, uint32_t detail)
{
    record_error(status, detail);
    p.response_len = 6;
    if (p.state == ST_LOADER) {
        if (link_target_loader_stop()) {
            p.state = ST_LOADER_STOP;
        } else {
            p.detach_after = 1;
            finish();
        }
        return;
    }
    if (p.state == ST_READ) {
        p.detach_after = 1;
        finish();
    } else {
        cleanup(1);
    }
}

static uint8_t swd_ok(link_target_status_t s, uint32_t addr)
{
    if (s == LINK_TARGET_OK) {
        return 1;
    }
    if (s == LINK_SWD_PENDING) {
        return 0;
    }
    if (s == LINK_SWD_TIMEOUT) {
        fail(RES_TIMEOUT, addr);
        return 0;
    }
    if (p.status == RES_OK) {
        p.status = RES_SWD;
        p.detail = addr;
        capture_failure(s);
    }
    fail(RES_SWD, addr);
    return 0;
}

static uint8_t reject_param(void)
{
    p.status = RES_PARAM;
    finish();
    return 1;
}

/* =========================================================================
 * 3. Lifecycle & Command Dispatch
 * ========================================================================= */

void link_ble_programmer_init(void)
{
    memset(&p, 0, sizeof(p));
    memset(&stream, 0, sizeof(stream));
    stream.crc = 0xffffffffu;
    disconnect_pending = 0;
    target_arm_swd_ble_mem_reset();
    target_arm_swd_ble_set_flash_bounds(LINK_TARGET_FLASH_BASE, 65536u);
    link_target_loader_reset();
    memset(failure_diag, 0, sizeof(failure_diag));
}

void link_ble_programmer_disconnect(void)
{
    disconnect_pending = 1;
}

uint8_t link_ble_programmer_start(const uint8_t *body, uint16_t len)
{
    uint8_t cmd;

    if (p.state != ST_IDLE || p.ready || disconnect_pending) {
        return 0;
    }

    p.cmd = (body && len) ? body[0] : 0u;
    p.status = RES_OK;
    p.detail = 0;
    p.suppress = 0;
    p.detach_after = 0;
    p.response_len = 6;
    p.offset = 0;
    cmd = p.cmd;

    if (!body || !len || cmd < CMD_INFO ||
        (cmd > CMD_DIAG && cmd != CMD_CAPS && cmd != CMD_PAGE_CRC &&
         cmd != CMD_WRITE_PROFILE && cmd != CMD_STREAM_START &&
         cmd != CMD_STREAM_COMMIT && cmd != CMD_STREAM_END)) {
        return reject_param();
    }
    if ((cmd != CMD_ERASE && cmd != CMD_WRITE && cmd != CMD_READ &&
         cmd != CMD_PAGE_CRC && cmd != CMD_WRITE_PROFILE &&
         cmd != CMD_STREAM_START && cmd != CMD_STREAM_COMMIT) && len != 1u) {
        return reject_param();
    }

    if (cmd != CMD_STREAM_COMMIT) {
        stream_drain_all();
    }

    if (cmd == CMD_INFO) {
        const uint8_t version[] = {
            LINK_FW_VER_MAJOR, LINK_FW_VER_MINOR, LINK_FW_VER_PATCH, LINK_BLE_PROTO_VER
        };
        memcpy(p.buffer.response + 6, version, sizeof(version));
        link_put_u16(p.buffer.response + 10, 256u);
        link_put_u16(p.buffer.response + 12, LINK_TARGET_VERIFY_CHUNK);
        link_put_u16(p.buffer.response + 14, LINK_BLE_WIDE_FRAME);
        p.response_len = 16;
        finish();
        return 1;
    }
    if (cmd == CMD_CAPS) {
        p.buffer.response[6] = CAP_PAGE_CRC | CAP_MULTI_TARGET | CAP_LOADER_ERASE | CAP_STREAM_WRITE;
        p.response_len = 7;
        finish();
        return 1;
    }
    if (cmd == CMD_DIAG) {
        memcpy(p.buffer.response + 6, failure_diag, sizeof(failure_diag));
        p.response_len = 6 + sizeof(failure_diag);
        finish();
        return 1;
    }
    if (cmd == CMD_ATTACH) {
        if (!link_session_claim(LINK_OWNER_BLE)) {
            p.status = RES_BUSY;
            finish();
            return 1;
        }
        if (p.attached && p.target.desc) {
            fill_attach_response();
            finish();
        } else {
            memset(failure_diag, 0, sizeof(failure_diag));
            p.pending_desc = 0;
            target_arm_swd_ble_attach_cancel();
            target_arm_swd_ble_mem_reset();
            deadline(2000u);
            p.state = ST_ATTACH;
        }
        return 1;
    }
    if (cmd == CMD_ABORT && link_session_owner() != LINK_OWNER_BLE) {
        finish();
        return 1;
    }
    if (!p.attached || !p.target.desc || link_session_owner() != LINK_OWNER_BLE) {
        p.status = RES_DETACHED;
        finish();
        return 1;
    }
    if (cmd == CMD_RELEASE || cmd == CMD_ABORT || cmd == CMD_RUN) {
        stream_stop();
        cleanup(cmd == CMD_RUN ? 0u : 1u);
        return 1;
    }
    if (cmd == CMD_WRITE_PROFILE) {
        uint8_t req_frame = 64u;
        uint8_t large_notify = 0u;

        if ((len < 2u || len > 4u) ||
            (body[1] != 0u && body[1] != 2u && body[1] != 5u && body[1] != 10u)) {
            return reject_param();
        }
        if (len >= 3u) {
            if (body[2] < 20u) {
                return reject_param();
            }
            req_frame = body[2];
        }
        if (len == 4u) {
            large_notify = (uint8_t)(body[3] & 1u);
        }
        target_arm_swd_set_clock(body[1] ? body[1] * 1000000u : 250000u);
        p.large_notify_req = large_notify;
        p.buffer.response[6] = req_frame;
        p.state = ST_CHECK_CLOCK_PROFILE;
        return 1;
    }
    if (cmd == CMD_STREAM_START) {
        uint16_t target_max = link_target_db_stream_max(&p.target);
        uint16_t max_blk = target_max;
        if (len != 1u && len != 3u) {
            return reject_param();
        }
        if (len == 3u) {
            uint16_t req = link_get_u16(body + 1);
            if (req != 0u) {
                if (req < 256u || (req & 1u)) {
                    return reject_param();
                }
                max_blk = (req > target_max) ? target_max : req;
            }
        }
        stream.active = 1u;
        stream.max_block = max_blk;
        stream.block_id = 1u;
        stream.blocks = 0;
        stream.retries = 0;
        stream.drops = 0;
        stream.t_air_ms = 0;
        stream.t_swd_ms = 0;
        stream.t_loader_ms = 0;
        stream.last_err = STREAM_ERR_NONE;
        stream_reset_block();
        link_put_u16(p.buffer.response + 6, max_blk);
        link_put_u16(p.buffer.response + 8, link_ble_rx_frame_limit());
        p.buffer.response[10] = stream.block_id;
        p.response_len = 11;
        finish();
        return 1;
    }
    if (cmd == CMD_STREAM_COMMIT) {
        uint8_t block_id;
        uint32_t flash_addr, host_crc;
        uint16_t block_len;

        if (len != 13u || !stream.active) {
            stream_reset_block();
            return reject_param();
        }
        block_id = body[1];
        flash_addr = link_get_u32(body + 3);
        block_len = link_get_u16(body + 7);
        host_crc = link_get_u32(body + 9);

        if (stream.rx_off > 0u) {
            stream.t_air_ms += link_ble_now_ms() - stream.t_block_start_ms;
        }
        stream_drain_all();
        if (!link_target_db_stream_write_ok(&p.target, flash_addr, block_len) ||
            block_len > stream.max_block) {
            stream_reset_block();
            return reject_param();
        }
        if (stream.err == STREAM_ERR_SWD) {
            stream_stop();
            fail(RES_SWD, TARGET_LOADER_DATA);
            return 1;
        }
        if (block_id != stream.block_id || stream.err != STREAM_ERR_NONE ||
            stream.rx_off != block_len || (stream.crc ^ 0xffffffffu) != host_crc) {
            uint8_t err = stream.err;
            uint16_t got_off = stream.rx_off;
            if (err == STREAM_ERR_NONE) {
                err = (block_id != stream.block_id) ? STREAM_ERR_BLOCK_ID :
                      (got_off != block_len)        ? STREAM_ERR_LEN :
                                                      STREAM_ERR_CRC;
            }
            stream.retries++;
            stream.last_err = err;
            stream_reset_block();
            p.status = RES_STREAM_RETRY;
            p.detail = ((uint32_t)err << 24) | got_off;
            finish();
            return 1;
        }

        p.address = flash_addr;
        p.count = block_len;
        stream.expected_crc = host_crc;
        stream.t_loader_start_ms = link_ble_now_ms();
        stream_reset_block();
        link_target_loader_write_preloaded_begin(&p.target, flash_addr, block_len);
        p.state = ST_LOADER;
        return 1;
    }
    if (cmd == CMD_STREAM_END) {
        uint32_t blocks = stream.blocks;
        uint16_t retries = stream.retries;
        uint16_t drops = stream.drops;
        uint32_t t_air = stream.t_air_ms;
        uint32_t t_swd = stream.t_swd_ms;
        uint32_t t_loader = stream.t_loader_ms;
        stream_stop();
        link_put_u32(p.buffer.response + 6, blocks);
        link_put_u16(p.buffer.response + 10, retries);
        link_put_u16(p.buffer.response + 12, drops);
        link_put_u32(p.buffer.response + 14, t_air);
        link_put_u32(p.buffer.response + 18, t_swd);
        link_put_u32(p.buffer.response + 22, t_loader);
        p.response_len = 26;
        finish();
        return 1;
    }
    if (cmd == CMD_PAGE_CRC) {
        if (len != 5u) {
            return reject_param();
        }
        p.address = link_get_u32(body + 1);
        if (!link_target_db_range_ok(&p.target, p.address, LINK_TARGET_VERIFY_CHUNK) ||
            (p.address & (LINK_TARGET_VERIFY_CHUNK - 1u))) {
            return reject_param();
        }
        link_target_loader_verify_begin(&p.target, p.address);
        p.state = ST_LOADER;
        return 1;
    }
    if (cmd == CMD_ERASE) {
        uint32_t unit_bytes = 0;
        uint8_t sector_num = 0;
        if (len != 5u) {
            return reject_param();
        }
        p.address = link_get_u32(body + 1);
        if (!link_target_db_erase_unit(&p.target, p.address, &unit_bytes, &sector_num)) {
            return reject_param();
        }
        link_target_loader_erase_begin(&p.target, p.address, unit_bytes, sector_num);
        p.state = ST_LOADER;
        return 1;
    }
    if (cmd == CMD_WRITE) {
        if (len < 7u || len > 261u || ((len - 5u) & 1u)) {
            return reject_param();
        }
        p.address = link_get_u32(body + 1);
        p.count = (uint16_t)(len - 5u);
        if (!link_target_db_write_ok(&p.target, p.address, p.count)) {
            return reject_param();
        }
        memcpy(p.buffer.data, body + 5, p.count);
        link_target_loader_write_begin(&p.target, p.address, p.buffer.data, p.count);
        p.state = ST_LOADER;
        return 1;
    }
    if (cmd == CMD_READ) {
        if (len != 7u) {
            return reject_param();
        }
        p.address = link_get_u32(body + 1);
        p.count = link_get_u16(body + 5);
        if (!p.count || p.count > 256u || !link_target_db_range_ok(&p.target, p.address, p.count)) {
            return reject_param();
        }
        p.response_len = (uint16_t)(6u + p.count);
        p.state = ST_READ;
        return 1;
    }

    return reject_param();
}

/* =========================================================================
 * 4. Cooperative Main-Loop State Machine
 * ========================================================================= */

void link_ble_programmer_poll(void)
{
    uint32_t value = 0;
    link_target_status_t s;

    if (disconnect_pending) {
        disconnect_pending = 0;
        p.ready = 0;
        p.suppress = 1;
        stream_stop();
        target_arm_swd_ble_attach_cancel();
        if (link_session_owner() == LINK_OWNER_BLE) {
            target_arm_swd_ble_mem_cancel();
            p.state = ST_CANCEL_DRAIN;
        } else {
            p.state = ST_IDLE;
        }
        return;
    }

    switch (p.state) {
    case ST_IDLE:
        if (stream.active && stream.q_count && !p.ready) {
            stream_drain_one();
        }
        return;

    case ST_CHECK_CLOCK_PROFILE:
        s = target_arm_swd_ble_read32(DHCSR, &value);
        if (s == LINK_SWD_PENDING) {
            break;
        }
        if (s != LINK_TARGET_OK || !(value & (1u << 17)) || !(value & 1u) ||
            (value & ((1u << 25) | (1u << 19)))) {
            target_arm_swd_set_clock(250000u);
            p.detach_after = 1;
            p.status = (s == LINK_TARGET_OK) ? RES_TARGET : RES_SWD;
            p.detail = DHCSR;
        } else {
            uint16_t avail = link_ble_rx_frame_limit();
            uint8_t avail_u8 = (avail > 255u) ? 255u : (uint8_t)avail;
            if (avail_u8 < p.buffer.response[6]) {
                p.buffer.response[6] = avail_u8;
            }
            link_ble_set_large_notify(p.large_notify_req);
            p.response_len = 7;
        }
        finish();
        break;

    case ST_ATTACH:
        s = target_arm_swd_ble_attach(&p.dpid);
        if (s == LINK_TARGET_WAIT) {
            if (expired()) {
                fail(RES_TIMEOUT, 0);
            }
        } else if (swd_ok(s, 0)) {
            if ((p.dpid & 0x0fffffffu) != 0x0ba01477u) {
                fail(RES_TARGET, p.dpid);
            } else {
                p.state = ST_HALT;
            }
        }
        break;

    case ST_HALT:
        if (swd_ok(target_arm_swd_ble_write32(DHCSR, 0xa05f0003u), DHCSR)) {
            deadline(1000u);
            p.state = ST_HALT_POLL;
        }
        break;

    case ST_HALT_POLL:
        if (!swd_ok(target_arm_swd_ble_read32(DHCSR, &value), DHCSR)) {
            break;
        }
        if (value & (1u << 17)) {
            p.state = ST_DEVICE;
        } else if (expired()) {
            fail(RES_TIMEOUT, DHCSR);
        }
        break;

    case ST_DEVICE:
        if (!swd_ok(target_arm_swd_ble_read32(DBGMCU_ID, &p.device), DBGMCU_ID)) {
            break;
        }
        p.pending_desc = link_target_db_find((uint16_t)(p.device & 0xfffu));
        if (!p.pending_desc) {
            fail(RES_TARGET, p.device);
        } else {
            p.state = ST_SIZE;
        }
        break;

    case ST_SIZE: {
        uint32_t reg_addr = p.pending_desc->flash_size_reg;
        uint32_t aligned_addr = reg_addr & ~3u;
        uint16_t flash_kb;

        if (!swd_ok(target_arm_swd_ble_read32(aligned_addr, &value), reg_addr)) {
            break;
        }
        flash_kb = (uint16_t)((reg_addr & 2u) ? (value >> 16) : value);
        if (!link_target_db_init_active(p.pending_desc, flash_kb, &p.target)) {
            fail(RES_TARGET, ((uint32_t)p.pending_desc->dev_id << 16) | flash_kb);
            break;
        }
        target_arm_swd_ble_set_flash_bounds(p.target.flash_base, p.target.flash_bytes);
        p.attached = p.valid_target = 1;
        fill_attach_response();
        finish();
        break;
    }

    case ST_READ:
        if (swd_ok(target_arm_swd_ble_read_flash(p.address, p.buffer.response + 6, p.count), p.address)) {
            finish();
        }
        break;

    case ST_LOADER: {
        uint32_t detail, crc = 0;

        s = link_target_loader_poll(&detail, &crc);
        if (s == LINK_LOADER_FLASH_ERROR) {
            fail(RES_FLASH, detail);
        } else if (s == LINK_LOADER_BAD_STATE) {
            fail(RES_TARGET, detail);
        } else if (swd_ok(s, detail)) {
            if (p.cmd == CMD_PAGE_CRC) {
                link_put_u32(p.buffer.response + 6, crc);
                p.response_len = 10;
            } else if (p.cmd == CMD_STREAM_COMMIT) {
                stream.t_loader_ms += link_ble_now_ms() - stream.t_loader_start_ms;
                if (crc != stream.expected_crc) {
                    fail(RES_FLASH, p.address);
                    break;
                }
                stream.blocks++;
                stream.block_id = (stream.block_id == 255u) ? 1u : (uint8_t)(stream.block_id + 1u);
                link_put_u32(p.buffer.response + 6, crc);
                p.buffer.response[10] = stream.block_id;
                p.response_len = 11;
            }
            finish();
        }
        break;
    }

    case ST_LOADER_STOP:
        s = link_target_loader_stop_poll();
        if (s == LINK_SWD_PENDING) {
            break;
        }
        if (s == LINK_TARGET_OK && (p.cmd == CMD_PAGE_CRC || p.status == RES_TARGET)) {
            p.detach_after = 1;
            finish();
        } else if (s == LINK_TARGET_OK) {
            cleanup(1);
        } else {
            record_error((s == LINK_SWD_TIMEOUT) ? RES_TIMEOUT : RES_SWD, DHCSR);
            p.detach_after = 1;
            finish();
        }
        break;

    case ST_CLEAN_POLL: {
        uint32_t sr_addr = target_is_f4() ? F4_FLASH_SR : F1_FLASH_SR;
        uint32_t bsy_bit = target_is_f4() ? F4_FLASH_BSY : F1_FLASH_BSY;

        s = target_arm_swd_ble_read32(sr_addr, &value);
        if (s == LINK_SWD_PENDING) {
            break;
        }
        if (s != LINK_TARGET_OK || value == 0xffffffffu) {
            record_error((s == LINK_SWD_TIMEOUT) ? RES_TIMEOUT : RES_SWD, sr_addr);
            p.detach_after = 1;
            finish();
        } else if (!(value & bsy_bit)) {
            p.state = ST_CLEAN_LOCK;
        } else if (expired()) {
            record_error(RES_TIMEOUT, sr_addr);
            p.detach_after = 1;
            finish();
        }
        break;
    }

    case ST_CLEAN_LOCK: {
        uint32_t cr_addr = target_is_f4() ? F4_FLASH_CR : F1_FLASH_CR;
        uint32_t lock_bit = target_is_f4() ? F4_FLASH_LOCK : F1_FLASH_LOCK;

        s = target_arm_swd_ble_write32(cr_addr, lock_bit);
        if (s == LINK_SWD_PENDING) {
            break;
        }
        if (s != LINK_TARGET_OK) {
            record_error((s == LINK_SWD_TIMEOUT) ? RES_TIMEOUT : RES_SWD, cr_addr);
            p.detach_after = 1;
            finish();
        } else {
            p.state = ST_CLEAN_VERIFY;
        }
        break;
    }

    case ST_CLEAN_VERIFY: {
        uint32_t cr_addr = target_is_f4() ? F4_FLASH_CR : F1_FLASH_CR;
        uint32_t lock_bit = target_is_f4() ? F4_FLASH_LOCK : F1_FLASH_LOCK;

        s = target_arm_swd_ble_read32(cr_addr, &value);
        if (s == LINK_SWD_PENDING) {
            break;
        }
        if (s != LINK_TARGET_OK || !(value & lock_bit)) {
            record_error((s == LINK_SWD_TIMEOUT) ? RES_TIMEOUT :
                         (s != LINK_TARGET_OK)   ? RES_SWD : RES_FLASH, cr_addr);
            p.detach_after = 1;
            finish();
        } else if (p.cmd == CMD_RUN && !p.suppress && p.status == RES_OK) {
            p.state = ST_RUN_DEMCR_READ;
        } else {
            finish();
        }
        break;
    }

    case ST_RUN_DEMCR_READ:
        if (swd_ok(target_arm_swd_ble_read32(DEMCR, &p.demcr), DEMCR)) {
            p.state = ST_RUN_DEMCR_WRITE;
        }
        break;

    case ST_RUN_DEMCR_WRITE:
        if (swd_ok(target_arm_swd_ble_write32(DEMCR, p.demcr & ~1u), DEMCR)) {
            p.state = ST_RUN_RESET;
        }
        break;

    case ST_RUN_RESET:
        if (swd_ok(target_arm_swd_ble_write32(AIRCR, 0x05fa0004u), AIRCR)) {
            p.valid_target = 0;
            deadline(20u);
            p.state = ST_RUN_WAIT;
        }
        break;

    case ST_RUN_WAIT:
        if (expired()) {
            p.state = ST_RUN_RESUME;
        }
        break;

    case ST_CANCEL_DRAIN:
        s = target_arm_swd_ble_mem_cancel_poll();
        if (s == LINK_SWD_PENDING) {
            break;
        }
        if (link_target_loader_stop()) {
            if (s != LINK_TARGET_OK) {
                record_error((s == LINK_SWD_TIMEOUT) ? RES_TIMEOUT : RES_SWD, p.address);
            }
            p.state = ST_LOADER_STOP;
            break;
        }
        if (s == LINK_TARGET_OK && p.cmd == CMD_PAGE_CRC) {
            p.detach_after = 1;
            finish();
        } else if (s == LINK_TARGET_OK) {
            cleanup(1);
        } else {
            record_error((s == LINK_SWD_TIMEOUT) ? RES_TIMEOUT : RES_SWD, p.address);
            p.detach_after = 1;
            finish();
        }
        break;

    case ST_RUN_RESUME:
        s = target_arm_swd_ble_write32(DHCSR, 0xa05f0000u);
        if (s == LINK_SWD_PENDING) {
            break;
        }
        if (s != LINK_TARGET_OK) {
            record_error((s == LINK_SWD_TIMEOUT) ? RES_TIMEOUT : RES_SWD, DHCSR);
        }
        p.detach_after = 1;
        finish();
        break;
    }
}

uint8_t link_ble_programmer_response(uint8_t *body, uint16_t *len)
{
    if (!p.ready || !body || !len || disconnect_pending) {
        return 0;
    }
    memcpy(body, p.buffer.response, p.response_len);
    *len = p.response_len;
    p.ready = 0;
    return 1;
}
