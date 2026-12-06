#include <string.h>

#include "HAL.h"

#include "link_ble.h"
#include "link_ble_programmer.h"
#include "link_codec.h"
#include "link_config.h"
#include "link_session.h"

#define BLE_FRAME_MAX          20u
#define BLE_FRAME_HDR_LEN      6u
#define BLE_MSG_MAX            274u
#define BLE_CRC_LEN            4u
#define BLE_NOTIFY_PAYLOAD_MAX 14u
#define BLE_NOTIFY_BURST_MAX   4u

#define BLE_CMD_LINK_STATUS    10u
#define BLE_CMD_DISCONNECT     11u
#define BLE_CMD_LINK_EXT       15u
#define BLE_RSP_LINK_STATUS    0x8Au
#define BLE_RSP_DISCONNECT     0x8Bu
#define BLE_RSP_LINK_EXT       0x8Fu

#define BLE_START_EVENT        1u
#define BLE_PARAM_UPDATE_EVENT 2u
#define BLE_PHY_UPDATE_EVENT   4u
#define BLE_DLE_UPDATE_EVENT   8u

#define BLE_DESIRED_MIN_CI     6u   /* 7.5 ms */
#define BLE_DESIRED_MAX_CI     12u  /* 15.0 ms */
#define BLE_DESIRED_TIMEOUT    200u /* 2.0 s */

/* Link-layer DLE helpers exported by libCH59xBLE.a (verified against V1.40 ABI). */
extern uint8_t LL_SetDataLength(uint16_t connHandle, uint16_t txOctets, uint16_t txTime);
extern void *LL_CoreGetCore(uint16_t connHandle);

/* GATT attribute table indices (must match attrs[] order below). */
enum {
    ATTR_PRIMARY_SVC = 0,
    ATTR_TX_DECL = 1,
    ATTR_TX_VALUE = 2,
    ATTR_TX_CCCD = 3,
    ATTR_RX_DECL = 4,
    ATTR_RX_VALUE = 5
};

/* RX rejection reason codes exposed via USB 0x85 diagnostic snapshot. */
enum {
    RX_ERR_UNSUPPORTED_METHOD = 1,
    RX_ERR_NONZERO_OFFSET = 2,
    RX_ERR_CONN_OR_STATE = 3,
    RX_ERR_CCCD_DISABLED = 4,
    RX_ERR_FRAME_SIZE = 5,
    RX_ERR_TRANSPORT_BUSY = 6,
    /* Code 7 reserved: seq=0 is the fast stream data frame escape. */
    RX_ERR_DUP_SEQ = 8,
    RX_ERR_TOTAL_RANGE = 9,
    RX_ERR_SLICE_OVERFLOW = 10,
    RX_ERR_HEADER_MISMATCH = 11,
    RX_ERR_OFFSET_DISCONTIG = 12,
    RX_ERR_CRC_MISMATCH = 13
};

/* Local link termination causes reported in LINK_STATUS (cmd 10). */
enum {
    TERM_CAUSE_NONE = 0,
    TERM_CAUSE_INVALID_TRANSPORT = 1,
    TERM_CAUSE_RX_TIMEOUT = 2,
    TERM_CAUSE_TX_TIMEOUT = 3,
    TERM_CAUSE_EXEC_TIMEOUT = 4,
    TERM_CAUSE_HOST_DISCONNECT = 5
};

enum {
    CLOSE_NONE = 0,
    CLOSE_WAIT_ACK,
    CLOSE_WAIT_CLEANUP,
    CLOSE_TERMINATING
};

/* Bluetooth 128-bit UUIDs use little-endian byte order on air. */
static const uint8_t service_uuid[16] = {
    0x00, 0x00, 0x21, 0x59, 0x3c, 0x2b, 0x54, 0x9e,
    0x6b, 0x4b, 0x7d, 0x6e, 0x01, 0x00, 0x2a, 0x7e
};
static const uint8_t rx_uuid[16] = {
    0x00, 0x00, 0x21, 0x59, 0x3c, 0x2b, 0x54, 0x9e,
    0x6b, 0x4b, 0x7d, 0x6e, 0x02, 0x00, 0x2a, 0x7e
};
static const uint8_t tx_uuid[16] = {
    0x00, 0x00, 0x21, 0x59, 0x3c, 0x2b, 0x54, 0x9e,
    0x6b, 0x4b, 0x7d, 0x6e, 0x03, 0x00, 0x2a, 0x7e
};

static gattAttrType_t service = { ATT_UUID_SIZE, (uint8_t *)service_uuid };
static uint8_t rx_props = GATT_PROP_WRITE | GATT_PROP_WRITE_NO_RSP;
static uint8_t tx_props = GATT_PROP_NOTIFY;
static uint8_t rx_value;
static uint8_t tx_value;
static gattCharCfg_t cccd[GATT_MAX_NUM_CONN];

static gattAttribute_t attrs[] = {
    { { ATT_BT_UUID_SIZE, primaryServiceUUID }, GATT_PERMIT_READ, 0, (uint8_t *)&service },
    { { ATT_BT_UUID_SIZE, characterUUID },      GATT_PERMIT_READ, 0, &tx_props },
    { { ATT_UUID_SIZE,    tx_uuid },            0,                0, &tx_value },
    { { ATT_BT_UUID_SIZE, clientCharCfgUUID },  GATT_PERMIT_READ | GATT_PERMIT_WRITE, 0, (uint8_t *)cccd },
    { { ATT_BT_UUID_SIZE, characterUUID },      GATT_PERMIT_READ, 0, &rx_props },
    { { ATT_UUID_SIZE,    rx_uuid },            GATT_PERMIT_WRITE, 0, &rx_value }
};

static uint8_t task_id;
static uint16_t conn = INVALID_CONNHANDLE;

/* Single-command transport buffer: request_ready / executing / tx_len reject new RX.
 * programmer_start() copies WRITE data before RX ownership ends; responses are
 * assembled only after the request is consumed. Notifications copy each fragment
 * into GATT-owned storage before reuse. */
static union {
    uint8_t rx[BLE_MSG_MAX];
    uint8_t tx[BLE_MSG_MAX];
} transport_buffer;

static uint16_t rx_len, rx_total, rx_seq, last_seq;
static uint16_t tx_len, tx_offset;
static uint8_t request_ready, executing, invalid_transport, terminating;

static uint8_t close_phase;
static uint32_t close_due, close_deadline;
static uint32_t last_activity, notify_retry_due;

/* Frozen first RX rejection plus live receive counters, exposed via USB 0x85. */
static uint8_t rx_error[32];
static uint8_t rx_last_frame[8];
static uint8_t rx_error_seen;
static uint16_t rx_request_count, rx_command_count;

/* GAP connection & advertising recovery bookkeeping, exposed via LINK_STATUS / USB 0x84. */
static uint8_t restart_advertising, advertising, last_hci_reason, last_local_cause;
static uint8_t last_adv_status, last_terminate_status, last_role_state;
static uint8_t advertising_phase, live_role_state, live_adv_enabled;
static uint8_t live_role_status, live_adv_query_status;
static uint16_t conn_interval, conn_latency, conn_timeout;
static uint8_t conn_tx_phy, conn_rx_phy, large_notify_enabled;
static uint8_t param_update_sent, phy_update_sent, phy_update_attempts, phy_event_seen;
static uint8_t dle_update_attempts, last_dle_status;
static uint32_t advertising_due, advertising_deadline, advertising_attempts;
static uint32_t terminate_due, disconnect_count, last_disconnect_ms, main_poll_count;

/* =========================================================================
 * 1. Utilities & Transport Helpers
 * ========================================================================= */

static uint32_t ble_crc32(const uint8_t *p, uint16_t n)
{
    uint32_t c = 0xffffffffu;
    uint8_t b;

    while (n--) {
        c ^= *p++;
        for (b = 0; b < 8; b++) {
            c = (c >> 1) ^ ((c & 1u) ? 0xedb88320u : 0u);
        }
    }
    return c ^ 0xffffffffu;
}

uint32_t link_ble_now_ms(void)
{
    static uint32_t previous, ms;
    static uint8_t fraction;
    uint32_t now = TMOS_GetSystemClock();
    uint32_t delta = now - previous;
    uint64_t units = (uint64_t)delta * 5u + fraction;

    previous = now;
    ms += (uint32_t)(units / 8u);
    fraction = (uint8_t)(units % 8u);
    return ms;
}

uint16_t link_ble_rx_frame_limit(void)
{
    uint16_t mtu = (conn == INVALID_CONNHANDLE) ? 23u : ATT_GetMTU(conn);

    if (mtu > 23u) {
        return (mtu >= LINK_BLE_MAX_ATT_VALUE + 3u) ? LINK_BLE_MAX_ATT_VALUE : (uint16_t)(mtu - 3u);
    }
    return BLE_FRAME_MAX;
}

void link_ble_set_large_notify(uint8_t enable)
{
    large_notify_enabled = enable ? 1u : 0u;
}

static uint16_t ble_notify_payload_limit(void)
{
    if (large_notify_enabled && conn != INVALID_CONNHANDLE) {
        uint16_t limit = link_ble_rx_frame_limit();
        if (limit > BLE_FRAME_HDR_LEN) {
            return (uint16_t)(limit - BLE_FRAME_HDR_LEN);
        }
    }
    return BLE_NOTIFY_PAYLOAD_MAX;
}

static void reset_transport(void)
{
    rx_len = rx_total = rx_seq = last_seq = tx_len = tx_offset = 0;
    request_ready = executing = 0;
    /* Connection/termination flags belong to GAP lifecycle, not CCCD frames. */
    link_ble_programmer_disconnect();
}

static uint8_t transport_flags(void)
{
    return (uint8_t)(request_ready | (executing << 1) | (invalid_transport << 2) | (terminating << 3));
}

static void queue_tx_message(uint16_t body_len, uint32_t now)
{
    link_put_u32(transport_buffer.tx + body_len, ble_crc32(transport_buffer.tx, body_len));
    tx_len = (uint16_t)(body_len + BLE_CRC_LEN);
    tx_offset = 0;
    last_activity = now;
    notify_retry_due = now;
}

static void begin_termination(uint8_t cause, uint32_t now)
{
    last_local_cause = cause;
    reset_transport();
    invalid_transport = 1;
    terminating = 1;
    terminate_due = now;
    last_terminate_status = 0xffu;
}

/* =========================================================================
 * 2. GATT Server Callbacks (RX frame validation & CCCD)
 * ========================================================================= */

static bStatus_t reject_rx(uint8_t method, bStatus_t status, uint8_t reason,
                           const uint8_t *frame, uint16_t n, uint16_t off, uint8_t fatal)
{
    if (!rx_error_seen) {
        memset(rx_error, 0, sizeof(rx_error));
        rx_error[0] = 1;
        rx_error[1] = reason;
        rx_error[2] = method;
        rx_error[3] = status;
        rx_error[4] = transport_flags();
        rx_error[5] = rx_len ? transport_buffer.rx[0]
                             : ((n >= 7u && link_get_u16(frame + 2) == 0u) ? frame[6] : 0u);
        if (n >= BLE_FRAME_HDR_LEN) {
            memcpy(rx_error + 6, frame, BLE_FRAME_HDR_LEN);
        }
        link_put_u16(rx_error + 12, n);
        link_put_u16(rx_error + 14, rx_len);
        link_put_u16(rx_error + 16, rx_total);
        link_put_u16(rx_error + 18, rx_seq);
        link_put_u16(rx_error + 20, last_seq);
        link_put_u16(rx_error + 22, tx_len);
        link_put_u16(rx_error + 24, tx_offset);
        link_put_u16(rx_error + 26, off);
        link_put_u32(rx_error + 28, link_ble_now_ms());
        rx_error_seen = 1;
    }
    if (fatal || method == ATT_WRITE_CMD) {
        invalid_transport = 1;
    }
    return status;
}

static bStatus_t read_attr(uint16_t handle, gattAttribute_t *a, uint8_t *p,
                           uint16_t *n, uint16_t off, uint16_t max, uint8_t method)
{
    uint16_t value;

    (void)method;
    *n = 0;
    if (a != &attrs[ATTR_TX_CCCD]) {
        return ATT_ERR_READ_NOT_PERMITTED;
    }
    if (off) {
        return ATT_ERR_INVALID_OFFSET;
    }
    if (max < 2u) {
        return ATT_ERR_INVALID_VALUE_SIZE;
    }
    value = GATTServApp_ReadCharCfg(handle, cccd);
    link_put_u16(p, value);
    *n = 2;
    return SUCCESS;
}

static bStatus_t write_attr(uint16_t handle, gattAttribute_t *a, uint8_t *p,
                            uint16_t n, uint16_t off, uint8_t method)
{
    uint16_t seq, pos, total, count;
    bStatus_t result;

    if (a == &attrs[ATTR_TX_CCCD]) {
        if (method != ATT_WRITE_REQ) {
            return ATT_ERR_UNSUPPORTED_REQ;
        }
        result = GATTServApp_ProcessCCCWriteReq(handle, a, p, n, off, GATT_CLIENT_CFG_NOTIFY);
        if (result == SUCCESS && !GATTServApp_ReadCharCfg(handle, cccd)) {
            if (close_phase || terminating) {
                rx_len = rx_total = tx_len = tx_offset = 0;
                request_ready = 0;
            } else {
                reset_transport();
            }
        }
        return result;
    }
    if (a != &attrs[ATTR_RX_VALUE]) {
        return ATT_ERR_WRITE_NOT_PERMITTED;
    }

    if (method == ATT_WRITE_REQ) {
        rx_request_count++;
    } else if (method == ATT_WRITE_CMD) {
        rx_command_count++;
    }
    rx_last_frame[0] = method;
    rx_last_frame[1] = (uint8_t)(n > 255u ? 255u : n);
    memset(rx_last_frame + 2, 0, BLE_FRAME_HDR_LEN);
    if (n >= BLE_FRAME_HDR_LEN) {
        memcpy(rx_last_frame + 2, p, BLE_FRAME_HDR_LEN);
    }

    if (method != ATT_WRITE_REQ && method != ATT_WRITE_CMD) {
        return reject_rx(method, ATT_ERR_UNSUPPORTED_REQ, RX_ERR_UNSUPPORTED_METHOD, p, n, off, 0);
    }
    if (off) {
        return reject_rx(method, ATT_ERR_INVALID_OFFSET, RX_ERR_NONZERO_OFFSET, p, n, off, 0);
    }
    if (conn != handle || invalid_transport || terminating || close_phase) {
        return reject_rx(method, ATT_ERR_UNLIKELY, RX_ERR_CONN_OR_STATE, p, n, off, 0);
    }
    if (!GATTServApp_ReadCharCfg(handle, cccd)) {
        return reject_rx(method, ATT_ERR_INSUFFICIENT_RESOURCES, RX_ERR_CCCD_DISABLED, p, n, off, 0);
    }
    if (n < (BLE_FRAME_HDR_LEN + 1u) || (n > BLE_FRAME_MAX && n > link_ble_rx_frame_limit())) {
        return reject_rx(method, ATT_ERR_INVALID_VALUE_SIZE, RX_ERR_FRAME_SIZE, p, n, off, 0);
    }

    seq = link_get_u16(p);
    if (seq == 0u) {
        /* Fast stream data frame escape: [0x0000, block_id, flags, off_u16, payload...].
         * Never terminates the BLE link on transient drop; COMMIT handles retry cleanly. */
        last_activity = link_ble_now_ms();
        link_ble_programmer_stream_rx(p[2], p[3], link_get_u16(p + 4),
                                      p + BLE_FRAME_HDR_LEN,
                                      (uint16_t)(n - BLE_FRAME_HDR_LEN));
        return SUCCESS;
    }

    if (request_ready || executing || tx_len) {
        return reject_rx(method, ATT_ERR_INSUFFICIENT_RESOURCES, RX_ERR_TRANSPORT_BUSY, p, n, off, 0);
    }

    pos = link_get_u16(p + 2);
    total = link_get_u16(p + 4);
    count = (uint16_t)(n - BLE_FRAME_HDR_LEN);

    if (seq == last_seq) {
        return reject_rx(method, ATT_ERR_INVALID_VALUE, RX_ERR_DUP_SEQ, p, n, off, 1);
    }
    if (total < (1u + BLE_CRC_LEN) || total > BLE_MSG_MAX) {
        return reject_rx(method, ATT_ERR_INVALID_VALUE, RX_ERR_TOTAL_RANGE, p, n, off, 1);
    }
    if ((uint32_t)pos + count > total) {
        return reject_rx(method, ATT_ERR_INVALID_VALUE, RX_ERR_SLICE_OVERFLOW, p, n, off, 1);
    }
    if (rx_len && (seq != rx_seq || total != rx_total)) {
        return reject_rx(method, ATT_ERR_INVALID_VALUE, RX_ERR_HEADER_MISMATCH, p, n, off, 1);
    }
    if (pos != rx_len) {
        return reject_rx(method, ATT_ERR_INVALID_VALUE, RX_ERR_OFFSET_DISCONTIG, p, n, off, 1);
    }

    rx_seq = seq;
    rx_total = total;
    memcpy(transport_buffer.rx + pos, p + BLE_FRAME_HDR_LEN, count);
    rx_len = (uint16_t)(rx_len + count);
    last_activity = link_ble_now_ms();

    if (rx_len == rx_total) {
        uint16_t body_len = (uint16_t)(rx_len - BLE_CRC_LEN);
        if (ble_crc32(transport_buffer.rx, body_len) != link_get_u32(transport_buffer.rx + body_len)) {
            return reject_rx(method, ATT_ERR_INVALID_VALUE, RX_ERR_CRC_MISMATCH, p, n, off, 1);
        }
        request_ready = 1;
        last_seq = seq;
    }
    return SUCCESS;
}

static gattServiceCBs_t service_cbs = { read_attr, write_attr, NULL };

/* =========================================================================
 * 3. GAP Lifecycle & Link Status / USB Diagnostics
 * ========================================================================= */

/* WCH libCH59xBLE.a V1.40 populates linkPhyUpdate.status (byte 3) and leaves
 * gap.hdr.status (byte 1) uninitialized in GAP_PHY_UPDATE_EVENT. */
static void handle_phy_update(const gapRoleEvent_t *event)
{
    phy_event_seen = 1u;
    if (event->linkPhyUpdate.status == SUCCESS) {
        conn_tx_phy = event->linkPhyUpdate.connTxPHYS;
        conn_rx_phy = event->linkPhyUpdate.connRxPHYS;
    }
}

static void state_changed(gapRole_States_t state, gapRoleEvent_t *event)
{
    last_role_state = (uint8_t)(state & GAPROLE_STATE_ADV_MASK);
    if (!event) {
        return;
    }

    if (event->gap.opcode == GAP_LINK_ESTABLISHED_EVENT && event->gap.hdr.status == SUCCESS) {
        reset_transport();
        invalid_transport = terminating = close_phase = 0;
        rx_error_seen = 0;
        rx_request_count = rx_command_count = 0;
        memset(rx_last_frame, 0, sizeof(rx_last_frame));
        conn = event->linkCmpl.connectionHandle;
        conn_interval = event->linkCmpl.connInterval;
        conn_latency = event->linkCmpl.connLatency;
        conn_timeout = event->linkCmpl.connTimeout;
        conn_tx_phy = 1u;
        conn_rx_phy = 1u;
        large_notify_enabled = 0u;
        param_update_sent = 0u;
        phy_update_sent = 0u;
        phy_update_attempts = 0u;
        phy_event_seen = 0u;
        dle_update_attempts = 0u;
        last_dle_status = 0xffu;
        advertising = restart_advertising = advertising_phase = 0;
        GATTServApp_InitCharCfg(conn, cccd);
        last_activity = link_ble_now_ms();
        tmos_start_task(task_id, BLE_PARAM_UPDATE_EVENT, MS1_TO_SYSTEM_TIME(350u));
        tmos_start_task(task_id, BLE_DLE_UPDATE_EVENT, MS1_TO_SYSTEM_TIME(500u));
        tmos_start_task(task_id, BLE_PHY_UPDATE_EVENT, MS1_TO_SYSTEM_TIME(750u));
    } else if (event->gap.opcode == GAP_LINK_TERMINATED_EVENT) {
        if (conn == INVALID_CONNHANDLE || event->linkTerminate.connectionHandle != conn) {
            return;
        }
        tmos_stop_task(task_id, BLE_PARAM_UPDATE_EVENT);
        tmos_stop_task(task_id, BLE_DLE_UPDATE_EVENT);
        tmos_stop_task(task_id, BLE_PHY_UPDATE_EVENT);
        if (!terminating) {
            last_local_cause = TERM_CAUSE_NONE;
        }
        last_hci_reason = event->linkTerminate.reason;
        disconnect_count++;
        last_disconnect_ms = link_ble_now_ms();
        conn = INVALID_CONNHANDLE;
        conn_interval = conn_latency = conn_timeout = 0;
        conn_tx_phy = conn_rx_phy = 0u;
        large_notify_enabled = param_update_sent = phy_update_sent = 0u;
        GATTServApp_InitCharCfg(INVALID_CONNHANDLE, cccd);
        reset_transport();
        invalid_transport = terminating = close_phase = 0;
        /* Match the official Peripheral_LinkTerminated flow: defer GAP restart
         * to main loop and retry only when the stack is idle. */
        advertising = (last_role_state == GAPROLE_ADVERTISING);
        restart_advertising = 1;
        advertising_phase = 0;
        advertising_due = last_disconnect_ms + 100u;
    } else if (event->gap.opcode == GAP_PHY_UPDATE_EVENT) {
        handle_phy_update(event);
    } else if (event->gap.opcode == GAP_MAKE_DISCOVERABLE_DONE_EVENT) {
        last_adv_status = event->gap.hdr.status;
        advertising = (event->gap.hdr.status == SUCCESS && last_role_state == GAPROLE_ADVERTISING);
        if (conn == INVALID_CONNHANDLE && advertising) {
            restart_advertising = 0;
            advertising_phase = 0;
        }
    }
}

static void connection_status_changed(uint16_t handle, uint8_t change)
{
    if (handle != LOOPBACK_CONNHANDLE &&
        (change == LINKDB_STATUS_UPDATE_REMOVED ||
         (change == LINKDB_STATUS_UPDATE_STATEFLAGS && !linkDB_Up(handle)))) {
        GATTServApp_InitCharCfg(handle, cccd);
    }
}

static void parameters_changed(uint16_t handle, uint16_t interval, uint16_t latency, uint16_t timeout)
{
    if (handle == conn) {
        conn_interval = interval;
        conn_latency = latency;
        conn_timeout = timeout;
    }
}

static gapRolesCBs_t role_cbs = { state_changed, NULL, parameters_changed };
static gapBondCBs_t bond_cbs = { NULL, NULL, NULL };

/* LINK_STATUS (cmd 10): 38B response body preserving previous HCI disconnect reason. */
static uint16_t build_link_status(uint8_t *out)
{
    uint8_t *p = out + 6;
    uint8_t flags = 0;

    memset(out, 0, 38);
    out[0] = BLE_RSP_LINK_STATUS;

    if (conn != INVALID_CONNHANDLE) {
        flags |= 1u;
        if (GATTServApp_ReadCharCfg(conn, cccd)) {
            flags |= 32u;
        }
    }
    if (advertising)         flags |= 2u;
    if (restart_advertising) flags |= 4u;
    if (terminating)         flags |= 8u;
    if (close_phase)         flags |= 16u;

    p[0] = 1;
    p[1] = flags;
    p[2] = last_hci_reason;
    p[3] = last_local_cause;
    link_put_u32(p + 4, disconnect_count);
    link_put_u32(p + 8, last_disconnect_ms);
    p[12] = last_adv_status;
    p[13] = last_terminate_status;
    p[14] = last_role_state;
    p[15] = advertising_phase;
    link_put_u32(p + 16, advertising_attempts);
    link_put_u32(p + 20, link_ble_now_ms() - last_activity);
    link_put_u16(p + 24, conn);
    link_put_u16(p + 26, conn_interval);
    link_put_u16(p + 28, conn_latency);
    link_put_u16(p + 30, conn_timeout);
    return 38;
}

/* Read negotiated DLE octets from the LL connection context
 * (offsets +452 = effectiveRxOctets, +456 = effectiveTxOctets in libCH59xBLE.a V1.40). */
static void ble_read_effective_dle(uint16_t *tx_octets, uint16_t *rx_octets)
{
    *tx_octets = 27u;
    *rx_octets = 27u;
    if (conn != INVALID_CONNHANDLE) {
        const uint8_t *core = (const uint8_t *)LL_CoreGetCore(conn);
        if (core) {
            *rx_octets = link_get_u16(core + 452u);
            *tx_octets = link_get_u16(core + 456u);
        }
    }
}

/* LINK_EXT (cmd 15): 31B response body with live PHY/MTU/CI/DLE and stream stats. */
static uint16_t build_link_ext(uint8_t *out)
{
    uint8_t *p = out + 6;
    uint32_t blocks = 0;
    uint16_t retries = 0, drops = 0, dle_tx = 27u, dle_rx = 27u;
    uint8_t last_err = 0;
    uint16_t mtu = (conn == INVALID_CONNHANDLE) ? 23u : ATT_GetMTU(conn);
    uint8_t flags = (uint8_t)((large_notify_enabled ? 1u : 0u) |
                              (param_update_sent ? 2u : 0u) |
                              (phy_update_sent ? 4u : 0u) |
                              (phy_event_seen ? 8u : 0u));

    memset(out, 0, 31);
    out[0] = BLE_RSP_LINK_EXT;
    link_ble_programmer_get_stream_stats(&blocks, &retries, &drops, &last_err);
    ble_read_effective_dle(&dle_tx, &dle_rx);

    p[0] = 1u;
    p[1] = conn_tx_phy;
    p[2] = conn_rx_phy;
    p[3] = flags;
    link_put_u16(p + 4, mtu);
    link_put_u16(p + 6, conn_interval);
    link_put_u16(p + 8, link_ble_rx_frame_limit());
    link_put_u32(p + 10, blocks);
    link_put_u16(p + 14, retries);
    link_put_u16(p + 16, drops);
    p[18] = last_err;
    {
        uint16_t nl = ble_notify_payload_limit();
        p[19] = (uint8_t)(nl > 255u ? 255u : nl);
    }
    link_put_u16(p + 20, dle_tx);
    link_put_u16(p + 22, dle_rx);
    p[24] = last_dle_status;
    return 31;
}

uint8_t link_ble_usb_diag(uint8_t *out, uint8_t capacity)
{
    uint32_t role = 0;
    uint8_t enabled = 0;

    if (!out || capacity < 52u) {
        return 0;
    }
    out[0] = 0x84u;
    out[1] = 1u;
    build_link_status(out + 2);
    live_role_status = GAPRole_GetParameter(GAPROLE_STATE, &role);
    live_adv_query_status = GAPRole_GetParameter(GAPROLE_ADVERT_ENABLED, &enabled);
    live_role_state = (uint8_t)(role & GAPROLE_STATE_ADV_MASK);
    live_adv_enabled = enabled;
    out[40] = live_role_state;
    out[41] = live_adv_enabled;
    out[42] = live_role_status;
    out[43] = live_adv_query_status;
    out[44] = advertising_phase;
    out[45] = restart_advertising;
    out[46] = (conn != INVALID_CONNHANDLE) ? linkDB_Up(conn) : 0u;
    out[47] = close_phase;
    link_put_u32(out + 48, main_poll_count);
    return 52;
}

uint8_t link_ble_usb_rx_diag(uint8_t *out, uint8_t capacity)
{
    if (!out || capacity < 64u) {
        return 0;
    }
    memset(out, 0, 64);
    out[0] = 0x85u;
    out[1] = 1u;
    out[2] = 64u;
    memcpy(out + 4, rx_error, sizeof(rx_error));
    link_put_u16(out + 36, conn);
    link_put_u16(out + 38, rx_len);
    link_put_u16(out + 40, rx_total);
    link_put_u16(out + 42, rx_seq);
    link_put_u16(out + 44, last_seq);
    link_put_u16(out + 46, tx_len);
    link_put_u16(out + 48, tx_offset);
    link_put_u16(out + 50, rx_request_count);
    link_put_u16(out + 52, rx_command_count);
    out[54] = transport_flags();
    out[55] = close_phase;
    memcpy(out + 56, rx_last_frame, sizeof(rx_last_frame));
    return 64;
}

/* =========================================================================
 * 4. Initialization & Main-Loop Poll Sub-Stages
 * ========================================================================= */

static uint16_t process_event(uint8_t id, uint16_t events)
{
    if (events & SYS_EVENT_MSG) {
        uint8_t *message = tmos_msg_receive(id);
        if (message) {
            tmos_event_hdr_t *hdr = (tmos_event_hdr_t *)message;
            if (hdr->event == GAP_MSG_EVENT) {
                gapRoleEvent_t *ge = (gapRoleEvent_t *)message;
                if (ge->gap.opcode == GAP_PHY_UPDATE_EVENT) {
                    handle_phy_update(ge);
                }
            }
            tmos_msg_deallocate(message);
        }
        return events ^ SYS_EVENT_MSG;
    }
    if (events & BLE_START_EVENT) {
        bStatus_t s = GAPRole_PeripheralStartDevice(task_id, &bond_cbs, &role_cbs);
        PRINT("BLE start: %u\r\n", s);
        return events ^ BLE_START_EVENT;
    }
    if (events & BLE_PARAM_UPDATE_EVENT) {
        if (conn != INVALID_CONNHANDLE && !terminating) {
            bStatus_t s = GAPRole_PeripheralConnParamUpdateReq(
                conn, BLE_DESIRED_MIN_CI, BLE_DESIRED_MAX_CI, 0u, BLE_DESIRED_TIMEOUT, task_id);
            if (s == SUCCESS) {
                param_update_sent = 1u;
            }
        }
        return events ^ BLE_PARAM_UPDATE_EVENT;
    }
    if (events & BLE_DLE_UPDATE_EVENT) {
        if (conn != INVALID_CONNHANDLE && !terminating) {
            uint16_t tx_oct = 27u, rx_oct = 27u;
            ble_read_effective_dle(&tx_oct, &rx_oct);
            if (tx_oct < 251u || rx_oct < 251u) {
                last_dle_status = LL_SetDataLength(conn, 251u, 2120u);
                if (++dle_update_attempts < 2u) {
                    tmos_start_task(task_id, BLE_DLE_UPDATE_EVENT, MS1_TO_SYSTEM_TIME(1000u));
                }
            } else {
                last_dle_status = 0u;
            }
        }
        return events ^ BLE_DLE_UPDATE_EVENT;
    }
    if (events & BLE_PHY_UPDATE_EVENT) {
        if (conn != INVALID_CONNHANDLE && !terminating && conn_tx_phy != 2u) {
            bStatus_t s = GAPRole_UpdatePHY(
                conn, 0u, GAP_PHY_BIT_LE_2M, GAP_PHY_BIT_LE_2M, 0u);
            if (s == SUCCESS) {
                phy_update_sent = 1u;
            }
            if (++phy_update_attempts < 2u) {
                tmos_start_task(task_id, BLE_PHY_UPDATE_EVENT, MS1_TO_SYSTEM_TIME(1500u));
            }
        }
        return events ^ BLE_PHY_UPDATE_EVENT;
    }
    return 0;
}

void link_ble_init(void)
{
    uint8_t enable = TRUE;
    uint8_t pair = GAPBOND_PAIRING_MODE_NO_PAIRING;
    uint16_t min_ci = BLE_DESIRED_MIN_CI;
    uint16_t max_ci = BLE_DESIRED_MAX_CI;
    uint16_t adv_int = 160u;
    uint8_t adv_data[] = {
        2, GAP_ADTYPE_FLAGS, GAP_ADTYPE_FLAGS_GENERAL | GAP_ADTYPE_FLAGS_BREDR_NOT_SUPPORTED,
        17, GAP_ADTYPE_128BIT_COMPLETE,
        0x00, 0x00, 0x21, 0x59, 0x3c, 0x2b, 0x54, 0x9e,
        0x6b, 0x4b, 0x7d, 0x6e, 0x01, 0x00, 0x2a, 0x7e
    };
    uint8_t scan_data[] = {
        11, GAP_ADTYPE_LOCAL_NAME_COMPLETE,
        'C', 'H', '5', '9', '2', '-', 'L', 'I', 'N', 'K',
        5, GAP_ADTYPE_SLAVE_CONN_INTERVAL_RANGE,
        (uint8_t)(BLE_DESIRED_MIN_CI & 0xffu), (uint8_t)(BLE_DESIRED_MIN_CI >> 8),
        (uint8_t)(BLE_DESIRED_MAX_CI & 0xffu), (uint8_t)(BLE_DESIRED_MAX_CI >> 8)
    };
    bStatus_t status;

    task_id = TMOS_ProcessEventRegister(process_event);
    GAPRole_SetParameter(GAPROLE_ADVERT_ENABLED, 1, &enable);
    GAPRole_SetParameter(GAPROLE_ADVERT_DATA, sizeof(adv_data), adv_data);
    GAPRole_SetParameter(GAPROLE_SCAN_RSP_DATA, sizeof(scan_data), scan_data);
    GAPRole_SetParameter(GAPROLE_MIN_CONN_INTERVAL, 2, &min_ci);
    GAPRole_SetParameter(GAPROLE_MAX_CONN_INTERVAL, 2, &max_ci);
    GAP_SetParamValue(TGAP_DISC_ADV_INT_MIN, adv_int);
    GAP_SetParamValue(TGAP_DISC_ADV_INT_MAX, adv_int);
    GAPBondMgr_SetParameter(GAPBOND_PERI_PAIRING_MODE, 1, &pair);

    GGS_AddService(GATT_ALL_SERVICES);
    GATTServApp_AddService(GATT_ALL_SERVICES);
    GGS_SetParameter(GGS_DEVICE_NAME_ATT, 10, "CH592-LINK");
    GATTServApp_InitCharCfg(INVALID_CONNHANDLE, cccd);
    linkDB_Register(connection_status_changed);
    status = GATTServApp_RegisterService(attrs, GATT_NUM_ATTRS(attrs), GATT_MAX_ENCRYPT_KEY_SIZE, &service_cbs);
    PRINT("BLE service: %u\r\n", status);
    if (task_id == 0xffu || status != SUCCESS) {
        while (1) {}
    }

    link_ble_programmer_init();
    tmos_set_event(task_id, BLE_START_EVENT);
}

static void ble_poll_advertising_recovery(uint32_t now)
{
    uint8_t enable;
    uint32_t role = 0;

    if (!restart_advertising || conn != INVALID_CONNHANDLE || (int32_t)(now - advertising_due) < 0) {
        return;
    }

    live_role_status = GAPRole_GetParameter(GAPROLE_STATE, &role);
    live_role_state = (uint8_t)(role & GAPROLE_STATE_ADV_MASK);
    advertising_due = now + 100u;

    if (live_role_status == SUCCESS && live_role_state == GAPROLE_ADVERTISING) {
        advertising = 1;
        restart_advertising = 0;
        advertising_phase = 0;
    } else if (live_role_status == SUCCESS &&
               (live_role_state == GAPROLE_WAITING || live_role_state == GAPROLE_STARTED)) {
        if (advertising_phase == 0) {
            /* WCH BLE V1.40 TRUE->TRUE returns SUCCESS without scheduling START;
             * force an explicit disable/enable edge while in an idle role. */
            enable = FALSE;
            last_adv_status = GAPRole_SetParameter(GAPROLE_ADVERT_ENABLED, 1, &enable);
            if (last_adv_status == SUCCESS) {
                advertising_phase = 1;
                advertising_due = now + 10u;
            } else {
                advertising_due = now + 250u;
            }
        } else if (advertising_phase == 1) {
            enable = TRUE;
            advertising_attempts++;
            last_adv_status = GAPRole_SetParameter(GAPROLE_ADVERT_ENABLED, 1, &enable);
            if (last_adv_status == SUCCESS) {
                advertising_phase = 2;
                advertising_deadline = now + 1000u;
            } else {
                advertising_phase = 0;
                advertising_due = now + 250u;
            }
        } else if ((int32_t)(now - advertising_deadline) >= 0) {
            advertising_phase = 0;
            advertising_due = now + 250u;
        }
    }
}

static void ble_poll_disconnect_flow(uint32_t now)
{
    if (conn == INVALID_CONNHANDLE) {
        return;
    }

    if (close_phase && !terminating) {
        if (close_phase == CLOSE_WAIT_ACK && !tx_len) {
            uint32_t grace = ((uint32_t)conn_interval * 15u + 3u) / 4u + 50u;
            if (grace < 100u) grace = 100u;
            if (grace > 500u) grace = 500u;
            close_due = now + grace;
            close_phase = CLOSE_WAIT_CLEANUP;
        }
        if ((close_phase == CLOSE_WAIT_CLEANUP && (int32_t)(now - close_due) >= 0 &&
             link_session_owner() != LINK_OWNER_BLE) ||
            (int32_t)(now - close_deadline) >= 0) {
            begin_termination(TERM_CAUSE_HOST_DISCONNECT, now);
            close_phase = CLOSE_TERMINATING;
        }
    }

    if (!terminating &&
        (invalid_transport ||
         ((rx_len || tx_len || executing) && (uint32_t)(now - last_activity) > 30000u))) {
        uint8_t cause = invalid_transport ? TERM_CAUSE_INVALID_TRANSPORT :
                        rx_len            ? TERM_CAUSE_RX_TIMEOUT :
                        tx_len            ? TERM_CAUSE_TX_TIMEOUT :
                                            TERM_CAUSE_EXEC_TIMEOUT;
        begin_termination(cause, now);
    }

    if (terminating && last_terminate_status != SUCCESS && (int32_t)(now - terminate_due) >= 0) {
        last_terminate_status = GAPRole_TerminateLink(conn);
        terminate_due = now + 250u;
    }
}

static uint16_t build_simple_rsp(uint8_t *out, uint8_t rsp_code, uint8_t status)
{
    memset(out, 0, 6);
    out[0] = rsp_code;
    out[1] = status;
    return 6u;
}

static void ble_dispatch_request(uint32_t now)
{
    if (!request_ready) {
        return;
    }

    if (rx_len >= (1u + BLE_CRC_LEN) && transport_buffer.rx[0] == BLE_CMD_DISCONNECT) {
        uint8_t valid = (rx_len == (1u + BLE_CRC_LEN));
        uint16_t body_len = build_simple_rsp(transport_buffer.tx, BLE_RSP_DISCONNECT, valid ? 0u : 1u);
        request_ready = 0;
        rx_len = rx_total = 0;
        queue_tx_message(body_len, now);
        if (valid) {
            close_phase = CLOSE_WAIT_ACK;
            close_deadline = now + 2000u;
            link_ble_programmer_disconnect();
        }
        return;
    }

    if (rx_len >= (1u + BLE_CRC_LEN) && transport_buffer.rx[0] == BLE_CMD_LINK_STATUS) {
        uint16_t body_len = (rx_len == (1u + BLE_CRC_LEN))
                            ? build_link_status(transport_buffer.tx)
                            : build_simple_rsp(transport_buffer.tx, BLE_RSP_LINK_STATUS, 1u);
        request_ready = 0;
        rx_len = rx_total = 0;
        queue_tx_message(body_len, now);
        return;
    }

    if (rx_len >= (1u + BLE_CRC_LEN) && transport_buffer.rx[0] == BLE_CMD_LINK_EXT) {
        uint16_t body_len;
        if (rx_len == (1u + BLE_CRC_LEN)) {
            body_len = build_link_ext(transport_buffer.tx);
        } else if (rx_len == (5u + BLE_CRC_LEN)) {
            uint16_t min_ci = link_get_u16(transport_buffer.rx + 1);
            uint16_t max_ci = link_get_u16(transport_buffer.rx + 3);
            if (min_ci >= 6u && max_ci >= min_ci && max_ci <= 320u) {
                GAPRole_PeripheralConnParamUpdateReq(conn, min_ci, max_ci, 0u, BLE_DESIRED_TIMEOUT, task_id);
                body_len = build_link_ext(transport_buffer.tx);
            } else {
                body_len = build_simple_rsp(transport_buffer.tx, BLE_RSP_LINK_EXT, 1u);
            }
        } else {
            body_len = build_simple_rsp(transport_buffer.tx, BLE_RSP_LINK_EXT, 1u);
        }
        request_ready = 0;
        rx_len = rx_total = 0;
        queue_tx_message(body_len, now);
        return;
    }

    if (link_ble_programmer_start(transport_buffer.rx, (uint16_t)(rx_len - BLE_CRC_LEN))) {
        request_ready = 0;
        executing = 1;
        rx_len = rx_total = 0;
    }
}

static void ble_flush_notifications(uint32_t now)
{
    uint8_t burst;
    uint16_t max_payload;

    if (!tx_len || (int32_t)(now - notify_retry_due) < 0) {
        return;
    }
    max_payload = ble_notify_payload_limit();

    /* Queue a bounded burst; credits are owned by the BLE stack. */
    for (burst = 0; burst < BLE_NOTIFY_BURST_MAX && tx_len; burst++) {
        attHandleValueNoti_t noti;
        uint16_t count = (uint16_t)(tx_len - tx_offset);
        bStatus_t status;

        if (count > max_payload) {
            count = max_payload;
        }
        noti.handle = attrs[ATTR_TX_VALUE].handle;
        noti.len = (uint16_t)(count + BLE_FRAME_HDR_LEN);
        noti.pValue = GATT_bm_alloc(conn, ATT_HANDLE_VALUE_NOTI, noti.len, NULL, 0);
        if (!noti.pValue) {
            notify_retry_due = now + 1u;
            break;
        }

        link_put_u16(noti.pValue, rx_seq);
        link_put_u16(noti.pValue + 2, tx_offset);
        link_put_u16(noti.pValue + 4, tx_len);
        memcpy(noti.pValue + BLE_FRAME_HDR_LEN, transport_buffer.tx + tx_offset, count);

        status = GATT_Notification(conn, &noti, FALSE);
        if (status == SUCCESS) {
            notify_retry_due = now;
            tx_offset = (uint16_t)(tx_offset + count);
            if (tx_offset == tx_len) {
                tx_len = tx_offset = 0;
            }
        } else {
            GATT_bm_free((gattMsg_t *)&noti, ATT_HANDLE_VALUE_NOTI);
            notify_retry_due = now + 1u;
            break;
        }
    }
}

void link_ble_poll(void)
{
    uint32_t now = link_ble_now_ms();

    main_poll_count++;
    ble_poll_advertising_recovery(now);
    ble_poll_disconnect_flow(now);
    link_ble_programmer_poll();

    if (conn == INVALID_CONNHANDLE || invalid_transport) {
        return;
    }

    ble_dispatch_request(now);

    if (executing && link_ble_programmer_response(transport_buffer.tx, &tx_len)) {
        executing = 0;
        queue_tx_message(tx_len, now);
    }

    ble_flush_notifications(now);
}
