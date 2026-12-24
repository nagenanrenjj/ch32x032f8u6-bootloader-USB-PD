#include <string.h>
#include "ch32x035.h"
#include "debug.h"
#include "ch32x035_usbpd.h"
#include "ch32x035_tim.h"
#include "boot_config.h"
#include "pd_sink.h"
#include "uart.h"

#define PD_MAX_PDO              7u
#define PD_CAP_SLOTS            (PD_MAX_PDO + 1u)
#define PD_EVENT_QUEUE_LEN      16u
#define PD_PPS_KEEPALIVE_MS     2000u
#define PD_MIPPS_TIMEOUT_MS     1000u

/* Persistent lock config in the top page of the bootloader-reserved region,
 * which is never touched by app firmware uploads. */
#define PD_LOCK_FLASH_ADDR      (BL_FLASH_ALIAS + BL_RESERVED_SIZE - BL_PAGE_SIZE)
#define PD_LOCK_MAGIC           0x50444C4Bu /* "PDLK" */

typedef struct {
    uint32_t magic;
    uint32_t magic_inv;
    uint16_t mv;
    uint16_t ma;
    uint8_t is_pps;
    uint8_t locked;
    uint8_t reserved[2];
} pd_lock_cfg_t;

static __attribute__((aligned(4))) uint32_t pd_lock_page[BL_PAGE_SIZE / 4u];

/* MIPPS (Xiaomi private PPS) handshake states, outside WCH's CC_STATUS range */
enum {
    STA_MIPPS_DRSWAP_SEND = 40,
    STA_MIPPS_DRSWAP_WAIT,
    STA_MIPPS_DISC_ID_SEND,
    STA_MIPPS_DISC_ID_WAIT,
    STA_MIPPS_DISC_SVID_SEND,
    STA_MIPPS_DISC_SVID_WAIT,
    STA_MIPPS_VDM1_SEND,
    STA_MIPPS_VDM1_WAIT,
    STA_MIPPS_VDM2_SEND,
    STA_MIPPS_VDM2_WAIT,
    STA_MIPPS_VDM3_SEND,
    STA_MIPPS_VDM3_WAIT,
    STA_MIPPS_VDM4_SEND,
    STA_MIPPS_VDM4_WAIT,
    STA_MIPPS_VDM5_SEND,
    STA_MIPPS_VDM5_WAIT,
    STA_MIPPS_VDM6_SEND,
    STA_MIPPS_VDM6_WAIT,
    STA_MIPPS_VDM7_SEND,
    STA_MIPPS_VDM7_WAIT,
    STA_MIPPS_GETSRC_SEND,
    STA_MIPPS_GETSRC_WAIT,
};

#define IS_MIPPS_VDM_WAIT(s) \
    ((s) >= STA_MIPPS_VDM1_WAIT && (s) <= STA_MIPPS_VDM7_WAIT && \
     ((s) & 1))

#define IS_MIPPS_WAIT(s) \
    ((s) >= STA_MIPPS_DRSWAP_WAIT && (s) <= STA_MIPPS_GETSRC_WAIT && \
     ((s) & 1))

typedef struct {
    uint8_t present;
    uint8_t type;           /* PDO[31:30]: 0 fixed, 1 battery, 2 variable, 3 APDO */
    uint8_t subtype;        /* APDO[29:28]: 0 PPS */
    uint16_t voltage_mv;    /* fixed voltage, or PPS max voltage */
    uint16_t min_voltage_mv;
    uint16_t current_ma;
    uint32_t raw;
} pdo_cap_t;

typedef struct {
    uint8_t type;
    uint8_t arg;
    uint16_t arg2;
    uint8_t pps;
    uint16_t mv;
    uint16_t ma;
} pd_event_t;

typedef struct {
    uint8_t pos;
    uint8_t is_pps;
    uint8_t keepalive;
    uint16_t mv;
    uint16_t ma;
} pd_request_t;

enum {
    EV_CONNECT = 0,
    EV_DISCONNECT,
    EV_CAPS,
    EV_REQ_SENT,
    EV_ACCEPT,
    EV_PS_RDY,
    EV_REJECT,
    EV_WAIT,
    EV_SOFTRESET,
    EV_HRST,
    EV_RX_RESET,
    EV_TIMEOUT,
    EV_UNSUPPORTED,
    EV_MIPPS,
};

static __attribute__((aligned(4))) uint8_t pd_rx_buf[34];
static __attribute__((aligned(4))) uint8_t pd_tx_buf[34];
static uint8_t pd_ack_buf[2];

static PD_CONTROL pd_ctl;
static pdo_cap_t pd_caps[PD_CAP_SLOTS];
static uint8_t pd_cap_count;
static uint8_t pd_fixed_count;
static uint8_t pd_pps_count;
static uint8_t pd_selected_cc;
static pd_request_t pd_requested;
static pd_request_t pd_active;
static pd_request_t pd_pending;
static uint8_t pd_auto_mode;
static uint8_t pd_req_pending;
static uint8_t pd_soft_reset_wait;
static uint8_t pd_pps_active;
static uint32_t pd_pps_last_ms;
static uint8_t pd_mipps_attempted;
static uint8_t pd_mipps_done;
static uint8_t pd_locked;
static pd_lock_cfg_t pd_lock;

static pd_event_t pd_ev_queue[PD_EVENT_QUEUE_LEN];
static uint8_t pd_ev_head;
static uint8_t pd_ev_tail;

static volatile uint32_t pd_ms;
static uint32_t pd_ms_last;
static volatile uint8_t pd_rx_reset_flag;
static uint8_t pd_tmr_ms_dlt;
static uint8_t pd_disc_timer;
static uint8_t pd_disc_cnt;

/* 5V 1A sink capability, as in the WCH sink example */
static const uint8_t sink_cap_tab[4] = {0x64, 0x90, 0x01, 0x36};

/* ---------------- output helpers ---------------- */

static void out_str(const char *s)
{
    uart_send_str(s);
}

static void out_u32(uint32_t v)
{
    char buf[10];
    uint8_t n = 0;

    if (v == 0u) {
        uart_send_byte('0');
        return;
    }
    while (v != 0u && n < sizeof(buf)) {
        buf[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (n != 0u) {
        uart_send_byte((uint8_t)buf[--n]);
    }
}

static void out_hex8(uint8_t v)
{
    static const char hex[] = "0123456789ABCDEF";

    uart_send_byte('0');
    uart_send_byte('x');
    uart_send_byte((uint8_t)hex[v >> 4]);
    uart_send_byte((uint8_t)hex[v & 0x0Fu]);
}

/* ---------------- event queue ---------------- */

static void pd_event(uint8_t type, uint8_t arg, uint16_t arg2)
{
    uint8_t next = (uint8_t)((pd_ev_head + 1u) & (PD_EVENT_QUEUE_LEN - 1u));

    if (next == pd_ev_tail) {
        return;
    }
    pd_ev_queue[pd_ev_head].type = type;
    pd_ev_queue[pd_ev_head].arg = arg;
    pd_ev_queue[pd_ev_head].arg2 = arg2;
    pd_ev_queue[pd_ev_head].pps = 0;
    pd_ev_queue[pd_ev_head].mv = 0;
    pd_ev_queue[pd_ev_head].ma = 0;
    pd_ev_head = next;
}

static void pd_event_req(uint8_t type, const pd_request_t *req, uint8_t status)
{
    uint8_t next = (uint8_t)((pd_ev_head + 1u) & (PD_EVENT_QUEUE_LEN - 1u));

    if (next == pd_ev_tail) {
        return;
    }
    pd_ev_queue[pd_ev_head].type = type;
    pd_ev_queue[pd_ev_head].arg = req->pos;
    pd_ev_queue[pd_ev_head].arg2 = status;
    pd_ev_queue[pd_ev_head].pps = req->is_pps;
    pd_ev_queue[pd_ev_head].mv = req->mv;
    pd_ev_queue[pd_ev_head].ma = req->ma;
    pd_ev_head = next;
}

/* ---------------- timing ---------------- */

uint32_t pd_sink_millis(void)
{
    return pd_ms;
}

uint8_t pd_sink_output_above_5v(void)
{
    return (pd_ctl.Flag.Bit.Connected && pd_active.pos != 0u &&
            pd_active.mv > 5000u) ? 1u : 0u;
}

void TIM2_UP_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

void TIM2_UP_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET) {
        pd_ms++;
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    }
}

/* ---------------- PD PHY ---------------- */

static void pd_rx_mode(void)
{
    USBPD->CONFIG |= PD_ALL_CLR;
    USBPD->CONFIG &= (uint16_t)~PD_ALL_CLR;
    USBPD->CONFIG |= IE_RX_ACT | IE_RX_RESET | PD_DMA_EN;
    USBPD->DMA = (uint16_t)(uint32_t)pd_rx_buf;
    USBPD->CONTROL &= (uint8_t)~PD_TX_EN;
    USBPD->BMC_CLK_CNT = UPD_TMR_RX_48M;
    USBPD->CONTROL |= BMC_START;
    NVIC_EnableIRQ(USBPD_IRQn);
}

static void pd_sink_role_init(void)
{
    pd_ctl.Flag.Bit.PD_Role = 0;
    pd_ctl.Flag.Bit.PR_Role = 0;
    pd_ctl.Flag.Bit.Auto_Ack_PRRole = 0;
    USBPD->PORT_CC1 = CC_CMP_66 | CC_PD;
    USBPD->PORT_CC2 = CC_CMP_66 | CC_PD;
}

static void pd_phy_reset(void)
{
    pd_sink_role_init();
    pd_ctl.Flag.Bit.Stop_Det_Chk = 0;
    pd_ctl.PD_State = STA_IDLE;
    pd_ctl.Flag.Bit.PD_Comm_Succ = 0;
}

static void pd_phy_send_pack(uint8_t mode, uint8_t *pbuf, uint8_t len, uint8_t sop)
{
    if ((USBPD->CONFIG & CC_SEL) == CC_SEL) {
        USBPD->PORT_CC2 |= CC_LVE;
    } else {
        USBPD->PORT_CC1 |= CC_LVE;
    }

    USBPD->BMC_CLK_CNT = UPD_TMR_TX_48M;
    USBPD->DMA = (uint16_t)(uint32_t)pbuf;
    USBPD->TX_SEL = sop;
    USBPD->BMC_TX_SZ = len;
    USBPD->CONTROL |= PD_TX_EN;
    USBPD->STATUS &= (uint8_t)BMC_AUX_INVALID;
    USBPD->CONTROL |= BMC_START;

    if (mode) {
        while ((USBPD->STATUS & IF_TX_END) == 0) {
        }
        USBPD->STATUS |= IF_TX_END;
        if ((USBPD->CONFIG & CC_SEL) == CC_SEL) {
            USBPD->PORT_CC2 &= (uint16_t)~CC_LVE;
        } else {
            USBPD->PORT_CC1 &= (uint16_t)~CC_LVE;
        }

        USBPD->CONFIG |= PD_ALL_CLR;
        USBPD->CONFIG &= (uint16_t)~PD_ALL_CLR;
        USBPD->CONTROL &= (uint8_t)~PD_TX_EN;
        USBPD->DMA = (uint16_t)(uint32_t)pd_rx_buf;
        USBPD->BMC_CLK_CNT = UPD_TMR_RX_48M;
        USBPD->CONTROL |= BMC_START;
    }
}

void USBPD_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

void USBPD_IRQHandler(void)
{
    if (USBPD->STATUS & IF_RX_ACT) {
        USBPD->STATUS |= IF_RX_ACT;
        if ((USBPD->STATUS & MASK_PD_STAT) == PD_RX_SOP0) {
            if (USBPD->BMC_BYTE_CNT >= 6) {
                if ((USBPD->BMC_BYTE_CNT != 6) ||
                    ((pd_rx_buf[0] & 0x1Fu) != DEF_TYPE_GOODCRC)) {
                    Delay_Us(30);
                    pd_ack_buf[0] = (uint8_t)(0x01u | (pd_rx_buf[0] & 0xC0u) |
                                              (pd_ctl.Flag.Bit.PD_Role ? 0x20u : 0u));
                    pd_ack_buf[1] = (uint8_t)((pd_rx_buf[1] & 0x0Eu) |
                                              pd_ctl.Flag.Bit.Auto_Ack_PRRole);
                    USBPD->CONFIG |= IE_TX_END;
                    pd_phy_send_pack(0, pd_ack_buf, 2, UPD_SOP0);
                }
            }
        }
    }
    if (USBPD->STATUS & IF_TX_END) {
        USBPD->PORT_CC1 &= (uint16_t)~CC_LVE;
        USBPD->PORT_CC2 &= (uint16_t)~CC_LVE;
        NVIC_DisableIRQ(USBPD_IRQn);
        pd_ctl.Flag.Bit.Msg_Recvd = 1;
        USBPD->STATUS |= IF_TX_END;
    }
    if (USBPD->STATUS & IF_RX_RESET) {
        USBPD->STATUS |= IF_RX_RESET;
        pd_sink_role_init();
        pd_rx_reset_flag = 1;
    }
}

static void pd_load_header(uint8_t ex, uint8_t msg_type)
{
    pd_tx_buf[0] = msg_type;
    if (pd_ctl.Flag.Bit.PD_Role) {
        pd_tx_buf[0] |= 0x20;
    }
    if (pd_ctl.Flag.Bit.PD_Version) {
        pd_tx_buf[0] |= 0x80;
    } else {
        pd_tx_buf[0] |= 0x40;
    }

    pd_tx_buf[1] = (uint8_t)(pd_ctl.Msg_ID & 0x0Eu);
    if (pd_ctl.Flag.Bit.PR_Role) {
        pd_tx_buf[1] |= 0x01;
    }
    if (ex) {
        pd_tx_buf[1] |= 0x80;
    }
}

static uint8_t pd_send_handle(const uint8_t *pbuf, uint8_t len)
{
    uint8_t pd_tx_trycnt;
    uint8_t cnt;

    if ((len % 4u) != 0u || len > 28u) {
        return DEF_PD_TX_FAIL;
    }

    cnt = (uint8_t)(len >> 2);
    pd_tx_buf[1] |= (uint8_t)(cnt << 4);
    for (cnt = 0; cnt != len; cnt++) {
        pd_tx_buf[2 + cnt] = pbuf[cnt];
    }

    pd_tx_trycnt = 4;
    while (--pd_tx_trycnt) {
        NVIC_DisableIRQ(USBPD_IRQn);
        pd_phy_send_pack(0x01, pd_tx_buf, (uint8_t)(len + 2u), UPD_SOP0);

        cnt = 250;
        while (--cnt) {
            if ((USBPD->STATUS & IF_RX_ACT) == IF_RX_ACT) {
                USBPD->STATUS |= IF_RX_ACT;
                if ((USBPD->BMC_BYTE_CNT == 6) &&
                    ((pd_rx_buf[0] & 0x1Fu) == DEF_TYPE_GOODCRC)) {
                    pd_ctl.Msg_ID = (uint8_t)(pd_ctl.Msg_ID + 2u);
                    break;
                }
            }
            Delay_Us(3);
        }
        if (cnt != 0u) {
            break;
        }
    }

    pd_rx_mode();
    return pd_tx_trycnt ? DEF_PD_TX_OK : DEF_PD_TX_FAIL;
}

/* ---------------- Xiaomi MIPPS handshake ---------------- */

static const uint32_t pd_mipps_vdm1[] = {0x27170101u};
static const uint32_t pd_mipps_vdm2[] = {0x27170103u};
static const uint32_t pd_mipps_vdm3[] = {
    0x27170104u, 0x09604EB9u, 0xAD37E17Bu, 0xD6B2A4F2u, 0xA3515984u};
static const uint32_t pd_mipps_vdm4[] = {
    0x27170105u, 0x7B00768Fu, 0x99722A0Cu, 0xBCD413B2u, 0x6A7B7C56u};
static const uint32_t pd_mipps_vdm5[] = {0x27170106u, 0x00000001u};
static const uint32_t pd_mipps_vdm6[] = {
    0x27170108u, 0xC21EAB20u, 0xD9B9A48Du, 0x62327F59u, 0x1C0788A5u};
static const uint32_t pd_mipps_vdm7[] = {0x27170107u, 0x00000001u};

/* Structured VDM REQ: Discover Identity / Discover SVIDs (SVID 0xFF00) */
static const uint32_t pd_mipps_disc_id = 0xFF008001u;
static const uint32_t pd_mipps_disc_svid = 0xFF008002u;

static uint8_t pd_mipps_send_dos(const uint32_t *dos, uint8_t count)
{
    uint8_t buf[20];
    uint8_t i;

    for (i = 0; i < count; i++) {
        uint32_t d = dos[i];
        buf[i * 4u] = (uint8_t)d;
        buf[i * 4u + 1u] = (uint8_t)(d >> 8);
        buf[i * 4u + 2u] = (uint8_t)(d >> 16);
        buf[i * 4u + 3u] = (uint8_t)(d >> 24);
    }
    pd_load_header(0x00, DEF_TYPE_VENDOR_DEFINED);
    return pd_send_handle(buf, (uint8_t)(count * 4u));
}

static void pd_mipps_fail(uint8_t state)
{
    pd_ctl.PD_State = STA_IDLE;
    pd_ctl.PD_Comm_Timer = 0;
    pd_event(EV_MIPPS, 0, state);
}

static void pd_mipps_after_tx(uint8_t status, uint8_t send_state,
                              CC_STATUS wait_state)
{
    if (status == DEF_PD_TX_OK) {
        pd_ctl.PD_State = wait_state;
        pd_ctl.PD_Comm_Timer = 0;
    } else {
        pd_mipps_fail(send_state);
    }
}

static uint8_t pd_vdm_has_xiaomi_vid(uint8_t num_do)
{
    uint8_t i;

    if (num_do < 2u) {
        return 0;
    }
    for (i = 0; i < (uint8_t)(num_do - 1u); i++) {
        uint32_t vdo = (uint32_t)pd_rx_buf[6u + i * 4u] |
                       ((uint32_t)pd_rx_buf[7u + i * 4u] << 8) |
                       ((uint32_t)pd_rx_buf[8u + i * 4u] << 16) |
                       ((uint32_t)pd_rx_buf[9u + i * 4u] << 24);
        if ((vdo & 0xFFFFu) == 0x2717u ||
            ((vdo >> 16) & 0xFFFFu) == 0x2717u) {
            return 1;
        }
        if (vdo == 0u) {
            break;
        }
    }
    return 0;
}

/* ---------------- CC detection ---------------- */

static uint8_t pd_detect_cc(void)
{
    uint8_t ret = 0;
    uint8_t cmp_cc1 = 0;
    uint8_t cmp_cc2 = 0;

    USBPD->PORT_CC1 &= (uint16_t)~(CC_CMP_Mask | PA_CC_AI);
    USBPD->PORT_CC1 |= CC_CMP_22;
    Delay_Us(2);
    if (USBPD->PORT_CC1 & PA_CC_AI) {
        cmp_cc1 |= bCC_CMP_22;
    }
    USBPD->PORT_CC1 &= (uint16_t)~(CC_CMP_Mask | PA_CC_AI);
    USBPD->PORT_CC1 |= CC_CMP_66;

    USBPD->PORT_CC2 &= (uint16_t)~(CC_CMP_Mask | PA_CC_AI);
    USBPD->PORT_CC2 |= CC_CMP_22;
    Delay_Us(2);
    if (USBPD->PORT_CC2 & PA_CC_AI) {
        cmp_cc2 |= bCC_CMP_22;
    }
    USBPD->PORT_CC2 &= (uint16_t)~(CC_CMP_Mask | PA_CC_AI);
    USBPD->PORT_CC2 |= CC_CMP_66;

    if (USBPD->PORT_CC1 & CC_PD) {
        if (cmp_cc1 & bCC_CMP_22) {
            ret = 1;
        }
        if (cmp_cc2 & bCC_CMP_22) {
            ret = ret ? 1 : 2;
        }
    }
    return ret;
}

static int pd_cc_line_present(void)
{
    int present;

    if (USBPD->CONFIG & CC_SEL) {
        USBPD->PORT_CC2 &= (uint16_t)~(CC_CMP_Mask | PA_CC_AI);
        USBPD->PORT_CC2 |= CC_CMP_22;
        Delay_Us(2);
        present = (USBPD->PORT_CC2 & PA_CC_AI) != 0;
        USBPD->PORT_CC2 &= (uint16_t)~(CC_CMP_Mask | PA_CC_AI);
        USBPD->PORT_CC2 |= CC_CMP_66;
    } else {
        USBPD->PORT_CC1 &= (uint16_t)~(CC_CMP_Mask | PA_CC_AI);
        USBPD->PORT_CC1 |= CC_CMP_22;
        Delay_Us(2);
        present = (USBPD->PORT_CC1 & PA_CC_AI) != 0;
        USBPD->PORT_CC1 &= (uint16_t)~(CC_CMP_Mask | PA_CC_AI);
        USBPD->PORT_CC1 |= CC_CMP_66;
    }
    return present;
}

static void pd_clear_link(void)
{
    pd_ctl.Flag.Bit.Connected = 0;
    pd_ctl.PD_State = STA_IDLE;
    pd_ctl.Flag.Bit.Stop_Det_Chk = 0;
    pd_ctl.PD_Comm_Timer = 0;
    pd_ctl.Msg_ID = 0;
    pd_cap_count = 0;
    pd_fixed_count = 0;
    pd_pps_count = 0;
    memset(pd_caps, 0, sizeof(pd_caps));
    memset(&pd_active, 0, sizeof(pd_active));
    memset(&pd_requested, 0, sizeof(pd_requested));
    memset(&pd_pending, 0, sizeof(pd_pending));
    pd_req_pending = 0;
    pd_soft_reset_wait = 0;
    pd_pps_active = 0;
    pd_mipps_attempted = 0;
    pd_mipps_done = 0;
    pd_ctl.Flag.Bit.PD_Role = 0;
}

static void pd_det_proc(void)
{
    uint8_t status;

    if (pd_ctl.Flag.Bit.Connected) {
        return;
    }

    status = pd_detect_cc();
    if (status == 0u) {
        pd_ctl.Det_Cnt = 0;
        return;
    }
    pd_ctl.Det_Cnt++;
    if (pd_ctl.Det_Cnt < 5u) {
        return;
    }

    pd_ctl.Det_Cnt = 0;
    pd_ctl.Flag.Bit.Connected = 1;
    pd_ctl.Flag.Bit.Stop_Det_Chk = 0;
    pd_ctl.PD_State = STA_SRC_CONNECT;
    pd_ctl.PD_Comm_Timer = 0;
    pd_ctl.Err_Op_Cnt = 0;
    pd_selected_cc = status;
    pd_disc_timer = 0;
    pd_disc_cnt = 0;

    if (status == 1u) {
        USBPD->CONFIG &= (uint16_t)~CC_SEL;
    } else {
        USBPD->CONFIG |= CC_SEL;
    }
    pd_event(EV_CONNECT, status, 0);
}

static void pd_disc_check(uint8_t dt)
{
    if (!pd_ctl.Flag.Bit.Connected) {
        pd_disc_timer = 0;
        pd_disc_cnt = 0;
        return;
    }
    if (pd_ctl.PD_State != STA_IDLE) {
        pd_disc_timer = 0;
        pd_disc_cnt = 0;
        return;
    }

    pd_disc_timer = (uint8_t)(pd_disc_timer + dt);
    if (pd_disc_timer < 20u) {
        return;
    }
    pd_disc_timer = 0;

    if (pd_cc_line_present()) {
        pd_disc_cnt = 0;
        return;
    }
    if (pd_disc_cnt < 255u) {
        pd_disc_cnt++;
    }
    if (pd_disc_cnt >= 5u) {
        pd_disc_cnt = 0;
        pd_clear_link();
        pd_event(EV_DISCONNECT, 0, 0);
    }
}

/* ---------------- PD protocol ---------------- */

static void pd_parse_src_cap(void)
{
    uint8_t i;
    uint8_t count = (uint8_t)((pd_rx_buf[1] >> 4) & 0x07u);

    if (count > PD_MAX_PDO) {
        count = PD_MAX_PDO;
    }
    memset(pd_caps, 0, sizeof(pd_caps));
    pd_cap_count = count;
    pd_fixed_count = 0;
    pd_pps_count = 0;

    for (i = 0; i < count; i++) {
        const uint8_t *p = &pd_rx_buf[2u + 4u * i];
        uint32_t raw = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                       ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
        uint8_t type = (uint8_t)(raw >> 30);
        uint8_t subtype = (uint8_t)((raw >> 28) & 0x03u);
        uint8_t slot = (uint8_t)(i + 1u);

        pd_caps[slot].present = 1;
        pd_caps[slot].type = type;
        pd_caps[slot].subtype = subtype;
        pd_caps[slot].raw = raw;
        if (type == 0u) {
            pd_caps[slot].voltage_mv = (uint16_t)(((raw >> 10) & 0x3FFu) * 50u);
            pd_caps[slot].current_ma = (uint16_t)((raw & 0x3FFu) * 10u);
            pd_fixed_count++;
        } else if (type == 3u && subtype == 0u) {
            /* PPS APDO: max voltage 8b@17 (100mV), min voltage 9b@8
             * (100mV), max current 8b@0 (50mA). */
            pd_caps[slot].voltage_mv = (uint16_t)(((raw >> 17) & 0xFFu) * 100u);
            pd_caps[slot].min_voltage_mv = (uint16_t)(((raw >> 8) & 0x1FFu) * 100u);
            pd_caps[slot].current_ma = (uint16_t)((raw & 0x7Fu) * 50u);
            pd_pps_count++;
        }
    }
}

static uint8_t pd_find_max_pos(void)
{
    uint8_t i;
    uint8_t pos = 0;
    uint16_t max_v = 0;
    uint16_t max_c = 0;

    for (i = 1u; i <= PD_MAX_PDO; i++) {
        if (!pd_caps[i].present || pd_caps[i].type != 0u) {
            continue;
        }
        if (pd_caps[i].voltage_mv > max_v ||
            (pd_caps[i].voltage_mv == max_v && pd_caps[i].current_ma > max_c)) {
            max_v = pd_caps[i].voltage_mv;
            max_c = pd_caps[i].current_ma;
            pos = i;
        }
    }
    return pos;
}

static uint8_t pd_find_min_pos(void)
{
    uint8_t i;
    uint8_t pos = 0;
    uint16_t min_v = 0xFFFFu;

    for (i = 1u; i <= PD_MAX_PDO; i++) {
        if (!pd_caps[i].present || pd_caps[i].type != 0u) {
            continue;
        }
        if (pd_caps[i].voltage_mv < min_v) {
            min_v = pd_caps[i].voltage_mv;
            pos = i;
        }
    }
    return pos;
}

static uint8_t pd_find_pps_pos(uint32_t mv, uint32_t *clamped_mv)
{
    uint8_t i;
    uint8_t best = 0;
    uint32_t best_diff = 0xFFFFFFFFu;
    uint32_t best_cur = 0;
    uint32_t best_mv = mv;

    for (i = 1u; i <= PD_MAX_PDO; i++) {
        uint32_t diff;
        uint32_t out;

        if (!pd_caps[i].present || pd_caps[i].type != 3u ||
            pd_caps[i].subtype != 0u) {
            continue;
        }
        if (mv < pd_caps[i].min_voltage_mv) {
            out = pd_caps[i].min_voltage_mv;
            diff = (uint32_t)pd_caps[i].min_voltage_mv - mv;
        } else if (mv > pd_caps[i].voltage_mv) {
            out = pd_caps[i].voltage_mv;
            diff = mv - (uint32_t)pd_caps[i].voltage_mv;
        } else {
            out = mv;
            diff = 0;
        }
        if (diff < best_diff ||
            (diff == best_diff && best != 0 &&
             pd_caps[i].current_ma > best_cur)) {
            best_diff = diff;
            best_cur = pd_caps[i].current_ma;
            best = i;
            best_mv = out;
        }
    }
    if (best != 0u && clamped_mv != 0) {
        *clamped_mv = best_mv;
    }
    return best;
}

static uint8_t pd_find_exact_fixed_pos(uint32_t mv)
{
    uint8_t i;

    for (i = 1u; i <= PD_MAX_PDO; i++) {
        if (pd_caps[i].present && pd_caps[i].type == 0u &&
            pd_caps[i].voltage_mv == mv) {
            return i;
        }
    }
    return 0;
}

/* ---------------- persistent voltage lock ---------------- */

static void pd_lock_load(void)
{
    const pd_lock_cfg_t *cfg = (const pd_lock_cfg_t *)PD_LOCK_FLASH_ADDR;

    if (cfg->magic == PD_LOCK_MAGIC &&
        cfg->magic_inv == (uint32_t)~PD_LOCK_MAGIC &&
        cfg->locked == 1u && cfg->mv >= 5000u && cfg->mv <= 50000u) {
        pd_lock = *cfg;
        pd_locked = 1u;
    } else {
        memset(&pd_lock, 0, sizeof(pd_lock));
        pd_locked = 0u;
    }
}

static int pd_lock_save(void)
{
    const pd_lock_cfg_t *rd = (const pd_lock_cfg_t *)PD_LOCK_FLASH_ADDR;
    FLASH_Status status;

    memset(pd_lock_page, 0xFF, sizeof(pd_lock_page));
    memcpy(pd_lock_page, &pd_lock, sizeof(pd_lock));

    __disable_irq();
    status = FLASH_ROM_ERASE(PD_LOCK_FLASH_ADDR, BL_PAGE_SIZE);
    if (status == FLASH_COMPLETE) {
        status = FLASH_ROM_WRITE(PD_LOCK_FLASH_ADDR, pd_lock_page, BL_PAGE_SIZE);
    }
    __enable_irq();

    if (status != FLASH_COMPLETE) {
        return -1;
    }
    return memcmp(rd, &pd_lock, sizeof(pd_lock)) == 0 ? 0 : -1;
}

static int pd_lock_clear(void)
{
    FLASH_Status status;

    __disable_irq();
    status = FLASH_ROM_ERASE(PD_LOCK_FLASH_ADDR, BL_PAGE_SIZE);
    __enable_irq();
    return status == FLASH_COMPLETE ? 0 : -1;
}

static uint8_t pd_build_locked_request(pd_request_t *req)
{
    if (!pd_locked) {
        return 0u;
    }
    if (pd_lock.is_pps) {
        uint32_t out_mv = 0;
        uint8_t pos = pd_find_pps_pos(pd_lock.mv, &out_mv);

        if (pos == 0u || out_mv != pd_lock.mv) {
            return 0u;
        }
        req->pos = pos;
        req->is_pps = 1u;
        req->mv = (uint16_t)out_mv;
        req->ma = pd_lock.ma;
    } else {
        uint8_t pos = pd_find_exact_fixed_pos(pd_lock.mv);

        if (pos == 0u) {
            return 0u;
        }
        req->pos = pos;
        req->is_pps = 0u;
        req->mv = pd_caps[pos].voltage_mv;
        req->ma = pd_caps[pos].current_ma;
    }
    req->keepalive = 0u;
    return 1u;
}

static int pd_locked_deny(void)
{
    if (!pd_locked) {
        return 0;
    }
    out_str("[PD] locked, send unlock first\r\n");
    return 1;
}

static int pd_request_is_valid(const pd_request_t *req)
{
    if (req->pos == 0u || req->pos > PD_MAX_PDO ||
        !pd_caps[req->pos].present) {
        return 0;
    }
    if (req->is_pps) {
        return pd_caps[req->pos].type == 3u &&
               pd_caps[req->pos].subtype == 0u;
    }
    return pd_caps[req->pos].type == 0u;
}

static void pd_send_request(const pd_request_t *req)
{
    uint8_t buf[4];
    uint8_t status;
    uint32_t pos = req->pos;
    uint32_t rdo;
    pd_request_t sent;

    if (!pd_request_is_valid(req)) {
        return;
    }

    if (req->is_pps) {
        uint32_t mv = req->mv;
        uint32_t ma = req->ma;
        uint32_t v20;
        uint32_t c50;

        if (mv < pd_caps[pos].min_voltage_mv) {
            mv = pd_caps[pos].min_voltage_mv;
        }
        if (mv > pd_caps[pos].voltage_mv) {
            mv = pd_caps[pos].voltage_mv;
        }
        v20 = (mv + 10u) / 20u;
        if (v20 == 0u) {
            v20 = 1u;
        }
        if (v20 > 0x7FFu) {
            v20 = 0x7FFu;
        }

        if (ma == 0u || ma > pd_caps[pos].current_ma) {
            ma = pd_caps[pos].current_ma;
        }
        c50 = (ma + 25u) / 50u;
        if (c50 == 0u) {
            c50 = 1u;
        }
        if (c50 > 0x7Fu) {
            c50 = 0x7Fu;
        }

        rdo = ((uint32_t)pos << 28) | ((v20 & 0x7FFu) << 9) |
              (c50 & 0x7Fu);
        sent.pos = (uint8_t)pos;
        sent.is_pps = 1;
        sent.mv = (uint16_t)(v20 * 20u);
        sent.ma = (uint16_t)(c50 * 50u);
        sent.keepalive = req->keepalive ? 1u : 0u;
    } else {
        uint32_t cur = pd_caps[pos].raw & 0x3FFu;

        rdo = ((uint32_t)pos << 28) | (cur << 10) | cur;
        sent.pos = (uint8_t)pos;
        sent.is_pps = 0;
        sent.mv = pd_caps[pos].voltage_mv;
        sent.ma = pd_caps[pos].current_ma;
        sent.keepalive = 0;
    }

    buf[0] = (uint8_t)rdo;
    buf[1] = (uint8_t)(rdo >> 8);
    buf[2] = (uint8_t)(rdo >> 16);
    buf[3] = (uint8_t)(rdo >> 24);

    pd_load_header(0x00, DEF_TYPE_REQUEST);
    status = pd_send_handle(buf, 4u);
    pd_requested = sent;
    if (status == DEF_PD_TX_OK) {
        pd_ctl.PD_State = STA_RX_ACCEPT_WAIT;
    } else {
        pd_ctl.PD_State = STA_TX_SOFTRST;
    }
    pd_ctl.PD_Comm_Timer = 0;
    pd_ctl.Err_Op_Cnt = 0;
    if (!req->keepalive) {
        pd_event_req(EV_REQ_SENT, &sent, status);
    }
}

static void pd_main_proc(void)
{
    uint8_t status;
    uint8_t pd_header;
    uint8_t num_do;

    pd_ctl.PD_BusIdle_Timer = (uint16_t)(pd_ctl.PD_BusIdle_Timer + pd_tmr_ms_dlt);

    switch ((uint8_t)pd_ctl.PD_State) {
    case STA_SRC_CONNECT:
        pd_ctl.PD_Comm_Timer = (uint16_t)(pd_ctl.PD_Comm_Timer + pd_tmr_ms_dlt);
        if (pd_ctl.PD_Comm_Timer > 999u) {
            if (++pd_ctl.Err_Op_Cnt > 5u) {
                pd_ctl.Err_Op_Cnt = 0;
                pd_ctl.Flag.Bit.Connected = 0;
                pd_ctl.PD_State = STA_IDLE;
                memset(pd_caps, 0, sizeof(pd_caps));
                pd_cap_count = 0;
                pd_fixed_count = 0;
                pd_pps_count = 0;
            } else {
                pd_ctl.PD_State = STA_TX_SOFTRST;
            }
            pd_ctl.PD_Comm_Timer = 0;
        }
        break;

    case STA_RX_ACCEPT_WAIT:
    case STA_RX_PS_RDY_WAIT:
        pd_ctl.PD_Comm_Timer = (uint16_t)(pd_ctl.PD_Comm_Timer + pd_tmr_ms_dlt);
        if (pd_ctl.PD_Comm_Timer > 499u) {
            pd_ctl.Flag.Bit.Stop_Det_Chk = 0;
            pd_ctl.PD_State = STA_TX_SOFTRST;
            pd_ctl.PD_Comm_Timer = 0;
            pd_req_pending = 0;
            pd_event(EV_TIMEOUT, 0, 0);
        }
        break;

    case STA_RX_PS_RDY:
        if (!pd_mipps_attempted) {
            pd_mipps_attempted = 1;
            pd_ctl.PD_State = (CC_STATUS)STA_MIPPS_DRSWAP_SEND;
            pd_ctl.PD_Comm_Timer = 0;
        } else {
            pd_ctl.PD_State = STA_IDLE;
        }
        break;

    case STA_TX_SOFTRST:
        pd_load_header(0x00, DEF_TYPE_SOFT_RESET);
        status = pd_send_handle(0, 0);
        if (status == DEF_PD_TX_OK) {
            pd_ctl.PD_State = STA_IDLE;
            pd_soft_reset_wait = 1;
        } else {
            pd_ctl.PD_State = STA_TX_HRST;
        }
        pd_ctl.PD_Comm_Timer = 0;
        pd_event(EV_SOFTRESET, status == DEF_PD_TX_OK ? 0 : 1, 0);
        break;

    case STA_TX_HRST:
        pd_event(EV_HRST, 0, 0);
        pd_ctl.Flag.Bit.Stop_Det_Chk = 1;
        pd_phy_send_pack(0x01, 0, 0, UPD_HARD_RESET);
        pd_rx_mode();
        pd_ctl.Msg_ID = 0;
        pd_ctl.PD_State = STA_IDLE;
        pd_ctl.PD_Comm_Timer = 0;
        pd_ctl.Err_Op_Cnt = 0;
        pd_ctl.Flag.Bit.PD_Role = 0;
        pd_mipps_attempted = 0;
        break;

    case STA_MIPPS_DRSWAP_SEND:
        pd_load_header(0x00, DEF_TYPE_DR_SWAP);
        status = pd_send_handle(0, 0);
        pd_mipps_after_tx(status, STA_MIPPS_DRSWAP_SEND,
                          (CC_STATUS)STA_MIPPS_DRSWAP_WAIT);
        break;

    case STA_MIPPS_DISC_ID_SEND:
        status = pd_mipps_send_dos(&pd_mipps_disc_id, 1u);
        pd_mipps_after_tx(status, STA_MIPPS_DISC_ID_SEND,
                          (CC_STATUS)STA_MIPPS_DISC_ID_WAIT);
        break;

    case STA_MIPPS_DISC_SVID_SEND:
        status = pd_mipps_send_dos(&pd_mipps_disc_svid, 1u);
        pd_mipps_after_tx(status, STA_MIPPS_DISC_SVID_SEND,
                          (CC_STATUS)STA_MIPPS_DISC_SVID_WAIT);
        break;

    case STA_MIPPS_VDM1_SEND:
        status = pd_mipps_send_dos(pd_mipps_vdm1, 1u);
        pd_mipps_after_tx(status, STA_MIPPS_VDM1_SEND,
                          (CC_STATUS)STA_MIPPS_VDM1_WAIT);
        break;

    case STA_MIPPS_VDM2_SEND:
        status = pd_mipps_send_dos(pd_mipps_vdm2, 1u);
        pd_mipps_after_tx(status, STA_MIPPS_VDM2_SEND,
                          (CC_STATUS)STA_MIPPS_VDM2_WAIT);
        break;

    case STA_MIPPS_VDM3_SEND:
        status = pd_mipps_send_dos(pd_mipps_vdm3, 5u);
        pd_mipps_after_tx(status, STA_MIPPS_VDM3_SEND,
                          (CC_STATUS)STA_MIPPS_VDM3_WAIT);
        break;

    case STA_MIPPS_VDM4_SEND:
        status = pd_mipps_send_dos(pd_mipps_vdm4, 5u);
        pd_mipps_after_tx(status, STA_MIPPS_VDM4_SEND,
                          (CC_STATUS)STA_MIPPS_VDM4_WAIT);
        break;

    case STA_MIPPS_VDM5_SEND:
        status = pd_mipps_send_dos(pd_mipps_vdm5, 2u);
        pd_mipps_after_tx(status, STA_MIPPS_VDM5_SEND,
                          (CC_STATUS)STA_MIPPS_VDM5_WAIT);
        break;

    case STA_MIPPS_VDM6_SEND:
        status = pd_mipps_send_dos(pd_mipps_vdm6, 5u);
        pd_mipps_after_tx(status, STA_MIPPS_VDM6_SEND,
                          (CC_STATUS)STA_MIPPS_VDM6_WAIT);
        break;

    case STA_MIPPS_VDM7_SEND:
        status = pd_mipps_send_dos(pd_mipps_vdm7, 2u);
        pd_mipps_after_tx(status, STA_MIPPS_VDM7_SEND,
                          (CC_STATUS)STA_MIPPS_VDM7_WAIT);
        break;

    case STA_MIPPS_GETSRC_SEND:
        pd_load_header(0x00, DEF_TYPE_GET_SRC_CAP);
        status = pd_send_handle(0, 0);
        pd_mipps_after_tx(status, STA_MIPPS_GETSRC_SEND,
                          (CC_STATUS)STA_MIPPS_GETSRC_WAIT);
        break;

    case STA_MIPPS_DRSWAP_WAIT:
    case STA_MIPPS_DISC_ID_WAIT:
    case STA_MIPPS_DISC_SVID_WAIT:
    case STA_MIPPS_VDM1_WAIT:
    case STA_MIPPS_VDM2_WAIT:
    case STA_MIPPS_VDM3_WAIT:
    case STA_MIPPS_VDM4_WAIT:
    case STA_MIPPS_VDM5_WAIT:
    case STA_MIPPS_VDM6_WAIT:
    case STA_MIPPS_VDM7_WAIT:
    case STA_MIPPS_GETSRC_WAIT:
        pd_ctl.PD_Comm_Timer = (uint16_t)(pd_ctl.PD_Comm_Timer + pd_tmr_ms_dlt);
        if (pd_ctl.PD_Comm_Timer >= PD_MIPPS_TIMEOUT_MS) {
            uint8_t st = (uint8_t)pd_ctl.PD_State;
            pd_mipps_fail(st);
        }
        break;

    default:
        break;
    }

    if (pd_ctl.Flag.Bit.Msg_Recvd) {
        pd_ctl.Adapter_Idle_Cnt = 0;
        pd_header = (uint8_t)(pd_rx_buf[0] & 0x1Fu);
        num_do = (uint8_t)((pd_rx_buf[1] >> 4) & 0x07u);

        switch (pd_header) {
        case DEF_TYPE_SRC_CAP: {
            pd_request_t req;
            uint8_t have_req = 0;
            uint8_t was_getsrc =
                (pd_ctl.PD_State == (CC_STATUS)STA_MIPPS_GETSRC_WAIT);

            Delay_Ms(5);
            pd_ctl.Flag.Bit.Stop_Det_Chk = 0;
            pd_ctl.Err_Op_Cnt = 0;
            pd_soft_reset_wait = 0;
            if ((pd_rx_buf[0] & 0xC0u) == 0x80u) {
                pd_ctl.Flag.Bit.PD_Version = 1;
            } else if ((pd_rx_buf[0] & 0xC0u) == 0x40u) {
                pd_ctl.Flag.Bit.PD_Version = 0;
            }
            pd_parse_src_cap();
            memset(&pd_active, 0, sizeof(pd_active));
            pd_pps_active = 0;
            pd_ctl.PD_State = STA_IDLE;
            pd_ctl.PD_Comm_Timer = 0;
            if (was_getsrc) {
                pd_mipps_done = 1;
                pd_event(EV_MIPPS, 1, 0);
            }
            pd_event(EV_CAPS, 0, 0);

            if (pd_locked &&
                pd_build_locked_request(&req)) {
                have_req = 1;
            }
            if (!have_req && pd_req_pending) {
                pd_req_pending = 0;
                req = pd_pending;
                if (pd_request_is_valid(&req)) {
                    have_req = 1;
                }
            }
            if (!have_req) {
                uint8_t pos = pd_auto_mode ? pd_find_max_pos() :
                                            pd_find_min_pos();
                if (pos != 0u) {
                    req.pos = pos;
                    req.is_pps = 0;
                    req.mv = pd_caps[pos].voltage_mv;
                    req.ma = pd_caps[pos].current_ma;
                    req.keepalive = 0;
                    have_req = 1;
                }
            }
            if (have_req) {
                pd_send_request(&req);
            }
            break;
        }

        case DEF_TYPE_ACCEPT:
            if (pd_ctl.PD_State == (CC_STATUS)STA_MIPPS_DRSWAP_WAIT) {
                pd_ctl.Flag.Bit.PD_Role = 1;
                pd_ctl.PD_State = (CC_STATUS)STA_MIPPS_DISC_ID_SEND;
                pd_ctl.PD_Comm_Timer = 0;
            } else if (pd_soft_reset_wait) {
                pd_soft_reset_wait = 0;
                pd_ctl.PD_State = STA_IDLE;
                pd_ctl.PD_Comm_Timer = 0;
                pd_event(EV_SOFTRESET, 3, 0);
            } else {
                if (!pd_requested.keepalive) {
                    pd_event(EV_ACCEPT, 0, 0);
                }
                pd_ctl.PD_State = STA_RX_PS_RDY_WAIT;
                pd_ctl.PD_Comm_Timer = 0;
            }
            break;

        case DEF_TYPE_PS_RDY:
            pd_active = pd_requested;
            pd_active.keepalive = 0;
            if (pd_active.is_pps) {
                pd_pps_active = 1;
                pd_pps_last_ms = pd_ms;
            } else {
                pd_pps_active = 0;
            }
            if (!pd_requested.keepalive) {
                pd_event_req(EV_PS_RDY, &pd_active, 0);
            }
            pd_ctl.PD_State = STA_RX_PS_RDY;
            break;

        case DEF_TYPE_REJECT:
            if (pd_ctl.PD_State == (CC_STATUS)STA_MIPPS_DRSWAP_WAIT) {
                uint8_t st = (uint8_t)pd_ctl.PD_State;
                pd_ctl.Flag.Bit.PD_Role = 0;
                pd_mipps_fail(st);
            } else if (IS_MIPPS_WAIT((uint8_t)pd_ctl.PD_State)) {
                uint8_t st = (uint8_t)pd_ctl.PD_State;
                pd_mipps_fail(st);
            } else {
                if (pd_requested.keepalive) {
                    pd_pps_active = 0;
                }
                pd_event_req(EV_REJECT, &pd_requested, 0);
                pd_ctl.PD_State = STA_IDLE;
            }
            break;

        case DEF_TYPE_NOT_SUPPORT:
            if (IS_MIPPS_VDM_WAIT((uint8_t)pd_ctl.PD_State)) {
                uint8_t st = (uint8_t)pd_ctl.PD_State;
                pd_ctl.PD_State = (CC_STATUS)(st + 1u);
                pd_ctl.PD_Comm_Timer = 0;
            } else if (IS_MIPPS_WAIT((uint8_t)pd_ctl.PD_State)) {
                uint8_t st = (uint8_t)pd_ctl.PD_State;
                pd_mipps_fail(st);
            } else {
                pd_event(EV_UNSUPPORTED, pd_header, 0);
            }
            break;

        case DEF_TYPE_WAIT:
            pd_event(EV_WAIT, 0, 0);
            break;

        case DEF_TYPE_GET_SNK_CAP:
            Delay_Ms(1);
            pd_load_header(0x00, DEF_TYPE_SNK_CAP);
            pd_send_handle(sink_cap_tab, 4u);
            break;

        case DEF_TYPE_SOFT_RESET:
            Delay_Ms(1);
            pd_load_header(0x00, DEF_TYPE_ACCEPT);
            pd_send_handle(0, 0);
            pd_ctl.PD_State = STA_IDLE;
            pd_ctl.PD_Comm_Timer = 0;
            pd_ctl.Err_Op_Cnt = 0;
            pd_event(EV_SOFTRESET, 2, 0);
            break;

        case DEF_TYPE_VCONN_SWAP:
            Delay_Ms(1);
            pd_load_header(0x00, DEF_TYPE_REJECT);
            pd_send_handle(0, 0);
            break;

        case DEF_TYPE_VENDOR_DEFINED: {
            uint32_t vdm;
            uint8_t vdm_type;
            uint8_t cmd_type;
            uint8_t cmd;
            uint8_t st = (uint8_t)pd_ctl.PD_State;

            if (num_do == 0u) {
                break;
            }
            vdm = (uint32_t)pd_rx_buf[2] |
                  ((uint32_t)pd_rx_buf[3] << 8) |
                  ((uint32_t)pd_rx_buf[4] << 16) |
                  ((uint32_t)pd_rx_buf[5] << 24);
            vdm_type = (uint8_t)((vdm >> 15) & 1u);
            cmd_type = (uint8_t)((vdm >> 6) & 3u);
            cmd = (uint8_t)(vdm & 0x1Fu);

            if (st == STA_MIPPS_DISC_ID_WAIT) {
                if (vdm_type == 1u && cmd_type == 1u && cmd == 1u) {
                    pd_ctl.PD_State = (CC_STATUS)STA_MIPPS_DISC_SVID_SEND;
                    pd_ctl.PD_Comm_Timer = 0;
                } else if (vdm_type == 0u || cmd_type == 2u) {
                    pd_mipps_fail(st);
                }
            } else if (st == STA_MIPPS_DISC_SVID_WAIT) {
                if (vdm_type == 1u && cmd_type == 1u && cmd == 2u) {
                    pd_ctl.PD_State = (CC_STATUS)(
                        pd_vdm_has_xiaomi_vid(num_do) ?
                        STA_MIPPS_VDM1_SEND : STA_MIPPS_GETSRC_SEND);
                    pd_ctl.PD_Comm_Timer = 0;
                } else if (vdm_type == 0u || cmd_type == 2u) {
                    pd_mipps_fail(st);
                }
            } else if (IS_MIPPS_VDM_WAIT(st)) {
                if (vdm_type == 0u) {
                    pd_ctl.PD_State = (CC_STATUS)(st + 1u);
                    pd_ctl.PD_Comm_Timer = 0;
                } else {
                    pd_mipps_fail(st);
                }
            } else if (vdm_type == 1u && cmd_type == 0u) {
                uint8_t nak[4];
                uint32_t hdr = vdm | 0x80u;

                Delay_Ms(1);
                nak[0] = (uint8_t)hdr;
                nak[1] = (uint8_t)(hdr >> 8);
                nak[2] = (uint8_t)(hdr >> 16);
                nak[3] = (uint8_t)(hdr >> 24);
                pd_load_header(0x00, DEF_TYPE_VENDOR_DEFINED);
                pd_send_handle(nak, 4u);
            }
            break;
        }

        default:
            pd_event(EV_UNSUPPORTED, pd_header, 0);
            break;
        }

        pd_rx_mode();
        pd_ctl.Flag.Bit.Msg_Recvd = 0;
        pd_ctl.PD_BusIdle_Timer = 0;
    }
}

/* ---------------- event output ---------------- */

static void print_caps(void)
{
    uint8_t i;

    if (pd_cap_count == 0u) {
        out_str("[PD] no source capabilities received\r\n");
        return;
    }
    for (i = 1u; i <= PD_MAX_PDO; i++) {
        if (!pd_caps[i].present) {
            continue;
        }
        out_str("[PD] PDO[");
        out_u32(i);
        out_str("] ");
        if (pd_caps[i].type == 0u) {
            out_str("fixed ");
            out_u32(pd_caps[i].voltage_mv);
            out_str("mV ");
            out_u32(pd_caps[i].current_ma);
            out_str("mA\r\n");
        } else if (pd_caps[i].type == 3u && pd_caps[i].subtype == 0u) {
            out_str("PPS ");
            out_u32(pd_caps[i].min_voltage_mv);
            out_str("-");
            out_u32(pd_caps[i].voltage_mv);
            out_str("mV max ");
            out_u32(pd_caps[i].current_ma);
            out_str("mA\r\n");
        } else if (pd_caps[i].type == 3u) {
            out_str("APDO subtype ");
            out_u32(pd_caps[i].subtype);
            out_str(" not supported\r\n");
        } else {
            out_str("type ");
            out_u32(pd_caps[i].type);
            out_str(" not supported\r\n");
        }
    }
}

static void pd_drain_events(void)
{
    while (pd_ev_tail != pd_ev_head) {
        pd_event_t ev = pd_ev_queue[pd_ev_tail];
        pd_ev_tail = (uint8_t)((pd_ev_tail + 1u) & (PD_EVENT_QUEUE_LEN - 1u));

        switch (ev.type) {
        case EV_CONNECT:
            out_str("[PD] Source connected (CC");
            out_u32(ev.arg);
            out_str(")\r\n");
            break;

        case EV_DISCONNECT:
            out_str("[PD] Source disconnected\r\n");
            break;

        case EV_CAPS:
            out_str("[PD] Source capabilities:\r\n");
            print_caps();
            break;

        case EV_REQ_SENT:
            out_str("[PD] Request PDO[");
            out_u32(ev.arg);
            out_str("] ");
            if (ev.pps) {
                out_str("PPS ");
            }
            if (ev.mv != 0u) {
                out_u32(ev.mv);
                out_str("mV ");
                out_u32(ev.ma);
                out_str("mA");
            }
            if (ev.arg2 != DEF_PD_TX_OK) {
                out_str(" (send failed)");
            }
            out_str("\r\n");
            break;

        case EV_ACCEPT:
            out_str("[PD] ACCEPT\r\n");
            break;

        case EV_PS_RDY:
            out_str("[PD] PS_RDY, active PDO[");
            out_u32(ev.arg);
            out_str("] ");
            if (ev.pps) {
                out_str("PPS ");
            }
            out_u32(ev.mv);
            out_str("mV ");
            out_u32(ev.ma);
            out_str("mA\r\n");
            break;

        case EV_REJECT:
            out_str("[PD] REJECT\r\n");
            break;

        case EV_WAIT:
            out_str("[PD] WAIT\r\n");
            break;

        case EV_SOFTRESET:
            if (ev.arg == 2u) {
                out_str("[PD] Source requested Soft Reset\r\n");
            } else if (ev.arg == 3u) {
                out_str("[PD] Soft Reset accepted\r\n");
            } else if (ev.arg == 0u) {
                out_str("[PD] Soft Reset sent\r\n");
            } else {
                out_str("[PD] Soft Reset send failed\r\n");
            }
            break;

        case EV_HRST:
            out_str("[PD] Hard Reset sent\r\n");
            break;

        case EV_RX_RESET:
            out_str("[PD] PHY RX reset\r\n");
            break;

        case EV_TIMEOUT:
            out_str("[PD] Response timeout, recovering\r\n");
            break;

        case EV_UNSUPPORTED:
            out_str("[PD] Unsupported message ");
            out_hex8(ev.arg);
            out_str("\r\n");
            break;

        case EV_MIPPS:
            if (ev.arg == 1u) {
                out_str("[PD] MIPPS handshake applied\r\n");
            } else {
                out_str("[PD] MIPPS handshake failed (state ");
                out_u32(ev.arg2);
                out_str(")\r\n");
            }
            break;

        default:
            break;
        }
    }
}

/* ---------------- serial commands ---------------- */

static int pd_ci_eq(const char *a, const char *b)
{
    while (*a && *b) {
        char ca = *a++;
        char cb = *b++;
        if (ca >= 'A' && ca <= 'Z') {
            ca = (char)(ca + 32);
        }
        if (cb >= 'A' && cb <= 'Z') {
            cb = (char)(cb + 32);
        }
        if (ca != cb) {
            return 0;
        }
    }
    return *a == 0 && *b == 0;
}

static char *pd_next_token(char **p)
{
    char *s = *p;
    char *tok;

    while (*s == ' ' || *s == '\t') {
        s++;
    }
    if (*s == 0) {
        *p = s;
        return 0;
    }
    tok = s;
    while (*s != 0 && *s != ' ' && *s != '\t') {
        s++;
    }
    if (*s != 0) {
        *s++ = 0;
    }
    *p = s;
    return tok;
}

static int pd_parse_uint(const char *s, uint32_t *out)
{
    uint32_t v = 0;
    uint8_t digits = 0;

    while (*s == ' ' || *s == '\t') {
        s++;
    }
    while (*s >= '0' && *s <= '9') {
        v = v * 10u + (uint32_t)(*s - '0');
        if (v > 1000000u) {
            return 0;
        }
        digits++;
        s++;
    }
    while (*s == ' ' || *s == '\t') {
        s++;
    }
    if (digits == 0u || *s != 0) {
        return 0;
    }
    *out = v;
    return 1;
}

static const char *pd_state_name(uint8_t st)
{
    switch (st) {
    case STA_IDLE:
        return "idle";
    case STA_SRC_CONNECT:
        return "waiting-src-cap";
    case STA_RX_ACCEPT_WAIT:
        return "waiting-accept";
    case STA_RX_PS_RDY_WAIT:
        return "waiting-ps-rdy";
    case STA_TX_SOFTRST:
        return "sending-soft-reset";
    case STA_TX_HRST:
        return "sending-hard-reset";
    default:
        if (st >= STA_MIPPS_DRSWAP_SEND && st <= STA_MIPPS_GETSRC_WAIT) {
            return "mipps-handshake";
        }
        return "other";
    }
}

static void pd_print_help(void)
{
    out_str("[PD] commands:\r\n");
    out_str("  help              list commands\r\n");
    out_str("  status            link/state/active PDO\r\n");
    out_str("  caps              print source PDOs (PPS after MIPPS)\r\n");
    out_str("  req <n>           request PDO index n (fixed or PPS max)\r\n");
    out_str("  v <mV>            request exact fixed PDO, else PPS, else nearest\r\n");
    out_str("  pps <mV> [mA]     request PPS/MIPPS voltage (20mV steps), mA optional\r\n");
    out_str("  mipps             re-run Xiaomi MIPPS private handshake\r\n");
    out_str("  lock              lock current voltage for next power-up\r\n");
    out_str("  unlock            clear locked voltage (power-up default 5V)\r\n");
    out_str("  auto [on|off]     optional max-fixed auto request (default off = 5V)\r\n");
    out_str("                    auto on requests highest fixed on attach\r\n");
    out_str("  reset             PD Soft Reset and renegotiate\r\n");
    out_str("  hrst              PD Hard Reset (drops VBUS, MCU reboots)\r\n");
    out_str("  CH32_BOOT         jump to bootloader (raw sequence)\r\n");
}

static void pd_print_status(void)
{
    out_str("[PD] connected: ");
    if (pd_ctl.Flag.Bit.Connected) {
        out_str("yes (CC");
        out_u32(pd_selected_cc);
        out_str(")\r\n");
    } else {
        out_str("no\r\n");
    }
    out_str("[PD] state: ");
    out_str(pd_state_name((uint8_t)pd_ctl.PD_State));
    out_str(" (");
    out_u32((uint32_t)pd_ctl.PD_State);
    out_str(")\r\n");
    out_str("[PD] auto-request: ");
    out_str(pd_auto_mode ? "on" : "off");
    out_str("\r\n");
    out_str("[PD] active: ");
    if (pd_active.pos != 0u && pd_active.pos <= PD_MAX_PDO) {
        out_str("PDO[");
        out_u32(pd_active.pos);
        out_str("] ");
        if (pd_active.is_pps) {
            out_str("PPS ");
        }
        out_u32(pd_active.mv);
        out_str("mV ");
        out_u32(pd_active.ma);
        out_str("mA\r\n");
    } else {
        out_str("none\r\n");
    }
    out_str("[PD] MIPPS: ");
    out_str(pd_mipps_done ? "applied" : "not applied");
    out_str("\r\n");
    out_str("[PD] lock: ");
    if (pd_locked) {
        out_str("on (");
        if (pd_lock.is_pps) {
            out_str("PPS ");
        } else {
            out_str("fixed ");
        }
        out_u32(pd_lock.mv);
        out_str("mV ");
        out_u32(pd_lock.ma);
        out_str("mA)\r\n");
    } else {
        out_str("off\r\n");
    }
    out_str("[PD] caps: ");
    out_u32(pd_cap_count);
    out_str(" PDO(s), ");
    out_u32(pd_fixed_count);
    out_str(" fixed, ");
    out_u32(pd_pps_count);
    out_str(" PPS\r\n");
}

static void pd_queue_request(const pd_request_t *req)
{
    pd_request_t queued = *req;

    queued.keepalive = 0;
    if (!pd_request_is_valid(&queued)) {
        out_str("[PD] invalid request\r\n");
        return;
    }
    if (pd_ctl.PD_State == STA_IDLE) {
        pd_send_request(&queued);
    } else {
        pd_pending = queued;
        pd_req_pending = 1;
        out_str("[PD] busy, request queued\r\n");
    }
}

void pd_sink_cmd(char *line)
{
    char *rest = line;
    char *cmd = pd_next_token(&rest);
    char *arg;
    uint32_t val;
    pd_request_t req;

    if (!cmd) {
        return;
    }

    if (pd_ci_eq(cmd, "help") || pd_ci_eq(cmd, "?")) {
        pd_print_help();
    } else if (pd_ci_eq(cmd, "status")) {
        pd_print_status();
    } else if (pd_ci_eq(cmd, "caps")) {
        if (pd_cap_count == 0u) {
            out_str("[PD] no source capabilities received\r\n");
        } else {
            print_caps();
        }
    } else if (pd_ci_eq(cmd, "req") || pd_ci_eq(cmd, "pdo")) {
        if (pd_locked_deny()) {
            return;
        }
        arg = pd_next_token(&rest);
        if (!arg || !pd_parse_uint(arg, &val) || val < 1u || val > PD_MAX_PDO) {
            out_str("[PD] usage: req <1..7>\r\n");
            return;
        }
        if (!pd_ctl.Flag.Bit.Connected) {
            out_str("[PD] not connected\r\n");
            return;
        }
        if (!pd_caps[val].present) {
            out_str("[PD] PDO[");
            out_u32(val);
            out_str("] not present\r\n");
            return;
        }
        if (pd_caps[val].type != 0u &&
            !(pd_caps[val].type == 3u && pd_caps[val].subtype == 0u)) {
            out_str("[PD] PDO[");
            out_u32(val);
            out_str("] is not fixed or PPS\r\n");
            return;
        }
        req.pos = (uint8_t)val;
        req.is_pps = (pd_caps[val].type == 3u) ? 1u : 0u;
        req.mv = pd_caps[val].voltage_mv;
        req.ma = pd_caps[val].current_ma;
        pd_queue_request(&req);
    } else if (pd_ci_eq(cmd, "v") || pd_ci_eq(cmd, "mv") ||
               pd_ci_eq(cmd, "voltage")) {
        uint8_t i;
        uint8_t best = 0;
        uint8_t pps;
        uint32_t pps_mv = 0;
        uint32_t best_diff = 0xFFFFFFFFu;

        if (pd_locked_deny()) {
            return;
        }
        arg = pd_next_token(&rest);
        if (!arg || !pd_parse_uint(arg, &val) || val == 0u || val > 50000u) {
            out_str("[PD] usage: v <mV>  (e.g. v 20000)\r\n");
            return;
        }
        if (!pd_ctl.Flag.Bit.Connected) {
            out_str("[PD] not connected\r\n");
            return;
        }

        best = pd_find_exact_fixed_pos(val);
        if (best != 0u) {
            req.pos = best;
            req.is_pps = 0;
            req.mv = pd_caps[best].voltage_mv;
            req.ma = pd_caps[best].current_ma;
            pd_queue_request(&req);
            return;
        }

        pps = pd_find_pps_pos(val, &pps_mv);
        if (pps != 0u && pps_mv == val) {
            req.pos = pps;
            req.is_pps = 1;
            req.mv = (uint16_t)val;
            req.ma = pd_caps[pps].current_ma;
            pd_queue_request(&req);
            return;
        }

        for (i = 1u; i <= PD_MAX_PDO; i++) {
            uint32_t diff;
            if (!pd_caps[i].present || pd_caps[i].type != 0u) {
                continue;
            }
            diff = pd_caps[i].voltage_mv >= val ?
                   (uint32_t)pd_caps[i].voltage_mv - val :
                   val - (uint32_t)pd_caps[i].voltage_mv;
            if (diff < best_diff) {
                best_diff = diff;
                best = i;
            }
        }
        if (best != 0u) {
            req.pos = best;
            req.is_pps = 0;
            req.mv = pd_caps[best].voltage_mv;
            req.ma = pd_caps[best].current_ma;
            pd_queue_request(&req);
        } else if (pps != 0u) {
            req.pos = pps;
            req.is_pps = 1;
            req.mv = (uint16_t)pps_mv;
            req.ma = pd_caps[pps].current_ma;
            pd_queue_request(&req);
        } else {
            out_str("[PD] no fixed or PPS PDO available\r\n");
        }
    } else if (pd_ci_eq(cmd, "pps")) {
        uint8_t pos;
        uint32_t out_mv = 0;
        uint32_t ma = 0;

        if (pd_locked_deny()) {
            return;
        }
        arg = pd_next_token(&rest);
        if (!arg || !pd_parse_uint(arg, &val) || val == 0u || val > 50000u) {
            out_str("[PD] usage: pps <mV> [mA]  (e.g. pps 11000 3000)\r\n");
            return;
        }
        arg = pd_next_token(&rest);
        if (arg != 0) {
            if (!pd_parse_uint(arg, &ma) || ma == 0u || ma > 10000u) {
                out_str("[PD] usage: pps <mV> [mA]\r\n");
                return;
            }
        }
        if (!pd_ctl.Flag.Bit.Connected) {
            out_str("[PD] not connected\r\n");
            return;
        }
        pos = pd_find_pps_pos(val, &out_mv);
        if (pos == 0u) {
            out_str("[PD] no PPS APDO available\r\n");
            return;
        }
        if (out_mv != val) {
            out_str("[PD] PPS range ");
            out_u32(pd_caps[pos].min_voltage_mv);
            out_str("-");
            out_u32(pd_caps[pos].voltage_mv);
            out_str("mV, clamped to ");
            out_u32(out_mv);
            out_str("mV\r\n");
        }
        req.pos = pos;
        req.is_pps = 1;
        req.mv = (uint16_t)out_mv;
        req.ma = (ma == 0u || ma > pd_caps[pos].current_ma) ?
                 pd_caps[pos].current_ma : (uint16_t)ma;
        pd_queue_request(&req);
    } else if (pd_ci_eq(cmd, "auto")) {
        if (pd_locked_deny()) {
            return;
        }
        arg = pd_next_token(&rest);
        if (!arg) {
            pd_auto_mode = !pd_auto_mode;
        } else if (pd_ci_eq(arg, "on")) {
            pd_auto_mode = 1;
        } else if (pd_ci_eq(arg, "off")) {
            pd_auto_mode = 0;
        } else {
            out_str("[PD] usage: auto [on|off]\r\n");
            return;
        }
        out_str("[PD] auto-request ");
        out_str(pd_auto_mode ? "on" : "off");
        out_str("\r\n");
        if (pd_auto_mode && pd_ctl.Flag.Bit.Connected) {
            uint8_t pos = pd_find_max_pos();
            if (pos != 0u) {
                req.pos = pos;
                req.is_pps = 0;
                req.mv = pd_caps[pos].voltage_mv;
                req.ma = pd_caps[pos].current_ma;
                pd_queue_request(&req);
            }
        }
    } else if (pd_ci_eq(cmd, "mipps")) {
        if (!pd_ctl.Flag.Bit.Connected) {
            out_str("[PD] not connected\r\n");
            return;
        }
        if (pd_ctl.PD_State != STA_IDLE) {
            out_str("[PD] busy\r\n");
            return;
        }
        pd_mipps_attempted = 1;
        pd_mipps_done = 0;
        pd_ctl.PD_Comm_Timer = 0;
        pd_ctl.PD_State = pd_ctl.Flag.Bit.PD_Role ?
            (CC_STATUS)STA_MIPPS_DISC_ID_SEND :
            (CC_STATUS)STA_MIPPS_DRSWAP_SEND;
        out_str("[PD] starting MIPPS handshake\r\n");
    } else if (pd_ci_eq(cmd, "lock")) {
        if (pd_locked) {
            out_str("[PD] already locked\r\n");
            return;
        }
        if (!pd_ctl.Flag.Bit.Connected) {
            out_str("[PD] not connected\r\n");
            return;
        }
        if (pd_active.pos == 0u || pd_active.mv == 0u) {
            out_str("[PD] no active output to lock\r\n");
            return;
        }
        memset(&pd_lock, 0, sizeof(pd_lock));
        pd_lock.magic = PD_LOCK_MAGIC;
        pd_lock.magic_inv = (uint32_t)~PD_LOCK_MAGIC;
        pd_lock.mv = pd_active.mv;
        pd_lock.ma = pd_active.ma;
        pd_lock.is_pps = pd_active.is_pps ? 1u : 0u;
        pd_lock.locked = 1u;
        if (pd_lock_save() != 0) {
            memset(&pd_lock, 0, sizeof(pd_lock));
            out_str("[PD] lock save failed\r\n");
            return;
        }
        pd_locked = 1u;
        pd_req_pending = 0;
        out_str("[PD] locked ");
        out_str(pd_lock.is_pps ? "PPS " : "fixed ");
        out_u32(pd_lock.mv);
        out_str("mV ");
        out_u32(pd_lock.ma);
        out_str("mA\r\n");
    } else if (pd_ci_eq(cmd, "unlock")) {
        if (!pd_locked) {
            out_str("[PD] not locked\r\n");
            return;
        }
        if (pd_lock_clear() != 0) {
            out_str("[PD] unlock save failed\r\n");
            return;
        }
        pd_locked = 0u;
        memset(&pd_lock, 0, sizeof(pd_lock));
        out_str("[PD] unlocked (power-up default 5V)\r\n");
    } else if (pd_ci_eq(cmd, "reset")) {
        if (!pd_ctl.Flag.Bit.Connected) {
            out_str("[PD] not connected\r\n");
            return;
        }
        pd_req_pending = 0;
        memset(&pd_active, 0, sizeof(pd_active));
        pd_ctl.PD_State = STA_TX_SOFTRST;
        pd_ctl.PD_Comm_Timer = 0;
        out_str("[PD] sending Soft Reset\r\n");
    } else if (pd_ci_eq(cmd, "hrst")) {
        if (!pd_ctl.Flag.Bit.Connected) {
            out_str("[PD] not connected\r\n");
            return;
        }
        pd_req_pending = 0;
        memset(&pd_active, 0, sizeof(pd_active));
        memset(&pd_requested, 0, sizeof(pd_requested));
        pd_ctl.PD_State = STA_TX_HRST;
        pd_ctl.PD_Comm_Timer = 0;
        out_str("[PD] sending Hard Reset\r\n");
    } else {
        out_str("[PD] unknown command, try 'help'\r\n");
    }
}

/* ---------------- init / task ---------------- */

void pd_sink_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    TIM_TimeBaseInitTypeDef tim = {0};

    pd_ev_head = 0;
    pd_ev_tail = 0;
    pd_ms = 0;
    pd_ms_last = 0;
    pd_rx_reset_flag = 0;
    pd_tmr_ms_dlt = 0;
    pd_disc_timer = 0;
    pd_disc_cnt = 0;
    pd_selected_cc = 0;
    memset(&pd_requested, 0, sizeof(pd_requested));
    memset(&pd_active, 0, sizeof(pd_active));
    memset(&pd_pending, 0, sizeof(pd_pending));
    pd_auto_mode = 0;
    pd_req_pending = 0;
    pd_soft_reset_wait = 0;
    pd_pps_active = 0;
    pd_mipps_attempted = 0;
    pd_mipps_done = 0;
    pd_cap_count = 0;
    pd_fixed_count = 0;
    pd_pps_count = 0;
    memset(pd_caps, 0, sizeof(pd_caps));
    memset(&pd_ctl, 0, sizeof(pd_ctl));
    pd_lock_load();

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_USBPD, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_14 | GPIO_Pin_15;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOC, &gpio);

    AFIO->CTLR |= USBPD_IN_HVT | USBPD_PHY_V33;
    USBPD->CONFIG = PD_DMA_EN;
    USBPD->STATUS = BUF_ERR | IF_RX_BIT | IF_RX_BYTE | IF_RX_ACT |
                    IF_RX_RESET | IF_TX_END;

    pd_phy_reset();
    pd_rx_mode();

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    tim.TIM_Period = 1000u - 1u;
    tim.TIM_Prescaler = 48u - 1u;
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    tim.TIM_CounterMode = TIM_CounterMode_Up;
    tim.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM2, &tim);
    TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);
    NVIC_EnableIRQ(TIM2_UP_IRQn);
    TIM_Cmd(TIM2, ENABLE);
}

void pd_sink_deinit(void)
{
    TIM_ITConfig(TIM2, TIM_IT_Update, DISABLE);
    TIM_Cmd(TIM2, DISABLE);
    NVIC_DisableIRQ(TIM2_UP_IRQn);
    NVIC_DisableIRQ(USBPD_IRQn);
    USBPD->CONFIG &= (uint16_t)~(IE_TX_END | IE_RX_ACT | IE_RX_RESET |
                                 IE_RX_BIT | IE_RX_BYTE | IE_PD_IO);
}

void pd_sink_task(void)
{
    uint32_t now = pd_ms;
    uint32_t dt = now - pd_ms_last;

    pd_ms_last = now;
    if (dt > 100u) {
        dt = 100u;
    }
    pd_tmr_ms_dlt = (uint8_t)dt;

    if (pd_rx_reset_flag) {
        pd_rx_reset_flag = 0;
        pd_ctl.Msg_ID = 0;
        memset(&pd_active, 0, sizeof(pd_active));
        memset(&pd_requested, 0, sizeof(pd_requested));
        pd_req_pending = 0;
        pd_soft_reset_wait = 0;
        pd_pps_active = 0;
        pd_mipps_attempted = 0;
        pd_mipps_done = 0;
        pd_event(EV_RX_RESET, 0, 0);
    }

    pd_ctl.Det_Timer = (uint8_t)(pd_ctl.Det_Timer + pd_tmr_ms_dlt);
    if (pd_ctl.Det_Timer > 4u) {
        pd_ctl.Det_Timer = 0;
        pd_det_proc();
    }

    pd_main_proc();

    pd_disc_check(pd_tmr_ms_dlt);

    /* UART output is blocking at 115200 (~87us/byte). Hold log draining while
     * a PD request/response is in flight so ACCEPT/PS_RDY are serviced in time. */
    if (pd_ctl.PD_State == STA_IDLE || pd_ctl.PD_State == STA_SRC_CONNECT) {
        pd_drain_events();
    }

    if (pd_req_pending && pd_ctl.Flag.Bit.Connected &&
        pd_ctl.PD_State == STA_IDLE) {
        pd_request_t req = pd_pending;
        pd_req_pending = 0;
        if (pd_request_is_valid(&req)) {
            pd_send_request(&req);
        }
    }

    if (pd_pps_active && pd_active.is_pps &&
        pd_ctl.Flag.Bit.Connected && pd_ctl.PD_State == STA_IDLE &&
        !pd_req_pending &&
        (uint32_t)(pd_ms - pd_pps_last_ms) >= PD_PPS_KEEPALIVE_MS) {
        pd_request_t keep = pd_active;
        keep.keepalive = 1;
        pd_pps_last_ms = pd_ms;
        pd_send_request(&keep);
    }
}
