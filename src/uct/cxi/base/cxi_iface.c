/**
 * Copyright (c) 2026. ALL RIGHTS RESERVED.
 * See file LICENSE for terms.
 *
 * CXI UCT interface: opens the per-iface libcxi resources (event queues,
 * command queues, domain, PTEs and buffers), runs the progress loop and
 * dispatches its events. Resources are allocated in UCS_CLASS_INIT_FUNC order
 * and destroyed in reverse. The RMA PTEs, one per LAC, are all opened up front
 * so that ep->dfa_rma[] needs no "is it open" check.
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "cxi_am.h"
#include "cxi_amo.h"
#include "cxi_ep.h"
#include "cxi_iface.h"
#include "cxi_lac.h"
#include "cxi_md.h"
#include "cxi_rma.h"
#include "cxi_tag.h"

#include <uct/base/uct_iface.h>
#include <ucs/datastruct/mpool.h>
#include <ucs/debug/log.h>
#include <ucs/debug/memtrack_int.h>
#include <ucs/sys/math.h>
#include <ucs/sys/ptr_arith.h>
#include <ucs/sys/stubs.h>
#include <ucs/sys/string.h>
#include <ucs/sys/topo/base/topo.h>

#include <cassini_user_defs.h>
#include <cxi_prov_hw.h>
#include <sys/mman.h>
#include <errno.h>
#include <string.h>


static const char *uct_cxi_llring_modes[] = {
    [UCT_CXI_LLRING_NEVER]  = "never",
    [UCT_CXI_LLRING_IDLE]   = "idle",
    [UCT_CXI_LLRING_ALWAYS] = "always",
    [UCT_CXI_LLRING_LAST]   = NULL
};

static ucs_config_field_t uct_cxi_iface_config_table[] = {
    {"", "", NULL, ucs_offsetof(uct_cxi_iface_config_t, super),
     UCS_CONFIG_TYPE_TABLE(uct_iface_config_table)},

    {"MAX_BCOPY", "8192", "Maximum payload size in bytes of a bcopy operation.",
     ucs_offsetof(uct_cxi_iface_config_t, max_bcopy), UCS_CONFIG_TYPE_MEMUNITS},

    {"LLRING_MODE", "idle",
     "How send commands reach the NIC:\n"
     " - never  - ring the doorbell; the NIC fetches the commands over PCIe.\n"
     " - idle   - write them to the NIC's low-latency region when no send is\n"
     "            outstanding, else ring the doorbell.\n"
     " - always - always write them to the low-latency region. Commands that\n"
     "            do not fit it are still fetched by doorbell.",
     ucs_offsetof(uct_cxi_iface_config_t, llring_mode),
     UCS_CONFIG_TYPE_ENUM(uct_cxi_llring_modes)},

    {"EQ_ACK_BATCH", "32",
     "Acknowledge consumed RX and TX events to the NIC (an MMIO store) once\n"
     "this many have accumulated, not after every poll that found one.\n"
     "Clamped to the RX queue's spare slots.",
     ucs_offsetof(uct_cxi_iface_config_t, eq_ack_batch), UCS_CONFIG_TYPE_UINT},

    {"ENABLE_RING_BATCHING", "no",
     "Ring the TX command queue once per 16 atomic or put_short posts instead\n"
     "of once per post, while at least 2 sends are in flight. A lone post is\n"
     "still rung at once. Streams of small puts or atomics run up to 3-4\n"
     "times faster.\n"
     "The posts held back (up to 15) are rung by the next progress or flush\n"
     "call, or by the next send of the interface. Leave this off if the\n"
     "application posts puts or atomics and then computes for a long time\n"
     "without progressing or flushing: they are not sent until it does.",
     ucs_offsetof(uct_cxi_iface_config_t, ring_batching), UCS_CONFIG_TYPE_BOOL},

    UCT_IFACE_MPOOL_CONFIG_FIELDS("BCOPY_", 512, 256, 16mb, 2.0,
                                  "bcopy descriptor",
                                  ucs_offsetof(uct_cxi_iface_config_t,
                                               bcopy_mp),
                                  "\nA full pool makes sends return "
                                  "UCS_ERR_NO_RESOURCE; -1 means 512.\n"
                                  "Raise together with TX_OP_MAX_BUFS for many "
                                  "busy endpoints."),

    UCT_IFACE_MPOOL_CONFIG_FIELDS(
            "TX_OP_", 512, 256, 16mb, 2.0, "send-op tracking",
            ucs_offsetof(uct_cxi_iface_config_t, op_mp),
            "\nCompletion tracking for puts, gets, AM and "
            "AMOs; -1 means 512.\n"
            "Raise together with BCOPY_MAX_BUFS for many "
            "busy endpoints."),

    {"RX_EQ_SIZE", "-1",
     "RX event queue depth in events: incoming traffic and PTE state changes.\n"
     "-1 sizes it for FC_ACTIVE_SENDERS peers each using their full\n"
     "FC_MSG_WINDOW (a warning is logged if an explicit value is smaller).\n"
     "Rounded up to whole pages (64 events).",
     ucs_offsetof(uct_cxi_iface_config_t, rx_eq_size), UCS_CONFIG_TYPE_INT},

    {"TX_EQ_SIZE", "-1",
     "TX event queue depth: completions of commands this iface issued. -1\n"
     "resolves to 1024. A send holds a slot until its completion, so this "
     "caps\n"
     "the sends in flight; beyond it sends return UCS_ERR_NO_RESOURCE and "
     "wait\n"
     "on the pending queue.",
     ucs_offsetof(uct_cxi_iface_config_t, tx_eq_size), UCS_CONFIG_TYPE_INT},

    {"EQ_MAX_POLL", "16",
     "Maximum events drained from each EQ per progress call.",
     ucs_offsetof(uct_cxi_iface_config_t, eq_max_poll), UCS_CONFIG_TYPE_UINT},

    {"EQ_RESERVED_SLOTS", "64",
     "RX EQ slots kept free of incoming messages, for PTE state changes and\n"
     "the results of this iface's own target commands.",
     ucs_offsetof(uct_cxi_iface_config_t, eq_reserved_slots),
     UCS_CONFIG_TYPE_UINT},

    {"EQ_DRAIN_PCT", "50",
     "Percentage of the EQ to drain after a drop before re-enabling a "
     "disabled\n"
     "PTE. Re-enabling into a still-full EQ re-triggers the disable.",
     ucs_offsetof(uct_cxi_iface_config_t, eq_drain_pct), UCS_CONFIG_TYPE_UINT},

    {"EQ_FLAP_LIMIT", "5",
     "Maximum disable/re-enable cycles of one PTE within EQ_FLAP_WINDOW "
     "before\n"
     "giving up and leaving it disabled.",
     ucs_offsetof(uct_cxi_iface_config_t, eq_flap_limit), UCS_CONFIG_TYPE_UINT},

    {"EQ_FLAP_WINDOW", "1s", "Time window for EQ_FLAP_LIMIT.",
     ucs_offsetof(uct_cxi_iface_config_t, eq_flap_window),
     UCS_CONFIG_TYPE_TIME},

    {"EQ_DYNAMIC_GROWTH", "y",
     "Double the RX EQ when its fill level crosses EQ_GROW_THRESH_PCT, up to\n"
     "EQ_MAX_LEN, instead of waiting for it to fill and recovering (see\n"
     "EQ_DRAIN_PCT).",
     ucs_offsetof(uct_cxi_iface_config_t, dynamic_eq_growth),
     UCS_CONFIG_TYPE_BOOL},

    {"EQ_GROW_THRESH_PCT", "80",
     "EQ fill percentage that triggers an EQ_DYNAMIC_GROWTH resize.",
     ucs_offsetof(uct_cxi_iface_config_t, eq_grow_thresh_pct),
     UCS_CONFIG_TYPE_UINT},

    {"EQ_MAX_LEN", "65536",
     "Ceiling on EQ_DYNAMIC_GROWTH, in events. Past it, pressure is handled "
     "by\n"
     "PTE recovery.",
     ucs_offsetof(uct_cxi_iface_config_t, eq_max_len), UCS_CONFIG_TYPE_UINT},

    {"AM_RX_NUM_BUFS", "auto",
     "Number of AM receive buffers. Auto sizes the ring for FC_ACTIVE_SENDERS\n"
     "peers each using their full FC_BYTE_WINDOW (a warning is logged if an\n"
     "explicit value is smaller). At most UCT_CXI_AM_RX_NUM_BUFS_MAX.",
     ucs_offsetof(uct_cxi_iface_config_t, am_rx_num_bufs),
     UCS_CONFIG_TYPE_ULUNITS},

    {"AM_RX_BUF_SIZE", "auto",
     "Size of each AM receive buffer in bytes. Auto is the greater of 1 MiB\n"
     "and four times the largest message. Raised to twice the largest message\n"
     "if smaller.",
     ucs_offsetof(uct_cxi_iface_config_t, am_rx_buf_size),
     UCS_CONFIG_TYPE_MEMUNITS},

    {"AM_MAX_ZCOPY", "24k",
     "Largest AM zcopy header + payload in bytes. Raised to TAG_EAGER_MAX "
     "with\n"
     "tag offload, as UCP copies an unexpected eager message into a buffer\n"
     "sized for the largest AM. Larger messages use rendezvous. At most\n"
     "16 MiB - 1.",
     ucs_offsetof(uct_cxi_iface_config_t, am_max_zcopy),
     UCS_CONFIG_TYPE_MEMUNITS},

    {"TAG_ENABLE", "try",
     "Enable hardware tag-matching offload when UCP requests it. \"no\" falls\n"
     "back to software tag matching over AM.",
     ucs_offsetof(uct_cxi_iface_config_t, tag_enable), UCS_CONFIG_TYPE_TERNARY},

    {"TAG_OVERFLOW_NUM_BUFS", "auto",
     "Number of overflow buffers for unexpected tagged messages. Auto sizes "
     "the\n"
     "ring for FC_ACTIVE_SENDERS peers each using their full\n"
     "FC_TAG_BYTE_WINDOW (a warning is logged if an explicit value is\n"
     "smaller). At most UCT_CXI_TAG_OVF_NUM_BUFS_MAX.",
     ucs_offsetof(uct_cxi_iface_config_t, tag_ovf_num_bufs),
     UCS_CONFIG_TYPE_ULUNITS},

    {"TAG_OVERFLOW_BUF_SIZE", "auto",
     "Size of each overflow buffer in bytes. Auto is the greater of 1 MiB and\n"
     "four times TAG_EAGER_MAX. Raised to twice TAG_EAGER_MAX if smaller.",
     ucs_offsetof(uct_cxi_iface_config_t, tag_ovf_buf_size),
     UCS_CONFIG_TYPE_MEMUNITS},

    {"TAG_EAGER_MAX", "24k",
     "Maximum eager tag message in bytes (bcopy is also limited by "
     "MAX_BCOPY).\n"
     "Larger messages use rendezvous. The advertised AM size is raised to at\n"
     "least this (see AM_MAX_ZCOPY). Peers must use the same value.",
     ucs_offsetof(uct_cxi_iface_config_t, tag_eager_max),
     UCS_CONFIG_TYPE_MEMUNITS},

    {"TAG_MAX_OUTSTANDING", "512",
     "Maximum number of simultaneously posted tag receives. At most\n"
     "UCT_CXI_TAG_MAX_OUTSTANDING_MAX.",
     ucs_offsetof(uct_cxi_iface_config_t, tag_max_outstanding),
     UCS_CONFIG_TYPE_UINT},

    {"TAG_FENCE_INTERVAL", "32",
     "Number of posted tag receives between fences. A smaller interval keeps\n"
     "short the list of receives an unexpected message is matched against (at\n"
     "most 512, then receives are matched in software), at the cost of an "
     "event\n"
     "per fence.",
     ucs_offsetof(uct_cxi_iface_config_t, tag_fence_interval),
     UCS_CONFIG_TYPE_UINT},

    {"FC_MSG_WINDOW", "512",
     "Receive event queue slots granted to each peer, shared by AM and tag\n"
     "matching. An AM takes one slot, as does an unexpected eager tag "
     "message;\n"
     "a rendezvous one takes two. At least 2. Without flow control it is the\n"
     "load the queue is sized for.",
     ucs_offsetof(uct_cxi_iface_config_t, fc_msg_window), UCS_CONFIG_TYPE_UINT},

    {"FC_BYTE_WINDOW", "1m",
     "AM receive buffer bytes granted to each peer, in 64-byte units. At "
     "least\n"
     "the largest AM a peer may send. Without flow control it is the load the\n"
     "AM ring is sized for.",
     ucs_offsetof(uct_cxi_iface_config_t, fc_byte_window),
     UCS_CONFIG_TYPE_MEMUNITS},

    {"FC_TAG_BYTE_WINDOW", "512k",
     "Tag overflow buffer bytes granted to each peer, in 64-byte units. At\n"
     "least TAG_EAGER_MAX. A message that matches a posted receive is charged\n"
     "only until its ACK. Without flow control it is the load the overflow "
     "ring\n"
     "is sized for.",
     ucs_offsetof(uct_cxi_iface_config_t, fc_tag_byte_window),
     UCS_CONFIG_TYPE_MEMUNITS},

    {"FC_ACTIVE_SENDERS", "8",
     "Number of peers that may use their full FC_MSG_WINDOW, FC_BYTE_WINDOW "
     "and\n"
     "FC_TAG_BYTE_WINDOW at once. Sizes the AM ring, the tag overflow ring, "
     "the\n"
     "unexpected message table and the RX EQ (unless set explicitly), with "
     "flow\n"
     "control on or off. More senders than this can overrun the rings; PTE\n"
     "recovery is the backstop.",
     ucs_offsetof(uct_cxi_iface_config_t, fc_active_senders),
     UCS_CONFIG_TYPE_UINT},

#ifndef UCT_CXI_DISABLE_FC
    {"CTRL_EQ_SIZE", "-1",
     "Control event queue depth in events: the handshake and credit messages\n"
     "that arrive. -1 resolves to 64. One arriving with no free slot is lost\n"
     "and recovered by resending (the handshake) or by the next credit grant.\n"
     "Rounded up to whole pages (64 events).",
     ucs_offsetof(uct_cxi_iface_config_t, ctrl_eq_size), UCS_CONFIG_TYPE_INT},

    {"FC_ENABLE", "y",
     "Connected-endpoint flow control: handshake with each peer when an\n"
     "endpoint to it is created. When off, this interface is a plain\n"
     "connectionless peer and nothing limits what senders put in its queues; "
     "a\n"
     "target that falls behind has its PTE disabled and loses messages. For\n"
     "bring-up and debugging only.",
     ucs_offsetof(uct_cxi_iface_config_t, fc_enable), UCS_CONFIG_TYPE_BOOL},

    {"FC_CONNECT_TIMEOUT", "30s",
     "Give up on a peer's handshake after this long without a reply.",
     ucs_offsetof(uct_cxi_iface_config_t, fc_connect_timeout),
     UCS_CONFIG_TYPE_TIME},

    {"FC_GRANT_THRESH", "0.5",
     "Return credits to a peer on a message of their own once this fraction "
     "of\n"
     "its window has been processed and not yet returned. Credits also ride "
     "on\n"
     "any AM sent to that peer, so this only matters when there is none.",
     ucs_offsetof(uct_cxi_iface_config_t, fc_grant_thresh),
     UCS_CONFIG_TYPE_DOUBLE},
#endif

    {NULL}
};

static UCS_CLASS_DEFINE_DELETE_FUNC(uct_cxi_iface_t, uct_iface_t);

ucs_mpool_ops_t uct_cxi_host_mpool_ops = {
    .chunk_alloc   = ucs_mpool_chunk_malloc,
    .chunk_release = ucs_mpool_chunk_free,
    .obj_init      = NULL,
    .obj_cleanup   = NULL,
    .obj_str       = NULL
};

/* The catch-all LE of the RMA PTE \a ptn: it resolves addresses through \a lac.
 * No link event: the iface's own PTEs need none, and a PTE managed from the md
 * asks for one. */
void uct_cxi_iface_rma_le_init(struct c_target_cmd *le, uint16_t ptn,
                               uint8_t lac)
{
    memset(le, 0, sizeof(*le));
    le->command.opcode        = C_CMD_TGT_APPEND;
    le->ptl_list              = C_PTL_LIST_PRIORITY;
    le->ptlte_index           = ptn;
    le->op_put                = 1;
    le->op_get                = 1;
    le->event_link_disable    = 1;
    le->event_comm_disable    = 1;
    le->event_success_disable = 1;
    le->lac                   = lac;
    le->length                = (1ULL << 56) - 1;
    le->ignore_bits           = UINT64_MAX;
}

/* Allocate, map and enable the RMA PTE of \a lac and post its catch-all LE. */
static ucs_status_t uct_cxi_iface_open_rma_pte(uct_cxi_iface_t *self,
                                               struct cxil_lni *lni,
                                               uint8_t lac)
{
    /* No en_flowctrl: a successful LE raises no event, so a full queue cannot
     * turn the operation away. */
    struct cxi_pt_alloc_opts pt_opts = {};
    struct c_target_cmd le;
    ucs_status_t status;
    int ret;

    ret = cxil_alloc_pte(lni, self->rx_eq.evtq, &pt_opts, &self->rma.pte[lac]);
    if (ret != 0) {
        ucs_error("cxi cxil_alloc_pte lac %u: %s", lac, strerror(-ret));
        return UCS_ERR_IO_ERROR;
    }

    ret = cxil_map_pte(self->rma.pte[lac], self->domain, (int)lac, false,
                       &self->rma.pte_map[lac]);
    if (ret != 0) {
        ucs_error("cxi cxil_map_pte lac %u: %s", lac, strerror(-ret));
        goto err_destroy_pte;
    }

    status = uct_cxi_iface_pte_enable(self, self->rma.pte[lac], &self->rx_eq);
    if (status != UCS_OK) {
        goto err_unmap_pte;
    }

    /* Post catch-all LE so the NIC can resolve IOVAs via this LAC. */
    uct_cxi_iface_rma_le_init(&le, self->rma.pte[lac]->ptn, lac);

    ret = cxi_cq_emit_target(self->tgt.cmdq, &le);
    if (ret != 0) {
        ucs_error("cxi APPEND LE lac %u: %d", lac, ret);
        goto err_unmap_pte;
    }
    cxi_cq_ring(self->tgt.cmdq);

    ucs_debug("cxi RMA PTE lac %u ptn %u enabled", (unsigned)lac,
              self->rma.pte[lac]->ptn);
    return UCS_OK;

err_unmap_pte:
    cxil_unmap_pte(self->rma.pte_map[lac]);
    self->rma.pte_map[lac] = NULL;
err_destroy_pte:
    cxil_destroy_pte(self->rma.pte[lac]);
    self->rma.pte[lac] = NULL;
    return UCS_ERR_IO_ERROR;
}

/* Unmap and destroy the RMA PTE of \a lac; a no-op if it is not opened. */
void uct_cxi_iface_close_rma_pte(uct_cxi_iface_t *self, uint8_t lac)
{
    int ret;

    if (self->rma.pte_map[lac] != NULL) {
        ret = cxil_unmap_pte(self->rma.pte_map[lac]);
        if (ret != 0) {
            ucs_warn("cxi cxil_unmap_pte lac %u failed: %s", (unsigned)lac,
                     strerror(-ret));
        }
        self->rma.pte_map[lac] = NULL;
    }
    if (self->rma.pte[lac] != NULL) {
        ret = cxil_destroy_pte(self->rma.pte[lac]);
        if (ret != 0) {
            ucs_warn("cxi cxil_destroy_pte lac %u failed: %s", (unsigned)lac,
                     strerror(-ret));
        }
        self->rma.pte[lac] = NULL;
    }
}

/* Close the RMA PTEs, last opened first; those not opened are NULL. */
static void uct_cxi_iface_close_rma_ptes(uct_cxi_iface_t *self)
{
    uint8_t lac;

    for (lac = UCT_CXI_MAX_LACS; lac-- > 0;) {
        uct_cxi_iface_close_rma_pte(self, lac);
    }
}

/* Close the AM PTE, if it was opened. */
static void uct_cxi_iface_close_am_pte(uct_cxi_iface_t *self)
{
    int ret;

    if (self->am.pte_map != NULL) {
        ret = cxil_unmap_pte(self->am.pte_map);
        if (ret != 0) {
            ucs_warn("cxi cxil_unmap_pte AM failed: %s", strerror(-ret));
        }
    }
    if (self->am.pte != NULL) {
        ret = cxil_destroy_pte(self->am.pte);
        if (ret != 0) {
            ucs_warn("cxi cxil_destroy_pte AM failed: %s", strerror(-ret));
        }
    }
}

/*
 * Slow path of uct_cxi_iface_tgt_post(): the first emit failed with \a ret.
 * Wait for room in the target command queue (up to a timeout) and submit
 * \a cmd: a lost command would leave the receive state wrong.
 */
ucs_status_t
uct_cxi_iface_tgt_post_wait(uct_cxi_iface_t *iface, const void *cmd, int ret)
{
    ucs_time_t deadline = ucs_get_time() +
                          ucs_time_from_sec(UCT_CXI_TGT_CMDQ_TIMEOUT_SEC);

    while (ret == -ENOSPC) {
        if (ucs_get_time() > deadline) {
            ucs_error("cxi target command queue stayed full for %.1f s",
                      UCT_CXI_TGT_CMDQ_TIMEOUT_SEC);
            return UCS_ERR_TIMED_OUT;
        }

        ucs_compiler_fence();
        ret = cxi_cq_emit_target(iface->tgt.cmdq, cmd);
    }

    if (ret != 0) {
        ucs_error("cxi target command emit failed: %s", strerror(-ret));
        return UCS_ERR_IO_ERROR;
    }

    cxi_cq_ring(iface->tgt.cmdq);
    return UCS_OK;
}

/*
 * Enable \a pte and wait on \a eq for its STATE_CHANGE
 * (UCT_CXI_PTE_ENABLE_TIMEOUT_SEC). Runs at open, so other events are
 * discarded.
 */
ucs_status_t uct_cxi_iface_pte_enable(uct_cxi_iface_t *iface,
                                      struct cxil_pte *pte, uct_cxi_eq_t *eq)
{
    ucs_time_t timeout = ucs_time_from_sec(UCT_CXI_PTE_ENABLE_TIMEOUT_SEC);
    struct c_set_state_cmd ss = {};
    ucs_time_t deadline       = ucs_get_time() + timeout;
    const union c_event *ev;
    int enabled = 0;
    ucs_status_t status;

    ss.command.opcode = C_CMD_TGT_SETSTATE;
    ss.ptlte_index    = pte->ptn;
    ss.ptlte_state    = C_PTLTE_ENABLED;

    status = uct_cxi_iface_tgt_post(iface, &ss);
    if (status != UCS_OK) {
        ucs_error("cxi PTE ptn=%u SETSTATE: %s", (unsigned)pte->ptn,
                  ucs_status_string(status));
        return status;
    }

    while (!enabled) {
        while ((ev = cxi_eq_get_event(eq->evtq)) != NULL) {
            if ((ev->hdr.event_type == C_EVENT_STATE_CHANGE) &&
                (ev->tgt_long.initiator.state_change.ptlte_state ==
                 C_PTLTE_ENABLED)) {
                enabled = 1;
            }
        }
        cxi_eq_ack_events(eq->evtq);

        if (!enabled && (ucs_get_time() > deadline)) {
            ucs_error("cxi PTE ptn=%u was not enabled within %.1f s",
                      (unsigned)pte->ptn, UCT_CXI_PTE_ENABLE_TIMEOUT_SEC);
            return UCS_ERR_TIMED_OUT;
        }
    }

    return UCS_OK;
}


/* An AM Put event waiting for the earlier ones of its buffer */
typedef struct {
    ucs_list_link_t list;
    union c_event   event;
} uct_cxi_am_early_t;

static ucs_status_t uct_cxi_iface_am_early_init(uct_cxi_iface_t *self)
{
    ucs_mpool_params_t mp_params;
    unsigned i;

    for (i = 0; i < UCT_CXI_AM_RX_NUM_BUFS_MAX; i++) {
        ucs_list_head_init(&self->am.early[i]);
    }
    self->am.num_early = 0;

    ucs_mpool_params_reset(&mp_params);
    mp_params.elem_size       = sizeof(uct_cxi_am_early_t);
    mp_params.elems_per_chunk = 64;
    mp_params.ops             = &uct_cxi_host_mpool_ops;
    mp_params.name            = "cxi-am-early";
    return ucs_mpool_init(&mp_params, &self->am.early_mp);
}

static void uct_cxi_iface_am_early_cleanup(uct_cxi_iface_t *self)
{
    uct_cxi_am_early_t *early, *tmp;
    unsigned i;

    for (i = 0; i < UCT_CXI_AM_RX_NUM_BUFS_MAX; i++) {
        ucs_list_for_each_safe(early, tmp, &self->am.early[i], list) {
            ucs_list_del(&early->list);
            ucs_mpool_put(early);
        }
    }
    ucs_mpool_cleanup(&self->am.early_mp, 1);
}

/*
 * Append one PRIORITY LE for AM receive buffer \a buf_idx. min_free unlinks the
 * buffer once less than the largest message is left, so the next Put fits.
 */
static ucs_status_t
uct_cxi_iface_post_am_le(uct_cxi_iface_t *self, int buf_idx, int restart_seq)
{
    void *buf              = self->am.rx_base + buf_idx * self->am.buf_size;
    struct c_target_cmd le = {};
    ucs_status_t status;

    uct_cxi_ring_le_init(&le, self->am.pte, C_PTL_LIST_PRIORITY, buf_idx,
                         restart_seq);
    /* Messages are read from C_EVENT_PUT; no unexpected-header entries. */
    le.unexpected_hdr_disable = 1;
    le.lac                    = self->am.rx_mh.cxi_md->lac;
    le.start    = uct_cxi_mem_iova(&self->am.rx_mh, buf) + sizeof(uint64_t);
    le.length   = self->am.buf_size - sizeof(uint64_t);
    le.min_free = self->am.max_msg;

    self->am.next[buf_idx] = sizeof(uint64_t);

    status = uct_cxi_iface_tgt_post(self, &le);
    if (ucs_unlikely(UCS_STATUS_IS_ERR(status))) {
        ucs_error("cxi AM LE APPEND buf %d: %s", buf_idx,
                  ucs_status_string(status));
        return status;
    }

    ucs_debug("cxi AM LE APPEND buf=%d ptn=%u start=0x%lx len=%zu "
              "restart_seq=%d",
              buf_idx, self->am.pte->ptn, (unsigned long)le.start,
              self->am.buf_size, restart_seq);
    return UCS_OK;
}

/* Open the unrestricted AM PTE and post all receive buffers. */
static ucs_status_t
uct_cxi_iface_open_am_pte(uct_cxi_iface_t *self, struct cxil_lni *lni)
{
    /* Unrestricted (messaging) mode with 64-byte events carrying rlength and
     * start. en_flowctrl: a full EQ disables the PTE (counted in drop_count)
     * instead of dropping events. */
    struct cxi_pt_alloc_opts pt_opts = {
        .is_matching    = 1,
        .use_long_event = 1,
        .en_flowctrl    = 1
    };
    ucs_status_t status;
    unsigned i;
    int ret;

    ret = cxil_alloc_pte(lni, self->rx_eq.evtq, &pt_opts, &self->am.pte);
    if (ret != 0) {
        ucs_error("cxi cxil_alloc_pte AM: %s", strerror(-ret));
        return UCS_ERR_IO_ERROR;
    }

    ret = cxil_map_pte(self->am.pte, self->domain, (int)UCT_CXI_PTE_AM, false,
                       &self->am.pte_map);
    if (ret != 0) {
        ucs_error("cxi cxil_map_pte AM: %s", strerror(-ret));
        goto err_destroy_pte;
    }

    status = uct_cxi_iface_pte_enable(self, self->am.pte, &self->rx_eq);
    if (status != UCS_OK) {
        goto err_unmap_pte;
    }

    for (i = 0; i < self->am.num_bufs; i++) {
        status = uct_cxi_iface_post_am_le(self, (int)i, 0);
        if (status != UCS_OK) {
            goto err_unmap_pte;
        }
    }

    ucs_debug("cxi AM PTE ptn %u enabled: %u bufs x %zu bytes at %p",
              self->am.pte->ptn, self->am.num_bufs, self->am.buf_size,
              self->am.rx_base);
    return UCS_OK;

err_unmap_pte:
    cxil_unmap_pte(self->am.pte_map);
    self->am.pte_map = NULL;
err_destroy_pte:
    cxil_destroy_pte(self->am.pte);
    self->am.pte = NULL;
    return UCS_ERR_IO_ERROR;
}


/* mpool obj_init for the bcopy desc pool: precompute the IOVA of the data. */
static void
uct_cxi_send_desc_init(uct_iface_h tl_iface, void *obj, uct_mem_h memh)
{
    uct_cxi_send_desc_t *desc    = obj;
    uct_cxi_mem_handle_t *cxi_mh = (uct_cxi_mem_handle_t*)memh;

    desc->iova = uct_cxi_mem_iova(cxi_mh, desc + 1);
    desc->lac  = cxi_mh->cxi_md->lac;
#ifndef UCT_CXI_DISABLE_FC
    desc->op.fc_slots = 0;
#endif
}

#ifndef UCT_CXI_DISABLE_FC
/* A pooled op starts out uncharged; the completion that consumes a charged
 * one clears it again (see uct_cxi_op_fc_take). */
static void uct_cxi_send_op_init(ucs_mpool_t *mp, void *obj, void *chunk)
{
    ((uct_cxi_send_op_t*)obj)->fc_slots = 0;
}
#endif

/* op_pool: plain malloc/free. */
static ucs_mpool_ops_t uct_cxi_send_op_mpool_ops = {
    .chunk_alloc   = ucs_mpool_chunk_malloc,
    .chunk_release = ucs_mpool_chunk_free,
#ifndef UCT_CXI_DISABLE_FC
    .obj_init = uct_cxi_send_op_init,
#else
    .obj_init = NULL,
#endif
    .obj_cleanup = NULL,
    .obj_str = NULL
};

static unsigned uct_cxi_iface_progress(uct_iface_h tl_iface);

static uct_iface_ops_t uct_cxi_iface_ops = {
    .ep_put_short          = uct_cxi_ep_put_short,
    .ep_put_bcopy          = uct_cxi_ep_put_bcopy,
    .ep_put_zcopy          = uct_cxi_ep_put_zcopy,
    .ep_get_short          = uct_cxi_ep_get_short,
    .ep_get_bcopy          = uct_cxi_ep_get_bcopy,
    .ep_get_zcopy          = uct_cxi_ep_get_zcopy,
    .ep_am_short           = uct_cxi_ep_am_short,
    .ep_am_short_iov       = uct_base_ep_am_short_iov,
    .ep_am_bcopy           = uct_cxi_ep_am_bcopy,
    .ep_am_zcopy           = uct_cxi_ep_am_zcopy,
    .ep_atomic_cswap64     = uct_cxi_ep_atomic_cswap64,
    .ep_atomic_cswap32     = uct_cxi_ep_atomic_cswap32,
    .ep_atomic32_post      = uct_cxi_ep_atomic32_post,
    .ep_atomic64_post      = uct_cxi_ep_atomic64_post,
    .ep_atomic32_fetch     = uct_cxi_ep_atomic32_fetch,
    .ep_atomic64_fetch     = uct_cxi_ep_atomic64_fetch,
    .ep_tag_eager_short    = uct_cxi_ep_tag_eager_short,
    .ep_tag_eager_bcopy    = uct_cxi_ep_tag_eager_bcopy,
    .ep_tag_eager_zcopy    = uct_cxi_ep_tag_eager_zcopy,
    .ep_tag_rndv_zcopy     = uct_cxi_ep_tag_rndv_zcopy,
    .ep_tag_rndv_cancel    = uct_cxi_ep_tag_rndv_cancel,
    .ep_tag_rndv_request   = uct_cxi_ep_tag_rndv_request,
    .iface_tag_recv_zcopy  = uct_cxi_iface_tag_recv_zcopy,
    .iface_tag_recv_cancel = uct_cxi_iface_tag_recv_cancel,
    .ep_pending_add        = uct_cxi_ep_pending_add,
    .ep_pending_purge      = uct_cxi_ep_pending_purge,
    .ep_flush              = uct_cxi_ep_flush,
    .ep_fence              = uct_cxi_ep_fence,
    .ep_check   = (uct_ep_check_func_t)ucs_empty_function_return_unsupported,
    .ep_create  = uct_cxi_ep_create,
    .ep_connect = (uct_ep_connect_func_t)ucs_empty_function_return_unsupported,
    .ep_disconnect            = (uct_ep_disconnect_func_t)
            ucs_empty_function_return_unsupported,
    .cm_ep_conn_notify        = (uct_cm_ep_conn_notify_func_t)
            ucs_empty_function_return_unsupported,
    .ep_destroy               = uct_cxi_ep_destroy,
    .ep_get_address           = (uct_ep_get_address_func_t)
            ucs_empty_function_return_unsupported,
    .ep_connect_to_ep         = (uct_ep_connect_to_ep_func_t)
            ucs_empty_function_return_unsupported,
    .iface_accept             = (uct_iface_accept_func_t)
            ucs_empty_function_return_unsupported,
    .iface_reject             = (uct_iface_reject_func_t)
            ucs_empty_function_return_unsupported,
    .iface_flush              = uct_cxi_iface_flush,
    .iface_fence              = uct_base_iface_fence,
    .iface_progress_enable    = uct_base_iface_progress_enable,
    .iface_progress_disable   = uct_base_iface_progress_disable,
    .iface_progress           = uct_cxi_iface_progress,
    .iface_event_fd_get       = (uct_iface_event_fd_get_func_t)
            ucs_empty_function_return_unsupported,
    .iface_event_arm          = (uct_iface_event_arm_func_t)
            ucs_empty_function_return_unsupported,
    .iface_close              = UCS_CLASS_DELETE_FUNC_NAME(uct_cxi_iface_t),
    .iface_query              = uct_cxi_iface_query,
    .iface_get_device_address = uct_cxi_iface_get_device_address,
    .iface_get_address        = uct_cxi_iface_get_address,
    .iface_is_reachable       = uct_cxi_iface_is_reachable
};

/* Per-operation cost UCP's protocol selection is given. Seconds. The send
 * columns are the measured per-op cost of the sender (1 / message rate of
 * ucx_perftest am_bw, put_bw and get_bw: 0.22-0.28 us); two-sided ops assume
 * the same for the target, one-sided ones cost the target nothing. Ops not
 * measured use the nearest one. The interface latency is not changed. */
typedef struct {
    double send_pre;
    double send_post;
    double recv;
} uct_cxi_op_perf_t;

/* clang-format off */
static const uct_cxi_op_perf_t uct_cxi_op_perf[UCT_EP_OP_LAST] = {
    [UCT_EP_OP_AM_SHORT]     = {220e-9, 0,     220e-9},
    [UCT_EP_OP_AM_BCOPY]     = {245e-9, 0,     245e-9},
    [UCT_EP_OP_AM_ZCOPY]     = {150e-9, 80e-9, 230e-9},
    [UCT_EP_OP_PUT_SHORT]    = {230e-9, 0,     0},
    [UCT_EP_OP_PUT_BCOPY]    = {230e-9, 0,     0},
    [UCT_EP_OP_PUT_ZCOPY]    = {150e-9, 80e-9, 0},
    [UCT_EP_OP_GET_SHORT]    = {280e-9, 0,     0},
    [UCT_EP_OP_GET_BCOPY]    = {280e-9, 0,     0},
    [UCT_EP_OP_GET_ZCOPY]    = {150e-9, 80e-9, 0},
    [UCT_EP_OP_EAGER_SHORT]  = {220e-9, 0,     220e-9},
    [UCT_EP_OP_EAGER_BCOPY]  = {245e-9, 0,     245e-9},
    [UCT_EP_OP_EAGER_ZCOPY]  = {150e-9, 80e-9, 230e-9},
    /* Hardware rendezvous: the receiver handles the matched Put, the NIC's Get
     * reply and the bookkeeping events. Its latency stays the interface's: the
     * blocking-send tables then keep it ahead of the software rendezvous, as
     * osu_latency does (2 us lower); the throughput table ignores latency. */
    [UCT_EP_OP_RNDV_ZCOPY]   = {150e-9, 80e-9, 800e-9},
    [UCT_EP_OP_ATOMIC_POST]  = {150e-9, 80e-9, 0},
    [UCT_EP_OP_ATOMIC_FETCH] = {150e-9, 80e-9, 0}
};
/* clang-format on */

static ucs_status_t
uct_cxi_iface_estimate_perf(uct_iface_h tl_iface, uct_perf_attr_t *perf_attr)
{
    uct_ep_operation_t op = UCT_ATTR_VALUE(PERF, perf_attr, operation,
                                           OPERATION, UCT_EP_OP_LAST);
    const uct_cxi_op_perf_t *op_perf;
    ucs_status_t status;

    status = uct_base_iface_estimate_perf(tl_iface, perf_attr);
    if ((status != UCS_OK) || (op >= UCT_EP_OP_LAST)) {
        return status;
    }

    op_perf = &uct_cxi_op_perf[op];
    if (perf_attr->field_mask & UCT_PERF_ATTR_FIELD_SEND_PRE_OVERHEAD) {
        perf_attr->send_pre_overhead = op_perf->send_pre;
    }

    if (perf_attr->field_mask & UCT_PERF_ATTR_FIELD_SEND_POST_OVERHEAD) {
        perf_attr->send_post_overhead = op_perf->send_post;
    }

    if (perf_attr->field_mask & UCT_PERF_ATTR_FIELD_RECV_OVERHEAD) {
        perf_attr->recv_overhead = op_perf->recv;
    }

    return UCS_OK;
}

static uct_iface_internal_ops_t uct_cxi_iface_internal_ops = {
    .iface_query_v2      = uct_iface_base_query_v2,
    .iface_estimate_perf = uct_cxi_iface_estimate_perf,
    .iface_vfs_refresh   = (uct_iface_vfs_refresh_func_t)ucs_empty_function,
    .ep_query = (uct_ep_query_func_t)ucs_empty_function_return_unsupported,
    .ep_invalidate         = (uct_ep_invalidate_func_t)
            ucs_empty_function_return_unsupported,
    .ep_connect_to_ep_v2   = (uct_ep_connect_to_ep_v2_func_t)
            ucs_empty_function_return_unsupported,
    .iface_is_reachable_v2 = uct_cxi_iface_is_reachable_v2,
    .ep_is_connected       = uct_cxi_ep_is_connected,
    .ep_get_device_ep      = (uct_ep_get_device_ep_func_t)
            ucs_empty_function_return_unsupported,
    .ep_put_sgl_zcopy      = (uct_ep_put_sgl_zcopy_func_t)
            ucs_empty_function_return_unsupported,
    .ep_get_sgl_zcopy      = (uct_ep_get_sgl_zcopy_func_t)
            ucs_empty_function_return_unsupported,
    .ep_outstanding_purge  = (uct_ep_outstanding_purge_func_t)
            ucs_empty_function_return_unsupported
};

/* Same priority as the IB devices: names the system device after the NIC. */
#define UCT_CXI_SYS_DEVICE_NAME_PRIORITY 20

/*
 * The system device of the NIC, from its PCI address, which tells UCX where the
 * NIC is (its NUMA node) so that it can prefer the nearer NICs. UNKNOWN if
 * the NIC is not on the PCI bus.
 */
static ucs_sys_device_t uct_cxi_md_sys_device(const uct_cxi_md_t *md)
{
    const struct cxil_devinfo *info = &md->cxi_dev->info;
    ucs_sys_bus_id_t bus_id;
    ucs_sys_device_t sys_dev;

    bus_id.domain   = info->pci_domain;
    bus_id.bus      = info->pci_bus;
    bus_id.slot     = info->pci_device;
    bus_id.function = info->pci_function;

    if (ucs_topo_find_device_by_bus_id(&bus_id, &sys_dev) != UCS_OK) {
        return UCS_SYS_DEVICE_ID_UNKNOWN;
    }

    ucs_topo_sys_device_set_name(sys_dev, md->device.name,
                                 UCT_CXI_SYS_DEVICE_NAME_PRIORITY);
    ucs_topo_sys_device_set_class(sys_dev, UCS_TOPO_DEVICE_CLASS_NET);
    return sys_dev;
}

static ucs_status_t uct_cxi_query_devices(uct_md_h md,
                                          uct_tl_device_resource_t **devices_p,
                                          unsigned *num_devices_p)
{
    uct_cxi_md_t *cxi_md = ucs_derived_of(md, uct_cxi_md_t);
    uct_tl_device_resource_t *devices;

    devices = ucs_calloc(1, sizeof(*devices), "cxi devices");
    if (devices == NULL) {
        return UCS_ERR_NO_MEMORY;
    }

    ucs_strncpy_safe(devices[0].name, cxi_md->device.name,
                     sizeof(devices[0].name));
    devices[0].type       = UCT_DEVICE_TYPE_NET;
    devices[0].sys_device = uct_cxi_md_sys_device(cxi_md);

    ucs_debug("cxi query devices md %p name %s nid 0x%x", cxi_md,
              devices[0].name, cxi_md->device.nid);

    *devices_p     = devices;
    *num_devices_p = 1;
    return UCS_OK;
}

/*
 * Largest advertised AM (at least \a tag_max_msg, see AM_MAX_ZCOPY) and the
 * largest message a receive buffer must hold (its min_free).
 */
static void uct_cxi_iface_set_am_limits(uct_cxi_iface_t *self,
                                        const uct_cxi_iface_config_t *config,
                                        size_t tag_max_msg)
{
    size_t max_zcopy = ucs_max(config->am_max_zcopy, tag_max_msg);
    size_t max_msg   = ucs_max(max_zcopy, config->max_bcopy);

    if (max_msg > UCT_CXI_AM_MAX_MSG_LIMIT) {
        ucs_warn("cxi AM_MAX_ZCOPY=%zu / MAX_BCOPY=%zu exceed the %u bytes "
                 "that min_free can express: limiting the AM size to it",
                 config->am_max_zcopy, config->max_bcopy,
                 UCT_CXI_AM_MAX_MSG_LIMIT);
        max_msg = UCT_CXI_AM_MAX_MSG_LIMIT;
    }

    self->am.max_zcopy = ucs_min(max_zcopy, max_msg);
    self->am.max_msg   = max_msg;
}

/*
 * Number and size of the AM receive buffers for \a outstanding bytes in flight
 * (active senders x byte window). A buffer retires once less than max_msg is
 * left, so each takes at least (buf_size - 8 - max_msg) bytes:
 *
 *    num_bufs = floor(outstanding / (buf_size - 8 - max_msg)) + 2
 *
 * The extra 2 are the buffer being processed and the one linked next.
 */
static void uct_cxi_iface_size_am_ring(uct_cxi_iface_t *self,
                                       const uct_cxi_iface_config_t *config,
                                       size_t outstanding)
{
    size_t max_msg  = self->am.max_msg;
    size_t min_size = 2 * max_msg + sizeof(uint64_t);
    size_t buf_size;
    unsigned long num_bufs;
    unsigned long needed;

    if (config->am_rx_buf_size != UCS_MEMUNITS_AUTO) {
        buf_size = config->am_rx_buf_size;
    } else {
        buf_size = ucs_max((size_t)UCT_CXI_AM_RX_BUF_SIZE_MIN,
                           UCT_CXI_AM_RX_BUF_PER_MSG * max_msg);
    }

    if (buf_size < min_size) {
        ucs_warn("cxi AM receive buffer size %zu is too small for %zu-byte "
                 "messages: using %zu",
                 buf_size, max_msg, min_size);
        buf_size = min_size;
    }

    needed = outstanding / (buf_size - sizeof(uint64_t) - max_msg) + 2;

    if (config->am_rx_num_bufs == UCS_ULUNITS_AUTO) {
        num_bufs = needed;
    } else {
        num_bufs = config->am_rx_num_bufs;
        if (needed > num_bufs) {
            ucs_warn("cxi AM_RX_NUM_BUFS=%lu is below the %lu that "
                     "FC_ACTIVE_SENDERS peers at their full window need: "
                     "the ring can run out of buffers under load",
                     num_bufs, needed);
        }
    }

    if (num_bufs > UCT_CXI_AM_RX_NUM_BUFS_MAX) {
        ucs_warn("cxi AM receive ring wants %lu buffers, limited to %u",
                 num_bufs, UCT_CXI_AM_RX_NUM_BUFS_MAX);
        num_bufs = UCT_CXI_AM_RX_NUM_BUFS_MAX;
    }

    self->am.num_bufs = (unsigned)ucs_max(num_bufs, 2ul);
    self->am.buf_size = buf_size;
}

/*
 * Credit windows: what flow control grants each peer, and what the rings and RX
 * EQ are sized for with flow control on or off.
 */

/*
 * Window of one class in units: a multiple of UCT_CXI_FC_WINDOW_GRAIN, from \a
 * max_msg (or it could never be sent) up to what the CREP can carry.
 */
static uint32_t uct_cxi_fc_unit_window(size_t byte_window, size_t max_msg,
                                       const char *knob, const char *what)
{
    const uint64_t grain = UCT_CXI_FC_WINDOW_GRAIN;
    uint64_t max_units   = (UCT_CXI_FC_UNITS(max_msg) + grain - 1) / grain *
                           grain;
    uint64_t unit_window = ((uint64_t)byte_window / UCT_CXI_FC_UNIT + grain -
                            1) /
                           grain * grain;

    if (unit_window > UCT_CXI_FC_MAX_UNIT_WINDOW) {
        ucs_warn("cxi %s=%zu is more than a window can be: limiting it to "
                 "%zu",
                 knob, byte_window,
                 (size_t)UCT_CXI_FC_MAX_UNIT_WINDOW * UCT_CXI_FC_UNIT);
        unit_window = UCT_CXI_FC_MAX_UNIT_WINDOW;
    }
    if (unit_window < max_units) {
        ucs_warn("cxi %s=%zu is smaller than the largest %s (%zu bytes): "
                 "raising it to %zu",
                 knob, byte_window, what, max_msg,
                 (size_t)max_units * UCT_CXI_FC_UNIT);
        unit_window = max_units;
    }
    return (uint32_t)unit_window;
}

/*
 * Credit windows to grant each peer, needed before the rings and RX EQ are
 * sized. \a tag_max_msg is 0 without tag offload.
 */
static void uct_cxi_fc_windows(const uct_cxi_iface_config_t *config,
                               size_t am_max_msg, size_t tag_max_msg,
                               uint32_t *slot_window_p,
                               uint32_t unit_window[UCT_CXI_FC_NUM_CLASSES])
{
    /* At least what the costliest message charges, or it could never be
     * sent. */
    *slot_window_p             = ucs_max(UCT_CXI_FC_MAX_SLOTS,
                                         ucs_min(config->fc_msg_window,
                                                 UCT_CXI_FC_MAX_SLOT_WINDOW));
    unit_window[UCT_CXI_FC_AM] = uct_cxi_fc_unit_window(config->fc_byte_window,
                                                        am_max_msg,
                                                        "FC_BYTE_WINDOW",
                                                        "Active Message");
    /* No tag matching, no pool for it. */
    unit_window[UCT_CXI_FC_TAG] =
            (tag_max_msg == 0) ?
                    0 :
                    uct_cxi_fc_unit_window(config->fc_tag_byte_window,
                                           tag_max_msg, "FC_TAG_BYTE_WINDOW",
                                           "tag message");
}

/*
 * RX EQ depth for \a slot_credits event slots in flight (active senders x slot
 * window) and \a tag_receives posted tag receives, plus the reserved slots,
 * slack for batched acknowledgements and UCT_CXI_EQ_NUM_EVENTS for remote
 * access failures.
 */
static unsigned uct_cxi_iface_rx_eq_events(const uct_cxi_iface_config_t *config,
                                           size_t slot_credits,
                                           size_t tag_receives)
{
    unsigned needed = ucs_max((size_t)UCT_CXI_EQ_NUM_EVENTS,
                              slot_credits +
                                      tag_receives * UCT_CXI_TAG_RECV_EVENTS +
                                      config->eq_reserved_slots +
                                      UCT_CXI_EQ_SLACK);

    if (config->rx_eq_size == UINT_MAX) {
        return needed;
    }

    if (config->rx_eq_size < needed) {
        ucs_warn("cxi RX_EQ_SIZE=%u is below the %u events that "
                 "FC_ACTIVE_SENDERS peers at their full window need: the "
                 "RX queue can fill under load",
                 config->rx_eq_size, needed);
    }
    return config->rx_eq_size;
}

UCS_CLASS_INIT_FUNC(uct_cxi_iface_t, uct_md_h md, uct_worker_h worker,
                    const uct_iface_params_t *params,
                    const uct_iface_config_t *tl_config)
{
    const uct_cxi_iface_config_t *config =
            ucs_derived_of(tl_config, uct_cxi_iface_config_t);
    uct_cxi_md_t *cxi_md = ucs_derived_of(md, uct_cxi_md_t);
    struct cxil_lni *lni = cxi_md->cxi_lni;
    struct cxi_cq_alloc_opts cq_opts;
    ucs_mpool_params_t mp_params;
    ucs_status_t status;
    int ret;
    unsigned op_max_bufs;
    unsigned desc_max_bufs;
    size_t msg_credits      = 0;
    size_t byte_credits     = 0;
    size_t tag_byte_credits = 0;
    size_t tag_receives     = 0;
    size_t tag_max_msg;
    uint32_t slot_window                         = 0;
    uint32_t unit_window[UCT_CXI_FC_NUM_CLASSES] = {};
    unsigned active_senders;

    UCT_CHECK_PARAM(params->field_mask & UCT_IFACE_PARAM_FIELD_OPEN_MODE,
                    "UCT_IFACE_PARAM_FIELD_OPEN_MODE is not defined");
    if (!(params->open_mode & UCT_IFACE_OPEN_MODE_DEVICE)) {
        ucs_error("cxi: only UCT_IFACE_OPEN_MODE_DEVICE is supported");
        return UCS_ERR_UNSUPPORTED;
    }

    UCS_CLASS_CALL_SUPER_INIT(uct_base_iface_t, &uct_cxi_iface_ops,
                              &uct_cxi_iface_internal_ops, md, worker, params,
                              tl_config UCS_STATS_ARG(
                                      (params->field_mask &
                                       UCT_IFACE_PARAM_FIELD_STATS_ROOT) ?
                                              params->stats_root :
                                              NULL)
                                      UCS_STATS_ARG(UCT_CXI_NAME));

    /*
     * -1 (UINT_MAX) means unset: pool caps become half the default RX depth and
     * EQ sizes UCT_CXI_EQ_NUM_EVENTS. TX_EQ_SIZE also caps tx.max_inflight.
     */
    tag_max_msg = uct_cxi_iface_tag_requested(config, params) ?
                          uct_cxi_tag_max_msg(config) :
                          0;
    uct_cxi_iface_set_am_limits(self, config, tag_max_msg);
    /* Rings and RX EQ are sized for the peers' windows with flow control on or
     * off, so the two compare the credit scheme alone. */
    active_senders = ucs_max(config->fc_active_senders, 1u);
    uct_cxi_fc_windows(config, self->am.max_msg, tag_max_msg, &slot_window,
                       unit_window);
    msg_credits      = (size_t)active_senders * slot_window;
    byte_credits     = (size_t)active_senders * unit_window[UCT_CXI_FC_AM] *
                       UCT_CXI_FC_UNIT;
    tag_byte_credits = (size_t)active_senders * unit_window[UCT_CXI_FC_TAG] *
                       UCT_CXI_FC_UNIT;
    if (uct_cxi_iface_tag_requested(config, params)) {
        tag_receives = ucs_min(config->tag_max_outstanding,
                               (unsigned)UCT_CXI_TAG_MAX_OUTSTANDING_MAX);
    }

    {
        unsigned tx_eq_cfg = config->tx_eq_size;
        unsigned op_cfg    = config->op_mp.max_bufs;
        unsigned desc_cfg  = config->bcopy_mp.max_bufs;
        unsigned ack_batch;

        op_max_bufs   = (op_cfg == UINT_MAX) ?
                                  ucs_max(UCT_CXI_EQ_NUM_EVENTS / 2, 1u) :
                                  op_cfg;
        desc_max_bufs = (desc_cfg == UINT_MAX) ?
                                ucs_max(UCT_CXI_EQ_NUM_EVENTS / 2, 1u) :
                                desc_cfg;

        /* Only the RX queue is ever grown or has PTEs to recover; the TX
         * queue is fixed-size and reserves no slots for incoming traffic. */
        uct_cxi_eq_configure(&self->rx_eq, "rx",
                             uct_cxi_iface_rx_eq_events(config, msg_credits,
                                                        tag_receives),
                             config->eq_reserved_slots,
                             config->dynamic_eq_growth, config);

        if ((tx_eq_cfg != UINT_MAX) && (tx_eq_cfg <= UCT_CXI_TX_EQ_UNTRACKED)) {
            ucs_warn("cxi TX_EQ_SIZE=%u leaves no room for sends beyond the "
                     "%u slots reserved for get_short and error events; "
                     "using %u",
                     tx_eq_cfg, UCT_CXI_TX_EQ_UNTRACKED,
                     UCT_CXI_TX_EQ_UNTRACKED + 1);
            tx_eq_cfg = UCT_CXI_TX_EQ_UNTRACKED + 1;
        }
        /* Consumed events hold their slots until acked, up to ack_batch - 1 of
         * them: RX has UCT_CXI_EQ_SLACK for that, the TX queue grows by it. It
         * also grows by the slots reserved for control messages. */
        ack_batch = ucs_min(ucs_max(config->eq_ack_batch, 1u),
                            UCT_CXI_EQ_SLACK);
        uct_cxi_eq_configure(&self->tx_eq, "tx",
                             ((tx_eq_cfg == UINT_MAX) ? UCT_CXI_EQ_NUM_EVENTS :
                                                        tx_eq_cfg) +
                                     ack_batch - 1 + UCT_CXI_TX_EQ_CTRL_SLOTS,
                             0, 0, config);
        self->rx_eq.ack_batch = ack_batch;
        self->tx_eq.ack_batch = ack_batch;

        /* configure() may round the depth up; derive the cap from what the
         * queue actually holds. */
        self->tx.max_inflight = self->tx_eq.num_events -
                                UCT_CXI_TX_EQ_UNTRACKED -
                                UCT_CXI_TX_EQ_CTRL_SLOTS - (ack_batch - 1);
    }

    self->eq_flap_limit  = config->eq_flap_limit;
    self->eq_flap_window = ucs_time_from_sec(config->eq_flap_window);
    memset(&self->am.fc, 0, sizeof(self->am.fc));
    /* Class memory is not zeroed, and the error paths look at what was
     * opened. */
    memset(&self->rma, 0, sizeof(self->rma));

    /* Steps 3-5: event queues (ring buffer, pinning, hardware queue). */
    status = uct_cxi_eq_init(&self->rx_eq, lni);
    if (status != UCS_OK) {
        goto err;
    }

    status = uct_cxi_eq_init(&self->tx_eq, lni);
    if (status != UCS_OK) {
        goto err_cleanup_rx_eq;
    }

    /* TX communication profile. */
    ret = cxil_alloc_cp(lni, cxi_md->vni, CXI_TC_BEST_EFFORT,
                        CXI_TC_TYPE_DEFAULT, &self->tx.cp);
    if (ret != 0) {
        ucs_error("cxi cxil_alloc_cp vni %u failed: %s", (unsigned)cxi_md->vni,
                  strerror(-ret));
        status = UCS_ERR_IO_ERROR;
        goto err_cleanup_tx_eq;
    }

    /* TX command queue. */
    memset(&cq_opts, 0, sizeof(cq_opts));
    cq_opts.count = UCT_CXI_CMDQ_DEPTH;
    cq_opts.flags = CXI_CQ_IS_TX;
    cq_opts.lcid  = self->tx.cp->lcid;
    ret = cxil_alloc_cmdq(lni, self->tx_eq.evtq, &cq_opts, &self->tx.cmdq);
    if (ret != 0) {
        ucs_error("cxi cxil_alloc_cmdq tx failed: %s", strerror(-ret));
        status = UCS_ERR_IO_ERROR;
        goto err_destroy_cp;
    }

    /* Target command queue (LE management). */
    memset(&cq_opts, 0, sizeof(cq_opts));
    cq_opts.count = UCT_CXI_CMDQ_DEPTH;
    ret = cxil_alloc_cmdq(lni, self->rx_eq.evtq, &cq_opts, &self->tgt.cmdq);
    if (ret != 0) {
        ucs_error("cxi cxil_alloc_cmdq tg failed: %s", strerror(-ret));
        status = UCS_ERR_IO_ERROR;
        goto err_destroy_tx_cmdq;
    }

    /* Domain (VNI + PID). */
    ret = cxil_alloc_domain(lni, cxi_md->vni, C_PID_ANY, &self->domain);
    if (ret != 0) {
        ucs_error("cxi cxil_alloc_domain vni %u failed: %s",
                  (unsigned)cxi_md->vni, strerror(-ret));
        status = UCS_ERR_IO_ERROR;
        goto err_destroy_tg_cmdq;
    }

    self->match_id = CXI_MATCH_ID(cxi_md->pid_bits, self->domain->pid,
                                  cxi_md->device.nid);

    /* LAC 0 only: a PTE on another LAC fails until a registration lands
     * there (see the file comment). */
    status = uct_cxi_iface_open_rma_pte(self, lni, 0);
    if (status != UCS_OK) {
        goto err_rma_ptes;
    }

    /*
     * max_elems = op_max_bufs: exhaustion returns UCS_ERR_NO_RESOURCE before
     * ops exceed the EQ depth.
     */
    self->tx.outstanding  = 0;
    self->tx.ctrl_used    = 0;
    self->tx.ep_drain_sec = UCT_CXI_EP_DRAIN_TIMEOUT_SEC;
#ifndef UCT_CXI_DISABLE_FC
    self->tx.credit_block = 0;
#endif
    kh_init_inplace(uct_cxi_zombie_ep_hash, &self->tx.zombie_eps);
    ucs_arbiter_init(&self->tx.arbiter);
    ucs_mpool_params_reset(&mp_params);
    mp_params.elem_size       = sizeof(uct_cxi_send_op_t);
    /* ucs_mpool_init() requires max_elems >= elems_per_chunk; clamp so a
     * small TX_OP_MAX_BUFS (e.g. in tests) doesn't violate that. */
    mp_params.elems_per_chunk = ucs_min(UCT_CXI_CMDQ_DEPTH, op_max_bufs);
    mp_params.max_elems       = op_max_bufs;
    mp_params.ops             = &uct_cxi_send_op_mpool_ops;
    mp_params.name            = "cxi-send-op";
    status                    = ucs_mpool_init(&mp_params, &self->tx.op_pool);
    if (status != UCS_OK) {
        ucs_error("cxi send_op mpool init failed: %s",
                  ucs_status_string(status));
        goto err_rma_ptes;
    }

    /* bcopy desc pool of DMA-registered bounce buffers: one chunk is
     * UCT_CXI_CMDQ_DEPTH descs (about 2 MB), capped at desc_max_bufs. */
    self->tx.max_bcopy     = config->max_bcopy;
    self->tx.cstate_valid  = 0;
    self->tx.unrung        = 0;
    self->tx.ring_batching = config->ring_batching;
    uct_cxi_iface_ct_init(self);
    switch (config->llring_mode) {
    case UCT_CXI_LLRING_NEVER:
        self->tx.ll_limit = 0;
        break;
    case UCT_CXI_LLRING_IDLE:
        self->tx.ll_limit = 1;
        break;
    default:
        self->tx.ll_limit = UINT_MAX;
        break;
    }
    {
        uct_iface_mpool_config_t desc_mp_config = config->bcopy_mp;
        /*
         * ucs_mpool_init() needs max_elems >= elems_per_chunk; 0 keeps
         * "transport picks".
         */
        unsigned desc_grow = ucs_min(UCT_CXI_CMDQ_DEPTH, desc_max_bufs);

        desc_mp_config.max_bufs = desc_max_bufs;
        if ((desc_mp_config.bufs_grow != 0) &&
            (desc_mp_config.bufs_grow > desc_max_bufs)) {
            desc_mp_config.bufs_grow = desc_grow;
        }

        status = uct_iface_mpool_init(
                &self->super, &self->tx.desc_pool,
                sizeof(uct_cxi_send_desc_t) + config->max_bcopy,
                sizeof(uct_cxi_send_desc_t), /* align_offset: align data area */
                UCS_SYS_CACHE_LINE_SIZE, &desc_mp_config, desc_grow,
                uct_cxi_send_desc_init, "cxi-send-desc");
    }
    if (status != UCS_OK) {
        ucs_error("cxi send_desc mpool init failed: %s",
                  ucs_status_string(status));
        goto err_cleanup_op_pool;
    }

    /* get_short scratch buffer, separate from the iface struct so NIC writes
     * stay off its hot fields. */
    /* Page-align the scratch buffer: cxil_map's IOVA is page-granular, so
     * cmd.local_addr must be at the page start. */
    ret = ucs_posix_memalign((void**)&self->tx.get_short_buf,
                             ucs_get_page_size(), C_MAX_IDC_PAYLOAD_RES,
                             "cxi-get-short-buf");
    if (ret != 0) {
        status = UCS_ERR_NO_MEMORY;
        goto err_cleanup_desc_pool;
    }

    status = uct_cxi_do_map(lni, self->tx.get_short_buf, C_MAX_IDC_PAYLOAD_RES,
                            UCT_DMABUF_FD_INVALID, 0, UCS_MEMORY_TYPE_HOST,
                            &self->tx.get_short_mh);
    if (status != UCS_OK) {
        goto err_free_get_short_buf;
    }

    /* AM receive buffers: one page-aligned allocation and one cxil_map, so
     * iova_offset + VA is each slice's exact IOVA. */
    uct_cxi_iface_size_am_ring(self, config, byte_credits);
    ucs_info("cxi AM ring: %u buffers of %zu bytes, min_free %zu; RX EQ %u "
             "events",
             self->am.num_bufs, self->am.buf_size, self->am.max_msg,
             self->rx_eq.num_events);
    status = uct_cxi_iface_am_early_init(self);
    if (status != UCS_OK) {
        goto err_unmap_get_short;
    }

    self->am.rx_base = NULL;
    {
        size_t total = self->am.num_bufs * self->am.buf_size;
        ret = ucs_posix_memalign((void**)&self->am.rx_base, ucs_get_page_size(),
                                 total, "cxi-am-rx-buf");
        if (ret != 0) {
            status = UCS_ERR_NO_MEMORY;
            goto err_am_rx_bufs;
        }
        status = uct_cxi_do_map(lni, self->am.rx_base, total,
                                UCT_DMABUF_FD_INVALID, 0, UCS_MEMORY_TYPE_HOST,
                                &self->am.rx_mh);
        if (status != UCS_OK) {
            ucs_free(self->am.rx_base);
            self->am.rx_base = NULL;
            goto err_am_rx_bufs;
        }
    }

    status = uct_cxi_iface_open_am_pte(self, lni);
    if (status != UCS_OK) {
        goto err_am_rx_bufs;
    }

    /* Hardware tag offload: a no-op (tag.pte stays NULL) unless UCP supplied
     * both HW_TM callbacks and UCX_CXI_TAG_ENABLE != no. */
    status = uct_cxi_iface_open_tag_pte(self, lni, config, params, msg_credits,
                                        tag_byte_credits);
    if (status != UCS_OK) {
        goto err_am_pte;
    }

    /*
     * Rendezvous PTE, opened only with tag offload; zeroed here as no other
     * site does, or close would unmap garbage.
     */
    memset(&self->rdzv, 0, sizeof(self->rdzv));
    self->rdzv.ptn = -1;
    if (self->tag.enabled) {
        status = uct_cxi_iface_open_rdzv_pte(self, lni);
        if (status != UCS_OK) {
            goto err_tag_pte;
        }
    }

#ifndef UCT_CXI_DISABLE_FC
    /* Connected-endpoint flow control: per-peer state and the control channel
     * its handshake runs on. */
    status = uct_cxi_fc_init(self, config, slot_window, unit_window);
    if (status != UCS_OK) {
        goto err_rdzv_pte;
    }
    status = uct_cxi_ctrl_open(self, config, lni);
    if (status != UCS_OK) {
        goto err_fc;
    }
#endif

    /* Last: from here on registrations on a new LAC open its PTE on this
     * iface too, which needs it whole. */
    status = uct_cxi_md_iface_join(cxi_md, self);
    if (status != UCS_OK) {
        goto err_ctrl;
    }

    ucs_info("cxi iface open %p nid 0x%x pid %u ptn %u pid_bits %u "
             "max_lacs %u",
             self, cxi_md->device.nid, self->domain->pid, self->rma.pte[0]->ptn,
             (unsigned)cxi_md->pid_bits, (unsigned)UCT_CXI_MAX_LACS);
    return UCS_OK;

err_ctrl:
#ifndef UCT_CXI_DISABLE_FC
    uct_cxi_ctrl_close(self);
err_fc:
    uct_cxi_fc_cleanup(self);
#endif
err_rdzv_pte:
    uct_cxi_iface_close_rdzv_pte(self);
err_tag_pte:
    uct_cxi_iface_close_tag_pte(self);
err_am_pte:
    uct_cxi_iface_close_am_pte(self);
err_am_rx_bufs:
    if (self->am.rx_base != NULL) {
        uct_cxi_do_unmap(&self->am.rx_mh);
        ucs_free(self->am.rx_base);
        self->am.rx_base = NULL;
    }
    uct_cxi_iface_am_early_cleanup(self);
err_unmap_get_short:
    uct_cxi_do_unmap(&self->tx.get_short_mh);
err_free_get_short_buf:
    ucs_free(self->tx.get_short_buf);
err_cleanup_desc_pool:
    ucs_mpool_cleanup(&self->tx.desc_pool, 1);
err_cleanup_op_pool:
    ucs_mpool_cleanup(&self->tx.op_pool, 1);
err_rma_ptes:
    uct_cxi_iface_close_rma_ptes(self);
    cxil_destroy_domain(self->domain);
err_destroy_tg_cmdq:
    cxil_destroy_cmdq(self->tgt.cmdq);
err_destroy_tx_cmdq:
    cxil_destroy_cmdq(self->tx.cmdq);
err_destroy_cp:
    cxil_destroy_cp(self->tx.cp);
err_cleanup_tx_eq:
    uct_cxi_eq_cleanup(&self->tx_eq);
err_cleanup_rx_eq:
    uct_cxi_eq_cleanup(&self->rx_eq);
err:
    return status;
}

/* Free a destroyed ep whose sends were still in flight at close. */
static void uct_cxi_zombie_ep_release(uint64_t zombie)
{
    uct_cxi_ep_flush_discard((uct_cxi_ep_t*)(uintptr_t)zombie);
    ucs_free((void*)(uintptr_t)zombie);
}

static UCS_CLASS_CLEANUP_FUNC(uct_cxi_iface_t)
{
    int ret;

    /* Before anything it opens goes: a registration may be adding PTEs. */
    uct_cxi_md_iface_leave(uct_cxi_iface_md(self), self);

    uct_base_iface_progress_disable(&self->super.super,
                                    UCT_PROGRESS_SEND | UCT_PROGRESS_RECV);

    uct_cxi_iface_ct_close(self);

    uct_cxi_eq_abort_resize(&self->rx_eq);
    uct_cxi_eq_abort_resize(&self->tx_eq);

    ucs_arbiter_cleanup(&self->tx.arbiter);

    /* Destroyed eps with sends in flight are freed by their last completion,
     * which will never be processed now: free them here. */
    if (kh_size(&self->tx.zombie_eps) > 0) {
        khiter_t iter;

        ucs_debug("cxi iface %p closing while %u destroyed endpoint(s) still "
                  "have sends in flight",
                  self, (unsigned)kh_size(&self->tx.zombie_eps));
        for (iter = kh_begin(&self->tx.zombie_eps);
             iter != kh_end(&self->tx.zombie_eps); ++iter) {
            if (kh_exist(&self->tx.zombie_eps, iter)) {
                uct_cxi_zombie_ep_release(kh_key(&self->tx.zombie_eps, iter));
            }
        }
    }
    kh_destroy_inplace(uct_cxi_zombie_ep_hash, &self->tx.zombie_eps);

#ifndef UCT_CXI_DISABLE_FC
    /* Opened last, closed first. */
    uct_cxi_ctrl_close(self);
    uct_cxi_fc_cleanup(self);
#endif

    /* Close RDZV, then TAG, then AM (reverse of open); no-ops without tag
     * offload. */
    uct_cxi_iface_close_rdzv_pte(self);
    uct_cxi_iface_close_tag_pte(self);

    /* Close AM PTE and rx_buf in reverse allocation order. */
    uct_cxi_iface_close_am_pte(self);
    uct_cxi_do_unmap(&self->am.rx_mh);
    ucs_free(self->am.rx_base);
    uct_cxi_iface_am_early_cleanup(self);

    uct_cxi_do_unmap(&self->tx.get_short_mh);
    ucs_free(self->tx.get_short_buf);

    ucs_mpool_cleanup(&self->tx.desc_pool, 1);
    ucs_mpool_cleanup(&self->tx.op_pool, 1);

    uct_cxi_iface_close_rma_ptes(self);

    ret = cxil_destroy_domain(self->domain);
    if (ret != 0) {
        ucs_warn("cxi cxil_destroy_domain failed: %s", strerror(-ret));
    }

    ret = cxil_destroy_cmdq(self->tgt.cmdq);
    if (ret != 0) {
        ucs_warn("cxi cxil_destroy_cmdq tg failed: %s", strerror(-ret));
    }

    ret = cxil_destroy_cmdq(self->tx.cmdq);
    if (ret != 0) {
        ucs_warn("cxi cxil_destroy_cmdq tx failed: %s", strerror(-ret));
    }

    ret = cxil_destroy_cp(self->tx.cp);
    if (ret != 0) {
        ucs_warn("cxi cxil_destroy_cp failed: %s", strerror(-ret));
    }

    uct_cxi_eq_cleanup(&self->tx_eq);
    uct_cxi_eq_cleanup(&self->rx_eq);

    ucs_debug("cxi iface close %p", self);
}

UCS_CLASS_DEFINE(uct_cxi_iface_t, uct_base_iface_t);
UCS_CLASS_DEFINE_NEW_FUNC(uct_cxi_iface_t, uct_iface_t, uct_md_h, uct_worker_h,
                          const uct_iface_params_t*, const uct_iface_config_t*);

ucs_status_t
uct_cxi_iface_query(uct_iface_h tl_iface, uct_iface_attr_t *iface_attr)
{
    uct_cxi_iface_t *iface = ucs_derived_of(tl_iface, uct_cxi_iface_t);

    uct_base_iface_query(&iface->super, iface_attr);

    iface_attr->cap.flags = UCT_IFACE_FLAG_CONNECT_TO_IFACE |
                            UCT_IFACE_FLAG_INTER_NODE |
                            UCT_IFACE_FLAG_PUT_SHORT |
                            UCT_IFACE_FLAG_PUT_BCOPY |
                            UCT_IFACE_FLAG_PUT_ZCOPY |
                            UCT_IFACE_FLAG_GET_SHORT |
                            UCT_IFACE_FLAG_GET_BCOPY |
                            UCT_IFACE_FLAG_GET_ZCOPY | UCT_IFACE_FLAG_AM_SHORT |
                            UCT_IFACE_FLAG_AM_BCOPY | UCT_IFACE_FLAG_AM_ZCOPY |
                            UCT_IFACE_FLAG_CB_SYNC | UCT_IFACE_FLAG_PENDING |
                            UCT_IFACE_FLAG_ATOMIC_DEVICE;

    iface_attr->cap.atomic32.op_flags  = UCS_BIT(UCT_ATOMIC_OP_ADD) |
                                         UCS_BIT(UCT_ATOMIC_OP_AND) |
                                         UCS_BIT(UCT_ATOMIC_OP_OR) |
                                         UCS_BIT(UCT_ATOMIC_OP_XOR);
    iface_attr->cap.atomic32.fop_flags = iface_attr->cap.atomic32.op_flags |
                                         UCS_BIT(UCT_ATOMIC_OP_SWAP) |
                                         UCS_BIT(UCT_ATOMIC_OP_CSWAP);
    iface_attr->cap.atomic64.op_flags  = iface_attr->cap.atomic32.op_flags;
    iface_attr->cap.atomic64.fop_flags = iface_attr->cap.atomic32.fop_flags;

    iface_attr->cap.put.max_short       = C_MAX_IDC_PAYLOAD_RES; /* 224 B */
    iface_attr->cap.put.max_bcopy       = iface->tx.max_bcopy;
    iface_attr->cap.put.max_zcopy       = UINT_MAX;
    iface_attr->cap.put.min_zcopy       = 0;
    iface_attr->cap.put.max_iov         = 1;
    iface_attr->cap.put.opt_zcopy_align = sizeof(uint64_t);
    iface_attr->cap.put.align_mtu       = 8;

    iface_attr->cap.get.max_short       = C_MAX_IDC_PAYLOAD_RES; /* 224 B */
    iface_attr->cap.get.max_bcopy       = iface->tx.max_bcopy;
    iface_attr->cap.get.max_zcopy       = UINT_MAX;
    iface_attr->cap.get.min_zcopy       = 0;
    iface_attr->cap.get.max_iov         = 1;
    iface_attr->cap.get.opt_zcopy_align = sizeof(uint64_t);
    iface_attr->cap.get.align_mtu       = 8;

    /* Total, header included: the payload of am_short is up to 8 B less. */
    iface_attr->cap.am.max_short       = C_MAX_IDC_PAYLOAD_UNR;
    iface_attr->cap.am.max_bcopy       = iface->tx.max_bcopy;
    iface_attr->cap.am.max_hdr         = sizeof(uint64_t);
    iface_attr->cap.am.max_zcopy       = iface->am.max_zcopy;
    iface_attr->cap.am.opt_zcopy_align = sizeof(uint64_t);
    iface_attr->cap.am.align_mtu       = 1;
    iface_attr->cap.am.max_iov         = 1;

    if (iface->tag.enabled) {
        iface_attr->cap.flags |= UCT_IFACE_FLAG_TAG_EAGER_SHORT |
                                 UCT_IFACE_FLAG_TAG_EAGER_BCOPY |
                                 UCT_IFACE_FLAG_TAG_EAGER_ZCOPY;

        iface_attr->cap.tag.recv.min_recv  = 0;
        /* Bounded by the posted receive (UCP asserts a rendezvous fits), not
         * by the overflow ring. */
        iface_attr->cap.tag.recv.max_zcopy = UINT32_MAX;
        iface_attr->cap.tag.recv.max_iov   = 1; /* no send/recv SG anywhere
                                                          in this transport */
        iface_attr->cap.tag.recv.max_outstanding = iface->tag.max_outstanding;

        /* No header reservation, unlike AM (see cxi_tag.c). */
        iface_attr->cap.tag.eager.max_short = C_MAX_IDC_PAYLOAD_UNR;
        iface_attr->cap.tag.eager.max_bcopy = ucs_min(iface->tag.max_msg,
                                                      iface->tx.max_bcopy);
        iface_attr->cap.tag.eager.max_zcopy = iface->tag.max_msg;
        iface_attr->cap.tag.eager.max_iov   = 1;

        /*
         * max_hdr covers ucp_tag_offload_unexp_rndv_hdr_t (17), which UCP packs
         * into every offloaded rendezvous. max_zcopy and max_iov follow from
         * c_full_dma_cmd.
         */
        iface_attr->cap.flags             |= UCT_IFACE_FLAG_TAG_RNDV_ZCOPY;
        iface_attr->cap.tag.rndv.max_hdr   = UCT_CXI_TAG_RNDV_MAX_HDR;
        iface_attr->cap.tag.rndv.max_zcopy = UINT32_MAX;
        iface_attr->cap.tag.rndv.max_iov   = 1;
    }

    iface_attr->device_addr_len     = sizeof(uct_cxi_device_addr_t);
    iface_attr->iface_addr_len      = sizeof(uct_cxi_iface_addr_t);
    iface_attr->ep_addr_len         = 0;
    iface_attr->max_conn_priv       = 0;
    iface_attr->max_num_eps         = UCS_MEMUNITS_INF;
    iface_attr->bandwidth.dedicated = 25000.0 * UCS_MBYTE; /* 200 Gb/s */
    iface_attr->bandwidth.shared    = 0;
    iface_attr->latency             = ucs_linear_func_make(1500e-9, 0);
    iface_attr->overhead            = 80e-9;
    iface_attr->priority            = 0;

    return UCS_OK;
}

/*
 * SETSTATE(ENABLED) for \a pte if it is DISABLED, within a per-PTE flap limit.
 * The state is queried, not inferred from a STATE_CHANGE, which can be lost.
 */
static void uct_cxi_iface_pte_recover(uct_cxi_iface_t *iface,
                                      struct cxil_pte *pte,
                                      uct_cxi_pte_fc_t *fc)
{
    struct cxi_pte_status pte_s = {};
    struct c_set_state_cmd ss   = {};
    ucs_time_t now;
    ucs_status_t status;

    if ((pte == NULL) || fc->gave_up) {
        return;
    }
    if ((cxil_pte_status(pte, &pte_s) != 0) ||
        (pte_s.state != C_PTLTE_DISABLED)) {
        return;
    }

    now = ucs_get_time();
    if ((fc->flap_window_start == 0) ||
        (now - fc->flap_window_start > iface->eq_flap_window)) {
        fc->flap_window_start = now;
        fc->flap_count        = 0;
    }
    if (++fc->flap_count > iface->eq_flap_limit) {
        ucs_error("cxi PTE ptn=%u: exceeded %u disable/re-enable cycles "
                  "within the flap window, giving up (PTE stays disabled)",
                  pte->ptn, iface->eq_flap_limit);
        fc->gave_up = 1;
        return;
    }

    ss.command.opcode = C_CMD_TGT_SETSTATE;
    ss.ptlte_index    = pte->ptn;
    ss.ptlte_state    = C_PTLTE_ENABLED;
    ss.drop_count     = pte_s.drop_count;

    status = uct_cxi_iface_tgt_post(iface, &ss);
    if (ucs_unlikely(UCS_STATUS_IS_ERR(status))) {
        ucs_warn("cxi PTE ptn=%u: SETSTATE post failed: %s", pte->ptn,
                 ucs_status_string(status));
        return;
    }
    ucs_debug("cxi PTE ptn=%u: recovering (flap %u/%u), SETSTATE ENABLED "
              "drop_count=%u",
              pte->ptn, fc->flap_count, iface->eq_flap_limit, pte_s.drop_count);
}

/*
 * Recover every flow-control PTE found DISABLED, once the EQ has drained
 * (eq.need_to_drain reached 0).
 */
static void uct_cxi_iface_recover_ptes(uct_cxi_iface_t *iface)
{
    uct_cxi_iface_pte_recover(iface, iface->am.pte, &iface->am.fc);
    uct_cxi_iface_pte_recover(iface, iface->tag.pte, &iface->tag.fc);
    uct_cxi_iface_pte_recover(iface, iface->rdzv.pte, &iface->rdzv.fc);
}

/* The PTE and recovery state matching a STATE_CHANGE's ptlte_index, or NULL. */
static uct_cxi_pte_fc_t *uct_cxi_iface_pte_by_index(uct_cxi_iface_t *iface,
                                                    uint16_t ptlte_index,
                                                    struct cxil_pte **pte_p)
{
    if ((iface->am.pte != NULL) && (ptlte_index == iface->am.pte->ptn)) {
        *pte_p = iface->am.pte;
        return &iface->am.fc;
    }
    if ((iface->tag.pte != NULL) && (ptlte_index == iface->tag.pte->ptn)) {
        *pte_p = iface->tag.pte;
        return &iface->tag.fc;
    }
    if ((iface->rdzv.pte != NULL) && (ptlte_index == iface->rdzv.pte->ptn)) {
        *pte_p = iface->rdzv.pte;
        return &iface->rdzv.fc;
    }
    *pte_p = NULL;
    return NULL;
}

/*
 * A PTE changed state (flow control disabled it, or it was re-enabled). A
 * DISABLED report is a new NIC-initiated disable (rc OK) or the rejection
 * (C_RC_NO_MATCH) of our SETSTATE because drop_count moved; only rc tells them
 * apart. Out of line to keep the inlined dispatch small.
 */
static UCS_F_NOINLINE void
uct_cxi_iface_handle_state_change(uct_cxi_iface_t *iface, uct_cxi_eq_t *eq,
                                  const union c_event *event)
{
    uint8_t ptlte_state  = event->tgt_long.initiator.state_change.ptlte_state;
    uint8_t sc_reason    = event->tgt_long.initiator.state_change.sc_reason;
    int rc               = cxi_event_rc(event);
    uint16_t ptlte_index = event->tgt_long.ptlte_index;

    ucs_warn("cxi PTE state change: ptn=%u ptlte_state=%u "
             "sc_reason=%u sc_nic_auto=%u rc=%d",
             (unsigned)ptlte_index, (unsigned)ptlte_state, (unsigned)sc_reason,
             (unsigned)event->tgt_long.initiator.state_change.sc_nic_auto, rc);

    if (rc != C_RC_OK) {
        /* Our SETSTATE was rejected (drop_count raced): not EQ pressure, so
         * retry at once with a fresh read. */
        struct cxil_pte *pte;
        uct_cxi_pte_fc_t *fc = uct_cxi_iface_pte_by_index(iface, ptlte_index,
                                                          &pte);
        if (fc != NULL) {
            uct_cxi_iface_pte_recover(iface, pte, fc);
        }
    } else if (ptlte_state == C_PTLTE_DISABLED) {
        if (sc_reason == C_SC_FC_EQ_FULL) {
            /*
             * Disabled for EQ capacity: affects every PTE on the RX EQ;
             * recovery waits for the drain (need_to_drain).
             */
            if (eq->need_to_drain == 0) {
                eq->need_to_drain = (eq->num_events * eq->drain_pct) / 100;
            }
        } else if ((iface->am.pte != NULL) &&
                   (ptlte_index == iface->am.pte->ptn)) {
            /*
             * AM matching resources exhausted (all ring buffers full): gate AM
             * sends and recover now, as draining frees no buffers.
             */
            iface->am.fc.exhausted = 1;
            uct_cxi_iface_pte_recover(iface, iface->am.pte, &iface->am.fc);
        }
    } else if (ptlte_state == C_PTLTE_ENABLED) {
        /* Re-enabled: clear AM matching-resource exhaustion (the drain
         * countdown clears itself). */
        if ((iface->am.pte != NULL) && (ptlte_index == iface->am.pte->ptn)) {
            iface->am.fc.exhausted = 0;
        }
    }
}

void uct_cxi_tx_emit_failed(const void *obj, const char *what, int ret)
{
    ucs_error("cxi %p %s emit failed: %d", obj, what, ret);
}

/* Log a failed TX completion; out of line to keep the completion path small. */
static UCS_F_NOINLINE void uct_cxi_iface_tx_error(uct_cxi_iface_t *iface,
                                                  const union c_event *event,
                                                  uct_cxi_ep_t *ep)
{
    ucs_error("cxi TX event %d error: rc=%d ep %p", (int)event->hdr.event_type,
              cxi_event_rc(event), ep);
    if (cxi_event_rc(event) == C_RC_ENTRY_NOT_FOUND && iface->am.pte != NULL) {
        struct cxi_pte_status pte_s = {};
        if (cxil_pte_status(iface->am.pte, &pte_s) == 0) {
            ucs_error("cxi AM PTE state=%u drop_count=%u ule_count=%u",
                      pte_s.state, pte_s.drop_count, pte_s.ule_count);
        }
    }
}

/* A counted post failed: its event is what completes it. */
void uct_cxi_iface_ct_error(uct_cxi_iface_t *iface, const union c_event *event)
{
    uint64_t idx = event->init_short.user_ptr >> UCT_CXI_USER_PTR_CT_SHIFT;
    uct_cxi_iface_ct_t *ct = &iface->tx.ct.slots[idx];

    uct_cxi_iface_tx_error(iface, event, ct->ep);
    ct->status = uct_cxi_rc_to_status(cxi_event_rc(event));
    ct->done++;
}

/*
 * A Put the NIC could not place in an AM buffer (no message): the sender takes
 * its credits back from the ACK, so there is nothing to return.
 */
static UCS_F_NOINLINE void
uct_cxi_iface_am_put_failed(uct_cxi_iface_t *iface, const union c_event *event)
{
    int buf_idx = (int)event->tgt_long.buffer_id;

    ucs_error("cxi AM Put failed: rc=%d buf=%d rlength=%u mlength=%u, "
              "message dropped",
              (int)event->tgt_long.return_code, buf_idx,
              (unsigned)event->tgt_long.rlength,
              (unsigned)event->tgt_long.mlength);

    /* The buffer's fate does not depend on how this Put went. */
    if (event->tgt_long.auto_unlinked) {
        uct_cxi_iface_post_am_le(iface, buf_idx, 1);
    }
}

/*
 * Settle the flow-control charge of a completed send; \a slots, \a cls and
 * \a units are the charge (0 slots: uncharged).
 */
static UCS_F_ALWAYS_INLINE void
uct_cxi_iface_ep_tx_credits(uct_cxi_iface_t *iface, const union c_event *event,
                            uct_cxi_ep_t *ep, ucs_status_t status, unsigned cls,
                            unsigned slots, unsigned units)
{
    if (ucs_unlikely(status != UCS_OK)) {
        uct_cxi_iface_tx_error(iface, event, ep);
#ifndef UCT_CXI_DISABLE_FC
        /* The message did not reach the target's software, so the target will
         * never hand back what it cost: take it back. */
        if (slots != 0) {
            uct_cxi_fc_refund(iface, ep, cls, slots, units);
        }
#endif
    }
#ifndef UCT_CXI_DISABLE_FC
    else if ((slots != 0) && (cls == UCT_CXI_FC_TAG) &&
             (event->init_short.ptl_list == C_PTL_LIST_PRIORITY)) {
        /*
         * A message that matched a posted receive is not tracked by the target,
         * so take its charge back now; one on the overflow list is returned by
         * the target.
         */
        uct_cxi_fc_reclaim(iface, ep->peer, cls, slots, units);
    }
#endif
}

/*
 * Retire a completed send from its ep, and complete the flushes waiting for it.
 * Runs after the send's own completion, so that a flush never completes before
 * the sends it covers.
 */
static UCS_F_ALWAYS_INLINE void
uct_cxi_iface_ep_tx_retire(uct_cxi_iface_t *iface, const union c_event *event,
                           uct_cxi_ep_t *ep, ucs_status_t status)
{
    ep->outstanding--;
    iface->tx.outstanding--;
    if (ucs_unlikely(!ucs_queue_is_empty(&ep->flush_q))) {
        uct_cxi_ep_flush_notify(ep, status);
    }
    ucs_trace("cxi TX event %d rc=%d ep %p outstanding=%u",
              (int)event->hdr.event_type, cxi_event_rc(event), ep,
              ep->outstanding);
}

/* The flow-control charge of an op, cleared as read so a pooled op never looks
 * charged. Returns its event slots (0: uncharged). */
static UCS_F_ALWAYS_INLINE unsigned
uct_cxi_op_fc_take(uct_cxi_send_op_t *op, unsigned *cls_p, unsigned *units_p)
{
#ifndef UCT_CXI_DISABLE_FC
    unsigned slots = op->fc_slots;

    *cls_p       = op->fc_class;
    *units_p     = op->fc_units;
    op->fc_slots = 0;
    return slots;
#else
    *cls_p = 0;
    *units_p = 0;
    return 0;
#endif
}

/* Free an ep that uct_ep_destroy() left alive for its in-flight sends, once the
 * last one has completed. */
static UCS_F_ALWAYS_INLINE void
uct_cxi_iface_ep_release(uct_cxi_iface_t *iface, uct_cxi_ep_t *ep)
{
    khiter_t iter;

    if (ucs_unlikely(ep->destroyed) && (ep->outstanding == 0)) {
        iter = kh_get(uct_cxi_zombie_ep_hash, &iface->tx.zombie_eps,
                      (uintptr_t)ep);
        ucs_assert(iter != kh_end(&iface->tx.zombie_eps));
        kh_del(uct_cxi_zombie_ep_hash, &iface->tx.zombie_eps, iter);
        uct_cxi_ep_free(ep);
    }
}

/*
 * TX holds the ACK and REPLY of our commands; RX everything raised by the data-
 * path PTEs plus Get replies posted to it from handlers; Control the control
 * PTE and control send completions. They are polled separately.
 */
#define UCT_CXI_TX_EVENT_MASK (UCS_BIT(C_EVENT_ACK) | UCS_BIT(C_EVENT_REPLY))

/* Rare paths of dispatch and polling, out of line to keep the inlined fast
 * paths small. */

/* An event the queue \a eq has no handler for. */
static UCS_F_NOINLINE void
uct_cxi_iface_event_unhandled(const uct_cxi_eq_t *eq,
                              const union c_event *event)
{
    ucs_info("cxi iface_progress: unhandled %s event type %d rc=%d", eq->name,
             (int)event->hdr.event_type, cxi_event_rc(event));
}

static UCS_F_NOINLINE void
uct_cxi_iface_stray_put_overflow(const union c_event *event)
{
    ucs_info("cxi C_EVENT_PUT_OVERFLOW: ptl_list=%d am_id=%u "
             "mlength=%u start=0x%lx remote_offset=0x%lx rc=%d",
             (int)event->tgt_long.ptl_list,
             (unsigned)(event->tgt_long.match_bits & 0x1f),
             (unsigned)event->tgt_long.mlength,
             (unsigned long)event->tgt_long.start,
             (unsigned long)event->tgt_long.remote_offset, cxi_event_rc(event));
}

static UCS_F_NOINLINE void
uct_cxi_iface_stray_unlink(const union c_event *event)
{
    /*
     * Auto-unlink reposts via auto_unlinked on the triggering PUT; a genuine
     * UNLINK is a manual one (teardown).
     */
    ucs_debug("cxi AM LE C_EVENT_UNLINK buf=%d (manual)",
              (int)event->tgt_long.buffer_id);
}

/* \a eq lost events because it was full. */
static UCS_F_NOINLINE void
uct_cxi_iface_eq_drops(uct_cxi_iface_t *iface, uct_cxi_eq_t *eq)
{
    ucs_error("cxi %s EQ drop detected: events lost (EQ full)", eq->name);

    /* Only the RX queue has PTEs to recover: the TX queue is bounded by the
     * sends in flight, so losing events there is a bug, not pressure. */
    if ((eq == &iface->rx_eq) && (eq->need_to_drain == 0)) {
        eq->need_to_drain = (eq->num_events * eq->drain_pct) / 100;
    }
    cxi_eq_ack_drops(eq->evtq);
}

/*
 * Drain countdown after a drop: each processed event counts, an under-count of
 * the room freed. At zero, recover the disabled PTEs.
 */
static UCS_F_NOINLINE void
uct_cxi_iface_rx_drain_step(uct_cxi_iface_t *iface, uct_cxi_eq_t *eq)
{
    if (--eq->need_to_drain == 0) {
        uct_cxi_iface_recover_ptes(iface);
    }
}

/*
 * TX: each event completes a send, found by its user_ptr: an IDC short by its
 * ep alone, anything else by a send op.
 */
static UCS_F_ALWAYS_INLINE void
uct_cxi_iface_handle_tx_event(uct_cxi_iface_t *iface,
                              const union c_event *event)
{
    uint64_t user_ptr;

    if (ucs_unlikely(
                !(UCS_BIT(event->hdr.event_type) & UCT_CXI_TX_EVENT_MASK))) {
        uct_cxi_iface_event_unhandled(&iface->tx_eq, event);
        return;
    }

    /* Every command that reports on the TX queue carries a user_ptr. */
    user_ptr = event->init_short.user_ptr;
    ucs_assert(user_ptr != 0);

    if (ucs_unlikely((user_ptr & UCT_CXI_USER_PTR_CT) == UCT_CXI_USER_PTR_CT)) {
        uct_cxi_iface_ct_error(iface, event);
        return;
    }

    if (user_ptr & UCT_CXI_USER_PTR_SHORT) {
        /* IDC short, tracked by its ep alone (no op) -- see
         * uct_cxi_idc_track_hdr, which also left its cost in the top byte. */
        uct_cxi_ep_t *ep = (uct_cxi_ep_t*)(uintptr_t)(
                user_ptr & UCT_CXI_USER_PTR_PTR_MASK &
                ~(UCT_CXI_USER_PTR_SHORT | UCT_CXI_USER_PTR_TAG));
        ucs_status_t status;
        unsigned cls;
        unsigned slots;

        if (user_ptr & UCT_CXI_USER_PTR_TAG) {
            cls   = UCT_CXI_FC_TAG;
            slots = UCT_CXI_FC_SLOTS_TAG_EAGER;
        } else {
            cls   = UCT_CXI_FC_AM;
            slots = UCT_CXI_FC_SLOTS_AM;
        }
        if (!(user_ptr & UCT_CXI_USER_PTR_CREDITED)) {
            slots = 0;
        }

        status = uct_cxi_rc_to_status(cxi_event_rc(event));
        uct_cxi_iface_ep_tx_credits(iface, event, ep, status, cls, slots,
                                    (unsigned)((user_ptr >>
                                                UCT_CXI_USER_PTR_UNITS_SHIFT) &
                                               UCT_CXI_USER_PTR_UNITS_MASK));
        uct_cxi_iface_ep_tx_retire(iface, event, ep, status);
        uct_cxi_iface_ep_release(iface, ep);
#ifndef UCT_CXI_DISABLE_FC
    } else if (user_ptr & UCT_CXI_USER_PTR_CTRL) {
        /* A control message, tracked by its request. */
        uct_cxi_iface_ctrl_tx_done(iface,
                                   (uct_cxi_ctrl_req_t*)(uintptr_t)(
                                           user_ptr & ~UCT_CXI_USER_PTR_CTRL),
                                   event);
#endif
    } else {
        uct_cxi_send_op_t *op = (uct_cxi_send_op_t*)(uintptr_t)user_ptr;
        uct_cxi_ep_t *ep      = op->ep;
        ucs_status_t status   = uct_cxi_rc_to_status(cxi_event_rc(event));
        unsigned cls;
        unsigned units;

        /* ACK: a restricted PUT or DMA send is done; REPLY: GET data returned.
         * Ops without an ep complete on the RX queue and never get here. */
        ucs_assert(ep != NULL);

        {
            unsigned slots = uct_cxi_op_fc_take(op, &cls, &units);

            uct_cxi_iface_ep_tx_credits(iface, event, ep, status, cls, slots,
                                        units);
        }

        if (op->handler != NULL) {
            op->handler(op, status); /* bcopy: handler owns comp + mpool_put */
        } else {
            if (op->comp != NULL) {
                uct_invoke_completion(op->comp, status);
            }
            ucs_mpool_put(op); /* zcopy / short */
        }
        uct_cxi_iface_ep_tx_retire(iface, event, ep, status);
        uct_cxi_iface_ep_release(iface, ep);
    }
}

/*
 * RX, C_EVENT_PUT on the AM PTE: deliver the message, return its sender's
 * credits, repost the buffer if retired.
 */
static UCS_F_ALWAYS_INLINE void
uct_cxi_iface_rx_am(uct_cxi_iface_t *iface, const union c_event *event)
{
#ifndef UCT_CXI_DISABLE_FC
    uct_cxi_peer_t *peer = NULL;

    /*
     * Piggybacked credits are for what we send to the sender; a sender without
     * flow control has no peer record.
     */
    if (ucs_likely(iface->fc.enabled)) {
        peer = uct_cxi_fc_rx_peer(iface,
                                  event->tgt_long.initiator.initiator.process);
        if ((peer != NULL) &&
            (event->tgt_long.match_bits & UCT_CXI_FC_PB_VALID)) {
            uct_cxi_fc_apply_piggyback(iface, peer, event->tgt_long.match_bits);
        }
    }
#endif

    {
        /* start is the absolute IOVA of the first byte the NIC wrote, in the
         * buffer registered at iova_offset + its address. */
        void *data   = (void*)(uintptr_t)(event->tgt_long.start -
                                          iface->am.rx_mh.iova_offset);
        uint32_t len = event->tgt_long.mlength;
        uint64_t hdr;

        if (ucs_unlikely(event->tgt_long.match_bits &
                         UCT_CXI_RNDV_HDR_ANNOUNCE_FLAG)) {
            /* Transport-internal rendezvous-header announce, not a user AM. */
            uct_cxi_iface_handle_rndv_hdr_announce(iface, event, data, len);
        } else {
            if (event->tgt_long.match_bits & UCT_CXI_AM_HDR_FLAG) {
                unsigned hdr_len = (unsigned)event->tgt_long.remote_offset;

                hdr = event->tgt_long.header_data;
                ucs_assert(hdr_len <= sizeof(hdr));
                if (len == 0) {
                    /* Nothing was placed, so the bytes in front of it may
                     * belong to a message not processed yet */
                    data = &hdr;
                } else {
                    data = (uint8_t*)data - hdr_len;
                    memcpy(data, &hdr, hdr_len);
                }
                len += hdr_len;
            }

            uct_iface_trace_am(&iface->super, UCT_AM_TRACE_TYPE_RECV,
                               (uint8_t)(event->tgt_long.match_bits & 0x1f),
                               data, len, "RX: AM");
            uct_iface_invoke_am(&iface->super,
                                (uint8_t)(event->tgt_long.match_bits & 0x1f),
                                data, len, 0);
        }
    }

#ifndef UCT_CXI_DISABLE_FC
    /* Processed: return the sender's credits (its charge was the length before
     * any header was prepended). */
    if (peer != NULL) {
        uct_cxi_fc_rx_done(iface, peer, UCT_CXI_FC_AM, UCT_CXI_FC_SLOTS_AM,
                           event->tgt_long.mlength);
    }
#endif

    if (ucs_unlikely(event->tgt_long.auto_unlinked)) {
        /* This Put retired the buffer (min_free). Puts are processed in
         * placement order, so it is the buffer's last one: repost it here. */
        uct_cxi_iface_post_am_le(iface, (int)event->tgt_long.buffer_id, 1);
    }
}

/* A failed Put on a PTE other than the tag one reports its rc; the rest are
 * AMs. */
static UCS_F_ALWAYS_INLINE void
uct_cxi_iface_am_deliver(uct_cxi_iface_t *iface, const union c_event *event)
{
    if (ucs_unlikely(event->tgt_long.return_code != C_RC_OK)) {
        uct_cxi_iface_am_put_failed(iface, event);
    } else {
        uct_cxi_iface_rx_am(iface, event);
    }
}

/* Where in its buffer the message of an AM Put event starts */
static UCS_F_ALWAYS_INLINE uint64_t uct_cxi_iface_am_offset(
        const uct_cxi_iface_t *iface, const union c_event *event)
{
    return event->tgt_long.start - iface->am.rx_mh.iova_offset -
           (uintptr_t)iface->am.rx_base -
           (event->tgt_long.buffer_id * iface->am.buf_size);
}

/* Hold \a event, which starts at \a offset, until the Puts before it are in */
static UCS_F_NOINLINE void uct_cxi_iface_am_defer(uct_cxi_iface_t *iface,
                                                  const union c_event *event,
                                                  uint64_t offset)
{
    unsigned idx          = event->tgt_long.buffer_id;
    ucs_list_link_t *head = &iface->am.early[idx];
    ucs_list_link_t *pos;
    uct_cxi_am_early_t *early;

    ucs_assertv(offset > iface->am.next[idx],
                "buf %u offset %" PRIu64 " expected %" PRIu64, idx, offset,
                iface->am.next[idx]);

    early = ucs_mpool_get(&iface->am.early_mp);
    if (ucs_unlikely(early == NULL)) {
        ucs_fatal("cxi %p: no memory to hold an early AM event", iface);
    }
    /* The event is as long as its target form, not as the union */
    memcpy(&early->event.tgt_long, &event->tgt_long, sizeof(event->tgt_long));

    /* Search from the tail, where a later offset usually goes */
    for (pos = head->prev; pos != head; pos = pos->prev) {
        if (uct_cxi_iface_am_offset(
                    iface,
                    &ucs_container_of(pos, uct_cxi_am_early_t, list)->event) <
            offset) {
            break;
        }
    }
    ucs_list_insert_after(pos, &early->list);
    iface->am.num_early++;
}

/* Process the held events of buffer \a idx that no longer have a gap before
 * them. The one that retired the buffer is the last, and reposts it. */
static UCS_F_NOINLINE void
uct_cxi_iface_am_drain(uct_cxi_iface_t *iface, unsigned idx)
{
    uct_cxi_am_early_t *early;
    uint64_t offset;

    while (!ucs_list_is_empty(&iface->am.early[idx])) {
        early = ucs_list_head(&iface->am.early[idx], uct_cxi_am_early_t, list);
        offset = uct_cxi_iface_am_offset(iface, &early->event);
        if (offset != iface->am.next[idx]) {
            break;
        }

        ucs_list_del(&early->list);
        iface->am.next[idx] = offset + early->event.tgt_long.mlength;
        uct_cxi_iface_am_deliver(iface, &early->event);
        ucs_mpool_put(early);
    }
}

/*
 * A Put event of the AM PTE, processed in placement order within its buffer: an
 * earlier message must be done with before the bytes in front of a later one
 * are written (header prepend) and before the buffer is reposted.
 */
static UCS_F_ALWAYS_INLINE void
uct_cxi_iface_am_put(uct_cxi_iface_t *iface, const union c_event *event)
{
    unsigned idx;
    uint64_t offset;

    /* Without a payload nothing was placed: there is no order to keep */
    if (ucs_unlikely(event->tgt_long.mlength == 0)) {
        uct_cxi_iface_am_deliver(iface, event);
        return;
    }

    idx    = event->tgt_long.buffer_id;
    offset = uct_cxi_iface_am_offset(iface, event);
    if (ucs_unlikely(offset != iface->am.next[idx])) {
        uct_cxi_iface_am_defer(iface, event, offset);
        return;
    }

    /* Before delivery, as a repost resets it */
    iface->am.next[idx] = offset + event->tgt_long.mlength;
    uct_cxi_iface_am_deliver(iface, event);
    if (ucs_unlikely(!ucs_list_is_empty(&iface->am.early[idx]))) {
        uct_cxi_iface_am_drain(iface, idx);
    }
}

void uct_cxi_iface_test_am_put(uct_cxi_iface_t *iface,
                               const union c_event *event)
{
    uct_cxi_iface_am_put(iface, event);
}

/*
 * RX, C_EVENT_PUT: ptl_list tells the tag PTE's LE populations apart; the rest
 * are AMs, or failed Puts.
 */
static UCS_F_ALWAYS_INLINE void
uct_cxi_iface_rx_put(uct_cxi_iface_t *iface, const union c_event *event)
{
    if (event->tgt_long.ptlte_index == iface->tag.ptn) {
        /*
         * Tag receive. A direct-matched rendezvous Put's eager prefix also
         * lands here (rendezvous == 1): route by that flag.
         */
        if (event->tgt_long.ptl_list == C_PTL_LIST_OVERFLOW) {
            uct_cxi_iface_tag_handle_ovf_arrival(iface, event);
        } else if (event->tgt_long.rendezvous) {
            uct_cxi_iface_tag_handle_rdzv_match(iface, event);
        } else {
            uct_cxi_iface_tag_handle_eager_match(iface, event);
        }
    } else if (ucs_likely(event->tgt_long.ptlte_index == iface->am.pte->ptn)) {
        uct_cxi_iface_am_put(iface, event);
    } else {
        uct_cxi_iface_am_deliver(iface, event);
    }
}

/*
 * RX, C_EVENT_REPLY: completion of a Get issued from a handler: the NIC's own
 * rendezvous Get (bit-packed user_ptr) or one of ours (op without an ep).
 */
static UCS_F_ALWAYS_INLINE void
uct_cxi_iface_rx_reply(uct_cxi_iface_t *iface, const union c_event *event)
{
    if (event->init_short.rendezvous) {
        uct_cxi_iface_tag_handle_rdzv_reply(iface, event);
    } else {
        uct_cxi_send_op_t *op = (uct_cxi_send_op_t*)(uintptr_t)
                                        event->init_short.user_ptr;

        ucs_assert(op != NULL);
        ucs_assert(op->ep == NULL);
        op->handler(op, uct_cxi_rc_to_status(cxi_event_rc(event)));
    }
}

/*
 * RX, C_EVENT_PUT_OVERFLOW on the tag PTE: a SEARCH_AND_DELETE "found" or the
 * delayed match of a real receive.
 */
static UCS_F_ALWAYS_INLINE void
uct_cxi_iface_rx_put_overflow(uct_cxi_iface_t *iface,
                              const union c_event *event)
{
    if (ucs_unlikely(event->tgt_long.ptlte_index != iface->tag.ptn)) {
        uct_cxi_iface_stray_put_overflow(event);
    } else if (event->tgt_long.buffer_id ==
               UCT_CXI_TAG_SEARCH_DELETE_BUFFER_ID) {
        uct_cxi_iface_tag_handle_search_delete_found(iface, event);
    } else if (event->tgt_long.rendezvous) {
        uct_cxi_iface_tag_handle_rdzv_match(iface, event);
    } else {
        uct_cxi_iface_tag_handle_eager_match(iface, event);
    }
}

/*
 * RX: events from our PTEs and Get completions; a message landing is tested
 * first.
 */
static UCS_F_ALWAYS_INLINE void
uct_cxi_iface_handle_rx_event(uct_cxi_iface_t *iface,
                              const union c_event *event)
{
    if (ucs_likely(event->hdr.event_type == C_EVENT_PUT)) {
        uct_cxi_iface_rx_put(iface, event);
        return;
    }

    switch (event->hdr.event_type) {
    case C_EVENT_REPLY:
        uct_cxi_iface_rx_reply(iface, event);
        break;
    case C_EVENT_PUT_OVERFLOW:
        uct_cxi_iface_rx_put_overflow(iface, event);
        break;
    case C_EVENT_RENDEZVOUS:
        /* Direct-matched rendezvous Put, always on the priority list; joins
         * tag_handle_rdzv_match's three-event accounting. */
        if (ucs_likely(event->tgt_long.ptlte_index == iface->tag.ptn)) {
            uct_cxi_iface_tag_handle_rdzv_match(iface, event);
        } else {
            uct_cxi_iface_event_unhandled(&iface->rx_eq, event);
        }
        break;
    case C_EVENT_GET:
        /* A peer's Get read from our exposed rendezvous catch-all LE -- the
         * send side of a rendezvous transfer completing. */
        if (ucs_likely(event->tgt_long.ptlte_index == iface->rdzv.ptn)) {
            uct_cxi_iface_tag_handle_rdzv_get(iface, event);
        } else {
            uct_cxi_iface_event_unhandled(&iface->rx_eq, event);
        }
        break;
    case C_EVENT_LINK:
        /* The source LE of a LAC, posted by the first send from it */
        if (ucs_likely(event->tgt_long.ptlte_index == iface->rdzv.ptn)) {
            uct_cxi_iface_tag_handle_rdzv_link(iface, event);
        } else {
            uct_cxi_iface_event_unhandled(&iface->rx_eq, event);
        }
        break;
    case C_EVENT_SEARCH:
        if (event->tgt_long.ptlte_index != iface->tag.ptn) {
            uct_cxi_iface_event_unhandled(&iface->rx_eq, event);
        } else if (event->tgt_long.buffer_id ==
                   UCT_CXI_TAG_SEARCH_DELETE_BUFFER_ID) {
            uct_cxi_iface_tag_handle_search_delete_missed(iface, event);
        } else if (event->tgt_long.buffer_id == UCT_CXI_TAG_FENCE_BUFFER_ID) {
            uct_cxi_iface_tag_fence_done(iface, event);
        } else {
            uct_cxi_iface_event_unhandled(&iface->rx_eq, event);
        }
        break;
    case C_EVENT_UNLINK:
        if (event->tgt_long.ptlte_index == iface->tag.ptn) {
            uct_cxi_iface_tag_handle_unlink(iface, event);
        } else {
            uct_cxi_iface_stray_unlink(event);
        }
        break;
    case C_EVENT_STATE_CHANGE:
        uct_cxi_iface_handle_state_change(iface, &iface->rx_eq, event);
        break;
    case C_EVENT_EQ_SWITCH:
        /* The last event hardware writes to the old buffer of a resize
         * (uct_cxi_iface_eq_grow_start): switch to the new one. */
        uct_cxi_iface_eq_grow_complete(iface, &iface->rx_eq);
        break;
    default:
        uct_cxi_iface_event_unhandled(&iface->rx_eq, event);
        break;
    }
}

/* Each queue is drained for at most eq->max_poll events per call, so a flood
 * cannot keep the loop from the checks after it. */

/* Acknowledge \a n consumed events to the NIC (an MMIO store) once ack_batch of
 * them have piled up, and at once while the queue drains or resizes. */
static UCS_F_ALWAYS_INLINE void uct_cxi_eq_ack(uct_cxi_eq_t *eq, unsigned n)
{
    eq->unacked += n;
    if ((eq->unacked >= eq->ack_batch) || ucs_unlikely(eq->need_to_drain > 0) ||
        ucs_unlikely(eq->grow.resizing)) {
        cxi_eq_ack_events(eq->evtq);
        eq->unacked = 0;
    }
}

/* Poll the RX queue: events, then the drop, preemptive growth and ack
 * bookkeeping. */
static UCS_F_ALWAYS_INLINE unsigned
uct_cxi_iface_poll_rx(uct_cxi_iface_t *iface)
{
    uct_cxi_eq_t *eq = &iface->rx_eq;
    unsigned n;

    for (n = 0; n < eq->max_poll; n++) {
        const union c_event *event = cxi_eq_get_event(eq->evtq);

        if (event == NULL) {
            break;
        }

        uct_cxi_iface_handle_rx_event(iface, event);

        /* Draining back down after a drop. */
        if (ucs_unlikely(eq->need_to_drain > 0)) {
            uct_cxi_iface_rx_drain_step(iface, eq);
        }
    }

    if (ucs_unlikely(cxi_eq_get_drops(eq->evtq))) {
        uct_cxi_iface_eq_drops(iface, eq);
    }

    if (n > 0) {
        /*
         * Preemptive growth, independent of the reactive path above. The fill
         * level is reported with the events that raise it, so an idle queue
         * has nothing to look at.
         */
        if (eq->grow.enabled && !eq->grow.resizing) {
            struct c_eq_status eq_status;

            if (cxi_eq_get_status(eq->evtq, &eq_status) && eq_status.thld_sts &&
                (cxi_eq_status_fill_level(eq->evtq, &eq_status) >=
                 eq->grow.thresh_pct)) {
                uct_cxi_iface_eq_grow_start(iface, eq);
            }
        }

        uct_cxi_eq_ack(eq, n);
    }

    return n;
}

/* Poll the TX queue. It is bounded by the sends in flight and never grown, and
 * has no PTEs to recover. */
static UCS_F_ALWAYS_INLINE unsigned
uct_cxi_iface_poll_tx(uct_cxi_iface_t *iface)
{
    uct_cxi_eq_t *eq = &iface->tx_eq;
    unsigned n;

    for (n = 0; n < eq->max_poll; n++) {
        const union c_event *event = cxi_eq_get_event(eq->evtq);

        if (event == NULL) {
            break;
        }

        uct_cxi_iface_handle_tx_event(iface, event);
    }

    if (ucs_unlikely(cxi_eq_get_drops(eq->evtq))) {
        uct_cxi_iface_eq_drops(iface, eq);
    }

    if (n > 0) {
        uct_cxi_eq_ack(eq, n);
    }

    return n;
}

unsigned uct_cxi_iface_tx_poll(uct_cxi_iface_t *iface)
{
    return uct_cxi_iface_poll_tx(iface);
}

/*
 * Make room for a send refused for a full TX window: consume the ACKs of
 * restricted shorts (RMA, atomics) that have arrived, down to half the window,
 * without invoking callbacks. Stops at the first other event, at an ep with a
 * flush waiting, or when nothing has arrived. Returns whether the send can be
 * retried.
 */
int uct_cxi_iface_tx_reap(uct_cxi_iface_t *iface)
{
    uct_cxi_eq_t *eq = &iface->tx_eq;
    unsigned limit   = iface->tx.max_inflight / 2;
    unsigned n       = 0;
    const union c_event *event;
    uint64_t user_ptr;
    uct_cxi_ep_t *ep;

    if (!uct_cxi_iface_tx_blocked(iface, NULL)) {
        return 0;
    }

    /* Posts held back for a batch cannot complete. */
    if (iface->tx.unrung != 0) {
        uct_cxi_iface_tx_ring_doorbell(iface);
    }

    while (iface->tx.outstanding >= limit) {
        event = cxi_eq_peek_event(eq->evtq);
        if (event == NULL) {
            break;
        }

        user_ptr = event->init_short.user_ptr;
        ep       = (uct_cxi_ep_t*)(uintptr_t)(user_ptr &
                                              UCT_CXI_USER_PTR_PTR_MASK &
                                              ~UCT_CXI_USER_PTR_SHORT);
        if (!(UCS_BIT(event->hdr.event_type) & UCT_CXI_TX_EVENT_MASK) ||
            ((user_ptr & (UCT_CXI_USER_PTR_SHORT | UCT_CXI_USER_PTR_TAG |
                          UCT_CXI_USER_PTR_CTRL |
                          UCT_CXI_USER_PTR_CREDITED)) !=
             UCT_CXI_USER_PTR_SHORT) ||
            !ucs_queue_is_empty(&ep->flush_q)) {
            break;
        }

        cxi_eq_next_event(eq->evtq);
        uct_cxi_iface_handle_tx_event(iface, event);
        n++;
    }

    if (n > 0) {
        uct_cxi_eq_ack(eq, n);
    }

    return !uct_cxi_iface_tx_blocked(iface, NULL);
}

#ifndef UCT_CXI_DISABLE_FC
/*
 * Control: PTE arrivals. Never grown or disabled: a message that finds the
 * queue full is lost. The completions of control sends are on the TX queue.
 */
static UCS_F_ALWAYS_INLINE void
uct_cxi_iface_handle_ctrl_event(uct_cxi_iface_t *iface,
                                const union c_event *event)
{
    if (ucs_likely(event->hdr.event_type == C_EVENT_PUT)) {
        uct_cxi_iface_handle_ctrl_msg(iface, event);
    } else {
        uct_cxi_iface_event_unhandled(&iface->ctrl.eq, event);
    }
}

static UCS_F_ALWAYS_INLINE unsigned
uct_cxi_iface_poll_ctrl(uct_cxi_iface_t *iface)
{
    uct_cxi_eq_t *eq = &iface->ctrl.eq;
    unsigned n;

    for (n = 0; n < eq->max_poll; n++) {
        const union c_event *event = cxi_eq_get_event(eq->evtq);

        if (event == NULL) {
            break;
        }

        uct_cxi_iface_handle_ctrl_event(iface, event);
    }

    /* Drops are not checked: a lost CREQ is resent, a lost CREP is answered
     * again by the resent CREQ, and a GRANT is superseded by the next one. */
    if (n > 0) {
        uct_cxi_eq_ack(eq, n);
    }

    return n;
}
#endif

void uct_cxi_iface_ep_drain(uct_cxi_iface_t *iface, uct_cxi_ep_t *ep,
                            double timeout_sec)
{
    ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(timeout_sec);

    if (iface->tx.unrung != 0) {
        uct_cxi_iface_tx_ring_doorbell(iface);
    }

    while ((ep->outstanding > 0) && (ucs_get_time() < deadline)) {
        uct_cxi_iface_poll_tx(iface);
    }
}

static unsigned uct_cxi_iface_progress(uct_iface_h tl_iface)
{
    uct_cxi_iface_t *iface = ucs_derived_of(tl_iface, uct_cxi_iface_t);
    unsigned n             = 0;

    if (ucs_unlikely(iface->tx.unrung != 0)) {
        uct_cxi_iface_tx_ring_doorbell(iface);
    }

#ifndef UCT_CXI_DISABLE_FC
    /* The control channel first: it depends on nothing in the data path, and
     * its handshakes and credits are what let that path go on. */
    if (ucs_likely(iface->ctrl.enabled)) {
        n = uct_cxi_iface_poll_ctrl(iface);

        /* A grant that could not be sent goes now that completions freed room;
         * its receiver may be unable to send until it arrives. */
        if (ucs_unlikely(!ucs_list_is_empty(&iface->fc.grants))) {
            uct_cxi_fc_flush_grants(iface);
        }

        /* Handshake timers; the wheel only has timers while something waits. */
        if (ucs_unlikely(!ucs_twheel_is_empty(&iface->fc.twheel))) {
            ucs_twheel_sweep(&iface->fc.twheel, ucs_get_time());
        }
    }
#endif

    /* Each queue gets its own EQ_MAX_POLL budget, so neither a receive flood
     * nor a burst of completions can starve the other. */
    n += uct_cxi_iface_poll_rx(iface);

    /* Completing counted atomics: the flushes waiting for them */
    if (ucs_unlikely(!ucs_queue_is_empty(&iface->tx.ct_flushes))) {
        uct_cxi_iface_ct_flushes_run(iface);
    }

    /* Every event on the TX queue reports a send counted in tx.outstanding, or
     * the failure of a counted atomic. */
    if ((iface->tx.outstanding > 0) ||
        ucs_unlikely(!ucs_list_is_empty(&iface->tx.ct.active))) {
        n += uct_cxi_iface_poll_tx(iface);
    }

    /* Retry sends queued by uct_ep_pending_add(): completions may have freed
     * resources. A cheap no-op when the arbiter is empty. */
    ucs_arbiter_dispatch(&iface->tx.arbiter, 1, uct_cxi_ep_process_pending,
                         NULL);

    return n;
}

ucs_status_t uct_cxi_iface_flush(uct_iface_h tl_iface, unsigned flags,
                                 uct_completion_t *comp)
{
    uct_cxi_iface_t *iface = ucs_derived_of(tl_iface, uct_cxi_iface_t);
    ucs_status_t status;

    /* Only the eps keep a flush completion; iface-wide flushes are polled. */
    if (comp != NULL) {
        return UCS_ERR_UNSUPPORTED;
    }

    if (iface->tx.unrung != 0) {
        uct_cxi_iface_tx_ring_doorbell(iface);
    }

    status = uct_cxi_iface_ct_flush(iface);
    if ((status != UCS_OK) && (status != UCS_INPROGRESS)) {
        return status;
    }

    if ((status == UCS_OK) && (iface->tx.outstanding == 0)) {
        UCT_TL_IFACE_STAT_FLUSH(ucs_derived_of(tl_iface, uct_base_iface_t));
        return UCS_OK;
    }

    UCT_TL_IFACE_STAT_FLUSH_WAIT(ucs_derived_of(tl_iface, uct_base_iface_t));
    return UCS_INPROGRESS;
}

ucs_status_t uct_cxi_iface_get_device_address(uct_iface_h tl_iface,
                                              uct_device_addr_t *dev_addr)
{
    uct_cxi_iface_t *iface   = ucs_derived_of(tl_iface, uct_cxi_iface_t);
    uct_cxi_device_addr_t *a = (uct_cxi_device_addr_t*)dev_addr;

    a->nid = uct_cxi_iface_md(iface)->device.nid;
    return UCS_OK;
}

ucs_status_t
uct_cxi_iface_get_address(uct_iface_h tl_iface, uct_iface_addr_t *iface_addr)
{
    uct_cxi_iface_t *iface  = ucs_derived_of(tl_iface, uct_cxi_iface_t);
    uct_cxi_iface_addr_t *a = (uct_cxi_iface_addr_t*)iface_addr;

    /* Advertise only the PID; pid_offsets are protocol constants. */
    a->pid = iface->domain->pid;
    return UCS_OK;
}

int uct_cxi_iface_is_reachable(uct_iface_h tl_iface,
                               const uct_device_addr_t *dev_addr,
                               const uct_iface_addr_t *iface_addr)
{
    return 1; /* All Slingshot NIDs are fabric-reachable. */
}

int uct_cxi_iface_is_reachable_v2(const uct_iface_h tl_iface,
                                  const uct_iface_is_reachable_params_t *params)
{
    uct_cxi_iface_t *iface = ucs_derived_of(tl_iface, uct_cxi_iface_t);
    const uct_cxi_device_addr_t *dev_addr;
    const uct_cxi_iface_addr_t *iface_addr;

    if (!uct_iface_is_reachable_params_valid(
                params, UCT_IFACE_IS_REACHABLE_FIELD_DEVICE_ADDR) ||
        !uct_iface_scope_is_reachable(tl_iface, params)) {
        return 0;
    }

    /* Any NID in the DFA's range is on the fabric; a corrupted one is not. */
    dev_addr = (const uct_cxi_device_addr_t*)params->device_addr;
    if (dev_addr->nid > UCT_CXI_NID_MAX) {
        uct_iface_fill_info_str_buf(params, "invalid CXI NID 0x%x",
                                    dev_addr->nid);
        return 0;
    }

    if (params->field_mask & UCT_IFACE_IS_REACHABLE_FIELD_IFACE_ADDR) {
        iface_addr = (const uct_cxi_iface_addr_t*)params->iface_addr;
        if (iface_addr->pid >= (1u << uct_cxi_iface_md(iface)->pid_bits)) {
            uct_iface_fill_info_str_buf(params, "invalid CXI PID %u",
                                        iface_addr->pid);
            return 0;
        }
    }

    return 1;
}

UCT_TL_DEFINE_ENTRY(&uct_cxi_component, cxi, uct_cxi_query_devices,
                    uct_cxi_iface_t, "CXI_", uct_cxi_iface_config_table,
                    uct_cxi_iface_config_t);

UCT_SINGLE_TL_INIT(&uct_cxi_component, cxi, ctor, , )
