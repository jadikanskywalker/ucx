/**
 * Copyright (c) 2026. ALL RIGHTS RESERVED.
 * See file LICENSE for terms.
 *
 * CXI endpoint definitions.
 */

#ifndef UCT_CXI_EP_H
#define UCT_CXI_EP_H

#include "cxi_iface.h"

#include <uct/base/uct_iface.h>
#include <uct/api/uct.h>
#include <ucs/datastruct/arbiter.h>
#include <ucs/datastruct/queue.h>

#include <cxi_prov_hw.h>

#include <errno.h>

/**
 * Per-send tracking record, the user_ptr of its ACK/REPLY. From
 * iface->tx.op_pool, or the first field of a uct_cxi_send_desc_t for bcopy.
 *
 * handler: NULL for zcopy (invoke comp, free op). Set for bcopy: it completes
 * and frees the desc, and must not unpack data unless status == UCS_OK.
 */
typedef struct uct_cxi_send_op uct_cxi_send_op_t;

typedef void (*uct_cxi_send_op_func_t)(uct_cxi_send_op_t *op,
                                       ucs_status_t status);

struct uct_cxi_send_op {
    /* Owning EP, to decrement outstanding */
    struct uct_cxi_ep      *ep;
    /* Caller completion, or NULL */
    uct_completion_t       *comp;
    /* NULL = default zcopy path */
    uct_cxi_send_op_func_t handler;
#ifndef UCT_CXI_DISABLE_FC
    /* Flow-control cost of buffer space, in units, of class fc_class... */
    uint32_t fc_units;
    /* ...and in event slots, to take back on failure or a priority match; 0 if
     * uncharged. Must be 0 when the op is unused. */
    uint8_t fc_slots;
    /* uct_cxi_fc_class_t of the charge */
    uint8_t fc_class;
#endif
};


/**
 * Bounce-buffer descriptor for put_bcopy / get_bcopy. \a op must be first
 * (desc is the user_ptr). iova and lac are set at pool init. The payload
 * follows the struct, iface->tx.max_bcopy bytes.
 */
typedef struct uct_cxi_send_desc {
    /* Must be first */
    uct_cxi_send_op_t     op;
    /* get_bcopy: deliver data to the caller, with its arg and byte count */
    uct_unpack_callback_t unpack_cb;
    void                  *unpack_arg;
    size_t                length;
    /* Pre-computed IOVA of the data area (desc + 1) */
    uint64_t              iova;
    /* LAC of the cxil_map covering this chunk */
    uint8_t               lac;
} uct_cxi_send_desc_t;


/** A flush with a completion, waiting for the sends before it to finish. */
typedef struct uct_cxi_flush {
    ucs_queue_elem_t  queue;
    uct_completion_t  *comp;
    /* The flushed ep, set while it waits on its counted posts */
    struct uct_cxi_ep *ep;
} uct_cxi_flush_t;


/**
 * CXI endpoint. All DFAs are built at ep_create.
 *
 * dfa_rma[lac]: restricted RMA/AMO DFA; an operation uses the entry of the
 *   target buffer's LAC (rkey->lac), which selects the target PTE.
 */
typedef struct uct_cxi_ep {
    /* Must be first */
    uct_base_ep_t       super;
    uint32_t            rem_nid;
    uint32_t            rem_pid;
    /* Per-LAC DFAs (pid_offset=lac) and their idx_ext */
    union c_fab_addr    dfa_rma[UCT_CXI_MAX_LACS];
    uint8_t             dfa_rma_idx_ext[UCT_CXI_MAX_LACS];
    /* AM DFA (pid_offset=UCT_CXI_PTE_AM) and its idx_ext */
    union c_fab_addr    dfa_am;
    uint8_t             dfa_am_idx_ext;
    /* TAG DFA (pid_offset=UCT_CXI_PTE_TAG) and its idx_ext */
    union c_fab_addr    dfa_tag;
    uint8_t             dfa_tag_idx_ext;
    /* In-flight send ops for this EP */
    unsigned            outstanding;
    /* Flushes in progress (uct_cxi_flush_t), oldest first */
    ucs_queue_head_t    flush_q;
    /* Pending-request queue for this EP */
    ucs_arbiter_group_t arb_group;
#ifndef UCT_CXI_DISABLE_FC
    /* Remote iface's flow-control state, shared by its eps; NULL if off */
    struct uct_cxi_peer *peer;
    /* Next ep waiting for credits on the same peer (uct_cxi_peer_t::blocked) */
    struct uct_cxi_ep *next_blocked;
    /* Is on peer->blocked */
    uint8_t fc_listed;
#endif
    /* Destroyed with sends in flight; the last completion frees it */
    uint8_t destroyed;
    /* The last send was refused (UCS_ERR_NO_RESOURCE) and none went since */
    uint8_t no_resource;
    /* A pending request of this ep is being dispatched */
    uint8_t pending_running;
    /* The one-time rendezvous-header announce has been sent */
    uint8_t rndv_hdr_announced;
    /* Its counting event, in the iface's tx.ct.slots, or
     * UCT_CXI_CT_NONE */
    uint16_t ct;
} uct_cxi_ep_t;

static UCS_F_ALWAYS_INLINE uct_cxi_iface_t *uct_cxi_ep_iface(uct_cxi_ep_t *ep)
{
    return ucs_derived_of(ep->super.super.iface, uct_cxi_iface_t);
}

static UCS_F_ALWAYS_INLINE void
uct_cxi_send_op_set(uct_cxi_send_op_t *op, uct_cxi_ep_t *ep,
                    uct_completion_t *comp, uct_cxi_send_op_func_t handler)
{
    op->ep      = ep;
    op->comp    = comp;
    op->handler = handler;
}

/* Account a send that has been rung (undone by its completion). */
static UCS_F_ALWAYS_INLINE void
uct_cxi_ep_tx_commit(uct_cxi_ep_t *ep, uct_cxi_iface_t *iface)
{
    ep->outstanding++;
    iface->tx.outstanding++;
    ep->no_resource = 0;
}

/* Ring the doorbell, for commands that were posted in a batch: the low-latency
 * region holds one command or two, and the NIC would fetch the rest anyway. */
static UCS_F_ALWAYS_INLINE void
uct_cxi_iface_tx_ring_doorbell(uct_cxi_iface_t *iface)
{
    iface->tx.unrung = 0;
    cxi_cq_ring(iface->tx.cmdq);
}

/* Sends in flight from which posts of restricted shorts (atomics, put_short) are
 * rung in batches, and the batch, when ENABLE_RING_BATCHING is set. */
#define UCT_CXI_BURST_OUTSTANDING 2
#define UCT_CXI_BURST_BATCH       16

/*
 * Posts to ring together: a lone post is rung at once, so it keeps its latency,
 * and those of a burst, which show as sends in flight when nothing has
 * progressed in between, share a doorbell.
 */
static UCS_F_ALWAYS_INLINE unsigned
uct_cxi_iface_ring_batch(const uct_cxi_iface_t *iface)
{
    if (ucs_likely(!iface->tx.ring_batching)) {
        return 1;
    }

    return (iface->tx.outstanding >= UCT_CXI_BURST_OUTSTANDING) ?
                   UCT_CXI_BURST_BATCH :
                   1;
}

/*
 * Hand the emitted TX commands to the NIC: through the low-latency write region
 * (cxi_cq_ll_ring) while fewer than tx.ll_limit sends are outstanding, else by
 * doorbell with the NIC fetching them (cxi_cq_ring). The limit is set from
 * LLRING_MODE at init: 0 never, 1 only when idle, UINT_MAX always. Call this
 * before counting the send in tx.outstanding.
 */
static UCS_F_ALWAYS_INLINE void uct_cxi_iface_tx_ring(uct_cxi_iface_t *iface)
{
    iface->tx.unrung = 0;
    if (iface->tx.outstanding < iface->tx.ll_limit) {
        cxi_cq_ll_ring(iface->tx.cmdq);
    } else {
        cxi_cq_ring(iface->tx.cmdq);
    }
}

/*
 * Emit \a cstate on the TX queue unless it equals the last one emitted there,
 * which the NIC keeps for the IDC commands that follow. A c_state emitted but
 * not yet rung still precedes the next command, so the cache stays valid when
 * a later emit fails.
 */
static UCS_F_ALWAYS_INLINE int
uct_cxi_iface_tx_cstate(uct_cxi_iface_t *iface,
                        const struct c_cstate_cmd *cstate)
{
    int ret;

    if (iface->tx.cstate_valid &&
        (memcmp(&iface->tx.cstate, cstate, sizeof(*cstate)) == 0)) {
        return 0;
    }

    ret = cxi_cq_emit_c_state(iface->tx.cmdq, cstate);
    if (ucs_likely(ret == 0)) {
        iface->tx.cstate       = *cstate;
        iface->tx.cstate_valid = 1;
    }

    return ret;
}

/* How long uct_ep_destroy waits for the sends in flight to complete. */
#define UCT_CXI_EP_DRAIN_TIMEOUT_SEC 1.0

/* UCS_ERR_NO_RESOURCE for a send on \a ep, counted in its statistics. */
static UCS_F_ALWAYS_INLINE ucs_status_t uct_cxi_ep_no_resource(uct_cxi_ep_t *ep)
{
    UCS_STATS_UPDATE_COUNTER(ep->super.stats, UCT_EP_STAT_NO_RES, 1);
    ep->no_resource = 1;
    return UCS_ERR_NO_RESOURCE;
}

/* Emit and ring a DMA command; UCS_ERR_NO_RESOURCE if the queue is full. */
static UCS_F_ALWAYS_INLINE ucs_status_t
uct_cxi_ep_dma_post(uct_cxi_ep_t *ep, uct_cxi_iface_t *iface,
                    struct c_full_dma_cmd *cmd, const char *what)
{
    int ret = cxi_cq_emit_dma(iface->tx.cmdq, cmd);

    if (ucs_unlikely(ret != 0)) {
        uct_cxi_tx_emit_error(ep, what, ret);
        return uct_cxi_ep_no_resource(ep);
    }

    uct_cxi_iface_tx_ring(iface);
    uct_cxi_ep_tx_commit(ep, iface);
    return UCS_OK;
}

/*
 * True if a send must wait on the pending queue (UCS_ERR_NO_RESOURCE):
 *   - the target PTE hit matching-resource exhaustion (\a pte_fc, NULL for
 *     RMA/AMO);
 *   - the TX queue has no slot for another completion: each counted send
 *     yields one event, so tx.max_inflight keeps the queue from overflowing.
 *     The slots reserved for control messages are not counted.
 */
static UCS_F_ALWAYS_INLINE int
uct_cxi_iface_tx_blocked(const uct_cxi_iface_t *iface,
                         const uct_cxi_pte_fc_t *pte_fc)
{
    return ucs_unlikely(((pte_fc != NULL) && pte_fc->exhausted) ||
                        (iface->tx.outstanding - iface->tx.ctrl_used >=
                         iface->tx.max_inflight));
}

/*
 * A short (IDC) send has no descriptor: its user_ptr is the ep pointer tagged
 * with UCT_CXI_USER_PTR_SHORT (ops are aligned pointers and never have the
 * bit). Bits [62:56] carry its flow-control cost in units, bit 63 whether it
 * was charged, and bit 2 (UCT_CXI_USER_PTR_TAG) the class (set for tag
 * matching), so a failed send can be refunded.
 *
 * Active Message shorts are tracked only with flow control (no refund
 * otherwise); restricted shorts (RMA, atomics) always, for the flush.
 */
#define UCT_CXI_USER_PTR_SHORT 1ULL

/* Set in the user_ptr of a tracked short charged to the tag class. */
#define UCT_CXI_USER_PTR_TAG 4ULL

/* Set in the user_ptr of a control message: the address of its request. Sends
 * with a send op have neither this bit nor UCT_CXI_USER_PTR_SHORT. */
#define UCT_CXI_USER_PTR_CTRL 2ULL

/* The low bits of the user_ptr of a counted post, above them the index
 * of its counting event: only its failure event carries it. No other user_ptr
 * has all of SHORT, TAG and CTRL set. */
#define UCT_CXI_USER_PTR_CT       7ULL
#define UCT_CXI_USER_PTR_CT_SHIFT 8

#define UCT_CXI_USER_PTR_UNITS_SHIFT 56
#define UCT_CXI_USER_PTR_UNITS_MASK  0x7fULL
#define UCT_CXI_USER_PTR_CREDITED    (1ULL << 63)

#define UCT_CXI_USER_PTR_PTR_MASK ((1ULL << UCT_CXI_USER_PTR_UNITS_SHIFT) - 1)

/* The user_ptr of an uncharged short (put_short, atomic post). */
static UCS_F_ALWAYS_INLINE uint64_t
uct_cxi_ep_short_user_ptr(const uct_cxi_ep_t *ep)
{
    ucs_assert(((uintptr_t)ep &
                (UCT_CXI_USER_PTR_SHORT | UCT_CXI_USER_PTR_TAG)) == 0);
    ucs_assert(((uintptr_t)ep & ~UCT_CXI_USER_PTR_PTR_MASK) == 0);
    return (uint64_t)(uintptr_t)ep | UCT_CXI_USER_PTR_SHORT;
}

#ifdef UCT_CXI_DISABLE_FC

static UCS_F_ALWAYS_INLINE void
uct_cxi_idc_track_cstate(struct c_cstate_cmd *cstate, uct_cxi_iface_t *iface)
{
}

static UCS_F_ALWAYS_INLINE void
uct_cxi_idc_track_hdr(struct c_idc_msg_hdr *hdr, uct_cxi_ep_t *ep, unsigned cls,
                      unsigned units, int credited)
{
}

static UCS_F_ALWAYS_INLINE void
uct_cxi_idc_track_commit(uct_cxi_ep_t *ep, uct_cxi_iface_t *iface)
{
}

/* Flow control compiled out: nothing is charged, nothing piggybacked. */
static UCS_F_ALWAYS_INLINE ucs_status_t
uct_cxi_fc_reserve(uct_cxi_ep_t *ep, uct_cxi_iface_t *iface, unsigned cls,
                   unsigned slots, unsigned units, int *credited_p)
{
    *credited_p = 0;
    return UCS_OK;
}

static UCS_F_ALWAYS_INLINE void uct_cxi_fc_debit(uct_cxi_ep_t *ep, int credited,
                                                 unsigned cls, unsigned slots,
                                                 unsigned units)
{
}

static UCS_F_ALWAYS_INLINE uint64_t uct_cxi_fc_pb_bits(uct_cxi_ep_t *ep,
                                                       uct_cxi_iface_t *iface)
{
    return 0;
}

static UCS_F_ALWAYS_INLINE void
uct_cxi_fc_pb_sent(uct_cxi_ep_t *ep, uct_cxi_iface_t *iface, uint64_t bits)
{
}

static UCS_F_ALWAYS_INLINE void
uct_cxi_op_fc_set(uct_cxi_send_op_t *op, int credited, unsigned cls,
                  unsigned slots, unsigned units)
{
}

#else

/** Report the send's completion on the TX EQ (in the preceding c_state). */
static UCS_F_ALWAYS_INLINE void
uct_cxi_idc_track_cstate(struct c_cstate_cmd *cstate, uct_cxi_iface_t *iface)
{
    cstate->eq = iface->tx_eq.evtq->eqn;
}

/** Tag the completion with \a ep and the flow-control cost (in the message
 *  header: an unrestricted IDC ignores the c_state user_ptr). */
static UCS_F_ALWAYS_INLINE void
uct_cxi_idc_track_hdr(struct c_idc_msg_hdr *hdr, uct_cxi_ep_t *ep, unsigned cls,
                      unsigned units, int credited)
{
    ucs_assert(units <= UCT_CXI_USER_PTR_UNITS_MASK);
    hdr->user_ptr = uct_cxi_ep_short_user_ptr(ep) |
                    ((cls == UCT_CXI_FC_TAG) ? UCT_CXI_USER_PTR_TAG : 0) |
                    ((uint64_t)units << UCT_CXI_USER_PTR_UNITS_SHIFT) |
                    (credited ? UCT_CXI_USER_PTR_CREDITED : 0);
}

/** Account the send once it has been rung (undone by its completion). */
static UCS_F_ALWAYS_INLINE void
uct_cxi_idc_track_commit(uct_cxi_ep_t *ep, uct_cxi_iface_t *iface)
{
    uct_cxi_ep_tx_commit(ep, iface);
}

/** Slow path of uct_cxi_fc_reserve(): the peer is not (yet) up. */
BEGIN_C_DECLS
ucs_status_t uct_cxi_fc_reserve_slow(uct_cxi_ep_t *ep, uct_cxi_iface_t *iface,
                                     int *credited_p);
END_C_DECLS

/**
 * May a send of class \a cls costing \a slots and \a units go to this ep's
 * peer? \a *credited_p says whether it must be charged (not for LEGACY peers).
 * Else UCS_ERR_NO_RESOURCE (no credits, or handshake in flight) with
 * iface->tx.credit_block set.
 */
static UCS_F_ALWAYS_INLINE ucs_status_t
uct_cxi_fc_reserve(uct_cxi_ep_t *ep, uct_cxi_iface_t *iface, unsigned cls,
                   unsigned slots, unsigned units, int *credited_p)
{
    uct_cxi_peer_t *peer = ep->peer;

    if (ucs_likely((peer != NULL) && (peer->state == UCT_CXI_PEER_UP))) {
        if (ucs_likely((peer->tx.avail_slots >= (int32_t)slots) &&
                       (peer->tx.avail_units[cls] >= (int32_t)units))) {
            *credited_p = 1;
            return UCS_OK;
        }
        iface->tx.credit_block = 1;
        return uct_cxi_ep_no_resource(ep);
    }

    return uct_cxi_fc_reserve_slow(ep, iface, credited_p);
}

/** Charge a send that has been rung, if \a credited. */
static UCS_F_ALWAYS_INLINE void uct_cxi_fc_debit(uct_cxi_ep_t *ep, int credited,
                                                 unsigned cls, unsigned slots,
                                                 unsigned units)
{
    uct_cxi_peer_t *peer;

    if (credited) {
        peer                       = ep->peer;
        peer->tx.avail_slots      -= (int32_t)slots;
        peer->tx.avail_units[cls] -= (int32_t)units;
        peer->tx.used_slots       += slots;
        peer->tx.used_units[cls]  += units;
    }
}

/**
 * match_bits to piggyback on an Active Message to this ep's peer: the credits
 * we owe it, or 0 if less than a granule is owed (uct_cxi_fc_pb_sent() is the
 * other half).
 */
static UCS_F_ALWAYS_INLINE uint64_t uct_cxi_fc_pb_bits(uct_cxi_ep_t *ep,
                                                       uct_cxi_iface_t *iface)
{
    uct_cxi_peer_t *peer = ep->peer;
    const uint8_t *shift = iface->fc.pb_shift;
    uint64_t bits;
    unsigned cls;
    int owed;

    if (ucs_unlikely(peer == NULL)) {
        return 0;
    }

    owed = ((peer->rx.ret_slots >> shift[0]) !=
            (peer->rx.adv_slots >> shift[0]));
    for (cls = 0; cls < UCT_CXI_FC_NUM_CLASSES; cls++) {
        owed |= ((peer->rx.ret_units[cls] >> shift[1 + cls]) !=
                 (peer->rx.adv_units[cls] >> shift[1 + cls]));
    }
    if (ucs_likely(!owed)) {
        return 0;
    }

    bits = UCT_CXI_FC_PB_VALID |
           ((uint64_t)((peer->rx.ret_slots >> shift[0]) &
                       UCT_CXI_FC_PB_MASK(UCT_CXI_FC_PB_SLOT_BITS))
            << UCT_CXI_FC_PB_SLOT_SHIFT) |
           ((uint64_t)(iface->fc.epoch &
                       UCT_CXI_FC_PB_MASK(UCT_CXI_FC_PB_EPOCH_BITS))
            << UCT_CXI_FC_PB_EPOCH_SHIFT);
    for (cls = 0; cls < UCT_CXI_FC_NUM_CLASSES; cls++) {
        bits |= (uint64_t)((peer->rx.ret_units[cls] >> shift[1 + cls]) &
                           UCT_CXI_FC_PB_MASK(UCT_CXI_FC_PB_UNIT_BITS))
                << UCT_CXI_FC_PB_UNIT_SHIFT(cls);
    }
    return bits;
}

/** Advance \a *adv to \a ret rounded down to a granule, never back. */
static UCS_F_ALWAYS_INLINE void
uct_cxi_fc_pb_advance(uint32_t *adv, uint32_t ret, unsigned shift)
{
    uint32_t rounded = (ret >> shift) << shift;

    if ((int32_t)(rounded - *adv) > 0) {
        *adv = rounded;
    }
}

/** The message carrying \a bits (uct_cxi_fc_pb_bits) has been rung. */
static UCS_F_ALWAYS_INLINE void
uct_cxi_fc_pb_sent(uct_cxi_ep_t *ep, uct_cxi_iface_t *iface, uint64_t bits)
{
    uct_cxi_peer_t *peer;
    const uint8_t *shift;
    unsigned cls;

    if (ucs_likely(bits == 0)) {
        return;
    }

    peer  = ep->peer;
    shift = iface->fc.pb_shift;
    uct_cxi_fc_pb_advance(&peer->rx.adv_slots, peer->rx.ret_slots, shift[0]);
    for (cls = 0; cls < UCT_CXI_FC_NUM_CLASSES; cls++) {
        uct_cxi_fc_pb_advance(&peer->rx.adv_units[cls], peer->rx.ret_units[cls],
                              shift[1 + cls]);
    }
}

/** Record a pooled op's flow-control charge, to refund if it fails. */
static UCS_F_ALWAYS_INLINE void
uct_cxi_op_fc_set(uct_cxi_send_op_t *op, int credited, unsigned cls,
                  unsigned slots, unsigned units)
{
    op->fc_slots = credited ? (uint8_t)slots : 0;
    op->fc_class = (uint8_t)cls;
    op->fc_units = units;
}

#endif /* UCT_CXI_DISABLE_FC */

/**
 * Send \a length bytes of \a data as one unrestricted IDC message to \a dfa,
 * counted against its ep and tracked by its completion. \a cls, \a units and
 * \a credited are its flow-control charge, which the caller applies;
 * \a header_data is 0 except for a tagged software rendezvous request.
 * UCS_ERR_NO_RESOURCE if the command queue is full, with nothing counted.
 */
static UCS_F_ALWAYS_INLINE ucs_status_t uct_cxi_ep_idc_send(
        uct_cxi_ep_t *ep, uct_cxi_iface_t *iface, union c_fab_addr dfa,
        uint8_t idx_ext, uint64_t match_bits, uint64_t header_data,
        const void *data, size_t length, unsigned cls, unsigned units,
        int credited, const char *what)
{
    struct c_cstate_cmd cstate = {};
    struct c_idc_msg_hdr hdr   = {};
    int ret;

    cstate.event_send_disable = 1;
    cstate.initiator          = iface->match_id;
    cstate.index_ext          = idx_ext;
    uct_cxi_idc_track_cstate(&cstate, iface);

    ret = uct_cxi_iface_tx_cstate(iface, &cstate);
    if (ucs_unlikely(ret != 0)) {
        uct_cxi_tx_emit_error(ep, what, ret);
        return uct_cxi_ep_no_resource(ep);
    }

    hdr.dfa         = dfa;
    hdr.match_bits  = match_bits;
    hdr.header_data = header_data;
    uct_cxi_idc_track_hdr(&hdr, ep, cls, units, credited);

    ret = cxi_cq_emit_idc_msg(iface->tx.cmdq, &hdr, data, length);
    if (ucs_unlikely(ret != 0)) {
        uct_cxi_tx_emit_error(ep, what, ret);
        return uct_cxi_ep_no_resource(ep);
    }

    uct_cxi_iface_tx_ring(iface);
    uct_cxi_idc_track_commit(ep, iface);
    return UCS_OK;
}

/** Emit \a cmd (and its inline \a data) of a restricted short on \a cq. */
typedef int (*uct_cxi_emit_fn_t)(struct cxi_cq *cq, const void *cmd,
                                 const void *data, size_t length);

/*
 * Post the restricted short \a cmd, whose c_state \a cstate has its target
 * set, completed by the counting event \a ct of \a ep: no event on success, no
 * accounting per send. A full command queue is waited out here: the NIC drains
 * it without software, and a refusal would queue the post.
 */
static UCS_F_ALWAYS_INLINE ucs_status_t uct_cxi_ep_post_counted(
        uct_cxi_ep_t *ep, uct_cxi_iface_t *iface, uct_cxi_iface_ct_t *ct,
        struct c_cstate_cmd *cstate, uct_cxi_emit_fn_t emit, const void *cmd,
        const void *data, size_t length, const char *what)
{
    ucs_time_t deadline = 0;
    unsigned batch;
    int ret;

    cstate->user_ptr = ((uint64_t)ct->idx << UCT_CXI_USER_PTR_CT_SHIFT) |
                       UCT_CXI_USER_PTR_CT;
    cstate->event_success_disable = 1;
    cstate->event_ct_ack          = 1;
    cstate->ct                    = ct->hw->ctn;

    for (;;) {
        ret = uct_cxi_iface_tx_cstate(iface, cstate);
        if (ucs_likely(ret == 0)) {
            ret = emit(iface->tx.cmdq, cmd, data, length);
            if (ucs_likely(ret == 0)) {
                break;
            }
        }

        if (ucs_unlikely(ret != -ENOSPC)) {
            uct_cxi_tx_emit_error(ep, what, ret);
            return uct_cxi_ep_no_resource(ep);
        }

        /* Queue full: ring what is in it and let the NIC drain it. */
        uct_cxi_iface_tx_ring_doorbell(iface);
        if (deadline == 0) {
            deadline = ucs_get_time() + ucs_time_from_sec(1.0);
        } else if (ucs_get_time() > deadline) {
            uct_cxi_tx_emit_error(ep, what, ret);
            return uct_cxi_ep_no_resource(ep);
        }
    }

    /* Counted posts are not in tx.outstanding, which tells a burst apart for
     * uct_cxi_iface_ring_batch(): an ep with a counter is posting back to
     * back already. */
    batch = iface->tx.ring_batching ? UCT_CXI_BURST_BATCH : 1;
    if (++iface->tx.unrung >= batch) {
        uct_cxi_iface_tx_ring_doorbell(iface);
    }

    ct->posted++;
    ct->ref = 1;
    if (ucs_unlikely(!ct->active)) {
        ct->active = 1;
        ucs_list_add_tail(&iface->tx.ct.active, &ct->link);
    }

    ep->no_resource = 0;
    return UCS_OK;
}

BEGIN_C_DECLS

/** Completion handler of a send whose desc only needs returning to its pool. */
void uct_cxi_send_desc_put_comp(uct_cxi_send_op_t *op, ucs_status_t status);

/** Clean up the base ep and free \a ep. */
void uct_cxi_ep_free(uct_cxi_ep_t *ep);

/**
 * A send of \a ep completed with \a status: hand a failure to the flushes in
 * progress, and complete them all once nothing is outstanding. Call when
 * ep->flush_q is not empty.
 */
void uct_cxi_ep_flush_notify(uct_cxi_ep_t *ep, ucs_status_t status);

/**
 * Poll the TX queue until \a ep has no send outstanding, for at most
 * \a timeout_sec: the sends complete, and so do their completions.
 */
void uct_cxi_iface_ep_drain(uct_cxi_iface_t *iface, uct_cxi_ep_t *ep,
                            double timeout_sec);

/**
 * Retire the restricted-short completions that have arrived, without invoking
 * callbacks, to make room after a send was refused for a full TX window.
 * Returns 1 if the send can be retried.
 */
int uct_cxi_iface_tx_reap(uct_cxi_iface_t *iface);

/** Claim a counter for the posts of \a ep if it posts back to back, else NULL:
 *  the post then raises an event. */
uct_cxi_iface_ct_t *
uct_cxi_iface_ct_claim(uct_cxi_iface_t *iface, uct_cxi_ep_t *ep);

/** The counter \a ep posts on, claiming one if need be; NULL: use events. */
static UCS_F_ALWAYS_INLINE uct_cxi_iface_ct_t *
uct_cxi_ep_ct(uct_cxi_iface_t *iface, uct_cxi_ep_t *ep)
{
    return (ep->ct != UCT_CXI_CT_NONE) ? &iface->tx.ct.slots[ep->ct] :
                                         uct_cxi_iface_ct_claim(iface, ep);
}

/** True once every counted post of \a ep has completed; *status_p is then the
 *  first failure since the last time, or UCS_OK. */
int uct_cxi_iface_ct_done(uct_cxi_iface_t *iface, uct_cxi_ep_t *ep,
                          ucs_status_t *status_p);

/** \a ep is destroyed: drop its flushes, leave its counter to be stolen. */
void uct_cxi_iface_ct_ep_destroy(uct_cxi_iface_t *iface, uct_cxi_ep_t *ep);

/** Drop the flushes of \a ep without completing them (the iface is closing). */
void uct_cxi_ep_flush_discard(uct_cxi_ep_t *ep);

END_C_DECLS

ucs_status_t uct_cxi_ep_create(const uct_ep_params_t *params, uct_ep_h *ep_p);
void uct_cxi_ep_destroy(uct_ep_h tl_ep);

ucs_status_t
uct_cxi_ep_flush(uct_ep_h tl_ep, unsigned flags, uct_completion_t *comp);
ucs_status_t uct_cxi_ep_fence(uct_ep_h tl_ep, unsigned flags);

/** Whether @a tl_ep targets the iface at the addresses in @a params. */
int uct_cxi_ep_is_connected(uct_ep_h tl_ep,
                            const uct_ep_is_connected_params_t *params);

ucs_status_t
uct_cxi_ep_pending_add(uct_ep_h tl_ep, uct_pending_req_t *n, unsigned flags);
void uct_cxi_ep_pending_purge(uct_ep_h tl_ep, uct_pending_purge_callback_t cb,
                              void *arg);

/* Arbiter callback: drains the ep's pending requests on progress. */
ucs_arbiter_cb_result_t
uct_cxi_ep_process_pending(ucs_arbiter_t *arbiter, ucs_arbiter_group_t *group,
                           ucs_arbiter_elem_t *elem, void *arg);

#endif /* UCT_CXI_EP_H */
