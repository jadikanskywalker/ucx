/**
 * Copyright (c) 2026. ALL RIGHTS RESERVED.
 * See file LICENSE for terms.
 *
 * Counting-event completion of non-fetching atomics and put_shorts. An ep that
 * posts back to back claims a counting event of the domain (cxi_ct.h): the NIC
 * counts the ACKs of its posts instead of raising an event for each, and a
 * CT_GET makes it write the counts back when a flush wants them. The ep keeps
 * the counter until another ep of the iface steals it once drained; the iface
 * gives its counters back to the domain when it is closed.
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "cxi_ep.h"
#include "cxi_iface.h"
#include "cxi_md.h"

#include <ucs/debug/log.h>
#include <ucs/debug/memtrack_int.h>
#include <ucs/time/time.h>

#include <cassini_user_defs.h>
#include <cxi_prov_hw.h>

#include <string.h>


void uct_cxi_iface_ct_init(uct_cxi_iface_t *iface)
{
    memset(&iface->tx.ct, 0, sizeof(iface->tx.ct));
    ucs_list_head_init(&iface->tx.ct.active);
    ucs_queue_head_init(&iface->tx.ct_flushes);
    iface->tx.ct.disabled = (uct_cxi_iface_md(iface)->ct_pool.max == 0);
}

/* The state that needs hardware, opened by the first claim: an iface that
 * never posts back to back pays nothing for it. */
static void uct_cxi_iface_ct_open(uct_cxi_iface_t *iface)
{
    uct_cxi_md_t *md = uct_cxi_iface_md(iface);
    struct cxi_cq_alloc_opts cq_opts;
    uct_cxi_iface_ct_t *slots;
    int ret;

    iface->tx.ct.opened   = 1;
    iface->tx.ct.disabled = 1;

    slots = ucs_calloc(md->ct_pool.max, sizeof(*slots), "cxi ct slots");
    if (slots == NULL) {
        return;
    }

    memset(&cq_opts, 0, sizeof(cq_opts));
    cq_opts.count  = UCT_CXI_CMDQ_DEPTH;
    cq_opts.flags  = CXI_CQ_IS_TX | CXI_CQ_TX_WITH_TRIG_CMDS;
    cq_opts.policy = CXI_CQ_UPDATE_ALWAYS;
    cq_opts.lcid   = iface->tx.cp->lcid;
    ret = cxil_alloc_cmdq(md->cxi_lni, NULL, &cq_opts, &iface->tx.ct.cmdq);
    if (ret != 0) {
        ucs_warn("cxi counter command queue failed: %s, posts keep an event "
                 "each",
                 strerror(-ret));
        ucs_free(slots);
        return;
    }

    iface->tx.ct.slots    = slots;
    iface->tx.ct.disabled = 0;
}

void uct_cxi_iface_ct_close(uct_cxi_iface_t *iface)
{
    ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(1.0);
    uct_cxi_iface_ct_t *ct;
    unsigned i;

    if (iface->tx.ct.slots == NULL) {
        return;
    }

    /* A counter goes back to the domain only once its posts have completed:
     * its next owner continues from the count it has reached. */
    for (i = 0; i < iface->tx.ct.num; i++) {
        ct = &iface->tx.ct.slots[i];
        while (!uct_cxi_iface_ct_idle(iface, ct) &&
               (ucs_get_time() < deadline)) {
            uct_cxi_iface_tx_poll(iface);
        }

        if (ct->done == ct->posted) {
            ct->hw->success = ct->success;
            uct_cxi_ct_pool_release(ct->hw);
        } else {
            ucs_warn(
                    "cxi counter %u of iface %p still has posts in flight, not "
                    "given back",
                    ct->hw->ctn, iface);
        }
    }

    cxil_destroy_cmdq(iface->tx.ct.cmdq);
    ucs_free(iface->tx.ct.slots);
    iface->tx.ct.slots = NULL;
}

/* \a ct has drained: it needs no more looking at until it is posted on. */
static UCS_F_ALWAYS_INLINE void uct_cxi_iface_ct_retire(uct_cxi_iface_ct_t *ct)
{
    if (ucs_unlikely(ct->active)) {
        ct->active = 0;
        ucs_list_del(&ct->link);
    }
}

int uct_cxi_iface_ct_idle(uct_cxi_iface_t *iface, uct_cxi_iface_ct_t *ct)
{
    struct c_ct_writeback wb;
    struct c_ct_cmd cmd;
    uint64_t raw;

    if (ucs_likely(ct->done == ct->posted)) {
        uct_cxi_iface_ct_retire(ct);
        return 1;
    }

    /* Posts held back for a batch cannot complete. */
    if (iface->tx.unrung != 0) {
        uct_cxi_iface_tx_ring_doorbell(iface);
    }

    if (!ct->get_pending) {
        ct->hw->wb->ct_writeback = 0;
        memset(&cmd, 0, sizeof(cmd));
        cmd.ct = ct->hw->ctn;
        if (cxi_cq_emit_ct(iface->tx.ct.cmdq, C_CMD_CT_GET, &cmd) == 0) {
            cxi_cq_ring(iface->tx.ct.cmdq);
            ct->get_pending = 1;
        }

        return 0;
    }

    raw = *(volatile uint64_t*)ct->hw->wb;
    memcpy(&wb, &raw, sizeof(wb));
    if (wb.ct_writeback) {
        ct->get_pending = 0;
        /* A writeback requested by an earlier owner of the counter may arrive
         * late with a lower count: it tells nothing new. */
        if (wb.ct_success > ct->success) {
            ct->done   += wb.ct_success - ct->success;
            ct->success = wb.ct_success;
        }
    }

    if (ct->done != ct->posted) {
        return 0;
    }

    uct_cxi_iface_ct_retire(ct);
    return 1;
}

/* \a ct is now posted on by \a ep. */
static uct_cxi_iface_ct_t *
uct_cxi_iface_ct_assign(uct_cxi_iface_ct_t *ct, uct_cxi_ep_t *ep)
{
    ct->ep     = ep;
    ct->ref    = 1;
    ct->status = UCS_OK;
    ep->ct     = ct->idx;
    return ct;
}

/*
 * Take over the counter of another ep, for \a ep. A sweep that looks at a few
 * counters in rotation, and spares those posted on since it last passed (the
 * second chance of the clock): a counter is stolen only if its owner has been
 * idle, it has drained, and no failure of it is waiting to be reported. A
 * drained check that needs a CT_GET skips the counter and finds the writeback
 * the next time.
 */
static UCS_F_NOINLINE uct_cxi_iface_ct_t *
uct_cxi_iface_ct_steal(uct_cxi_iface_t *iface, uct_cxi_ep_t *ep)
{
    unsigned num = iface->tx.ct.num;
    uct_cxi_iface_ct_t *ct;
    unsigned n;

    for (n = 0; (n < UCT_CXI_CT_SWEEP_SLOTS) && (n < num); n++) {
        ct                = &iface->tx.ct.slots[iface->tx.ct.hand];
        iface->tx.ct.hand = (iface->tx.ct.hand + 1 == num) ?
                                    0 :
                                    (iface->tx.ct.hand + 1);

        if (ct->ep != NULL) {
            if (ct->ref) {
                ct->ref = 0;
                continue;
            }

            /* Its ep's next flush reports the failure. */
            if (ct->status != UCS_OK) {
                continue;
            }
        }

        if (!uct_cxi_iface_ct_idle(iface, ct)) {
            continue;
        }

        if (ct->ep != NULL) {
            ct->ep->ct = UCT_CXI_CT_NONE;
        }

        return uct_cxi_iface_ct_assign(ct, ep);
    }

    return NULL;
}

uct_cxi_iface_ct_t *
uct_cxi_iface_ct_claim(uct_cxi_iface_t *iface, uct_cxi_ep_t *ep)
{
    uct_cxi_ct_pool_t *pool = &uct_cxi_iface_md(iface)->ct_pool;
    uct_cxi_iface_ct_t *ct;
    uct_cxi_ct_t *hw;
    ucs_status_t status;

    if (ep->outstanding < UCT_CXI_CT_CLAIM_OUTSTANDING) {
        return NULL;
    }

    if (ucs_unlikely(iface->tx.ct.disabled)) {
        return NULL;
    }

    if (ucs_unlikely(!iface->tx.ct.opened)) {
        uct_cxi_iface_ct_open(iface);
        if (iface->tx.ct.disabled) {
            return NULL;
        }
    }

    /* While the domain has no free counter, ask again only now and then: they
     * come back only when an iface is closed. */
    if (ucs_unlikely(iface->tx.ct.full) &&
        ((++iface->tx.ct.miss % UCT_CXI_CT_RETRY_PERIOD) != 0)) {
        return NULL;
    }

    status = uct_cxi_ct_pool_claim(pool, &hw);
    if (status == UCS_OK) {
        iface->tx.ct.full = 0;
        ct                = &iface->tx.ct.slots[iface->tx.ct.num];
        memset(ct, 0, sizeof(*ct));
        ct->hw     = hw;
        ct->idx    = iface->tx.ct.num++;
        ct->posted = ct->done = ct->success = hw->success;
        return uct_cxi_iface_ct_assign(ct, ep);
    }

    if (status == UCS_ERR_BUSY) {
        return NULL;
    }

    iface->tx.ct.full = 1;
    return uct_cxi_iface_ct_steal(iface, ep);
}

int uct_cxi_iface_ct_done(uct_cxi_iface_t *iface, uct_cxi_ep_t *ep,
                          ucs_status_t *status_p)
{
    uct_cxi_iface_ct_t *ct = &iface->tx.ct.slots[ep->ct];

    if (!uct_cxi_iface_ct_idle(iface, ct)) {
        return 0;
    }

    *status_p  = ct->status;
    ct->status = UCS_OK;
    return 1;
}

ucs_status_t uct_cxi_iface_ct_flush(uct_cxi_iface_t *iface)
{
    ucs_status_t status = UCS_OK;
    int in_progress     = 0;
    uct_cxi_iface_ct_t *ct, *next;

    ucs_list_for_each_safe(ct, next, &iface->tx.ct.active, link) {
        if (!uct_cxi_iface_ct_idle(iface, ct)) {
            in_progress = 1;
            continue;
        }

        if (status == UCS_OK) {
            status = ct->status;
        }

        ct->status = UCS_OK;
    }

    return ((status == UCS_OK) && in_progress) ? UCS_INPROGRESS : status;
}

void uct_cxi_iface_ct_flushes_run(uct_cxi_iface_t *iface)
{
    ucs_queue_head_t waiting;
    uct_cxi_flush_t *flush;
    ucs_status_t status;

    ucs_queue_head_init(&waiting);
    while (!ucs_queue_is_empty(&iface->tx.ct_flushes)) {
        flush  = ucs_queue_pull_elem_non_empty(&iface->tx.ct_flushes,
                                               uct_cxi_flush_t, queue);
        status = UCS_OK;
        if ((flush->ep->ct != UCT_CXI_CT_NONE) &&
            !uct_cxi_iface_ct_done(iface, flush->ep, &status)) {
            ucs_queue_push(&waiting, &flush->queue);
        } else if ((status != UCS_OK) || (flush->ep->outstanding == 0)) {
            uct_invoke_completion(flush->comp, status);
            ucs_free(flush);
        } else {
            /* The ep's own sends: its retirement completes the flush. */
            ucs_queue_push(&flush->ep->flush_q, &flush->queue);
        }
    }

    ucs_queue_splice(&iface->tx.ct_flushes, &waiting);
}

void uct_cxi_iface_ct_ep_destroy(uct_cxi_iface_t *iface, uct_cxi_ep_t *ep)
{
    ucs_time_t deadline = ucs_get_time() +
                          ucs_time_from_sec(iface->tx.ep_drain_sec);
    ucs_status_t status = UCS_OK;
    ucs_queue_head_t keep;
    uct_cxi_flush_t *flush;
    int drained;

    /* The posts complete here, and with them the flushes waiting on them. */
    drained = (ep->ct == UCT_CXI_CT_NONE);
    while (!drained && !(drained = uct_cxi_iface_ct_done(iface, ep, &status)) &&
           (ucs_get_time() < deadline)) {
        uct_cxi_iface_tx_poll(iface);
    }

    ucs_queue_head_init(&keep);
    while (!ucs_queue_is_empty(&iface->tx.ct_flushes)) {
        flush = ucs_queue_pull_elem_non_empty(&iface->tx.ct_flushes,
                                              uct_cxi_flush_t, queue);
        if ((flush->ep == ep) && drained && (status == UCS_OK) &&
            (ep->outstanding > 0)) {
            /* The ep's own sends are still in flight: their retirement
             * completes it, as for a flush on an ep without a counter. */
            ucs_queue_push(&ep->flush_q, &flush->queue);
        } else if (flush->ep == ep) {
            /* Posts that did not drain in time are dropped with the flush, as
             * for the sends of an ep without a counter. */
            if (drained) {
                uct_invoke_completion(flush->comp, status);
            }

            ucs_free(flush);
        } else {
            ucs_queue_push(&keep, &flush->queue);
        }
    }

    ucs_queue_splice(&iface->tx.ct_flushes, &keep);

    /* The posts in flight need no ep: whoever steals the counter, or flushes
     * the iface, finds it drained. */
    if (ep->ct != UCT_CXI_CT_NONE) {
        iface->tx.ct.slots[ep->ct].ep = NULL;
        ep->ct                        = UCT_CXI_CT_NONE;
    }
}
