/**
 * Copyright (c) 2026. ALL RIGHTS RESERVED.
 * See file LICENSE for terms.
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "cxi_lac.h"
#include "cxi_iface.h"
#include "cxi_tag.h"

#include <ucs/debug/log.h>
#include <ucs/debug/memtrack_int.h>

#include <cassini_user_defs.h>
#include <cxi_prov_hw.h>
#include <errno.h>
#include <string.h>


/* The md's command queue for PTE and LE commands, and the event queue its PTEs
 * report to. Created with the first PTE that needs them. */
typedef struct uct_cxi_lac_admin {
    uct_cxi_eq_t  eq;
    struct cxi_cq *cmdq;
} uct_cxi_lac_admin_t;


void uct_cxi_md_lac_init(uct_cxi_md_t *md)
{
    UCS_STATIC_ASSERT(UCT_CXI_MAX_LACS <= 8 * sizeof(md->lac_mask));

    pthread_mutex_init(&md->lac_lock, NULL);
    ucs_list_head_init(&md->ifaces);
    md->lac_mask  = UCS_BIT(0);
    md->lac_admin = NULL;
}

/* With md->lac_lock held. */
static ucs_status_t
uct_cxi_lac_admin_get(uct_cxi_md_t *md, uct_cxi_lac_admin_t **admin_p)
{
    struct cxi_cq_alloc_opts cq_opts = {};
    uct_cxi_lac_admin_t *admin;
    ucs_status_t status;
    int ret;

    if (md->lac_admin != NULL) {
        *admin_p = md->lac_admin;
        return UCS_OK;
    }

    admin = ucs_calloc(1, sizeof(*admin), "cxi-lac-admin");
    if (admin == NULL) {
        return UCS_ERR_NO_MEMORY;
    }

    /* Success events are off, so little arrives: the link and state changes
     * waited for, and failures. */
    admin->eq.name       = "admin";
    admin->eq.num_events = UCT_CXI_EQ_NUM_EVENTS;
    admin->eq.ack_batch  = 1;
    status               = uct_cxi_eq_init(&admin->eq, md->cxi_lni);
    if (status != UCS_OK) {
        goto err_free;
    }

    cq_opts.count = UCT_CXI_CMDQ_DEPTH;
    ret = cxil_alloc_cmdq(md->cxi_lni, admin->eq.evtq, &cq_opts, &admin->cmdq);
    if (ret != 0) {
        ucs_error("cxi cxil_alloc_cmdq admin failed: %s", strerror(-ret));
        status = UCS_ERR_IO_ERROR;
        goto err_cleanup_eq;
    }

    md->lac_admin = admin;
    *admin_p      = admin;
    return UCS_OK;

err_cleanup_eq:
    uct_cxi_eq_cleanup(&admin->eq);
err_free:
    ucs_free(admin);
    return status;
}

static ucs_status_t
uct_cxi_lac_admin_post(uct_cxi_lac_admin_t *admin, const void *cmd)
{
    ucs_time_t deadline = ucs_get_time() +
                          ucs_time_from_sec(UCT_CXI_TGT_CMDQ_TIMEOUT_SEC);
    int ret;

    /* The NIC drains the queue on its own, so a full one just takes a wait. */
    while ((ret = cxi_cq_emit_target(admin->cmdq, cmd)) == -ENOSPC) {
        if (ucs_get_time() > deadline) {
            ucs_error("cxi admin command queue stayed full for %.1f s",
                      UCT_CXI_TGT_CMDQ_TIMEOUT_SEC);
            return UCS_ERR_TIMED_OUT;
        }
        ucs_compiler_fence();
    }

    if (ret != 0) {
        ucs_error("cxi admin command emit failed: %s", strerror(-ret));
        return UCS_ERR_IO_ERROR;
    }

    cxi_cq_ring(admin->cmdq);
    return UCS_OK;
}

/*
 * Wait for the event \a type of PTE \a ptn: its enabling (STATE_CHANGE) or the
 * linking of its LE. Others are failures of PTEs the md opened earlier: logged
 * and dropped.
 */
static ucs_status_t
uct_cxi_lac_admin_wait(uct_cxi_lac_admin_t *admin, uint16_t ptn, int type)
{
    ucs_time_t deadline = ucs_get_time() +
                          ucs_time_from_sec(UCT_CXI_PTE_ENABLE_TIMEOUT_SEC);
    ucs_status_t status = UCS_INPROGRESS;
    const union c_event *ev;

    for (;;) {
        while ((ev = cxi_eq_get_event(admin->eq.evtq)) != NULL) {
            if ((ev->hdr.event_type == type) &&
                (ev->tgt_long.ptlte_index == ptn)) {
                if (type == C_EVENT_STATE_CHANGE) {
                    status = (ev->tgt_long.initiator.state_change.ptlte_state ==
                              C_PTLTE_ENABLED) ?
                                     UCS_OK :
                                     UCS_INPROGRESS;
                } else {
                    status = uct_cxi_rc_to_status(cxi_event_rc(ev));
                }
            } else {
                ucs_warn("cxi admin EQ: event type %d ptn %u rc=%d",
                         (int)ev->hdr.event_type,
                         (unsigned)ev->tgt_long.ptlte_index, cxi_event_rc(ev));
            }
        }
        cxi_eq_ack_events(admin->eq.evtq);

        if (status != UCS_INPROGRESS) {
            return status;
        }

        if (ucs_get_time() > deadline) {
            ucs_error("cxi admin EQ: no event type %d for ptn %u in %.1f s",
                      type, (unsigned)ptn, UCT_CXI_PTE_ENABLE_TIMEOUT_SEC);
            return UCS_ERR_TIMED_OUT;
        }
    }
}

/*
 * Open the RMA PTE of \a lac on \a iface and wait until its catch-all LE is
 * linked. With md->lac_lock held. Opened already is fine.
 */
static ucs_status_t
uct_cxi_lac_open_rma(uct_cxi_md_t *md, uct_cxi_iface_t *iface, uint8_t lac)
{
    struct cxi_pt_alloc_opts pt_opts = {};
    struct c_set_state_cmd ss        = {};
    struct c_target_cmd le;
    uct_cxi_lac_admin_t *admin;
    ucs_status_t status;
    uint16_t ptn;
    int ret;

    if (iface->rma.pte[lac] != NULL) {
        return UCS_OK;
    }

    status = uct_cxi_lac_admin_get(md, &admin);
    if (status != UCS_OK) {
        return status;
    }

    ret = cxil_alloc_pte(md->cxi_lni, admin->eq.evtq, &pt_opts,
                         &iface->rma.pte[lac]);
    if (ret != 0) {
        ucs_error("cxi cxil_alloc_pte lac %u: %s", (unsigned)lac,
                  strerror(-ret));
        iface->rma.pte[lac] = NULL;
        return UCS_ERR_IO_ERROR;
    }

    ptn = iface->rma.pte[lac]->ptn;
    ret = cxil_map_pte(iface->rma.pte[lac], iface->domain, (int)lac, false,
                       &iface->rma.pte_map[lac]);
    if (ret != 0) {
        ucs_error("cxi cxil_map_pte lac %u: %s", (unsigned)lac, strerror(-ret));
        iface->rma.pte_map[lac] = NULL;
        status                  = UCS_ERR_IO_ERROR;
        goto err_close;
    }

    ss.command.opcode = C_CMD_TGT_SETSTATE;
    ss.ptlte_index    = ptn;
    ss.ptlte_state    = C_PTLTE_ENABLED;
    status            = uct_cxi_lac_admin_post(admin, &ss);
    if (status == UCS_OK) {
        status = uct_cxi_lac_admin_wait(admin, ptn, C_EVENT_STATE_CHANGE);
    }
    if (status != UCS_OK) {
        goto err_close;
    }

    uct_cxi_iface_rma_le_init(&le, ptn, lac);
    le.event_link_disable = 0;
    status                = uct_cxi_lac_admin_post(admin, &le);
    if (status == UCS_OK) {
        status = uct_cxi_lac_admin_wait(admin, ptn, C_EVENT_LINK);
    }
    if (status != UCS_OK) {
        goto err_close;
    }

    ucs_debug("cxi iface %p RMA PTE lac %u ptn %u enabled", iface,
              (unsigned)lac, (unsigned)ptn);
    return UCS_OK;

err_close:
    uct_cxi_iface_close_rma_pte(iface, lac);
    return status;
}

/*
 * Post the source LE of \a lac on the rendezvous PTE of \a iface. The PTE
 * reports to the iface's rx_eq, so the LE's link event is the iface's to see:
 * its progress makes the LAC ready for sends. With md->lac_lock held.
 */
static ucs_status_t uct_cxi_lac_post_rdzv(uct_cxi_lac_admin_t *admin,
                                          uct_cxi_iface_t *iface, uint8_t lac)
{
    struct c_target_cmd le;
    ucs_status_t status;

    if (!iface->rdzv.enabled || (iface->rdzv.lac_posted & UCS_BIT(lac))) {
        return UCS_OK;
    }

    uct_cxi_iface_rdzv_le_init(&le, iface->rdzv.pte->ptn, lac);
    le.event_link_disable = 0;
    le.buffer_id          = lac;
    status                = uct_cxi_lac_admin_post(admin, &le);
    if (status == UCS_OK) {
        iface->rdzv.lac_posted |= UCS_BIT(lac);
    }
    return status;
}

static ucs_status_t
uct_cxi_lac_open_iface(uct_cxi_md_t *md, uct_cxi_iface_t *iface, uint8_t lac)
{
    ucs_status_t status;

    status = uct_cxi_lac_open_rma(md, iface, lac);
    if (status != UCS_OK) {
        return status;
    }

    return uct_cxi_lac_post_rdzv(md->lac_admin, iface, lac);
}

/*
 * Reached with md->lac_lock held and every iface on md->ifaces: open the PTE
 * of \a lac on each.
 */
static ucs_status_t uct_cxi_lac_open_ifaces(uct_cxi_md_t *md, uint8_t lac)
{
    uct_cxi_iface_t *iface;
    ucs_status_t status;

    ucs_list_for_each(iface, &md->ifaces, md_list) {
        status = uct_cxi_lac_open_iface(md, iface, lac);
        if (status != UCS_OK) {
            return status;
        }
    }

    return UCS_OK;
}

ucs_status_t uct_cxi_md_lac_open(uct_cxi_md_t *md, uint8_t lac)
{
    ucs_status_t status = UCS_OK;

    if (lac >= UCT_CXI_MAX_LACS) {
        ucs_error("cxi registration landed on lac %u; at most %u are "
                  "supported",
                  (unsigned)lac, (unsigned)UCT_CXI_MAX_LACS);
        return UCS_ERR_UNSUPPORTED;
    }

    pthread_mutex_lock(&md->lac_lock);
    /* Another thread may have got here first. Opening is repeatable, so a
     * failure leaves nothing to undo: the next registration tries again. */
    if (!(md->lac_mask & UCS_BIT(lac))) {
        status = uct_cxi_lac_open_ifaces(md, lac);
        if (status == UCS_OK) {
            /* The PTEs before the bit: readers that see it rely on them */
            ucs_memory_cpu_store_fence();
            md->lac_mask |= UCS_BIT(lac);
        }
    }
    pthread_mutex_unlock(&md->lac_lock);

    return status;
}

ucs_status_t uct_cxi_md_iface_join(uct_cxi_md_t *md, uct_cxi_iface_t *iface)
{
    ucs_status_t status = UCS_OK;
    uint8_t lac;

    pthread_mutex_lock(&md->lac_lock);
    for (lac = 1; (lac < UCT_CXI_MAX_LACS) && (status == UCS_OK); lac++) {
        if (md->lac_mask & UCS_BIT(lac)) {
            status = uct_cxi_lac_open_iface(md, iface, lac);
        }
    }
    if (status == UCS_OK) {
        ucs_list_add_tail(&md->ifaces, &iface->md_list);
    }
    pthread_mutex_unlock(&md->lac_lock);

    return status;
}

void uct_cxi_md_iface_leave(uct_cxi_md_t *md, uct_cxi_iface_t *iface)
{
    pthread_mutex_lock(&md->lac_lock);
    ucs_list_del(&iface->md_list);
    pthread_mutex_unlock(&md->lac_lock);
}

void uct_cxi_md_lac_cleanup(uct_cxi_md_t *md)
{
    uct_cxi_lac_admin_t *admin = md->lac_admin;
    int ret;

    ucs_assert(ucs_list_is_empty(&md->ifaces));

    if (admin != NULL) {
        /* The queue before the EQ it reports to */
        ret = cxil_destroy_cmdq(admin->cmdq);
        if (ret != 0) {
            ucs_warn("cxi cxil_destroy_cmdq admin failed: %s", strerror(-ret));
        }
        uct_cxi_eq_cleanup(&admin->eq);
        ucs_free(admin);
    }

    pthread_mutex_destroy(&md->lac_lock);
}
