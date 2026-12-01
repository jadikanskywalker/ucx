/**
 * Copyright (c) 2026. ALL RIGHTS RESERVED.
 * See file LICENSE for terms.
 *
 * LACs beyond 0 (cxi_lac.c). The NIC returns a new LAC for each kind of
 * registration on the domain, and a restricted RMA/AMO packet carries no LAC:
 * the target PTE, selected by pid_offset, decides which LAC resolves the
 * address. Every iface of the md therefore needs a PTE with a catch-all LE for
 * every LAC the md has seen.
 *
 * LAC 0 belongs to the iface (its rx_eq and tgt.cmdq). LACs 1.. are opened by
 * whichever thread registers memory, on a command queue and event queue that
 * the md owns and that md->lac_lock serializes, so that thread never waits for
 * an iface to progress.
 */

#ifndef UCT_CXI_LAC_H
#define UCT_CXI_LAC_H

#include "cxi_iface.h"
#include "cxi_md.h"

#include <ucs/arch/cpu.h>


BEGIN_C_DECLS

struct uct_cxi_iface;

/** Slow path of uct_cxi_md_lac_ready(). */
ucs_status_t uct_cxi_md_lac_open(uct_cxi_md_t *md, uint8_t lac);

/**
 * Make \a lac usable for registrations: every iface of \a md has a PTE for it
 * on return. Only \a lac is set up: the NIC may skip LACs, and a PTE on one no
 * registration landed on fails.
 */
static UCS_F_ALWAYS_INLINE ucs_status_t uct_cxi_md_lac_ready(uct_cxi_md_t *md,
                                                             uint8_t lac)
{
    if (ucs_likely((lac < UCT_CXI_MAX_LACS) &&
                   (md->lac_mask & UCS_BIT(lac)))) {
        ucs_memory_cpu_load_fence();
        return UCS_OK;
    }

    return uct_cxi_md_lac_open(md, lac);
}

/** Add \a iface to \a md, opening the PTEs of the LACs seen so far. */
ucs_status_t
uct_cxi_md_iface_join(uct_cxi_md_t *md, struct uct_cxi_iface *iface);

/** Remove \a iface from \a md; its PTEs are the caller's to close. */
void uct_cxi_md_iface_leave(uct_cxi_md_t *md, struct uct_cxi_iface *iface);

/** Initialize the md's LAC state. */
void uct_cxi_md_lac_init(uct_cxi_md_t *md);

/** Release it; all ifaces have left. */
void uct_cxi_md_lac_cleanup(uct_cxi_md_t *md);

END_C_DECLS

#endif /* UCT_CXI_LAC_H */
