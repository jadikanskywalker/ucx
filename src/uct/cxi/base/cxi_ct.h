/**
 * Copyright (c) 2026. ALL RIGHTS RESERVED.
 * See file LICENSE for terms.
 *
 * Counting events (CTs) of a CXI domain. The NIC grants a limited number per
 * device, shared by every process of the job that uses the service, so they
 * are opened on demand in chunks and claimed by the interfaces of the domain.
 */

#ifndef UCT_CXI_CT_H
#define UCT_CXI_CT_H

#include <ucs/type/status.h>
#include <ucs/sys/compiler_def.h>

#include <libcxi/libcxi.h>
#include <pthread.h>
#include <stdint.h>


/* Counters opened together; a claim takes one of them. */
#define UCT_CXI_CT_CHUNK 16

struct uct_cxi_ct_chunk;


/** A counter of the domain: its owner, an interface, claims it for good. */
typedef struct uct_cxi_ct {
    struct cxi_ct                  *ct;
    /* The NIC writes the counts here on a CT_GET: own cache line */
    volatile struct c_ct_writeback *wb;
    /* Successes counted when it was last released. A counter is never reset:
     * the next owner continues from this count. */
    uint64_t                       success;
    struct uct_cxi_ct_chunk        *chunk;
    uint16_t                       ctn;
    uint8_t                        idx;
} uct_cxi_ct_t;


typedef struct uct_cxi_ct_chunk {
    uct_cxi_ct_t      cts[UCT_CXI_CT_CHUNK];
    /* Bit i is set while cts[i] is claimed, or if it could not be opened */
    volatile uint32_t claimed;
    /* The writeback area of the counters */
    void              *wb;
    /* Counters opened */
    unsigned          num;
} uct_cxi_ct_chunk_t;


typedef struct uct_cxi_ct_pool {
    struct cxil_lni    *lni;
    /* Counters opened at most */
    unsigned           max;
    /* Counters opened */
    unsigned           size;
    /* Serializes opening a chunk; claims and releases do not take it */
    pthread_mutex_t    lock;
    /* Chunks are filled in before they are counted in num_chunks */
    volatile unsigned  num_chunks;
    uct_cxi_ct_chunk_t *chunks[C_NUM_CTS / UCT_CXI_CT_CHUNK];
    /* No further counter will be opened: max reached, or none left on the NIC */
    volatile int       exhausted;
} uct_cxi_ct_pool_t;


BEGIN_C_DECLS

/** Set up a pool of at most \a max counters; none is opened yet. */
void uct_cxi_ct_pool_init(uct_cxi_ct_pool_t *pool, struct cxil_lni *lni,
                          unsigned max);

/** Destroy the counters, claimed or not; before the LNI is. */
void uct_cxi_ct_pool_cleanup(uct_cxi_ct_pool_t *pool);

/**
 * Claim a counter. UCS_ERR_NO_RESOURCE: none is free and none can be opened.
 * UCS_ERR_BUSY: none is free, and another thread is opening a chunk; the
 * caller does not wait.
 */
ucs_status_t
uct_cxi_ct_pool_claim(uct_cxi_ct_pool_t *pool, uct_cxi_ct_t **ct_p);

/** Give back a counter whose operations have all completed. */
void uct_cxi_ct_pool_release(uct_cxi_ct_t *ct);

END_C_DECLS

#endif /* UCT_CXI_CT_H */
