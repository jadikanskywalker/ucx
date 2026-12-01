/**
 * Copyright (c) 2026. ALL RIGHTS RESERVED.
 * See file LICENSE for terms.
 *
 * Pool of the counting events (CTs) of a CXI domain, see cxi_ct.h.
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "cxi_ct.h"

#include <ucs/arch/atomic.h>
#include <ucs/arch/cpu.h>
#include <ucs/debug/assert.h>
#include <ucs/debug/log.h>
#include <ucs/debug/memtrack_int.h>
#include <ucs/sys/math.h>
#include <ucs/sys/ptr_arith.h>
#include <ucs/sys/sys.h>
#include <ucs/time/time.h>

#include <cassini_user_defs.h>
#include <cxi_prov_hw.h>

#include <errno.h>
#include <string.h>


/* The bits of uct_cxi_ct_chunk_t::claimed that stand for a counter */
#define UCT_CXI_CT_CHUNK_MASK ((1u << UCT_CXI_CT_CHUNK) - 1)


void uct_cxi_ct_pool_init(uct_cxi_ct_pool_t *pool, struct cxil_lni *lni,
                          unsigned max)
{
    memset(pool, 0, sizeof(*pool));
    pool->lni       = lni;
    pool->max       = ucs_min(max, (unsigned)C_NUM_CTS);
    pool->exhausted = (pool->max == 0);
    pthread_mutex_init(&pool->lock, NULL);
}

void uct_cxi_ct_pool_cleanup(uct_cxi_ct_pool_t *pool)
{
    uct_cxi_ct_chunk_t *chunk;
    ucs_time_t start;
    unsigned c, i;

    start = ucs_get_time();
    for (c = 0; c < pool->num_chunks; c++) {
        chunk = pool->chunks[c];
        for (i = 0; i < chunk->num; i++) {
            cxil_destroy_ct(chunk->cts[i].ct);
        }

        ucs_free(chunk->wb);
        ucs_free(chunk);
    }

    if (pool->size > 0) {
        ucs_debug("cxi ct pool: %u counters closed in %.0f us", pool->size,
                  ucs_time_to_usec(ucs_get_time() - start));
    }

    pthread_mutex_destroy(&pool->lock);
}

/* Claim a free counter of the chunks opened so far. */
static int uct_cxi_ct_pool_scan(uct_cxi_ct_pool_t *pool, uct_cxi_ct_t **ct_p)
{
    uct_cxi_ct_chunk_t *chunk;
    uint32_t old, prev, free_bits;
    unsigned num_chunks, c, bit;

    num_chunks = pool->num_chunks;
    ucs_memory_cpu_fence();
    for (c = 0; c < num_chunks; c++) {
        chunk = pool->chunks[c];
        old   = chunk->claimed;
        while ((free_bits = ~old & UCT_CXI_CT_CHUNK_MASK) != 0) {
            bit  = __builtin_ctz(free_bits);
            prev = ucs_atomic_cswap32(&chunk->claimed, old, old | UCS_BIT(bit));
            if (prev == old) {
                *ct_p = &chunk->cts[bit];
                return 1;
            }

            old = prev;
        }
    }

    return 0;
}

/* Open a chunk of counters, as many as the NIC grants. The lock is held. */
static ucs_status_t uct_cxi_ct_pool_grow(uct_cxi_ct_pool_t *pool)
{
    unsigned want = ucs_min((unsigned)UCT_CXI_CT_CHUNK, pool->max - pool->size);
    uct_cxi_ct_chunk_t *chunk;
    uct_cxi_ct_t *ct;
    ucs_time_t start;
    unsigned i;
    int last = 0;
    int ret;

    if (want == 0) {
        pool->exhausted = 1;
        return UCS_ERR_NO_RESOURCE;
    }

    chunk = ucs_calloc(1, sizeof(*chunk), "cxi ct chunk");
    if (chunk == NULL) {
        return UCS_ERR_NO_MEMORY;
    }

    ret = ucs_posix_memalign(&chunk->wb, ucs_get_page_size(),
                             ucs_align_up(UCT_CXI_CT_CHUNK *
                                                  UCS_SYS_CACHE_LINE_SIZE,
                                          ucs_get_page_size()),
                             "cxi ct writeback");
    if (ret != 0) {
        ucs_free(chunk);
        return UCS_ERR_NO_MEMORY;
    }

    memset(chunk->wb, 0, UCT_CXI_CT_CHUNK * UCS_SYS_CACHE_LINE_SIZE);

    start = ucs_get_time();
    for (i = 0; i < want; i++) {
        ct     = &chunk->cts[i];
        ct->wb = (volatile struct c_ct_writeback*)((char*)chunk->wb +
                                                   i * UCS_SYS_CACHE_LINE_SIZE);
        ret = cxil_alloc_ct(pool->lni, (struct c_ct_writeback*)ct->wb, &ct->ct);
        if (ret != 0) {
            break;
        }

        cxi_ct_reset_success(ct->ct);
        cxi_ct_reset_failure(ct->ct);
        ct->ctn   = ct->ct->ctn;
        ct->chunk = chunk;
        ct->idx   = i;
    }

    if (i < want) {
        /* The NIC has no more for us (ENOSPC), or something else failed */
        last = 1;
        if (ret == -ENOSPC) {
            ucs_debug("cxi ct pool: the NIC granted %u counters",
                      pool->size + i);
        } else {
            ucs_warn(
                    "cxi cxil_alloc_ct failed: %s, counting events are limited "
                    "to %u",
                    strerror(-ret), pool->size + i);
        }

        if (i == 0) {
            ucs_free(chunk->wb);
            ucs_free(chunk);
            pool->exhausted = 1;
            return UCS_ERR_NO_RESOURCE;
        }
    }

    chunk->num     = i;
    chunk->claimed = UCT_CXI_CT_CHUNK_MASK & ~(uint32_t)(UCS_BIT(i) - 1);
    pool->size    += i;
    last          |= (pool->size >= pool->max);

    ucs_debug("cxi ct pool: %u counters (%u in all) opened in %.0f us", i,
              pool->size, ucs_time_to_usec(ucs_get_time() - start));

    /* Count the chunk only once it is complete: claims do not take the lock. */
    pool->chunks[pool->num_chunks] = chunk;
    ucs_memory_cpu_fence();
    pool->num_chunks++;

    /* Only now: a claimer that sees the pool exhausted finds the last chunk. */
    ucs_memory_cpu_fence();
    pool->exhausted |= last;
    return UCS_OK;
}

ucs_status_t uct_cxi_ct_pool_claim(uct_cxi_ct_pool_t *pool, uct_cxi_ct_t **ct_p)
{
    int exhausted = pool->exhausted;
    ucs_status_t status;

    /* Read before scanning: the last chunk is published before the flag is. */
    ucs_memory_cpu_fence();
    if (uct_cxi_ct_pool_scan(pool, ct_p)) {
        return UCS_OK;
    }

    if (exhausted) {
        return UCS_ERR_NO_RESOURCE;
    }

    /* Whoever holds the lock is opening a chunk: do not wait for it. */
    if (pthread_mutex_trylock(&pool->lock) != 0) {
        return UCS_ERR_BUSY;
    }

    status = UCS_OK;
    if (!uct_cxi_ct_pool_scan(pool, ct_p)) {
        status = pool->exhausted ? UCS_ERR_NO_RESOURCE :
                                   uct_cxi_ct_pool_grow(pool);
        if ((status == UCS_OK) && !uct_cxi_ct_pool_scan(pool, ct_p)) {
            /* Others claimed the whole chunk meanwhile */
            status = UCS_ERR_BUSY;
        }
    }

    pthread_mutex_unlock(&pool->lock);
    return status;
}

void uct_cxi_ct_pool_release(uct_cxi_ct_t *ct)
{
    ucs_assert(ct->chunk->claimed & UCS_BIT(ct->idx));
    ucs_atomic_and32(&ct->chunk->claimed, ~(uint32_t)UCS_BIT(ct->idx));
}
