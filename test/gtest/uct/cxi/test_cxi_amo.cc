/**
 * Copyright (c) 2026. ALL RIGHTS RESERVED.
 * See file LICENSE for terms.
 *
 * CXI UCT Atomic Memory Operation tests.
 *
 * Each test registers a remote target buffer on the receiver, packs its rkey,
 * then issues atomic operations from the sender.  After flush the target
 * buffer is inspected for the correct result.  Fetch/CSWAP tests also verify
 * the returned old value.
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "test_cxi_rma.h"

#include <uct/cxi/base/cxi_iface.h>
#include <uct/cxi/base/cxi_md.h>

#include <cstring>
#include <set>
#include <thread>
#include <vector>


/* A refused post goes to uct_ep_pending_add(), as UCP does: BUSY means room was
 * made and the post is retried at once, otherwise it is queued. */
struct cxi_amo_pending_req {
    uct_pending_req_t super;
    uct_ep_h          ep;
    uint64_t          addr;
    uct_rkey_t        rkey;
    bool              done;
};

static ucs_status_t cxi_amo_pending_req_func(uct_pending_req_t *self)
{
    cxi_amo_pending_req *req = ucs_container_of(self, cxi_amo_pending_req,
                                                super);
    ucs_status_t status;

    status    = uct_ep_atomic64_post(req->ep, UCT_ATOMIC_OP_ADD, 1, req->addr,
                                     req->rkey);
    req->done = (status == UCS_OK);
    return status;
}


class test_cxi_amo : public test_cxi_rma_base {
protected:
    void init() override
    {
        test_cxi_rma_base::init();
        check_caps(UCT_IFACE_FLAG_ATOMIC_DEVICE);
    }

    struct rkey_ctx {
        uct_mem_h         memh;
        uct_rkey_bundle_t bundle;
    };

    rkey_ctx setup_target(void *buf, size_t len)
    {
        rkey_ctx ctx;
        ctx.memh           = reg(receiver(), buf, len);
        std::string packed = pack_rkey(receiver(), ctx.memh, buf, len);
        EXPECT_UCS_OK(uct_rkey_unpack(GetParam()->component, packed.data(),
                                      &ctx.bundle));
        return ctx;
    }

    void teardown_target(rkey_ctx &ctx)
    {
        uct_rkey_release(GetParam()->component, &ctx.bundle);
        dereg(receiver(), ctx.memh);
    }

    void poll_fetch(uct_ep_h ep)
    {
        ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(5.0);
        ucs_status_t st;
        do {
            uct_iface_progress(sender().iface());
            uct_iface_progress(receiver().iface());
            st = uct_ep_flush(ep, 0, NULL);
        } while (st == UCS_INPROGRESS && ucs_get_time() < deadline);
        ASSERT_EQ(UCS_OK, st) << "flush timed out";
    }

    /* More posts than the TX window, through uct_ep_pending_add() */
    void post_flood()
    {
        uint64_t target = 0;
        cxi_connect(sender(), 0, receiver());
        uct_ep_h ep = sender().ep(0);
        rkey_ctx rk = setup_target(&target, sizeof(target));
        cxi_amo_pending_req req;

        req.super.func = cxi_amo_pending_req_func;
        req.ep         = ep;
        req.addr       = (uint64_t)(uintptr_t)&target;
        req.rkey       = rk.bundle.rkey;

        static const int N = 20000;
        unsigned num_busy  = 0;
        for (int i = 0; i < N; i++) {
            for (;;) {
                ucs_status_t st = uct_ep_atomic64_post(ep, UCT_ATOMIC_OP_ADD, 1,
                                                       req.addr, req.rkey);
                if (st != UCS_ERR_NO_RESOURCE) {
                    ASSERT_UCS_OK(st);
                    break;
                }

                st = uct_ep_pending_add(ep, &req.super, 0);
                if (st == UCS_ERR_BUSY) {
                    num_busy++;
                    continue;
                }

                ASSERT_UCS_OK(st);
                req.done = false;
                while (!req.done) {
                    uct_iface_progress(sender().iface());
                    uct_iface_progress(receiver().iface());
                }
                break;
            }
        }
        flush_ep(sender(), ep);

        EXPECT_EQ((uint64_t)N, target);
        EXPECT_GT(num_busy, 0u) << "a refused post should be retried, not queued";
        teardown_target(rk);
    }

    /* A flush of the iface, not of an ep, covers the posts too */
    void post_iface_flush()
    {
        uint64_t target = 0;
        cxi_connect(sender(), 0, receiver());
        uct_ep_h ep = sender().ep(0);
        rkey_ctx rk = setup_target(&target, sizeof(target));

        for (int i = 0; i < 300; i++) {
            ASSERT_UCS_OK(uct_ep_atomic64_post(ep, UCT_ATOMIC_OP_ADD, 2,
                                               (uint64_t)(uintptr_t)&target,
                                               rk.bundle.rkey));
        }

        ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(5.0);
        ucs_status_t st;
        do {
            uct_iface_progress(sender().iface());
            st = uct_iface_flush(sender().iface(), 0, NULL);
        } while ((st == UCS_INPROGRESS) && (ucs_get_time() < deadline));
        ASSERT_EQ(UCS_OK, st);
        EXPECT_EQ((uint64_t)600, target);
        teardown_target(rk);
    }

    /* Posts, then a fetching op, which rings at once */
    void post_then_fetch()
    {
        uint64_t target = 5, result = 0;
        cxi_connect(sender(), 0, receiver());
        uct_ep_h ep = sender().ep(0);
        rkey_ctx rk = setup_target(&target, sizeof(target));

        for (int i = 0; i < 7; i++) {
            ASSERT_UCS_OK(uct_ep_atomic64_post(ep, UCT_ATOMIC_OP_ADD, 1,
                                               (uint64_t)(uintptr_t)&target,
                                               rk.bundle.rkey));
        }
        flush_ep(sender(), ep);

        ASSERT_EQ(UCS_INPROGRESS,
                  uct_ep_atomic64_fetch(ep, UCT_ATOMIC_OP_ADD, 3, &result,
                                        (uint64_t)(uintptr_t)&target,
                                        rk.bundle.rkey, NULL));
        poll_fetch(ep);
        EXPECT_EQ((uint64_t)12, result);
        EXPECT_EQ((uint64_t)15, target);
        teardown_target(rk);
    }
    /* Batching on: the first two posts are rung at once, those of a burst
     * every 16th post or by progress */
    void auto_batch()
    {
        static const unsigned N = 19;
        uint64_t target         = 0;
        cxi_connect(sender(), 0, receiver());
        uct_ep_h ep = sender().ep(0);
        uct_cxi_iface_t *iface = ucs_derived_of(sender().iface(), uct_cxi_iface_t);
        rkey_ctx rk = setup_target(&target, sizeof(target));

        /* Start from an idle iface, so that the posts below are the only sends */
        ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(5.0);
        while ((iface->tx.outstanding != 0) && (ucs_get_time() < deadline)) {
            progress();
        }
        ASSERT_EQ(0u, iface->tx.outstanding);

        for (unsigned i = 0; i < N; i++) {
            ASSERT_UCS_OK(uct_ep_atomic64_post(ep, UCT_ATOMIC_OP_ADD, 1,
                                               (uint64_t)(uintptr_t)&target,
                                               rk.bundle.rkey));
            unsigned expected = (i < 2) ? 0 : (i < 17) ? (i - 1) : (i - 17);
            EXPECT_EQ(expected, iface->tx.unrung) << "after post " << i;
        }

        uct_iface_progress(sender().iface());
        EXPECT_EQ(0u, iface->tx.unrung) << "progress rings the rest";

        flush_ep(sender(), ep);
        EXPECT_EQ((uint64_t)N, target);
        teardown_target(rk);
    }
};


/* -------------------------------------------------------------------------
 * 64-bit post (non-fetching)
 * -------------------------------------------------------------------------
 */

UCS_TEST_P(test_cxi_amo, atomic64_post_add) {
    uint64_t target = 100;
    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);
    rkey_ctx rk = setup_target(&target, sizeof(target));

    ASSERT_UCS_OK(uct_ep_atomic64_post(ep, UCT_ATOMIC_OP_ADD, 42,
                                       (uint64_t)(uintptr_t)&target,
                                       rk.bundle.rkey));
    flush_ep(sender(), ep);

    EXPECT_EQ(142ULL, target);
    teardown_target(rk);
}

UCS_TEST_P(test_cxi_amo, atomic64_post_and) {
    uint64_t target = 0xFF00FF00FF00FF00ULL;
    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);
    rkey_ctx rk = setup_target(&target, sizeof(target));

    ASSERT_UCS_OK(
            uct_ep_atomic64_post(ep, UCT_ATOMIC_OP_AND, 0x0F0F0F0F0F0F0F0FULL,
                                 (uint64_t)(uintptr_t)&target, rk.bundle.rkey));
    flush_ep(sender(), ep);

    EXPECT_EQ(0x0F000F000F000F00ULL, target);
    teardown_target(rk);
}

UCS_TEST_P(test_cxi_amo, atomic64_post_or) {
    uint64_t target = 0x00F000F000F000F0ULL;
    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);
    rkey_ctx rk = setup_target(&target, sizeof(target));

    ASSERT_UCS_OK(
            uct_ep_atomic64_post(ep, UCT_ATOMIC_OP_OR, 0x000F000F000F000FULL,
                                 (uint64_t)(uintptr_t)&target, rk.bundle.rkey));
    flush_ep(sender(), ep);

    EXPECT_EQ(0x00FF00FF00FF00FFULL, target);
    teardown_target(rk);
}

UCS_TEST_P(test_cxi_amo, atomic64_post_xor) {
    uint64_t target = 0xAAAAAAAAAAAAAAAAULL;
    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);
    rkey_ctx rk = setup_target(&target, sizeof(target));

    ASSERT_UCS_OK(
            uct_ep_atomic64_post(ep, UCT_ATOMIC_OP_XOR, 0xFFFFFFFFFFFFFFFFULL,
                                 (uint64_t)(uintptr_t)&target, rk.bundle.rkey));
    flush_ep(sender(), ep);

    EXPECT_EQ(0x5555555555555555ULL, target);
    teardown_target(rk);
}


/* -------------------------------------------------------------------------
 * 64-bit fetch
 * -------------------------------------------------------------------------
 */

UCS_TEST_P(test_cxi_amo, atomic64_fetch_add) {
    uint64_t target = 1000;
    uint64_t result = 0;
    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);
    rkey_ctx rk = setup_target(&target, sizeof(target));

    ucs_status_t st = uct_ep_atomic64_fetch(ep, UCT_ATOMIC_OP_ADD, 234, &result,
                                            (uint64_t)(uintptr_t)&target,
                                            rk.bundle.rkey, NULL);
    ASSERT_EQ(UCS_INPROGRESS, st);
    poll_fetch(ep);

    EXPECT_EQ(1000ULL, result) << "old value should be 1000";
    EXPECT_EQ(1234ULL, target) << "target should be 1000 + 234";
    teardown_target(rk);
}

UCS_TEST_P(test_cxi_amo, atomic64_fetch_and) {
    uint64_t target = 0xFFFF0000FFFF0000ULL;
    uint64_t result = 0;
    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);
    rkey_ctx rk = setup_target(&target, sizeof(target));

    ucs_status_t st = uct_ep_atomic64_fetch(ep, UCT_ATOMIC_OP_AND,
                                            0xFF00FF00FF00FF00ULL, &result,
                                            (uint64_t)(uintptr_t)&target,
                                            rk.bundle.rkey, NULL);
    ASSERT_EQ(UCS_INPROGRESS, st);
    poll_fetch(ep);

    EXPECT_EQ(0xFFFF0000FFFF0000ULL, result);
    EXPECT_EQ(0xFF000000FF000000ULL, target);
    teardown_target(rk);
}

UCS_TEST_P(test_cxi_amo, atomic64_fetch_swap) {
    uint64_t target = 0xDEADBEEFCAFEBABEULL;
    uint64_t result = 0;
    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);
    rkey_ctx rk = setup_target(&target, sizeof(target));

    ucs_status_t st = uct_ep_atomic64_fetch(ep, UCT_ATOMIC_OP_SWAP,
                                            0x1234567890ABCDEFULL, &result,
                                            (uint64_t)(uintptr_t)&target,
                                            rk.bundle.rkey, NULL);
    ASSERT_EQ(UCS_INPROGRESS, st);
    poll_fetch(ep);

    EXPECT_EQ(0xDEADBEEFCAFEBABEULL, result) << "old value mismatch";
    EXPECT_EQ(0x1234567890ABCDEFULL, target) << "target should be new value";
    teardown_target(rk);
}


/* -------------------------------------------------------------------------
 * 64-bit compare-and-swap
 * -------------------------------------------------------------------------
 */

UCS_TEST_P(test_cxi_amo, cswap64_match) {
    uint64_t target = 42;
    uint64_t result = 0;
    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);
    rkey_ctx rk = setup_target(&target, sizeof(target));

    ucs_status_t st = uct_ep_atomic_cswap64(ep, 42, 99,
                                            (uint64_t)(uintptr_t)&target,
                                            rk.bundle.rkey, &result, NULL);
    ASSERT_EQ(UCS_INPROGRESS, st);
    poll_fetch(ep);

    EXPECT_EQ(42ULL, result) << "old value should be 42";
    EXPECT_EQ(99ULL, target) << "target should be swapped to 99";
    teardown_target(rk);
}

UCS_TEST_P(test_cxi_amo, cswap64_no_match) {
    uint64_t target = 42;
    uint64_t result = 0;
    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);
    rkey_ctx rk = setup_target(&target, sizeof(target));

    /* compare=99 != target=42, so no swap should happen */
    ucs_status_t st = uct_ep_atomic_cswap64(ep, 99, 77,
                                            (uint64_t)(uintptr_t)&target,
                                            rk.bundle.rkey, &result, NULL);
    ASSERT_EQ(UCS_INPROGRESS, st);
    poll_fetch(ep);

    EXPECT_EQ(42ULL, result) << "old value should be 42";
    EXPECT_EQ(42ULL, target) << "target should NOT have changed";
    teardown_target(rk);
}


/* -------------------------------------------------------------------------
 * 32-bit operations
 * -------------------------------------------------------------------------
 */

UCS_TEST_P(test_cxi_amo, atomic32_post_add) {
    uint32_t target = 100;
    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);
    rkey_ctx rk = setup_target(&target, sizeof(target));

    ASSERT_UCS_OK(uct_ep_atomic32_post(ep, UCT_ATOMIC_OP_ADD, 50,
                                       (uint64_t)(uintptr_t)&target,
                                       rk.bundle.rkey));
    flush_ep(sender(), ep);

    EXPECT_EQ(150U, target);
    teardown_target(rk);
}

UCS_TEST_P(test_cxi_amo, atomic32_fetch_add) {
    uint32_t target = 500;
    uint32_t result = 0;
    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);
    rkey_ctx rk = setup_target(&target, sizeof(target));

    ucs_status_t st = uct_ep_atomic32_fetch(ep, UCT_ATOMIC_OP_ADD, 123, &result,
                                            (uint64_t)(uintptr_t)&target,
                                            rk.bundle.rkey, NULL);
    ASSERT_EQ(UCS_INPROGRESS, st);
    poll_fetch(ep);

    EXPECT_EQ(500U, result) << "old value should be 500";
    EXPECT_EQ(623U, target) << "target should be 500 + 123";
    teardown_target(rk);
}

UCS_TEST_P(test_cxi_amo, cswap32_match) {
    uint32_t target = 10;
    uint32_t result = 0;
    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);
    rkey_ctx rk = setup_target(&target, sizeof(target));

    ucs_status_t st = uct_ep_atomic_cswap32(ep, 10, 20,
                                            (uint64_t)(uintptr_t)&target,
                                            rk.bundle.rkey, &result, NULL);
    ASSERT_EQ(UCS_INPROGRESS, st);
    poll_fetch(ep);

    EXPECT_EQ(10U, result) << "old value should be 10";
    EXPECT_EQ(20U, target) << "target should be swapped to 20";
    teardown_target(rk);
}


/* -------------------------------------------------------------------------
 * Multiple sequential atomics
 * -------------------------------------------------------------------------
 */

UCS_TEST_P(test_cxi_amo, atomic64_sequential_adds) {
    uint64_t target = 0;
    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);
    rkey_ctx rk = setup_target(&target, sizeof(target));

    static const int N = 100;
    for (int i = 0; i < N; i++) {
        ASSERT_UCS_OK(uct_ep_atomic64_post(ep, UCT_ATOMIC_OP_ADD, 1,
                                           (uint64_t)(uintptr_t)&target,
                                           rk.bundle.rkey));
    }
    flush_ep(sender(), ep);

    EXPECT_EQ((uint64_t)N, target) << "100 atomic adds of 1 should give 100";
    teardown_target(rk);
}


UCS_TEST_P(test_cxi_amo, atomic64_post_iface_flush) { post_iface_flush(); }
UCS_TEST_P(test_cxi_amo, atomic64_post_then_fetch) { post_then_fetch(); }

/* -------------------------------------------------------------------------
 * Posts rung in batches (UCX_CXI_ENABLE_RING_BATCHING)
 * -------------------------------------------------------------------------
 */

/* One event per atomic: the posts a full TX window refuses are retried through
 * uct_ep_pending_add(); a counted post is never refused */
class test_cxi_amo_events : public test_cxi_amo {
protected:
    void init() override
    {
        modify_config("CXI_CT_POOL", "0");
        test_cxi_amo::init();
    }
};

UCS_TEST_P(test_cxi_amo_events, atomic64_post_flood) { post_flood(); }
UCS_TEST_P(test_cxi_amo_events, atomic64_post_iface_flush) { post_iface_flush(); }
UCS_TEST_P(test_cxi_amo_events, atomic64_post_then_fetch) { post_then_fetch(); }
_UCT_INSTANTIATE_TEST_CASE(test_cxi_amo_events, cxi)

/* UCX_CXI_ENABLE_RING_BATCHING=no (the default): every post is rung at once, counted or not */
class test_cxi_amo_nobatch : public test_cxi_amo {
protected:
    void init() override
    {
        modify_config("CXI_ENABLE_RING_BATCHING", "no");
        test_cxi_amo::init();
    }
};

UCS_TEST_P(test_cxi_amo_nobatch, atomic64_rung_at_once) {
    uint64_t target = 0;
    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);
    uct_cxi_iface_t *iface = ucs_derived_of(sender().iface(), uct_cxi_iface_t);
    rkey_ctx rk = setup_target(&target, sizeof(target));

    /* Past the third post the ep has a counter: its posts are rung at once too */
    for (int i = 0; i < 20; i++) {
        ASSERT_UCS_OK(uct_ep_atomic64_post(ep, UCT_ATOMIC_OP_ADD, 1,
                                           (uint64_t)(uintptr_t)&target,
                                           rk.bundle.rkey));
        EXPECT_EQ(0u, iface->tx.unrung) << "post " << i;
    }
    flush_ep(sender(), ep);
    EXPECT_EQ((uint64_t)20, target);
    teardown_target(rk);
}
_UCT_INSTANTIATE_TEST_CASE(test_cxi_amo_nobatch, cxi)

class test_cxi_amo_batch : public test_cxi_amo {
protected:
    void init() override
    {
        modify_config("CXI_CT_POOL", "0");
        modify_config("CXI_ENABLE_RING_BATCHING", "yes");
        test_cxi_amo::init();
    }
};

UCS_TEST_P(test_cxi_amo_batch, atomic64_post_flood) { post_flood(); }
UCS_TEST_P(test_cxi_amo_batch, atomic64_post_iface_flush) { post_iface_flush(); }
UCS_TEST_P(test_cxi_amo_batch, atomic64_post_then_fetch) { post_then_fetch(); }
UCS_TEST_P(test_cxi_amo_batch, atomic64_auto_batch) { auto_batch(); }
_UCT_INSTANTIATE_TEST_CASE(test_cxi_amo_batch, cxi)

/* -------------------------------------------------------------------------
 * The domain's pool of counting events: opened in chunks on demand, claimed by
 * the ifaces of the domain up to the configured number
 * -------------------------------------------------------------------------
 */

class test_cxi_ct_pool : public test_cxi_amo {
protected:
    void init() override
    {
        modify_config("CXI_CT_POOL", "20");
        test_cxi_amo::init();
    }

    uct_cxi_ct_pool_t *pool()
    {
        return &ucs_derived_of(sender().md(), uct_cxi_md_t)->ct_pool;
    }

    static unsigned num_claimed(uct_cxi_ct_pool_t *p)
    {
        unsigned n = 0;

        for (unsigned c = 0; c < p->num_chunks; c++) {
            n += __builtin_popcount(p->chunks[c]->claimed) -
                 (UCT_CXI_CT_CHUNK - p->chunks[c]->num);
        }

        return n;
    }

    /* Claim until \a n counters, waiting out another thread's growth */
    static void claim_n(uct_cxi_ct_pool_t *p, unsigned n,
                        std::vector<uct_cxi_ct_t*> &cts, ucs_status_t *last)
    {
        for (unsigned i = 0; i < n; i++) {
            uct_cxi_ct_t *ct = NULL;
            do {
                *last = uct_cxi_ct_pool_claim(p, &ct);
            } while (*last == UCS_ERR_BUSY);

            if (*last != UCS_OK) {
                return;
            }

            cts.push_back(ct);
        }
    }
};

UCS_TEST_P(test_cxi_ct_pool, opens_on_demand_up_to_max) {
    uct_cxi_ct_pool_t *p = pool();
    std::vector<uct_cxi_ct_t*> cts;
    ucs_status_t last;

    EXPECT_EQ(0u, p->size) << "nothing is opened before the first claim";

    claim_n(p, 1, cts, &last);
    ASSERT_UCS_OK(last);
    EXPECT_EQ((unsigned)UCT_CXI_CT_CHUNK, p->size) << "one chunk";

    claim_n(p, 19, cts, &last);
    ASSERT_UCS_OK(last);
    EXPECT_EQ(20u, p->size) << "the last chunk is cut at the maximum";
    EXPECT_EQ(20u, num_claimed(p));

    std::set<unsigned> ctn;
    for (size_t i = 0; i < cts.size(); i++) {
        ctn.insert(cts[i]->ctn);
    }
    EXPECT_EQ(20u, ctn.size()) << "distinct counters";

    claim_n(p, 1, cts, &last);
    EXPECT_EQ(UCS_ERR_NO_RESOURCE, last);

    uct_cxi_ct_pool_release(cts[3]);
    EXPECT_EQ(19u, num_claimed(p));
    claim_n(p, 1, cts, &last);
    ASSERT_UCS_OK(last);
    EXPECT_EQ(cts[3], cts.back()) << "the released counter is claimed again";
}

UCS_TEST_P(test_cxi_ct_pool, concurrent_claims) {
    uct_cxi_ct_pool_t *p = pool();
    std::vector<uct_cxi_ct_t*> cts[4];
    ucs_status_t last[4];
    std::vector<std::thread> threads;

    for (int t = 0; t < 4; t++) {
        threads.emplace_back([&, t]() { claim_n(p, 5, cts[t], &last[t]); });
    }
    for (auto &t : threads) {
        t.join();
    }

    std::set<uct_cxi_ct_t*> all;
    for (int t = 0; t < 4; t++) {
        EXPECT_EQ(UCS_OK, last[t]);
        all.insert(cts[t].begin(), cts[t].end());
    }
    EXPECT_EQ(20u, all.size()) << "no counter claimed twice";
    EXPECT_EQ(20u, num_claimed(p));
}

_UCT_INSTANTIATE_TEST_CASE(test_cxi_ct_pool, cxi)


/* -------------------------------------------------------------------------
 * Counting-event completion of atomics: an ep that posts back to back claims
 * a counter of the domain, keeps it, and gives it up only to another ep of its
 * iface that steals it once it has drained.
 * -------------------------------------------------------------------------
 */

class test_cxi_amo_ct : public test_cxi_amo {
protected:
    virtual const char *pool_size() const { return "64"; }

    void init() override
    {
        modify_config("CXI_CT_POOL", pool_size());
        test_cxi_amo::init();
    }

    uct_cxi_iface_t *cxi_iface()
    {
        return ucs_derived_of(sender().iface(), uct_cxi_iface_t);
    }

    uct_cxi_ct_pool_t *pool()
    {
        return &ucs_derived_of(sender().md(), uct_cxi_md_t)->ct_pool;
    }

    uct_cxi_ep_t *cxi_ep(unsigned idx)
    {
        return ucs_derived_of(sender().ep(idx), uct_cxi_ep_t);
    }

    bool has_ct(unsigned idx)
    {
        return cxi_ep(idx)->ct != UCT_CXI_CT_NONE;
    }

    uct_cxi_iface_ct_t *ct_of(unsigned idx)
    {
        return &cxi_iface()->tx.ct.slots[cxi_ep(idx)->ct];
    }

    void post(unsigned idx, rkey_ctx &rk, uint64_t *addr, uint64_t value = 1)
    {
        ASSERT_UCS_OK(uct_ep_atomic64_post(sender().ep(idx),
                                           UCT_ATOMIC_OP_ADD, value,
                                           (uint64_t)(uintptr_t)addr,
                                           rk.bundle.rkey));
    }

    /* \a n posts, which is the first that gets a counter */
    void post_burst(unsigned idx, rkey_ctx &rk, uint64_t *addr, unsigned n)
    {
        for (unsigned i = 0; i < n; i++) {
            post(idx, rk, addr);
        }
    }

    /* Flush \a idx until it ends: its status */
    ucs_status_t flush_status(unsigned idx)
    {
        ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(5.0);
        ucs_status_t st;

        do {
            uct_iface_progress(sender().iface());
            uct_iface_progress(receiver().iface());
            st = uct_ep_flush(sender().ep(idx), 0, NULL);
        } while ((st == UCS_INPROGRESS) && (ucs_get_time() < deadline));
        return st;
    }

    /* More posts than the TX window, to two targets, flushed through the ep */
    void flood_flush()
    {
        uint64_t target[2] = {0, 0};
        cxi_connect(sender(), 0, receiver());
        uct_ep_h ep = sender().ep(0);
        rkey_ctx rk = setup_target(target, sizeof(target));

        static const int N = 5000;
        for (int i = 0; i < N; i++) {
            uint64_t addr = (uint64_t)(uintptr_t)&target[i & 1];
            ucs_status_t st;
            do {
                st = uct_ep_atomic64_post(ep, UCT_ATOMIC_OP_ADD, 1, addr,
                                          rk.bundle.rkey);
                if (st == UCS_ERR_NO_RESOURCE) {
                    uct_iface_progress(sender().iface());
                }
            } while (st == UCS_ERR_NO_RESOURCE);
            ASSERT_UCS_OK(st);
        }
        flush_ep(sender(), ep);

        EXPECT_EQ((uint64_t)(N / 2), target[0]);
        EXPECT_EQ((uint64_t)(N / 2), target[1]);
        EXPECT_EQ(strcmp(pool_size(), "0") != 0, has_ct(0));
        teardown_target(rk);
    }

    /* \a n eps, each of which posts \a posts to its own word, round robin */
    void spread(unsigned n, unsigned posts)
    {
        std::vector<uint64_t> target(n, 0);
        rkey_ctx rk = setup_target(&target[0], n * sizeof(target[0]));

        for (unsigned i = 0; i < n; i++) {
            cxi_connect(sender(), i, receiver());
        }

        for (unsigned j = 0; j < posts; j++) {
            for (unsigned i = 0; i < n; i++) {
                post(i, rk, &target[i]);
            }
        }

        unsigned claimed = 0;
        for (unsigned i = 0; i < n; i++) {
            claimed += has_ct(i);
        }

        EXPECT_EQ(ucs_min(n, ucs_min(atoi(pool_size()), 1u << 30)), claimed);
        EXPECT_EQ(claimed, cxi_iface()->tx.ct.num);
        if (claimed < n) {
            EXPECT_GT(cxi_iface()->tx.outstanding, 0u) << "fallback to events";
        }

        for (unsigned i = 0; i < n; i++) {
            EXPECT_EQ(UCS_OK, flush_status(i)) << "ep " << i;
            EXPECT_EQ((uint64_t)posts, target[i]) << "ep " << i;
        }

        EXPECT_EQ(0u, cxi_iface()->tx.outstanding);
        EXPECT_EQ(claimed, cxi_iface()->tx.ct.num) << "kept at the flush";
        teardown_target(rk);
    }

    /* The flush of an ep never looks at the counter of another */
    void flush_own_counter()
    {
        uint64_t target[2] = {0, 0};
        rkey_ctx rk        = setup_target(target, sizeof(target));

        cxi_connect(sender(), 0, receiver());
        cxi_connect(sender(), 1, receiver());

        post_burst(0, rk, &target[0], 100);
        post_burst(1, rk, &target[1], 3);
        ASSERT_TRUE(has_ct(0));
        ASSERT_TRUE(has_ct(1));

        uct_cxi_iface_ct_t *ct0 = ct_of(0);
        EXPECT_EQ(UCS_OK, flush_status(1));
        EXPECT_EQ((uint64_t)3, target[1]);
        EXPECT_EQ(98u, ct0->posted) << "all but the first two";
        EXPECT_EQ(0u, ct0->done) << "the flush of ep 1 read the counter of ep 0";
        EXPECT_FALSE(ct0->get_pending);

        EXPECT_EQ(UCS_OK, flush_status(0));
        EXPECT_EQ((uint64_t)100, target[0]);
        teardown_target(rk);
    }

    /* A lone atomic and its flush stay on events and cost no counter */
    void lone_atomic()
    {
        uint64_t target = 0;
        rkey_ctx rk     = setup_target(&target, sizeof(target));

        cxi_connect(sender(), 0, receiver());
        for (int i = 0; i < 20; i++) {
            post(0, rk, &target);
            EXPECT_EQ(UCS_OK, flush_status(0));
        }

        EXPECT_FALSE(has_ct(0));
        EXPECT_EQ(0u, cxi_iface()->tx.ct.num);
        EXPECT_EQ((uint64_t)20, target);
        teardown_target(rk);
    }

    /* Posts of a destroyed ep complete, and its counter can be stolen */
    void destroy_with_counted_posts()
    {
        uint64_t target = 0;
        rkey_ctx rk     = setup_target(&target, sizeof(target));

        cxi_connect(sender(), 0, receiver());
        post_burst(0, rk, &target, 50);
        ASSERT_TRUE(has_ct(0));
        uct_cxi_iface_ct_t *ct = ct_of(0);

        sender().destroy_ep(0);
        EXPECT_EQ(nullptr, ct->ep);

        ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(5.0);
        ucs_status_t st;
        do {
            uct_iface_progress(sender().iface());
            st = uct_iface_flush(sender().iface(), 0, NULL);
        } while ((st == UCS_INPROGRESS) && (ucs_get_time() < deadline));
        EXPECT_EQ(UCS_OK, st);
        EXPECT_EQ((uint64_t)50, target);
        teardown_target(rk);
    }

    /* Posts on events and on the counter, fetches, on one ep, then a flush */
    void mixed()
    {
        uint64_t target = 0, result[3] = {};
        rkey_ctx rk     = setup_target(&target, sizeof(target));
        uint64_t addr   = (uint64_t)(uintptr_t)&target;

        cxi_connect(sender(), 0, receiver());
        uct_ep_h ep = sender().ep(0);

        post(0, rk, &target);
        EXPECT_FALSE(has_ct(0)) << "the first post of an idle ep";
        for (int i = 0; i < 3; i++) {
            post(0, rk, &target);
            ASSERT_UCS_OK_OR_INPROGRESS(uct_ep_atomic64_fetch(
                    ep, UCT_ATOMIC_OP_ADD, 10, &result[i], addr,
                    rk.bundle.rkey, NULL));
            post(0, rk, &target, 100);
        }
        EXPECT_TRUE(has_ct(0));

        EXPECT_EQ(UCS_OK, flush_status(0));
        EXPECT_EQ((uint64_t)(4 + 330), target);
        teardown_target(rk);
    }

    /* More failures than the counter's failure field holds, over a few
     * flushes: each reports one, none hangs */
    void failures()
    {
        uint64_t target = 0;
        rkey_ctx rk     = setup_target(&target, sizeof(target));

        cxi_connect(sender(), 0, receiver());
        scoped_log_handler wrap_err(wrap_errors_logger);

        for (int round = 0; round < 4; round++) {
            for (int i = 0; i < 100; i++) {
                post(0, rk, (uint64_t*)((uintptr_t)&target + (1ULL << 40)));
            }
            EXPECT_NE(UCS_OK, flush_status(0)) << "round " << round;
            EXPECT_EQ(UCS_OK, flush_status(0)) << "reported once";
        }

        post(0, rk, &target, 7);
        EXPECT_EQ(UCS_OK, flush_status(0));
        EXPECT_EQ((uint64_t)7, target);
        teardown_target(rk);
    }

    /* Without counters a failed post is an event: the flush ends, logs it */
    void post_failure_events()
    {
        uint64_t target = 0;
        rkey_ctx rk     = setup_target(&target, sizeof(target));

        cxi_connect(sender(), 0, receiver());
        scoped_log_handler wrap_err(wrap_errors_logger);

        for (int i = 0; i < 10; i++) {
            post(0, rk, (uint64_t*)((uintptr_t)&target + (1ULL << 40)));
        }
        EXPECT_NE(UCS_INPROGRESS, flush_status(0));
        EXPECT_FALSE(has_ct(0));
        post(0, rk, &target, 7);
        EXPECT_EQ(UCS_OK, flush_status(0));
        EXPECT_EQ((uint64_t)7, target);
        teardown_target(rk);
    }

    /* A counter goes back to the domain at iface close with the count it has
     * reached, which its next owner continues from */
    void teardown_gives_back()
    {
        uint64_t target = 0;
        rkey_ctx rk     = setup_target(&target, sizeof(target));
        uct_cxi_ct_pool_t *p = pool();

        cxi_connect(sender(), 0, receiver());
        post_burst(0, rk, &target, 52);
        ASSERT_TRUE(has_ct(0));
        EXPECT_EQ(UCS_OK, flush_status(0));
        EXPECT_EQ((uint64_t)52, target);

        uct_cxi_ct_t *hw = ct_of(0)->hw;
        EXPECT_NE(0u, hw->chunk->claimed & UCS_BIT(hw->idx));

        /* The iface is not used after this; its own close finds nothing left */
        sender().destroy_eps();
        uct_cxi_iface_ct_close(cxi_iface());
        EXPECT_EQ(0u, hw->chunk->claimed & UCS_BIT(hw->idx));
        EXPECT_EQ((uint64_t)50, hw->success) << "the counted posts";

        uct_cxi_ct_t *again = NULL;
        ASSERT_UCS_OK(uct_cxi_ct_pool_claim(p, &again));
        EXPECT_EQ(hw, again);
        uct_cxi_ct_pool_release(again);
        teardown_target(rk);
    }
};

#define CXI_AMO_CT_TESTS(_name) \
    UCS_TEST_P(_name, flood_flush) { flood_flush(); } \
    UCS_TEST_P(_name, iface_flush) { post_iface_flush(); } \
    UCS_TEST_P(_name, post_then_fetch) { post_then_fetch(); } \
    UCS_TEST_P(_name, destroy_with_counted_posts) \
    { \
        destroy_with_counted_posts(); \
    } \
    UCS_TEST_P(_name, mixed) { mixed(); } \
    UCS_TEST_P(_name, failures) { failures(); }

class test_cxi_ct_pool_max : public test_cxi_amo_ct {
};
CXI_AMO_CT_TESTS(test_cxi_ct_pool_max)
UCS_TEST_P(test_cxi_ct_pool_max, spread) { spread(8, 50); }
UCS_TEST_P(test_cxi_ct_pool_max, spread64) { spread(64, 20); }
UCS_TEST_P(test_cxi_ct_pool_max, flush_own_counter) { flush_own_counter(); }
UCS_TEST_P(test_cxi_ct_pool_max, lone_atomic) { lone_atomic(); }
UCS_TEST_P(test_cxi_ct_pool_max, teardown_gives_back) { teardown_gives_back(); }
_UCT_INSTANTIATE_TEST_CASE(test_cxi_ct_pool_max, cxi)

/* Fewer counters than eps */
class test_cxi_amo_ct_exhausted : public test_cxi_amo_ct {
    const char *pool_size() const override { return "2"; }
};
CXI_AMO_CT_TESTS(test_cxi_amo_ct_exhausted)
UCS_TEST_P(test_cxi_amo_ct_exhausted, spread) { spread(8, 50); }
UCS_TEST_P(test_cxi_amo_ct_exhausted, spread64) { spread(64, 5); }
_UCT_INSTANTIATE_TEST_CASE(test_cxi_amo_ct_exhausted, cxi)

/* One counter, which the eps take over from each other */
class test_cxi_amo_ct_one : public test_cxi_amo_ct {
    const char *pool_size() const override { return "1"; }

protected:
    /* Stolen from an ep that has drained and gone idle */
    void steal_from_idle()
    {
        uint64_t target[2] = {0, 0};
        rkey_ctx rk        = setup_target(target, sizeof(target));

        cxi_connect(sender(), 0, receiver());
        cxi_connect(sender(), 1, receiver());

        post_burst(0, rk, &target[0], 3);
        ASSERT_TRUE(has_ct(0));
        EXPECT_EQ(UCS_OK, flush_status(0));

        /* The claims of ep 1 refused for want of a counter sweep, and steal
         * the one of ep 0 after giving it its second chance */
        for (int i = 0; (i < 2000) && !has_ct(1); i++) {
            post(1, rk, &target[1]);
        }
        EXPECT_TRUE(has_ct(1));
        EXPECT_FALSE(has_ct(0));
        EXPECT_EQ(cxi_ep(1), ct_of(1)->ep);
        EXPECT_EQ(1u, cxi_iface()->tx.ct.num);

        EXPECT_EQ(UCS_OK, flush_status(1));
        EXPECT_EQ(UCS_OK, flush_status(0));
        EXPECT_EQ((uint64_t)3, target[0]);
        teardown_target(rk);
    }

    /* An ep that keeps posting keeps its counter */
    void keep_while_active()
    {
        uint64_t target[2] = {0, 0};
        rkey_ctx rk        = setup_target(target, sizeof(target));

        cxi_connect(sender(), 0, receiver());
        cxi_connect(sender(), 1, receiver());

        post_burst(0, rk, &target[0], 3);
        ASSERT_TRUE(has_ct(0));
        for (int i = 0; i < 300; i++) {
            post(0, rk, &target[0]);
            post(1, rk, &target[1]);
        }
        EXPECT_TRUE(has_ct(0));
        EXPECT_FALSE(has_ct(1));

        EXPECT_EQ(UCS_OK, flush_status(0));
        EXPECT_EQ(UCS_OK, flush_status(1));
        EXPECT_EQ((uint64_t)303, target[0]);
        EXPECT_EQ((uint64_t)300, target[1]);
        teardown_target(rk);
    }

    /* The counter of a destroyed ep is stolen at once: nobody to ask */
    void steal_orphan()
    {
        uint64_t target[2] = {0, 0};
        rkey_ctx rk        = setup_target(target, sizeof(target));

        cxi_connect(sender(), 0, receiver());
        cxi_connect(sender(), 1, receiver());

        post_burst(0, rk, &target[0], 10);
        ASSERT_TRUE(has_ct(0));
        sender().destroy_ep(0);

        for (int i = 0; (i < 2000) && !has_ct(1); i++) {
            post(1, rk, &target[1]);
            uct_iface_progress(sender().iface());
        }
        EXPECT_TRUE(has_ct(1));
        EXPECT_EQ(UCS_OK, flush_status(1));
        EXPECT_EQ((uint64_t)10, target[0]);
        teardown_target(rk);
    }
};
UCS_TEST_P(test_cxi_amo_ct_one, steal_from_idle) { steal_from_idle(); }
UCS_TEST_P(test_cxi_amo_ct_one, keep_while_active) { keep_while_active(); }
UCS_TEST_P(test_cxi_amo_ct_one, steal_orphan) { steal_orphan(); }
UCS_TEST_P(test_cxi_amo_ct_one, spread) { spread(4, 20); }
_UCT_INSTANTIATE_TEST_CASE(test_cxi_amo_ct_one, cxi)

/* The counters are off */
class test_cxi_amo_ct_off : public test_cxi_amo_ct {
    const char *pool_size() const override { return "0"; }
};
UCS_TEST_P(test_cxi_amo_ct_off, flood_flush) { flood_flush(); }
UCS_TEST_P(test_cxi_amo_ct_off, failures_are_events) { post_failure_events(); }
_UCT_INSTANTIATE_TEST_CASE(test_cxi_amo_ct_off, cxi)

class test_cxi_amo_ct_batch : public test_cxi_amo_ct {
protected:
    void init() override
    {
        modify_config("CXI_ENABLE_RING_BATCHING", "yes");
        test_cxi_amo_ct::init();
    }
};
CXI_AMO_CT_TESTS(test_cxi_amo_ct_batch)
UCS_TEST_P(test_cxi_amo_ct_batch, flush_own_counter) { flush_own_counter(); }
UCS_TEST_P(test_cxi_amo_ct_batch, atomic64_auto_batch) { auto_batch(); }
_UCT_INSTANTIATE_TEST_CASE(test_cxi_amo_ct_batch, cxi)

_UCT_INSTANTIATE_TEST_CASE(test_cxi_amo, cxi)
