/**
 * Copyright (c) 2026. ALL RIGHTS RESERVED.
 * See file LICENSE for terms.
 *
 * CXI UCT endpoint unit tests — EP lifecycle only.
 *
 * Tests here cover ep_create / ep_destroy and ep_flush semantics without
 * posting any data.  Data-movement tests (ep_put_zcopy, ep_get_zcopy) live
 * in test_cxi_rma.cc where they can share the same fixture.
 *
 * Hardware guard: when SLINGSHOT_SVC_IDS is unset, uct_cxi_query_md_resources
 * returns an empty list, enum_resources("cxi") produces zero test instances,
 * and all tests are silently skipped.
 *
 * Single-node loopback: CXI hardware supports intra-NIC loopback, so both
 * entities in a test can share the same physical NIC.
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "test_cxi_rma.h"

#include <functional>


/* -------------------------------------------------------------------------
 * Fixture
 * -------------------------------------------------------------------------
 */

/**
 * test_cxi_ep — endpoint lifecycle fixture.
 *
 * Inherits the two-entity setup from test_cxi_rma_base.  No additional
 * state is needed for pure lifecycle tests.
 */
class test_cxi_ep : public test_cxi_rma_base {
};


/* -------------------------------------------------------------------------
 * Test cases
 * -------------------------------------------------------------------------
 */

/**
 * Verify that an EP can be created to the receiver's iface and destroyed.
 */
UCS_TEST_P(test_cxi_ep, ep_create_destroy) {
    cxi_connect(sender(), 0, receiver());

    uct_ep_h ep = sender().ep(0);
    EXPECT_NE((uct_ep_h)NULL, ep);

    ucs_debug("cxi ep_create_destroy: ep %p", ep);
}

/**
 * Verify that ep_flush returns UCS_OK immediately when no sends are posted.
 */
UCS_TEST_P(test_cxi_ep, ep_flush_empty) {
    cxi_connect(sender(), 0, receiver());

    uct_ep_h ep         = sender().ep(0);
    ucs_status_t status = uct_ep_flush(ep, 0, NULL);

    ASSERT_EQ(UCS_OK, status)
            << "ep_flush with no outstanding ops must return UCS_OK";
}


/**
 * Flushes with a completion. Each one is told once every send before it is
 * done, however many are waiting on the endpoint at once.
 */
class test_cxi_ep_flush : public test_cxi_rma_base {
public:
    static const size_t SIZE = 64;

    struct flush_comp {
        uct_completion_t      comp;
        test_cxi_ep_flush     *test;
        int                   done;
        std::function<void()> on_done;
    };

    test_cxi_ep_flush() : m_dst(SIZE, 0), m_memh(UCT_MEM_HANDLE_NULL)
    {
        memset(&m_rkey, 0, sizeof(m_rkey));
    }

    void init() override
    {
        test_cxi_rma_base::init();
        cxi_connect(sender(), 0, receiver());
        m_memh = reg(receiver(), m_dst.data(), SIZE);
        ASSERT_NE(static_cast<uct_mem_h>(nullptr), m_memh);

        std::string rkey_buf = pack_rkey(receiver(), m_memh, m_dst.data(),
                                         SIZE);
        ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                      &m_rkey));
    }

    void cleanup() override
    {
        uct_rkey_release(GetParam()->component, &m_rkey);
        dereg(receiver(), m_memh);
        test_cxi_rma_base::cleanup();
    }

    /** Post \a count puts, none of them complete yet. */
    void post_puts(unsigned count)
    {
        uint8_t src[SIZE] = {};

        for (unsigned i = 0; i < count; i++) {
            ASSERT_UCS_OK(uct_ep_put_short(sender().ep(0), src, SIZE,
                                           (uint64_t)(uintptr_t)m_dst.data(),
                                           m_rkey.rkey));
        }
    }

    static void comp_cb(uct_completion_t *self)
    {
        flush_comp *c = ucs_container_of(self, flush_comp, comp);

        c->done++;
        if (c->on_done) {
            c->on_done();
        }
    }

    void init_comp(flush_comp &c)
    {
        c.comp.func   = comp_cb;
        c.comp.count  = 1;
        c.comp.status = UCS_OK;
        c.test        = this;
        c.done        = 0;
    }

    bool progress_until(const std::function<bool()> &done)
    {
        ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(5.0);

        while (!done() && (ucs_get_time() < deadline)) {
            uct_iface_progress(sender().iface());
            uct_iface_progress(receiver().iface());
        }
        return done();
    }

protected:
    std::vector<uint8_t> m_dst;
    uct_mem_h m_memh;
    uct_rkey_bundle_t m_rkey;
};

/**
 * Two flushes with a completion on one endpoint, while its sends are in
 * flight, both complete, each exactly once. (A second flush used to take the
 * place of the first, which was then never told.)
 */
UCS_TEST_P(test_cxi_ep_flush, concurrent_flushes_all_complete) {
    flush_comp a, b;
    init_comp(a);
    init_comp(b);

    post_puts(8);
    ASSERT_EQ(UCS_INPROGRESS, uct_ep_flush(sender().ep(0), 0, &a.comp));
    post_puts(8);
    ASSERT_EQ(UCS_INPROGRESS, uct_ep_flush(sender().ep(0), 0, &b.comp));

    ASSERT_TRUE(progress_until([&]() { return (a.done > 0) && (b.done > 0); }))
            << "a flush was never completed: first " << a.done << ", second "
            << b.done;
    EXPECT_EQ(1, a.done);
    EXPECT_EQ(1, b.done);
    EXPECT_UCS_OK(a.comp.status);
    EXPECT_UCS_OK(b.comp.status);
    EXPECT_EQ(0u, ucs_derived_of(sender().ep(0), uct_cxi_ep_t)->outstanding);
    EXPECT_TRUE(ucs_queue_is_empty(
            &ucs_derived_of(sender().ep(0), uct_cxi_ep_t)->flush_q));

    /* Nothing is left to wait for. */
    flush_comp c;
    init_comp(c);
    EXPECT_EQ(UCS_OK, uct_ep_flush(sender().ep(0), 0, &c.comp));
    EXPECT_EQ(0, c.done) << "a flush that finished at once was also completed";
}

/**
 * A completion that sends more and flushes again leaves that flush waiting for
 * its own sends: it is neither lost nor completed with the batch it came from.
 */
UCS_TEST_P(test_cxi_ep_flush, flush_from_a_completion) {
    flush_comp first, second;
    init_comp(first);
    init_comp(second);

    first.on_done = [&]() {
        post_puts(4);
        ASSERT_EQ(UCS_INPROGRESS,
                  uct_ep_flush(sender().ep(0), 0, &second.comp));
        EXPECT_EQ(0, second.done);
    };

    post_puts(8);
    ASSERT_EQ(UCS_INPROGRESS, uct_ep_flush(sender().ep(0), 0, &first.comp));

    ASSERT_TRUE(progress_until([&]() {
        return (first.done > 0) && (second.done > 0);
    })) << "first "
        << first.done << ", second " << second.done;
    EXPECT_EQ(1, first.done);
    EXPECT_EQ(1, second.done);
    EXPECT_EQ(0u, ucs_derived_of(sender().ep(0), uct_cxi_ep_t)->outstanding);
}

/**
 * The interface keeps no flush completion: it says so, nothing is left
 * waiting, and without one it is polled as before.
 */
UCS_TEST_P(test_cxi_ep_flush, iface_flush_needs_no_completion) {
    flush_comp a;
    init_comp(a);

    post_puts(4);
    EXPECT_EQ(UCS_ERR_UNSUPPORTED,
              uct_iface_flush(sender().iface(), 0, &a.comp));

    ASSERT_TRUE(progress_until([&]() {
        return uct_iface_flush(sender().iface(), 0, NULL) == UCS_OK;
    }));
    EXPECT_EQ(0, a.done);
}

/**
 * A flush still waiting for the sends of an endpoint that was destroyed is
 * dropped with the interface, not leaked.
 */
UCS_TEST_P(test_cxi_ep_flush, destroyed_ep_with_a_flush_waiting) {
    flush_comp a;
    init_comp(a);

    post_puts(4);
    ASSERT_EQ(UCS_INPROGRESS, uct_ep_flush(sender().ep(0), 0, &a.comp));

    /* Let the sends reach the target without progressing the sender, so its
     * ep still counts them as outstanding. Closing the interface then frees
     * the ep and its flush. */
    ucs_time_t until = ucs_get_time() + ucs_time_from_msec(50);
    while (ucs_get_time() < until) {
    }
    ucs_derived_of(sender().iface(), uct_cxi_iface_t)->tx.ep_drain_sec = 0;
    sender().destroy_ep(0);
    EXPECT_EQ(0, a.done);
}

/**
 * uct_ep_destroy waits for the sends of the endpoint: when it returns they have
 * completed, and so has a flush waiting for them, so the user may release its
 * buffers. Nothing is left for the progress loop to finish.
 */
UCS_TEST_P(test_cxi_ep_flush, destroy_completes_sends_and_flush) {
    flush_comp a;
    init_comp(a);
    uct_cxi_iface_t *iface = ucs_derived_of(sender().iface(), uct_cxi_iface_t);

    post_puts(4);
    ASSERT_EQ(UCS_INPROGRESS, uct_ep_flush(sender().ep(0), 0, &a.comp));

    sender().destroy_ep(0);
    EXPECT_EQ(1, a.done);
    EXPECT_EQ(0u, iface->tx.outstanding);
    EXPECT_EQ(0u, kh_size(&iface->tx.zombie_eps));
}

const size_t test_cxi_ep_flush::SIZE;

_UCT_INSTANTIATE_TEST_CASE(test_cxi_ep_flush, cxi)

_UCT_INSTANTIATE_TEST_CASE(test_cxi_ep, cxi)
