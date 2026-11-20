/**
 * Copyright (c) 2026. ALL RIGHTS RESERVED.
 * See file LICENSE for terms.
 *
 * CXI UCT interface unit tests.
 *
 * Covers the Phase-2 iface implementation: iface_open (implicit via the
 * fixture), iface_query, get_device_address, get_address, event_fd_get
 * (unsupported), and is_reachable_v2.
 *
 * Hardware guard: uct_cxi_query_md_resources() returns an empty list when
 * SLINGSHOT_SVC_IDS is not set (single-node job or non-Slingshot system).
 * enum_resources("cxi") therefore produces zero test instances, and the
 * tests are silently skipped without any explicit UCS_TEST_SKIP_R call.
 * This mirrors the guard used by the MD tests.
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include <uct/api/uct.h>
#include <uct/api/v2/uct_v2.h>
#include <uct/cxi/base/cxi_iface.h>
#include <uct/cxi/base/cxi_md.h>
#include <common/test.h>
#include <uct/uct_test.h>

#include <string>


/* -------------------------------------------------------------------------
 * Fixture
 * -------------------------------------------------------------------------
 */

/**
 * CXI interface test fixture.
 *
 * Creates one entity (MD + worker + iface) at init time.  All tests use
 * get_entity() to access the open iface.
 */
class test_cxi_iface : public uct_test {
protected:
    void init() override
    {
        uct_test::init();
        m_entities.push_back(uct_test::create_entity(0));
    }

    entity &get_entity()
    {
        return *m_entities.front();
    }

    /**
     * Type-safe accessor to the underlying CXI MD.
     * Mirrors cxi_md() in test_cxi_md.
     */
    const uct_cxi_md_t &cxi_md()
    {
        return *ucs_derived_of(m_entities.front()->md(), uct_cxi_md_t);
    }
};


/* -------------------------------------------------------------------------
 * Test cases
 * -------------------------------------------------------------------------
 */

/**
 * Verify the capability report from uct_cxi_iface_query.
 *
 * Phase 3: ep_put_zcopy is wired; the iface must advertise PUT_ZCOPY and
 * PENDING.  Bandwidth (200 Gb/s dedicated, 0 shared), latency (1500 ns
 * constant), and address-length fields are checked against the values
 * hard-coded in uct_cxi_iface_query.
 */
UCS_TEST_P(test_cxi_iface, iface_query) {
    const uct_iface_attr_t &attr = get_entity().iface_attr();

    /* Address lengths must match the packed struct sizes. */
    EXPECT_EQ(sizeof(uct_cxi_device_addr_t), attr.device_addr_len);
    EXPECT_EQ(sizeof(uct_cxi_iface_addr_t), attr.iface_addr_len);
    EXPECT_EQ(0u, attr.ep_addr_len);

    /*
     * Bandwidth: 200 Gb/s dedicated, zero shared.
     * Each Slingshot NIC belongs to one process — bandwidth is not divided.
     */
    EXPECT_DOUBLE_EQ(25000.0 * UCS_MBYTE, attr.bandwidth.dedicated);
    EXPECT_DOUBLE_EQ(0.0, attr.bandwidth.shared);

    /* Latency constant: 1500 ns. */
    EXPECT_DOUBLE_EQ(1500e-9, attr.latency.c);

    /* Phase 3: PUT_ZCOPY and PENDING must be advertised. */
    EXPECT_TRUE(attr.cap.flags & UCT_IFACE_FLAG_PUT_ZCOPY)
            << "cxi iface must advertise UCT_IFACE_FLAG_PUT_ZCOPY";
    EXPECT_TRUE(attr.cap.flags & UCT_IFACE_FLAG_PENDING)
            << "cxi iface must advertise UCT_IFACE_FLAG_PENDING";
    EXPECT_EQ(1u, attr.cap.put.max_iov);
    EXPECT_EQ(0u, attr.cap.put.min_zcopy);
}

/**
 * Verify that uct_cxi_iface_get_device_address returns the NIC address (NID)
 * that this iface's MD recorded at open time.
 *
 * A valid Slingshot NID is never 0; it must also match the value stored in
 * the MD so that EPs can verify connectivity at connect time.
 */
UCS_TEST_P(test_cxi_iface, get_device_address) {
    std::string dev_buf(sizeof(uct_cxi_device_addr_t), '\0');
    uct_iface_h iface = get_entity().iface();

    ASSERT_UCS_OK(
            uct_iface_get_device_address(iface,
                                         (uct_device_addr_t*)&dev_buf[0]));

    const uct_cxi_device_addr_t *dev_addr =
            reinterpret_cast<const uct_cxi_device_addr_t*>(dev_buf.data());

    /* NID 0 is not a valid Slingshot fabric address. */
    EXPECT_NE(0u, dev_addr->nid);

    /* Must match the NID recorded in the MD at open time. */
    EXPECT_EQ(cxi_md().device.nid, dev_addr->nid);
}

/**
 * Verify that uct_cxi_iface_get_address returns a valid pid.
 *
 * pid — CXI Port ID, range 0–510 (9-bit value assigned by the kernel when
 *       cxil_alloc_domain is called).
 *
 * The pid is the only field in uct_cxi_iface_addr_t; per-operation
 * pid_offsets (0 for RMA/LAC-0, UCT_CXI_PTE_TAG for tag, UCT_CXI_PTE_AM
 * for AM) are protocol constants added by the initiator when building the
 * DFA, so they are not exchanged in the iface address.
 */
UCS_TEST_P(test_cxi_iface, get_address) {
    std::string iface_buf(sizeof(uct_cxi_iface_addr_t), '\0');
    uct_iface_h iface = get_entity().iface();

    ASSERT_UCS_OK(
            uct_iface_get_address(iface, (uct_iface_addr_t*)&iface_buf[0]));

    const uct_cxi_iface_addr_t *addr =
            reinterpret_cast<const uct_cxi_iface_addr_t*>(iface_buf.data());

    /* CXI PIDs are 9-bit values in the range 0–510. */
    EXPECT_LE(addr->pid, 510u);

    UCS_TEST_MESSAGE << "cxi iface addr: pid=" << addr->pid;
}

/** By default commands are written to the low-latency region when the NIC is
 *  idle, and consumed events are acked in batches of 32. */
UCS_TEST_P(test_cxi_iface, tx_ring_and_ack_defaults) {
    uct_cxi_iface_t *iface = ucs_derived_of(get_entity().iface(),
                                            uct_cxi_iface_t);

    EXPECT_EQ(1u, iface->tx.ll_limit);
    EXPECT_EQ(32u, iface->rx_eq.ack_batch);
    EXPECT_EQ(32u, iface->tx_eq.ack_batch);
}

/**
 * The cost UCP is given depends on the operation: two-sided operations cost the
 * target, one-sided ones do not, zero-copy sends pay for their completion, the
 * latency is the interface's for every operation, and an unspecified operation
 * gets the interface-wide values.
 */
UCS_TEST_P(test_cxi_iface, estimate_perf_per_operation) {
    const uint64_t mask = UCT_PERF_ATTR_FIELD_OPERATION |
                          UCT_PERF_ATTR_FIELD_SEND_PRE_OVERHEAD |
                          UCT_PERF_ATTR_FIELD_SEND_POST_OVERHEAD |
                          UCT_PERF_ATTR_FIELD_RECV_OVERHEAD |
                          UCT_PERF_ATTR_FIELD_BANDWIDTH |
                          UCT_PERF_ATTR_FIELD_LATENCY;
    uct_iface_h iface   = get_entity().iface();
    uct_perf_attr_t base, attr;

    /* No operation: the interface-wide values (80 ns, 1.5 us, 25 GB/s) */
    memset(&base, 0, sizeof(base));
    base.field_mask = mask & ~UCT_PERF_ATTR_FIELD_OPERATION;
    ASSERT_UCS_OK(uct_iface_estimate_perf(iface, &base));
    EXPECT_GT(base.send_pre_overhead, 0.0);
    EXPECT_GT(base.latency.c, 0.0);

    for (int i = 0; i < UCT_EP_OP_LAST; ++i) {
        uct_ep_operation_t op = static_cast<uct_ep_operation_t>(i);
        int two_sided         = (op == UCT_EP_OP_AM_SHORT) ||
                                (op == UCT_EP_OP_AM_BCOPY) ||
                                (op == UCT_EP_OP_AM_ZCOPY) ||
                                (op == UCT_EP_OP_EAGER_SHORT) ||
                                (op == UCT_EP_OP_EAGER_BCOPY) ||
                                (op == UCT_EP_OP_EAGER_ZCOPY) ||
                                (op == UCT_EP_OP_RNDV_ZCOPY);
        int zcopy = uct_ep_op_is_zcopy(op) || (op == UCT_EP_OP_RNDV_ZCOPY) ||
                    (op == UCT_EP_OP_ATOMIC_POST);

        memset(&attr, 0, sizeof(attr));
        attr.field_mask = mask;
        attr.operation  = op;
        ASSERT_UCS_OK(uct_iface_estimate_perf(iface, &attr));

        /* Measured sender cost of one operation: 0.1 - 0.5 us */
        EXPECT_GT(attr.send_pre_overhead + attr.send_post_overhead, 100e-9)
                << "op " << i;
        EXPECT_LT(attr.send_pre_overhead + attr.send_post_overhead, 500e-9)
                << "op " << i;
        EXPECT_EQ(zcopy, attr.send_post_overhead > 0) << "op " << i;
        EXPECT_EQ(two_sided, attr.recv_overhead > 0) << "op " << i;
        EXPECT_EQ(base.bandwidth.dedicated, attr.bandwidth.dedicated);

        EXPECT_EQ(base.latency.c, attr.latency.c) << "op " << i;
    }
}

/**
 * Event-driven progress is unsupported: the queues have no wait object, which
 * would make the NIC raise an interrupt per event.
 */
UCS_TEST_P(test_cxi_iface, event_fd_get_unsupported) {
    int fd            = -1;
    uct_iface_h iface = get_entity().iface();

    EXPECT_EQ(UCS_ERR_UNSUPPORTED, uct_iface_event_fd_get(iface, &fd));
}

/**
 * Verify that this iface considers itself reachable via
 * uct_iface_is_reachable_v2.
 *
 * Obtains the iface's own device_addr and iface_addr, then calls
 * uct_iface_is_reachable_v2 with those addresses.  On a Slingshot fabric
 * all endpoints within the same VNI are network-reachable, so
 * self-reachability is the minimal sanity check for this function.
 */
UCS_TEST_P(test_cxi_iface, is_reachable_v2) {
    const uct_iface_attr_t &attr = get_entity().iface_attr();
    uct_iface_h iface            = get_entity().iface();

    std::string dev_buf(attr.device_addr_len, '\0');
    std::string iface_buf(attr.iface_addr_len, '\0');

    ASSERT_UCS_OK(
            uct_iface_get_device_address(iface,
                                         (uct_device_addr_t*)&dev_buf[0]));
    ASSERT_UCS_OK(
            uct_iface_get_address(iface, (uct_iface_addr_t*)&iface_buf[0]));

    char info_str[256] = "";

    uct_iface_is_reachable_params_t params;
    params.field_mask         = UCT_IFACE_IS_REACHABLE_FIELD_DEVICE_ADDR |
                                UCT_IFACE_IS_REACHABLE_FIELD_IFACE_ADDR |
                                UCT_IFACE_IS_REACHABLE_FIELD_INFO_STRING |
                                UCT_IFACE_IS_REACHABLE_FIELD_INFO_STRING_LENGTH |
                                UCT_IFACE_IS_REACHABLE_FIELD_DEVICE_ADDR_LENGTH |
                                UCT_IFACE_IS_REACHABLE_FIELD_IFACE_ADDR_LENGTH;
    params.device_addr        = (uct_device_addr_t*)&dev_buf[0];
    params.device_addr_length = attr.device_addr_len;
    params.iface_addr         = (uct_iface_addr_t*)&iface_buf[0];
    params.iface_addr_length  = attr.iface_addr_len;
    params.info_string        = info_str;
    params.info_string_length = sizeof(info_str);

    EXPECT_TRUE(uct_iface_is_reachable_v2(iface, &params))
            << "CXI iface should be able to reach itself; info: " << info_str;
}


/**
 * The iface owns two distinct event queues: a TX queue for initiator
 * completions, never grown or partly reserved, and an RX queue for everything
 * the NIC reports for our PTEs. A send holds one TX slot until its completion
 * is processed, so the TX depth (minus the few slots kept for get_short and
 * error events) is also the cap on sends in flight.
 */
UCS_TEST_P(test_cxi_iface, eq_split_layout) {
    uct_cxi_iface_t *iface = ucs_derived_of(get_entity().iface(),
                                            uct_cxi_iface_t);

    ASSERT_NE(nullptr, iface->rx_eq.evtq);
    ASSERT_NE(nullptr, iface->tx_eq.evtq);
    EXPECT_NE(iface->rx_eq.evtq->eqn, iface->tx_eq.evtq->eqn);

    EXPECT_GT(iface->rx_eq.num_events, 0u);

    EXPECT_GT(iface->tx_eq.num_events, UCT_CXI_TX_EQ_UNTRACKED);
    /* Consumed events hold their slots until acked, so the queue is deeper by
     * the ack_batch - 1 of them than the sends it admits. */
    EXPECT_GE(iface->tx_eq.ack_batch, 1u);
    EXPECT_EQ(iface->tx_eq.num_events - UCT_CXI_TX_EQ_UNTRACKED -
                      UCT_CXI_TX_EQ_CTRL_SLOTS - (iface->tx_eq.ack_batch - 1),
              iface->tx.max_inflight);

    EXPECT_FALSE(iface->tx_eq.grow.enabled) << "the TX queue never grows";
    EXPECT_EQ(0u, iface->tx_eq.reserved_slots)
            << "no incoming traffic targets the TX queue";

#ifndef UCT_CXI_DISABLE_FC
    /* The control queue holds arrivals only: nothing reserved, nothing grown,
     * and its sends complete on the TX queue. */
    if (iface->ctrl.enabled) {
        EXPECT_FALSE(iface->ctrl.eq.grow.enabled);
        EXPECT_EQ(0u, iface->ctrl.eq.reserved_slots);
        EXPECT_EQ(UCT_CXI_CTRL_EQ_NUM_EVENTS, iface->ctrl.eq.num_events);
    }
#endif
}


/* -------------------------------------------------------------------------
 * AM ring and RX EQ sizing
 * -------------------------------------------------------------------------
 */

/** A fixture whose configuration is set by configure(), before the iface
 * opens. */
class test_cxi_iface_sized : public test_cxi_iface {
protected:
    virtual void configure()
    {
    }

    void init() override
    {
        configure();
        test_cxi_iface::init();
    }

    uct_cxi_iface_t *cxi_iface()
    {
        return ucs_derived_of(get_entity().iface(), uct_cxi_iface_t);
    }

    /**
     * By default the ring and the RX EQ are sized for 8 peers at their full
     * window (512 messages, 1 MiB), and the advertised AM and eager tag sizes
     * are 24 KiB -- whether flow control is on or not, so that the two are
     * compared with the same buffers (see test_cxi_iface_no_fc).
     */
    void check_default_sizes()
    {
        uct_cxi_iface_t *iface = cxi_iface();

        EXPECT_EQ(24576u, iface->am.max_zcopy);
        EXPECT_EQ(24576u, iface->am.max_msg);
        EXPECT_EQ(24576u, get_entity().iface_attr().cap.am.max_zcopy);

        /* 8 x 1 MiB outstanding, 1 MiB buffers of which at least
         * 1 MiB - 8 - 24 KiB are used before one is retired: 8 of them, and
         * 2. */
        EXPECT_EQ(1024u * 1024, iface->am.buf_size);
        EXPECT_EQ(10u, iface->am.num_bufs);

        /* The tag overflow ring: 8 x 512 KiB outstanding, 1 MiB buffers of
         * which at least 1 MiB - 24 KiB are used before one is retired: 4, and
         * 2, so no larger than the AM ring. Advertised sizes do not follow the
         * ring. */
        ASSERT_NE(nullptr, iface->tag.pte);
        EXPECT_EQ(24u * 1024, iface->tag.max_msg);
        EXPECT_EQ(1024u * 1024, iface->tag.buf_size);
        EXPECT_EQ(6u, iface->tag.num_bufs);
        EXPECT_LE(iface->tag.num_bufs * iface->tag.buf_size,
                  iface->am.num_bufs * iface->am.buf_size);
        EXPECT_EQ((size_t)UINT32_MAX,
                  get_entity().iface_attr().cap.tag.recv.max_zcopy);

        /* Unexpected messages the credits let be outstanding: 8 x 512 slots, at
         * least one of them each. */
        EXPECT_EQ(8u * 512, iface->tag.unexp_max);

        /* 8 x 512 slots, 512 receives of 3 events each, 64 reserved, 128
         * slack. */
        EXPECT_EQ(8u * 512 + 512 * 3 + 64 + 128, iface->rx_eq.num_events);
        EXPECT_EQ(64u, iface->rx_eq.reserved_slots);
    }
};

UCS_TEST_P(test_cxi_iface_sized, sized_by_default) {
    check_default_sizes();
}

#ifndef UCT_CXI_DISABLE_FC

class test_cxi_iface_16_senders : public test_cxi_iface_sized {
protected:
    void configure() override
    {
        modify_config("CXI_FC_ACTIVE_SENDERS", "16");
    }
};

UCS_TEST_P(test_cxi_iface_16_senders, sized_for_more_senders) {
    uct_cxi_iface_t *iface = cxi_iface();

    EXPECT_EQ(1024u * 1024, iface->am.buf_size);
    EXPECT_EQ(18u, iface->am.num_bufs);
    EXPECT_EQ(1024u * 1024, iface->tag.buf_size);
    EXPECT_EQ(10u, iface->tag.num_bufs); /* 8 MiB / 1000 KiB, and 2 */
    EXPECT_EQ(16u * 512, iface->tag.unexp_max);
    EXPECT_EQ(16u * 512 + 512 * 3 + 64 + 128, iface->rx_eq.num_events);
}

/** Sizes that are set explicitly are used as they are. */
class test_cxi_iface_explicit : public test_cxi_iface_sized {
protected:
    void configure() override
    {
        /* Big enough for what they allow to be outstanding, so no warning. */
        modify_config("CXI_FC_ACTIVE_SENDERS", "1");
        modify_config("CXI_FC_BYTE_WINDOW", "64k");
        modify_config("CXI_FC_MSG_WINDOW", "64");
        modify_config("CXI_AM_RX_NUM_BUFS", "3");
        modify_config("CXI_AM_RX_BUF_SIZE", "64k");
        modify_config("CXI_TAG_OVERFLOW_NUM_BUFS", "3");
        modify_config("CXI_TAG_OVERFLOW_BUF_SIZE", "1m");
        modify_config("CXI_RX_EQ_SIZE", "4096");
    }
};

UCS_TEST_P(test_cxi_iface_explicit, explicit_sizes_are_used) {
    uct_cxi_iface_t *iface = cxi_iface();

    EXPECT_EQ(3u, iface->am.num_bufs);
    EXPECT_EQ(64u * 1024, iface->am.buf_size);
    EXPECT_EQ(3u, iface->tag.num_bufs);
    EXPECT_EQ(1024u * 1024, iface->tag.buf_size);
    EXPECT_EQ(4096u, iface->rx_eq.num_events);
}

/** ... even when they are too small for what the credits allow. */
class test_cxi_iface_too_small : public test_cxi_iface_sized {
protected:
    void configure() override
    {
        modify_config("CXI_AM_RX_NUM_BUFS", "2");
        modify_config("CXI_TAG_OVERFLOW_NUM_BUFS", "2");
        modify_config("CXI_RX_EQ_SIZE", "1024");
    }

    void init() override
    {
        /* Each logs that it is below what 8 peers at their full window need. */
        scoped_log_handler wrap_warn(wrap_warns_logger);
        test_cxi_iface_sized::init();
    }
};

UCS_TEST_P(test_cxi_iface_too_small, too_small_sizes_are_used_with_a_warning) {
    uct_cxi_iface_t *iface = cxi_iface();

    EXPECT_EQ(2u, iface->am.num_bufs);
    EXPECT_EQ(2u, iface->tag.num_bufs);
    EXPECT_EQ(1024u, iface->rx_eq.num_events);
}

/**
 * Bigger receive buffers are ring geometry only: they must not change the
 * advertised AM size, nor the byte window (which may not be below it).
 */
class test_cxi_iface_big_buffers : public test_cxi_iface_sized {
protected:
    void configure() override
    {
        modify_config("CXI_FC_ACTIVE_SENDERS", "1");
        modify_config("CXI_AM_RX_BUF_SIZE", "2m");
    }
};

UCS_TEST_P(test_cxi_iface_big_buffers, buffer_size_is_not_message_size) {
    uct_cxi_iface_t *iface = cxi_iface();

    EXPECT_EQ(2u * 1024 * 1024, iface->am.buf_size);
    EXPECT_EQ(24576u, get_entity().iface_attr().cap.am.max_zcopy);
    EXPECT_EQ(1024u * 1024 / UCT_CXI_FC_UNIT,
              iface->fc.unit_window[UCT_CXI_FC_AM]);
}

#endif /* UCT_CXI_DISABLE_FC */

/**
 * UCP copies an unexpected eager tag message into a buffer sized for the
 * largest AM, so the advertised AM size must cover the eager tag size even when
 * TAG_EAGER_MAX is set above AM_MAX_ZCOPY.
 */
class test_cxi_iface_tag_eager_above_am : public test_cxi_iface_sized {
protected:
    void configure() override
    {
        modify_config("CXI_TAG_EAGER_MAX", "64k");
    }
};

UCS_TEST_P(test_cxi_iface_tag_eager_above_am, am_covers_tag_eager) {
    uct_cxi_iface_t *iface = cxi_iface();
    uct_iface_attr_t attr  = get_entity().iface_attr();

    EXPECT_EQ(64u * 1024, attr.cap.tag.eager.max_zcopy);
    EXPECT_EQ(64u * 1024, attr.cap.am.max_zcopy);
    EXPECT_EQ(64u * 1024, iface->am.max_msg);
}

/** Without flow control the buffers are the same as with it: the windows still
 * say what they are sized for, so a comparison of the two is of the credit
 * scheme alone. (With flow control compiled out the default is this
 * already.) */
class test_cxi_iface_no_fc : public test_cxi_iface_sized {
protected:
    void configure() override
    {
#ifndef UCT_CXI_DISABLE_FC
        modify_config("CXI_FC_ENABLE", "n");
#endif
    }
};

UCS_TEST_P(test_cxi_iface_no_fc, same_sizes_as_with_flow_control) {
    check_default_sizes();
}

/** LLRING_MODE=never and EQ_ACK_BATCH=1: doorbell for every send, every event
 *  acked at once, and the TX queue exactly as deep as the sends it admits. */
class test_cxi_iface_unbatched : public test_cxi_iface_sized {
protected:
    void configure() override
    {
        modify_config("CXI_LLRING_MODE", "never");
        modify_config("CXI_EQ_ACK_BATCH", "1");
    }
};

UCS_TEST_P(test_cxi_iface_unbatched, ring_and_ack) {
    uct_cxi_iface_t *iface = cxi_iface();

    EXPECT_EQ(0u, iface->tx.ll_limit);
    EXPECT_EQ(1u, iface->rx_eq.ack_batch);
    EXPECT_EQ(1u, iface->tx_eq.ack_batch);
    EXPECT_EQ(iface->tx_eq.num_events - UCT_CXI_TX_EQ_UNTRACKED -
                      UCT_CXI_TX_EQ_CTRL_SLOTS,
              iface->tx.max_inflight);
}

/** LLRING_MODE=always, and an ack batch above what the RX queue has spare
 *  slots for is clamped to them. */
class test_cxi_iface_ll_always : public test_cxi_iface_sized {
protected:
    void configure() override
    {
        modify_config("CXI_LLRING_MODE", "always");
        modify_config("CXI_EQ_ACK_BATCH", "100000");
    }
};

UCS_TEST_P(test_cxi_iface_ll_always, ring_and_clamped_ack) {
    uct_cxi_iface_t *iface = cxi_iface();

    EXPECT_EQ((unsigned)UINT_MAX, iface->tx.ll_limit);
    EXPECT_EQ((unsigned)UCT_CXI_EQ_SLACK, iface->rx_eq.ack_batch);
    EXPECT_EQ((unsigned)UCT_CXI_EQ_SLACK, iface->tx_eq.ack_batch);
}

_UCT_INSTANTIATE_TEST_CASE(test_cxi_iface, cxi)
_UCT_INSTANTIATE_TEST_CASE(test_cxi_iface_sized, cxi)
_UCT_INSTANTIATE_TEST_CASE(test_cxi_iface_unbatched, cxi)
_UCT_INSTANTIATE_TEST_CASE(test_cxi_iface_ll_always, cxi)
#ifndef UCT_CXI_DISABLE_FC
_UCT_INSTANTIATE_TEST_CASE(test_cxi_iface_16_senders, cxi)
_UCT_INSTANTIATE_TEST_CASE(test_cxi_iface_explicit, cxi)
_UCT_INSTANTIATE_TEST_CASE(test_cxi_iface_too_small, cxi)
_UCT_INSTANTIATE_TEST_CASE(test_cxi_iface_big_buffers, cxi)
#endif
_UCT_INSTANTIATE_TEST_CASE(test_cxi_iface_no_fc, cxi)
_UCT_INSTANTIATE_TEST_CASE(test_cxi_iface_tag_eager_above_am, cxi)
