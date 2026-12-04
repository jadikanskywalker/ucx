/**
 * Copyright (c) 2026. ALL RIGHTS RESERVED.
 * See file LICENSE for terms.
 *
 * CXI UCT Active Message unit tests — ep_am_short, ep_am_bcopy.
 *
 * Wire format recap
 * ─────────────────
 * am_short: data in OVERFLOW rx_buf = [uint64_t header (8 B)][payload bytes].
 *   The handler receives the full concatenated buffer (length = 8 + payload).
 *
 * am_bcopy: data in OVERFLOW rx_buf = raw output of pack_cb (no implicit hdr).
 *   The handler receives whatever the pack_cb wrote (length = packed bytes).
 *
 * Both am_short and am_bcopy generate C_EVENT_ACK on the sender (TX) and
 * C_EVENT_PUT on the receiver (RX/AM OVERFLOW LE).  We poll both ifaces until
 * the handler fires.
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "test_cxi_am.h"

#include <uct/cxi/base/cxi_am.h>
#include <uct/cxi/base/cxi_ep.h>
#include <uct/cxi/base/cxi_iface.h>
#include <uct/cxi/base/cxi_md.h>

#include <cassini_user_defs.h>
#include <cxi_prov_hw.h>

#include <cstring>
#include <unistd.h>
#include <vector>


/* -------------------------------------------------------------------------
 * Fixture
 * -------------------------------------------------------------------------
 */

class test_cxi_am : public test_cxi_am_base {
};


/* -------------------------------------------------------------------------
 * ep_am_short tests
 * -------------------------------------------------------------------------
 */

/**
 * Send a single am_short with a 64-byte payload.
 *
 * Wire data: [header(8B)][payload(64B)] = 72 bytes total.
 * Verify the handler receives the correct header and payload.
 */
UCS_TEST_P(test_cxi_am, am_short_single) {
    static const uint8_t AM_ID    = 1;
    static const uint64_t HEADER  = 0xDEADBEEF12345678ULL;
    static const size_t PAY_LEN   = 64;
    static const uint8_t PAY_FILL = 0xA0;

    uct_cxi_am_recv_ctx ctx = {false, {}};
    set_am_handler(AM_ID, &ctx);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    uint8_t payload[PAY_LEN];
    memset(payload, PAY_FILL, PAY_LEN);

    ASSERT_UCS_OK(uct_ep_am_short(ep, AM_ID, HEADER, payload, PAY_LEN));

    poll_am(ep, ctx);

    /* Verify total length: 8-byte header + payload */
    ASSERT_EQ(sizeof(uint64_t) + PAY_LEN, ctx.data.size());

    uint64_t recv_hdr = 0;
    memcpy(&recv_hdr, ctx.data.data(), sizeof(uint64_t));
    EXPECT_EQ(HEADER, recv_hdr) << "AM header mismatch";

    for (size_t i = 0; i < PAY_LEN; i++) {
        EXPECT_EQ(PAY_FILL, ctx.data[sizeof(uint64_t) + i])
                << "payload byte " << i << " mismatch";
    }
}

/**
 * Send am_short at the maximum payload size (184 B = C_MAX_IDC_PAYLOAD_UNR -
 * 8).
 * Verify that the transport accepts it and delivers all bytes correctly.
 */
UCS_TEST_P(test_cxi_am, am_short_max) {
    static const uint8_t AM_ID   = 2;
    static const uint64_t HEADER = 0xCAFEBABE00000001ULL;
    /* C_MAX_IDC_PAYLOAD_UNR = 192; minus 8-byte header = 184 */
    static const size_t PAY_LEN  = C_MAX_IDC_PAYLOAD_UNR - sizeof(uint64_t);

    uct_cxi_am_recv_ctx ctx = {false, {}};
    set_am_handler(AM_ID, &ctx);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    std::vector<uint8_t> payload(PAY_LEN);
    for (size_t i = 0; i < PAY_LEN; i++) {
        payload[i] = static_cast<uint8_t>(i & 0xff);
    }

    ASSERT_UCS_OK(uct_ep_am_short(ep, AM_ID, HEADER, payload.data(), PAY_LEN));

    poll_am(ep, ctx);

    ASSERT_EQ(sizeof(uint64_t) + PAY_LEN, ctx.data.size());

    uint64_t recv_hdr = 0;
    memcpy(&recv_hdr, ctx.data.data(), sizeof(uint64_t));
    EXPECT_EQ(HEADER, recv_hdr);
    EXPECT_EQ(0, memcmp(ctx.data.data() + sizeof(uint64_t), payload.data(),
                        PAY_LEN))
            << "max-payload content mismatch";
}

/**
 * Send multiple am_short messages back-to-back on the same EP.
 * Each uses a distinct AM ID, header, and payload pattern.
 * Verifies that the OVERFLOW buffer accumulates multiple messages correctly.
 */
UCS_TEST_P(test_cxi_am, am_short_multiple) {
    static const size_t N       = 4;
    static const size_t PAY_LEN = 32;

    /* One context per AM ID. */
    uct_cxi_am_recv_ctx ctx[N];
    for (size_t i = 0; i < N; i++) {
        ctx[i].fired = false;
        set_am_handler(static_cast<uint8_t>(i + 1), &ctx[i]);
    }

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    for (size_t i = 0; i < N; i++) {
        uint64_t hdr = static_cast<uint64_t>(0x1000 + i);
        uint8_t payload[PAY_LEN];
        memset(payload, static_cast<int>(0xB0 + i), PAY_LEN);

        ASSERT_UCS_OK(uct_ep_am_short(ep, static_cast<uint8_t>(i + 1), hdr,
                                      payload, PAY_LEN));
    }

    /* Poll until all handlers have fired. */
    ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(5.0);
    bool all_fired      = false;
    while (!all_fired && ucs_get_time() < deadline) {
        uct_iface_progress(sender().iface());
        uct_iface_progress(receiver().iface());
        all_fired = true;
        for (size_t i = 0; i < N; i++) {
            if (!ctx[i].fired) {
                all_fired = false;
                break;
            }
        }
    }
    ASSERT_TRUE(all_fired) << "Not all AM handlers fired within 5 s";

    for (size_t i = 0; i < N; i++) {
        ASSERT_EQ(sizeof(uint64_t) + PAY_LEN, ctx[i].data.size())
                << "handler " << i << " data size wrong";

        uint64_t recv_hdr = 0;
        memcpy(&recv_hdr, ctx[i].data.data(), sizeof(uint64_t));
        EXPECT_EQ(static_cast<uint64_t>(0x1000 + i), recv_hdr)
                << "handler " << i << " header mismatch";

        uint8_t expected_fill = static_cast<uint8_t>(0xB0 + i);
        for (size_t j = 0; j < PAY_LEN; j++) {
            EXPECT_EQ(expected_fill, ctx[i].data[sizeof(uint64_t) + j])
                    << "handler " << i << " payload byte " << j;
        }
    }
}


/* -------------------------------------------------------------------------
 * ep_am_bcopy tests
 * -------------------------------------------------------------------------
 */

/**
 * Send a single am_bcopy with a 512-byte payload.
 * The pack_cb writes a known pattern; the handler verifies it.
 */
UCS_TEST_P(test_cxi_am, am_bcopy_single) {
    static const uint8_t AM_ID    = 5;
    static const size_t PAY_LEN   = 512;
    static const uint8_t PAY_FILL = 0xC3;

    uct_cxi_am_recv_ctx ctx = {false, {}};
    set_am_handler(AM_ID, &ctx);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    /* Pack a known pattern into the desc buffer. */
    struct {
        uint8_t fill;
        size_t  len;
    } arg     = {PAY_FILL, PAY_LEN};
    auto pack = [](void *dst, void *a) -> size_t {
        auto *p = static_cast<decltype(arg)*>(a);
        memset(dst, p->fill, p->len);
        return p->len;
    };

    ssize_t ret = uct_ep_am_bcopy(ep, AM_ID, +pack, &arg, 0);
    ASSERT_EQ(static_cast<ssize_t>(PAY_LEN), ret);

    poll_am(ep, ctx);

    ASSERT_EQ(PAY_LEN, ctx.data.size());
    for (size_t i = 0; i < PAY_LEN; i++) {
        EXPECT_EQ(PAY_FILL, ctx.data[i]) << "bcopy byte " << i << " mismatch";
    }
}

/**
 * Send multiple am_bcopy messages with distinct per-message patterns.
 * Verifies that successive bcopy messages are independently delivered.
 */
UCS_TEST_P(test_cxi_am, am_bcopy_multiple) {
    static const size_t N       = 4;
    static const size_t PAY_LEN = 256;

    uct_cxi_am_recv_ctx ctx[N];
    for (size_t i = 0; i < N; i++) {
        ctx[i].fired = false;
        set_am_handler(static_cast<uint8_t>(10 + i), &ctx[i]);
    }

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    for (size_t i = 0; i < N; i++) {
        struct {
            uint8_t fill;
            size_t  len;
        } arg     = {static_cast<uint8_t>(0xD0 + i), PAY_LEN};
        auto pack = [](void *dst, void *a) -> size_t {
            auto *p = static_cast<decltype(arg)*>(a);
            memset(dst, p->fill, p->len);
            return p->len;
        };

        ssize_t ret = uct_ep_am_bcopy(ep, static_cast<uint8_t>(10 + i), +pack,
                                      &arg, 0);
        ASSERT_EQ(static_cast<ssize_t>(PAY_LEN), ret)
                << "bcopy " << i << " pack returned wrong length";
    }

    ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(5.0);
    bool all_fired      = false;
    while (!all_fired && ucs_get_time() < deadline) {
        uct_iface_progress(sender().iface());
        uct_iface_progress(receiver().iface());
        all_fired = true;
        for (size_t i = 0; i < N; i++) {
            if (!ctx[i].fired) {
                all_fired = false;
                break;
            }
        }
    }
    ASSERT_TRUE(all_fired) << "Not all bcopy AM handlers fired within 5 s";

    /* Drain sender C_EVENT_SEND completions so descs are returned to the pool
     * before fixture teardown (C_EVENT_SEND is the AM bcopy completion). */
    ucs_status_t flush_st;
    do {
        uct_iface_progress(sender().iface());
        flush_st = uct_ep_flush(ep, 0, NULL);
    } while (flush_st == UCS_INPROGRESS && ucs_get_time() < deadline);

    for (size_t i = 0; i < N; i++) {
        ASSERT_EQ(PAY_LEN, ctx[i].data.size())
                << "bcopy handler " << i << " wrong data size";
        uint8_t expected = static_cast<uint8_t>(0xD0 + i);
        for (size_t j = 0; j < PAY_LEN; j++) {
            EXPECT_EQ(expected, ctx[i].data[j])
                    << "bcopy handler " << i << " byte " << j;
        }
    }
}


/* -------------------------------------------------------------------------
 * ep_am_zcopy tests
 * -------------------------------------------------------------------------
 */

/**
 * Send a single am_zcopy with an 8-byte header + 4096-byte payload.
 * Header and payload are contiguous (same registered buffer) — tests
 * the fast path (single DMA from header pointer).
 */
UCS_TEST_P(test_cxi_am, am_zcopy_single) {
    static const uint8_t AM_ID    = 20;
    static const uint64_t HEADER  = 0xABCD1234DEAD5678ULL;
    static const size_t HDR_LEN   = sizeof(uint64_t);
    static const size_t PAY_LEN   = 4096;
    static const uint8_t PAY_FILL = 0xE7;

    uct_cxi_am_recv_ctx ctx = {false, {}};
    set_am_handler(AM_ID, &ctx);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    /* Contiguous: [header(8B)][payload(4096B)] in one registered buffer. */
    std::vector<uint8_t> buf(HDR_LEN + PAY_LEN);
    memcpy(buf.data(), &HEADER, HDR_LEN);
    memset(buf.data() + HDR_LEN, PAY_FILL, PAY_LEN);
    uct_mem_h memh = reg(sender(), buf.data(), buf.size());

    uct_iov_t iov;
    iov.buffer = buf.data() + HDR_LEN;
    iov.length = PAY_LEN;
    iov.memh   = memh;
    iov.stride = 0;
    iov.count  = 1;

    ucs_status_t st = uct_ep_am_zcopy(ep, AM_ID, buf.data(), HDR_LEN, &iov, 1,
                                      0, NULL);
    ASSERT_EQ(UCS_INPROGRESS, st);

    poll_am(ep, ctx);

    ASSERT_EQ(HDR_LEN + PAY_LEN, ctx.data.size());
    uint64_t recv_hdr = 0;
    memcpy(&recv_hdr, ctx.data.data(), HDR_LEN);
    EXPECT_EQ(HEADER, recv_hdr) << "zcopy header mismatch";
    for (size_t i = 0; i < PAY_LEN; i++) {
        EXPECT_EQ(PAY_FILL, ctx.data[HDR_LEN + i])
                << "zcopy byte " << i << " mismatch";
    }

    dereg(sender(), memh);
}

/**
 * Send multiple am_zcopy messages with 8-byte headers + distinct payloads.
 * Header and payload are contiguous per message (fast path).
 */
UCS_TEST_P(test_cxi_am, am_zcopy_multiple) {
    static const size_t N       = 4;
    static const size_t HDR_LEN = sizeof(uint64_t);
    static const size_t PAY_LEN = 1024;

    uct_cxi_am_recv_ctx ctx[N];
    for (size_t i = 0; i < N; i++) {
        ctx[i].fired = false;
        set_am_handler(static_cast<uint8_t>(21 + i), &ctx[i]);
    }

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    std::vector<uint8_t> bufs[N];
    uct_mem_h memhs[N];
    for (size_t i = 0; i < N; i++) {
        bufs[i].resize(HDR_LEN + PAY_LEN);
        uint64_t hdr = static_cast<uint64_t>(0x2000 + i);
        memcpy(bufs[i].data(), &hdr, HDR_LEN);
        memset(bufs[i].data() + HDR_LEN, static_cast<int>(0xF0 + i), PAY_LEN);
        memhs[i] = reg(sender(), bufs[i].data(), bufs[i].size());
    }

    for (size_t i = 0; i < N; i++) {
        uct_iov_t iov;
        iov.buffer = bufs[i].data() + HDR_LEN;
        iov.length = PAY_LEN;
        iov.memh   = memhs[i];
        iov.stride = 0;
        iov.count  = 1;

        ucs_status_t st = uct_ep_am_zcopy(ep, static_cast<uint8_t>(21 + i),
                                          bufs[i].data(), HDR_LEN, &iov, 1, 0,
                                          NULL);
        ASSERT_EQ(UCS_INPROGRESS, st) << "zcopy " << i << " failed";
    }

    ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(5.0);
    bool all_fired      = false;
    while (!all_fired && ucs_get_time() < deadline) {
        uct_iface_progress(sender().iface());
        uct_iface_progress(receiver().iface());
        all_fired = true;
        for (size_t i = 0; i < N; i++) {
            if (!ctx[i].fired) {
                all_fired = false;
                break;
            }
        }
    }
    ASSERT_TRUE(all_fired) << "Not all zcopy AM handlers fired within 5 s";

    /* Drain sender completions. */
    ucs_status_t flush_st;
    do {
        uct_iface_progress(sender().iface());
        flush_st = uct_ep_flush(ep, 0, NULL);
    } while (flush_st == UCS_INPROGRESS && ucs_get_time() < deadline);

    for (size_t i = 0; i < N; i++) {
        ASSERT_EQ(HDR_LEN + PAY_LEN, ctx[i].data.size())
                << "zcopy handler " << i << " wrong data size";
        uint64_t recv_hdr = 0;
        memcpy(&recv_hdr, ctx[i].data.data(), HDR_LEN);
        EXPECT_EQ(static_cast<uint64_t>(0x2000 + i), recv_hdr)
                << "zcopy handler " << i << " header mismatch";
        uint8_t expected = static_cast<uint8_t>(0xF0 + i);
        for (size_t j = 0; j < PAY_LEN; j++) {
            EXPECT_EQ(expected, ctx[i].data[HDR_LEN + j])
                    << "zcopy handler " << i << " byte " << j;
        }
        dereg(sender(), memhs[i]);
    }
}


/**
 * Send am_zcopy with a non-contiguous header (stack variable) and registered
 * IOV payload.  Exercises the header_data fallback path: header is packed into
 * cmd.header_data, UCT_CXI_AM_HDR_FLAG is set, and the receiver prepends
 * header_data before the payload in the ME buffer.
 */
UCS_TEST_P(test_cxi_am, am_zcopy_noncontiguous_header) {
    static const uint8_t AM_ID    = 25;
    static const size_t PAY_LEN   = 2048;
    static const uint8_t PAY_FILL = 0xBB;

    uct_cxi_am_recv_ctx ctx = {false, {}};
    set_am_handler(AM_ID, &ctx);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    /* Header on the stack — deliberately NOT in the registered IOV region. */
    uint64_t hdr = 0xFEEDFACE99887766ULL;

    /* Payload in a separate registered buffer. */
    std::vector<uint8_t> payload(PAY_LEN, PAY_FILL);
    uct_mem_h memh = reg(sender(), payload.data(), PAY_LEN);

    uct_iov_t iov;
    iov.buffer = payload.data();
    iov.length = PAY_LEN;
    iov.memh   = memh;
    iov.stride = 0;
    iov.count  = 1;

    ucs_status_t st = uct_ep_am_zcopy(ep, AM_ID, &hdr, sizeof(hdr), &iov, 1, 0,
                                      NULL);
    ASSERT_EQ(UCS_INPROGRESS, st);

    poll_am(ep, ctx);

    /* Handler should see [header(8B)][payload(2048B)]. */
    ASSERT_EQ(sizeof(uint64_t) + PAY_LEN, ctx.data.size());

    uint64_t recv_hdr = 0;
    memcpy(&recv_hdr, ctx.data.data(), sizeof(uint64_t));
    EXPECT_EQ(hdr, recv_hdr) << "non-contiguous zcopy header mismatch";

    for (size_t i = 0; i < PAY_LEN; i++) {
        EXPECT_EQ(PAY_FILL, ctx.data[sizeof(uint64_t) + i])
                << "non-contiguous zcopy byte " << i << " mismatch";
    }

    dereg(sender(), memh);
}


/**
 * Event routing across the TX and RX event queues.
 *
 * An am_bcopy produces an ACK for the sender's command (TX queue) and a PUT
 * on the receiver's AM portal (RX queue). Both ifaces are drained through
 * the raw queues, without uct_iface_progress() -- which polls both queues
 * and would hide a misrouted event -- to check that each event lands on the
 * queue it belongs to and none on the other.
 */
UCS_TEST_P(test_cxi_am, eq_split_routing) {
    static const uint8_t AM_ID = 6;
    static const size_t LEN    = 64;

    uct_cxi_iface_t *siface = ucs_derived_of(sender().iface(), uct_cxi_iface_t);
    uct_cxi_iface_t *riface = ucs_derived_of(receiver().iface(),
                                             uct_cxi_iface_t);

    ASSERT_NE(siface->tx_eq.evtq->eqn, siface->rx_eq.evtq->eqn)
            << "TX and RX must be distinct hardware queues";

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

#ifndef UCT_CXI_DISABLE_FC
    /* Connecting is a conversation: the receiver answers the connection
     * request, and the completion of that answer is a TX event on its side.
     * Let it be consumed, so that what is left on the queues is this test's. */
    ucs_time_t settle = ucs_get_time() + ucs_time_from_sec(0.2);
    while (ucs_get_time() < settle) {
        uct_iface_progress(sender().iface());
        uct_iface_progress(receiver().iface());
    }
#endif

    auto pack = [](void *dst, void*) -> size_t {
        memset(dst, 0x77, LEN);
        return LEN;
    };
    ASSERT_EQ(static_cast<ssize_t>(LEN),
              uct_ep_am_bcopy(ep, AM_ID, +pack, NULL, 0));

    /* The message must show up as a PUT on the receiver's RX queue. */
    bool got_put        = false;
    ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(2.0);
    while (!got_put && (ucs_get_time() < deadline)) {
        const union c_event *ev;
        while ((ev = cxi_eq_get_event(riface->rx_eq.evtq)) != NULL) {
            got_put |= (ev->hdr.event_type == C_EVENT_PUT);
        }
        cxi_eq_ack_events(riface->rx_eq.evtq);
    }
    EXPECT_TRUE(got_put) << "AM PUT never arrived on the receiver's RX queue";
    EXPECT_EQ(NULL, cxi_eq_get_event(riface->tx_eq.evtq))
            << "the receiver issued nothing, its TX queue must stay empty";

    /* The ACK must be on the sender's TX queue, never its RX queue. The PUT
     * having landed means the ACK is in flight; give it time to arrive. */
    usleep(100000);
    EXPECT_EQ(NULL, cxi_eq_get_event(siface->rx_eq.evtq))
            << "an initiator completion landed on the RX queue";

    /* The normal path must still complete the op from the TX queue. */
    flush_ep(sender(), ep);
}

/**
 * All 64 bits of an AM's match_bits reach the receiver.
 *
 * The AM list entry wildcards every match bit, and the transport itself only
 * uses bits 0-6 (am_id, header flag, announce flag). Bits 7-63 are meant to
 * carry other per-message information (flow control credits piggybacked on
 * ordinary AMs), which only works if they are delivered verbatim, so check it
 * with a distinct pattern in each byte. The message is sent as raw IDC and the
 * receiver's queue read directly, so no handler runs and nothing is
 * interpreted on the way.
 */
UCS_TEST_P(test_cxi_am, match_bits_high_bits_delivered) {
    static const uint64_t HIGH_PATTERN = 0xA5C3965A3CE1D2B4ULL & ~0x7fULL;
    static const uint64_t MATCH_BITS   = HIGH_PATTERN | 0x03 /* am_id */;

    uct_cxi_iface_t *siface = ucs_derived_of(sender().iface(), uct_cxi_iface_t);
    uct_cxi_iface_t *riface = ucs_derived_of(receiver().iface(),
                                             uct_cxi_iface_t);

    cxi_connect(sender(), 0, receiver());
    uct_cxi_ep_t *cep = ucs_derived_of(sender().ep(0), uct_cxi_ep_t);

    uint64_t payload = 0x1122334455667788ULL;
    {
        struct c_cstate_cmd cstate = {};
        cstate.event_send_disable  = 1;
        cstate.restricted          = 0;
        cstate.index_ext           = cep->dfa_am_idx_ext;
        ASSERT_EQ(0, cxi_cq_emit_c_state(siface->tx.cmdq, &cstate));
    }
    {
        struct c_idc_msg_hdr hdr = {};
        hdr.dfa                  = cep->dfa_am;
        hdr.match_bits           = MATCH_BITS;
        ASSERT_EQ(0, cxi_cq_emit_idc_msg(siface->tx.cmdq, &hdr, &payload,
                                         sizeof(payload)));
    }
    cxi_cq_ring(siface->tx.cmdq);

    bool got            = false;
    uint64_t received   = 0;
    ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(5.0);
    while (!got && (ucs_get_time() < deadline)) {
        const union c_event *ev;
        while ((ev = cxi_eq_get_event(riface->rx_eq.evtq)) != NULL) {
            if ((ev->hdr.event_type == C_EVENT_PUT) &&
                (ev->tgt_long.ptlte_index == riface->am.pte->ptn)) {
                received = ev->tgt_long.match_bits;
                got      = true;
            }
        }
        cxi_eq_ack_events(riface->rx_eq.evtq);
    }

    ASSERT_TRUE(got) << "AM never arrived";
    EXPECT_EQ(MATCH_BITS, received)
            << "match_bits altered in transit (bits 7-63 must survive)";
}

#ifndef UCT_CXI_DISABLE_FC

/**
 * An am_short is tracked until its ACK, like every other send.
 *
 * IDC shorts used to be fire-and-forget, so a dropped one was invisible and
 * flush did not cover them. They now complete on the TX queue: the ep and iface
 * count them as outstanding from the send until the ACK is processed, which
 * ep_flush waits for.
 */
UCS_TEST_P(test_cxi_am, am_short_tracked_until_ack) {
    static const uint8_t AM_ID = 7;

    uct_cxi_am_recv_ctx ctx = {false, {}};
    set_am_handler(AM_ID, &ctx);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep             = sender().ep(0);
    uct_cxi_ep_t *cep       = ucs_derived_of(ep, uct_cxi_ep_t);
    uct_cxi_iface_t *siface = ucs_derived_of(sender().iface(), uct_cxi_iface_t);

    uint8_t payload[16] = {};
    ASSERT_UCS_OK(uct_ep_am_short(ep, AM_ID, 0x1234, payload, sizeof(payload)));

    /* Nothing has been progressed yet: the ACK cannot have been handled. */
    EXPECT_EQ(1u, cep->outstanding);
    EXPECT_EQ(1u, siface->tx.outstanding);
    EXPECT_EQ(UCS_INPROGRESS, uct_ep_flush(ep, 0, NULL));

    flush_ep(sender(), ep);
    EXPECT_EQ(0u, cep->outstanding);
    EXPECT_EQ(0u, siface->tx.outstanding);

    poll_am(ep, ctx);
}

/**
 * An ep destroyed while sends are in flight, whose destroy does not wait for
 * them (see tx.ep_drain_sec), is not freed under them.
 *
 * A send's completion finds its ep through a pointer stored in the command,
 * so freeing the ep at uct_ep_destroy() would leave that completion a dangling
 * one. The ep is kept (flagged destroyed, remembered in the iface) and freed
 * by the last completion, which also forgets it. Nothing here can see the free
 * itself; it is the clean run (and a valgrind run, where available) that shows
 * the completion did not touch freed memory.
 */
UCS_TEST_P(test_cxi_am, ep_destroy_with_am_short_in_flight) {
    static const uint8_t AM_ID = 8;

    uct_cxi_am_recv_ctx ctx = {false, {}};
    set_am_handler(AM_ID, &ctx);

    cxi_connect(sender(), 0, receiver());
    uct_cxi_ep_t *cep       = ucs_derived_of(sender().ep(0), uct_cxi_ep_t);
    uct_cxi_iface_t *siface = ucs_derived_of(sender().iface(), uct_cxi_iface_t);

    uint8_t payload[16] = {};
    ASSERT_UCS_OK(uct_ep_am_short(sender().ep(0), AM_ID, 0x1234, payload,
                                  sizeof(payload)));
    ASSERT_EQ(1u, siface->tx.outstanding);

    siface->tx.ep_drain_sec = 0;
    sender().destroy_ep(0);
    EXPECT_EQ(1u, cep->destroyed) << "the ep must outlive its in-flight send";
    EXPECT_EQ(1u, kh_size(&siface->tx.zombie_eps))
            << "the iface must remember it, to free it if it closes first";

    ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(5.0);
    while ((siface->tx.outstanding > 0) && (ucs_get_time() < deadline)) {
        uct_iface_progress(sender().iface());
        uct_iface_progress(receiver().iface());
    }
    EXPECT_EQ(0u, siface->tx.outstanding);
    EXPECT_EQ(0u, kh_size(&siface->tx.zombie_eps))
            << "the last completion must have freed the ep";
}

#endif /* UCT_CXI_DISABLE_FC */


/* -------------------------------------------------------------------------
 * Receive ring wrap-around
 * -------------------------------------------------------------------------
 */

/**
 * A small receive ring (four 64 KiB buffers), so that a few thousand messages
 * of up to the maximum size go round it many times.
 */
class test_cxi_am_small_ring : public test_cxi_am {
protected:
    void init() override
    {
        modify_config("CXI_AM_RX_BUF_SIZE", "64k");
        modify_config("CXI_AM_RX_NUM_BUFS", "4");
        /* One sender at a time, and no more bytes outstanding than the ring
         * is meant to hold (the ring is sized from these with flow control
         * on or off). */
        modify_config("CXI_FC_ACTIVE_SENDERS", "1");
        modify_config("CXI_FC_BYTE_WINDOW", "64k");
        test_cxi_am::init();
    }
};

struct ring_wrap_rx_t {
    unsigned received[3];
    unsigned bad;
};

enum {
    RING_WRAP_SHORT,
    RING_WRAP_BCOPY,
    RING_WRAP_ZCOPY
};

static const size_t RING_WRAP_MAX = 8192;

/* Payload lengths are a function of the sequence number, so that the receiver
 * knows what to expect. */
static inline size_t ring_wrap_short_len(unsigned seq)
{
    return (seq * 13) % 177;
}

static inline size_t ring_wrap_bcopy_len(unsigned seq)
{
    return 1 + (seq * 977) % (RING_WRAP_MAX - sizeof(uint64_t) - 1);
}

static inline size_t ring_wrap_zcopy_len(unsigned seq)
{
    return 1 + (seq * 1531) % RING_WRAP_MAX;
}

static inline uint8_t ring_wrap_zcopy_byte(size_t k)
{
    return (uint8_t)(k * 7 + 3);
}

/* am_short and am_bcopy messages are [seq (8 bytes)][payload], payload byte k
 * being seq + k. */
static void ring_wrap_check_seq(ring_wrap_rx_t *rx, const void *data,
                                size_t length, size_t (*payload_len)(unsigned))
{
    const uint8_t *p = static_cast<const uint8_t*>(data);
    uint64_t seq     = 0;

    if (length < sizeof(seq)) {
        rx->bad++;
        return;
    }

    memcpy(&seq, p, sizeof(seq));
    if (length != sizeof(seq) + payload_len(seq)) {
        rx->bad++;
        return;
    }

    for (size_t k = 0; k < length - sizeof(seq); k++) {
        if (p[sizeof(seq) + k] != (uint8_t)(seq + k)) {
            rx->bad++;
            return;
        }
    }
}

static size_t (*const ring_wrap_short_len_fn)(unsigned) = ring_wrap_short_len;
static size_t (*const ring_wrap_bcopy_len_fn)(unsigned) = ring_wrap_bcopy_len;

static ucs_status_t
ring_wrap_short_handler(void *arg, void *data, size_t length, unsigned flags)
{
    ring_wrap_rx_t *rx = static_cast<ring_wrap_rx_t*>(arg);

    rx->received[RING_WRAP_SHORT]++;
    ring_wrap_check_seq(rx, data, length, ring_wrap_short_len_fn);
    return UCS_OK;
}

static ucs_status_t
ring_wrap_bcopy_handler(void *arg, void *data, size_t length, unsigned flags)
{
    ring_wrap_rx_t *rx = static_cast<ring_wrap_rx_t*>(arg);

    rx->received[RING_WRAP_BCOPY]++;
    ring_wrap_check_seq(rx, data, length, ring_wrap_bcopy_len_fn);
    return UCS_OK;
}

/* am_zcopy messages are payload only, byte k being a function of k. */
static ucs_status_t
ring_wrap_zcopy_handler(void *arg, void *data, size_t length, unsigned flags)
{
    ring_wrap_rx_t *rx = static_cast<ring_wrap_rx_t*>(arg);
    const uint8_t *p   = static_cast<const uint8_t*>(data);

    rx->received[RING_WRAP_ZCOPY]++;
    if ((length == 0) || (length > RING_WRAP_MAX)) {
        rx->bad++;
        return UCS_OK;
    }

    for (size_t k = 0; k < length; k++) {
        if (p[k] != ring_wrap_zcopy_byte(k)) {
            rx->bad++;
            return UCS_OK;
        }
    }
    return UCS_OK;
}

struct ring_wrap_pack_t {
    uint64_t seq;
    size_t   payload_len;
};

static size_t ring_wrap_pack(void *dest, void *arg)
{
    const ring_wrap_pack_t *a = static_cast<const ring_wrap_pack_t*>(arg);
    uint8_t *p                = static_cast<uint8_t*>(dest);

    memcpy(p, &a->seq, sizeof(a->seq));
    for (size_t k = 0; k < a->payload_len; k++) {
        p[sizeof(a->seq) + k] = (uint8_t)(a->seq + k);
    }
    return sizeof(a->seq) + a->payload_len;
}

/**
 * Send enough messages, of every kind and of sizes up to the maximum, to go
 * round the receive ring many times, and check that every one arrives intact.
 *
 * The NIC retires a buffer once less than a maximum-size message is left in
 * it, and the next goes into the following one. A buffer retired too late
 * would be left holding a message that does not fit: that one is lost (the
 * sender and the receiver both report the failure, which fails this test).
 */
UCS_TEST_P(test_cxi_am_small_ring, ring_wraps) {
    static const unsigned PER_KIND = 1000;
    ring_wrap_rx_t rx              = {{0, 0, 0}, 0};
    unsigned sent[3]               = {0, 0, 0};

    ASSERT_UCS_OK(uct_iface_set_am_handler(receiver().iface(), 1,
                                           ring_wrap_short_handler, &rx, 0));
    ASSERT_UCS_OK(uct_iface_set_am_handler(receiver().iface(), 2,
                                           ring_wrap_bcopy_handler, &rx, 0));
    ASSERT_UCS_OK(uct_iface_set_am_handler(receiver().iface(), 3,
                                           ring_wrap_zcopy_handler, &rx, 0));
    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    std::vector<uint8_t> zbuf(RING_WRAP_MAX);
    for (size_t k = 0; k < zbuf.size(); k++) {
        zbuf[k] = ring_wrap_zcopy_byte(k);
    }
    uct_mem_h memh = reg(sender(), zbuf.data(), zbuf.size());

    std::vector<uint8_t> shortbuf(256);
    ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(60.0);
    unsigned i;

    for (i = 0; (i < 3 * PER_KIND) && (ucs_get_time() < deadline);) {
        unsigned kind = i % 3;
        unsigned seq  = i / 3;
        ucs_status_t st;

        if (kind == RING_WRAP_SHORT) {
            size_t len = ring_wrap_short_len(seq);

            for (size_t k = 0; k < len; k++) {
                shortbuf[k] = (uint8_t)(seq + k);
            }
            st = uct_ep_am_short(ep, 1, seq, shortbuf.data(), len);
        } else if (kind == RING_WRAP_BCOPY) {
            ring_wrap_pack_t arg = {seq, ring_wrap_bcopy_len(seq)};
            ssize_t res = uct_ep_am_bcopy(ep, 2, ring_wrap_pack, &arg, 0);

            st = (res >= 0) ? UCS_OK : (ucs_status_t)res;
        } else {
            uct_iov_t iov = {zbuf.data(), ring_wrap_zcopy_len(seq), memh, 0, 1};

            st = uct_ep_am_zcopy(ep, 3, NULL, 0, &iov, 1, 0, NULL);
            if (st == UCS_INPROGRESS) {
                st = UCS_OK;
            }
        }

        if (st == UCS_OK) {
            sent[kind]++;
            i++;
        } else {
            ASSERT_EQ(UCS_ERR_NO_RESOURCE, st);
        }

        uct_iface_progress(sender().iface());
        uct_iface_progress(receiver().iface());
    }
    ASSERT_EQ(3 * PER_KIND, i) << "could not send everything in time";

    auto all_in      = [&]() {
        return (rx.received[RING_WRAP_SHORT] == sent[RING_WRAP_SHORT]) &&
                    (rx.received[RING_WRAP_BCOPY] == sent[RING_WRAP_BCOPY]) &&
                    (rx.received[RING_WRAP_ZCOPY] == sent[RING_WRAP_ZCOPY]);
    };
    ucs_time_t until = ucs_get_time() + ucs_time_from_sec(30.0);
    while (!all_in() && (ucs_get_time() < until)) {
        uct_iface_progress(sender().iface());
        uct_iface_progress(receiver().iface());
    }
    ASSERT_TRUE(all_in()) << "short " << rx.received[RING_WRAP_SHORT] << "/"
                          << sent[RING_WRAP_SHORT] << " bcopy "
                          << rx.received[RING_WRAP_BCOPY] << "/"
                          << sent[RING_WRAP_BCOPY] << " zcopy "
                          << rx.received[RING_WRAP_ZCOPY] << "/"
                          << sent[RING_WRAP_ZCOPY];
    EXPECT_EQ(0u, rx.bad) << "messages that arrived damaged";

    flush_ep(sender(), ep);
    dereg(sender(), memh);
}

/*
 * Put events fed to the iface by hand, over messages the test wrote into the
 * receive buffers itself, so that the order they are read in is chosen.
 */
class test_cxi_am_inorder : public test_cxi_am_base {
protected:
    static const uint8_t AM_ID = 6;

    void init() override
    {
        /* The made-up events have no sender to return credits to */
        modify_config("CXI_FC_ENABLE", "n");
        test_cxi_am_base::init();
    }

    static ucs_status_t
    record(void *arg, void *data, size_t length, unsigned flags)
    {
        const uint8_t *p = static_cast<const uint8_t*>(data);

        static_cast<std::vector<std::vector<uint8_t>>*>(arg)->emplace_back(
                p, p + length);
        return UCS_OK;
    }

    uct_cxi_iface_t *rx_iface()
    {
        return ucs_derived_of(receiver().iface(), uct_cxi_iface_t);
    }

    uint8_t *at(unsigned buf, size_t offset)
    {
        return rx_iface()->am.rx_base + buf * rx_iface()->am.buf_size + offset;
    }

    /* The Put of @a length bytes at @a offset of buffer @a buf, with
     * @a hdr_len bytes of @a hdr carried in the command */
    void put(unsigned buf, size_t offset, size_t length, uint64_t hdr = 0,
             unsigned hdr_len = 0)
    {
        uct_cxi_iface_t *iface = rx_iface();
        union c_event event;

        memset(&event, 0, sizeof(event));
        event.tgt_long.ptlte_index = iface->am.pte->ptn;
        event.tgt_long.buffer_id   = buf;
        event.tgt_long.return_code = C_RC_OK;
        event.tgt_long.start       = (uintptr_t)at(buf, offset) +
                                     iface->am.rx_mh.iova_offset;
        event.tgt_long.mlength     = length;
        event.tgt_long.rlength     = length;
        event.tgt_long.match_bits  = AM_ID;
        if (hdr_len > 0) {
            event.tgt_long.match_bits   |= UCT_CXI_AM_HDR_FLAG;
            event.tgt_long.header_data   = hdr;
            event.tgt_long.remote_offset = hdr_len;
        }

        uct_cxi_iface_test_am_put(iface, &event);
    }
};

UCS_TEST_P(test_cxi_am_inorder, early_events_wait_for_their_buffer) {
    const uint64_t hdr = 0x1122334455667788ull;
    std::vector<std::vector<uint8_t>> got;

    ASSERT_UCS_OK(uct_iface_set_am_handler(receiver().iface(), AM_ID, record,
                                           &got, 0));

    /* Buffer 0: three messages back to back. Buffer 1: one. */
    memset(at(0, 8), 0xa0, 100);
    memset(at(0, 108), 0xa1, 100);
    memset(at(0, 208), 0xa2, 100);
    memset(at(1, 8), 0xb0, 50);

    put(0, 208, 100);
    put(0, 108, 100, hdr, sizeof(hdr));
    EXPECT_EQ(0u, got.size()) << "delivered ahead of an earlier message";
    EXPECT_EQ(0xa0, *at(0, 107)) << "header written over a waiting message";

    /* Buffers do not wait for each other */
    put(1, 8, 50);
    ASSERT_EQ(1u, got.size());
    EXPECT_EQ(std::vector<uint8_t>(50, 0xb0), got[0]);

    put(0, 8, 100);
    ASSERT_EQ(4u, got.size());
    EXPECT_EQ(std::vector<uint8_t>(100, 0xa0), got[1]);
    ASSERT_EQ(sizeof(hdr) + 100, got[2].size());
    EXPECT_EQ(0, memcmp(got[2].data(), &hdr, sizeof(hdr)));
    EXPECT_EQ(0xa1, got[2].back());
    EXPECT_EQ(std::vector<uint8_t>(100, 0xa2), got[3]);
    EXPECT_EQ(2u, rx_iface()->am.num_early);
    EXPECT_EQ(308u, rx_iface()->am.next[0]);
}

/* A header with no payload takes no room in the buffer: it does not wait, and
 * nothing is written in front of where it points. */
UCS_TEST_P(test_cxi_am_inorder, header_only_leaves_the_buffer_alone) {
    const uint64_t hdr = 0x0102030405060708ull;
    std::vector<std::vector<uint8_t>> got;

    ASSERT_UCS_OK(uct_iface_set_am_handler(receiver().iface(), AM_ID, record,
                                           &got, 0));
    memset(at(0, 8), 0xa0, 100);

    put(0, 108, 0, hdr, sizeof(hdr));
    ASSERT_EQ(1u, got.size());
    ASSERT_EQ(sizeof(hdr), got[0].size());
    EXPECT_EQ(0, memcmp(got[0].data(), &hdr, sizeof(hdr)));
    EXPECT_EQ(0xa0, *at(0, 107));
    EXPECT_EQ(8u, rx_iface()->am.next[0]);
}

_UCT_INSTANTIATE_TEST_CASE(test_cxi_am_inorder, cxi)

/*
 * Large payload-only messages mixed with small ones whose header travels in the
 * command, which the receiver writes in front of the payload: nothing may be
 * damaged, whatever order the Put events come in.
 */
class test_cxi_am_order : public test_cxi_am_base {
protected:
    static const uint8_t LARGE_ID = 4;
    static const uint8_t SMALL_ID = 5;
    static const size_t SMALL_LEN = 8;
    static const uint64_t MAGIC   = 0xC0DEull << 48;

    struct rx_t {
        size_t   large_len;
        uint64_t large;
        uint64_t small;
        uint64_t large_bad;
        uint64_t small_bad;
    };

    static uint8_t byte_at(uint64_t seq, size_t k)
    {
        return (uint8_t)(seq * 31 + k * 7 + 3);
    }

    static ucs_status_t
    large_handler(void *arg, void *data, size_t length, unsigned flags)
    {
        rx_t *rx         = static_cast<rx_t*>(arg);
        const uint8_t *p = static_cast<const uint8_t*>(data);
        uint64_t seq;
        size_t k;

        rx->large++;
        if (length != rx->large_len) {
            rx->large_bad++;
            return UCS_OK;
        }

        memcpy(&seq, p, sizeof(seq));
        for (k = sizeof(seq); k < length; k++) {
            if (p[k] != byte_at(seq, k)) {
                rx->large_bad++;
                break;
            }
        }

        return UCS_OK;
    }

    static ucs_status_t
    small_handler(void *arg, void *data, size_t length, unsigned flags)
    {
        rx_t *rx         = static_cast<rx_t*>(arg);
        const uint8_t *p = static_cast<const uint8_t*>(data);
        uint64_t hdr;
        size_t k;

        rx->small++;
        if (length != sizeof(hdr) + SMALL_LEN) {
            rx->small_bad++;
            return UCS_OK;
        }

        memcpy(&hdr, p, sizeof(hdr));
        if ((hdr >> 48) != (MAGIC >> 48)) {
            rx->small_bad++;
            return UCS_OK;
        }

        for (k = 0; k < SMALL_LEN; k++) {
            if (p[sizeof(hdr) + k] != byte_at(0, k)) {
                rx->small_bad++;
                break;
            }
        }

        return UCS_OK;
    }

    void progress_all()
    {
        for (auto &e : m_entities) {
            uct_iface_progress(e->iface());
        }
    }

    /* Post, retrying while out of resources */
    template<typename Post> bool post(const Post &op)
    {
        ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(10.0);
        ucs_status_t status;

        while ((status = op()) == UCS_ERR_NO_RESOURCE) {
            if (ucs_get_time() > deadline) {
                return false;
            }
            progress_all();
        }

        EXPECT_TRUE((status == UCS_OK) || (status == UCS_INPROGRESS))
                << ucs_status_string(status);
        return !UCS_STATUS_IS_ERR(status);
    }

    /* Rounds of @a batch (large, small) pairs, from two ifaces or from one */
    void
    run(bool two_senders, size_t large_len, unsigned rounds, unsigned batch)
    {
        rx_t rx = {};

        rx.large_len = large_len;
        ASSERT_UCS_OK(uct_iface_set_am_handler(receiver().iface(), LARGE_ID,
                                               large_handler, &rx, 0));
        ASSERT_UCS_OK(uct_iface_set_am_handler(receiver().iface(), SMALL_ID,
                                               small_handler, &rx, 0));

        entity *other = &sender();
        if (two_senders) {
            m_entities.push_back(uct_test::create_entity(0));
            other = m_entities.back();
        }

        cxi_connect(sender(), 0, receiver());
        if (two_senders) {
            cxi_connect(*other, 0, receiver());
        }

        std::vector<uint8_t> large(large_len * batch);
        std::vector<uint8_t> small(SMALL_LEN);
        for (size_t k = 0; k < SMALL_LEN; k++) {
            small[k] = byte_at(0, k);
        }
        uct_mem_h large_memh = reg(sender(), large.data(), large.size());
        uct_mem_h small_memh = reg(*other, small.data(), small.size());

        uint64_t sent       = 0;
        ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(120.0);

        for (unsigned r = 0; (r < rounds) && (ucs_get_time() < deadline); r++) {
            for (unsigned i = 0; i < batch; i++, sent++) {
                uint8_t *buf = &large[i * large_len];

                memcpy(buf, &sent, sizeof(sent));
                for (size_t k = sizeof(sent); k < large_len; k++) {
                    buf[k] = byte_at(sent, k);
                }
            }

            uint64_t seq = sent - batch;
            for (unsigned i = 0; i < batch; i++, seq++) {
                uct_iov_t liov = {&large[i * large_len], large_len, large_memh,
                                  0, 1};
                uct_iov_t siov = {small.data(), SMALL_LEN, small_memh, 0, 1};
                uint64_t hdr   = MAGIC | seq;

                ASSERT_TRUE(post([&]() {
                    return uct_ep_am_zcopy(sender().ep(0), LARGE_ID, NULL, 0,
                                           &liov, 1, 0, NULL);
                }));
                ASSERT_TRUE(post([&]() {
                    return uct_ep_am_zcopy(other->ep(0), SMALL_ID, &hdr,
                                           sizeof(hdr), &siov, 1, 0, NULL);
                }));
            }

            /* The large buffers are reused: wait for delivery and ACKs */
            ucs_time_t until = ucs_get_time() + ucs_time_from_sec(10.0);
            while (((rx.large < sent) || (rx.small < sent)) &&
                   (ucs_get_time() < until)) {
                progress_all();
            }
            ASSERT_EQ(sent, rx.large);
            ASSERT_EQ(sent, rx.small);
            flush_ep(sender(), sender().ep(0));
            if (two_senders) {
                flush_ep(*other, other->ep(0));
            }
        }

        const uct_cxi_iface_t *iface = ucs_derived_of(receiver().iface(),
                                                      uct_cxi_iface_t);

        UCS_TEST_MESSAGE << "senders=" << (two_senders ? 2 : 1)
                         << " large=" << large_len << " pairs=" << sent
                         << " early_events=" << iface->am.num_early
                         << " large_bad=" << rx.large_bad
                         << " small_bad=" << rx.small_bad;

        EXPECT_EQ(0u, rx.large_bad) << "large messages damaged";
        EXPECT_EQ(0u, rx.small_bad) << "small messages damaged";

        dereg(sender(), large_memh);
        dereg(*other, small_memh);
    }
};

UCS_TEST_P(test_cxi_am_order, two_senders_24k) {
    run(true, 24000, 500, 16);
}

UCS_TEST_P(test_cxi_am_order, two_senders_8k) {
    run(true, 8192, 500, 16);
}

UCS_TEST_P(test_cxi_am_order, two_senders_1k) {
    run(true, 1024, 500, 16);
}

UCS_TEST_P(test_cxi_am_order, one_sender_24k) {
    run(false, 24000, 500, 16);
}

/* Control: one pair in flight at a time */
UCS_TEST_P(test_cxi_am_order, one_pair_at_a_time) {
    run(true, 24000, 500, 1);
}

_UCT_INSTANTIATE_TEST_CASE(test_cxi_am_order, cxi)
_UCT_INSTANTIATE_TEST_CASE(test_cxi_am, cxi)
_UCT_INSTANTIATE_TEST_CASE(test_cxi_am_small_ring, cxi)

/**
 * The RX event queue grows ahead of its fill level. A small queue (256 events)
 * is brought past EQ_GROW_THRESH_PCT by messages nobody has consumed yet, with
 * flow control off so that nothing holds the senders back, but not to the
 * point of losing events. Once progress reads the events the queue has to
 * switch to a buffer twice the size, and no event may be lost on the way.
 */
class test_cxi_am_rx_growth : public test_cxi_am_base {
public:
    static const uint8_t AM_ID = 3;

    void init() override
    {
        modify_config("CXI_FC_ENABLE", "n");
        modify_config("CXI_RX_EQ_SIZE", "256");
        modify_config("CXI_EQ_RESERVED_SLOTS", "8");
        /* The queue is smaller than what the (unused) windows would need. */
        scoped_log_handler wrap_warn(wrap_warns_logger);
        test_cxi_am_base::init();
    }

    static ucs_status_t
    count_handler(void *arg, void *data, size_t length, unsigned flags)
    {
        (*static_cast<unsigned*>(arg))++;
        return UCS_OK;
    }

    /** Send one message, progressing the sender while it has no room. */
    void send_one(uct_ep_h ep)
    {
        uint64_t payload = 0;
        ucs_status_t status;

        while ((status = uct_ep_am_short(ep, AM_ID, 0, &payload,
                                         sizeof(payload))) ==
               UCS_ERR_NO_RESOURCE) {
            uct_iface_progress(sender().iface());
        }
        ASSERT_UCS_OK(status);
    }
};

const uint8_t test_cxi_am_rx_growth::AM_ID;

UCS_TEST_P(test_cxi_am_rx_growth, queue_doubles_before_it_fills) {
    uct_cxi_iface_t *riface = ucs_derived_of(receiver().iface(),
                                             uct_cxi_iface_t);
    unsigned received       = 0;

    ASSERT_TRUE(riface->rx_eq.grow.enabled);
    const unsigned before = riface->rx_eq.num_events;
    ASSERT_EQ(256u, before);

    ASSERT_UCS_OK(uct_iface_set_am_handler(receiver().iface(), AM_ID,
                                           count_handler, &received, 0));
    sender().connect_to_iface(0, receiver());
    uct_ep_h ep = sender().ep(0);

    /* Past the threshold, short of the reserved slots. */
    const unsigned burst = before * 85 / 100;
    for (unsigned i = 0; i < burst; i++) {
        send_one(ep);
    }
    flush_ep(sender(), ep);
    ucs_time_t until = ucs_get_time() + ucs_time_from_msec(20);
    while (ucs_get_time() < until) {
        uct_iface_progress(sender().iface());
    }
    ASSERT_FALSE(cxi_eq_get_drops(riface->rx_eq.evtq))
            << "the queue overflowed before it was read";
    ASSERT_EQ(before, riface->rx_eq.num_events);

    /* Reading it starts the resize; the hardware switches buffers after some
     * more events. */
    unsigned extra      = 0;
    ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(5.0);
    while ((received < burst) && (ucs_get_time() < deadline)) {
        uct_iface_progress(receiver().iface());
        uct_iface_progress(sender().iface());
    }
    ASSERT_EQ(burst, received);
    while ((riface->rx_eq.num_events == before) && (extra < 256) &&
           (ucs_get_time() < deadline)) {
        send_one(ep);
        extra++;
        uct_iface_progress(receiver().iface());
        uct_iface_progress(sender().iface());
    }

    EXPECT_EQ(2 * before, riface->rx_eq.num_events)
            << "the queue did not grow (resizing "
            << riface->rx_eq.grow.resizing << ") after " << extra
            << " more messages";
    EXPECT_FALSE(riface->rx_eq.grow.resizing);
    EXPECT_FALSE(cxi_eq_get_drops(riface->rx_eq.evtq));

    deadline = ucs_get_time() + ucs_time_from_sec(5.0);
    while ((received < burst + extra) && (ucs_get_time() < deadline)) {
        uct_iface_progress(receiver().iface());
        uct_iface_progress(sender().iface());
    }
    EXPECT_EQ(burst + extra, received) << "messages were lost";
    flush_ep(sender(), ep);
}

_UCT_INSTANTIATE_TEST_CASE(test_cxi_am_rx_growth, cxi)
