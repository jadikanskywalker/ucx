/**
 * Copyright (c) 2026. ALL RIGHTS RESERVED.
 * See file LICENSE for terms.
 *
 * CXI UCT RMA unit tests — ep_put/get_{short,bcopy,zcopy}.
 *
 * All tests use two entity instances (sender at index 0, receiver at index 1)
 * on the same transport.  On single-node allocations both entities share one
 * physical NIC and traffic travels over the intra-NIC loopback path.
 *
 * ep_put_zcopy tests
 * ──────────────────
 * The sender registers src, the receiver registers dst.  The sender posts a
 * PUT targeting the receiver's dst via the receiver's rkey.  On C_EVENT_ACK
 * the NIC has committed the DMA write; src and dst are compared.
 *
 * ep_get_zcopy tests
 * ──────────────────
 * The receiver fills src with a known pattern and registers it.  The sender
 * registers dst (initially zero).  The sender posts a GET from the receiver's
 * src into the sender's dst.  On C_EVENT_REPLY the NIC has written remote data
 * into dst; dst is compared against the original pattern.
 */

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "test_cxi_rma.h"

#include <uct/cxi/base/cxi_iface.h>
#include <uct/cxi/base/cxi_md.h>

#include <sys/mman.h>


/* -------------------------------------------------------------------------
 * Fixture
 * -------------------------------------------------------------------------
 */

/**
 * test_cxi_rma — data-movement fixture.
 *
 * Inherits the two-entity setup and all memory helpers from test_cxi_rma_base.
 */
class test_cxi_rma : public test_cxi_rma_base {
};


/* -------------------------------------------------------------------------
 * ep_put_zcopy tests
 * -------------------------------------------------------------------------
 */

/**
 * Post a single ep_put_zcopy and verify the data arrives in the receiver's
 * buffer.
 *
 * src (sender side) is filled with 0xAB; dst (receiver side) starts zeroed.
 * After flush dst must equal src.
 */
UCS_TEST_P(test_cxi_rma, put_zcopy_single) {
    static const size_t SIZE = 4 * UCS_KBYTE;

    std::vector<uint8_t> src(SIZE, 0xAB);
    std::vector<uint8_t> dst(SIZE, 0x00);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    uct_mem_h src_memh = reg(sender(), src.data(), SIZE);
    uct_mem_h dst_memh = reg(receiver(), dst.data(), SIZE);

    ASSERT_NE(static_cast<uct_mem_h>(nullptr), src_memh);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), dst_memh);

    std::string rkey_buf = pack_rkey(receiver(), dst_memh, dst.data(), SIZE);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    uct_iov_t iov;
    iov.buffer = src.data();
    iov.length = SIZE;
    iov.memh   = src_memh;
    iov.stride = 0;
    iov.count  = 1;

    ucs_status_t status = uct_ep_put_zcopy(ep, &iov, 1,
                                           (uint64_t)(uintptr_t)dst.data(),
                                           rkey_bundle.rkey, NULL);
    ASSERT_EQ(UCS_INPROGRESS, (int)status)
            << "ep_put_zcopy must return UCS_INPROGRESS";

    flush_ep(sender(), ep);

    EXPECT_EQ(src, dst) << "PUT data mismatch";

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(sender(), src_memh);
    dereg(receiver(), dst_memh);
}

/**
 * Post a single ep_put_short (inline IDC) and verify the data arrives.
 *
 * A 64-byte payload (well within the 224 B IDC limit) is written inline
 * into the NIC command — no local mem_reg needed for the source.  The
 * trailing DMA fence ensures ep_flush waits for ordered completion.
 */
UCS_TEST_P(test_cxi_rma, put_short_single) {
    static const size_t SIZE = 64;

    std::vector<uint8_t> src(SIZE, 0x5A);
    std::vector<uint8_t> dst(SIZE, 0x00);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    /* Only the destination buffer needs registration (remote target). */
    uct_mem_h dst_memh = reg(receiver(), dst.data(), SIZE);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), dst_memh);

    std::string rkey_buf = pack_rkey(receiver(), dst_memh, dst.data(), SIZE);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    /* ep_put_short takes a plain pointer — no iov, no local memh. */
    ucs_status_t status = uct_ep_put_short(ep, src.data(), (unsigned)SIZE,
                                           (uint64_t)(uintptr_t)dst.data(),
                                           rkey_bundle.rkey);
    ASSERT_EQ(UCS_OK, (int)status) << "ep_put_short must return UCS_OK";

    /* Flush waits for the fence DMA ACK — guarantees remote visibility. */
    flush_ep(sender(), ep);

    EXPECT_EQ(src, dst) << "put_short data mismatch";

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(receiver(), dst_memh);
}

/**
 * Post a single ep_get_short and verify the remote data arrives in the
 * caller's buffer.
 *
 * src (receiver side) holds 0xC3 — this is the remote source.  The sender
 * calls ep_get_short; the implementation spins until C_EVENT_REPLY then
 * copies the scratch buffer into `dst`.
 *
 * Only the remote source needs registration; the local destination is the
 * iface scratch buffer (already registered at iface_open).
 */
UCS_TEST_P(test_cxi_rma, get_short_single) {
    static const size_t SIZE = 64;

    std::vector<uint8_t> src(SIZE, 0xC3); /* remote source — on receiver */
    std::vector<uint8_t> dst(SIZE,
                             0x00); /* local result  — filled by get_short */

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    /* Only the remote source needs registration. */
    uct_mem_h src_memh = reg(receiver(), src.data(), SIZE);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), src_memh);

    std::string rkey_buf = pack_rkey(receiver(), src_memh, src.data(), SIZE);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    /* ep_get_short blocks until C_EVENT_REPLY and copies into dst directly. */
    ucs_status_t status = uct_ep_get_short(ep, dst.data(), (unsigned)SIZE,
                                           (uint64_t)(uintptr_t)src.data(),
                                           rkey_bundle.rkey);
    ASSERT_EQ(UCS_OK, (int)status) << "ep_get_short must return UCS_OK";

    EXPECT_EQ(src, dst) << "get_short data mismatch";

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(receiver(), src_memh);
}

/**
 * Post N sequential ep_get_short calls from distinct regions of the
 * receiver's buffer and verify each result independently.
 *
 * Since get_short is synchronous (spins until complete), each call must
 * return the correct data before the next is issued.
 */
UCS_TEST_P(test_cxi_rma, get_short_multiple) {
    static const size_t STRIDE = 16;
    static const int N_OPS     = 8;
    static const size_t TOTAL  = (size_t)N_OPS * STRIDE;

    /* Each stride holds a distinct fill byte so mis-routing is detectable. */
    std::vector<uint8_t> src(TOTAL);
    for (int i = 0; i < N_OPS; ++i) {
        std::fill(src.begin() + (size_t)i * STRIDE,
                  src.begin() + (size_t)(i + 1) * STRIDE, (uint8_t)(0x10 + i));
    }

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    uct_mem_h src_memh = reg(receiver(), src.data(), TOTAL);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), src_memh);

    std::string rkey_buf = pack_rkey(receiver(), src_memh, src.data(), TOTAL);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    for (int i = 0; i < N_OPS; ++i) {
        std::vector<uint8_t> dst(STRIDE, 0x00);

        ucs_status_t status = uct_ep_get_short(
                ep, dst.data(), (unsigned)STRIDE,
                (uint64_t)(uintptr_t)(src.data() + (size_t)i * STRIDE),
                rkey_bundle.rkey);
        ASSERT_EQ(UCS_OK, (int)status) << "get_short op " << i;

        std::vector<uint8_t> expected(STRIDE, (uint8_t)(0x10 + i));
        EXPECT_EQ(expected, dst) << "get_short data mismatch at stride " << i;
    }

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(receiver(), src_memh);
}

/**
 * Post N back-to-back ep_put_zcopy operations targeting distinct 4 KB regions,
 * then flush and verify all regions were written correctly.
 */
UCS_TEST_P(test_cxi_rma, put_zcopy_multiple) {
    static const size_t STRIDE = 4 * UCS_KBYTE;
    static const int N_OPS     = 8;
    static const size_t TOTAL  = (size_t)N_OPS * STRIDE;

    std::vector<uint8_t> src(TOTAL, 0xCD);
    std::vector<uint8_t> dst(TOTAL, 0x00);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    uct_mem_h src_memh = reg(sender(), src.data(), TOTAL);
    uct_mem_h dst_memh = reg(receiver(), dst.data(), TOTAL);

    ASSERT_NE(static_cast<uct_mem_h>(nullptr), src_memh);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), dst_memh);

    std::string rkey_buf = pack_rkey(receiver(), dst_memh, dst.data(), TOTAL);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    for (int i = 0; i < N_OPS; ++i) {
        uct_iov_t iov;
        iov.buffer = src.data() + (size_t)i * STRIDE;
        iov.length = STRIDE;
        iov.memh   = src_memh;
        iov.stride = 0;
        iov.count  = 1;

        ucs_status_t status = uct_ep_put_zcopy(
                ep, &iov, 1,
                (uint64_t)(uintptr_t)(dst.data() + (size_t)i * STRIDE),
                rkey_bundle.rkey, NULL);
        ASSERT_EQ(UCS_INPROGRESS, (int)status) << "PUT op " << i;
    }

    flush_ep(sender(), ep);

    EXPECT_EQ(src, dst) << "PUT data mismatch in put_zcopy_multiple";

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(sender(), src_memh);
    dereg(receiver(), dst_memh);
}


/* -------------------------------------------------------------------------
 * ep_get_zcopy tests
 * -------------------------------------------------------------------------
 */

/**
 * Post a single ep_get_zcopy and verify the remote data arrives locally.
 *
 * src (receiver side) is filled with 0xEF and registered as the remote source.
 * dst (sender side) starts zeroed and is registered as the local sink.
 * The sender GETs from the receiver's src into the sender's dst.
 * After C_EVENT_REPLY dst must equal src.
 */
UCS_TEST_P(test_cxi_rma, get_zcopy_single) {
    static const size_t SIZE = 4 * UCS_KBYTE;

    std::vector<uint8_t> src(SIZE, 0xEF); /* remote source — on receiver side */
    std::vector<uint8_t> dst(SIZE, 0x00); /* local sink   — on sender side    */

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    /* Register src on the receiver's MD (remote) and dst on the sender's MD
     * (local). */
    uct_mem_h src_memh = reg(receiver(), src.data(), SIZE);
    uct_mem_h dst_memh = reg(sender(), dst.data(), SIZE);

    ASSERT_NE(static_cast<uct_mem_h>(nullptr), src_memh);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), dst_memh);

    /* Pack the rkey for the remote source buffer. */
    std::string rkey_buf = pack_rkey(receiver(), src_memh, src.data(), SIZE);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    /*
     * iov describes the LOCAL destination buffer (where the NIC will write).
     * remote_addr is the remote source VA.
     */
    uct_iov_t iov;
    iov.buffer = dst.data();
    iov.length = SIZE;
    iov.memh   = dst_memh;
    iov.stride = 0;
    iov.count  = 1;

    ucs_status_t status = uct_ep_get_zcopy(ep, &iov, 1,
                                           (uint64_t)(uintptr_t)src.data(),
                                           rkey_bundle.rkey, NULL);
    ASSERT_EQ(UCS_INPROGRESS, (int)status)
            << "ep_get_zcopy must return UCS_INPROGRESS";

    /* Poll until C_EVENT_REPLY arrives and the EP drains. */
    flush_ep(sender(), ep);

    EXPECT_EQ(src, dst) << "GET data mismatch";

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(receiver(), src_memh);
    dereg(sender(), dst_memh);
}

/**
 * Post N back-to-back ep_get_zcopy operations from distinct 4 KB regions of
 * the receiver's buffer, flush, and verify all local regions match.
 */
UCS_TEST_P(test_cxi_rma, get_zcopy_multiple) {
    static const size_t STRIDE = 4 * UCS_KBYTE;
    static const int N_OPS     = 8;
    static const size_t TOTAL  = (size_t)N_OPS * STRIDE;

    /* Each stride gets a distinct fill byte so mis-routing is detectable. */
    std::vector<uint8_t> src(TOTAL);
    std::vector<uint8_t> dst(TOTAL, 0x00);
    for (int i = 0; i < N_OPS; ++i) {
        std::fill(src.begin() + (size_t)i * STRIDE,
                  src.begin() + (size_t)(i + 1) * STRIDE, (uint8_t)(0x10 + i));
    }

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    uct_mem_h src_memh = reg(receiver(), src.data(), TOTAL);
    uct_mem_h dst_memh = reg(sender(), dst.data(), TOTAL);

    ASSERT_NE(static_cast<uct_mem_h>(nullptr), src_memh);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), dst_memh);

    std::string rkey_buf = pack_rkey(receiver(), src_memh, src.data(), TOTAL);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    for (int i = 0; i < N_OPS; ++i) {
        uct_iov_t iov;
        iov.buffer = dst.data() + (size_t)i * STRIDE;
        iov.length = STRIDE;
        iov.memh   = dst_memh;
        iov.stride = 0;
        iov.count  = 1;

        ucs_status_t status = uct_ep_get_zcopy(
                ep, &iov, 1,
                (uint64_t)(uintptr_t)(src.data() + (size_t)i * STRIDE),
                rkey_bundle.rkey, NULL);
        ASSERT_EQ(UCS_INPROGRESS, (int)status) << "GET op " << i;
    }

    flush_ep(sender(), ep);

    EXPECT_EQ(src, dst) << "GET data mismatch in get_zcopy_multiple";

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(receiver(), src_memh);
    dereg(sender(), dst_memh);
}


/* -------------------------------------------------------------------------
 * ep_put_bcopy tests
 * -------------------------------------------------------------------------
 */

/**
 * Post a single ep_put_bcopy and verify the data arrives in the receiver's
 * buffer.
 *
 * pack_cb fills the bounce buffer with 0x5A.  After flush the receiver's
 * dst must be all 0x5A (loopback: same physical NIC, pointer is accessible).
 */
UCS_TEST_P(test_cxi_rma, put_bcopy_single) {
    static const size_t SIZE = 128;

    std::vector<uint8_t> dst(SIZE, 0x00);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    uct_mem_h dst_memh = reg(receiver(), dst.data(), SIZE);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), dst_memh);

    std::string rkey_buf = pack_rkey(receiver(), dst_memh, dst.data(), SIZE);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    struct pack_arg {
        size_t  size;
        uint8_t fill;
    };
    pack_arg parg = {SIZE, 0x5A};

    /* Non-capturing lambda converts to C function pointer. */
    auto pack_fn = [](void *buf, void *arg) -> size_t {
        pack_arg *pa = static_cast<pack_arg*>(arg);
        memset(buf, pa->fill, pa->size);
        return pa->size;
    };

    ssize_t packed = uct_ep_put_bcopy(ep, pack_fn, &parg,
                                      (uint64_t)(uintptr_t)dst.data(),
                                      rkey_bundle.rkey);
    ASSERT_EQ((ssize_t)SIZE, packed) << "put_bcopy must return bytes packed";

    flush_ep(sender(), ep);

    std::vector<uint8_t> expected(SIZE, 0x5A);
    EXPECT_EQ(expected, dst) << "put_bcopy data mismatch";

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(receiver(), dst_memh);
}

/**
 * Post N back-to-back ep_put_bcopy operations, each targeting a distinct
 * 512-byte stride with a unique fill pattern, then flush and verify all.
 */
UCS_TEST_P(test_cxi_rma, put_bcopy_multiple) {
    static const size_t STRIDE = 512;
    static const int N_OPS     = 8;
    static const size_t TOTAL  = (size_t)N_OPS * STRIDE;

    std::vector<uint8_t> dst(TOTAL, 0x00);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    uct_mem_h dst_memh = reg(receiver(), dst.data(), TOTAL);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), dst_memh);

    std::string rkey_buf = pack_rkey(receiver(), dst_memh, dst.data(), TOTAL);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    struct pack_arg {
        size_t  size;
        uint8_t fill;
    };
    auto pack_fn = [](void *buf, void *arg) -> size_t {
        pack_arg *pa = static_cast<pack_arg*>(arg);
        memset(buf, pa->fill, pa->size);
        return pa->size;
    };

    /* Post all N ops before flushing. */
    for (int i = 0; i < N_OPS; ++i) {
        pack_arg parg  = {STRIDE, (uint8_t)(0x10 + i)};
        ssize_t packed = uct_ep_put_bcopy(
                ep, pack_fn, &parg,
                (uint64_t)(uintptr_t)(dst.data() + (size_t)i * STRIDE),
                rkey_bundle.rkey);
        ASSERT_EQ((ssize_t)STRIDE, packed) << "put_bcopy op " << i;
    }

    flush_ep(sender(), ep);

    for (int i = 0; i < N_OPS; ++i) {
        std::vector<uint8_t> expected(STRIDE, (uint8_t)(0x10 + i));
        std::vector<uint8_t> got(dst.begin() + (long)((size_t)i * STRIDE),
                                 dst.begin() +
                                         (long)((size_t)(i + 1) * STRIDE));
        EXPECT_EQ(expected, got) << "put_bcopy data mismatch at stride " << i;
    }

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(receiver(), dst_memh);
}


/* -------------------------------------------------------------------------
 * ep_get_bcopy tests
 * -------------------------------------------------------------------------
 */

/**
 * Post a single ep_get_bcopy and verify the remote data is delivered via
 * the unpack callback.
 *
 * src (receiver side) is filled with 0xC3 and registered.  The sender
 * issues a get_bcopy; the transport GETs into its bounce buffer, then calls
 * unpack_cb (which memcpy's to dst) on C_EVENT_REPLY.  After flush dst
 * must equal src.
 */
UCS_TEST_P(test_cxi_rma, get_bcopy_single) {
    static const size_t SIZE = 128;

    std::vector<uint8_t> src(SIZE, 0xC3); /* remote source — on receiver */
    std::vector<uint8_t> dst(SIZE,
                             0x00); /* local result  — filled by unpack_cb */

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    uct_mem_h src_memh = reg(receiver(), src.data(), SIZE);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), src_memh);

    std::string rkey_buf = pack_rkey(receiver(), src_memh, src.data(), SIZE);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    /* Non-capturing lambda: arg = local dst buffer pointer. */
    auto unpack_fn = [](void *arg, const void *src_buf, size_t len) {
        memcpy(arg, src_buf, len);
    };

    ucs_status_t status = uct_ep_get_bcopy(ep, unpack_fn, dst.data(), SIZE,
                                           (uint64_t)(uintptr_t)src.data(),
                                           rkey_bundle.rkey, NULL);
    ASSERT_EQ(UCS_INPROGRESS, (int)status)
            << "get_bcopy must return UCS_INPROGRESS";

    /* unpack_cb is called from iface_progress before ep->outstanding drops;
     * flush_ep polls until outstanding == 0, so dst is ready on return. */
    flush_ep(sender(), ep);

    EXPECT_EQ(src, dst) << "get_bcopy data mismatch";

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(receiver(), src_memh);
}

/**
 * Post N back-to-back ep_get_bcopy operations from distinct strides, each
 * with its own unpack destination, then flush and verify all.
 */
UCS_TEST_P(test_cxi_rma, get_bcopy_multiple) {
    static const size_t STRIDE = 64;
    static const int N_OPS     = 8;
    static const size_t TOTAL  = (size_t)N_OPS * STRIDE;

    std::vector<uint8_t> src(TOTAL);
    for (int i = 0; i < N_OPS; ++i) {
        std::fill(src.begin() + (size_t)i * STRIDE,
                  src.begin() + (size_t)(i + 1) * STRIDE, (uint8_t)(0x10 + i));
    }

    /* Flat destination buffer; each get_bcopy writes to its own stride. */
    std::vector<uint8_t> dst(TOTAL, 0x00);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    uct_mem_h src_memh = reg(receiver(), src.data(), TOTAL);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), src_memh);

    std::string rkey_buf = pack_rkey(receiver(), src_memh, src.data(), TOTAL);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    auto unpack_fn = [](void *arg, const void *src_buf, size_t len) {
        memcpy(arg, src_buf, len);
    };

    for (int i = 0; i < N_OPS; ++i) {
        ucs_status_t status = uct_ep_get_bcopy(
                ep, unpack_fn,
                dst.data() + (size_t)i * STRIDE, /* arg = per-op dst stride */
                STRIDE, (uint64_t)(uintptr_t)(src.data() + (size_t)i * STRIDE),
                rkey_bundle.rkey, NULL);
        ASSERT_EQ(UCS_INPROGRESS, (int)status) << "get_bcopy op " << i;
    }

    flush_ep(sender(), ep);

    EXPECT_EQ(src, dst) << "get_bcopy data mismatch in get_bcopy_multiple";

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(receiver(), src_memh);
}


/* -------------------------------------------------------------------------
 * Non-aligned buffer tests
 *
 * These tests exercise the iova_offset formula with buffers that are NOT
 * at the start of their registered page (offset +7 or +3 within a page).
 *
 * Rationale: cxil_map returns page-aligned .iova and .va fields.
 * iova_offset = cxi_md->iova - cxi_md->va (correct formula).
 * For a buffer at page_base + off:
 *   NIC_IOVA(buf) = iova_offset + buf_VA = page_IOVA + off  ← correct.
 * The old formula (- address instead of - va) would cancel the offset and
 * always resolve to page_IOVA, causing DMA to miss the buffer entirely.
 *
 * backing must be 2*PAGE_SIZE so we can always find a page-aligned address
 * within it regardless of how the allocator aligned the vector.
 * -------------------------------------------------------------------------
 */

/**
 * Returns a pointer `offset` bytes past the first page-aligned address
 * found within `backing`.  `backing` must be >= 2 * page_size bytes.
 */
static uint8_t *nonaligned_ptr(std::vector<uint8_t> &backing, size_t offset)
{
    const size_t pgsz       = ucs_get_page_size();
    const uintptr_t base    = (uintptr_t)backing.data();
    const uintptr_t aligned = (base + pgsz - 1) & ~(pgsz - 1);
    return reinterpret_cast<uint8_t*>(aligned) + offset;
}

static const size_t NONALIGNED_SIZE    = 64;
static const size_t NONALIGNED_OFFSET  = 7; /* remote buffer at page + 7 */
static const size_t NONALIGNED_OFFSET2 = 3; /* local  buffer at page + 3 */

/**
 * ep_put_short with a non-page-aligned REMOTE target.
 *
 * Tests the remote_offset formula: rkey->iova + remote_addr.
 * With the correct iova_offset, the NIC writes to page+7, not page+0.
 */
UCS_TEST_P(test_cxi_rma, put_short_remote_nonaligned) {
    const size_t pgsz = ucs_get_page_size();
    std::vector<uint8_t> backing(2 * pgsz, 0x00);
    uint8_t *dst = nonaligned_ptr(backing, NONALIGNED_OFFSET);

    std::vector<uint8_t> src(NONALIGNED_SIZE, 0xD0);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    uct_mem_h dst_memh = reg(receiver(), dst, NONALIGNED_SIZE);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), dst_memh);

    std::string rkey_buf = pack_rkey(receiver(), dst_memh, dst,
                                     NONALIGNED_SIZE);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    ucs_status_t status = uct_ep_put_short(ep, src.data(),
                                           (unsigned)NONALIGNED_SIZE,
                                           (uint64_t)(uintptr_t)dst,
                                           rkey_bundle.rkey);
    ASSERT_EQ(UCS_OK, (int)status);
    flush_ep(sender(), ep);

    std::vector<uint8_t> expected(NONALIGNED_SIZE, 0xD0);
    std::vector<uint8_t> got(dst, dst + NONALIGNED_SIZE);
    EXPECT_EQ(expected, got) << "put_short remote non-aligned data mismatch";

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(receiver(), dst_memh);
}

/**
 * ep_put_zcopy with non-page-aligned local source (page+7) and
 * non-page-aligned remote destination (page+3).
 *
 * Tests both cmd.local_addr and remote_offset with the corrected formula.
 */
UCS_TEST_P(test_cxi_rma, put_zcopy_nonaligned) {
    const size_t pgsz = ucs_get_page_size();
    std::vector<uint8_t> src_backing(2 * pgsz, 0x00);
    std::vector<uint8_t> dst_backing(2 * pgsz, 0x00);
    uint8_t *src = nonaligned_ptr(src_backing, NONALIGNED_OFFSET);
    uint8_t *dst = nonaligned_ptr(dst_backing, NONALIGNED_OFFSET2);

    std::fill(src, src + NONALIGNED_SIZE, (uint8_t)0xD1);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    uct_mem_h src_memh = reg(sender(), src, NONALIGNED_SIZE);
    uct_mem_h dst_memh = reg(receiver(), dst, NONALIGNED_SIZE);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), src_memh);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), dst_memh);

    std::string rkey_buf = pack_rkey(receiver(), dst_memh, dst,
                                     NONALIGNED_SIZE);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    uct_iov_t iov;
    iov.buffer = src;
    iov.length = NONALIGNED_SIZE;
    iov.memh   = src_memh;
    iov.stride = 0;
    iov.count  = 1;

    ucs_status_t status = uct_ep_put_zcopy(ep, &iov, 1,
                                           (uint64_t)(uintptr_t)dst,
                                           rkey_bundle.rkey, NULL);
    ASSERT_EQ(UCS_INPROGRESS, (int)status);
    flush_ep(sender(), ep);

    std::vector<uint8_t> expected(NONALIGNED_SIZE, 0xD1);
    std::vector<uint8_t> got(dst, dst + NONALIGNED_SIZE);
    EXPECT_EQ(expected, got) << "put_zcopy non-aligned data mismatch";

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(sender(), src_memh);
    dereg(receiver(), dst_memh);
}

/**
 * ep_get_zcopy with non-page-aligned remote source (page+7) and
 * non-page-aligned local destination (page+3).
 *
 * Tests both remote_offset and cmd.local_addr with the corrected formula.
 */
UCS_TEST_P(test_cxi_rma, get_zcopy_nonaligned) {
    const size_t pgsz = ucs_get_page_size();
    std::vector<uint8_t> src_backing(2 * pgsz, 0x00);
    std::vector<uint8_t> dst_backing(2 * pgsz, 0x00);
    uint8_t *src = nonaligned_ptr(src_backing, NONALIGNED_OFFSET);
    uint8_t *dst = nonaligned_ptr(dst_backing, NONALIGNED_OFFSET2);

    std::fill(src, src + NONALIGNED_SIZE, (uint8_t)0xD2);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    uct_mem_h src_memh = reg(receiver(), src, NONALIGNED_SIZE);
    uct_mem_h dst_memh = reg(sender(), dst, NONALIGNED_SIZE);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), src_memh);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), dst_memh);

    std::string rkey_buf = pack_rkey(receiver(), src_memh, src,
                                     NONALIGNED_SIZE);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    uct_iov_t iov;
    iov.buffer = dst;
    iov.length = NONALIGNED_SIZE;
    iov.memh   = dst_memh;
    iov.stride = 0;
    iov.count  = 1;

    ucs_status_t status = uct_ep_get_zcopy(ep, &iov, 1,
                                           (uint64_t)(uintptr_t)src,
                                           rkey_bundle.rkey, NULL);
    ASSERT_EQ(UCS_INPROGRESS, (int)status);
    flush_ep(sender(), ep);

    std::vector<uint8_t> expected(NONALIGNED_SIZE, 0xD2);
    std::vector<uint8_t> got(dst, dst + NONALIGNED_SIZE);
    EXPECT_EQ(expected, got) << "get_zcopy non-aligned data mismatch";

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(receiver(), src_memh);
    dereg(sender(), dst_memh);
}

/**
 * ep_get_short with a non-page-aligned REMOTE source (page+7).
 *
 * Tests the remote_offset formula for short GETs.
 * The local scratch buffer (get_short_buf) is always page-aligned.
 */
UCS_TEST_P(test_cxi_rma, get_short_remote_nonaligned) {
    const size_t pgsz = ucs_get_page_size();
    std::vector<uint8_t> src_backing(2 * pgsz, 0x00);
    uint8_t *src = nonaligned_ptr(src_backing, NONALIGNED_OFFSET);

    std::fill(src, src + NONALIGNED_SIZE, (uint8_t)0xD3);

    std::vector<uint8_t> dst(NONALIGNED_SIZE, 0x00);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    uct_mem_h src_memh = reg(receiver(), src, NONALIGNED_SIZE);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), src_memh);

    std::string rkey_buf = pack_rkey(receiver(), src_memh, src,
                                     NONALIGNED_SIZE);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    ucs_status_t status = uct_ep_get_short(ep, dst.data(),
                                           (unsigned)NONALIGNED_SIZE,
                                           (uint64_t)(uintptr_t)src,
                                           rkey_bundle.rkey);
    ASSERT_EQ(UCS_OK, (int)status);

    std::vector<uint8_t> expected(NONALIGNED_SIZE, 0xD3);
    EXPECT_EQ(expected, dst) << "get_short remote non-aligned data mismatch";

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(receiver(), src_memh);
}


/**
 * iface->tx.max_inflight caps the sends outstanding on the TX event queue.
 *
 * Every counted send yields one TX event, so once as many are in flight as
 * the cap allows, further sends must be held back with UCS_ERR_NO_RESOURCE
 * (feeding the usual pending-retry path) until completions free a slot. The
 * cap is shrunk directly to a tiny value so the test is deterministic; with
 * the default configuration the op/bcopy pools run out long before it.
 */
UCS_TEST_P(test_cxi_rma, tx_inflight_cap_holds_back_sends) {
    static const size_t SIZE  = 64;
    static const unsigned CAP = 4;

    uct_cxi_iface_t *siface = ucs_derived_of(sender().iface(), uct_cxi_iface_t);
    siface->tx.max_inflight = CAP;

    std::vector<uint8_t> dst(SIZE, 0x00);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    uct_mem_h dst_memh = reg(receiver(), dst.data(), SIZE);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), dst_memh);

    std::string rkey_buf = pack_rkey(receiver(), dst_memh, dst.data(), SIZE);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    auto pack_fn = [](void *buf, void *arg) -> size_t {
        memset(buf, 0x5A, SIZE);
        return SIZE;
    };
    auto send    = [&]() {
        return uct_ep_put_bcopy(ep, pack_fn, NULL,
                                   (uint64_t)(uintptr_t)dst.data(),
                                   rkey_bundle.rkey);
    };

    /* No progress in between, so nothing completes: exactly CAP get in. */
    unsigned accepted = 0;
    ssize_t ret;
    while ((ret = send()) == static_cast<ssize_t>(SIZE)) {
        accepted++;
        ASSERT_LE(accepted, 10 * CAP) << "the cap never held sends back";
    }
    EXPECT_EQ(static_cast<ssize_t>(UCS_ERR_NO_RESOURCE), ret);
    EXPECT_EQ(CAP, accepted);

    /* Completions free the slots again. */
    flush_ep(sender(), ep);
    EXPECT_EQ(0u, siface->tx.outstanding);
    EXPECT_EQ(static_cast<ssize_t>(SIZE), send());

    flush_ep(sender(), ep);
    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(receiver(), dst_memh);
}

/**
 * A huge-page registration is handed another LAC. Once the registration is
 * back the iface has a PTE for that LAC, and a put and a get through the rkey
 * reach the memory by way of it.
 */
UCS_TEST_P(test_cxi_rma, put_get_on_huge_page_lac) {
    static const size_t HUGE = 2 * UCS_MBYTE;
    static const size_t SIZE = 64;

    void *huge = mmap(NULL, HUGE, PROT_READ | PROT_WRITE,
                      MAP_PRIVATE | MAP_ANONYMOUS | MAP_HUGETLB, -1, 0);
    if (huge == MAP_FAILED) {
        UCS_TEST_SKIP_R("no huge pages");
    }
    memset(huge, 0, HUGE);

    cxi_connect(sender(), 0, receiver());
    uct_ep_h ep = sender().ep(0);

    uct_mem_h dst_memh = reg(receiver(), huge, HUGE);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), dst_memh);

    const unsigned lac =
            reinterpret_cast<uct_cxi_mem_handle_t*>(dst_memh)->cxi_md->lac;
    uct_cxi_md_t *md        = ucs_derived_of(receiver().md(), uct_cxi_md_t);
    uct_cxi_iface_t *riface = ucs_derived_of(receiver().iface(),
                                             uct_cxi_iface_t);
    if (lac == 0) {
        dereg(receiver(), dst_memh);
        munmap(huge, HUGE);
        UCS_TEST_SKIP_R("huge-page registration stayed on LAC 0");
    }

    UCS_TEST_MESSAGE << "huge-page registration on lac " << lac;
    EXPECT_TRUE(md->lac_mask & UCS_BIT(lac));
    EXPECT_NE(static_cast<struct cxil_pte*>(nullptr), riface->rma.pte[lac]);

    std::vector<uint8_t> src(SIZE, 0x6D);
    std::vector<uint8_t> back(SIZE, 0x00);
    uct_mem_h src_memh = reg(sender(), src.data(), SIZE);

    std::string rkey_buf = pack_rkey(receiver(), dst_memh, huge, HUGE);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    uct_iov_t iov;
    iov.buffer = src.data();
    iov.length = SIZE;
    iov.memh   = src_memh;
    iov.stride = 0;
    iov.count  = 1;

    uint64_t remote     = (uint64_t)(uintptr_t)huge + 4096;
    ucs_status_t status = uct_ep_put_zcopy(ep, &iov, 1, remote,
                                           rkey_bundle.rkey, NULL);
    ASSERT_EQ(UCS_INPROGRESS, (int)status);
    flush_ep(sender(), ep);
    EXPECT_EQ(0, memcmp(src.data(), (char*)huge + 4096, SIZE))
            << "PUT through the LAC " << lac << " PTE missed the memory";

    ASSERT_UCS_OK(uct_ep_get_short(ep, back.data(), (unsigned)SIZE, remote,
                                   rkey_bundle.rkey));
    EXPECT_EQ(src, back) << "GET through the LAC " << lac << " PTE";

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(sender(), src_memh);
    dereg(receiver(), dst_memh);
    munmap(huge, HUGE);
}

/**
 * An iface that opens after a registration took a new LAC has the PTE for it
 * from the start: a put through that LAC to the second iface of the md lands.
 * (Each test entity has an md of its own, so the second iface is opened on the
 * receiver's md directly.)
 */
UCS_TEST_P(test_cxi_rma, iface_joining_after_new_lac) {
    static const size_t HUGE = 2 * UCS_MBYTE;
    static const size_t SIZE = 64;

    void *huge = mmap(NULL, HUGE, PROT_READ | PROT_WRITE,
                      MAP_PRIVATE | MAP_ANONYMOUS | MAP_HUGETLB, -1, 0);
    if (huge == MAP_FAILED) {
        UCS_TEST_SKIP_R("no huge pages");
    }
    memset(huge, 0, HUGE);

    uct_mem_h dst_memh = reg(receiver(), huge, HUGE);
    ASSERT_NE(static_cast<uct_mem_h>(nullptr), dst_memh);

    const unsigned lac =
            reinterpret_cast<uct_cxi_mem_handle_t*>(dst_memh)->cxi_md->lac;
    if (lac == 0) {
        dereg(receiver(), dst_memh);
        munmap(huge, HUGE);
        UCS_TEST_SKIP_R("huge-page registration stayed on LAC 0");
    }
    UCS_TEST_MESSAGE << "huge-page registration on lac " << lac;

    uct_iface_h iface2;
    ASSERT_UCS_OK(uct_iface_open(receiver().md(), receiver().worker(),
                                 &receiver().iface_params(), m_iface_config,
                                 &iface2));
    uct_cxi_iface_t *cxi2 = ucs_derived_of(iface2, uct_cxi_iface_t);
    uct_cxi_iface_t *cxi1 = ucs_derived_of(receiver().iface(), uct_cxi_iface_t);
    ASSERT_NE(static_cast<struct cxil_pte*>(nullptr), cxi2->rma.pte[lac])
            << "the iface that joined has no PTE for the LAC";
    EXPECT_NE(cxi1->rma.pte[lac]->ptn, cxi2->rma.pte[lac]->ptn);

    uct_iface_attr_t attr;
    ASSERT_UCS_OK(uct_iface_query(iface2, &attr));
    std::vector<uint8_t> dev_addr(attr.device_addr_len);
    std::vector<uint8_t> iface_addr(attr.iface_addr_len);
    ASSERT_UCS_OK(uct_iface_get_device_address(
            iface2, reinterpret_cast<uct_device_addr_t*>(dev_addr.data())));
    ASSERT_UCS_OK(uct_iface_get_address(
            iface2, reinterpret_cast<uct_iface_addr_t*>(iface_addr.data())));

    uct_ep_params_t ep_params;
    ep_params.field_mask = UCT_EP_PARAM_FIELD_IFACE |
                           UCT_EP_PARAM_FIELD_DEV_ADDR |
                           UCT_EP_PARAM_FIELD_IFACE_ADDR;
    ep_params.iface      = sender().iface();
    ep_params.dev_addr = reinterpret_cast<uct_device_addr_t*>(dev_addr.data());
    ep_params.iface_addr = reinterpret_cast<uct_iface_addr_t*>(
            iface_addr.data());
    uct_ep_h ep;
    ASSERT_UCS_OK(uct_ep_create(&ep_params, &ep));

    std::vector<uint8_t> src(SIZE, 0x5B);
    uct_mem_h src_memh   = reg(sender(), src.data(), SIZE);
    std::string rkey_buf = pack_rkey(receiver(), dst_memh, huge, HUGE);
    uct_rkey_bundle_t rkey_bundle;
    ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey_buf.data(),
                                  &rkey_bundle));

    uct_iov_t iov;
    iov.buffer = src.data();
    iov.length = SIZE;
    iov.memh   = src_memh;
    iov.stride = 0;
    iov.count  = 1;

    ucs_status_t status = uct_ep_put_zcopy(ep, &iov, 1,
                                           (uint64_t)(uintptr_t)huge + 4096,
                                           rkey_bundle.rkey, NULL);
    ASSERT_EQ(UCS_INPROGRESS, (int)status);

    /* The put needs no help from the target; its handshake does. */
    ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(5.0);
    do {
        uct_iface_progress(sender().iface());
        uct_iface_progress(iface2);
        status = uct_ep_flush(ep, 0, NULL);
    } while ((status == UCS_INPROGRESS) && (ucs_get_time() < deadline));
    ASSERT_EQ(UCS_OK, status) << "ep_flush timed out after 5 s";

    EXPECT_EQ(0, memcmp(src.data(), (char*)huge + 4096, SIZE))
            << "PUT to the iface that joined after LAC " << lac << " missed";

    uct_rkey_release(GetParam()->component, &rkey_bundle);
    dereg(sender(), src_memh);
    uct_ep_destroy(ep);
    uct_iface_close(iface2);
    dereg(receiver(), dst_memh);
    munmap(huge, HUGE);
}

_UCT_INSTANTIATE_TEST_CASE(test_cxi_rma, cxi)


/* -------------------------------------------------------------------------
 * ep_put_short posts of a burst share a doorbell
 * -------------------------------------------------------------------------
 */

class test_cxi_put_short : public test_cxi_rma_base {
protected:
    virtual const char *batching() const { return "yes"; }

    void init() override
    {
        modify_config("CXI_ENABLE_RING_BATCHING", batching());
        test_cxi_rma_base::init();
    }

    uct_cxi_iface_t *cxi_iface()
    {
        return ucs_derived_of(sender().iface(), uct_cxi_iface_t);
    }

    /* Wait for the iface to have no send in flight */
    void wait_idle()
    {
        ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(5.0);

        while ((cxi_iface()->tx.outstanding != 0) &&
               (ucs_get_time() < deadline)) {
            progress();
        }
        ASSERT_EQ(0u, cxi_iface()->tx.outstanding);
    }

    /* \a n puts of 8 bytes to distinct words of the target, through the
     * pending queue when the TX window is full; the data must all arrive */
    void burst(unsigned n)
    {
        std::vector<uint64_t> dst(n, 0);

        cxi_connect(sender(), 0, receiver());
        uct_ep_h ep      = sender().ep(0);
        uct_mem_h memh   = reg(receiver(), dst.data(), n * sizeof(uint64_t));
        std::string rkey = pack_rkey(receiver(), memh, dst.data(),
                                     n * sizeof(uint64_t));
        uct_rkey_bundle_t bundle;
        ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey.data(),
                                      &bundle));

        for (unsigned i = 0; i < n; i++) {
            uint64_t v = i + 1;
            ucs_status_t st;
            do {
                st = uct_ep_put_short(ep, &v, sizeof(v),
                                      (uint64_t)(uintptr_t)&dst[i],
                                      bundle.rkey);
                if (st == UCS_ERR_NO_RESOURCE) {
                    progress();
                }
            } while (st == UCS_ERR_NO_RESOURCE);
            ASSERT_UCS_OK(st);
        }
        flush_ep(sender(), ep);

        for (unsigned i = 0; i < n; i++) {
            ASSERT_EQ((uint64_t)(i + 1), dst[i]) << "word " << i;
        }

        uct_rkey_release(GetParam()->component, &bundle);
        dereg(receiver(), memh);
    }

    /* \a n puts, checking after each one how many are still unrung, as
     * \a expected_unrung(i) says; progress rings what is left */
    template<typename F>
    void rings(unsigned n, F expected_unrung)
    {
        std::vector<uint64_t> dst(n, 0);

        cxi_connect(sender(), 0, receiver());
        uct_ep_h ep      = sender().ep(0);
        uct_mem_h memh   = reg(receiver(), dst.data(), n * sizeof(uint64_t));
        std::string rkey = pack_rkey(receiver(), memh, dst.data(),
                                     n * sizeof(uint64_t));
        uct_rkey_bundle_t bundle;
        ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey.data(),
                                      &bundle));
        wait_idle();

        for (unsigned i = 0; i < n; i++) {
            uint64_t v = i + 1;
            ASSERT_UCS_OK(uct_ep_put_short(ep, &v, sizeof(v),
                                           (uint64_t)(uintptr_t)&dst[i],
                                           bundle.rkey));
            EXPECT_EQ(expected_unrung(i), cxi_iface()->tx.unrung)
                    << "after put " << i;
        }

        uct_iface_progress(sender().iface());
        EXPECT_EQ(0u, cxi_iface()->tx.unrung) << "progress rings the rest";
        flush_ep(sender(), ep);

        for (unsigned i = 0; i < n; i++) {
            EXPECT_EQ((uint64_t)(i + 1), dst[i]) << "word " << i;
        }

        uct_rkey_release(GetParam()->component, &bundle);
        dereg(receiver(), memh);
    }
};

/* Batching on: the first two puts are rung at once, those of a burst every
 * 16th post or by progress */
UCS_TEST_P(test_cxi_put_short, auto_batch) {
    rings(20, [](unsigned i) -> unsigned {
        return (i < 2) ? 0 : (i < 17) ? (i - 1) : (i - 17);
    });
}

UCS_TEST_P(test_cxi_put_short, flood) { burst(4000); }

_UCT_INSTANTIATE_TEST_CASE(test_cxi_put_short, cxi)

/* -------------------------------------------------------------------------
 * ep_put_short completed by counting events: an ep that posts back to back
 * claims a counter, shared with its atomics
 * -------------------------------------------------------------------------
 */

class test_cxi_put_short_ct : public test_cxi_put_short {
protected:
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

    ucs_status_t flush_status(unsigned idx)
    {
        ucs_time_t deadline = ucs_get_time() + ucs_time_from_sec(5.0);
        ucs_status_t st;

        do {
            progress();
            st = uct_ep_flush(sender().ep(idx), 0, NULL);
        } while ((st == UCS_INPROGRESS) && (ucs_get_time() < deadline));
        return st;
    }

    struct target {
        std::vector<uint64_t> words;
        uct_mem_h             memh;
        uct_rkey_bundle_t     bundle;
    };

    void setup(target &t, unsigned n)
    {
        t.words.assign(n, 0);
        t.memh = reg(receiver(), t.words.data(), n * sizeof(uint64_t));
        std::string rkey = pack_rkey(receiver(), t.memh, t.words.data(),
                                     n * sizeof(uint64_t));
        ASSERT_UCS_OK(uct_rkey_unpack(GetParam()->component, rkey.data(),
                                      &t.bundle));
    }

    void teardown(target &t)
    {
        uct_rkey_release(GetParam()->component, &t.bundle);
        dereg(receiver(), t.memh);
    }

    ucs_status_t put(unsigned idx, target &t, unsigned word, uint64_t value,
                     uint64_t offset = 0)
    {
        return uct_ep_put_short(sender().ep(idx), &value, sizeof(value),
                                (uint64_t)(uintptr_t)&t.words[word] + offset,
                                t.bundle.rkey);
    }

    /* The third put of an idle ep claims a counter; its posts all arrive */
    void claims_at_third()
    {
        target t;
        setup(t, 40);
        cxi_connect(sender(), 0, receiver());
        wait_idle();

        for (unsigned i = 0; i < 40; i++) {
            ASSERT_UCS_OK(put(0, t, i, i + 1));
            EXPECT_EQ(i >= 2, has_ct(0)) << "after put " << i;
        }
        EXPECT_EQ(38u, ct_of(0)->posted) << "all but the first two";

        EXPECT_EQ(UCS_OK, flush_status(0));
        for (unsigned i = 0; i < 40; i++) {
            EXPECT_EQ((uint64_t)(i + 1), t.words[i]) << "word " << i;
        }
        teardown(t);
    }

    /* Puts and atomics of one ep share its counter and its flush */
    void mixed_with_atomics()
    {
        target t;
        setup(t, 200);
        cxi_connect(sender(), 0, receiver());

        for (unsigned i = 0; i < 100; i++) {
            ASSERT_UCS_OK(put(0, t, i, i + 1));
            ASSERT_UCS_OK(uct_ep_atomic64_post(
                    sender().ep(0), UCT_ATOMIC_OP_ADD, 3,
                    (uint64_t)(uintptr_t)&t.words[100 + i], t.bundle.rkey));
        }
        ASSERT_TRUE(has_ct(0));
        EXPECT_EQ(UCS_OK, flush_status(0));

        for (unsigned i = 0; i < 100; i++) {
            EXPECT_EQ((uint64_t)(i + 1), t.words[i]) << "put " << i;
            EXPECT_EQ((uint64_t)3, t.words[100 + i]) << "atomic " << i;
        }
        teardown(t);
    }

    /* Puts the target cannot translate fail: each flush reports it once, and
     * later puts still arrive */
    void failures()
    {
        target t;
        setup(t, 4);
        cxi_connect(sender(), 0, receiver());
        scoped_log_handler wrap_err(wrap_errors_logger);

        for (int round = 0; round < 3; round++) {
            for (int i = 0; i < 50; i++) {
                ASSERT_UCS_OK(put(0, t, 0, 1, 1ULL << 40));
            }
            EXPECT_NE(UCS_OK, flush_status(0)) << "round " << round;
            EXPECT_EQ(UCS_OK, flush_status(0)) << "reported once";
        }

        ASSERT_UCS_OK(put(0, t, 1, 7));
        EXPECT_EQ(UCS_OK, flush_status(0));
        EXPECT_EQ((uint64_t)7, t.words[1]);
        teardown(t);
    }

    /* A fence orders the counted puts before it, as it does the others */
    void fence_orders()
    {
        target t;
        setup(t, 64);
        cxi_connect(sender(), 0, receiver());

        for (unsigned i = 0; i < 32; i++) {
            ASSERT_UCS_OK(put(0, t, i, i + 1));
        }
        ASSERT_UCS_OK(uct_ep_fence(sender().ep(0), 0));
        for (unsigned i = 32; i < 64; i++) {
            ASSERT_UCS_OK(put(0, t, i, i + 1));
        }
        EXPECT_EQ(UCS_OK, flush_status(0));
        for (unsigned i = 0; i < 64; i++) {
            EXPECT_EQ((uint64_t)(i + 1), t.words[i]) << "word " << i;
        }
        teardown(t);
    }
};

UCS_TEST_P(test_cxi_put_short_ct, claims_at_third) { claims_at_third(); }
UCS_TEST_P(test_cxi_put_short_ct, mixed_with_atomics) { mixed_with_atomics(); }
UCS_TEST_P(test_cxi_put_short_ct, failures) { failures(); }
UCS_TEST_P(test_cxi_put_short_ct, fence_orders) { fence_orders(); }
UCS_TEST_P(test_cxi_put_short_ct, flood) { burst(4000); }
_UCT_INSTANTIATE_TEST_CASE(test_cxi_put_short_ct, cxi)

/* Events only: the counters are off */
class test_cxi_put_short_events : public test_cxi_put_short {
protected:
    void init() override
    {
        modify_config("CXI_CT_POOL", "0");
        test_cxi_put_short::init();
    }
};

UCS_TEST_P(test_cxi_put_short_events, auto_batch) {
    rings(20, [](unsigned i) -> unsigned {
        return (i < 2) ? 0 : (i < 17) ? (i - 1) : (i - 17);
    });
}
UCS_TEST_P(test_cxi_put_short_events, flood) { burst(4000); }
_UCT_INSTANTIATE_TEST_CASE(test_cxi_put_short_events, cxi)

/* UCX_CXI_ENABLE_RING_BATCHING=no (the default): every put is rung at once */
class test_cxi_put_short_nobatch : public test_cxi_put_short {
    const char *batching() const override { return "no"; }
};

UCS_TEST_P(test_cxi_put_short_nobatch, rung_at_once) {
    rings(11, [](unsigned i) -> unsigned { return 0; });
}

UCS_TEST_P(test_cxi_put_short_nobatch, flood) { burst(4000); }

_UCT_INSTANTIATE_TEST_CASE(test_cxi_put_short_nobatch, cxi)
