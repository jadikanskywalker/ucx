#
# Copyright (c) 2026. ALL RIGHTS RESERVED.
# See file LICENSE for terms.
#

if HAVE_CXI

module_LTLIBRARIES       = libuct_cxi.la
libuct_cxi_la_CPPFLAGS   = $(BASE_CPPFLAGS)
libuct_cxi_la_CFLAGS     = $(BASE_CFLAGS) $(LT_CFLAGS)
libuct_cxi_la_LIBADD     = $(top_builddir)/src/ucs/libucs.la \
                           $(top_builddir)/src/uct/libuct.la \
                           $(CXI_LIBS)
libuct_cxi_la_LDFLAGS    = -version-info $(SOVERSION)

noinst_HEADERS = \
    base/cxi_am.h \
    base/cxi_amo.h \
    base/cxi_ct.h \
    base/cxi_device.h \
    base/cxi_ep.h \
    base/cxi_eq.h \
    base/cxi_iface.h \
    base/cxi_lac.h \
    base/cxi_md.h \
    base/cxi_rma.h \
    base/cxi_tag.h

libuct_cxi_la_SOURCES = \
    base/cxi_am.c \
    base/cxi_amo.c \
    base/cxi_ct.c \
    base/cxi_device.c \
    base/cxi_ep.c \
    base/cxi_eq.c \
    base/cxi_iface.c \
    base/cxi_iface_ct.c \
    base/cxi_lac.c \
    base/cxi_md.c \
    base/cxi_rma.c \
    base/cxi_tag.c

# Connected-endpoint flow control (per-peer state, handshake, credits) and the
# control channel it runs on; see --disable-cxi-fc.
if CXI_FC
noinst_HEADERS += \
    base/cxi_ctrl.h \
    base/cxi_fc.h \
    base/cxi_peer.h

libuct_cxi_la_SOURCES += \
    base/cxi_ctrl.c \
    base/cxi_peer.c
endif

PKG_CONFIG_NAME=cxi

include $(top_srcdir)/config/module.am
# TODO: enable pkg-config processing when module static build is enabled
# include $(top_srcdir)/config/module-pkg-config.am

endif
