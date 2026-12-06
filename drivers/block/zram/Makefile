# SPDX-License-Identifier: GPL-2.0-only

zram-y	:=	zcomp.o zram_drv.o

zram-$(CONFIG_ZRAM_BACKEND_LZO)		+= backend_lzorle.o backend_lzo.o
zram-$(CONFIG_ZRAM_BACKEND_LZ4)		+= backend_lz4.o
zram-$(CONFIG_ZRAM_BACKEND_LZ4HC)	+= backend_lz4hc.o
zram-$(CONFIG_ZRAM_BACKEND_LZ4KD)	+= backend_lz4kd.o lz4kd/lz4kd_encode.o \
					   lz4kd/lz4kd_decode.o
CFLAGS_lz4kd/lz4kd_encode.o		:= -O3
CFLAGS_lz4kd/lz4kd_decode.o		:= -O3
zram-$(CONFIG_ZRAM_BACKEND_ZSTD)	+= backend_zstd.o
zram-$(CONFIG_ZRAM_BACKEND_DEFLATE)	+= backend_deflate.o
zram-$(CONFIG_ZRAM_BACKEND_842)		+= backend_842.o
zram-$(CONFIG_ZRAM_ANDROID_IOCTL)	+= zram_ioctl.o
zram-$(CONFIG_ZRAM_PRIVATE_ZSMALLOC)	+= zsmalloc_private.o
zram-$(CONFIG_XRING_ZRAM_MEMCG)		+= zgroup.o ilist.o mctrl.o
zram-$(CONFIG_XRING_ZRAM_MEMCG_WRITEBACK) += zgroup_wb.o
zram-$(CONFIG_XRING_ZRAM_XSWAPD)	+= xswapd.o
zram-$(CONFIG_XRING_SMART_CACHE)	+= smart_cache.o
ifeq ($(CONFIG_XRING_ZRAM_MEMCG_WRITEBACK)$(CONFIG_ZRAM_MULTI_COMP),yy)
zram-y					+= recompd.o
endif

obj-$(CONFIG_ZRAM)	+=	zram.o
