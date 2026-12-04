# SPDX-License-Identifier: GPL-2.0-only
ccflags-y += -O3

obj-$(CONFIG_LZ4_COMPRESS) += lz4_compress.o
obj-$(CONFIG_LZ4HC_COMPRESS) += lz4hc_compress.o
obj-$(CONFIG_LZ4_DECOMPRESS) += lz4_decompress.o

# Arunika: NEON decoder used by lz4_decompress.c (built-in only, see there)
ifeq ($(CONFIG_ARM64)$(CONFIG_KERNEL_MODE_NEON)$(CONFIG_LZ4_DECOMPRESS),yyy)
obj-y += lz4armv8.o
endif
