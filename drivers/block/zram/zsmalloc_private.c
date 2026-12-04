// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Private zsmalloc for zram.ko (CONFIG_ZRAM_PRIVATE_ZSMALLOC).
 *
 * Compiles mm/zsmalloc.c into zram.ko with nothing exported, the same way
 * X-Ring's xr_zram.ko carries its own allocator. zram then doesn't link
 * against any zsmalloc.ko, so it loads next to a vendor zsmalloc.ko whose
 * ABI differs (Xiaomi's has a 4-argument zs_malloc with another CRC) and
 * that vendor modules such as node_cache.ko keep using.
 *
 * The zs_* functions stay global inside zram.ko but are not exported, so
 * they don't clash with the exports of a loaded zsmalloc.ko.
 */
#include <linux/export.h>

#undef EXPORT_SYMBOL
#undef EXPORT_SYMBOL_GPL
#define EXPORT_SYMBOL(sym)
#define EXPORT_SYMBOL_GPL(sym)

#define ZSMALLOC_PRIVATE
#include "../../../mm/zsmalloc.c"
