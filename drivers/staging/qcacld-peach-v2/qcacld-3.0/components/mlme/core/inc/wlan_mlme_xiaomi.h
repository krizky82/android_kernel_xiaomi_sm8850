/*
 * Xiaomi/HyperOS additions (reconstructed from the stock qca_cld3_peach_v2.ko).
 * hwid.ko exports the lookups (see hwid.h); powerinsight_interface.ko the wake hooks.
 */
#ifndef _WLAN_MLME_XIAOMI_H_
#define _WLAN_MLME_XIAOMI_H_

#include <linux/types.h>
#include <linux/bits.h>
#include "hwid.h"

extern void powerinsight_wifi_wake_interrupt(int irq);

/*
 * Hardware platform (project) 4, 9 and 11 must not use 6 GHz: the stock
 * driver forces BandCapability=3 and oem_6g_support_disable=1.
 * Project 3 is pandora (Xiaomi 17), which is not in the set.
 */
static inline bool xm_hw_platform_no_6g(void)
{
	uint32_t v = get_hw_version_platform();

	return v <= 11 && (BIT(v) & 0xa10);
}

#endif
