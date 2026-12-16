// SPDX-License-Identifier: GPL-2.0
/*
 * Google Wonder WiFi Virtual Soft-MAC Driver
 *
 * Arunika port for the Xiaomi SM8850 (canoe) qcacld-3.0 driver.
 *
 * Upstream binds to an auxiliary-bus device published by the physical WiFi
 * driver.  The stock Xiaomi cnss2.ko has no hook for that, so the vendor
 * driver instead hands its ops table over directly:
 *
 *   qca_cld3 up  -> symbol_get(wonder_attach)  -> wonder_attach(priv)
 *   wonder up    -> symbol_get(wlan_hdd_wondertap_get_priv) -> attach
 *   qca_cld3 down-> wonder_detach(priv)
 *
 * Whichever module loads second performs the attach.
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <wonder/wondertap.h>

#include "core.h"
#include "mac80211.h"
#include "wondertap_internal.h"

/* Module parameter for setting the physical device name */
module_param(physical_name, charp, 0444);
MODULE_PARM_DESC(physical_name, "Interface name to use (e.g., wlan0, radiotap0, ...)");

static DEFINE_MUTEX(wonder_lock);
static struct platform_device *wonder_pdev;
static struct wonder_data *wonder_inst;
static struct wondertap_data *wonder_wt;
static const struct wondertap_priv *wonder_priv;

/* Interface versions this driver can talk to. */
static bool wonder_ver_supported(enum wondertap_ver ver)
{
	switch (ver) {
	case WONDER_VERSION_3_4:
	case WONDER_VERSION_3_5:
	case WONDER_VERSION_3_6_3:
	case WONDER_VERSION_3_6_4:
	case WONDER_VERSION_3_6_5:
	case WONDER_VERSION_3_6_6:
		return true;
	default:
		return false;
	}
}

int wonder_attach(const struct wondertap_priv *priv)
{
	struct wondertap_data *wondertap;
	struct device *dev;
	int ret;

	if (!priv || !priv->wonder_ops)
		return -EINVAL;

	mutex_lock(&wonder_lock);
	if (wonder_inst) {
		ret = (wonder_priv == priv) ? 0 : -EBUSY;
		goto out;
	}
	if (!wonder_pdev) {
		ret = -ENODEV;
		goto out;
	}
	dev = &wonder_pdev->dev;

	if (!wonder_ver_supported(priv->ver)) {
		dev_err(dev, "wondertap interface version mismatch (wlan %d)\n",
			priv->ver);
		ret = -EINVAL;
		goto out;
	}

	wondertap = devm_kzalloc(dev, sizeof(*wondertap), GFP_KERNEL);
	if (!wondertap) {
		ret = -ENOMEM;
		goto out;
	}
	wondertap->ver = WONDER_VERSION_3_6_6;
	wondertap->wonder_ops = priv->wonder_ops;
	wondertap->wifi_ver = priv->ver;

	ret = wondertap_get_capabilities(wondertap, &wondertap->cap);
	if (ret) {
		dev_err(dev, "failed to get wondertap capabilities: %d\n", ret);
		devm_kfree(dev, wondertap);
		goto out;
	}

	wonder_inst = wonder_mac80211_init(dev, wondertap);
	if (!wonder_inst) {
		devm_kfree(dev, wondertap);
		ret = -ENODEV;
		goto out;
	}
	ret = wonder_debugfs_init(wonder_inst);
	if (ret) {
		wonder_mac80211_exit(wonder_inst);
		wonder_inst = NULL;
		devm_kfree(dev, wondertap);
		goto out;
	}
	wonder_wt = wondertap;
	wonder_priv = priv;
	dev_info(dev, "attached to wlan (wlan ver %d, wonder ver %d)\n",
		 priv->ver, WONDER_VERSION_3_6_6);
out:
	mutex_unlock(&wonder_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(wonder_attach);

void wonder_detach(const struct wondertap_priv *priv)
{
	mutex_lock(&wonder_lock);
	if (wonder_inst && wonder_priv == priv) {
		wonder_debugfs_exit(wonder_inst);
		wonder_mac80211_exit(wonder_inst);
		wonder_inst = NULL;
		if (wonder_wt && wonder_pdev) {
			devm_kfree(&wonder_pdev->dev, wonder_wt);
			wonder_wt = NULL;
		}
		wonder_priv = NULL;
	}
	mutex_unlock(&wonder_lock);
}
EXPORT_SYMBOL_GPL(wonder_detach);

static int __init wonder_init(void)
{
	const struct wondertap_priv *(*get_priv)(void);

	wonder_pdev = platform_device_register_simple("wonder", -1, NULL, 0);
	if (IS_ERR(wonder_pdev)) {
		int ret = PTR_ERR(wonder_pdev);

		wonder_pdev = NULL;
		return ret;
	}

	/* qca_cld3 may already be up and have published its ops. */
	get_priv = symbol_get(wlan_hdd_wondertap_get_priv);
	if (get_priv) {
		const struct wondertap_priv *priv = get_priv();

		if (priv)
			wonder_attach(priv);
		symbol_put(wlan_hdd_wondertap_get_priv);
	}
	return 0;
}

static void __exit wonder_exit(void)
{
	mutex_lock(&wonder_lock);
	if (wonder_inst) {
		wonder_debugfs_exit(wonder_inst);
		wonder_mac80211_exit(wonder_inst);
		wonder_inst = NULL;
		if (wonder_wt && wonder_pdev) {
			devm_kfree(&wonder_pdev->dev, wonder_wt);
			wonder_wt = NULL;
		}
		wonder_priv = NULL;
	}
	mutex_unlock(&wonder_lock);
	platform_device_unregister(wonder_pdev);
	wonder_pdev = NULL;
}

module_init(wonder_init);
module_exit(wonder_exit);

MODULE_DESCRIPTION("Google Wonder Virtual mac80211 Driver (Arunika qcacld port)");
MODULE_LICENSE("GPL");
MODULE_AUTHOR("Google Android WiFi Team");
