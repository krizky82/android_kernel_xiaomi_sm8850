# SPDX-License-Identifier: GPL-2.0
#
# Out-of-tree build wrapper for the Xiaomi-patched qcacld-3.0 (peach_v2) WLAN
# module.  It is NOT hooked into drivers/staging: the module has to link
# against the vendor cfg80211/cnss2 modules, so it is built as an external
# module against this kernel tree.
#
#   make -C drivers/staging/qcacld-peach-v2            # -> $(OUT)/qca_cld3_peach_v2.ko
#   make -C drivers/staging/qcacld-peach-v2 strip      # + stripped copy (.stripped.ko)
#   make -C drivers/staging/qcacld-peach-v2 clean
#
# The sources are first synced into $(BUILD_DIR) so no object files are
# written into the source tree.
#
# Variables:
#   KERNEL_SRC  kernel tree (default: three levels up from this directory)
#   KBUILD_CMD  command run inside KERNEL_SRC to invoke kbuild; defaults to
#               ./build.sh when present, else make LLVM=1 ARCH=arm64 O=out
#   BUILD_DIR   scratch build dir        (default: $(KERNEL_SRC)/out/qcacld-peach-v2)
#   SYMVERS     vendor module CRCs       (default: symvers/vendor_all.symvers)
#   JOBS        parallel jobs for the fallback make (default: nproc)

HERE       := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
KERNEL_SRC ?= $(abspath $(HERE)/../../..)
BUILD_DIR  ?= $(KERNEL_SRC)/out/qcacld-peach-v2
SYMVERS    ?= $(HERE)/symvers/vendor_all.symvers
PASSTHRU   ?= y
IPA_OPT_DP ?= y
JOBS       ?= $(shell nproc)
KBUILD_CMD ?= $(if $(wildcard $(KERNEL_SRC)/build.sh),./build.sh,make -j$(JOBS) LLVM=1 ARCH=arm64 O=out)

MODNAME  := qca_cld3_peach_v2
MODROOT  := $(BUILD_DIR)/qcacld-3.0
KO       := $(MODROOT)/$(MODNAME).ko

# Must stay in sync with the vendor modules: the cfg80211_ops layout depends on
# NL80211_TESTMODE, and the chip/ctrl names select the probe/interface naming.
KBUILD_OPTIONS := \
	WLAN_ROOT=$(MODROOT) MODNAME=$(MODNAME) WLAN_PROFILE=canoe_gki_peach-v2 \
	CONFIG_QCA_WIFI_ISOC=0 CONFIG_QCA_WIFI_2_0=1 CONFIG_QCA_CLD_WLAN=m \
	CONFIG_IPA_OUT_OF_TREE=y CONFIG_NL80211_TESTMODE=y QCA_WIFI_FTM_NL80211=y \
	CHIP_NAME=peach_v2 WLAN_CTRL_NAME=wlan \
	"WLAN_CFG_OVERRIDE=CONFIG_DRIVER_PASSTHRU_MODE=$(PASSTHRU) CONFIG_IPA_OPT_WIFI_DP=$(IPA_OPT_DP) CONFIG_IPA_OPT_WIFI_DP_CTRL=$(IPA_OPT_DP) CONFIG_IPA_OPT_WIFI_DP_LOGGING=$(IPA_OPT_DP)" \
	KBUILD_MODPOST_WARN=1 KBUILD_EXTRA_SYMBOLS=$(SYMVERS)

# keep build products out of the sync (and out of what --delete removes)
RSYNC_EXCL := --exclude='*.o' --exclude='*.ko' --exclude='.*.cmd' \
	--exclude='*.mod' --exclude='*.mod.c' --exclude='*.a' \
	--exclude='Module.symvers' --exclude='modules.order' --exclude='*.d' \
	--exclude='.tmp_*'

# Wonder (virtual mac80211 soft-MAC) module and the exports of the stock
# mac80211/cfg80211 it links against.
WONDER_ROOT := $(BUILD_DIR)/wonder
WONDER_SYMVERS := $(HERE)/symvers/mac80211.symvers $(HERE)/symvers/cfg80211.symvers

.PHONY: all sync modules strip clean wonder
all: modules

sync:
	@mkdir -p $(BUILD_DIR)
	rsync -a $(RSYNC_EXCL) $(HERE)/qcacld-3.0 $(HERE)/qca-wifi-host-cmn \
		$(HERE)/fw-api $(HERE)/platform $(HERE)/dataipa \
		$(HERE)/arunika-inc $(HERE)/wonder $(BUILD_DIR)/

modules: sync
	cd $(KERNEL_SRC) && $(KBUILD_CMD) M=$(MODROOT) modules -k $(KBUILD_OPTIONS)
	@echo "built: $(KO)"

wonder: sync
	cd $(KERNEL_SRC) && $(KBUILD_CMD) M=$(WONDER_ROOT) modules -k \
		CONFIG_ANDROID_WONDER=m KBUILD_MODPOST_WARN=1 \
		"KBUILD_EXTRA_SYMBOLS=$(WONDER_SYMVERS)"
	@echo "built: $(WONDER_ROOT)/wonder.ko"

strip: modules
	llvm-strip --strip-debug -o $(BUILD_DIR)/$(MODNAME).stripped.ko $(KO)
	@echo "stripped: $(BUILD_DIR)/$(MODNAME).stripped.ko"

clean:
	rm -rf $(BUILD_DIR)
