// SPDX-License-Identifier: GPL-2.0-or-later

#include <linux/kernel.h>
#include <linux/slab.h>

#include "backend_lz4kd.h"
#include "lz4kd/lz4kd.h"

static void release_params_lz4kd(struct zcomp_params *params)
{
}

static int setup_params_lz4kd(struct zcomp_params *params)
{
	/* the codec's format and bounds assume blocks of at most 4KB */
	if (PAGE_SIZE != SZ_4K || params->dict_sz)
		return -EINVAL;
	return 0;
}

static void destroy_lz4kd(struct zcomp_ctx *ctx)
{
	kfree(ctx->context);
}

static int create_lz4kd(struct zcomp_params *params, struct zcomp_ctx *ctx)
{
	ctx->context = kmalloc(lz4kd_encode_state_bytes_min(), GFP_KERNEL);
	if (!ctx->context)
		return -ENOMEM;
	return 0;
}

static int compress_lz4kd(struct zcomp_params *params, struct zcomp_ctx *ctx,
			  struct zcomp_req *req)
{
	int ret;

	/*
	 * The encoder only checks its output limit at the end of a block and
	 * may write slightly past src_len before that: insist on zram's
	 * two-page buffer.
	 */
	if (WARN_ON_ONCE(req->src_len > PAGE_SIZE || req->dst_len < 2 * PAGE_SIZE))
		return -EINVAL;

	ret = lz4kd_encode(ctx->context, req->src, req->dst, req->src_len,
			   req->dst_len, 0);
	if (ret < 0)
		return -EINVAL;
	/* 0 means incompressible: report a full page so zram stores it raw */
	req->dst_len = ret ? ret : req->src_len;
	return 0;
}

static int decompress_lz4kd(struct zcomp_params *params, struct zcomp_ctx *ctx,
			    struct zcomp_req *req)
{
	int ret = lz4kd_decode(req->src, req->dst, req->src_len, req->dst_len);

	if (ret != req->dst_len)
		return -EINVAL;
	return 0;
}

const struct zcomp_ops backend_lz4kd = {
	.compress	= compress_lz4kd,
	.decompress	= decompress_lz4kd,
	.create_ctx	= create_lz4kd,
	.destroy_ctx	= destroy_lz4kd,
	.setup_params	= setup_params_lz4kd,
	.release_params	= release_params_lz4kd,
	.name		= "lz4kd",
};
