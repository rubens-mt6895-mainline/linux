// SPDX-License-Identifier: GPL-2.0-only
#include <linux/arm-smccc.h>
#include <linux/init.h>
#include <linux/libfdt.h>
#include <linux/panic.h>
#include <linux/sizes.h>

#include "rubens-isee-memory.h"

/* Microtrust fast calls from the MT6895 vendor TEEI ABI. */
#define ISEE_SHM_SIZE 0xb400000d
#define ISEE_SHM_BASE 0xb400000e

void __init rubens_fix_isee_reservations(void *fdt)
{
	static const struct {
		const char *path;
		u32 offset;
	} ranges[] = {
		{ "/reserved-memory/mblock-22-security_tee_ree", 0 },
		{ "/reserved-memory/mblock-21-security_tee_log", 0xc00000 },
		{ "/reserved-memory/mblock-14-me_cmdq_reserved", 0xe00000 },
		{ "/reserved-memory/mblock-2-dramc-rk1", 0xffe000 },
	};
	struct arm_smccc_res res;
	u64 base;
	int i;

	arm_smccc_smc(ISEE_SHM_SIZE, 0, 0, 0, 0, 0, 0, 0, &res);
	if (res.a0 != 12 * SZ_1M)
		return;
	arm_smccc_smc(ISEE_SHM_BASE, 0, 0, 0, 0, 0, 0, 0, &res);
	base = res.a0;
	/* The two factory layouts put these carveouts in the top 16 MiB. */
	if (base != 0x23f000000ULL && base != 0x33f000000ULL)
		return;
	for (i = 0; i < ARRAY_SIZE(ranges); i++) {
		fdt64_t addr = cpu_to_fdt64(base + ranges[i].offset);
		int node = fdt_path_offset(fdt, ranges[i].path);

		if (node < 0 || fdt_setprop_inplace_namelen_partial(fdt, node,
				"reg", 3, 0, &addr, sizeof(addr)))
			panic("rubens: invalid reservation %s", ranges[i].path);
	}
}
