/*
 * Copyright (c) 2025
 *
 * SPDX-License-Identifier: Apache-2.0
 */

SECTION_PROLOGUE(.nocache,(NOLOAD),SUBALIGN(32))
{
	MPU_MIN_SIZE_ALIGN
	*(.nocache)
	*(".nocache.*")
	MPU_MIN_SIZE_ALIGN
} GROUP_DATA_LINK_IN(AHB_SRAM, AHB_SRAM)

