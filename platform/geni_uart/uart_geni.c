// Copyright © Qualcomm Technologies, Inc. and/or its subsidiaries.
//
// SPDX-License-Identifier: BSD-3-Clause

#include <guest_types.h>

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

#include <rm_types.h>

#include <guest_interface.h>
#include <memextent.h>
#include <resource-manager.h>
#include <rm_env_data.h>
#include <uart.h>

// Qualcomm GENI serial engine in UART mode, set up by the firmware and the
// hypervisor: polled TX of one byte per command, as the hypervisor does.
// The waits are bounded so that a UART reprogrammed by the HLOS can never
// hang the RM.
#define GENI_TX_TRANS_LEN    0x270U
#define GENI_M_CMD0	     0x600U
#define GENI_M_CMD_CTRL	     0x604U
#define GENI_M_IRQ_STATUS    0x610U
#define GENI_M_IRQ_CLEAR     0x618U
#define GENI_TX_FIFO	     0x700U

#define GENI_M_CMD_DONE	   ((uint32_t)1U << 0)
#define GENI_M_CMD_ABORT   ((uint32_t)1U << 5)
#define GENI_M_ABORT_REQ   ((uint32_t)1U << 1)
#define GENI_TX_FIFO_WM	   ((uint32_t)1U << 30)
#define GENI_UART_START_TX ((uint32_t)1U << 27)
#define GENI_POLL_LIMIT	   100000U

static bool	g_uart_log_en = false;
static vmaddr_t uart_address;

static volatile uint32_t *
geni_reg(uint32_t offset)
{
	return (volatile uint32_t *)(uart_address + offset);
}

static bool
geni_wait(uint32_t bits)
{
	uint32_t i;

	for (i = 0U; i < GENI_POLL_LIMIT; i++) {
		if ((*geni_reg(GENI_M_IRQ_STATUS) & bits) != 0U) {
			break;
		}
	}

	return i < GENI_POLL_LIMIT;
}

void
uart_putc(const char c)
{
	if (!g_uart_log_en) {
		goto out;
	}

	*geni_reg(GENI_TX_TRANS_LEN) = 1U;
	*geni_reg(GENI_M_CMD0)	     = GENI_UART_START_TX;

	if (geni_wait(GENI_TX_FIFO_WM)) {
		*geni_reg(GENI_TX_FIFO)	    = (uint32_t)(uint8_t)c;
		*geni_reg(GENI_M_IRQ_CLEAR) = GENI_TX_FIFO_WM;
		if (!geni_wait(GENI_M_CMD_DONE)) {
			*geni_reg(GENI_M_CMD_CTRL) = GENI_M_ABORT_REQ;
			(void)geni_wait(GENI_M_CMD_ABORT);
			*geni_reg(GENI_M_IRQ_CLEAR) =
				GENI_M_CMD_ABORT | GENI_M_CMD_DONE;
		}
	}

	*geni_reg(GENI_M_IRQ_CLEAR) = GENI_M_CMD_DONE | GENI_TX_FIFO_WM;

out:
	return;
}

void
uart_write(const char *out, size_t size)
{
	if (!g_uart_log_en) {
		goto out;
	}

	size_t	    remain = size;
	const char *pos	   = out;

	while (remain > 0) {
		char c;

		if (*pos == '\n') {
			c = '\r';
			uart_putc(c);
		}

		c = *pos;
		uart_putc(c);
		pos++;
		remain--;
	}

out:
	return;
}

static cap_id_t uart_memextent = CSPACE_CAP_INVALID;

// For most cases, we just want to map UART to a IPA which is same with its
// physical address, no need to set destination IPA as an argument
error_t
platform_uart_map(cap_id_t addrspace_cap)
{
	error_t ret = OK;

	paddr_t uart_addr = rm_get_uart_address();
	if (uart_addr == 0U) {
		(void)printf("No uart_address configured\n");
		goto out;
	}

	assert(uart_memextent != CSPACE_CAP_INVALID);

	ret = memextent_map(uart_memextent, addrspace_cap, uart_addr,
			    PGTABLE_ACCESS_RW, PGTABLE_VM_MEMTYPE_DEVICE_NGNRE,
			    false);

out:
	return ret;
}

error_t
platform_uart_init(void)
{
	error_t ret = OK;

	paddr_t uart_addr = rm_get_uart_address();
	if (uart_addr == 0U) {
		(void)printf("No uart_address configured\n");
		goto out;
	}

	assert(uart_memextent == CSPACE_CAP_INVALID);

	uart_memextent = rm_get_uart_me();

	// Map UART to RM
	ret = platform_uart_map(rm_get_rm_addrspace());
	if (ret != OK) {
		(void)printf("Failed to map uart to RM\n");
		goto out;
	}

	g_uart_log_en = true;
	uart_address  = uart_addr;

out:
	return ret;
}
