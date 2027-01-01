/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "udc_common.h"

#include <stdint.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/irq.h>
#include <zephyr/sys/util.h>

#include <hal_ch32fun.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(udc_wch_usbd, CONFIG_UDC_DRIVER_LOG_LEVEL);

#define UDC_WCH_USBD_NUM_EPS 8
#define UDC_WCH_USBD_EP0_MPS 64
#define UDC_WCH_USBD_EP_MPS  64

/*
 * The USBD controller uses a 512-byte packet memory shared with CAN1. The
 * first 64 bytes hold the endpoint buffer table, the rest is allocated to
 * endpoint buffers. Buffer table addresses and buffer addresses are offsets
 * into this 512-byte memory.
 */
/* Size of the packet memory. The upper 128 bytes might be used by CAN */
#define UDC_WCH_USBD_PMA_SIZE  (512 - 128)
/* Offset of the buffer description table in the PMA */
#define UDC_WCH_USBD_BTABLE    0
/* Offset of the buffer allocation region in the PMA */
#define UDC_WCH_USBD_PMA_FIRST (UDC_WCH_USBD_NUM_EPS * 8)
#define UDC_WCH_USBD_PMA_BASE  CAN_USBD_SHARED_BASE

#define UDC_WCH_USBD_PMA_WORD(addr) ((volatile uint16_t *)(UDC_WCH_USBD_PMA_BASE + 2 * (addr)))

/* Offset of `word` in the buffer descriptor `idx`*/
#define UDC_WCH_USBD_BTABLE_WORD(idx, word) (UDC_WCH_USBD_BTABLE + ((idx) * 8) + ((word) * 2))

/* Endpoint register bits written as-is (not cleared or toggled by writes). */
#define UDC_WCH_USBD_EP_RW_MASK (USBD_EPTYPE | USBD_EPKIND | USBD_EA)

/* Values for USBD_EPTYPE */
#define UDC_WCH_USBD_EP_TYPE_BULK      (0 << 9)
#define UDC_WCH_USBD_EP_TYPE_CONTROL   (1 << 9)
#define UDC_WCH_USBD_EP_TYPE_ISO       (2 << 9)
#define UDC_WCH_USBD_EP_TYPE_INTERRUPT (3 << 9)

/* Values for USBD_STAT_TX */
#define UDC_WCH_USBD_TX_DIS   (0 << 4)
#define UDC_WCH_USBD_TX_STALL (1 << 4)
#define UDC_WCH_USBD_TX_NAK   (2 << 4)
#define UDC_WCH_USBD_TX_VALID (3 << 4)

/* Values for USBD_STAT_RX */
#define UDC_WCH_USBD_RX_DIS   (0 << 12)
#define UDC_WCH_USBD_RX_STALL (1 << 12)
#define UDC_WCH_USBD_RX_NAK   (2 << 12)
#define UDC_WCH_USBD_RX_VALID (3 << 12)

#define UDC_WCH_USBD_EP_DIR_IDX(addr) (USB_EP_DIR_IS_IN(addr) ? 1 : 0)

struct udc_wch_usbd_pma {
	uint16_t addr;
	uint16_t size;
};

struct udc_wch_usbd_config {
	USBD_TypeDef *regs;
	size_t num_of_eps;
	struct udc_ep_config *ep_cfg_in;
	struct udc_ep_config *ep_cfg_out;
	void (*make_thread)(const struct device *dev);
	const struct device *clock_dev;
	uint8_t clock_id;
	const struct device *gpio_dev;
	void (*irq_enable_func)(const struct device *dev);
};

struct udc_wch_usbd_data {
	struct k_thread thread_data;
	struct k_sem setup_sem;
	uint8_t setup[8];
	bool setup_pending;
	struct udc_wch_usbd_pma pma[2][UDC_WCH_USBD_NUM_EPS];
};

static void udc_wch_usbd_pma_write(uint16_t addr, const uint8_t *buf, size_t len)
{
	/*
	 * The device uses the STM32F1 "2x16 bit" method for storing data where each 32 bit address
	 * holds 16 bits
	 */
	volatile uint16_t *dst = UDC_WCH_USBD_PMA_WORD(addr);

	for (size_t i = 0; i < len; i += 2) {
		uint16_t val = buf[i];

		if ((i + 1) < len) {
			val |= buf[i + 1] << 8;
		}

		*dst = val;
		dst += 2;
	}
}

static void udc_wch_usbd_pma_read(uint16_t addr, uint8_t *buf, size_t len)
{
	volatile uint16_t *src = UDC_WCH_USBD_PMA_WORD(addr);

	for (size_t i = 0; i < len; i += 2) {
		uint16_t val = *src;

		buf[i] = val;
		if ((i + 1) < len) {
			buf[i + 1] = val >> 8;
		}

		src += 2;
	}
}

static void udc_wch_usbd_pma_write16(uint16_t addr, uint16_t val)
{
	*UDC_WCH_USBD_PMA_WORD(addr) = val;
}

static uint16_t udc_wch_usbd_pma_read16(uint16_t addr)
{
	return *UDC_WCH_USBD_PMA_WORD(addr);
}

static void udc_wch_usbd_set_tx_addr(uint8_t idx, uint16_t addr)
{
	/* See USBD_BTABLE_TypeDef for the fields */
	udc_wch_usbd_pma_write16(UDC_WCH_USBD_BTABLE_WORD(idx, 0), addr & ~1);
}

static void udc_wch_usbd_set_tx_count(uint8_t idx, uint16_t len)
{
	udc_wch_usbd_pma_write16(UDC_WCH_USBD_BTABLE_WORD(idx, 1), len);
}

static void udc_wch_usbd_set_rx_addr(uint8_t idx, uint16_t addr)
{
	udc_wch_usbd_pma_write16(UDC_WCH_USBD_BTABLE_WORD(idx, 2), addr & ~1);
}

static uint16_t udc_wch_usbd_rx_count_encode(uint16_t count)
{
	uint16_t blocks;

	/*
	 * The buffer is up to 32 blocks of either 2 bytes or 32 bytes. The block count is off by
	 * one so, for example, 1 block is encoded as value 0.
	 */
	if (count > 62) {
		/* Use 32 byte blocks */
		blocks = (count + 31) / 32 - 1;
		return (blocks << 10) | USBD_BLSIZE;
	}

	blocks = (count + 1) / 2;
	return blocks << 10;
}

static void udc_wch_usbd_set_rx_count(uint8_t idx, uint16_t count)
{
	udc_wch_usbd_pma_write16(UDC_WCH_USBD_BTABLE_WORD(idx, 3),
				 udc_wch_usbd_rx_count_encode(count));
}

static uint16_t udc_wch_usbd_get_rx_count(uint8_t idx)
{
	return udc_wch_usbd_pma_read16(UDC_WCH_USBD_BTABLE_WORD(idx, 3)) & 0x3FF;
}

static uint32_t udc_wch_usbd_ep_type(uint8_t attributes)
{
	switch (attributes & USB_EP_TRANSFER_TYPE_MASK) {
	case USB_EP_TYPE_CONTROL:
		return UDC_WCH_USBD_EP_TYPE_CONTROL;
	case USB_EP_TYPE_ISO:
		return UDC_WCH_USBD_EP_TYPE_ISO;
	case USB_EP_TYPE_INTERRUPT:
		return UDC_WCH_USBD_EP_TYPE_INTERRUPT;
	case USB_EP_TYPE_BULK:
	default:
		return UDC_WCH_USBD_EP_TYPE_BULK;
	}
}

static void udc_wch_usbd_ep_set_type(USBD_TypeDef *regs, uint8_t idx, uint32_t type)
{
	uint32_t epr = regs->EPR[idx] & (UDC_WCH_USBD_EP_RW_MASK & ~USBD_EPTYPE);

	regs->EPR[idx] = epr | type | USBD_CTR_RX | USBD_CTR_TX;
}

static void udc_wch_usbd_ep_set_addr(USBD_TypeDef *regs, uint8_t idx, uint8_t addr)
{
	uint32_t epr = regs->EPR[idx] & (UDC_WCH_USBD_EP_RW_MASK & ~USBD_EA);

	regs->EPR[idx] = epr | (uint32_t)(addr & USBD_EA) | USBD_CTR_RX | USBD_CTR_TX;
}

static void udc_wch_usbd_ep_set_tx_status(USBD_TypeDef *regs, uint8_t idx, uint32_t state)
{
	uint32_t epr = regs->EPR[idx];

	/* Note that many of these bits are "write 1 to toggle" hence the XOR */
	regs->EPR[idx] = (epr & UDC_WCH_USBD_EP_RW_MASK) | ((epr ^ state) & USBD_STAT_TX) |
			 USBD_CTR_RX | USBD_CTR_TX;
}

static void udc_wch_usbd_ep_set_rx_status(USBD_TypeDef *regs, uint8_t idx, uint32_t state)
{
	uint32_t epr = regs->EPR[idx];

	regs->EPR[idx] = (epr & UDC_WCH_USBD_EP_RW_MASK) | ((epr ^ state) & USBD_STAT_RX) |
			 USBD_CTR_RX | USBD_CTR_TX;
}

static void udc_wch_usbd_ep_clear_dtog_tx(USBD_TypeDef *regs, uint8_t idx)
{
	if ((regs->EPR[idx] & USBD_DTOG_TX) != 0) {
		regs->EPR[idx] = (regs->EPR[idx] & UDC_WCH_USBD_EP_RW_MASK) | USBD_DTOG_TX |
				 USBD_CTR_RX | USBD_CTR_TX;
	}
}

static void udc_wch_usbd_ep_clear_dtog_rx(USBD_TypeDef *regs, uint8_t idx)
{
	if ((regs->EPR[idx] & USBD_DTOG_RX) != 0) {
		regs->EPR[idx] = (regs->EPR[idx] & UDC_WCH_USBD_EP_RW_MASK) | USBD_DTOG_RX |
				 USBD_CTR_RX | USBD_CTR_TX;
	}
}

static void udc_wch_usbd_ep_clear_ctr_rx(USBD_TypeDef *regs, uint8_t idx)
{
	regs->EPR[idx] = (regs->EPR[idx] & UDC_WCH_USBD_EP_RW_MASK) | USBD_CTR_TX;
}

static void udc_wch_usbd_ep_clear_ctr_tx(USBD_TypeDef *regs, uint8_t idx)
{
	regs->EPR[idx] = (regs->EPR[idx] & UDC_WCH_USBD_EP_RW_MASK) | USBD_CTR_RX;
}

/* Returns true if [addr, addr+size) doesn't overlap with any existing allocations */
static bool udc_wch_usbd_pma_is_free(const struct udc_wch_usbd_data *priv, uint16_t addr,
				     uint16_t size)
{
	for (uint8_t dir = 0; dir < 2; dir++) {
		for (uint8_t idx = 0; idx < UDC_WCH_USBD_NUM_EPS; idx++) {
			const struct udc_wch_usbd_pma *pma = &priv->pma[dir][idx];

			if (pma->size != 0 && addr < pma->addr + pma->size &&
			    addr + size > pma->addr) {
				return false;
			}
		}
	}

	return true;
}

static int udc_wch_usbd_pma_alloc(const struct udc_wch_usbd_data *priv, uint16_t size)
{
	uint16_t aligned = ROUND_UP(size, 4);

	for (uint16_t addr = UDC_WCH_USBD_PMA_FIRST; addr + aligned <= UDC_WCH_USBD_PMA_SIZE;
	     addr += 4) {
		if (udc_wch_usbd_pma_is_free(priv, addr, aligned)) {
			return addr;
		}
	}

	return -ENOMEM;
}

static void udc_wch_usbd_ep_load_in(const struct device *dev, struct udc_ep_config *const cfg,
				    struct net_buf *const buf)
{
	const struct udc_wch_usbd_config *config = dev->config;
	struct udc_wch_usbd_data *priv = udc_get_private(dev);
	USBD_TypeDef *regs = config->regs;
	const uint8_t idx = USB_EP_GET_IDX(cfg->addr);
	const size_t len = MIN(cfg->mps, buf->len);

	if (len != 0) {
		udc_wch_usbd_pma_write(priv->pma[1][idx].addr, buf->data, len);
		net_buf_pull(buf, len);
	}

	udc_wch_usbd_set_tx_count(idx, len);
	udc_wch_usbd_ep_set_tx_status(regs, idx, UDC_WCH_USBD_TX_VALID);
}

static void udc_wch_usbd_start_xfer(const struct device *dev, struct udc_ep_config *const cfg)
{
	const struct udc_wch_usbd_config *config = dev->config;
	USBD_TypeDef *regs = config->regs;
	const uint8_t idx = USB_EP_GET_IDX(cfg->addr);
	const uint8_t dir = UDC_WCH_USBD_EP_DIR_IDX(cfg->addr);
	struct net_buf *buf;

	if (cfg->stat.halted || !cfg->stat.enabled || udc_ep_is_busy(cfg)) {
		return;
	}

	buf = udc_buf_peek(cfg);

	if ((idx == 0) && (dir == 0)) {
		if ((buf == NULL) || udc_get_buf_info(buf)->setup) {
			/*
			 * The control endpoint must be left with RX=VALID between
			 * transfers to accept the next SETUP.
			 */
			udc_wch_usbd_set_rx_count(idx, cfg->mps);
			udc_wch_usbd_ep_set_rx_status(regs, idx, UDC_WCH_USBD_RX_VALID);
			return;
		}
	}

	if (buf == NULL) {
		return;
	}

	udc_ep_set_busy(cfg, true);

	if (dir == 1) {
		if (buf->len == 0) {
			udc_ep_buf_clear_zlp(buf);
		}

		udc_wch_usbd_ep_load_in(dev, cfg, buf);
	} else {
		udc_wch_usbd_set_rx_count(idx, cfg->mps);
		udc_wch_usbd_ep_set_rx_status(regs, idx, UDC_WCH_USBD_RX_VALID);
	}
}

static void udc_wch_usbd_thread_handler(void *arg1, void *arg2, void *arg3)
{
	const struct device *dev = arg1;
	struct udc_wch_usbd_data *priv = udc_get_private(dev);
	uint8_t setup[8];

	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);

	LOG_DBG("Driver %p thread started", dev);

	while (true) {
		unsigned int key;

		k_sem_take(&priv->setup_sem, K_FOREVER);

		key = irq_lock();
		if (!priv->setup_pending) {
			irq_unlock(key);
			continue;
		}

		memcpy(setup, priv->setup, sizeof(setup));
		priv->setup_pending = false;
		irq_unlock(key);

		udc_lock_internal(dev, K_FOREVER);
		udc_get_ep_cfg(dev, USB_CONTROL_EP_OUT)->stat.halted = false;
		udc_get_ep_cfg(dev, USB_CONTROL_EP_IN)->stat.halted = false;
		udc_setup_received(dev, setup);
		udc_unlock_internal(dev);
	}
}

static void udc_wch_usbd_capture_setup(const struct device *dev)
{
	const struct udc_wch_usbd_config *config = dev->config;
	struct udc_wch_usbd_data *priv = udc_get_private(dev);
	USBD_TypeDef *regs = config->regs;

	/*
	 * On this controller the control endpoint accepts OUT data even when
	 * STAT_RX is NAK, so SETUP and data packets must be copied out of PMA
	 * immediately in the interrupt handler.
	 */
	udc_wch_usbd_ep_set_tx_status(regs, 0, UDC_WCH_USBD_TX_NAK);
	udc_wch_usbd_ep_set_rx_status(regs, 0, UDC_WCH_USBD_RX_NAK);

	udc_wch_usbd_pma_read(priv->pma[0][0].addr, priv->setup, sizeof(priv->setup));
	priv->setup_pending = true;
	k_sem_give(&priv->setup_sem);
}

static void udc_wch_usbd_handle_in(const struct device *dev, uint8_t idx)
{
	const struct udc_wch_usbd_config *config = dev->config;
	USBD_TypeDef *regs = config->regs;
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, idx | USB_EP_DIR_IN);
	struct net_buf *buf;

	if (cfg == NULL || !cfg->stat.enabled || !udc_ep_is_busy(cfg)) {
		return;
	}

	buf = udc_buf_peek(cfg);
	if (buf == NULL) {
		return;
	}

	udc_wch_usbd_ep_set_tx_status(regs, idx, UDC_WCH_USBD_TX_NAK);

	if (buf->len != 0) {
		udc_wch_usbd_ep_load_in(dev, cfg, buf);
		return;
	}

	if (udc_ep_buf_has_zlp(buf)) {
		udc_ep_buf_clear_zlp(buf);
		udc_wch_usbd_set_tx_count(idx, 0);
		udc_wch_usbd_ep_set_tx_status(regs, idx, UDC_WCH_USBD_TX_VALID);
		return;
	}

	udc_ep_set_busy(cfg, false);
	buf = udc_buf_get(cfg);
	udc_submit_ep_event(dev, buf, 0);
	udc_wch_usbd_start_xfer(dev, cfg);
}

static void udc_wch_usbd_handle_out(const struct device *dev, uint8_t idx)
{
	const struct udc_wch_usbd_config *config = dev->config;
	struct udc_wch_usbd_data *priv = udc_get_private(dev);
	USBD_TypeDef *regs = config->regs;
	struct udc_ep_config *cfg = udc_get_ep_cfg(dev, idx);
	struct net_buf *buf;
	uint16_t rx_len;
	size_t len;

	if (cfg == NULL || !cfg->stat.enabled || !udc_ep_is_busy(cfg)) {
		udc_wch_usbd_ep_set_rx_status(regs, idx, UDC_WCH_USBD_RX_NAK);
		return;
	}

	buf = udc_buf_peek(cfg);
	if (buf == NULL) {
		udc_ep_set_busy(cfg, false);
		udc_wch_usbd_ep_set_rx_status(regs, idx, UDC_WCH_USBD_RX_NAK);
		return;
	}

	udc_wch_usbd_ep_set_rx_status(regs, idx, UDC_WCH_USBD_RX_NAK);

	rx_len = udc_wch_usbd_get_rx_count(idx);
	len = MIN(rx_len, net_buf_tailroom(buf));
	len = MIN(len, priv->pma[0][idx].size);
	if (len != 0) {
		udc_wch_usbd_pma_read(priv->pma[0][idx].addr, net_buf_tail(buf), len);
		net_buf_add(buf, len);
	}

	if ((rx_len == cfg->mps) && (net_buf_tailroom(buf) > 0)) {
		udc_wch_usbd_set_rx_count(idx, cfg->mps);
		udc_wch_usbd_ep_set_rx_status(regs, idx, UDC_WCH_USBD_RX_VALID);
		return;
	}

	udc_ep_set_busy(cfg, false);
	buf = udc_buf_get(cfg);
	udc_submit_ep_event(dev, buf, 0);
	udc_wch_usbd_start_xfer(dev, cfg);
}

static void udc_wch_usbd_handle_ctr(const struct device *dev)
{
	const struct udc_wch_usbd_config *config = dev->config;
	USBD_TypeDef *regs = config->regs;

	while ((regs->ISTR & USBD_CTR) != 0) {
		uint32_t istr = regs->ISTR;
		uint8_t idx = istr & USBD_EP_ID;
		uint32_t epr;
		bool setup = false;

		if (idx >= UDC_WCH_USBD_NUM_EPS) {
			regs->ISTR = (uint16_t)~USBD_CTR;
			break;
		}

		epr = regs->EPR[idx];

		if ((epr & USBD_CTR_RX) != 0) {
			udc_wch_usbd_ep_clear_ctr_rx(regs, idx);
			if ((idx == 0) && ((epr & USBD_SETUP) != 0)) {
				setup = true;
				if ((epr & USBD_CTR_TX) != 0) {
					udc_wch_usbd_ep_clear_ctr_tx(regs, idx);
				}
				udc_wch_usbd_capture_setup(dev);
			} else {
				udc_wch_usbd_handle_out(dev, idx);
			}
		}

		if (!setup && ((epr & USBD_CTR_TX) != 0)) {
			udc_wch_usbd_ep_clear_ctr_tx(regs, idx);
			udc_wch_usbd_handle_in(dev, idx);
		}

		if ((epr & (USBD_CTR_RX | USBD_CTR_TX)) == 0) {
			/* Should not happen. Discard all CTR flags to avoid hanging. */
			for (uint8_t i = 0; i < UDC_WCH_USBD_NUM_EPS; i++) {
				udc_wch_usbd_ep_clear_ctr_rx(regs, i);
				udc_wch_usbd_ep_clear_ctr_tx(regs, i);
			}
			break;
		}
	}
}

static void udc_wch_usbd_handle_reset(const struct device *dev)
{
	const struct udc_wch_usbd_config *config = dev->config;
	struct udc_wch_usbd_data *priv = udc_get_private(dev);
	USBD_TypeDef *regs = config->regs;

	priv->setup_pending = false;
	regs->BTABLE = UDC_WCH_USBD_BTABLE;
	udc_wch_usbd_set_tx_addr(0, priv->pma[1][0].addr);
	udc_wch_usbd_set_tx_count(0, 0);
	udc_wch_usbd_set_rx_addr(0, priv->pma[0][0].addr);
	udc_wch_usbd_set_rx_count(0, UDC_WCH_USBD_EP0_MPS);

	for (uint8_t idx = 0; idx < UDC_WCH_USBD_NUM_EPS; idx++) {
		udc_wch_usbd_ep_clear_dtog_rx(regs, idx);
		udc_wch_usbd_ep_clear_dtog_tx(regs, idx);
		udc_wch_usbd_ep_clear_ctr_rx(regs, idx);
		udc_wch_usbd_ep_clear_ctr_tx(regs, idx);
	}

	udc_wch_usbd_ep_set_type(regs, 0, UDC_WCH_USBD_EP_TYPE_CONTROL);
	udc_wch_usbd_ep_set_addr(regs, 0, 0);
	udc_wch_usbd_ep_set_tx_status(regs, 0, UDC_WCH_USBD_TX_NAK);
	udc_wch_usbd_ep_set_rx_status(regs, 0, UDC_WCH_USBD_RX_VALID);

	for (uint8_t idx = 1; idx < UDC_WCH_USBD_NUM_EPS; idx++) {
		udc_wch_usbd_ep_set_tx_status(regs, idx, UDC_WCH_USBD_TX_DIS);
		udc_wch_usbd_ep_set_rx_status(regs, idx, UDC_WCH_USBD_RX_DIS);
	}

	regs->DADDR = USBD_EF;
	regs->CNTR &= ~USBD_FSUP;

	for (uint8_t idx = 0; idx < UDC_WCH_USBD_NUM_EPS; idx++) {
		struct udc_ep_config *cfg_in = udc_get_ep_cfg(dev, USB_EP_DIR_IN | idx);
		struct udc_ep_config *cfg_out = udc_get_ep_cfg(dev, USB_EP_DIR_OUT | idx);

		if (cfg_in != NULL) {
			udc_ep_set_busy(cfg_in, false);
		}

		if (cfg_out != NULL) {
			udc_ep_set_busy(cfg_out, false);
		}
	}
}

static void udc_wch_usbd_isr_handler(const struct device *dev)
{
	const struct udc_wch_usbd_config *config = dev->config;
	USBD_TypeDef *regs = config->regs;
	uint32_t istr = regs->ISTR;

	if ((istr & USBD_RESET) != 0) {
		regs->ISTR = (uint16_t)~USBD_RESET;
		udc_wch_usbd_handle_reset(dev);
		udc_submit_event(dev, UDC_EVT_RESET, 0);
	}

	if ((istr & USBD_CTR) != 0) {
		udc_wch_usbd_handle_ctr(dev);
	}

	if ((istr & USBD_SUSP) != 0) {
		regs->CNTR |= USBD_FSUP;
		regs->ISTR = (uint16_t)~USBD_SUSP;
		udc_set_suspended(dev, true);
		udc_submit_event(dev, UDC_EVT_SUSPEND, 0);
	}

	if ((istr & USBD_WKUP) != 0) {
		regs->CNTR &= ~USBD_FSUP;
		regs->ISTR = (uint16_t)~USBD_WKUP;
		udc_set_suspended(dev, false);
		udc_submit_event(dev, UDC_EVT_RESUME, 0);
	}

	if ((istr & USBD_ERR) != 0) {
		regs->ISTR = (uint16_t)~USBD_ERR;
	}

	if ((istr & USBD_PMAOVR) != 0) {
		regs->ISTR = (uint16_t)~USBD_PMAOVR;
		udc_submit_event(dev, UDC_EVT_ERROR, -ENOBUFS);
	}

	if (IS_ENABLED(CONFIG_UDC_ENABLE_SOF) && ((istr & USBD_SOF) != 0)) {
		regs->ISTR = (uint16_t)~USBD_SOF;
		udc_submit_sof_event(dev);
	}
}

static int udc_wch_usbd_ep_enqueue(const struct device *dev, struct udc_ep_config *const cfg,
				   struct net_buf *const buf)
{
	unsigned int key;

	key = irq_lock();
	udc_buf_put(cfg, buf);

	if (cfg->stat.enabled && !cfg->stat.halted) {
		udc_wch_usbd_start_xfer(dev, cfg);
	}

	irq_unlock(key);

	return 0;
}

static int udc_wch_usbd_ep_dequeue(const struct device *dev, struct udc_ep_config *const cfg)
{
	const struct udc_wch_usbd_config *config = dev->config;
	USBD_TypeDef *regs = config->regs;
	const uint8_t idx = USB_EP_GET_IDX(cfg->addr);
	unsigned int key;

	key = irq_lock();

	if (!cfg->stat.halted) {
		if (USB_EP_DIR_IS_IN(cfg->addr)) {
			udc_wch_usbd_ep_set_tx_status(regs, idx, UDC_WCH_USBD_TX_NAK);
		} else {
			udc_wch_usbd_ep_set_rx_status(regs, idx, UDC_WCH_USBD_RX_NAK);
		}
	}

	udc_ep_set_busy(cfg, false);
	udc_ep_cancel_queued(dev, cfg);

	irq_unlock(key);

	return 0;
}

static int udc_wch_usbd_ep_enable(const struct device *dev, struct udc_ep_config *const cfg)
{
	const struct udc_wch_usbd_config *config = dev->config;
	struct udc_wch_usbd_data *priv = udc_get_private(dev);
	USBD_TypeDef *regs = config->regs;
	const uint8_t idx = USB_EP_GET_IDX(cfg->addr);
	const bool dir_in = USB_EP_DIR_IS_IN(cfg->addr);
	const uint8_t dir = dir_in ? 1 : 0;
	unsigned int key;
	int addr;

	if (idx >= UDC_WCH_USBD_NUM_EPS) {
		return -EINVAL;
	}

	key = irq_lock();

	if (priv->pma[dir][idx].size == 0) {
		addr = udc_wch_usbd_pma_alloc(priv, cfg->mps);
		if (addr < 0) {
			irq_unlock(key);
			LOG_ERR("No PMA space for ep 0x%02x", cfg->addr);
			return addr;
		}

		priv->pma[dir][idx].addr = (uint16_t)addr;
		priv->pma[dir][idx].size = (uint16_t)ROUND_UP(cfg->mps, 4);
	}

	udc_wch_usbd_ep_set_type(regs, idx, udc_wch_usbd_ep_type(cfg->attributes));
	udc_wch_usbd_ep_set_addr(regs, idx, idx);

	if (dir_in) {
		udc_wch_usbd_set_tx_addr(idx, priv->pma[dir][idx].addr);
		udc_wch_usbd_set_tx_count(idx, 0);
		udc_wch_usbd_ep_clear_dtog_tx(regs, idx);
		udc_wch_usbd_ep_set_tx_status(regs, idx, UDC_WCH_USBD_TX_NAK);
	} else {
		udc_wch_usbd_set_rx_addr(idx, priv->pma[dir][idx].addr);
		udc_wch_usbd_set_rx_count(idx, cfg->mps);
		udc_wch_usbd_ep_clear_dtog_rx(regs, idx);
		udc_wch_usbd_ep_set_rx_status(
			regs, idx, idx == 0 ? UDC_WCH_USBD_RX_VALID : UDC_WCH_USBD_RX_NAK);
	}

	udc_ep_set_busy(cfg, false);
	irq_unlock(key);

	LOG_DBG("Enable ep 0x%02x mps %u", cfg->addr, cfg->mps);

	return 0;
}

static int udc_wch_usbd_ep_disable(const struct device *dev, struct udc_ep_config *const cfg)
{
	const struct udc_wch_usbd_config *config = dev->config;
	struct udc_wch_usbd_data *priv = udc_get_private(dev);
	USBD_TypeDef *regs = config->regs;
	const uint8_t idx = USB_EP_GET_IDX(cfg->addr);
	const uint8_t dir = UDC_WCH_USBD_EP_DIR_IDX(cfg->addr);
	unsigned int key;

	if (idx >= UDC_WCH_USBD_NUM_EPS) {
		return -EINVAL;
	}

	key = irq_lock();

	if (USB_EP_DIR_IS_IN(cfg->addr)) {
		udc_wch_usbd_ep_set_tx_status(regs, idx, UDC_WCH_USBD_TX_DIS);
	} else {
		udc_wch_usbd_ep_set_rx_status(regs, idx, UDC_WCH_USBD_RX_DIS);
	}

	priv->pma[dir][idx].addr = 0;
	priv->pma[dir][idx].size = 0;
	udc_ep_set_busy(cfg, false);

	irq_unlock(key);

	LOG_DBG("Disable ep 0x%02x", cfg->addr);

	return 0;
}

static int udc_wch_usbd_ep_set_halt(const struct device *dev, struct udc_ep_config *const cfg)
{
	const struct udc_wch_usbd_config *config = dev->config;
	USBD_TypeDef *regs = config->regs;
	const uint8_t idx = USB_EP_GET_IDX(cfg->addr);
	unsigned int key;

	key = irq_lock();

	if (idx == 0) {
		udc_wch_usbd_ep_set_tx_status(regs, idx, UDC_WCH_USBD_TX_STALL);
		udc_wch_usbd_ep_set_rx_status(regs, idx, UDC_WCH_USBD_RX_STALL);
	} else if (USB_EP_DIR_IS_IN(cfg->addr)) {
		udc_wch_usbd_ep_set_tx_status(regs, idx, UDC_WCH_USBD_TX_STALL);
	} else {
		udc_wch_usbd_ep_set_rx_status(regs, idx, UDC_WCH_USBD_RX_STALL);
	}

	cfg->stat.halted = true;

	irq_unlock(key);

	LOG_DBG("Set halt ep 0x%02x", cfg->addr);

	return 0;
}

static int udc_wch_usbd_ep_clear_halt(const struct device *dev, struct udc_ep_config *const cfg)
{
	const struct udc_wch_usbd_config *config = dev->config;
	USBD_TypeDef *regs = config->regs;
	const uint8_t idx = USB_EP_GET_IDX(cfg->addr);
	unsigned int key;

	if (idx == 0) {
		return 0;
	}

	key = irq_lock();

	cfg->stat.halted = false;
	if (USB_EP_DIR_IS_IN(cfg->addr)) {
		udc_wch_usbd_ep_clear_dtog_tx(regs, idx);
		udc_wch_usbd_ep_set_tx_status(regs, idx, UDC_WCH_USBD_TX_NAK);
	} else {
		udc_wch_usbd_ep_clear_dtog_rx(regs, idx);
		udc_wch_usbd_ep_set_rx_status(regs, idx, UDC_WCH_USBD_RX_NAK);
	}

	udc_wch_usbd_start_xfer(dev, cfg);
	irq_unlock(key);

	LOG_DBG("Clear halt ep 0x%02x", cfg->addr);

	return 0;
}

static int udc_wch_usbd_set_address(const struct device *dev, const uint8_t addr)
{
	const struct udc_wch_usbd_config *config = dev->config;
	USBD_TypeDef *regs = config->regs;

	regs->DADDR = USBD_EF | (uint32_t)(addr & USBD_ADD);

	LOG_DBG("Set new address %u for %p", addr, dev);

	return 0;
}

static int udc_wch_usbd_host_wakeup(const struct device *dev)
{
	ARG_UNUSED(dev);

	return -ENOTSUP;
}

static enum udc_bus_speed udc_wch_usbd_device_speed(const struct device *dev)
{
	ARG_UNUSED(dev);

	return UDC_BUS_SPEED_FS;
}

static int udc_wch_usbd_enable(const struct device *dev)
{
	EXTEN->EXTEN_CTR |= EXTEN_USBD_PU_EN;

	LOG_DBG("Enable device %p", dev);

	return 0;
}

static int udc_wch_usbd_disable(const struct device *dev)
{
	EXTEN->EXTEN_CTR &= ~EXTEN_USBD_PU_EN;

	LOG_DBG("Disable device %p", dev);

	return 0;
}

static int udc_wch_usbd_init(const struct device *dev)
{
	const struct udc_wch_usbd_config *config = dev->config;
	struct udc_wch_usbd_data *priv = udc_get_private(dev);
	USBD_TypeDef *regs = config->regs;
	int ret;

	ret = clock_control_on(config->clock_dev,
			       (clock_control_subsys_t *)(uintptr_t)config->clock_id);
	if (ret != 0) {
		LOG_ERR("Failed to enable USBD clock");
		return ret;
	}

	if (!device_is_ready(config->gpio_dev)) {
		LOG_ERR("GPIOA device is not ready");
		return -ENODEV;
	}

	ret = gpio_pin_configure(config->gpio_dev, 11, GPIO_INPUT);
	if (ret != 0) {
		LOG_ERR("Failed to configure USB DM pin");
		return ret;
	}

	ret = gpio_pin_configure(config->gpio_dev, 12, GPIO_INPUT);
	if (ret != 0) {
		LOG_ERR("Failed to configure USB DP pin");
		return ret;
	}

	k_sem_reset(&priv->setup_sem);
	priv->setup_pending = false;
	memset(priv->pma, 0, sizeof(priv->pma));

	/* Keep the device detached until udc_enable() is called. */
	EXTEN->EXTEN_CTR &= ~(EXTEN_USBD_PU_EN | EXTEN_USBD_LS);
	k_msleep(20);

	regs->CNTR = USBD_FRES;
	k_usleep(10);
	regs->CNTR = 0;
	regs->ISTR = 0;
	regs->DADDR = 0;
	regs->BTABLE = UDC_WCH_USBD_BTABLE;

	for (uint8_t idx = 0; idx < UDC_WCH_USBD_NUM_EPS; idx++) {
		udc_wch_usbd_ep_set_type(regs, idx, UDC_WCH_USBD_EP_TYPE_BULK);
		udc_wch_usbd_ep_set_addr(regs, idx, idx);
		udc_wch_usbd_ep_clear_dtog_tx(regs, idx);
		udc_wch_usbd_ep_clear_dtog_rx(regs, idx);
		udc_wch_usbd_ep_clear_ctr_rx(regs, idx);
		udc_wch_usbd_ep_clear_ctr_tx(regs, idx);
		udc_wch_usbd_ep_set_tx_status(regs, idx, UDC_WCH_USBD_TX_DIS);
		udc_wch_usbd_ep_set_rx_status(regs, idx, UDC_WCH_USBD_RX_DIS);
	}

	regs->ISTR = 0;

	regs->CNTR = USBD_CTRM | USBD_RESETM | USBD_SUSPM | USBD_WKUPM | USBD_ERRM | USBD_PMAOVRM;
	if (IS_ENABLED(CONFIG_UDC_ENABLE_SOF)) {
		regs->CNTR |= USBD_SOFM;
	}

	if (udc_ep_enable_internal(dev, USB_CONTROL_EP_OUT, USB_EP_TYPE_CONTROL,
				   UDC_WCH_USBD_EP0_MPS, 0) != 0) {
		LOG_ERR("Failed to enable control OUT endpoint");
		return -EIO;
	}

	if (udc_ep_enable_internal(dev, USB_CONTROL_EP_IN, USB_EP_TYPE_CONTROL,
				   UDC_WCH_USBD_EP0_MPS, 0) != 0) {
		LOG_ERR("Failed to enable control IN endpoint");
		return -EIO;
	}

	config->irq_enable_func(dev);

	return 0;
}

static int udc_wch_usbd_shutdown(const struct device *dev)
{
	const struct udc_wch_usbd_config *config = dev->config;
	USBD_TypeDef *regs = config->regs;

	if (udc_ep_disable_internal(dev, USB_CONTROL_EP_OUT) != 0) {
		LOG_ERR("Failed to disable control OUT endpoint");
		return -EIO;
	}

	if (udc_ep_disable_internal(dev, USB_CONTROL_EP_IN) != 0) {
		LOG_ERR("Failed to disable control IN endpoint");
		return -EIO;
	}

	EXTEN->EXTEN_CTR &= ~EXTEN_USBD_PU_EN;
	regs->CNTR = 0;
	regs->ISTR = 0;

	return 0;
}

static int udc_wch_usbd_driver_preinit(const struct device *dev)
{
	const struct udc_wch_usbd_config *config = dev->config;
	struct udc_wch_usbd_data *priv = udc_get_private(dev);
	struct udc_data *data = dev->data;
	int err;

	k_mutex_init(&data->mutex);
	k_sem_init(&priv->setup_sem, 0, 1);

	data->caps.rwup = false;
	data->caps.mps0 = UDC_MPS0_64;

	for (size_t i = 0; i < config->num_of_eps; i++) {
		config->ep_cfg_out[i].caps.out = 1;
		if (i == 0) {
			config->ep_cfg_out[i].caps.control = 1;
			config->ep_cfg_out[i].caps.mps = UDC_WCH_USBD_EP0_MPS;
		} else {
			config->ep_cfg_out[i].caps.bulk = 1;
			config->ep_cfg_out[i].caps.interrupt = 1;
			config->ep_cfg_out[i].caps.mps = UDC_WCH_USBD_EP_MPS;
		}

		config->ep_cfg_out[i].addr = USB_EP_DIR_OUT | i;
		err = udc_register_ep(dev, &config->ep_cfg_out[i]);
		if (err != 0) {
			LOG_ERR("Failed to register endpoint");
			return err;
		}
	}

	for (size_t i = 0; i < config->num_of_eps; i++) {
		config->ep_cfg_in[i].caps.in = 1;
		if (i == 0) {
			config->ep_cfg_in[i].caps.control = 1;
			config->ep_cfg_in[i].caps.mps = UDC_WCH_USBD_EP0_MPS;
		} else {
			config->ep_cfg_in[i].caps.bulk = 1;
			config->ep_cfg_in[i].caps.interrupt = 1;
			config->ep_cfg_in[i].caps.mps = UDC_WCH_USBD_EP_MPS;
		}

		config->ep_cfg_in[i].addr = USB_EP_DIR_IN | i;
		err = udc_register_ep(dev, &config->ep_cfg_in[i]);
		if (err != 0) {
			LOG_ERR("Failed to register endpoint");
			return err;
		}
	}

	config->make_thread(dev);
	LOG_INF("Device %p (full-speed)", dev);

	return 0;
}

static void udc_wch_usbd_lock(const struct device *dev)
{
	udc_lock_internal(dev, K_FOREVER);
}

static void udc_wch_usbd_unlock(const struct device *dev)
{
	udc_unlock_internal(dev);
}

static const struct udc_api udc_wch_usbd_api = {
	.lock = udc_wch_usbd_lock,
	.unlock = udc_wch_usbd_unlock,
	.device_speed = udc_wch_usbd_device_speed,
	.init = udc_wch_usbd_init,
	.enable = udc_wch_usbd_enable,
	.disable = udc_wch_usbd_disable,
	.shutdown = udc_wch_usbd_shutdown,
	.set_address = udc_wch_usbd_set_address,
	.host_wakeup = udc_wch_usbd_host_wakeup,
	.ep_enable = udc_wch_usbd_ep_enable,
	.ep_disable = udc_wch_usbd_ep_disable,
	.ep_set_halt = udc_wch_usbd_ep_set_halt,
	.ep_clear_halt = udc_wch_usbd_ep_clear_halt,
	.ep_enqueue = udc_wch_usbd_ep_enqueue,
	.ep_dequeue = udc_wch_usbd_ep_dequeue,
};

#define DT_DRV_COMPAT wch_usbd

#define UDC_WCH_USBD_DEVICE_DEFINE(n)                                                              \
	BUILD_ASSERT(DT_INST_PROP(n, num_bidir_endpoints) <= UDC_WCH_USBD_NUM_EPS);                \
	K_THREAD_STACK_DEFINE(udc_wch_usbd_stack_##n, CONFIG_UDC_WCH_USBD_STACK_SIZE);             \
                                                                                                   \
	static void udc_wch_usbd_thread_##n(void *dev, void *arg1, void *arg2)                     \
	{                                                                                          \
		udc_wch_usbd_thread_handler(dev, arg1, arg2);                                      \
	}                                                                                          \
                                                                                                   \
	static void udc_wch_usbd_make_thread_##n(const struct device *dev)                         \
	{                                                                                          \
		struct udc_wch_usbd_data *priv = udc_get_private(dev);                             \
                                                                                                   \
		k_thread_create(&priv->thread_data, udc_wch_usbd_stack_##n,                        \
				K_THREAD_STACK_SIZEOF(udc_wch_usbd_stack_##n),                     \
				udc_wch_usbd_thread_##n, (void *)dev, NULL, NULL,                  \
				K_PRIO_COOP(CONFIG_UDC_WCH_USBD_THREAD_PRIORITY), K_ESSENTIAL,     \
				K_NO_WAIT);                                                        \
		k_thread_name_set(&priv->thread_data, dev->name);                                  \
	}                                                                                          \
                                                                                                   \
	static struct udc_ep_config ep_cfg_out_##n[DT_INST_PROP(n, num_bidir_endpoints)];          \
	static struct udc_ep_config ep_cfg_in_##n[DT_INST_PROP(n, num_bidir_endpoints)];           \
                                                                                                   \
	static void udc_wch_usbd_irq_enable_func_##n(const struct device *dev)                     \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), udc_wch_usbd_isr_handler,   \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}                                                                                          \
                                                                                                   \
	static const struct udc_wch_usbd_config udc_wch_usbd_config_##n = {                        \
		.regs = (USBD_TypeDef *)DT_INST_REG_ADDR(n),                                       \
		.num_of_eps = DT_INST_PROP(n, num_bidir_endpoints),                                \
		.ep_cfg_in = ep_cfg_in_##n,                                                        \
		.ep_cfg_out = ep_cfg_out_##n,                                                      \
		.make_thread = udc_wch_usbd_make_thread_##n,                                       \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_id = DT_INST_CLOCKS_CELL(n, id),                                            \
		.gpio_dev = DEVICE_DT_GET(DT_NODELABEL(gpioa)),                                    \
		.irq_enable_func = udc_wch_usbd_irq_enable_func_##n,                               \
	};                                                                                         \
                                                                                                   \
	static struct udc_wch_usbd_data udc_priv_##n = {};                                         \
                                                                                                   \
	static struct udc_data udc_data_##n = {                                                    \
		.mutex = Z_MUTEX_INITIALIZER(udc_data_##n.mutex),                                  \
		.priv = &udc_priv_##n,                                                             \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, udc_wch_usbd_driver_preinit, NULL, &udc_data_##n,                 \
			      &udc_wch_usbd_config_##n, POST_KERNEL,                               \
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &udc_wch_usbd_api);

DT_INST_FOREACH_STATUS_OKAY(UDC_WCH_USBD_DEVICE_DEFINE)
