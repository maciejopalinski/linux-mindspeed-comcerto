// SPDX-License-Identifier: GPL-2.0
/*
 * Mindspeed Comcerto 1000 GEMAC (Cadence GEM core) network driver.
 *
 * Datapath model: the c1000 "slow path" — the ARM host drives the GEMAC
 * directly through the admission block (ADM) + scheduler (SCH) with descriptor
 * rings in ARAM. This is the !fast_path_enabled path of the Mindspeed/Zyxel
 * 2.6.33 vendor driver (drivers/net/comcerto/c1000_eth.c + c1000_gemac.c),
 * i.e. no MSP/FPP firmware on the second ARM core.
 *
 *   - GEM core registers at gemac_base + GEM_IP (0xE000). NOTE: this register
 *     bank is shared with the standalone MDIO driver, so NCR.MPE and the
 *     NCFGR MDC divider are preserved here, never overwritten.
 *   - descriptor rings live in ARAM (0x0a00_xxxx); the queue-pointer registers
 *     take ARAM addresses (c1k_aram_addr).
 *   - RX buffers are DDR, software-allocated (GEM_RX_SW_ALLOC). HW sets
 *     GEMRX_OWN in rx_extstatus when a frame has landed; the driver clears it
 *     to hand the slot back, and releases one ADM slot per packet via ADM_PKTDQ.
 *   - TX is submitted to the scheduler via SCH_PACKET_QUEUED.
 *
 * Important: the GEMAC↔ARM FIFO datapath (GEM_FIFO_CTRL/GEM_RX_CTRL DMAIF at
 * 0xD000/0xF000) belongs to the *classic* comcerto_gemac.c driver and is NOT
 * used by the c1000 ADM/scheduler model. Enabling it turns on a second RX
 * datapath that nothing services and wedges the AHB bus.
 */

#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/hex.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/of_net.h>
#include <linux/platform_device.h>
#include <linux/timer.h>

/* ---- block offsets within the EMAC region (base = 0x100d0000) ---- */
#define GEM_IP			0xE000	/* Cadence GEM core (== 0x100de000) */
#define ADM_BLOCK		0x4000	/* admission manager */
#define SCH_BLOCK		0x8000	/* transmit scheduler */

/* ---- GEM core registers (GEM_IP + x) ---- */
#define GEM_NCR			(GEM_IP + 0x00)	/* net control  */
#define GEM_NCFGR		(GEM_IP + 0x04)	/* net config   */
#define GEM_DMA_CONFIG		(GEM_IP + 0x10)
#define GEM_RX_QPTR		(GEM_IP + 0x18)
#define GEM_LADDR1_BOT		(GEM_IP + 0x88)
#define GEM_LADDR1_TOP		(GEM_IP + 0x8C)
#define GEM_QUEUE_BASE0		(GEM_IP + 0x300)

/* NCR bits */
#define GEM_NCR_LB_MAC		BIT(1)	/* MAC-internal local loopback (clock-independent) */
#define GEM_NCR_RE		BIT(2)	/* rx enable */
#define GEM_NCR_TE		BIT(3)	/* tx enable */
#define GEM_NCR_MPE		BIT(4)	/* MDIO enable — owned by the mdio driver */

/* NCFGR bits */
#define GEM_CFGR_FD		BIT(1)		/* full duplex */
#define GEM_CFGR_COPY_ALL	BIT(4)		/* promiscuous */
#define GEM_CFGR_NO_BCAST	BIT(5)		/* set = drop broadcast */
#define GEM_CFGR_1536		BIT(8)		/* accept up to 1536-byte frames */
#define GEM_CFGR_NO_FCS		BIT(17)		/* strip FCS from received frames */
#define GEM_CFGR_MDC_DIV_MASK	(0x7 << 18)	/* owned by the mdio driver */

/* MAC speed/duplex/mode live in the wrapper "GEM_CFG" register (0xF000), not
 * the GEM core. The link to the switch CPU port is fixed RGMII 1G full-duplex,
 * software-configured. Values/offset from the vendor source. */
#define GEM_CFG			0xF000
#define GEM_CFG_MODE_SEL_GEM	BIT(0)
#define GEM_CFG_MODE_RGMII	(0 << 1)
#define GEM_CFG_DUPLEX_SEL_GEM	BIT(8)
#define GEM_CFG_DUPLEX_FULL	BIT(9)
#define GEM_CFG_SPEED_SEL_GEM	BIT(11)
#define GEM_CFG_SPEED_1G	(2 << 12)
#define GEM_CFG_1G_FD		(GEM_CFG_MODE_SEL_GEM | GEM_CFG_MODE_RGMII | \
				 GEM_CFG_DUPLEX_SEL_GEM | GEM_CFG_DUPLEX_FULL | \
				 GEM_CFG_SPEED_SEL_GEM | GEM_CFG_SPEED_1G)
/* NOTE: GEM_CFG bit17 is a wrapper/line loopback that needs the RGMII receive
 * clock, so it can't circulate without a switch/PHY link. For a standalone
 * datapath test use the GEM core's MAC-internal local loopback (NCR bit1). */

/* ---- admission block (ADM_BLOCK + x) ---- */
#define ADM_PKTDQ		0x04
#define ADM_CNFG		0x08
#define ADM_CONTROL		0x0C
#define ADM_QUEUEDEPTH		0x80
#define ADM_QFULLTHR		0x88
#define ADM_QDROPMAXTHR		0x8C	/* RED drop thresholds: 0 => drop everything */
#define ADM_QDROPMINTHR		0x90
#define ADM_DECAYTIMER		0x98
#define ADM_BATCHINTRPKTCNT	0x100
#define ADM_BATCHINTRPKTTHRES	0x104	/* assert the RX interrupt after N packets */
#define ADM_BATCHINTRTIMERINIT	0x10C
#define ADM_BATCHINTRSTAT	0x110	/* write 0x3 to clear the batch interrupt */

/* ---- scheduler block (SCH_BLOCK + x) ---- */
#define SCH_CONTROL		0x04
#define SCH_PACKET_QUEUED	0x08

/* ---- descriptors (exactly as the vendor lays them out) ---- */
struct c1k_rxdesc {
	u32 rx_data;		/* bus address of the DDR buffer */
	u32 rx_status;		/* length [11:0], GEMRX_WRAP; written by HW */
	u32 rx_extstatus;	/* GEMRX_OWN etc.; HW sets OWN on completion */
	u32 pad;
};
struct c1k_txdesc {
	u32 txdata;		/* bus address of the DDR buffer */
	u32 txctl;		/* length / control */
};

#define GEMRX_OWN		BIT(15)		/* in rx_extstatus */
#define GEMRX_WRAP		BIT(28)		/* in rx_status (last desc) */
#define RX_STA_LEN_MASK		0xfff

#define GEMTX_USED		BIT(31)		/* set = owned by SW/free */
#define GEMTX_WRAP		BIT(30)		/* last ring descriptor; HW wraps to base */
#define GEMTX_FCS		BIT(24)		/* append FCS */
#define GEMTX_LAST		BIT(15)		/* last buffer of the frame */

/* Rings live in the 12 KB ARAM window; RX buffers themselves are in DDR. */
#define RX_RING		128
#define TX_RING		64
#define RX_BUF_SIZE	2048

/* Bring-up: loop TX straight back into RX inside the MAC, to validate the
 * ring/ADM/SCH/DMA path without the switch or a PHY. */
static bool loopback;
module_param(loopback, bool, 0444);
MODULE_PARM_DESC(loopback, "GEM internal MAC loopback for datapath bring-up");

/* Bring-up: skip the RX interrupt entirely (no request_irq, so the batch
 * interrupt can't storm). Inspect the ring by hand with devmem. */
static bool norxirq;
module_param(norxirq, bool, 0444);
MODULE_PARM_DESC(norxirq, "bring-up: don't take the RX interrupt (poll by hand)");

struct c1k_gemac {
	struct net_device	*ndev;
	struct device		*dev;
	void __iomem		*base;		/* EMAC wrapper 0x100d0000 */
	void __iomem		*aram;		/* ioremap of the ARAM ring window */
	dma_addr_t		aram_phys;	/* ARAM bus base of that window */

	struct c1k_rxdesc	*rx_ring;	/* inside ARAM */
	struct c1k_txdesc	*tx_ring;	/* inside ARAM */
	struct sk_buff		*rx_skb[RX_RING];
	dma_addr_t		rx_dma[RX_RING];
	u32			rx_clean;
	u32			tx_head, tx_tail;
	struct sk_buff		*tx_skb[TX_RING];
	dma_addr_t		tx_dma[TX_RING];
	u32			tx_len[TX_RING];
	atomic_t		rx_refill_pending;

	struct napi_struct	napi;
	struct timer_list	tx_timer;
	bool			tx_timer_active;
	int			rx_irq;
};

/* ARAM address the hardware expects for a pointer into our ring window. */
static inline u32 c1k_aram_addr(struct c1k_gemac *gp, void *p)
{
	return gp->aram_phys + ((u8 *)p - (u8 *)gp->aram);
}

/* ---- RX buffer (re)fill: DDR skb, bus-mapped, address into the descriptor.
 * rx_extstatus = 0 hands the slot to HW (OWN clear); HW sets OWN when filled. */
static int c1k_rx_refill(struct c1k_gemac *gp, int i)
{
	struct sk_buff *skb = netdev_alloc_skb(gp->ndev, RX_BUF_SIZE);
	dma_addr_t dma;

	if (!skb)
		return -ENOMEM;

	dma = dma_map_single(gp->dev, skb->data, RX_BUF_SIZE, DMA_FROM_DEVICE);
	if (dma_mapping_error(gp->dev, dma)) {
		dev_kfree_skb(skb);
		return -EIO;
	}

	gp->rx_skb[i] = skb;
	gp->rx_dma[i] = dma;
	gp->rx_ring[i].rx_data = dma;
	gp->rx_ring[i].rx_status = (i == RX_RING - 1) ? GEMRX_WRAP : 0;
	gp->rx_ring[i].rx_extstatus = 0;	/* OWN clear -> owned by HW */
	return 0;
}

static void c1k_rx_cleanup(struct c1k_gemac *gp)
{
	int i;

	for (i = 0; i < RX_RING; i++) {
		if (!gp->rx_skb[i])
			continue;

		dma_unmap_single(gp->dev, gp->rx_dma[i], RX_BUF_SIZE,
				 DMA_FROM_DEVICE);
		dev_kfree_skb(gp->rx_skb[i]);
		gp->rx_skb[i] = NULL;
	}
}

/* ---- hardware init: the vendor c1000 slow-path sequence ---- */
static int c1k_hw_init(struct c1k_gemac *gp)
{
	const u8 *mac = gp->ndev->dev_addr;
	u32 ncfgr, dma_cfg;
	int i, ret;

	/* Allocate every RX buffer before exposing the ring to the hardware. */
	for (i = 0; i < RX_RING; i++) {
		ret = c1k_rx_refill(gp, i);
		if (ret) {
			c1k_rx_cleanup(gp);
			return ret;
		}
	}
	atomic_set(&gp->rx_refill_pending, 0);

	/* 1. MAC link mode: fixed RGMII 1G full-duplex to the switch CPU port. */
	writel(GEM_CFG_1G_FD, gp->base + GEM_CFG);

	/* 2. GEM core config. Preserve the MDC divider (owned by the mdio
	 * driver that shares this register bank). COPY_ALL = promiscuous, which
	 * bring-up needs and the DSA master will need anyway; NO_FCS strips the
	 * CRC; 1536 accepts tagged frames. */
	ncfgr  = readl(gp->base + GEM_NCFGR) & GEM_CFGR_MDC_DIV_MASK;
	ncfgr |= GEM_CFGR_FD | GEM_CFGR_1536 | GEM_CFGR_NO_FCS | GEM_CFGR_COPY_ALL;
	writel(ncfgr, gp->base + GEM_NCFGR);

	/* station address (used when promiscuous is later turned off) */
	writel(mac[0] | mac[1] << 8 | mac[2] << 16 | mac[3] << 24,
	       gp->base + GEM_LADDR1_BOT);
	writel(mac[4] | mac[5] << 8, gp->base + GEM_LADDR1_TOP);

	/* 3. DMA config: enable scheduler (bits 31,12) + admittance manager,
	 * 2 KB RX buffers, INCR16 bursts, software RX-buffer ownership. */
	dma_cfg  = readl(gp->base + GEM_DMA_CONFIG);
	dma_cfg |=  (1UL << 31) | (1UL << 12);	/* enable scheduler */
	dma_cfg &= ~((1UL << 26) | (1UL << 25));
	dma_cfg &= ~0x00FF001FUL;		/* clear admittance-manager field */
	dma_cfg |=  0x00200000UL;		/* RX buffer size 2048 */
	dma_cfg |=  0x00000010UL;		/* INCR16 AHB bursts */
	dma_cfg |=  (1UL << 25);		/* GEM_RX_SW_ALLOC */
	writel(dma_cfg, gp->base + GEM_DMA_CONFIG);

	/* 4. Descriptor rings in ARAM. Fill RX with buffers BEFORE the datapath
	 * comes on. */
	gp->rx_clean = 0;
	for (i = 0; i < TX_RING; i++) {
		gp->tx_ring[i].txdata = 0;
		gp->tx_ring[i].txctl  = GEMTX_USED;
	}
	gp->tx_head = gp->tx_tail = 0;
	writel(c1k_aram_addr(gp, gp->rx_ring), gp->base + GEM_RX_QPTR);
	writel(c1k_aram_addr(gp, gp->tx_ring), gp->base + GEM_QUEUE_BASE0);

	/* 5. Scheduler on, then drain any stale admission-block entries. Safe
	 * now the scheduler/ADM are clocked (DMA_CONFIG bits 31/12 above). */
	writel(0x3, gp->base + SCH_BLOCK + SCH_CONTROL);
	for (i = 0; i < 65536 && readl(gp->base + ADM_BLOCK + ADM_QUEUEDEPTH); i++)
		writel(0, gp->base + ADM_BLOCK + ADM_PKTDQ);

	/* 6. Admission-block config, in the vendor's order. The RED drop
	 * thresholds are the ones the vendor sets at probe — without them they
	 * are 0, so the ADM drops every packet and QUEUEDEPTH never moves.
	 * Thresholds are in <<8 fixed-point averaged-queue-depth units. */
	writel(RX_RING - 2,	gp->base + ADM_BLOCK + ADM_QFULLTHR);
	/* Disable RED early-drop: put both drop thresholds far above the largest
	 * possible averaged queue depth (RX_RING << 8) so the admission block
	 * never probabilistically discards. A plain NIC wants no QoS drop — only
	 * QFULLTHR tail-drop when the ring genuinely fills. Low thresholds were
	 * making the ADM drop ~most RX (~150 ms/packet admit) then jam. The
	 * magnitudes are the vendor's 512-ring values, known to fit the field. */
	writel(0x0007c800,	gp->base + ADM_BLOCK + ADM_QDROPMAXTHR);
	writel(0x0007b000,	gp->base + ADM_BLOCK + ADM_QDROPMINTHR);
	writel(500 * 125,	gp->base + ADM_BLOCK + ADM_BATCHINTRTIMERINIT);
	writel(1,		gp->base + ADM_BLOCK + ADM_BATCHINTRPKTTHRES);
	writel(0x84210030,	gp->base + ADM_BLOCK + ADM_CNFG);
	writel(0x000000aa,	gp->base + ADM_BLOCK + ADM_DECAYTIMER);
	writel(0,		gp->base + ADM_BLOCK + ADM_BATCHINTRPKTCNT);
	writel(0x7F,		gp->base + ADM_BLOCK + ADM_CONTROL);

	/* 7. Enable RX + TX in the GEM core, preserving the MDIO MPE bit.
	 * For bring-up, GEM_LB_MAC loops TX straight back into RX inside the
	 * MAC, off the TX clock — no switch/PHY link needed. */
	writel(readl(gp->base + GEM_NCR) | GEM_NCR_RE | GEM_NCR_TE |
	       (loopback ? GEM_NCR_LB_MAC : 0),
	       gp->base + GEM_NCR);

	netdev_info(gp->ndev, "gemac datapath up%s\n",
		    loopback ? " (MAC loopback)" : "");
	return 0;
}

/* ---- TX completion reclaim: HW sets GEMTX_USED when a descriptor is done ---- */
static void c1k_tx_reclaim(struct c1k_gemac *gp)
{
	while (gp->tx_tail != gp->tx_head) {
		u32 i = gp->tx_tail % TX_RING;

		if (!(gp->tx_ring[i].txctl & GEMTX_USED))
			break;	/* still owned by HW */

		dma_unmap_single(gp->dev, gp->tx_dma[i], gp->tx_len[i],
				 DMA_TO_DEVICE);
		dev_consume_skb_any(gp->tx_skb[i]);
		gp->tx_skb[i] = NULL;
		gp->tx_tail++;
	}

	/* a full ring stops the queue; wake it once space frees */
	if (netif_queue_stopped(gp->ndev) &&
	    gp->tx_head - gp->tx_tail < TX_RING)
		netif_wake_queue(gp->ndev);
}

static void c1k_tx_timer(struct timer_list *timer)
{
	struct c1k_gemac *gp = timer_container_of(gp, timer, tx_timer);

	netif_tx_lock(gp->ndev);
	c1k_tx_reclaim(gp);
	if (atomic_read(&gp->rx_refill_pending) &&
	    napi_schedule_prep(&gp->napi))
		__napi_schedule(&gp->napi);
	if (READ_ONCE(gp->tx_timer_active) &&
	    (gp->tx_head != gp->tx_tail ||
	     atomic_read(&gp->rx_refill_pending)))
		mod_timer(&gp->tx_timer, jiffies + 1);
	netif_tx_unlock(gp->ndev);
}

/* ---- TX ---- */
static netdev_tx_t c1k_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct c1k_gemac *gp = netdev_priv(ndev);
	u32 i = gp->tx_head % TX_RING;
	dma_addr_t dma;

	c1k_tx_reclaim(gp);

	if (gp->tx_head - gp->tx_tail >= TX_RING) {
		netif_stop_queue(ndev);
		return NETDEV_TX_BUSY;
	}

	dma = dma_map_single(gp->dev, skb->data, skb->len, DMA_TO_DEVICE);
	if (dma_mapping_error(gp->dev, dma)) {
		dev_kfree_skb_any(skb);
		ndev->stats.tx_dropped++;
		return NETDEV_TX_OK;
	}

	gp->tx_skb[i] = skb;
	gp->tx_dma[i] = dma;
	gp->tx_len[i] = skb->len;
	gp->tx_ring[i].txdata = dma;
	/* USED clear hands it to HW; WRAP on the last descriptor makes the HW
	 * return to QUEUE_BASE0 instead of running off the end of the ring. */
	gp->tx_ring[i].txctl  = skb->len | GEMTX_LAST | GEMTX_FCS |
				(i == TX_RING - 1 ? GEMTX_WRAP : 0);
	wmb();

	/* submit to the scheduler */
	writel(skb->len, gp->base + SCH_BLOCK + SCH_PACKET_QUEUED);

	gp->tx_head++;
	ndev->stats.tx_packets++;
	ndev->stats.tx_bytes += skb->len;
	mod_timer(&gp->tx_timer, jiffies + 1);
	return NETDEV_TX_OK;
}

/* ---- RX NAPI poll ---- */
static int c1k_poll(struct napi_struct *napi, int budget)
{
	struct c1k_gemac *gp = container_of(napi, struct c1k_gemac, napi);
	int done = 0, i;

	/* Reclaim on RX activity as well as the TX timer. */
	netif_tx_lock(gp->ndev);
	c1k_tx_reclaim(gp);
	netif_tx_unlock(gp->ndev);

	for (i = 0; i < RX_RING; i++) {
		if (gp->rx_skb[i])
			continue;

		if (!c1k_rx_refill(gp, i))
			atomic_dec(&gp->rx_refill_pending);
	}

	while (done < budget) {
		u32 i = gp->rx_clean % RX_RING;
		struct c1k_rxdesc *d = &gp->rx_ring[i];
		struct sk_buff *skb;
		u32 len;

		/* HW sets OWN when a frame has landed */
		if (!(d->rx_extstatus & GEMRX_OWN))
			break;

		len = (d->rx_status & RX_STA_LEN_MASK);
		dma_unmap_single(gp->dev, gp->rx_dma[i], RX_BUF_SIZE,
				 DMA_FROM_DEVICE);
		skb = gp->rx_skb[i];
		gp->rx_skb[i] = NULL;

		if (len && len <= RX_BUF_SIZE) {
			skb_put(skb, len);
			skb->protocol = eth_type_trans(skb, gp->ndev);
			napi_gro_receive(napi, skb);
			gp->ndev->stats.rx_packets++;
			gp->ndev->stats.rx_bytes += len;
		} else {
			dev_kfree_skb(skb);
		}

		/* release one slot back to the admission block, then refill */
		writel(len, gp->base + ADM_BLOCK + ADM_PKTDQ);
		if (c1k_rx_refill(gp, i)) {
			gp->rx_ring[i].rx_data = 0;
			gp->rx_ring[i].rx_status =
				(i == RX_RING - 1) ? GEMRX_WRAP : 0;
			gp->rx_ring[i].rx_extstatus = GEMRX_OWN;
			atomic_inc(&gp->rx_refill_pending);
			dev_err_ratelimited(gp->dev,
					    "RX buffer refill failed; retrying\n");
			mod_timer(&gp->tx_timer, jiffies + 1);
		}
		gp->rx_clean++;
		done++;
	}

	if (done < budget) {
		napi_complete_done(napi, done);
		/* Clear the batch counter + timer status ONLY now that the ring
		 * is drained, then re-enable the IRQ (vendor order). Clearing it
		 * earlier — in the ISR — resets the ADM's queue accounting while
		 * frames are still queued and wedges RX after a short burst. */
		writel(0x3, gp->base + ADM_BLOCK + ADM_BATCHINTRSTAT);
		if (!norxirq)
			enable_irq(gp->rx_irq);
	}
	return done;
}

static irqreturn_t c1k_rx_isr(int irq, void *dev_id)
{
	struct c1k_gemac *gp = dev_id;

	/* Mask and schedule only. Do NOT clear the batch status here — that is
	 * done in the poll once the ring is fully drained. */
	if (napi_schedule_prep(&gp->napi)) {
		disable_irq_nosync(irq);
		__napi_schedule(&gp->napi);
	}
	return IRQ_HANDLED;
}

/* ---- open / stop ---- */
static int c1k_open(struct net_device *ndev)
{
	struct c1k_gemac *gp = netdev_priv(ndev);
	int ret;

	if (!norxirq) {
		ret = request_irq(gp->rx_irq, c1k_rx_isr, 0, "c1k-gemac-rx", gp);
		if (ret)
			return ret;
	}

	timer_setup(&gp->tx_timer, c1k_tx_timer, 0);
	WRITE_ONCE(gp->tx_timer_active, true);
	napi_enable(&gp->napi);
	ret = c1k_hw_init(gp);
	if (ret) {
		WRITE_ONCE(gp->tx_timer_active, false);
		timer_shutdown_sync(&gp->tx_timer);
		napi_disable(&gp->napi);
		if (!norxirq)
			free_irq(gp->rx_irq, gp);
		return ret;
	}
	netif_start_queue(ndev);
	netif_carrier_on(ndev);		/* fixed link to the switch CPU port */
	return 0;
}

static int c1k_stop(struct net_device *ndev)
{
	struct c1k_gemac *gp = netdev_priv(ndev);

	netif_stop_queue(ndev);
	netif_tx_lock(ndev);
	WRITE_ONCE(gp->tx_timer_active, false);
	netif_tx_unlock(ndev);
	timer_shutdown_sync(&gp->tx_timer);
	napi_disable(&gp->napi);

	/* disable RX/TX, preserve the MDIO MPE bit */
	writel(readl(gp->base + GEM_NCR) & ~(GEM_NCR_RE | GEM_NCR_TE),
	       gp->base + GEM_NCR);

	if (!norxirq)
		free_irq(gp->rx_irq, gp);

	/* free ring buffers */
	c1k_rx_cleanup(gp);
	c1k_tx_reclaim(gp);
	return 0;
}

static const struct net_device_ops c1k_netdev_ops = {
	.ndo_open		= c1k_open,
	.ndo_stop		= c1k_stop,
	.ndo_start_xmit		= c1k_xmit,
	.ndo_set_mac_address	= eth_mac_addr,
	.ndo_validate_addr	= eth_validate_addr,
};

/* ---- MAC address ---- */

/* Read a "mac-base" cell holding text like "00:11:22:33:44:55", which the
 * generic helper does not handle. The cell argument is added to the address. */
static int c1k_get_ascii_mac(struct device *dev, u8 *addr)
{
	char str[3 * ETH_ALEN] = "";
	struct of_phandle_args args;
	struct nvmem_cell *cell;
	int index, ret;
	size_t len;
	void *buf;

	cell = nvmem_cell_get(dev, "mac-address");
	if (IS_ERR(cell))
		return PTR_ERR(cell);
	buf = nvmem_cell_read(cell, &len);
	nvmem_cell_put(cell);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	if (len == sizeof(str) - 1)
		memcpy(str, buf, len);
	kfree(buf);
	if (!mac_pton(str, addr))
		return -EINVAL;

	index = of_property_match_string(dev->of_node, "nvmem-cell-names",
					 "mac-address");
	ret = of_parse_phandle_with_optional_args(dev->of_node, "nvmem-cells",
						  "#nvmem-cell-cells", index,
						  &args);
	if (ret)
		return ret;
	of_node_put(args.np);
	if (args.args_count)
		eth_addr_add(addr, args.args[0]);

	return is_valid_ether_addr(addr) ? 0 : -EINVAL;
}

static int c1k_set_mac(struct net_device *ndev, struct device *dev)
{
	u8 addr[ETH_ALEN];
	int ret;

	ret = of_get_ethdev_address(dev->of_node, ndev);
	if (!ret)
		return 0;

	ret = c1k_get_ascii_mac(dev, addr);
	/* The flash may not be there yet, but do not wait for it forever. */
	if (ret == -EPROBE_DEFER)
		ret = driver_deferred_probe_check_state(dev);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret) {
		eth_hw_addr_random(ndev);
		dev_warn(dev, "no MAC address (%d), using random %pM\n", ret,
			 ndev->dev_addr);
		return 0;
	}

	eth_hw_addr_set(ndev, addr);
	return 0;
}

static int c1k_gemac_probe(struct platform_device *pdev)
{
	struct net_device *ndev;
	struct c1k_gemac *gp;
	struct resource *aram_res;
	int ret;

	ndev = devm_alloc_etherdev(&pdev->dev, sizeof(*gp));
	if (!ndev)
		return -ENOMEM;
	SET_NETDEV_DEV(ndev, &pdev->dev);
	gp = netdev_priv(ndev);
	gp->ndev = ndev;
	gp->dev = &pdev->dev;

	gp->base = devm_platform_ioremap_resource(pdev, 0);	/* reg[0]: EMAC */
	if (IS_ERR(gp->base))
		return PTR_ERR(gp->base);

	/* reg[1] is the ARAM ring window */
	aram_res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (!aram_res)
		return -EINVAL;
	gp->aram_phys = aram_res->start;
	gp->aram = devm_ioremap(&pdev->dev, aram_res->start,
				resource_size(aram_res));
	if (!gp->aram)
		return -ENOMEM;

	/* carve the rings out of the ARAM window */
	gp->rx_ring = (void *)gp->aram;
	gp->tx_ring = (void *)(gp->aram + RX_RING * sizeof(struct c1k_rxdesc));

	gp->rx_irq = platform_get_irq_byname(pdev, "rx");	/* the ADM batch int */
	if (gp->rx_irq < 0)
		return gp->rx_irq;

	ret = c1k_set_mac(ndev, &pdev->dev);
	if (ret)
		return ret;

	ndev->netdev_ops = &c1k_netdev_ops;
	/* allow the DSA conduit MTU (1500 + 2-byte QCA tag); the MAC accepts up
	 * to 1536-byte frames (NCFGR FRAME_1536), which covers this. */
	ndev->max_mtu = 1516;
	netif_napi_add(ndev, &gp->napi, c1k_poll);

	platform_set_drvdata(pdev, ndev);
	return devm_register_netdev(&pdev->dev, ndev);
}

static const struct of_device_id c1k_gemac_match[] = {
	{ .compatible = "mindspeed,comcerto1000-gemac" },
	{ }
};
MODULE_DEVICE_TABLE(of, c1k_gemac_match);

static struct platform_driver c1k_gemac_driver = {
	.probe	= c1k_gemac_probe,
	.driver	= {
		.name		= "comcerto1000-gemac",
		.of_match_table	= c1k_gemac_match,
	},
};
module_platform_driver(c1k_gemac_driver);

MODULE_DESCRIPTION("Mindspeed Comcerto 1000 GEMAC");
MODULE_LICENSE("GPL");