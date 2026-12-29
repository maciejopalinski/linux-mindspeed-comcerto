// SPDX-License-Identifier: GPL-2.0
/*
 * Mindspeed Comcerto 1000 voice processor (MSP)
 *
 * The second ARM core runs Mindspeed's voice firmware, which owns the TDM bus.
 * It is loaded into the RAM below Linux and exchanges Ethernet frames with
 * Linux: control messages (ethertype 0x889b) and voice packets. So it is a
 * network interface here; the core runs while the interface is up.
 *
 * Frames are passed through descriptors in that RAM. Free descriptors are kept
 * in a list and the used ones in two queues, all with their heads in ARAM and
 * guarded by hardware locks. Layouts are from the Mindspeed 2.6.33 sources.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/elf.h>
#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define MSP_FIRMWARE		"mindspeed/comcerto1000-msp.axf"

/* Clock controller */
#define CLK_PWR_DWN		0x40
#define CLK_PWR_DWN_ARM1	BIT(10)
#define BLOCK_RESET		0x100
#define BLOCK_RESET_ARM1	BIT(1)		/* active low */

/* Interrupt controller: raise an interrupt, bank 0 */
#define INTC_SET_STATUS		0x04
#define INTC_PTP1		BIT(2)		/* Linux to MSP */

/* Reading a lock through this ARAM alias takes it; bit 0 set: was taken */
#define ARAM_LOCK_TAKEN		BIT(0)

/* Start of the RAM, where the core begins: jump to the address at 0x20 */
#define MSP_VECTOR_JUMP		0xe59ff018	/* ldr pc, [pc, #24] */
#define MSP_VECTOR_ENTRY	0x20

/* Status block, the "msp_proc" section of the firmware */
#define INFO_VERSION		0x10
#define INFO_VERSION_LEN	32
#define INFO_TX_QUEUE		0x40
#define INFO_RX_QUEUE		0x44
#define INFO_FREE_LIST		0x48
#define INFO_READY		0x70
#define INFO_HEARTBEAT		0x74
#define INFO_ALERTS		0x78
#define INFO_ALERT_LOG		0x80
#define INFO_SIZE		0x84

#define ALERT_SIZE		0x18
#define ALERT_LOG_ENTRIES	20
#define ALERT_CRASH		BIT(15)

/* Queue head */
#define QUEUE_STORAGE		0x00
#define QUEUE_LOCK		0x08
#define QUEUE_GET		0x0a
#define QUEUE_PUT		0x0c
#define QUEUE_ENTRIES		0x0e
#define QUEUE_HEAD_SIZE		0x10

/* Free list head */
#define LIST_LOCK		0x00
#define LIST_FIRST		0x04
#define LIST_HEAD_SIZE		0x20

/* Descriptor; the first word links it while it is free */
#define DESC_NEXT		0x00
#define DESC_STATUS		0x08
#define DESC_LENGTH		0x30
#define DESC_OFFSET		0x32
#define DESC_PROTOCOL		0x34
#define DESC_PROTOCOL_ETH	1
#define DESC_LIST		0x3c
#define DESC_PAYLOAD		0x4c
#define DESC_SIZE		0x50

#define MSP_MAX_FRAME		1536

struct msp_queue {
	void __iomem *head;
	void __iomem *storage;
	u16 entries;
};

struct msp {
	struct device *dev;
	struct net_device *ndev;
	struct napi_struct napi;
	void __iomem *ram;
	void __iomem *aram;
	void __iomem *locks;
	struct resource *ram_res;
	struct resource *aram_res;
	struct regmap *clk;
	struct regmap *intc;
	int irq;

	void __iomem *info;
	spinlock_t lock;		/* hardware locks and queue access */
	struct msp_queue tx, rx;
	u32 tx_list;
	struct delayed_work watch;
	u32 alerts;
};

/* Every address below comes from the firmware, so check it. */
static void __iomem *msp_map(void __iomem *base, const struct resource *res,
			     u32 addr, size_t size)
{
	if (!IS_ALIGNED(addr, 4) || addr < res->start || addr > res->end ||
	    size > res->end - addr + 1)
		return NULL;
	return base + (addr - res->start);
}

static void __iomem *msp_ram(struct msp *msp, u32 addr, size_t size)
{
	return msp_map(msp->ram, msp->ram_res, addr, size);
}

static void __iomem *msp_aram(struct msp *msp, u32 addr, size_t size)
{
	return msp_map(msp->aram, msp->aram_res, addr, size);
}

static u32 msp_ram_addr(struct msp *msp, void __iomem *p)
{
	return msp->ram_res->start + (p - msp->ram);
}

/* The other core holds these for a few instructions only, unless it died. */
static bool msp_lock(struct msp *msp, void __iomem *lock)
{
	void __iomem *alias = msp->locks + (lock - msp->aram);
	u32 val;

	return !readl_poll_timeout_atomic(alias, val, !(val & ARAM_LOCK_TAKEN),
					  0, 100);
}

static void msp_unlock(void __iomem *lock)
{
	writeb(0, lock);
}

static void __iomem *msp_desc_alloc(struct msp *msp, u32 list)
{
	void __iomem *head = msp_aram(msp, list, LIST_HEAD_SIZE);
	void __iomem *desc = NULL;
	u32 first;

	if (!head || !msp_lock(msp, head + LIST_LOCK))
		return NULL;
	first = readl(head + LIST_FIRST);
	if (first)
		desc = msp_ram(msp, first, DESC_SIZE);
	if (desc)
		writel(readl(desc + DESC_NEXT), head + LIST_FIRST);
	msp_unlock(head + LIST_LOCK);
	return desc;
}

static void msp_desc_free(struct msp *msp, u32 list, void __iomem *desc)
{
	void __iomem *head = msp_aram(msp, list, LIST_HEAD_SIZE);

	if (!head || !msp_lock(msp, head + LIST_LOCK))
		return;
	writel(readl(head + LIST_FIRST), desc + DESC_NEXT);
	writel(msp_ram_addr(msp, desc), head + LIST_FIRST);
	msp_unlock(head + LIST_LOCK);
}

static bool msp_enqueue(struct msp *msp, struct msp_queue *q, void __iomem *desc)
{
	u16 put, next;
	bool ok;

	if (!msp_lock(msp, q->head + QUEUE_LOCK))
		return false;
	put = readw(q->head + QUEUE_PUT);
	next = put + 1 >= q->entries ? 0 : put + 1;
	ok = put < q->entries && next != readw(q->head + QUEUE_GET);
	if (ok) {
		writel(msp_ram_addr(msp, desc), q->storage + put * 4);
		writew(next, q->head + QUEUE_PUT);
	}
	msp_unlock(q->head + QUEUE_LOCK);
	return ok;
}

static bool msp_queue_empty(struct msp_queue *q)
{
	return readw(q->head + QUEUE_GET) == readw(q->head + QUEUE_PUT);
}

/* Returns the address of the next descriptor, 0 if there is none */
static u32 msp_dequeue(struct msp *msp, struct msp_queue *q)
{
	u32 addr = 0;
	u16 get;

	if (!msp_lock(msp, q->head + QUEUE_LOCK))
		return 0;
	get = readw(q->head + QUEUE_GET);
	if (get < q->entries && get != readw(q->head + QUEUE_PUT)) {
		addr = readl(q->storage + get * 4);
		writew(get + 1 >= q->entries ? 0 : get + 1, q->head + QUEUE_GET);
	}
	msp_unlock(q->head + QUEUE_LOCK);
	return addr;
}

static netdev_tx_t msp_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct msp *msp = netdev_priv(ndev);
	void __iomem *desc, *buf;
	bool ok = false;

	if (skb_linearize(skb) || skb->len > MSP_MAX_FRAME)
		goto out;

	scoped_guard(spinlock_irqsave, &msp->lock) {
		desc = msp_desc_alloc(msp, msp->tx_list);
		if (!desc)
			break;
		buf = msp_ram(msp, readl(desc + DESC_PAYLOAD),
			      NET_IP_ALIGN + skb->len);
		if (buf) {
			memcpy_toio(buf + NET_IP_ALIGN, skb->data, skb->len);
			writel(0, desc + DESC_NEXT);
			writel(0, desc + DESC_STATUS);
			writew(skb->len, desc + DESC_LENGTH);
			writew(NET_IP_ALIGN, desc + DESC_OFFSET);
			writew(DESC_PROTOCOL_ETH, desc + DESC_PROTOCOL);
			ok = msp_enqueue(msp, &msp->tx, desc);
		}
		if (!ok)
			msp_desc_free(msp, msp->tx_list, desc);
	}
	if (ok)
		regmap_write(msp->intc, INTC_SET_STATUS, INTC_PTP1);
out:
	if (ok) {
		ndev->stats.tx_packets++;
		ndev->stats.tx_bytes += skb->len;
	} else {
		ndev->stats.tx_dropped++;
	}
	dev_kfree_skb_any(skb);
	return NETDEV_TX_OK;
}

static void msp_receive(struct msp *msp, void __iomem *desc)
{
	unsigned int len = readw(desc + DESC_LENGTH);
	unsigned int offset = readw(desc + DESC_OFFSET);
	struct net_device *ndev = msp->ndev;
	void __iomem *buf;
	struct sk_buff *skb;

	buf = msp_ram(msp, readl(desc + DESC_PAYLOAD), offset + len);
	if (!buf || len < ETH_HLEN || len > MSP_MAX_FRAME) {
		ndev->stats.rx_errors++;
		return;
	}
	skb = napi_alloc_skb(&msp->napi, len);
	if (!skb) {
		ndev->stats.rx_dropped++;
		return;
	}
	memcpy_fromio(skb_put(skb, len), buf + offset, len);
	skb->protocol = eth_type_trans(skb, ndev);
	ndev->stats.rx_packets++;
	ndev->stats.rx_bytes += len;
	netif_receive_skb(skb);
}

static int msp_poll(struct napi_struct *napi, int budget)
{
	struct msp *msp = container_of(napi, struct msp, napi);
	void __iomem *desc;
	int done = 0;
	u32 addr;

	while (done < budget) {
		scoped_guard(spinlock_irqsave, &msp->lock)
			addr = msp_dequeue(msp, &msp->rx);
		if (!addr)
			break;
		done++;
		desc = msp_ram(msp, addr, DESC_SIZE);
		if (!desc) {
			msp->ndev->stats.rx_errors++;
			continue;
		}
		msp_receive(msp, desc);
		writel(0, desc + DESC_STATUS);
		scoped_guard(spinlock_irqsave, &msp->lock)
			msp_desc_free(msp, readl(desc + DESC_LIST), desc);
	}

	if (done < budget && napi_complete_done(napi, done)) {
		enable_irq(msp->irq);
		/* The interrupt is not raised again for frames already queued. */
		if (!msp_queue_empty(&msp->rx) && napi_schedule_prep(napi)) {
			disable_irq_nosync(msp->irq);
			__napi_schedule(napi);
		}
	}
	return done;
}

static irqreturn_t msp_interrupt(int irq, void *data)
{
	struct msp *msp = data;

	if (napi_schedule_prep(&msp->napi)) {
		disable_irq_nosync(irq);
		__napi_schedule(&msp->napi);
	}
	return IRQ_HANDLED;
}

static void msp_report_alerts(struct msp *msp)
{
	u32 count = readl(msp->info + INFO_ALERTS);
	void __iomem *log;
	u16 type;

	log = msp_ram(msp, readl(msp->info + INFO_ALERT_LOG),
		      ALERT_SIZE * ALERT_LOG_ENTRIES);
	if (!log || count - msp->alerts > ALERT_LOG_ENTRIES)
		msp->alerts = count;
	for (; msp->alerts != count; msp->alerts++) {
		void __iomem *a = log + ALERT_SIZE *
			min_t(u32, msp->alerts, ALERT_LOG_ENTRIES - 1);

		type = readw(a);
		dev_warn(msp->dev, "firmware %s %#x: channel %u, id %#x, action %#x, from %#x, values %#x %#x\n",
			 type & ALERT_CRASH ? "crash" : "alert", type & 0xff,
			 readw(a + 2), readw(a + 4), readw(a + 6), readl(a + 8),
			 readl(a + 12), readl(a + 16));
	}
}

/* The firmware sets the heartbeat while it runs. */
static void msp_watch(struct work_struct *work)
{
	struct msp *msp = container_of(work, struct msp, watch.work);

	msp_report_alerts(msp);
	if (!readl(msp->info + INFO_HEARTBEAT)) {
		dev_err(msp->dev, "firmware stopped, take %s down and up to restart it\n",
			msp->ndev->name);
		netif_carrier_off(msp->ndev);
		return;
	}
	writel(0, msp->info + INFO_HEARTBEAT);
	schedule_delayed_work(&msp->watch, HZ);
}

static void msp_core_stop(struct msp *msp)
{
	regmap_clear_bits(msp->clk, BLOCK_RESET, BLOCK_RESET_ARM1);
	regmap_set_bits(msp->clk, CLK_PWR_DWN, CLK_PWR_DWN_ARM1);
}

static void msp_core_start(struct msp *msp)
{
	regmap_clear_bits(msp->clk, CLK_PWR_DWN, CLK_PWR_DWN_ARM1);
	regmap_set_bits(msp->clk, BLOCK_RESET, BLOCK_RESET_ARM1);
}

static bool msp_fw_range_ok(const struct firmware *fw, u32 offset, u32 size)
{
	return offset <= fw->size && size <= fw->size - offset;
}

static int msp_load(struct msp *msp, const struct firmware *fw)
{
	const struct elf32_hdr *ehdr = (const void *)fw->data;
	const struct elf32_shdr *shdr, *names;
	void __iomem *dst;
	unsigned int i;
	u32 name;

	if (fw->size < sizeof(*ehdr) ||
	    memcmp(ehdr->e_ident, ELFMAG, SELFMAG) ||
	    ehdr->e_ident[EI_CLASS] != ELFCLASS32 ||
	    ehdr->e_ident[EI_DATA] != ELFDATA2LSB ||
	    ehdr->e_machine != EM_ARM || ehdr->e_type != ET_EXEC ||
	    ehdr->e_shentsize != sizeof(*shdr) ||
	    ehdr->e_shstrndx >= ehdr->e_shnum ||
	    !IS_ALIGNED(ehdr->e_shoff, 4) ||
	    !msp_fw_range_ok(fw, ehdr->e_shoff, ehdr->e_shnum * sizeof(*shdr)) ||
	    !msp_ram(msp, ehdr->e_entry, 4))
		return -EINVAL;

	shdr = (const void *)(fw->data + ehdr->e_shoff);
	names = &shdr[ehdr->e_shstrndx];
	if (!msp_fw_range_ok(fw, names->sh_offset, names->sh_size))
		return -EINVAL;

	msp->info = NULL;
	for (i = 0; i < ehdr->e_shnum; i++, shdr++) {
		if (!(shdr->sh_flags & SHF_ALLOC) || !shdr->sh_size)
			continue;
		dst = msp_ram(msp, shdr->sh_addr, shdr->sh_size);
		if (!dst)
			return -EINVAL;

		if (shdr->sh_type == SHT_PROGBITS) {
			if (!msp_fw_range_ok(fw, shdr->sh_offset, shdr->sh_size))
				return -EINVAL;
			memcpy_toio(dst, fw->data + shdr->sh_offset,
				    shdr->sh_size);
		} else if (shdr->sh_type == SHT_NOBITS) {
			memset_io(dst, 0, shdr->sh_size);
		}

		name = shdr->sh_name;
		if (name < names->sh_size &&
		    names->sh_size - name >= sizeof("msp_proc") &&
		    !memcmp(fw->data + names->sh_offset + name, "msp_proc",
			    sizeof("msp_proc")) && shdr->sh_size >= INFO_SIZE)
			msp->info = dst;
	}
	if (!msp->info)
		return -EINVAL;

	writel(MSP_VECTOR_JUMP, msp->ram);
	writel(ehdr->e_entry, msp->ram + MSP_VECTOR_ENTRY);
	return 0;
}

static int msp_queue_init(struct msp *msp, struct msp_queue *q, u32 addr)
{
	q->head = msp_aram(msp, addr, QUEUE_HEAD_SIZE);
	if (!q->head)
		return -EINVAL;
	q->entries = readw(q->head + QUEUE_ENTRIES);
	q->storage = msp_ram(msp, readl(q->head + QUEUE_STORAGE),
			     q->entries * 4);
	return q->storage && q->entries > 1 ? 0 : -EINVAL;
}

static int msp_open(struct net_device *ndev)
{
	struct msp *msp = netdev_priv(ndev);
	char version[INFO_VERSION_LEN + 1] = {};
	const struct firmware *fw;
	u32 val;
	int ret;

	ret = request_firmware(&fw, MSP_FIRMWARE, msp->dev);
	if (ret)
		return ret;

	msp_core_stop(msp);
	ret = msp_load(msp, fw);
	release_firmware(fw);
	if (ret) {
		dev_err(msp->dev, "%s is not valid\n", MSP_FIRMWARE);
		return ret;
	}

	msp_core_start(msp);
	ret = readl_poll_timeout(msp->info + INFO_READY, val, val, 10000,
				 8000000);
	if (ret) {
		dev_err(msp->dev, "firmware did not start\n");
		goto err_stop;
	}

	msp->tx_list = readl(msp->info + INFO_FREE_LIST);
	ret = msp_queue_init(msp, &msp->tx, readl(msp->info + INFO_TX_QUEUE));
	if (!ret)
		ret = msp_queue_init(msp, &msp->rx,
				     readl(msp->info + INFO_RX_QUEUE));
	if (ret || !msp_aram(msp, msp->tx_list, LIST_HEAD_SIZE)) {
		dev_err(msp->dev, "firmware reports invalid queues\n");
		ret = -EPROTO;
		goto err_stop;
	}

	memcpy_fromio(version, msp->info + INFO_VERSION, INFO_VERSION_LEN);
	dev_info(msp->dev, "running %s\n", version);

	napi_enable(&msp->napi);
	ret = request_irq(msp->irq, msp_interrupt, 0, ndev->name, msp);
	if (ret) {
		napi_disable(&msp->napi);
		goto err_stop;
	}

	msp->alerts = 0;
	schedule_delayed_work(&msp->watch, HZ);
	netif_carrier_on(ndev);
	netif_start_queue(ndev);
	regmap_write(msp->intc, INTC_SET_STATUS, INTC_PTP1);
	return 0;

err_stop:
	msp_core_stop(msp);
	return ret;
}

static int msp_stop(struct net_device *ndev)
{
	struct msp *msp = netdev_priv(ndev);

	netif_stop_queue(ndev);
	netif_carrier_off(ndev);
	cancel_delayed_work_sync(&msp->watch);
	napi_disable(&msp->napi);
	free_irq(msp->irq, msp);
	msp_core_stop(msp);
	return 0;
}

static const struct net_device_ops msp_netdev_ops = {
	.ndo_open		= msp_open,
	.ndo_stop		= msp_stop,
	.ndo_start_xmit		= msp_xmit,
	.ndo_set_mac_address	= eth_mac_addr,
	.ndo_validate_addr	= eth_validate_addr,
};

static void __iomem *msp_ioremap(struct platform_device *pdev, const char *name,
				 struct resource **res)
{
	*res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!*res)
		return IOMEM_ERR_PTR(-EINVAL);
	return devm_ioremap_resource(&pdev->dev, *res);
}

static int msp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct net_device *ndev;
	struct resource *locks;
	struct msp *msp;

	ndev = devm_alloc_etherdev(dev, sizeof(*msp));
	if (!ndev)
		return -ENOMEM;
	SET_NETDEV_DEV(ndev, dev);
	platform_set_drvdata(pdev, ndev);
	msp = netdev_priv(ndev);
	msp->dev = dev;
	msp->ndev = ndev;
	spin_lock_init(&msp->lock);
	INIT_DELAYED_WORK(&msp->watch, msp_watch);

	msp->ram = msp_ioremap(pdev, "ram", &msp->ram_res);
	if (IS_ERR(msp->ram))
		return PTR_ERR(msp->ram);
	msp->aram = msp_ioremap(pdev, "aram", &msp->aram_res);
	if (IS_ERR(msp->aram))
		return PTR_ERR(msp->aram);
	msp->locks = msp_ioremap(pdev, "locks", &locks);
	if (IS_ERR(msp->locks))
		return PTR_ERR(msp->locks);
	if (resource_size(locks) < resource_size(msp->aram_res))
		return -EINVAL;

	msp->clk = syscon_regmap_lookup_by_phandle(dev->of_node,
						   "mindspeed,clock-syscon");
	if (IS_ERR(msp->clk))
		return dev_err_probe(dev, PTR_ERR(msp->clk), "no clock syscon\n");
	msp->intc = syscon_regmap_lookup_by_phandle(dev->of_node,
						    "mindspeed,intc-syscon");
	if (IS_ERR(msp->intc))
		return dev_err_probe(dev, PTR_ERR(msp->intc), "no interrupt syscon\n");
	msp->irq = platform_get_irq(pdev, 0);
	if (msp->irq < 0)
		return msp->irq;

	strscpy(ndev->name, "msp%d");
	ndev->netdev_ops = &msp_netdev_ops;
	ndev->flags |= IFF_NOARP;
	ndev->flags &= ~IFF_MULTICAST;
	eth_hw_addr_random(ndev);
	netif_carrier_off(ndev);
	netif_napi_add(ndev, &msp->napi, msp_poll);
	return devm_register_netdev(dev, ndev);
}

static const struct of_device_id msp_of_match[] = {
	{ .compatible = "mindspeed,comcerto1000-msp" },
	{ }
};
MODULE_DEVICE_TABLE(of, msp_of_match);

static struct platform_driver msp_driver = {
	.probe	= msp_probe,
	.driver	= {
		.name		= "comcerto1000-msp",
		.of_match_table	= msp_of_match,
	},
};
module_platform_driver(msp_driver);

MODULE_DESCRIPTION("Mindspeed Comcerto 1000 voice processor");
MODULE_FIRMWARE(MSP_FIRMWARE);
MODULE_LICENSE("GPL");
