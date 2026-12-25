// SPDX-License-Identifier: GPL-2.0
/*
 * iqnet: control of the PL UDP streamer (path "pl").
 *
 * The streamer (pluto_direct in the bitstream, earlier iqnet_pl) sits
 * between the GEM and gmii_to_rgmii and moves the samples itself:
 *
 *   RX  takes the packed ADC words before the IIO DMA, builds the UDP
 *       datagrams and inserts them into the GMII TX path;
 *   TX  takes the UDP datagrams of one host out of the GMII RX path (the GEM
 *       never sees them), feeds the DAC from them instead of the IIO DMA and
 *       sends status datagrams back.
 *
 * The kernel only controls it: this file binds to its DT node, resolves the
 * addresses at START, arms it, keeps CTRL.link_up in step with the carrier
 * and reads its counters. No sample ever passes through the CPU. RX and TX
 * are independent sessions with their own owner, IIO buffer and CTRL.
 *
 * Presence: the stock bitstream does not decode the streamer's address, so
 * an access there is an external abort. probe() therefore reads the
 * presence GPIO (EMIO, 1 only in the bitstream with the streamer) before it
 * touches the registers. What the streamer can do is in CAPS, which exists
 * since VERSION 1.1: a 1.0 streamer is RX only and its CAPS is never read.
 *
 * TX and the IIO output buffer (what iqnetd has to do):
 *
 *  The streamer replaces util_upack2 as the source of the DAC samples, but
 *  axi_ad9361 only looks at that input on channels set to DATA_SEL_DMA, and
 *  cf_axi_dds selects it only while the output buffer of
 *  cf-ad9361-dds-core-lpc is enabled (cf_axi_dds_update_scan_mode()). So:
 *
 *   1. buffer/enable=0, in case a killed owner left it enabled; set the
 *      scan elements of all four channels (one without stays on the DDS);
 *   2. allocate one small block, leave it zero-filled, enqueue it with
 *      bytes_used = size and without IIO_BUFFER_BLOCK_FLAG_CYCLIC;
 *   3. IQNET_IOC_PL_TX_START: claims the buffer, arms the streamer;
 *   4. buffer/enable=1 (allowed on a claimed buffer). The DMAC fetches the
 *      start of the block and stalls, because util_upack2 does not read
 *      while TX is armed; the block stays ACTIVE and never completes;
 *   5. to stop: IQNET_IOC_PL_TX_STOP, then buffer/enable=0 (refused with
 *      -EBUSY before that), then free the block.
 *
 *  The order in 5. also matters to the hardware. buffer/enable=0 ends in
 *  axi_dmac_terminate_all(), which only clears the DMAC CTRL and reclaims
 *  the descriptors without waiting for the hardware, so it cannot hang. But
 *  the DMAC finishes its shutdown only once the AXI-Stream word it already
 *  offers is taken (dest_axi_stream.v, data_enabled), and util_upack2 takes
 *  it only after TX is off. With TX stopped first it drains at once and the
 *  next buffer user finds an idle DMAC. Between the two steps the DMA plays
 *  the rest of the block, hence the zeros; after that util_upack2 outputs
 *  zeros by itself. buffer/enable=0 then puts the DAC core back on its DDS
 *  (dds_buffer_postdisable()), which is silent only while its scale is 0, the
 *  DT default of the board. The claim does not cover the DDS attributes:
 *  whoever writes out_altvoltage*_raw during TX takes the DAC away from it.
 *
 *  If iqnetd dies, the release of /dev/iqnet stops the streamer and drops
 *  the claim. The DMA keeps its own reference on the block until it is done,
 *  and the buffer stays enabled, playing zeros, until step 1 of the next
 *  start.
 *
 * Locking: iqnet_pl.lock (mutex) serialises probe/remove, START, STOP and
 * the counter snapshots of both sessions. iqnet_pl.ctrl_lock (spinlock)
 * covers every CTRL write and the state the netdev notifier looks at; the
 * notifier runs under RTNL and takes only ctrl_lock. Lock order:
 * iqnet.lock (iqnet_main.c) -> iqnet_pl.lock -> RTNL -> iqnet_pl.ctrl_lock.
 * The TX calls do not need iqnet.lock: a TX session excludes only another
 * TX session, and iqnet.lock may be held for seconds by a draining
 * kernel-path stream.
 *
 * Kernel APIs relied upon (linux-custom, ADI 6.12.77 tree):
 *   include/linux/gpio/consumer.h:87     devm_gpiod_get()
 *   drivers/base/platform.c:122          devm_platform_ioremap_resource()
 *   net/core/net-sysfs.c:2082            of_find_net_device_by_node()
 *                                        (device reference, put_device())
 *   include/net/route.h:149 / :261       ip_route_output_key() / ip_rt_put()
 *   include/net/dst.h:402                dst_neigh_lookup() (creates the
 *                                        entry for the next hop if missing)
 *   include/net/neighbour.h:471 / :579   neigh_event_send() /
 *                                        neigh_ha_snapshot()
 *   net/ethtool/ioctl.c:437              __ethtool_get_link_ksettings()
 *                                        (needs RTNL)
 *   net/core/dev.c:1841                  register_netdevice_notifier()
 *   include/linux/netdevice.h:4178       netif_carrier_ok()
 *   include/linux/iopoll.h:169           readl_poll_timeout()
 *
 * Provided by tezuka kernel patches (not in the vanilla tree):
 *   iio_buffer_get_from_file()           include/linux/iio/buffer_impl.h
 *   iio_buffer_claim_blocks()            include/linux/iio/buffer_impl.h
 *   iio_buffer_release_blocks()          include/linux/iio/buffer_impl.h
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": pl: " fmt

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/err.h>
#include <linux/etherdevice.h>
#include <linux/ethtool.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/in.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/log2.h>
#include <linux/math.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_net.h>
#include <linux/platform_device.h>
#include <linux/rtnetlink.h>
#include <linux/spinlock.h>
#include <linux/stat.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include <linux/iio/buffer.h>
#include <linux/iio/buffer_impl.h>

#include <net/dst.h>
#include <net/neighbour.h>
#include <net/route.h>

#include "iqnet_pl.h"
#include "iqnet_proto.h"
#include "iqnet_uapi.h"

/*
 * Register map (specs/002-pluto-direct/design.md section 5; the registers
 * below 0x070 are those of specs/001-pl-udp-streamer/contracts/registers.md).
 */
#define IQNET_PL_ID			0x000
#define IQNET_PL_VERSION		0x004
#define IQNET_PL_CTRL			0x008
#define IQNET_PL_STATUS			0x00c
#define IQNET_PL_DST_MAC		0x010	/* LO, HI at +4 */
#define IQNET_PL_SRC_MAC		0x018	/* LO, HI at +4 */
#define IQNET_PL_SRC_IP			0x020
#define IQNET_PL_DST_IP			0x024
#define IQNET_PL_PORTS			0x028
#define IQNET_PL_PAYLOAD_LEN		0x02c
#define IQNET_PL_PAYLOAD_LEN_MASK	GENMASK(13, 0)
#define IQNET_PL_DATAGRAMS		0x040	/* 64-bit counters: LO, HI at +4 */
#define IQNET_PL_BYTES			0x048
#define IQNET_PL_OVERFLOWS		0x050
#define IQNET_PL_LINUX_FRAMES		0x058
#define IQNET_PL_LINUX_DROPS		0x060
#define IQNET_PL_FIFO_HWM		0x068	/* in FIFO words */
#define IQNET_PL_FIFO_DEPTH		0x06c	/* in FIFO words */
/* from here on only since VERSION 1.1 */
#define IQNET_PL_CAPS			0x070
#define IQNET_PL_CAPS_TX		BIT(0)
#define IQNET_PL_CAPS_RX_DECIM		BIT(1)
#define IQNET_PL_CAPS_TX_INTERP		BIT(2)
#define IQNET_PL_CAPS_TWO_CH		BIT(3)
#define IQNET_PL_CAPS_ADLNS		BIT(4)
#define IQNET_PL_CAPS_MAX_LOG2		GENMASK(11, 8)
#define IQNET_PL_RX_DECIM		0x074	/* log2 of the factor */
#define IQNET_PL_RX_CODEC		0x078	/* only with CAPS_ADLNS */
#define IQNET_PL_RX_CODEC_FMT		GENMASK(2, 0)	/* 0 or IQNET_FMT_AD* */
#define IQNET_PL_RX_CODEC_CH		GENMASK(5, 4)	/* mask */
#define IQNET_PL_TX_CTRL		0x100
#define IQNET_PL_TX_STATUS		0x104
#define IQNET_PL_TX_HOST_MAC		0x108	/* LO, HI at +4 */
#define IQNET_PL_TX_LOCAL_MAC		0x110	/* LO, HI at +4 */
#define IQNET_PL_TX_HOST_IP		0x118
#define IQNET_PL_TX_LOCAL_IP		0x11c
#define IQNET_PL_TX_PORTS		0x120	/* [31:16] board, [15:0] host */
#define IQNET_PL_TX_FORMAT		0x124
#define IQNET_PL_TX_FORMAT_FMT		GENMASK(2, 0)	/* = IQNET_FMT_* */
#define IQNET_PL_TX_FORMAT_TWO_CH	BIT(4)
#define IQNET_PL_TX_FORMAT_CH_B		BIT(5)	/* the channel if only one */
#define IQNET_PL_TX_INTERP		0x128	/* log2 of the factor */
#define IQNET_PL_TX_START_LEVEL		0x12c	/* bytes */
#define IQNET_PL_TX_STATUS_PERIOD	0x130	/* GMII clocks */
#define IQNET_PL_TX_FIFO_BYTES		0x134
#define IQNET_PL_TX_DATAGRAMS		0x140	/* 64-bit counters: LO, HI at +4 */
#define IQNET_PL_TX_BYTES		0x148
#define IQNET_PL_TX_CONSUMED		0x150
#define IQNET_PL_TX_RECEIVED		0x158
#define IQNET_PL_TX_UNDERFLOWS		0x160	/* 32-bit counters */
#define IQNET_PL_TX_GAPS		0x164
#define IQNET_PL_TX_LATE		0x168
#define IQNET_PL_TX_DROPS		0x16c
#define IQNET_PL_TX_BAD			0x170
#define IQNET_PL_TX_FILL		0x174
#define IQNET_PL_TX_UNDERFLOW_SAMPLES	0x178	/* 64-bit */

/* Bits that mean the same in CTRL / STATUS and TX_CTRL / TX_STATUS. */
#define IQNET_PL_CTRL_ENABLE		BIT(0)
#define IQNET_PL_CTRL_LINK_UP		BIT(1)
#define IQNET_PL_CTRL_SNAPSHOT		BIT(2)	/* self-clearing */
#define IQNET_PL_STATUS_ARMED		BIT(0)
#define IQNET_PL_STATUS_SNAPSHOT_DONE	BIT(3)

#define IQNET_PL_ID_VALUE		0x4c505149	/* 'I' 'Q' 'P' 'L' */
#define IQNET_PL_VERSION_MAJOR		1
#define IQNET_PL_VERSION_MINOR_CAPS	1	/* first minor with CAPS */
#define IQNET_PL_GTX_MHZ		125	/* GMII TX clock at 1 Gb/s */
#define IQNET_PL_WORD_BYTES		8	/* data FIFO word: 64 bits */

/* STATUS poll period and bounds (process context, sleeping polls). */
#define IQNET_PL_POLL_US		10
/* enable 0->1 resets the counters and crosses into the ADC domain */
#define IQNET_PL_ARM_TIMEOUT_MS		10
/*
 * enable 1->0: the framer still sends the chunks it accepted (at most the
 * data FIFO, well under 1 ms at 1 Gb/s even with Linux frames in between).
 */
#define IQNET_PL_DISARM_TIMEOUT_MS	100
/*
 * TX drains its 32768-word data FIFO in the sample clock domain on enable
 * changes: up to 63 ms at the lowest AD9361 rate (0.52 MS/s).
 */
#define IQNET_PL_TX_ARM_TIMEOUT_MS	200
#define IQNET_PL_TX_DISARM_TIMEOUT_MS	200
/* snapshot handshake into the GMII and ADC domains */
#define IQNET_PL_SNAPSHOT_TIMEOUT_MS	10

#define IQNET_PL_TX_DEFAULT_STATUS_US	200

static_assert(IQNET_MAX_PAYLOAD <= IQNET_PL_PAYLOAD_LEN_MASK);
static_assert(sizeof(struct iqnet_tx_hdr) == IQNET_TX_HDR_LEN);
static_assert(sizeof(struct iqnet_tx_status) == IQNET_STATUS_LEN);

struct iqnet_pl_dev {
	struct device *dev;
	void __iomem *regs;
	struct device_node *eth_np;	/* DT "ethernet" phandle (gem0) */
	u32 version;
	u32 fifo_depth;			/* RX data FIFO, in words */
	u32 caps;			/* CAPS, 0 on a 1.0 streamer */
	u32 tx_fifo_bytes;		/* TX data FIFO, 0 without TX */
};

/* Both ends of a session, fixed at START. The host is the remote end. */
struct iqnet_pl_addr {
	__be32 host_ip;
	__be32 local_ip;
	__be16 host_port;
	__be16 local_port;
	u8 host_mac[ETH_ALEN];		/* next hop: host or gateway */
	u8 local_mac[ETH_ALEN];
};

/* One direction of the streamer. */
struct iqnet_pl_session {
	const char *name;		/* for the log */
	unsigned int ctrl_off;		/* CTRL or TX_CTRL */
	unsigned int status_off;	/* STATUS or TX_STATUS */
	unsigned int arm_timeout_ms;
	unsigned int disarm_timeout_ms;

	/* Under iqnet_pl.lock. */
	struct file *owner;		/* /dev/iqnet file that started it */
	struct file *iio_file;		/* pins the IIO chardev */
	struct iio_buffer *buffer;	/* claimed while the session exists */
	struct iqnet_pl_addr addr;

	/*
	 * Under iqnet_pl.ctrl_lock (active is also only changed with lock
	 * held, so holders of lock may read it without ctrl_lock). ctrl_reg
	 * is the CTRL of the armed device, non-NULL iff active, so the
	 * notifier never needs pd. ndev identifies the netdev of the stream
	 * (no reference held: cleared on NETDEV_UNREGISTER).
	 */
	bool active;
	u32 ctrl;			/* CTRL shadow: enable, link_up */
	void __iomem *ctrl_reg;
	struct net_device *ndev;
};

static int iqnet_pl_netdev_event(struct notifier_block *nb,
				 unsigned long event, void *ptr);

static struct {
	struct mutex lock;		/* see the top of the file */
	struct iqnet_pl_dev *pd;	/* bound device; written under lock */
	spinlock_t ctrl_lock;		/* CTRL writes, see the session */

	struct iqnet_pl_session rx;
	struct iqnet_pl_session tx;
	/* Latest successful snapshots, under lock. */
	struct iqnet_pl_counters rx_last;
	struct iqnet_pl_tx_stats tx_last;

	struct notifier_block nb;
} iqnet_pl = {
	.lock = __MUTEX_INITIALIZER(iqnet_pl.lock),
	.ctrl_lock = __SPIN_LOCK_UNLOCKED(iqnet_pl.ctrl_lock),
	.rx = {
		.name = "RX",
		.ctrl_off = IQNET_PL_CTRL,
		.status_off = IQNET_PL_STATUS,
		.arm_timeout_ms = IQNET_PL_ARM_TIMEOUT_MS,
		.disarm_timeout_ms = IQNET_PL_DISARM_TIMEOUT_MS,
	},
	.tx = {
		.name = "TX",
		.ctrl_off = IQNET_PL_TX_CTRL,
		.status_off = IQNET_PL_TX_STATUS,
		.arm_timeout_ms = IQNET_PL_TX_ARM_TIMEOUT_MS,
		.disarm_timeout_ms = IQNET_PL_TX_DISARM_TIMEOUT_MS,
	},
	.nb = { .notifier_call = iqnet_pl_netdev_event },
};

/* ------------------------------------------------------------------------ */
/* Registers                                                                 */

static u64 iqnet_pl_read64(struct iqnet_pl_dev *pd, unsigned int off)
{
	u32 lo = readl(pd->regs + off);
	u32 hi = readl(pd->regs + off + 4);

	return (u64)hi << 32 | lo;
}

/* LO = MAC bytes 2..5 ([31:24] = byte 2), HI = bytes 0..1 ([15:8] = byte 0). */
static void iqnet_pl_write_mac(struct iqnet_pl_dev *pd, unsigned int off,
			       const u8 *mac)
{
	writel(get_unaligned_be32(&mac[2]), pd->regs + off);
	writel(get_unaligned_be16(&mac[0]), pd->regs + off + 4);
}

/* [31:24] is the first octet: host order of the network-order value. */
static void iqnet_pl_write_ip(struct iqnet_pl_dev *pd, unsigned int off,
			      __be32 ip)
{
	writel(be32_to_cpu(ip), pd->regs + off);
}

/* Only while CTRL.enable = 0: the streamer ignores these writes otherwise. */
static void iqnet_pl_set_decim(struct iqnet_pl_dev *pd, u32 log2)
{
	if (pd->caps & IQNET_PL_CAPS_RX_DECIM)
		writel(log2, pd->regs + IQNET_PL_RX_DECIM);
}

/* The same. @codec 0: the words of the packer, as before. */
static void iqnet_pl_set_codec(struct iqnet_pl_dev *pd, u32 codec, u32 channels)
{
	if (pd->caps & IQNET_PL_CAPS_ADLNS)
		writel(FIELD_PREP(IQNET_PL_RX_CODEC_FMT, codec) |
		       FIELD_PREP(IQNET_PL_RX_CODEC_CH, channels),
		       pd->regs + IQNET_PL_RX_CODEC);
}

/*
 * Latch all counters of a session (CTRL.snapshot) and wait for
 * STATUS.snapshot_done; the counter registers then stay stable until the
 * next snapshot. Assumes snapshot_done is cleared by the CTRL write that
 * requests the snapshot.
 */
static int iqnet_pl_snapshot(struct iqnet_pl_dev *pd,
			     struct iqnet_pl_session *s)
{
	u32 st;

	lockdep_assert_held(&iqnet_pl.lock);

	spin_lock(&iqnet_pl.ctrl_lock);
	writel(s->ctrl | IQNET_PL_CTRL_SNAPSHOT, pd->regs + s->ctrl_off);
	spin_unlock(&iqnet_pl.ctrl_lock);

	return readl_poll_timeout(pd->regs + s->status_off, st,
				  st & IQNET_PL_STATUS_SNAPSHOT_DONE,
				  IQNET_PL_POLL_US,
				  IQNET_PL_SNAPSHOT_TIMEOUT_MS * 1000);
}

static int iqnet_pl_rx_update(struct iqnet_pl_dev *pd)
{
	struct iqnet_pl_counters *c = &iqnet_pl.rx_last;
	int ret;

	ret = iqnet_pl_snapshot(pd, &iqnet_pl.rx);
	if (ret)
		return ret;

	c->datagrams = iqnet_pl_read64(pd, IQNET_PL_DATAGRAMS);
	c->bytes = iqnet_pl_read64(pd, IQNET_PL_BYTES);
	c->overflows = iqnet_pl_read64(pd, IQNET_PL_OVERFLOWS);
	c->linux_frames = iqnet_pl_read64(pd, IQNET_PL_LINUX_FRAMES);
	c->linux_drops = iqnet_pl_read64(pd, IQNET_PL_LINUX_DROPS);
	c->fifo_hwm_bytes = (u64)readl(pd->regs + IQNET_PL_FIFO_HWM) *
			    IQNET_PL_WORD_BYTES;
	return 0;
}

static int iqnet_pl_tx_update(struct iqnet_pl_dev *pd)
{
	struct iqnet_pl_tx_stats *t = &iqnet_pl.tx_last;
	int ret;

	ret = iqnet_pl_snapshot(pd, &iqnet_pl.tx);
	if (ret)
		return ret;

	t->datagrams = iqnet_pl_read64(pd, IQNET_PL_TX_DATAGRAMS);
	t->bytes = iqnet_pl_read64(pd, IQNET_PL_TX_BYTES);
	t->consumed = iqnet_pl_read64(pd, IQNET_PL_TX_CONSUMED);
	t->received = iqnet_pl_read64(pd, IQNET_PL_TX_RECEIVED);
	t->underflow_samples = iqnet_pl_read64(pd,
					       IQNET_PL_TX_UNDERFLOW_SAMPLES);
	t->underflows = readl(pd->regs + IQNET_PL_TX_UNDERFLOWS);
	t->gaps = readl(pd->regs + IQNET_PL_TX_GAPS);
	t->late = readl(pd->regs + IQNET_PL_TX_LATE);
	t->drops = readl(pd->regs + IQNET_PL_TX_DROPS);
	t->bad = readl(pd->regs + IQNET_PL_TX_BAD);
	t->fill = readl(pd->regs + IQNET_PL_TX_FILL);
	return 0;
}

/*
 * Not just the carrier: an administratively downed GEM may leave the PHY
 * link up, but the stream should stop with the interface.
 */
static bool iqnet_pl_link_ok(const struct net_device *ndev)
{
	return netif_running(ndev) && netif_carrier_ok(ndev);
}

/* ------------------------------------------------------------------------ */
/* START / STOP                                                              */

/* The streamer talks to one unicast host (next-hop MAC from ARP). */
static bool iqnet_pl_host_valid(__be32 ip)
{
	return !ipv4_is_zeronet(ip) && !ipv4_is_loopback(ip) &&
	       !ipv4_is_multicast(ip) && !ipv4_is_lbcast(ip);
}

/* 0 and 1 mean "off"; returns -EINVAL for anything but 0, 1, 2, 4, 8. */
static int iqnet_pl_factor_log2(u32 factor)
{
	if (!factor)
		return 0;
	if (factor > 8 || !is_power_of_2(factor))
		return -EINVAL;
	return ilog2(factor);
}

/* Largest log2 of a rate change if the streamer has @cap, else 0. */
static int iqnet_pl_max_log2(const struct iqnet_pl_dev *pd, u32 cap)
{
	return pd->caps & cap ? FIELD_GET(IQNET_PL_CAPS_MAX_LOG2, pd->caps) : 0;
}

static bool iqnet_pl_is_adlns(u32 format)
{
	return format == IQNET_FMT_AD8 || format == IQNET_FMT_AD6;
}

static int iqnet_pl_check_req(const struct iqnet_pl_start *req)
{
	u32 unit = IQNET_BURST;

	if (req->flags || memchr_inv(req->reserved, 0, sizeof(req->reserved)))
		return -EINVAL;
	if (req->codec) {
		if (!iqnet_pl_is_adlns(req->codec) ||
		    !req->channels || req->channels > 3)
			return -EINVAL;
		unit = req->codec == IQNET_FMT_AD8 ? IQNET_AD8_GROUP :
						     IQNET_AD6_GROUP;
	} else if (req->channels) {
		return -EINVAL;
	}
	if (req->payload_len < unit ||
	    req->payload_len % unit ||
	    req->payload_len > IQNET_MAX_PAYLOAD)
		return -EINVAL;
	if (req->buffer_fd < 0 || !req->dst_port)
		return -EINVAL;
	if (!iqnet_pl_host_valid((__force __be32)req->dst_addr))
		return -EINVAL;
	return 0;
}

static int iqnet_pl_check_tx_req(const struct iqnet_pl_tx_start *req)
{
	if (req->flags || memchr_inv(req->reserved, 0, sizeof(req->reserved)))
		return -EINVAL;
	if (req->format > IQNET_FMT_AD6 || !req->channels || req->channels > 3)
		return -EINVAL;
	if (req->status_period_us &&
	    (req->status_period_us < IQNET_PL_TX_STATUS_US_MIN ||
	     req->status_period_us > IQNET_PL_TX_STATUS_US_MAX))
		return -EINVAL;
	if (req->buffer_fd < 0 || !req->host_port || !req->local_port)
		return -EINVAL;
	if (!iqnet_pl_host_valid((__force __be32)req->host_addr))
		return -EINVAL;
	return 0;
}

/*
 * Route, addresses, link and next-hop MAC for @a->host_ip. The route must
 * leave through @ndev (the GEM the streamer sits behind): the streamer
 * frames are untagged and go out of that GEM's PHY only.
 */
static int iqnet_pl_resolve(struct net_device *ndev, struct iqnet_pl_addr *a)
{
	struct flowi4 fl4 = {
		.daddr = a->host_ip,
		.flowi4_proto = IPPROTO_UDP,
		.fl4_sport = a->local_port,
		.fl4_dport = a->host_port,
	};
	struct ethtool_link_ksettings ks;
	struct neighbour *n;
	struct rtable *rt;
	int ret;

	ASSERT_RTNL();

	rt = ip_route_output_key(&init_net, &fl4);
	if (IS_ERR(rt)) {
		pr_err("no route to %pI4: %ld\n", &a->host_ip, PTR_ERR(rt));
		return -ENETUNREACH;
	}
	if (rt->rt_type != RTN_UNICAST || rt->dst.dev != ndev) {
		pr_err("route to %pI4 is not a unicast route via %s (type %u, dev %s)\n",
		       &a->host_ip, netdev_name(ndev), rt->rt_type,
		       netdev_name(rt->dst.dev));
		ret = -ENETUNREACH;
		goto out;
	}
	a->local_ip = fl4.saddr;
	ether_addr_copy(a->local_mac, ndev->dev_addr);

	/*
	 * Checked before the neighbour: at 100 Mb/s the caller would
	 * otherwise retry -EAGAIN for nothing.
	 */
	ret = __ethtool_get_link_ksettings(ndev, &ks);
	if (ret || ks.base.speed != SPEED_1000 ||
	    ks.base.duplex != DUPLEX_FULL) {
		pr_err("link of %s is not 1000/full (speed %u, duplex %u, err %d)\n",
		       netdev_name(ndev), ret ? 0 : ks.base.speed,
		       ret ? DUPLEX_UNKNOWN : ks.base.duplex, ret);
		ret = -ENETDOWN;
		goto out;
	}

	/* the next hop: the host itself or the gateway */
	n = dst_neigh_lookup(&rt->dst, &fl4.daddr);
	if (!n) {
		ret = -ENOMEM;
		goto out;
	}
	if (!(READ_ONCE(n->nud_state) & NUD_VALID)) {
		/* start (or continue) resolution; the caller retries */
		neigh_event_send(n, NULL);
		pr_info("next hop of %pI4 not resolved yet, probing\n",
			&a->host_ip);
		ret = -EAGAIN;
	} else {
		neigh_ha_snapshot(a->host_mac, n, ndev);
		if (!is_valid_ether_addr(a->host_mac)) {
			pr_err("next hop of %pI4 has MAC %pM\n",
			       &a->host_ip, a->host_mac);
			ret = -ENETUNREACH;
		}
	}
	neigh_release(n);
out:
	ip_rt_put(rt);
	return ret;
}

/* Claim the IIO buffer behind @fd, like the kernel path does. */
static int iqnet_pl_claim(struct iqnet_pl_session *s, int fd,
			  enum iio_buffer_direction dir)
{
	struct iio_buffer *buffer;
	struct file *file;
	int ret;

	file = fget(fd);
	if (!file)
		return -EBADF;

	/* the chardev itself; its release would free the blocks */
	if (!S_ISCHR(file_inode(file)->i_mode)) {
		pr_err("fd %d is not a character device\n", fd);
		ret = -EINVAL;
		goto err_file;
	}

	buffer = iio_buffer_get_from_file(file);
	if (IS_ERR_OR_NULL(buffer)) {
		ret = buffer ? PTR_ERR(buffer) : -EINVAL;
		pr_err("fd %d is not an IIO chardev with a buffer: %d\n", fd,
		       ret);
		goto err_file;
	}
	if (buffer->direction != dir) {
		pr_err("IIO buffer is not an %s buffer\n",
		       dir == IIO_BUFFER_DIRECTION_IN ? "input" : "output");
		ret = -EINVAL;
		goto err_buffer;
	}

	/*
	 * The DMA never moves samples while the streamer is armed, but the
	 * claim still matters: it keeps scan elements, length and
	 * buffer/enable=0 away from other users (-EBUSY) for the whole
	 * stream. So the RX format cannot change under the streamer, and no
	 * other buffer user can take the DAC off the DMA input during TX.
	 */
	ret = iio_buffer_claim_blocks(buffer);
	if (ret) {
		pr_err("IIO blocks already claimed: %d\n", ret);
		goto err_buffer;
	}

	s->iio_file = file;
	s->buffer = buffer;
	return 0;

err_buffer:
	iio_buffer_put(buffer);
err_file:
	fput(file);
	return ret;
}

static void iqnet_pl_release(struct iqnet_pl_session *s)
{
	if (s->buffer) {
		iio_buffer_release_blocks(s->buffer);
		iio_buffer_put(s->buffer);
		s->buffer = NULL;
	}
	if (s->iio_file) {
		fput(s->iio_file);
		s->iio_file = NULL;
	}
	s->owner = NULL;
}

/*
 * enable = 0 and wait until the streamer has finished what it accepted
 * (STATUS.armed drops). link_up is kept during the drain so the framer is
 * not cut off; CTRL is all zero afterwards either way.
 */
static int iqnet_pl_disarm(struct iqnet_pl_dev *pd, struct iqnet_pl_session *s)
{
	u32 st;
	int ret;

	lockdep_assert_held(&iqnet_pl.lock);

	spin_lock(&iqnet_pl.ctrl_lock);
	WRITE_ONCE(s->active, false);
	s->ctrl_reg = NULL;
	s->ndev = NULL;
	s->ctrl &= ~IQNET_PL_CTRL_ENABLE;
	writel(s->ctrl, pd->regs + s->ctrl_off);
	spin_unlock(&iqnet_pl.ctrl_lock);

	ret = readl_poll_timeout(pd->regs + s->status_off, st,
				 !(st & IQNET_PL_STATUS_ARMED),
				 IQNET_PL_POLL_US,
				 s->disarm_timeout_ms * 1000);
	if (ret)
		dev_err(pd->dev, "%s still armed %u ms after enable=0 (STATUS %#x)\n",
			s->name, s->disarm_timeout_ms, st);

	spin_lock(&iqnet_pl.ctrl_lock);
	s->ctrl = 0;
	writel(0, pd->regs + s->ctrl_off);
	spin_unlock(&iqnet_pl.ctrl_lock);

	return ret;
}

/*
 * The part of START before the session's registers are programmed: resolve
 * s->addr (host_ip and the ports are set by the caller), claim the IIO
 * buffer and check that the streamer is idle. On success the caller owns a
 * device reference on *@ndevp and must iqnet_pl_release() the session if a
 * later step fails.
 */
static int iqnet_pl_prepare(struct iqnet_pl_dev *pd, struct iqnet_pl_session *s,
			    int fd, enum iio_buffer_direction dir,
			    struct net_device **ndevp)
{
	struct net_device *ndev;
	u32 st;
	int ret;

	lockdep_assert_held(&iqnet_pl.lock);

	/* looked up per START: the GEM may have been re-bound since probe */
	ndev = of_find_net_device_by_node(pd->eth_np);
	if (!ndev) {
		pr_err("no netdev for %pOF\n", pd->eth_np);
		return -ENETUNREACH;
	}

	rtnl_lock();
	ret = iqnet_pl_resolve(ndev, &s->addr);
	rtnl_unlock();
	if (ret)
		goto err_ndev;

	ret = iqnet_pl_claim(s, fd, dir);
	if (ret)
		goto err_ndev;

	st = readl(pd->regs + s->status_off);
	if (st & IQNET_PL_STATUS_ARMED) {
		dev_err(pd->dev, "%s still armed from the previous stream (STATUS %#x)\n",
			s->name, st);
		ret = -EBUSY;
		goto err_release;
	}

	*ndevp = ndev;
	return 0;

err_release:
	iqnet_pl_release(s);
err_ndev:
	put_device(&ndev->dev);
	return ret;
}

/* Enable a programmed session and wait for STATUS.armed. */
static int iqnet_pl_arm(struct iqnet_pl_dev *pd, struct iqnet_pl_session *s,
			struct net_device *ndev)
{
	u32 st;
	int ret;

	lockdep_assert_held(&iqnet_pl.lock);

	/*
	 * Under RTNL, so no carrier change (notifier) can fall between
	 * reading the carrier and arming: link_up is right from the first
	 * frame. Without link_up the streamer sends nothing.
	 */
	rtnl_lock();
	if (ndev->reg_state != NETREG_REGISTERED) {
		rtnl_unlock();
		pr_err("%s went away during START\n", netdev_name(ndev));
		return -ENETUNREACH;
	}
	spin_lock(&iqnet_pl.ctrl_lock);
	s->ctrl = IQNET_PL_CTRL_ENABLE |
		  (iqnet_pl_link_ok(ndev) ? IQNET_PL_CTRL_LINK_UP : 0);
	s->ctrl_reg = pd->regs + s->ctrl_off;
	s->ndev = ndev;
	WRITE_ONCE(s->active, true);
	writel(s->ctrl, s->ctrl_reg);
	spin_unlock(&iqnet_pl.ctrl_lock);
	rtnl_unlock();

	/*
	 * Userspace enables the IIO buffer right after we return; the
	 * streamer must already own the sample path then, or the first words
	 * of RX go to the DMA and the CS12 burst phase is lost, and the DMA
	 * feeds the first words of TX.
	 */
	ret = readl_poll_timeout(pd->regs + s->status_off, st,
				 st & IQNET_PL_STATUS_ARMED,
				 IQNET_PL_POLL_US, s->arm_timeout_ms * 1000);
	if (ret) {
		dev_err(pd->dev, "%s did not arm within %u ms (STATUS %#x)\n",
			s->name, s->arm_timeout_ms, st);
		iqnet_pl_disarm(pd, s);
		return -EIO;
	}
	return 0;
}

int iqnet_pl_start(const struct iqnet_pl_start *req, struct file *owner)
{
	struct iqnet_pl_session *s = &iqnet_pl.rx;
	struct iqnet_pl_addr *a = &s->addr;
	struct net_device *ndev;
	struct iqnet_pl_dev *pd;
	int decim, ret;

	ret = iqnet_pl_check_req(req);
	if (ret)
		return ret;
	decim = iqnet_pl_factor_log2(req->decim);
	if (decim < 0)
		return decim;

	mutex_lock(&iqnet_pl.lock);
	pd = iqnet_pl.pd;
	if (!pd) {
		ret = -ENODEV;
		goto out;
	}
	if (decim > iqnet_pl_max_log2(pd, IQNET_PL_CAPS_RX_DECIM) ||
	    (req->codec && !(pd->caps & IQNET_PL_CAPS_ADLNS))) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	if (s->active) {
		ret = -EBUSY;
		goto out;
	}

	*a = (struct iqnet_pl_addr) {
		.host_ip = (__force __be32)req->dst_addr,
		.host_port = (__force __be16)req->dst_port,
		.local_port = htons(IQNET_PL_SRC_PORT),
	};
	ret = iqnet_pl_prepare(pd, s, req->buffer_fd, IIO_BUFFER_DIRECTION_IN,
			       &ndev);
	if (ret)
		goto out;

	/* enable is 0 here, so the streamer takes these */
	iqnet_pl_write_mac(pd, IQNET_PL_DST_MAC, a->host_mac);
	iqnet_pl_write_mac(pd, IQNET_PL_SRC_MAC, a->local_mac);
	iqnet_pl_write_ip(pd, IQNET_PL_SRC_IP, a->local_ip);
	iqnet_pl_write_ip(pd, IQNET_PL_DST_IP, a->host_ip);
	writel((u32)be16_to_cpu(a->local_port) << 16 |
	       be16_to_cpu(a->host_port), pd->regs + IQNET_PL_PORTS);
	writel(req->payload_len, pd->regs + IQNET_PL_PAYLOAD_LEN);
	iqnet_pl_set_decim(pd, decim);
	iqnet_pl_set_codec(pd, req->codec, req->channels);

	ret = iqnet_pl_arm(pd, s, ndev);
	if (ret) {
		/* the factor also applies to the IIO path */
		iqnet_pl_set_decim(pd, 0);
		iqnet_pl_set_codec(pd, 0, 0);
		iqnet_pl_release(s);
		goto out_ndev;
	}

	s->owner = owner;
	memset(&iqnet_pl.rx_last, 0, sizeof(iqnet_pl.rx_last));

	pr_info("RX started: dst=%pI4:%u (%pM) src=%pI4:%u (%pM) dev=%s payload=%u decim=%u codec=%u\n",
		&a->host_ip, be16_to_cpu(a->host_port), a->host_mac,
		&a->local_ip, be16_to_cpu(a->local_port), a->local_mac,
		netdev_name(ndev), req->payload_len, 1U << decim, req->codec);

out_ndev:
	put_device(&ndev->dev);
out:
	mutex_unlock(&iqnet_pl.lock);
	return ret;
}

/* Called with iqnet_pl.lock held and an RX stream active. */
static int iqnet_pl_stop_locked(void)
{
	struct iqnet_pl_counters *c = &iqnet_pl.rx_last;
	struct iqnet_pl_session *s = &iqnet_pl.rx;
	struct iqnet_pl_dev *pd = iqnet_pl.pd;
	int ret;

	lockdep_assert_held(&iqnet_pl.lock);

	ret = iqnet_pl_disarm(pd, s);
	/* the factor also applies to the IIO path: leave it neutral */
	iqnet_pl_set_decim(pd, 0);
	iqnet_pl_set_codec(pd, 0, 0);

	/* after the drain, so the last datagrams are counted */
	if (iqnet_pl_rx_update(pd))
		dev_warn(pd->dev, "final RX counter snapshot timed out, STATS keeps the previous one\n");

	iqnet_pl_release(s);

	pr_info("RX stopped: datagrams=%llu bytes=%llu overflows=%llu linux_frames=%llu linux_drops=%llu fifo_hwm=%llu\n",
		c->datagrams, c->bytes, c->overflows, c->linux_frames,
		c->linux_drops, c->fifo_hwm_bytes);

	return ret ? -ETIMEDOUT : 0;
}

int iqnet_pl_stop(struct file *owner)
{
	int ret = 0;

	mutex_lock(&iqnet_pl.lock);
	if (iqnet_pl.rx.active && (!owner || iqnet_pl.rx.owner == owner))
		ret = iqnet_pl_stop_locked();
	mutex_unlock(&iqnet_pl.lock);
	return ret;
}

int iqnet_pl_read_counters(struct iqnet_pl_counters *c, bool *running)
{
	int ret = 0;

	mutex_lock(&iqnet_pl.lock);
	*running = iqnet_pl.rx.active;
	if (iqnet_pl.rx.active) {
		ret = iqnet_pl_rx_update(iqnet_pl.pd);
		if (ret)
			pr_warn_ratelimited("RX counter snapshot timed out\n");
	}
	*c = iqnet_pl.rx_last;
	mutex_unlock(&iqnet_pl.lock);
	return ret;
}

/* ------------------------------------------------------------------------ */
/* TX session                                                                */

static void iqnet_pl_tx_program(struct iqnet_pl_dev *pd,
				const struct iqnet_pl_addr *a,
				const struct iqnet_pl_tx_start *req, u32 interp,
				u32 start_level, u32 period_us)
{
	u32 fmt = FIELD_PREP(IQNET_PL_TX_FORMAT_FMT, req->format);

	if (req->channels == 3)
		fmt |= IQNET_PL_TX_FORMAT_TWO_CH;
	else if (req->channels == 2)
		fmt |= IQNET_PL_TX_FORMAT_CH_B;

	iqnet_pl_write_mac(pd, IQNET_PL_TX_HOST_MAC, a->host_mac);
	iqnet_pl_write_mac(pd, IQNET_PL_TX_LOCAL_MAC, a->local_mac);
	iqnet_pl_write_ip(pd, IQNET_PL_TX_HOST_IP, a->host_ip);
	iqnet_pl_write_ip(pd, IQNET_PL_TX_LOCAL_IP, a->local_ip);
	writel((u32)be16_to_cpu(a->local_port) << 16 |
	       be16_to_cpu(a->host_port), pd->regs + IQNET_PL_TX_PORTS);
	writel(fmt, pd->regs + IQNET_PL_TX_FORMAT);
	writel(interp, pd->regs + IQNET_PL_TX_INTERP);
	writel(start_level, pd->regs + IQNET_PL_TX_START_LEVEL);
	writel(period_us * IQNET_PL_GTX_MHZ,
	       pd->regs + IQNET_PL_TX_STATUS_PERIOD);
}

int iqnet_pl_tx_start(const struct iqnet_pl_tx_start *req, struct file *owner)
{
	struct iqnet_pl_session *s = &iqnet_pl.tx;
	struct iqnet_pl_addr *a = &s->addr;
	struct net_device *ndev;
	struct iqnet_pl_dev *pd;
	u32 start_level, period_us;
	int interp, ret;

	ret = iqnet_pl_check_tx_req(req);
	if (ret)
		return ret;
	interp = iqnet_pl_factor_log2(req->interp);
	if (interp < 0)
		return interp;

	mutex_lock(&iqnet_pl.lock);
	pd = iqnet_pl.pd;
	if (!pd) {
		ret = -ENODEV;
		goto out;
	}
	if (!(pd->caps & IQNET_PL_CAPS_TX) ||
	    (req->channels != 1 && !(pd->caps & IQNET_PL_CAPS_TWO_CH)) ||
	    (iqnet_pl_is_adlns(req->format) &&
	     !(pd->caps & IQNET_PL_CAPS_ADLNS)) ||
	    interp > iqnet_pl_max_log2(pd, IQNET_PL_CAPS_TX_INTERP)) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	if (req->start_level > pd->tx_fifo_bytes) {
		ret = -EINVAL;
		goto out;
	}
	if (s->active) {
		ret = -EBUSY;
		goto out;
	}

	/* the player counts whole FIFO words */
	start_level = req->start_level ?
		      round_up(req->start_level, IQNET_PL_WORD_BYTES) :
		      pd->tx_fifo_bytes / 2;
	period_us = req->status_period_us ?: IQNET_PL_TX_DEFAULT_STATUS_US;

	*a = (struct iqnet_pl_addr) {
		.host_ip = (__force __be32)req->host_addr,
		.host_port = (__force __be16)req->host_port,
		.local_port = (__force __be16)req->local_port,
	};
	ret = iqnet_pl_prepare(pd, s, req->buffer_fd, IIO_BUFFER_DIRECTION_OUT,
			       &ndev);
	if (ret)
		goto out;

	/* enable is 0 here, so the streamer takes these */
	iqnet_pl_tx_program(pd, a, req, interp, start_level, period_us);

	ret = iqnet_pl_arm(pd, s, ndev);
	if (ret) {
		iqnet_pl_release(s);
		goto out_ndev;
	}

	s->owner = owner;
	memset(&iqnet_pl.tx_last, 0, sizeof(iqnet_pl.tx_last));

	pr_info("TX started: host=%pI4:%u (%pM) local=%pI4:%u (%pM) dev=%s format=%u channels=%u interp=%u start_level=%u status_us=%u\n",
		&a->host_ip, be16_to_cpu(a->host_port), a->host_mac,
		&a->local_ip, be16_to_cpu(a->local_port), a->local_mac,
		netdev_name(ndev), req->format, req->channels, 1U << interp,
		start_level, period_us);

out_ndev:
	put_device(&ndev->dev);
out:
	mutex_unlock(&iqnet_pl.lock);
	return ret;
}

/* Called with iqnet_pl.lock held and a TX stream active. */
static int iqnet_pl_tx_stop_locked(void)
{
	struct iqnet_pl_tx_stats *t = &iqnet_pl.tx_last;
	struct iqnet_pl_session *s = &iqnet_pl.tx;
	struct iqnet_pl_dev *pd = iqnet_pl.pd;
	int ret;

	lockdep_assert_held(&iqnet_pl.lock);

	ret = iqnet_pl_disarm(pd, s);

	if (iqnet_pl_tx_update(pd))
		dev_warn(pd->dev, "final TX counter snapshot timed out, TX_STATS keeps the previous one\n");

	/* only now may userspace write buffer/enable=0, see the top */
	iqnet_pl_release(s);

	pr_info("TX stopped: datagrams=%llu bytes=%llu consumed=%llu received=%llu underflows=%u gaps=%u late=%u drops=%u bad=%u\n",
		t->datagrams, t->bytes, t->consumed, t->received,
		t->underflows, t->gaps, t->late, t->drops, t->bad);

	return ret ? -ETIMEDOUT : 0;
}

int iqnet_pl_tx_stop(struct file *owner)
{
	int ret = 0;

	mutex_lock(&iqnet_pl.lock);
	if (iqnet_pl.tx.active && (!owner || iqnet_pl.tx.owner == owner))
		ret = iqnet_pl_tx_stop_locked();
	mutex_unlock(&iqnet_pl.lock);
	return ret;
}

int iqnet_pl_tx_read_stats(struct iqnet_pl_tx_stats *t)
{
	int ret = 0;

	mutex_lock(&iqnet_pl.lock);
	if (!iqnet_pl.pd) {
		ret = -ENODEV;
		goto out;
	}
	if (!(iqnet_pl.pd->caps & IQNET_PL_CAPS_TX)) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	if (iqnet_pl.tx.active) {
		ret = iqnet_pl_tx_update(iqnet_pl.pd);
		if (ret) {
			pr_warn_ratelimited("TX counter snapshot timed out\n");
			goto out;
		}
	}
	*t = iqnet_pl.tx_last;
	t->fifo_bytes = iqnet_pl.pd->tx_fifo_bytes;
	t->running = iqnet_pl.tx.active;
out:
	mutex_unlock(&iqnet_pl.lock);
	return ret;
}

void iqnet_pl_read_caps(struct iqnet_pl_caps *caps)
{
	const struct iqnet_pl_dev *pd;

	*caps = (struct iqnet_pl_caps) {
		.max_decim = 1,
		.max_interp = 1,
		.channels = 1,
	};

	mutex_lock(&iqnet_pl.lock);
	pd = iqnet_pl.pd;
	if (pd) {
		caps->present = 1;
		caps->version = pd->version;
		caps->tx = !!(pd->caps & IQNET_PL_CAPS_TX);
		caps->max_decim <<= iqnet_pl_max_log2(pd,
						      IQNET_PL_CAPS_RX_DECIM);
		caps->max_interp <<= iqnet_pl_max_log2(pd,
						       IQNET_PL_CAPS_TX_INTERP);
		caps->channels = pd->caps & IQNET_PL_CAPS_TWO_CH ? 2 : 1;
		caps->tx_fifo_bytes = pd->tx_fifo_bytes;
		caps->adlns = !!(pd->caps & IQNET_PL_CAPS_ADLNS);
	}
	mutex_unlock(&iqnet_pl.lock);
}

bool iqnet_pl_present(void)
{
	return !!READ_ONCE(iqnet_pl.pd);
}

bool iqnet_pl_active(void)
{
	return READ_ONCE(iqnet_pl.rx.active);
}

/* ------------------------------------------------------------------------ */
/* Link tracking                                                             */

/*
 * Keep CTRL.link_up equal to the carrier of the session's netdev. Addresses
 * are fixed at START: a MAC change is only logged and applies to the next
 * START. Called with iqnet_pl.ctrl_lock held.
 */
static void iqnet_pl_session_event(struct iqnet_pl_session *s,
				   struct net_device *dev, unsigned long event)
{
	u32 ctrl;

	if (!s->active || dev != s->ndev)
		return;

	ctrl = s->ctrl & ~IQNET_PL_CTRL_LINK_UP;

	switch (event) {
	case NETDEV_CHANGEADDR:
		netdev_info(dev, "MAC address is now %pM; PL %s keeps using %pM until the next START\n",
			    dev->dev_addr, s->name, s->addr.local_mac);
		return;
	case NETDEV_UNREGISTER:
		/* we hold no reference: forget it, link_up stays 0 */
		s->ndev = NULL;
		netdev_warn(dev, "unregistered during PL %s; the link stays down until STOP\n",
			    s->name);
		break;
	default:
		if (iqnet_pl_link_ok(dev))
			ctrl |= IQNET_PL_CTRL_LINK_UP;
		break;
	}

	if (ctrl != s->ctrl) {
		s->ctrl = ctrl;
		writel(ctrl, s->ctrl_reg);
		netdev_info(dev, "PL %s link_up=%d\n", s->name,
			    !!(ctrl & IQNET_PL_CTRL_LINK_UP));
	}
}

static int iqnet_pl_netdev_event(struct notifier_block *nb,
				 unsigned long event, void *ptr)
{
	struct net_device *dev = netdev_notifier_info_to_dev(ptr);

	switch (event) {
	case NETDEV_UP:
	case NETDEV_DOWN:
	case NETDEV_CHANGE:
	case NETDEV_CHANGEADDR:
	case NETDEV_UNREGISTER:
		break;
	default:
		return NOTIFY_DONE;
	}

	spin_lock(&iqnet_pl.ctrl_lock);
	iqnet_pl_session_event(&iqnet_pl.rx, dev, event);
	iqnet_pl_session_event(&iqnet_pl.tx, dev, event);
	spin_unlock(&iqnet_pl.ctrl_lock);
	return NOTIFY_DONE;
}

/* ------------------------------------------------------------------------ */
/* Platform driver                                                           */

static void iqnet_pl_put_node(void *np)
{
	of_node_put(np);
}

/* CTRL of both directions to 0: a leftover from an earlier load. */
static void iqnet_pl_quiesce(struct iqnet_pl_dev *pd)
{
	if (readl(pd->regs + IQNET_PL_STATUS) & IQNET_PL_STATUS_ARMED)
		dev_warn(pd->dev, "RX was armed at probe, disarming\n");
	writel(0, pd->regs + IQNET_PL_CTRL);
	iqnet_pl_set_decim(pd, 0);
	iqnet_pl_set_codec(pd, 0, 0);

	if (!(pd->caps & IQNET_PL_CAPS_TX))
		return;
	if (readl(pd->regs + IQNET_PL_TX_STATUS) & IQNET_PL_STATUS_ARMED)
		dev_warn(pd->dev, "TX was armed at probe, disarming\n");
	writel(0, pd->regs + IQNET_PL_TX_CTRL);
}

static int iqnet_pl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpio_desc *presence;
	struct iqnet_pl_dev *pd;
	u32 id;
	int ret;

	pd = devm_kzalloc(dev, sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return -ENOMEM;
	pd->dev = dev;

	/*
	 * First the presence GPIO: with the stock bitstream nothing decodes
	 * our reg window, and any access to it is an external abort.
	 */
	presence = devm_gpiod_get(dev, "presence", GPIOD_IN);
	if (IS_ERR(presence))
		return dev_err_probe(dev, PTR_ERR(presence),
				     "cannot get presence-gpios\n");
	ret = gpiod_get_value_cansleep(presence);
	if (ret < 0)
		return dev_err_probe(dev, ret, "cannot read presence-gpios\n");
	if (!ret) {
		dev_info(dev, "no PL streamer in the loaded bitstream\n");
		return -ENODEV;
	}

	pd->eth_np = of_parse_phandle(dev->of_node, "ethernet", 0);
	if (!pd->eth_np)
		return dev_err_probe(dev, -EINVAL, "no ethernet phandle\n");
	ret = devm_add_action_or_reset(dev, iqnet_pl_put_node, pd->eth_np);
	if (ret)
		return ret;

	pd->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(pd->regs))
		return PTR_ERR(pd->regs);

	id = readl(pd->regs + IQNET_PL_ID);
	if (id != IQNET_PL_ID_VALUE) {
		dev_err(dev, "presence GPIO is set but ID is %#010x, not %#010x\n",
			id, IQNET_PL_ID_VALUE);
		return -ENODEV;
	}
	pd->version = readl(pd->regs + IQNET_PL_VERSION);
	if (pd->version >> 16 != IQNET_PL_VERSION_MAJOR) {
		dev_err(dev, "unsupported streamer version %u.%u\n",
			pd->version >> 16, pd->version & 0xffff);
		return -ENODEV;
	}
	pd->fifo_depth = readl(pd->regs + IQNET_PL_FIFO_DEPTH);

	if ((pd->version & 0xffff) >= IQNET_PL_VERSION_MINOR_CAPS)
		pd->caps = readl(pd->regs + IQNET_PL_CAPS);
	if (pd->caps & IQNET_PL_CAPS_TX)
		pd->tx_fifo_bytes = readl(pd->regs + IQNET_PL_TX_FIFO_BYTES);

	/* nothing can be armed by us yet */
	iqnet_pl_quiesce(pd);

	mutex_lock(&iqnet_pl.lock);
	if (iqnet_pl.pd) {
		mutex_unlock(&iqnet_pl.lock);
		dev_err(dev, "a PL streamer is already bound\n");
		return -EBUSY;
	}
	WRITE_ONCE(iqnet_pl.pd, pd);
	mutex_unlock(&iqnet_pl.lock);

	platform_set_drvdata(pdev, pd);
	dev_info(dev, "PL streamer %u.%u, caps %#x, RX FIFO %u bytes, TX FIFO %u bytes, via %pOF\n",
		 pd->version >> 16, pd->version & 0xffff, pd->caps,
		 pd->fifo_depth * IQNET_PL_WORD_BYTES, pd->tx_fifo_bytes,
		 pd->eth_np);
	return 0;
}

static void iqnet_pl_remove(struct platform_device *pdev)
{
	struct iqnet_pl_dev *pd = platform_get_drvdata(pdev);

	mutex_lock(&iqnet_pl.lock);
	if (iqnet_pl.rx.active) {
		dev_warn(pd->dev, "unbound during PL RX, stopping it\n");
		iqnet_pl_stop_locked();
	}
	if (iqnet_pl.tx.active) {
		dev_warn(pd->dev, "unbound during PL TX, stopping it\n");
		iqnet_pl_tx_stop_locked();
	}
	/* the reg window is unmapped after we return */
	WRITE_ONCE(iqnet_pl.pd, NULL);
	mutex_unlock(&iqnet_pl.lock);
}

static const struct of_device_id iqnet_pl_of_match[] = {
	{ .compatible = "plutosdr-learn,iqnet-pl-1.0" },
	{ }
};
MODULE_DEVICE_TABLE(of, iqnet_pl_of_match);

static struct platform_driver iqnet_pl_driver = {
	.probe = iqnet_pl_probe,
	.remove = iqnet_pl_remove,
	.driver = {
		.name = "iqnet-pl",
		.of_match_table = iqnet_pl_of_match,
	},
};

int iqnet_pl_init(void)
{
	int ret;

	ret = register_netdevice_notifier(&iqnet_pl.nb);
	if (ret)
		return ret;

	/* a missing streamer is not an error: probe() returns -ENODEV */
	ret = platform_driver_register(&iqnet_pl_driver);
	if (ret)
		unregister_netdevice_notifier(&iqnet_pl.nb);
	return ret;
}

void iqnet_pl_exit(void)
{
	/* remove() disarms whatever is still active */
	platform_driver_unregister(&iqnet_pl_driver);
	unregister_netdevice_notifier(&iqnet_pl.nb);
}
