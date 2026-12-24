// SPDX-License-Identifier: GPL-2.0-only
/*
 * Boots the VideoCore over the ViSSI host bus, runs VCHI on top of it,
 * brings the LCD panel up through the display command service (DSPC) and
 * exposes a 640x480 XRGB8888 KMS device (/dev/dri/card0, plus /dev/fb0
 * through the drm fbdev emulation). Frames are pushed into a dispman
 * resource with vc_bufmanx (service BFMX) and VCHI bulk transfers.
 * Everything here follows the Symbian drivers in the E6 ROM (vcdriver.dll,
 * vchi.dll, dispcommanddrv.dll, display_chipset, vcdispman.dll,
 * vc_bufmanx); the message sequences were captured by running that code in
 * an emulator, see vc-link-notes.md in rapuyama-linux.
 * The bus is driven by PIO from one kernel thread that owns it completely:
 * it boots the VC, sets the display up and then pushes dirty frames.
 */
#include <drm/drm_atomic_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fbdev_shmem.h>
#include <drm/drm_format_helper.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <linux/backlight.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/ctype.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kthread.h>
#include <linux/sched.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>

#include "videocore.h"
#include "vc-late.h"

/* host bus block (phys 0x20025800) */
#define VC_CTRL	0x10
#define VC_STAT	0x14 /* bit 8: bus cycle busy, bit 0: reset busy */
#define VC_DMACTL 0x40
#define VC_DMACNT 0x44 /* halfwords the gfx dma feeds in */
#define VC_CHAN	0x4c /* channel word for the next transfer */
#define VC_WR 0x50 /* one 16-bit write */
#define VC_RD 0x58 /* write 0 starts a 16-bit read, read gets it */
#define VC_MODE	0x60
#define VC_TIM0	0x64
#define VC_TIM1	0x68
#define VC_6C 0x6c
#define VC_90 0x90

#define VC_MODE_DATA 0x100023
#define VC_MODE_STATUS 0x110023

/* status word, see vc_status() */
#define VC_ST_DATA BIT(29)
#define VC_ST_BULK BIT(27)
#define VC_ST_LEN GENMASK(23, 0)

/* cycle timings for 597.33 MHz, FUN_8032fa3c: boot ROM pair, normal pair */
#define VC_TIM_BOOT0 0x08008080
#define VC_TIM_BOOT1 0x023c03c3
#define VC_TIM_NORM0 0x05008050
#define VC_TIM_NORM1 0x017c01c3

#define VC_BOOT_MAGIC0 0xafe45251
#define VC_BOOT_MAGIC1 0xf001bc4e

/* VCHI */
#define FOURCC(a, b, c, d) \
	((u32)(a) | (u32)(b) << 8 | (u32)(c) << 16 | (u32)(d) << 24)
#define FCC_CTRL FOURCC('C', 'T', 'R', 'L')
#define FCC_BULX FOURCC('B', 'U', 'L', 'X')
#define FCC_PAD FOURCC('_', '_', '_', '_')
#define FCC_DISP FOURCC('D', 'I', 'S', 'P')
#define FCC_UPDH FOURCC('U', 'P', 'D', 'H')
#define FCC_DSPC FOURCC('D', 'S', 'P', 'C')
#define FCC_BFMX FOURCC('B', 'F', 'M', 'X')
#define FCC_FSYS FOURCC('F', 'S', 'Y', 'S')
#define FCC_FCON FOURCC('F', 'C', 'O', 'N')
#define FCC_RCAM FOURCC('R', 'C', 'A', 'M')
#define FCC_STIO FOURCC('S', 'T', 'I', 'O')
/* khronos (EGL/GLES/OpenVG) services, registered by vc-main next to DSPC
 * and DISP (stored as NRHK/NHHK/NAHK), the same names as the open
 * raspberry pi khrn client (raspberrypi/userland interface/khronos) */
#define FCC_KHRN FOURCC('K', 'H', 'R', 'N')
#define FCC_KHHN FOURCC('K', 'H', 'H', 'N')
#define FCC_KHAN FOURCC('K', 'H', 'A', 'N')
#define FCC_EGLD FOURCC('E', 'G', 'L', 'D')	/* VC side of khegl_ldd, semaphore signals */

#define VCHI_MAGIC 0xaf05
#define VCHI_PAD 0x50fa
#define VCHI_SLOT 0x1020		/* host tx slot, as the VC asks for */
#define VCHI_SLOT_RX 0x1010		/* host rx slot we announce */
#define VCHI_HOST_SLOTS 15
#define VCHI_MAX_MSG 0x800
#define VCHI_TX_MAX_MSG (VCHI_SLOT - 32) /* entry header and slot terminator */
#define VCHI_BULK_PIECE 0x18000		/* vchi +0x357c */

#define CTRL_CONNECT 0
#define CTRL_QUERY 1
#define CTRL_BULK_REQ 2
#define CTRL_REPLY 5

/* panel / display */
/*
 * gfx dma engine (MeSSI side, phys 0x20024800, irq 0x92), vcdriver.dll
 * FUN_8032a154 (init), FUN_80329c8c (self test), FUN_80329ec8 (one piece),
 * FUN_8032a020 (irq: status +0x18, write the bits back to ack)
 */
#define G_CTRL	0x10	/* sysconfig: reset, idle and standby policy */
#define G_IDLE		0x2015	/* firmware idle and standby policy */
#define G_STAT	0x14	/* bit 0: reset busy */
#define G_IRQ	0x18	/* bit 0: piece done, write back to ack */
#define G_1C	0x1c
#define G_GO	0x40	/* 0x8908 | 0x20, then bit 0 = go */
#define G_44	0x44
#define G_4C	0x4c
#define G_CNT	0x5c	/* moves while the engine runs */
#define G_60	0x60
#define G_64	0x64
#define G_MODE	0x68	/* 0x700000 = self test */
#define G_6C	0x6c
#define G_DIV	0x70	/* logic divider 1, pixel divider >= 2 */
#define G_SIZE	0x7c	/* (w - 1) << 16 | (h - 1), w in halfwords */
#define G_ADDR	0x80	/* source phys */
#define G_88	0x88
#define G_SIZE2	0x8c
#define G_W	0x80	/* Linux bulk width; the ROM chooses dimensions per length */
#define G_LINE	(G_W * 2)

#define VC_W 640
#define VC_H 480
/* 4 bytes a pixel (XRGB8888) or 2 with videocore.rgb565=1 */
#define VC_PITCH (vc->pitch)
#define VC_FB_SIZE (VC_PITCH * VC_H)

static inline u16 vc_565(u32 p)
{
	return (p >> 8 & 0xf800) | (p >> 5 & 0x07e0) | (p >> 3 & 0x001f);
}

#define DSPC_ID	4		/* display chipset interface, E6 = 4 */
#define DSPC_ALL 0xffff

#define DISP_REPLY 0x80000000
#define DISP_RES_CREATE	0x03
#define DISP_OPEN 0x08
#define DISP_SET_BG	0x0d
#define DISP_UPDATE_START 0x10
#define DISP_SUBMIT_SYNC 0x12
#define DISP_ELEMENT_ADD 0x13
#define DISP_ELEMENT_MOD 0x14
#define DISP_ELEMENT_ATTR 0x17	/* ElementChangeAttributes, no reply */
#define ELEM_CHANGE_DEST BIT(2)
#define ELEM_CHANGE_SRC BIT(3)

#define VC_IMG_RES_TYPE	0x2b		/* FUN_80345920(4), XRGB8888 */
#define VC_IMG_BUF_TYPE	0x20008		/* FUN_80345974(4) */
#define VC_IMG_RES_565	1		/* FUN_80345920(0x20), RGB565 */
#define VC_IMG_BUF_565	0x20004		/* FUN_80345974(0x20), 16 bpp */

#define BUFM_WRITE_IMAGE 6

static unsigned int brightness = 0x3f;
module_param(brightness, uint, 0644);
MODULE_PARM_DESC(brightness, "panel DCS 0x51 value (Symbian boots with 0x3f)");

static bool loader_b;
module_param(loader_b, bool, 0444);
MODULE_PARM_DESC(loader_b, "boot with loader B (Symbian's power-up path) instead of A");

static bool matrix;
module_param(matrix, bool, 0444);
MODULE_PARM_DESC(matrix, "send an identity colour matrix instead of Symbian's all zero one");

static bool test_pattern;
module_param(test_pattern, bool, 0444);
MODULE_PARM_DESC(test_pattern, "show colour bars for 3 s once the display is up");

/* we boot the VC cold, so the panel needs Symbian's cold power-up path */
static int cold = 1;
module_param(cold, int, 0444);
MODULE_PARM_DESC(cold, "panel power-up path: 1 = cold (default), 0 = warm, -1 = by DCS 0x0a like Symbian");

static bool dma;
module_param(dma, bool, 0444);
MODULE_PARM_DESC(dma, "require gfx DMA after bring-up; 0 selects PIO explicitly");

static bool dma_irq = true;
module_param(dma_irq, bool, 0444);
MODULE_PARM_DESC(dma_irq, "wait for gfx DMA completion on its IRQ instead of busy polling");

static bool dma_prime;
module_param(dma_prime, bool, 0444);
MODULE_PARM_DESC(dma_prime, "experimental bounded gfx startup pulse without reading the running counter");

static bool camera_probe;
module_param(camera_probe, bool, 0444);
MODULE_PARM_DESC(camera_probe, "after bring-up, ask CTRL for the candidate camera services and log the answers");

static bool fsys;
module_param(fsys, bool, 0644);
MODULE_PARM_DESC(fsys, "serve the VC's file requests (FSYS) from the firmware files vc/fs/<path>, the camera needs them");

static unsigned int fsys_credits = 1;
module_param(fsys_credits, uint, 0644);
MODULE_PARM_DESC(fsys_credits, "VCHI tx credits kept for FSYS answers (the VC may wait for a file before it returns any); 0 off");

static unsigned int bulk_rx_chan = 1;
module_param(bulk_rx_chan, uint, 0644);
MODULE_PARM_DESC(bulk_rx_chan, "bulk receive transport: 1 host bus (Messi), 2..5 CCP 0..3 (Symbian's for STIO, no CCP receiver here)");

static bool khrn_probe;
module_param(khrn_probe, bool, 0444);
MODULE_PARM_DESC(khrn_probe, "after bring-up, try to open the VC khronos services (KHRN/KHHN/KHAN) and log the answer");

static bool disp_probe;
module_param(disp_probe, bool, 0444);
MODULE_PARM_DESC(disp_probe, "after bring-up, move the screen element down 2 s, scroll it up 2 s (dispman ElementChangeAttributes test)");

static bool khrn_draw;
module_param(khrn_draw, bool, 0444);
MODULE_PARM_DESC(khrn_draw, "the VC GL server clears a 320x240 window (magenta), shown in the middle for 10 s");

static bool rgb565;
module_param(rgb565, bool, 0444);
MODULE_PARM_DESC(rgb565, "push 16 bit RGB565 frames (half the bytes on the slow bus)");

static bool partial;
module_param(partial, bool, 0644);
MODULE_PARM_DESC(partial, "push only the changed rows, BROKEN on the phone (the VC ignores the write rects)");

static bool panel_sleep = true;
module_param(panel_sleep, bool, 0644);
MODULE_PARM_DESC(panel_sleep, "display off + sleep in (DCS 0x28, 0x10) while the backlight is 0");

static unsigned int debug = 1;
module_param(debug, uint, 0644);
MODULE_PARM_DESC(debug, "log VCHI messages: 1 = bring-up and first frame, 2 = all");

/* destroy by pid is not tried yet */
static bool khrn_reap;
module_param(khrn_reap, bool, 0644);
MODULE_PARM_DESC(khrn_reap, "free the VC objects of killed GL clients");

/* CTRL type 2 from the VC: {2, fourcc, size, u8 channel, ?, rx size, offset} */
struct vc_bulk_req {
	u32 fourcc;
	u32 size;
	u32 rx_size;
	u32 offset;
	bool valid;
};

struct vc_khrn_req;

/* Buffered boot diagnostics: no printk or extra bus reads during the exchange.
 * This instrumentation coincided with 16/16 successful boots on an E6 that
 * previously failed roughly 3/4 of the time. The cause is not established:
 * these writes change timing and the buffers change memory layout. Preserve
 * both until the startup failure is understood; this is not a proven fix.
 * Keep the first 16 and last 240 status samples, plus each received boot packet.
 */
struct vc_boot_status {
	u32 seq, ticks, previous, raw_a, raw_b, a, b, stage, flags;
	int ret;
};

struct vc_boot_chunk {
	u32 stage, status, offset, count;
};

struct vc_boot_packet {
	u32 len;
	int ret;
	u8 data[0x1100];
};

#define VC_FSYS_MSG 0x100
#define VC_FSYS_QUEUE 64
#define VC_FSYS_FILES 16
#define VC_BULX_QUEUE 16
#define VC_BULX_AGE (5 * HZ)
#define VC_BULK_STALE_MAX (4 << 20)
#define VC_LATE_WINDOW (2 * HZ)
#define VC_BULX_MAX (VCHI_MAX_MSG + 0x20)

struct vc_fsys_rd {
	u32 len;
	unsigned int n;
	u32 piece[16], off[16];
};

struct vc {
	struct device *dev;
	void __iomem *bus;
	struct gpio_desc *run;
	struct clk *clk;

	/* gfx dma (videocore.dma=1): push is then physically contiguous */
	void __iomem *gfx, *pll, *gdiv, *pads;
	bool gfx_ok;	/* init passed */
	int dma_log;	/* log the steps of the first dma piece */
	bool dma_ok;	/* frames go by dma (after the PIO bring-up) */
	int transport_error;	/* a failed PIO or DMA transfer must not be replayed */
	dma_addr_t push_phys;
	int gfx_irq;
	bool gfx_irq_enabled, dma_waiting;
	u32 dma_status;
	struct completion dma_done;

	/* frame stats, logged every 10 s */
	unsigned int st_frames, st_rows;
	u64 st_ns, st_max;
	unsigned long st_next;
	struct task_struct *thread;

	u32 last_status;
	bool rx_armed;

	bool boot_trace;
	u32 boot_stage, boot_status_count, boot_chunk_count, boot_received;
	unsigned long boot_started;
	struct vc_boot_status boot_status[256];
	struct vc_boot_chunk boot_chunks[16];
	struct vc_boot_packet boot_packets[4];

	/* VCHI */
	u8 rx[0x1100];
	u8 *tx;		/* VCHI_SLOT bytes, gfx dma reads it */
	u8 bulk_msg[VCHI_TX_MAX_MSG];
	u32 tx_cur;
	u32 credits_owed; /* rx slots we freed, returned in the next tx */
	int tx_credits;	/* VC rx slots we may still fill */
	bool vc_connected;
	bool host_connected;
	u32 pending_query[8];
	unsigned int npending;
	u32 svc_reply_fourcc, svc_reply_flags, svc_want;
	bool svc_reply_seen;
	u32 disp_reply;
	bool disp_reply_seen;
	u32 updates[16], update_wait;
	unsigned int nupdates;
	bool update_seen;
	int update_error;	/* kept for out-of-tree module layouts, no longer set */
	u8 bufm_reply[0x40];
	/* khronos replies (khrn probe) */
	u8 khrn_rx[0x200];
	u32 khrn_rx_len, khrn_rx_fcc;
	bool khrn_rx_seen;
	bool bufm_reply_seen;
	struct vc_bulk_req bulk_req[8];
	u32 dspc_token;
	u8 dspc_rx[0x40];
	u32 dspc_rx_len;
	bool dspc_rx_seen;

	/* display */
	u32 display, resource, element;
	bool ready;
	bool first_refresh;
	bool te_on;
	unsigned int frames;

	u32 pitch;	/* VC_W * 2 or 4 */
	bool push_ready;	/* push already holds the frame (test pattern) */
	bool push_low;		/* push is the low buffer from lowmem.c */
	unsigned int partial_log;
	u8 row[VC_W * 4];	/* one converted row for the diff */

	/* drm: the plane is copied into fb, the thread pushes fb */
	struct drm_device drm;
	struct drm_simple_display_pipe pipe;
	struct drm_connector conn;
	void *fb;
	/* the push reads a snapshot, a commit mid transfer would mix two frames.
	 * fb_lock covers fb and the snapshot copy */
	void *push;
	struct mutex fb_lock;
	bool dirty;
	/* rows changed since the last push, [band_y0, band_y1), empty = full */
	spinlock_t band_lock;
	u32 band_y0, band_y1;

	/* backlight class: the thread sends DCS 0x51 when bl_pending is set */
	struct backlight_device *bl;
	bool bl_pending;
	bool panel_asleep;
	wait_queue_head_t wq;

	/* /dev/vc-khrn: one request at a time, served by the thread */
	struct miscdevice misc;
	struct mutex khrn_lock;
	struct vc_khrn_req *kreq;
	bool khrn_open;

	/* at the end, so the layouts out-of-tree modules use stay put */
	bool fsys_up;
	struct {
		u32 len;
		u8 msg[VC_FSYS_MSG];
	} fsys_q[VC_FSYS_QUEUE];
	unsigned int fsys_head, fsys_tail;
	const struct firmware *fsys_file[VC_FSYS_FILES];
	u32 fsys_pos[VC_FSYS_FILES];
	unsigned int fsys_nopen;
	char fsys_name[VC_FSYS_MSG];
	struct vc_fsys_rd fsys_rd[VC_FSYS_FILES];

	spinlock_t client_lock;
	void (*client_fn)(void *ctx, u32 fourcc, const u8 *msg, u32 len);
	void *client_ctx;

	u8 *brx;
	u32 brx_fourcc, brx_size, brx_rx, brx_head, brx_got, brx_dropped;
	u32 brx_id, brx_last_st;
	bool brx_hdr;

	struct vc_late disp_late, khrn_late, bufm_late;
	unsigned int client_poll;	/* ms */
	unsigned long rx_last;
	int tx_credits_max;
	bool fsys_serving, fsys_nested;
	struct {
		u32 len;
		unsigned long at;
		u8 msg[VC_BULX_MAX];
	} bulx_q[VC_BULX_QUEUE];
	unsigned int bulx_head, bulx_tail, bulx_lost;
};

static inline u32 vc_rd(struct vc *vc, u32 off)
{
	return readl(vc->bus + off);
}

static inline void vc_wr(struct vc *vc, u32 off, u32 v)
{
	writel(v, vc->bus + off);
}

static int vc_idle(struct vc *vc)
{
	unsigned int i;

	for (i = 0; i < 2000000; i++)
		if (!(vc_rd(vc, VC_STAT) & 0x100))
			return 0;
	dev_err_ratelimited(vc->dev, "host bus stuck busy\n");
	return -EIO;
}

static int vc_chan(struct vc *vc, u32 w)
{
	int ret = vc_idle(vc);

	if (!ret)
		vc_wr(vc, VC_CHAN, w);
	return ret;
}

static int vc_wr16(struct vc *vc, u32 v)
{
	int ret = vc_idle(vc);

	if (!ret)
		vc_wr(vc, VC_WR, v & 0xffff);
	return ret;
}

static int vc_rd16(struct vc *vc, u32 *v)
{
	int ret = vc_idle(vc);

	if (ret)
		return ret;
	vc_wr(vc, VC_RD, 0);
	ret = vc_idle(vc);
	if (!ret)
		*v = vc_rd(vc, VC_RD) & 0xffff;
	return ret;
}

/*
 * status word (FUN_8032bb18): two halfword reads in status mode, a | b << 15,
 * with the firmware's resync rules. bit 29 = data waiting, low 24 bits =
 * length - 1.
 */
static int vc_status(struct vc *vc, u32 *st)
{
	u32 a = 0, b = 0, raw_a, raw_b, flags = 0;
	u32 previous = vc->last_status;
	int ret;

	vc_wr(vc, VC_MODE, VC_MODE_STATUS);
	ret = vc_rd16(vc, &a);
	if (!ret)
		ret = vc_rd16(vc, &b);
	raw_a = a;
	raw_b = b;
	if (!ret && (a & 0x8000)) {
		flags |= 1;
		a = b;
		ret = vc_rd16(vc, &b);
	}
	if (!ret && (b & 0x4000) && !(vc->last_status & VC_ST_DATA)) {
		flags |= 2;
		ret = vc_rd16(vc, &a);
		if (!ret)
			ret = vc_rd16(vc, &b);
	}
	if (!ret)
		*st = vc->last_status = a | b << 15;
	vc_wr(vc, VC_MODE, VC_MODE_DATA);
	if (vc->boot_trace) {
		u32 seq = vc->boot_status_count++;
		u32 slot = seq < 16 ? seq : 16 + (seq - 16) % 240;
		struct vc_boot_status *s = &vc->boot_status[slot];

		*s = (struct vc_boot_status) {
			.seq = seq, .ticks = jiffies - vc->boot_started,
			.previous = previous, .raw_a = raw_a, .raw_b = raw_b,
			.a = a, .b = b, .stage = vc->boot_stage,
			.flags = flags, .ret = ret,
		};
	}
	return ret;
}

/* Firmware FUN_8032a020, IRQ 0x92. Only the IRQ-status register is read.
 * Keep the controller masked until gfx init has completed. */
static irqreturn_t vc_dma_interrupt(int irq, void *data)
{
	struct vc *vc = data;
	u32 st = readl(vc->gfx + G_IRQ) & 0x1ffff;

	(void)irq;
	if (!st)
		return IRQ_NONE;
	writel(st, vc->gfx + G_IRQ);
	if ((st & (1 | 0x40 | 0x8000)) && READ_ONCE(vc->dma_waiting)) {
		/* Keep an earlier error if completion arrives before the worker runs. */
		WRITE_ONCE(vc->dma_status, READ_ONCE(vc->dma_status) | st);
		complete(&vc->dma_done);
	}
	return IRQ_HANDLED;
}

static void vc_dma_irq_stop(struct vc *vc)
{
	if (vc->gfx_irq_enabled) {
		disable_irq(vc->gfx_irq);
		vc->gfx_irq_enabled = false;
	}
}

static int vc_transport_fail(struct vc *vc, int ret)
{
	if (vc->transport_error)
		return vc->transport_error;
	vc_dma_irq_stop(vc);
	WRITE_ONCE(vc->transport_error, ret);
	dev_err(vc->dev, "%s transfer failed (%d), transport stopped\n",
		vc->dma_ok ? "DMA" : "PIO", ret);
	vc->dma_ok = false;
	return ret;
}

static int vc_tx(struct vc *vc, const void *buf, u32 len, u32 chan)
{
	const u8 *p = buf;
	u32 i;
	int ret;

	if (vc->transport_error)
		return vc->transport_error;
	ret = vc_chan(vc, chan);
	for (i = 0; !ret && i < len; i += 2)
		ret = vc_wr16(vc, p[i] | (i + 1 < len ? p[i + 1] << 8 : 0));
	if (!ret)
		ret = vc_chan(vc, 0);
	return ret ? vc_transport_fail(vc, ret) : 0;
}

/*
 * one bulk piece through the gfx dma: channel word, the 256-byte lines by
 * dma, a short tail by PIO, channel word 0 (FUN_80329ec8, FUN_8032a020,
 * FUN_8032a98c). a failed transfer poisons the transport until reinitialization
 */
static int vc_tx_dma(struct vc *vc, const u8 *p, dma_addr_t phys, u32 len,
		     u32 chan)
{
	u32 lines = len / G_LINE, i, st, latch, start;
	int ret;

	if (vc->transport_error)
		return vc->transport_error;
	ret = vc_chan(vc, chan);
	if (ret)
		return vc_transport_fail(vc, ret);
	if (lines) {
		if (vc->gfx_irq_enabled) {
			reinit_completion(&vc->dma_done);
			WRITE_ONCE(vc->dma_status, 0);
			WRITE_ONCE(vc->dma_waiting, true);
		}
		if (vc->dma_log)
			dev_info(vc->dev, "dma 1st piece: addr %pad, %u lines\n",
				 &phys, lines);
		writel(phys, vc->gfx + G_ADDR);
		writel((G_W - 1) << 16 | (lines - 1), vc->gfx + G_SIZE);
		writel((G_W - 1) << 16 | (lines - 1), vc->gfx + G_SIZE2);
		writel(0, vc->gfx + G_6C);
		writel(0x8908, vc->gfx + G_GO);
		/* FUN_8032faa0 then FUN_803296e8: preserve hardware changes
		 * between the latch request and enable, and flush posted writes.
		 */
		latch = readl(vc->gfx + G_GO);
		writel(latch | 0x20, vc->gfx + G_GO);
		start = readl(vc->gfx + G_GO);
		writel(start | 1, vc->gfx + G_GO);
		vc_wr(vc, VC_DMACNT, lines * G_W);
		vc_wr(vc, VC_DMACTL, vc_rd(vc, VC_DMACTL) | 0x11);
		if (vc->gfx_irq_enabled) {
			/* IRQ wakes the worker immediately, independent of timer ticks. */
			ret = wait_for_completion_timeout(&vc->dma_done, msecs_to_jiffies(100)) ? 0 : -ETIMEDOUT;
			if (ret) {
				/* No ISR does not prove no DMA. Mask/synchronize the IRQ,
				 * then inspect only the same status register the poller uses.
				 * Preserve a completion delivered at the timeout boundary.
				 */
				vc_dma_irq_stop(vc);
				st = READ_ONCE(vc->dma_status) | readl(vc->gfx + G_IRQ);
				dev_warn(vc->dev, "gfx IRQ wait expired, hardware status %08x\n", st);
				if ((st & 1) && !(st & (0x40 | 0x8000))) {
					dev_warn(vc->dev, "gfx DMA completed without IRQ wake, continuing DMA with polling\n");
					ret = 0;
				}
			} else {
				st = READ_ONCE(vc->dma_status);
			}
			WRITE_ONCE(vc->dma_waiting, false);
			if (!ret && (!(st & 1) || (st & (0x40 | 0x8000))))
				ret = -EIO;
		} else {
			ret = readl_poll_timeout_atomic(vc->gfx + G_IRQ, st,
						       st & (1 | 0x40 | 0x8000), 1, 100000);
			if (!ret && (!(st & 1) || (st & (0x40 | 0x8000))))
				ret = -EIO;
		}
		if (vc->dma_log) {
			dev_info(vc->dev, "dma 1st piece: %s, irq %08x, ctrl reads %08x %08x, wait %s\n",
				 ret ? "failed" : "done", st, latch, start,
				 vc->gfx_irq_enabled ? "irq" : "poll");
			vc->dma_log = 0;
		}
		/* IRQ handler already acknowledged status. Never inspect a stalled block. */
		if (!vc->gfx_irq_enabled)
			writel(st & 0x1ffff, vc->gfx + G_IRQ);
		if (!ret)
			ret = vc_idle(vc);
		if (ret)
			/* Capture the receiver before clearing enable; no stalled gfx reads */
			dev_err(vc->dev, "gfx DMA error %d: ViSSI status %08x, control %08x, count %08x\n",
				ret, vc_rd(vc, VC_STAT), vc_rd(vc, VC_DMACTL),
				vc_rd(vc, VC_DMACNT));
		vc_wr(vc, VC_DMACTL, vc_rd(vc, VC_DMACTL) & ~0x11);
		if (ret)
			return vc_transport_fail(vc, ret);
	}
	for (i = lines * G_LINE; !ret && i < len; i += 2)
		ret = vc_wr16(vc, p[i] | (i + 1 < len ? p[i + 1] << 8 : 0));
	if (!ret)
		ret = vc_chan(vc, 0);
	return ret ? vc_transport_fail(vc, ret) : 0;
}

/*
 * FUN_8032a118 (divider: gfx clock <= 173 MHz from the pll), FUN_8032f904
 * (reset), FUN_8032a154 (regs), FUN_80329c8c + FUN_80329c10 (self test:
 * 8 halfwords from memory in test mode, must end with +0x18 bit 0)
 */
static int vc_gfx_prime(struct vc *vc)
{
	u32 st;
	int ret;

	/* FUN_80329c8c/FUN_80329c10: start eight halfwords, then stop
	 * before waiting for frame done. Do not inspect the running block:
	 * the old self test hung at an unidentified access. Unlike
	 * the ROM this experimental pulse cannot prove fetch has started.
	 */
	writel(0, vc->gfx + G_1C);
	writel(0x700000, vc->gfx + G_MODE);
	writel(7, vc->gfx + G_SIZE);
	writel(7, vc->gfx + G_SIZE2);
	writel(0x18128, vc->gfx + G_GO);
	writel(0xffffffff, vc->gfx + G_IRQ);
	writel(0x18129, vc->gfx + G_GO);
	udelay(20);
	writel(0x18128, vc->gfx + G_GO);
	ret = readl_poll_timeout_atomic(vc->gfx + G_IRQ, st,
				       st & (1 | 0x40 | 0x8000), 1, 10000);
	if (!ret && (!(st & 1) || (st & (0x40 | 0x8000))))
		ret = -EIO;
	dev_info(vc->dev, "gfx startup pulse: %s, status %08x\n",
		 ret ? "failed" : "done", st);
	/* No reads from any other gfx register after a failed pulse. */
	writel(st & 0x1ffff, vc->gfx + G_IRQ);
	if (ret)
		return ret;
	writel(0, vc->gfx + G_SIZE);
	writel(0, vc->gfx + G_SIZE2);
	writel(0, vc->gfx + G_MODE);
	writel(0x5641, vc->gfx + G_1C);
	return 0;
}

static int vc_gfx_init(struct vc *vc)
{
	u32 r, f, d, t, st;
	int ret;

	/* a step log each, the ramcon keeps the last one if a reg kills us */
	dev_info(vc->dev, "gfx dma init: pll\n");
	r = readl(vc->pll);
	f = ((r >> 5) & 0x7ff) * 38400 / ((r & 0x1f) + 1);	/* kHz */
	d = max(1u, (f + 173000 - 1) / 173000);
	dev_info(vc->dev, "gfx dma init: pll %08x = %u kHz, divider %u\n", r, f, d);
	writel((readl(vc->gdiv) & ~0x30) | ((d - 1) & 3) << 4, vc->gdiv);

	dev_info(vc->dev, "gfx dma init: reset, inherited divisor %08x\n",
		 readl(vc->gfx + G_DIV));
	writel(2, vc->gfx + G_CTRL);
	ret = readl_poll_timeout(vc->gfx + G_STAT, st, !(st & 1), 10, 10000);
	writel(0, vc->gfx + G_CTRL);
	if (ret)
		return ret;

	dev_info(vc->dev, "gfx dma init: regs\n");
	/* FUN_8032a154 idle policy; forcing noidle did not fix the timeout */
	writel(G_IDLE, vc->gfx + G_CTRL);
	writel(0x4005, vc->gfx + G_44);
	writel(0x18108, vc->gfx + G_GO);
	writel(0x200000, vc->gfx + G_64);
	writel(0x900000, vc->gfx + G_MODE);
	writel(0x4000, vc->gfx + G_6C);
	/* FUN_8032a6b4: max(2, gfx kHz / (1e9 / access ps)), 14 or 17 ns */
	writel(0x10002, vc->gfx + G_DIV);
	writel(0, vc->gfx + G_88);
	writel(0x7ff, vc->gfx + G_60);
	writel(0xffffffff, vc->gfx + G_IRQ);
	writel(0x5641, vc->gfx + G_1C);
	writel(0, vc->gfx + G_4C);
	writel(1, vc->gfx + 0xac);
	writel(1, vc->gfx + 0xb0);
	writel(1, vc->gfx + 0xb4);
	t = readl(vc->gfx + 0xa8) + readl(vc->gfx + 0xd4) + readl(vc->gfx + 0x164);
	writel((t - 0x100) | (t - 1) << 16, vc->gfx + 0xa4);
	writel(t - 0x100, vc->gfx + 0x22c);
	writel(0x8d, vc->gfx + 0xa0);
	writel(vc->push_phys, vc->gfx + G_ADDR);
	if (dma_prime) {
		ret = vc_gfx_prime(vc);
		if (ret)
			return ret;
	}

	/*
	 * no self test: the test mode run killed the phone. but it ends with
	 * mode 0 (FUN_80329c8c: +0x68 = 0, +0x18 = ~0, +0x1c = 0x5641), and
	 * that is what every Symbian piece runs in, not the 0x900000 above
	 */
	writel(0, vc->gfx + G_MODE);
	writel(0xffffffff, vc->gfx + G_IRQ);
	writel(0x5641, vc->gfx + G_1C);
	dev_info(vc->dev, "gfx dma: pll %u kHz, div %u, pixel div %08x, fifo %u, sysconfig %04x, init done\n",
		 f, d, readl(vc->gfx + G_DIV), t, G_IDLE);
	vc->dma_log = 1;
	if (!ret && vc->gfx_irq > 0) {
		enable_irq(vc->gfx_irq);
		vc->gfx_irq_enabled = true;
	}
	return ret;
}

static void vc_timings(struct vc *vc, bool boot)
{
	if (vc_idle(vc))
		return;
	vc_wr(vc, VC_TIM0, boot ? VC_TIM_BOOT0 : VC_TIM_NORM0);
	vc_wr(vc, VC_TIM1, boot ? VC_TIM_BOOT1 : VC_TIM_NORM1);
}

static void vc_pads_init(struct vc *vc)
{
	u32 old[3];
	unsigned int i;
	static const u32 mask[] = { 0x77777700, 0x77777777, 0x07770077 };
	static const u32 value[] = { 0x44444400, 0x44444444, 0x04440044 };

	/* FUN_80329a10: small dma and PIO share function 4 */
	for (i = 0; i < ARRAY_SIZE(mask); i++) {
		old[i] = readl(vc->pads + i * 0x10);
		writel((old[i] & ~mask[i]) | value[i], vc->pads + i * 0x10);
	}
	dev_info(vc->dev, "host pads: %08x %08x %08x -> function 4\n",
		 old[0], old[1], old[2]);
}

/*
 * FUN_8032fb08 + FUN_8032a368, always: whatever Symbian left (it may have
 * been in the middle of something, or idle with its dma side off) must not
 * decide how our bus and dma run
 */
static int vc_bus_init(struct vc *vc)
{
	u32 st;
	int ret;

	dev_info(vc->dev, "bus left by symbian: mode %08x dmactl %08x 6c %08x 90 %08x tim %08x %08x\n",
		 vc_rd(vc, VC_MODE), vc_rd(vc, VC_DMACTL), vc_rd(vc, VC_6C),
		 vc_rd(vc, VC_90), vc_rd(vc, VC_TIM0), vc_rd(vc, VC_TIM1));
	vc_wr(vc, VC_CTRL, 0x0a);
	ret = readl_poll_timeout(vc->bus + VC_STAT, st, !(st & 1), 10, 10000);
	if (ret) {
		dev_err(vc->dev, "bus reset timed out: %08x\n", st);
		return ret;
	}
	vc_wr(vc, VC_CTRL, 0x11);
	vc_wr(vc, VC_MODE, VC_MODE_DATA);
	vc_wr(vc, VC_6C, 0x10);
	vc_wr(vc, VC_90, 0x6d60);
	vc_wr(vc, VC_DMACTL, 0x64);
	if (vc_idle(vc))
		return -EIO;
	vc_wr(vc, VC_DMACTL, vc_rd(vc, VC_DMACTL) & ~0x11);
	return vc_chan(vc, 0);
}

/*
 * one message from the VC: status until bit 29, then (len + 1) bytes as
 * halfwords, max 0x800 per round, and two status reads after the last one.
 */
static int vc_rx(struct vc *vc, u8 *buf, u32 max, u32 *len,
		 unsigned int timeout_ms)
{
	unsigned long end = jiffies + msecs_to_jiffies(timeout_ms);
	u32 st, got = 0, v, n, c, i;
	bool first = true, bulk = false;
	unsigned int spins = 0;
	int ret;

	if (vc->transport_error)
		return vc->transport_error;
	if (!vc->rx_armed) {
		ret = vc_chan(vc, 0);
		if (ret)
			return ret;
		vc->rx_armed = true;
	}
	/* the firmware drops one status read at the start */
	ret = vc_status(vc, &st);
	if (ret)
		return ret;
	for (;;) {
		for (;;) {
			ret = vc_status(vc, &st);
			if (ret)
				return ret;
			if (vc->brx && st != vc->brx_last_st) {
				dev_dbg(vc->dev, "bulk rx: status %08x\n", st);
				vc->brx_last_st = st;
			}
			if (st & VC_ST_DATA)
				break;
			/* timeout 0 = one look (the thread loop polls) */
			if (!timeout_ms && first)
				return -EAGAIN;
			if (time_after(jiffies, end))
				return first ? -EAGAIN : -ETIMEDOUT;
			/* periodic timer only: any sleep is a jiffy, so spin ~2 ms first */
			if (spins++ < 200)
				udelay(10);
			else
				usleep_range(200, 500);
		}
		n = (st & VC_ST_LEN) + 1;
		c = min(n, 0x800u);
		if (first && vc->brx)
			dev_dbg(vc->dev, "bulk rx: transfer, status %08x, %u bytes\n",
				 st, n);
		if (first && (st & VC_ST_BULK)) {
			bulk = true;
			if (vc->brx && vc->brx_head + vc->brx_got + n <= vc->brx_size) {
				buf = vc->brx + vc->brx_head + vc->brx_got;
				max = n;
			} else {
				buf = NULL;
				max = n;
				vc->brx_dropped += n;
			}
		}
		if (vc->boot_trace) {
			u32 slot = vc->boot_chunk_count++;

			if (slot < ARRAY_SIZE(vc->boot_chunks))
				vc->boot_chunks[slot] = (struct vc_boot_chunk) {
					.stage = vc->boot_stage, .status = st,
					.offset = got, .count = c,
				};
		}
		if (got + c > max)
			return -EOVERFLOW;
		for (i = 0; i < c; i += 2) {
			ret = vc_rd16(vc, &v);
			if (ret)
				return ret;
			if (!buf)
				continue;
			buf[got + i] = v;
			if (i + 1 < c)
				buf[got + i + 1] = v >> 8;
			if (vc->boot_trace)
				vc->boot_received = got + min(i + 2, c);
		}
		got += c;
		first = false;
		if (c == n)
			break;
		/* a vga camera frame is ~100 ms of pio: the modem runtime must answer the dsp every 10 ms */
		cond_resched();
		/* a message is coming: the rest gets the normal wait */
		end = jiffies + msecs_to_jiffies(timeout_ms ? timeout_ms : 20);
	}
	vc_status(vc, &st);
	vc_status(vc, &st);
	if (bulk) {
		if (buf)
			vc->brx_got += got;
		return -EAGAIN;
	}
	*len = got;
	return 0;
}

/* ---- boot (DVCDriver::Boot) ---- */

static int vc_rx_boot(struct vc *vc, u32 *type, u32 *value)
{
	__le32 *w = (__le32 *)vc->rx;
	struct vc_boot_packet *packet = NULL;
	u32 n = 0;
	int ret;

	if (vc->boot_trace) {
		if (vc->boot_stage < ARRAY_SIZE(vc->boot_packets))
			packet = &vc->boot_packets[vc->boot_stage];
		vc->boot_stage++;
		vc->boot_received = 0;
	}
	ret = vc_rx(vc, vc->rx, sizeof(vc->rx), &n, 2000);
	if (packet) {
		packet->ret = ret;
		packet->len = ret ? vc->boot_received : n;
		memcpy(packet->data, vc->rx, packet->len);
	}
	if (ret)
		return ret;
	if (n != 32 || le32_to_cpu(w[0]) != VC_BOOT_MAGIC0 ||
	    le32_to_cpu(w[7]) != VC_BOOT_MAGIC1) {
		dev_err(vc->dev, "unexpected boot message (%u bytes)\n", n);
		return -EPROTO;
	}
	*type = le32_to_cpu(w[1]) >> 24;
	*value = le32_to_cpu(w[1]) & 0xffffff;
	return 0;
}

static void vc_boot_trace_dump(struct vc *vc, int result)
{
	u32 i, j, count = vc->boot_status_count;

	vc->boot_trace = false;
	dev_info(vc->dev,
		 "bootdiag-v1: result=%d stages=%u status_reads=%u chunks=%u HZ=%u dma=%u loader_b=%u; first16/last240 statuses; no extra MMIO reads\n",
		 result, vc->boot_stage, count, vc->boot_chunk_count,
		 HZ, dma, loader_b);
	for (i = 0; i < count; i++) {
		u32 slot;
		struct vc_boot_status *s;

		if (i >= 16 && count > 256 && i < count - 240) {
			i = count - 240 - 1;
			continue;
		}
		slot = i < 16 ? i : 16 + (i - 16) % 240;
		s = &vc->boot_status[slot];
		dev_info(vc->dev,
			 "bootdiag: status #%u t=%u stage=%u prev=%08x raw=%04x/%04x final=%04x/%04x resync=%x ret=%d\n",
			 s->seq, s->ticks, s->stage, s->previous,
			 s->raw_a, s->raw_b, s->a, s->b, s->flags, s->ret);
	}
	for (i = 0; i < min_t(u32, vc->boot_chunk_count,
			      ARRAY_SIZE(vc->boot_chunks)); i++) {
		struct vc_boot_chunk *c = &vc->boot_chunks[i];

		dev_info(vc->dev,
			 "bootdiag: chunk #%u stage=%u status=%08x offset=%u count=%u\n",
			 i, c->stage, c->status, c->offset, c->count);
	}
	for (i = 0; i < min_t(u32, vc->boot_stage,
			      ARRAY_SIZE(vc->boot_packets)); i++) {
		struct vc_boot_packet *p = &vc->boot_packets[i];

		dev_info(vc->dev, "bootdiag: packet stage=%u rx_ret=%d bytes=%u\n",
			 i + 1, p->ret, p->len);
		for (j = 0; j < p->len; j += 32)
			dev_info(vc->dev, "bootdiag: data stage=%u +%04x: %*ph\n",
				 i + 1, j, min_t(u32, 32, p->len - j), p->data + j);
	}
}

static int vc_send_image(struct vc *vc, const char *name)
{
	const struct firmware *img, *trl;
	char path[48];
	__le32 hdr[8];
	u8 *buf;
	u32 len, i;
	int ret;

	snprintf(path, sizeof(path), "vc/%s.bin", name);
	ret = request_firmware(&img, path, vc->dev);
	if (ret)
		return ret;
	snprintf(path, sizeof(path), "vc/%s.trl", name);
	ret = request_firmware(&trl, path, vc->dev);
	if (ret)
		goto out_img;
	if (trl->size != 20) {
		ret = -EINVAL;
		goto out;
	}
	len = ALIGN(img->size, 16);
	buf = vzalloc(len);
	if (!buf) {
		ret = -ENOMEM;
		goto out;
	}
	memcpy(buf, img->data, img->size);

	hdr[0] = cpu_to_le32(VC_BOOT_MAGIC0);
	hdr[1] = cpu_to_le32(0x02000000 | (img->size & 0xffffff));
	memcpy(&hdr[2], trl->data, 20);
	hdr[7] = cpu_to_le32(VC_BOOT_MAGIC1);

	/* image on tx channel 1 (word 3), then the header on tx 0 (word 2) */
	ret = vc_tx(vc, buf, len, 3);
	if (!ret)
		ret = vc_tx(vc, hdr, sizeof(hdr), 2);
	vfree(buf);
	for (i = 0; i < 5; i++)
		msleep(20);
out:
	release_firmware(trl);
out_img:
	release_firmware(img);
	return ret;
}

static int vc_boot(struct vc *vc)
{
	u32 type, value;
	int ret;

	/* VC in reset first, like Symbian's cold start: bus and dma init under it */
	gpiod_set_value_cansleep(vc->run, 0);
	vc_pads_init(vc);
	ret = vc_bus_init(vc);
	if (ret)
		return ret;
	if (dma) {
		ret = vc_gfx_init(vc);
		if (ret) {
			WRITE_ONCE(vc->transport_error, ret);
			dev_err(vc->dev, "required gfx DMA init failed: %d\n", ret);
			return ret;
		}
		vc->gfx_ok = true;
	}
	vc_timings(vc, true);
	vc->rx_armed = false;
	vc->last_status = 0;

	gpiod_set_value_cansleep(vc->run, 0);
	msleep(50);
	gpiod_set_value_cansleep(vc->run, 1);

	ret = vc_rx_boot(vc, &type, &value);
	if (ret)
		return ret;
	if (type != 1)
		return -EPROTO;

	/* loader A acks (3/1) and then says hello (1), loader B says hello at once */
	ret = vc_send_image(vc, loader_b ? "vc-loader-b" : "vc-loader-a");
	if (ret)
		return ret;
	ret = vc_rx_boot(vc, &type, &value);
	if (ret)
		return ret;
	dev_info(vc->dev, "loader answered %u/%u\n", type, value);
	if (type == 3 && value == 1)
		ret = vc_rx_boot(vc, &type, &value);
	if (ret || type != 1)
		return ret ?: -EPROTO;

	ret = vc_send_image(vc, "vc-main");
	if (ret)
		return ret;
	ret = vc_rx_boot(vc, &type, &value);
	if (ret || type != 3 || value != 1)
		return ret ?: -EPROTO;

	vc_timings(vc, false);
	dev_info(vc->dev, "VideoCore booted\n");
	return 0;
}

static void vchi_slot_begin(struct vc *vc)
{
	vc->tx_cur = 0;
}

/*
 * one entry: u16 0xaf05 | u16 entry size | u32 fourcc | u32 timestamp |
 * u16 credit | u16 payload size | payload, 16-byte aligned
 */
static int vchi_slot_msg(struct vc *vc, u32 fourcc, const void *data, u32 n)
{
	u32 ent = ALIGN(n + 16, 16);
	u8 *h = vc->tx + vc->tx_cur;

	if (vc->tx_cur + ent > VCHI_SLOT - 16 ||
	    n > (fourcc == FCC_BULX ? VCHI_TX_MAX_MSG : VCHI_MAX_MSG))
		return -E2BIG;
	memset(h, 0, ent);
	put_unaligned_le16(VCHI_MAGIC, h);
	put_unaligned_le16(ent, h + 2);
	put_unaligned_le32(fourcc, h + 4);
	put_unaligned_le16(vc->credits_owed, h + 12);
	vc->credits_owed = 0;
	put_unaligned_le16(n, h + 14);
	if (n)
		memcpy(h + 16, data, n);
	vc->tx_cur += ent;
	return 0;
}

static int vchi_pump(struct vc *vc, unsigned int timeout_ms, bool *cond);

/* close the slot like FUN_80331994: pad to 0x1010, then a 16-byte end entry */
static int vchi_slot_send(struct vc *vc)
{
	u8 *h;
	int ret;

	/* FSYS answers keep a credit reserve: serving FSYS here would overwrite the slot being sent */
	int floor = vc->fsys_serving || vc->tx_credits_max < 4 ? 0 :
		    min_t(int, READ_ONCE(fsys_credits), vc->tx_credits_max / 4);

	if (vc->transport_error)
		return vc->transport_error;
	while (vc->tx_credits <= floor) {
		ret = vchi_pump(vc, 1000, NULL);
		if (ret)
			return ret;
		if (vc->tx_credits <= floor) {
			dev_warn_ratelimited(vc->dev, "no VCHI tx credits (%d, %d kept for FSYS)\n",
					     vc->tx_credits, floor);
			return -EBUSY;
		}
	}
	if (vc->tx_cur < VCHI_SLOT - 16) {
		h = vc->tx + vc->tx_cur;
		memset(h, 0, VCHI_SLOT - 16 - vc->tx_cur);
		put_unaligned_le16(VCHI_PAD, h);
		put_unaligned_le16(VCHI_SLOT - 16 - vc->tx_cur, h + 2);
		put_unaligned_le32(FCC_PAD, h + 4);
	}
	h = vc->tx + VCHI_SLOT - 16;
	memset(h, 0, 16);
	put_unaligned_le16(VCHI_MAGIC, h);
	put_unaligned_le16(16, h + 2);
	put_unaligned_le32(FCC_PAD, h + 4);
	vc->tx_credits--;
	/* Symbian: PIO only up to 48 bytes, everything longer by dma */
	if (vc->dma_ok) {
		u32 bytes = VCHI_SLOT / G_LINE * G_LINE;
		dma_addr_t a = dma_map_single(vc->dev, vc->tx, bytes,
					      DMA_TO_DEVICE);

		if (dma_mapping_error(vc->dev, a)) {
			return vc_transport_fail(vc, -EIO);
		}
		ret = vc_tx_dma(vc, vc->tx, a, VCHI_SLOT, 0);
		dma_unmap_single(vc->dev, a, bytes, DMA_TO_DEVICE);
		return ret;
	}
	return vc_tx(vc, vc->tx, VCHI_SLOT, 0);
}

static void vchi_log(struct vc *vc, const char *dir, u32 fourcc,
		     const void *data, u32 n)
{
	if (debug > 1 || (debug && vc->frames < 2))
		dev_info(vc->dev, "%s %4.4s %3u: %*ph\n", dir, (char *)&fourcc,
			 n, min_t(u32, n, 32), data);
}

static int vchi_send(struct vc *vc, u32 fourcc, const void *data, u32 n)
{
	int ret;

	if (vc->transport_error)
		return vc->transport_error;
	vchi_log(vc, "tx", fourcc, data, n);
	vchi_slot_begin(vc);
	ret = vchi_slot_msg(vc, fourcc, data, n);
	if (!ret)
		ret = vchi_slot_send(vc);
	return ret;
}

static void vchi_ctrl_msg(struct vc *vc, const u8 *pl, u32 size)
{
	u32 type = get_unaligned_le32(pl);
	unsigned int i;

	switch (type) {
	case CTRL_CONNECT:
		if (size >= 16) {
			vc->vc_connected = true;
			vc->tx_credits = get_unaligned_le32(pl + 12);
			vc->tx_credits_max = vc->tx_credits;
		}
		break;
	case CTRL_QUERY:
		/* the VC asks for a host service: we have none */
		if (size >= 8 && vc->npending < ARRAY_SIZE(vc->pending_query))
			vc->pending_query[vc->npending++] =
				get_unaligned_le32(pl + 4);
		break;
	case CTRL_BULK_REQ:
		/* {2, fourcc, size, channel byte, ...}: the VC wants data */
		if (size >= 12) {
			for (i = 0; i < ARRAY_SIZE(vc->bulk_req); i++)
				if (!vc->bulk_req[i].valid)
					break;
			if (i == ARRAY_SIZE(vc->bulk_req)) {
				dev_warn(vc->dev, "bulk request queue full\n");
				break;
			}
			vc->bulk_req[i].fourcc = get_unaligned_le32(pl + 4);
			vc->bulk_req[i].size = get_unaligned_le32(pl + 8);
			vc->bulk_req[i].rx_size = vc->bulk_req[i].size;
			vc->bulk_req[i].offset = 0;
			if (size >= 0x1c) {
				vc->bulk_req[i].rx_size = get_unaligned_le32(pl + 0x14);
				vc->bulk_req[i].offset = get_unaligned_le32(pl + 0x18);
			}
			vc->bulk_req[i].valid = true;
		}
		break;
	case CTRL_REPLY:
		if (size >= 12) {
			vc->svc_reply_fourcc = get_unaligned_le32(pl + 4);
			vc->svc_reply_flags = get_unaligned_le32(pl + 8);
			vc->svc_reply_seen = vc->svc_reply_fourcc == vc->svc_want;
			if (!vc->svc_reply_seen)
				dev_warn(vc->dev, "service reply for %4.4s while opening %4.4s dropped\n",
					 (char *)&vc->svc_reply_fourcc, (char *)&vc->svc_want);
		}
		break;
	}
}

/* UPDH carries the completed update handle (ROM vcdispmanvchi 80344f2c).
 * The VC worker owns both the queue and waiter: no IRQ-side queue access. */
static void vc_update_done(struct vc *vc, u32 update)
{
	unsigned int i;

	if (!update)
		return;
	if (update == vc->update_wait) {
		vc->update_seen = true;
		return;
	}
	for (i = 0; i < vc->nupdates; i++)
		if (vc->updates[i] == update)
			return;
	if (vc->nupdates == ARRAY_SIZE(vc->updates)) {
		/* a completion nobody waits for is the oldest: drop it, not the display */
		memmove(&vc->updates[0], &vc->updates[1],
			sizeof(vc->updates[0]) * (ARRAY_SIZE(vc->updates) - 1));
		vc->nupdates--;
		dev_warn_ratelimited(vc->dev, "update queue full, dropped the oldest\n");
	}
	vc->updates[vc->nupdates++] = update;
}

/* called while a slot is parsed: only queue, vc_fsys_serve answers */
static void vc_fsys_queue(struct vc *vc, const u8 *pl, u32 size)
{
	unsigned int i = vc->fsys_head % VC_FSYS_QUEUE;

	if (vc->fsys_head - vc->fsys_tail >= VC_FSYS_QUEUE) {
		dev_err_ratelimited(vc->dev, "fsys: request queue full\n");
		return;
	}
	vc->fsys_q[i].len = min_t(u32, size, VC_FSYS_MSG);
	memcpy(vc->fsys_q[i].msg, pl, vc->fsys_q[i].len);
	vc->fsys_head++;
}

/* below 0x800 bytes a BULX is all inline and often comes before its receive is posted */
static void vchi_bulx_trim(struct vc *vc)
{
	while (vc->bulx_tail != vc->bulx_head) {
		unsigned int i = vc->bulx_tail % VC_BULX_QUEUE;

		if (vc->bulx_q[i].len && time_before(jiffies, vc->bulx_q[i].at + VC_BULX_AGE))
			break;
		if (vc->bulx_q[i].len) {
			vc->bulx_lost++;
			dev_warn(vc->dev, "bulk rx: early BULX %4.4s %u never asked for, dropped\n",
				 (char *)vc->bulx_q[i].msg,
				 get_unaligned_le32(vc->bulx_q[i].msg + 4));
		}
		vc->bulx_tail++;
	}
}

static void vchi_bulx_rx(struct vc *vc, const u8 *pl, u32 size)
{
	u32 total, rx, head, tail, i;

	if (size < 0x1c)
		return;
	dev_dbg(vc->dev, "bulk rx: BULX %*ph\n", min_t(u32, size, 40), pl);
	total = get_unaligned_le32(pl + 4);
	rx = get_unaligned_le32(pl + 16);
	head = get_unaligned_le16(pl + 24);
	tail = get_unaligned_le16(pl + 26);
	if (!vc->brx || vc->brx_hdr || get_unaligned_le32(pl) != vc->brx_fourcc ||
	    total != vc->brx_size) {
		if (rx || total >= VCHI_MAX_MSG || size > VC_BULX_MAX) {
			dev_warn_ratelimited(vc->dev, "bulk rx: BULX %4.4s %u nobody asked for\n",
					     (char *)pl, total);
			return;
		}
		vchi_bulx_trim(vc);
		if (vc->bulx_head - vc->bulx_tail >= VC_BULX_QUEUE) {
			vc->bulx_lost++;
			dev_err_ratelimited(vc->dev, "bulk rx: early BULX queue full, %u lost\n",
					    vc->bulx_lost);
			return;
		}
		i = vc->bulx_head++ % VC_BULX_QUEUE;
		memcpy(vc->bulx_q[i].msg, pl, size);
		vc->bulx_q[i].len = size;
		vc->bulx_q[i].at = jiffies;
		return;
	}
	if (head + rx + tail != total || 0x1c + head + tail > size) {
		dev_warn_ratelimited(vc->dev, "bulk rx: bad BULX %u = %u + %u + %u, posted %u\n",
				     total, head, rx, tail, vc->brx_size);
		return;
	}
	if (head && vc->brx_got && !vc->brx_head)
		memmove(vc->brx + head, vc->brx, vc->brx_got);
	memcpy(vc->brx, pl + 0x1c, head);
	memcpy(vc->brx + total - tail, pl + 0x1c + head, tail);
	vc->brx_head = head;
	vc->brx_rx = rx;
	vc->brx_size = total;
	vc->brx_hdr = true;
}

static void vchi_handle_slot(struct vc *vc, u32 n)
{
	u32 off = 0;

	vc->credits_owed++;
	while (off + 16 <= n) {
		const u8 *h = vc->rx + off;
		u32 magic = get_unaligned_le16(h);
		u32 ent = get_unaligned_le16(h + 2);
		u32 fcc = get_unaligned_le32(h + 4);
		u32 size = get_unaligned_le16(h + 14);
		const u8 *pl = h + 16;

		if (ent < 16 || off + ent > n || size > ent - 16)
			return;
		if (magic == VCHI_MAGIC) {
			vc->tx_credits += get_unaligned_le16(h + 12);
			if (fcc != FCC_PAD && (size || fcc != FCC_CTRL))
				vchi_log(vc, "rx", fcc, pl, size);
			if (fcc == FCC_CTRL && size >= 4) {
				vchi_ctrl_msg(vc, pl, size);
			} else if (fcc == FCC_DISP && size == 4 &&
				   vc_late_take(&vc->disp_late, jiffies)) {
				dev_warn(vc->dev, "DISP: late reply dropped\n");
			} else if (fcc == FCC_DISP && size == 4) {
				vc->disp_reply = get_unaligned_le32(pl);
				vc->disp_reply_seen = true;
			} else if (fcc == FCC_UPDH && size >= 4) {
				vc_update_done(vc, get_unaligned_le32(pl));
			} else if (fcc == FCC_BFMX &&
				   vc_late_take(&vc->bufm_late, jiffies)) {
				dev_warn(vc->dev, "BFMX: late reply dropped\n");
			} else if (fcc == FCC_BFMX) {
				memset(vc->bufm_reply, 0, sizeof(vc->bufm_reply));
				memcpy(vc->bufm_reply, pl,
				       min_t(u32, size, sizeof(vc->bufm_reply)));
				vc->bufm_reply_seen = true;
			} else if (fcc == FCC_FSYS && size >= 4) {
				vc_fsys_queue(vc, pl, size);
			} else if (fcc == FCC_RCAM || fcc == FCC_STIO) {
				spin_lock(&vc->client_lock);
				if (vc->client_fn)
					vc->client_fn(vc->client_ctx, fcc, pl, size);
				spin_unlock(&vc->client_lock);
			} else if (fcc == FCC_BULX) {
				vchi_bulx_rx(vc, pl, size);
			} else if (fcc == FCC_KHAN) {
				/* you people are insane and i hate you */
			} else if ((fcc == FCC_KHRN || fcc == FCC_KHHN) &&
				   vc_late_take(&vc->khrn_late, jiffies)) {
				dev_warn(vc->dev, "KHRN: late reply dropped\n");
			} else if (fcc == FCC_KHRN || fcc == FCC_KHHN) {
				vc->khrn_rx_len = min_t(u32, size,
							sizeof(vc->khrn_rx));
				memcpy(vc->khrn_rx, pl, vc->khrn_rx_len);
				vc->khrn_rx_fcc = fcc;
				vc->khrn_rx_seen = true;
			} else if (fcc == FCC_DSPC) {
				/* {token, status[, len, data]} */
				vc->dspc_rx_len = min_t(u32, size,
							sizeof(vc->dspc_rx));
				memcpy(vc->dspc_rx, pl, vc->dspc_rx_len);
				vc->dspc_rx_seen = true;
			}
		}
		off += ent;
	}
}

/* answer "not here" to the VC's service queries, once we are connected */
static void vchi_answer_queries(struct vc *vc)
{
	while (vc->host_connected && vc->npending) {
		u32 r[3] = { CTRL_REPLY, vc->pending_query[--vc->npending], 0 };

		vchi_send(vc, FCC_CTRL, r, sizeof(r));
	}
}

/*
 * read and handle slots until *cond or the timeout. Nothing is sent while a
 * slot is being parsed: sending may have to read (credits) into vc->rx.
 */
static void vc_fsys_poll(struct vc *vc, bool nested);

static int vchi_pump(struct vc *vc, unsigned int timeout_ms, bool *cond)
{
	unsigned long end = jiffies + msecs_to_jiffies(timeout_ms);
	u32 n;
	int ret;

	while (!(cond && *cond)) {
		/* timeout 0 (the thread loop): drain what is there and go */
		ret = vc_rx(vc, vc->rx, sizeof(vc->rx), &n, timeout_ms ? 20 : 0);
		if (!ret) {
			vc->rx_last = jiffies;
			vchi_handle_slot(vc, n);
			vchi_answer_queries(vc);
			if (!timeout_ms)
				continue;
		} else if (ret != -EAGAIN) {
			return ret;
		}
		/* the VC's answer may wait for a camera file it asked for */
		if (cond)
			vc_fsys_poll(vc, true);
		if (!timeout_ms || time_after(jiffies, end))
			return cond ? -ETIMEDOUT : 0;
	}
	return 0;
}

/* A completion may arrive during any other RPC, before this wait is queued. */
static int vc_update_wait(struct vc *vc, u32 update)
{
	unsigned int i;
	int ret;

	if (!update)
		return -EINVAL;
	for (i = 0; i < vc->nupdates; i++) {
		if (vc->updates[i] != update)
			continue;
		vc->updates[i] = vc->updates[--vc->nupdates];
		return 0;
	}
	vc->update_wait = update;
	vc->update_seen = false;
	ret = vchi_pump(vc, 2000, &vc->update_seen);
	vc->update_wait = 0;
	if (ret)
		dev_warn_ratelimited(vc->dev, "update %#x: %d\n", update, ret);
	return ret;
}

/* hand rx slots back when the VC keeps talking and we don't */
static void vchi_return_credits(struct vc *vc)
{
	if (vc->host_connected && vc->credits_owed >= VCHI_HOST_SLOTS / 2)
		vchi_send(vc, FCC_CTRL, NULL, 0);
}

static int vchi_connect(struct vc *vc)
{
	u32 hello[5] = { CTRL_CONNECT, 1, VCHI_SLOT_RX, VCHI_HOST_SLOTS,
			 VCHI_MAX_MSG };
	int ret;

	ret = vchi_pump(vc, 5000, &vc->vc_connected);
	if (ret)
		return ret;
	if (vc->tx_credits <= 0)
		vc->tx_credits = 1;
	ret = vchi_send(vc, FCC_CTRL, hello, sizeof(hello));
	if (ret)
		return ret;
	vc->host_connected = true;
	vchi_answer_queries(vc);
	return 0;
}

/*
 * client open (FUN_80336d14): {1, fourcc, flags}, flags = 0x10 | 8 (service
 * has a callback) | 4 (callback param) | 2 (crc). The VC answers {5, fourcc,
 * flags}: bit 0 available, bit 1 crc, bit 2/3 unaligned bulk rx/tx.
 */
static int vchi_open_flags(struct vc *vc, u32 fourcc, u32 flags)
{
	u32 req[3] = { CTRL_QUERY, fourcc, flags };
	int ret;

	vc->svc_want = fourcc;
	vc->svc_reply_seen = false;
	ret = vchi_send(vc, FCC_CTRL, req, sizeof(req));
	if (!ret)
		ret = vchi_pump(vc, 3000, &vc->svc_reply_seen);
	if (ret)
		return ret;
	if (!(vc->svc_reply_flags & 1)) {
		dev_err(vc->dev, "service %4.4s not available\n", (char *)&fourcc);
		return -ENODEV;
	}
	if (vc->svc_reply_flags & 2)
		dev_warn(vc->dev, "%4.4s: the VC wants crcs, not implemented\n",
			 (char *)&fourcc);
	return 0;
}

static int vchi_open(struct vc *vc, u32 fourcc)
{
	return vchi_open_flags(vc, fourcc, 0x10);
}

static struct vc_bulk_req *vchi_find_bulk_req(struct vc *vc, u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vc->bulk_req); i++)
		if (vc->bulk_req[i].valid && vc->bulk_req[i].fourcc == fourcc)
			return &vc->bulk_req[i];
	return NULL;
}

/*
 * bulk transmit (FUN_803375f0 -> FUN_803338ec / FUN_803337f8 / FUN_80333678 /
 * FUN_803334bc / FUN_803331cc), for a service that allows unaligned bulk
 * (BFMX: callback param set -> service +0x6c). One BULX message carries a
 * 0x1c-byte header {fourcc, size, piece size, crc, rx size, u16 head
 * offset, u8 has rx, u8 0, u16 head bytes, u16 tail bytes} plus the
 * unaligned head/tail inline:
 * below the VC's max message (0x800) it all goes inline, no request
 * otherwise the VC first asks with CTRL type 2; the 32-byte aligned part
 * goes on bulk channel 1 in pieces of 0x18000: channel word
 * (flags | 1) & 7 = 1, the last piece 3 (flag 2), each ended with word 0
 */
static int vchi_bulk_answer(struct vc *vc, u32 fourcc, struct vc_bulk_req *req,
			    const u8 *data, u32 size);

/* a timed-out upload's late request: the VC blocks every later bulk until it has its bytes, so zeros */
static int vchi_bulk_stale(struct vc *vc, u32 fourcc, struct vc_bulk_req *req)
{
	u8 *zero;
	int ret;

	/* nothing we upload is bigger: a request beyond it is garbage */
	if (req->size > VC_BULK_STALE_MAX) {
		dev_err(vc->dev, "bulk %4.4s: late request for %u bytes refused\n",
			(char *)&fourcc, req->size);
		return -EINVAL;
	}
	dev_warn(vc->dev, "bulk %4.4s: late request for %u bytes, sent zeros\n",
		 (char *)&fourcc, req->size);
	zero = vzalloc(req->size);
	if (!zero)
		return -ENOMEM;
	ret = vchi_bulk_answer(vc, fourcc, req, zero, req->size);
	vfree(zero);
	return ret;
}

static int vchi_bulk_tx(struct vc *vc, u32 fourcc, const u8 *data, u32 size)
{
	struct vc_bulk_req *req, got;
	u32 n;
	/* 2 s was too short while the camera starts (VC busy) */
	unsigned long end = jiffies + msecs_to_jiffies(5000);
	u8 *msg = vc->bulk_msg;
	int ret;

	if (vc->transport_error)
		return vc->transport_error;
	if (0x1c + ALIGN(size, 4) <= VCHI_MAX_MSG) {
		memset(msg, 0, 0x1c);
		put_unaligned_le32(fourcc, msg);
		put_unaligned_le32(size, msg + 4);
		put_unaligned_le32(VCHI_BULK_PIECE, msg + 8);
		put_unaligned_le16(size, msg + 24);
		memcpy(msg + 0x1c, data, size);
		n = 0x1c + ALIGN(size, 4);
		memset(msg + 0x1c + size, 0, n - 0x1c - size);
		return vchi_send(vc, FCC_BULX, msg, n);
	}

	for (;;) {
		u32 received;

		req = vchi_find_bulk_req(vc, fourcc);
		if (req) {
			got = *req;
			req->valid = false;
			if (got.size == size)
				break;
			ret = vchi_bulk_stale(vc, fourcc, &got);
			if (ret)
				return ret;
			continue;
		}

		/* Stop as soon as the request arrives. pump(20, NULL) always
		 * drains until its deadline, adding a polling window per upload.
		 */
		ret = vc_rx(vc, vc->rx, sizeof(vc->rx), &received, 20);
		if (!ret) {
			vchi_handle_slot(vc, received);
			vchi_answer_queries(vc);
		} else if (ret != -EAGAIN) {
			return ret;
		}
		vc_fsys_poll(vc, true);
		if (time_after(jiffies, end)) {
			dev_err(vc->dev, "no bulk request from the VC\n");
			return -ETIMEDOUT;
		}
	}
	return vchi_bulk_answer(vc, fourcc, &got, data, size);
}

static int vchi_bulk_answer(struct vc *vc, u32 fourcc, struct vc_bulk_req *req,
			    const u8 *data, u32 size)
{
	u8 *msg = vc->bulk_msg;
	u32 rx_size, tail, n, done, piece;
	int ret;

	if (debug > 1 || (debug && vc->frames < 2))
		dev_info(vc->dev, "bulk %u bytes, VC asked %u (rx %u, off %u)\n",
			 size, req->size, req->rx_size, req->offset);

	/* data is page aligned: no head, the aligned part, the rest as tail */
	rx_size = min(size & ~31u, req->rx_size);
	tail = size - rx_size;
	if (0x1c + ALIGN(tail, 4) > sizeof(vc->bulk_msg)) {
		dev_err(vc->dev, "bulk %4.4s: size %u, request %u, rx %u, offset %u, inline %u too large\n",
			(char *)&fourcc, size, req->size, req->rx_size,
			req->offset, tail);
		return -EINVAL;
	}
	memset(msg, 0, 0x1c);
	put_unaligned_le32(fourcc, msg);
	put_unaligned_le32(size, msg + 4);
	put_unaligned_le32(VCHI_BULK_PIECE, msg + 8);
	put_unaligned_le32(rx_size, msg + 16);
	/* Symbian FUN_80333678: no aligned receive area -> all data as head. */
	if (rx_size) {
		put_unaligned_le16((u16)-req->offset, msg + 20);
		msg[22] = 1;
		put_unaligned_le16(tail, msg + 26);
	} else {
		put_unaligned_le16(tail, msg + 24);
	}
	memcpy(msg + 0x1c, data + rx_size, tail);
	n = 0x1c + ALIGN(tail, 4);
	memset(msg + 0x1c + tail, 0, n - 0x1c - tail);
	ret = vchi_send(vc, FCC_BULX, msg, n);
	if (ret)
		return ret;

	for (done = 0; done < rx_size; done += piece) {
		piece = min(rx_size - done, (u32)VCHI_BULK_PIECE);
		if (vc->dma_ok && data >= (u8 *)vc->push &&
		    data < (u8 *)vc->push + VC_FB_SIZE) {
			dma_addr_t a = vc->push_phys + (data + done - (u8 *)vc->push);

			u32 bytes = piece / G_LINE * G_LINE;
			u32 offset = data + done - (u8 *)vc->push;

			if (bytes)
				dma_sync_single_range_for_device(vc->dev, vc->push_phys,
						offset, bytes, DMA_TO_DEVICE);
			ret = vc_tx_dma(vc, data + done, a, piece,
					done + piece == rx_size ? 3 : 1);
			if (!ret && bytes)
				dma_sync_single_range_for_cpu(vc->dev, vc->push_phys,
						offset, bytes, DMA_TO_DEVICE);
		} else
			ret = vc_tx(vc, data + done, piece,
				    done + piece == rx_size ? 3 : 1);
		if (ret)
			return ret;
		cond_resched();
	}
	return 0;
}

/* from 0x800 bytes a CTRL request picks the transport: 0 inline, 1 host bus (Messi), 2..5 CCP 0..3 */
static int vchi_bulk_rx(struct vc *vc, u32 fourcc, const void *msg, u32 len,
			u8 *buf, u32 size)
{
	static const u32 probe_chan[] = { 1, 2, 4, 5, 3, 6 };
	u32 req[7] = { CTRL_BULK_REQ, fourcc, size, 0, 0, size & ~31u, 0 };
	unsigned long end = jiffies + msecs_to_jiffies(3000), probe_at = jiffies;
	unsigned int probe = 0, q;
	bool probe_at_set = false;
	u32 n;
	int ret;

	if (vc->transport_error)
		return vc->transport_error;
	vc->brx_id = size >= VCHI_MAX_MSG ? clamp(READ_ONCE(bulk_rx_chan), 1u, 5u) : 0;
	req[3] = vc->brx_id;
	vc->brx = buf;
	vc->brx_fourcc = fourcc;
	vc->brx_size = size;
	vc->brx_rx = size & ~31u;
	vc->brx_head = 0;
	vc->brx_got = 0;
	vc->brx_dropped = 0;
	vc->brx_hdr = false;
	ret = len ? vchi_send(vc, fourcc, msg, len) : 0;
	if (!ret && vc->brx_id)
		ret = vchi_send(vc, FCC_CTRL, req, sizeof(req));
	for (q = vc->bulx_tail; !ret && !vc->brx_id && !vc->brx_hdr && q != vc->bulx_head; q++) {
		unsigned int i = q % VC_BULX_QUEUE;
		const u8 *b = vc->bulx_q[i].msg;

		if (!vc->bulx_q[i].len || get_unaligned_le32(b) != fourcc ||
		    get_unaligned_le32(b + 4) != size)
			continue;
		vchi_bulx_rx(vc, b, vc->bulx_q[i].len);
		vc->bulx_q[i].len = 0;
	}
	vchi_bulx_trim(vc);
	vc->brx_last_st = 0;
	while (!ret && !(vc->brx_hdr && vc->brx_got >= vc->brx_rx)) {
		/* no data 300 ms after the BULX: maybe the host picks the channel, try the others */
		if (vc->brx_hdr && !vc->brx_got && probe < ARRAY_SIZE(probe_chan) &&
		    time_after(jiffies, probe_at)) {
			if (!probe_at_set) {
				probe_at = jiffies + msecs_to_jiffies(300);
				probe_at_set = true;
			} else {
				dev_info(vc->dev, "bulk rx: no data, channel word %u\n",
					 probe_chan[probe]);
				ret = vc_chan(vc, probe_chan[probe++]);
				vc->rx_armed = true;
				probe_at = jiffies + msecs_to_jiffies(300);
				end = max(end, probe_at + msecs_to_jiffies(500));
				if (ret)
					break;
			}
		}
		ret = vc_rx(vc, vc->rx, sizeof(vc->rx), &n, 20);
		if (!ret) {
			vchi_handle_slot(vc, n);
			vchi_answer_queries(vc);
		} else if (ret == -EAGAIN) {
			ret = 0;
		}
		if (!ret && time_after(jiffies, end)) {
			dev_err(vc->dev, "bulk rx %4.4s: %u of %u bytes, header %d, %u dropped\n",
				(char *)&fourcc, vc->brx_got, vc->brx_rx,
				vc->brx_hdr, vc->brx_dropped);
			ret = -ETIMEDOUT;
		}
	}
	if (!ret && vc->brx_dropped)
		dev_warn(vc->dev, "bulk rx %4.4s: %u bytes dropped\n",
			 (char *)&fourcc, vc->brx_dropped);
	if (probe) {
		dev_info(vc->dev, "bulk rx: probe ended at channel word %u, %u bytes\n",
			 probe_chan[probe - 1], vc->brx_got);
		vc_chan(vc, 0);
	}
	vc->brx = NULL;
	return ret ? ret : vc->brx_size;
}

/* ---- file service (FSYS) ---- */

/*
 * The VC's file client: the camera's create makes the VC read ~25 files
 * ('Z' open, 'C' seek, 'U'/'Y'/'V' read, 'A' close), each request acknowledged
 * with FCON {0xa5, 1}. The files come from the firmware loader as vc/fs/<path>.
 */
#define FSYS_OPEN	'Z'
#define FSYS_MODE	'L'
#define FSYS_SEEK	'C'
#define FSYS_READ	'U'
#define FSYS_PIECE	'Y'
#define FSYS_GO		'V'
#define FSYS_CLOSE	'A'

static int vc_fsys_reply(struct vc *vc, const u32 *w, unsigned int n)
{
	__le32 r[2];
	unsigned int i;

	for (i = 0; i < n; i++)
		r[i] = cpu_to_le32(w[i]);
	return vchi_send(vc, FCC_FSYS, r, n * 4);
}

static int vc_fsys_open(struct vc *vc, u32 mode)
{
	char path[VC_FSYS_MSG + 8] = "vc/fs/";
	const char *s = vc->fsys_name;
	char *d = path + strlen(path);
	const struct firmware *fw;
	u32 r[2] = { U32_MAX, 0 };
	unsigned int h;
	int ret;

	for (; *s && d < path + sizeof(path) - 1; s++) {
		if (*s == ':')
			continue;
		*d++ = *s == '\\' ? '/' : tolower(*s);
	}
	*d = 0;
	if (strstr(path, "..")) {
		dev_err(vc->dev, "fsys: refusing %s\n", vc->fsys_name);
		return vc_fsys_reply(vc, r, 2);
	}
	for (h = 0; h < VC_FSYS_FILES && vc->fsys_file[h]; h++)
		;
	ret = h < VC_FSYS_FILES ? request_firmware_direct(&fw, path, vc->dev) : -EMFILE;
	dev_info(vc->dev, "fsys: open %s (mode %u) -> %d, %zu bytes\n", path,
		 mode, ret, ret ? 0 : fw->size);
	if (!ret) {
		vc->fsys_file[h] = fw;
		vc->fsys_pos[h] = 0;
		vc->fsys_nopen++;
		r[0] = 0;
		r[1] = h + 1;
	}
	return vc_fsys_reply(vc, r, 2);
}

static const struct firmware *vc_fsys_file(struct vc *vc, u32 handle)
{
	if (!handle || handle > VC_FSYS_FILES || !vc->fsys_file[handle - 1]) {
		dev_err_ratelimited(vc->dev, "fsys: bad handle %#x\n", handle);
		return NULL;
	}
	return vc->fsys_file[handle - 1];
}

static int vc_fsys_read(struct vc *vc, u32 handle)
{
	const struct firmware *fw = vc_fsys_file(vc, handle);
	struct vc_fsys_rd *rd;
	u32 *pos, done = 0, n;
	unsigned int i;
	int ret = 0;

	if (!fw)
		return vc_fsys_reply(vc, &done, 1);
	rd = &vc->fsys_rd[handle - 1];
	pos = &vc->fsys_pos[handle - 1];
	for (i = 0; i < rd->n && !ret; i++) {
		if (rd->off[i] != U32_MAX)
			*pos = rd->off[i];
		n = min_t(u32, rd->piece[i], fw->size - min_t(u32, *pos, fw->size));
		if (!n)
			break;
		/* the gfx DMA can't read the loader's vmalloc copy, and the bus
		 * wants whole words: stage in push like vc_khrn_serve */
		if (vc->dma_ok && n <= VC_FB_SIZE && !vc->fsys_nested) {
			memcpy(vc->push, fw->data + *pos, n);
			ret = vchi_bulk_tx(vc, FCC_FSYS, vc->push, n);
		} else {
			ret = vchi_bulk_tx(vc, FCC_FSYS, fw->data + *pos, n);
		}
		*pos += n;
		done += n;
	}
	if (debug > 1 || done != rd->len)
		dev_info(vc->dev, "fsys: read %u of %u bytes in %u pieces -> %d\n",
			 done, rd->len, rd->n, ret);
	rd->n = 0;
	return ret ? ret : vc_fsys_reply(vc, &done, 1);
}

static int vc_fsys_request(struct vc *vc, const u8 *m, u32 len)
{
	u32 w[4] = { 0 };
	const struct firmware *fw;
	struct vc_fsys_rd *rd;
	unsigned int i;
	u32 r;

	for (i = 0; i < 4 && i * 4 + 4 <= len; i++)
		w[i] = get_unaligned_le32(m + i * 4);
	switch (w[0]) {
	case FSYS_OPEN:
		len = min_t(u32, len - 4, sizeof(vc->fsys_name) - 1);
		memcpy(vc->fsys_name, m + 4, len);
		vc->fsys_name[len] = 0;
		return 0;
	case FSYS_MODE:
		return vc_fsys_open(vc, w[1]);
	case FSYS_SEEK:
		fw = vc_fsys_file(vc, w[1]);
		r = 0;
		if (fw) {
			r = w[2];
			if (w[3] == 1)
				r += vc->fsys_pos[w[1] - 1];
			else if (w[3] == 2)
				r += fw->size;
			vc->fsys_pos[w[1] - 1] = r;
		}
		return vc_fsys_reply(vc, &r, 1);
	case FSYS_READ:
		if (!vc_fsys_file(vc, w[1]))
			return 0;
		rd = &vc->fsys_rd[w[1] - 1];
		rd->len = w[2];
		rd->n = 0;
		return 0;
	case FSYS_PIECE:
		if (!vc_fsys_file(vc, w[1]))
			return 0;
		rd = &vc->fsys_rd[w[1] - 1];
		if (rd->n < ARRAY_SIZE(rd->piece)) {
			rd->piece[rd->n] = w[2];
			rd->off[rd->n++] = w[3];
		} else {
			dev_err_ratelimited(vc->dev, "fsys: too many read pieces\n");
		}
		return 0;
	case FSYS_GO:
		return vc_fsys_read(vc, w[1]);
	case FSYS_CLOSE:
		if (vc_fsys_file(vc, w[1])) {
			release_firmware(vc->fsys_file[w[1] - 1]);
			vc->fsys_file[w[1] - 1] = NULL;
			vc->fsys_nopen--;
		}
		r = 0;
		return vc_fsys_reply(vc, &r, 1);
	}
	dev_err_ratelimited(vc->dev, "fsys: unknown request %*ph\n",
			    min_t(u32, len, 16), m);
	return 0;
}

static void vc_fsys_serve(struct vc *vc)
{
	static const __le32 ack[2] = { cpu_to_le32(0xa5), cpu_to_le32(1) };
	int ret = 0;

	while (!ret && vc->fsys_tail != vc->fsys_head) {
		unsigned int i = vc->fsys_tail++ % VC_FSYS_QUEUE;

		ret = vchi_send(vc, FCC_FCON, ack, sizeof(ack));
		if (!ret)
			ret = vc_fsys_request(vc, vc->fsys_q[i].msg,
					      vc->fsys_q[i].len);
	}
	if (ret)
		dev_err_ratelimited(vc->dev, "fsys: %d\n", ret);
}

/* also nested in other waits: the waiter's data may be staged in push, so files go by PIO */
static void vc_fsys_poll(struct vc *vc, bool nested)
{
	if (vc->fsys_serving || vc->fsys_tail == vc->fsys_head)
		return;
	vc->fsys_serving = true;
	vc->fsys_nested = nested;
	vc_fsys_serve(vc);
	vc->fsys_serving = false;
	vc->fsys_nested = false;
}

static int vc_fcon_send(struct vc *vc, u32 cmd, u32 arg)
{
	__le32 m[2] = { cpu_to_le32(cmd), cpu_to_le32(arg) };

	return vchi_send(vc, FCC_FCON, m, sizeof(m));
}

/* the VLL table (vc/fs/vlls.tbl): the VC asks for no file before it has it */
static int vc_fsys_hello(struct vc *vc)
{
	const struct firmware *fw;
	u32 n;
	int ret;

	ret = request_firmware_direct(&fw, "vc/fs/vlls.tbl", vc->dev);
	if (ret)
		return ret;
	n = fw->size / 0x40;
	if (!n || fw->size % 0x40 || fw->size > VC_FB_SIZE) {
		ret = -EINVAL;
		goto out;
	}
	ret = vc_fcon_send(vc, 0xc7, n);
	if (ret)
		goto out;
	if (vc->dma_ok) {
		memcpy(vc->push, fw->data, fw->size);
		ret = vchi_bulk_tx(vc, FCC_FCON, vc->push, fw->size);
	} else {
		ret = vchi_bulk_tx(vc, FCC_FCON, fw->data, fw->size);
	}
	if (!ret)
		ret = vc_fcon_send(vc, 0xb6, 0x10000);
	if (!ret)
		ret = vc_fcon_send(vc, 0xa5, 16);
	dev_info(vc->dev, "fsys: %u VLL records -> %d\n", n, ret);
out:
	release_firmware(fw);
	return ret;
}

static void vc_fsys_start(struct vc *vc)
{
	int ret = vchi_open_flags(vc, FCC_FSYS, 0x1c);

	if (!ret)
		ret = vchi_open_flags(vc, FCC_FCON, 0x1c);
	if (!ret)
		ret = vc_fsys_hello(vc);
	dev_info(vc->dev, "fsys: services %s (%d)\n", ret ? "NOT open" : "open", ret);
	if (ret)
		fsys = false;
	vc->fsys_up = !ret;
}

/* ---- dispcommanddrv ---- */

/*
 * request: u16 display | u16 interface id | u32 cmd | 0x100000 | u32 token,
 * then u32 arg (simple commands) or the payload (config, matrix, batch)
 */
static int dspc_send(struct vc *vc, u16 display, u16 id, u32 cmd, u32 token,
		     const void *pl, u32 n)
{
	u8 buf[0x200];

	if (n + 12 > sizeof(buf))
		return -E2BIG;
	put_unaligned_le16(display, buf);
	put_unaligned_le16(id, buf + 2);
	put_unaligned_le32(cmd | 0x100000, buf + 4);
	put_unaligned_le32(token, buf + 8);
	if (n)
		memcpy(buf + 12, pl, n);
	return vchi_send(vc, FCC_DSPC, buf, ALIGN(n + 12, 4));
}

/*
 * wait for the VC's answer on @tok ({token, status[, len, data]}), like the
 * Symbian chipset does before its next step (DFC 0x80359700).
 * Returns the status or a negative error.
 */
static int dspc_wait(struct vc *vc, u32 tok)
{
	unsigned long end = jiffies + msecs_to_jiffies(1000);
	int ret;

	for (;;) {
		if (vc->dspc_rx_seen && vc->dspc_rx_len >= 8 &&
		    get_unaligned_le32(vc->dspc_rx) == tok)
			return get_unaligned_le32(vc->dspc_rx + 4);
		if (time_after(jiffies, end))
			return -ETIMEDOUT;
		vc->dspc_rx_seen = false;
		ret = vchi_pump(vc, 100, &vc->dspc_rx_seen);
		if (ret && ret != -ETIMEDOUT)
			return ret;
	}
}

/* send a DSPC request with a fresh token and wait for its answer */
static int dspc_call(struct vc *vc, u16 display, u16 id, u32 cmd, const void *pl, u32 n)
{
	u32 tok = vc->dspc_token++;
	int ret;

	vc->dspc_rx_seen = false;
	ret = dspc_send(vc, display, id, cmd, tok, pl, n);
	if (ret)
		return ret;
	ret = dspc_wait(vc, tok);
	if (ret < 0 && ret != -ETIMEDOUT)
		return ret;
	if (ret)
		dev_warn(vc->dev, "DSPC cmd %#x: %s %d\n", cmd,
			 ret < 0 ? "no answer" : "status", ret);
	return 0;
}

static int dspc_simple(struct vc *vc, u32 cmd, u32 arg)
{
	__le32 a = cpu_to_le32(arg);

	return dspc_call(vc, DSPC_ALL, DSPC_ID, cmd, &a, 4);
}

/*
 * panel config for the E6 panel (id 01 8b 79, FUN_80349e58 case 0x79 on
 * 0x72) as FUN_80359c44 + FUN_80340d50 build it for interface 4: 640x480,
 * format 2, porches 10/20/2 and 3/3/3, 20 MHz pixel clock, 2 MHz cmd clock
 */
static unsigned int panel_clk = 24000000;
module_param(panel_clk, uint, 0444);
MODULE_PARM_DESC(panel_clk, "panel write clock in Hz the VC is asked for (Symbian 20000000)");

static int dspc_config(struct vc *vc)
{
	static const u16 h16[12] = { VC_W, VC_H, 2, 0, 1, 0xffff,
				     10, 20, 2, 3, 3, 3 };
	u8 pl[32];
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(h16); i++)
		put_unaligned_le16(h16[i], pl + 2 * i);
	put_unaligned_le32(panel_clk, pl + 24);
	put_unaligned_le32(2000000, pl + 28);
	return dspc_send(vc, 0, DSPC_ID, 3, 0, pl, sizeof(pl));
}

struct dcs {
	u8 cmd;
	u8 len;
	u8 data[3];
};

/* batch (cmd 0x40): u32 count, per command {1, 0, dcs, padded len, len, data} */
static int dspc_batch(struct vc *vc, const struct dcs *c, unsigned int n)
{
	u8 pl[0x180];
	u32 off = 4, pad;
	unsigned int i;

	put_unaligned_le32(n, pl);
	for (i = 0; i < n; i++) {
		pad = ALIGN(c[i].len, 4);
		if (off + 20 + pad > sizeof(pl))
			return -E2BIG;
		put_unaligned_le32(1, pl + off);
		put_unaligned_le32(0, pl + off + 4);
		put_unaligned_le32(c[i].cmd, pl + off + 8);
		put_unaligned_le32(pad, pl + off + 12);
		put_unaligned_le32(c[i].len, pl + off + 16);
		off += 20;
		memset(pl + off, 0, pad);
		memcpy(pl + off, c[i].data, c[i].len);
		off += pad;
	}
	return dspc_call(vc, DSPC_ALL, DSPC_ID, 0x40, pl, off);
}

/*
 * DCS read: batch with one type 0 record {0, token, dcs, 0, len}, sent with
 * header token 0 (FUN_80341168); the VC answers on the record's token with
 * {token, status, len, data} (FUN_803403c0)
 */
static int dspc_read(struct vc *vc, u8 cmd, u8 *data, u32 n)
{
	u32 tok = vc->dspc_token++;
	__le32 pl[6] = { cpu_to_le32(1), 0, cpu_to_le32(tok),
			 cpu_to_le32(cmd), 0, cpu_to_le32(n) };
	int ret;

	vc->dspc_rx_seen = false;
	ret = dspc_send(vc, DSPC_ALL, DSPC_ID, 0x40, 0, pl, sizeof(pl));
	if (ret)
		return ret;
	ret = dspc_wait(vc, tok);
	if (ret < 0)
		return ret;
	if (ret || vc->dspc_rx_len < 12)
		return -EIO;
	n = min(n, vc->dspc_rx_len - 12);
	memcpy(data, vc->dspc_rx + 12, n);
	return n;
}

/*
 * read the panel's status registers like Symbian (power mode, madctl,
 * colmod, image, signal), log them and return the power mode (0x0a)
 */
static int vc_panel_status(struct vc *vc)
{
	static const u8 regs[] = { 0x0a, 0x0b, 0x0c, 0x0d, 0x0e };
	char buf[64];
	unsigned int i, len = 0;
	int ret, pm = -EIO;
	u8 v;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = dspc_read(vc, regs[i], &v, 1);
		if (ret == 1) {
			len += scnprintf(buf + len, sizeof(buf) - len,
					 " %02x=%02x", regs[i], v);
			if (!i)
				pm = v;
		} else {
			len += scnprintf(buf + len, sizeof(buf) - len,
					 " %02x=(%d)", regs[i], ret);
			if (!i)
				pm = ret;
		}
	}
	dev_info(vc->dev, "panel status:%s\n", buf);
	return pm;
}

/* panel id reads (dc db da), as Symbian does before powering the panel */
static void vc_panel_id(struct vc *vc)
{
	u8 id[3] = { };
	int i;

	for (i = 0; i < 3; i++)
		dspc_read(vc, 0xdc - i, &id[i], 1);
	dev_info(vc->dev, "panel id %02x %02x %02x\n", id[2], id[1], id[0]);
}

/*
 * cmd 7, colour matrix (FUN_8034dabc layout): display 0, param 0, 3 rows of
 * {r, g, b, offset} with 1.0 = 1 << 23, 3 more words, then the enable word.
 * All zero is "no matrix", what Symbian sends without a matrix layer.
 */
static int dspc_matrix(struct vc *vc)
{
	u8 pl[0x40] = { };
	unsigned int r;

	if (matrix) {
		for (r = 0; r < 3; r++)
			put_unaligned_le32(1 << 23, pl + 16 * r + 4 * r);
		put_unaligned_le32(0x800000, pl + 0x3c);
	}

	return dspc_call(vc, 0, 0, 7, pl, sizeof(pl));
}

/*
 * Symbian panel power-up, op 1 (init), as tools/run_panel.py runs it from
 * kern.bin. It reads 0a..0e first and branches on 0x0a bit 2 (display on):
 *
 * warm (left on by the boot loader): config, power 0x81, backlight, mode,
 *   reads; op 8; the first refresh then sends the zero matrix and composes.
 * cold: power 0x41, 0x40, 245 ms, id reads, config, power 0x81, 51 ms,
 *   backlight + sleep out (0x11), 120 ms, config, zero matrix, mode,
 *   compose, display on (0x29), reads; op 8 3 s later.
 *
 * The timer ticks of the Symbian state machine are milliseconds.
 */
static const struct dcs panel_mode[] = {
	{ 0x26, 1, { 0x01 } },
	{ 0x36, 1, { 0x00 } },
	{ 0x3a, 1, { 0x70 } },
};

/* op 8 */
static int vc_panel_op8(struct vc *vc)
{
	const struct dcs on[] = {
		{ 0x29, 0 },
		{ 0x26, 1, { 0x01 } },
		{ 0x36, 1, { 0x00 } },
		{ 0x3a, 1, { 0x70 } },
		{ 0x38, 0 },
		{ 0x13, 0 },
		{ 0x53, 1, { 0x3f } },
		{ 0x51, 1, { brightness } },
		{ 0x55, 1, { 0x00 } },
	};

	return dspc_batch(vc, on, ARRAY_SIZE(on));
}

/* standard DCS, sleep out needs 120 ms before display on (as the cold path) */
static int vc_panel_light(struct vc *vc, u8 level)
{
	const struct dcs off[] = {
		{ 0x51, 1, { 0 } },
		{ 0x28, 0 },
		{ 0x10, 0 },
	};
	const struct dcs wake[] = { { 0x11, 0 } };
	const struct dcs on[] = {
		{ 0x29, 0 },
		{ 0x51, 1, { level } },
	};
	const struct dcs bl[] = { { 0x51, 1, { level } } };
	int ret;

	if (!level && panel_sleep && !vc->panel_asleep) {
		ret = dspc_batch(vc, off, ARRAY_SIZE(off));
		if (!ret)
			vc->panel_asleep = true;
		return ret;
	}
	if (level && vc->panel_asleep) {
		ret = dspc_batch(vc, wake, ARRAY_SIZE(wake));
		if (ret)
			return ret;
		vchi_pump(vc, 120, NULL);
		ret = dspc_batch(vc, on, ARRAY_SIZE(on));
		if (!ret)
			vc->panel_asleep = false;
		return ret;
	}
	return dspc_batch(vc, bl, ARRAY_SIZE(bl));
}

static int vc_panel_warm(struct vc *vc)
{
	const struct dcs bl[] = {
		{ 0x53, 1, { 0x3f } },
		{ 0x51, 1, { brightness } },
		{ 0x55, 1, { 0x00 } },
	};
	int ret;

	vc_panel_id(vc);
	ret = dspc_config(vc);
	if (!ret)
		ret = dspc_simple(vc, 2, 0x81);		/* power mode 11 */
	if (!ret)
		ret = dspc_batch(vc, bl, ARRAY_SIZE(bl));
	if (!ret)
		ret = dspc_config(vc);
	if (!ret)
		ret = dspc_batch(vc, panel_mode, ARRAY_SIZE(panel_mode));
	if (ret)
		return ret;
	vc_panel_status(vc);
	return vc_panel_op8(vc);
}

static int vc_panel_cold(struct vc *vc)
{
	const struct dcs bl_wake[] = {
		{ 0x53, 1, { 0x3f } },
		{ 0x51, 1, { brightness } },
		{ 0x55, 1, { 0x00 } },
		{ 0x11, 0 },
	};
	int ret;

	ret = dspc_simple(vc, 2, 0x41);			/* power mode 9 */
	if (!ret)
		ret = dspc_simple(vc, 2, 0x40);		/* power mode 8 */
	if (ret)
		return ret;
	vchi_pump(vc, 245, NULL);
	vc_panel_id(vc);
	ret = dspc_config(vc);
	if (!ret)
		ret = dspc_simple(vc, 2, 0x81);		/* power mode 11 */
	if (ret)
		return ret;
	vchi_pump(vc, 51, NULL);
	ret = dspc_batch(vc, bl_wake, ARRAY_SIZE(bl_wake));
	if (ret)
		return ret;
	vchi_pump(vc, 120, NULL);
	ret = dspc_config(vc);
	if (!ret)
		ret = dspc_matrix(vc);
	if (!ret)
		ret = dspc_batch(vc, panel_mode, ARRAY_SIZE(panel_mode));
	return ret;
}

/* install (config + ping), then op 1; returns 1 for the cold path */
static int vc_panel_on(struct vc *vc)
{
	int ret, pm;
	bool is_cold;

	ret = vchi_open(vc, FCC_DSPC);
	if (!ret)
		ret = dspc_config(vc);
	if (!ret)
		ret = dspc_simple(vc, 5, 0);		/* ping */
	if (ret)
		return ret;
	pm = vc_panel_status(vc);
	is_cold = cold >= 0 ? cold : pm < 0 || !(pm & 0x04);
	dev_info(vc->dev, "panel power-up: %s path\n", is_cold ? "cold" : "warm");
	ret = is_cold ? vc_panel_cold(vc) : vc_panel_warm(vc);
	return ret ? ret : is_cold;
}

/* ---- dispman (vcdispman) ---- */

/* before a request with a reply: a late one for the last may still come */
static void vc_late_settle(struct vc *vc, struct vc_late *late)
{
	while (vc_late_pending(late, jiffies) && !vc->transport_error)
		vchi_pump(vc, 20, NULL);
}

static int disp_cmd(struct vc *vc, u32 cmd, const u32 *args, unsigned int n,
		    bool sync, u32 *out)
{
	__le32 w[18];		/* cmd + 17 args (GCE element add) */
	unsigned int i;
	int ret;

	if (n >= ARRAY_SIZE(w))
		return -E2BIG;
	w[0] = cpu_to_le32(cmd | (sync ? DISP_REPLY : 0));
	for (i = 0; i < n; i++)
		w[1 + i] = cpu_to_le32(args[i]);
	if (sync)
		vc_late_settle(vc, &vc->disp_late);
	vc->disp_reply_seen = false;
	ret = vchi_send(vc, FCC_DISP, w, 4 * (n + 1));
	if (ret || !sync)
		return ret;
	ret = vchi_pump(vc, 5000, &vc->disp_reply_seen);
	if (ret == -ETIMEDOUT)
		vc_late_owe(&vc->disp_late, jiffies, VC_LATE_WINDOW);
	if (ret) {
		dev_err(vc->dev, "dispman %#x: no reply\n", cmd);
		return ret;
	}
	if (out)
		*out = vc->disp_reply;
	return 0;
}

/* ---- bufman (vc_bufmanx) ---- */

/*
 * write image (FUN_8033b29c): {6, resource, image type, 0, w, h, pitch,
 * src rect (16.16), dst rect}, reply {type, status, nchunks, rows per
 * chunk, chunk bytes, ?, last chunk bytes}, one bulk per chunk, final
 * {type, status}
 */
/*
 * rows y..y+h. the VC ignores the dst rect position, so the image is the
 * whole frame and the band is both src and dst rect. its reply says how many
 * bytes it wants: only the band -> data from row y, more -> from row 0
 */
/* a BFMX reply; one that does not come is owed, so it can't answer the next request */
static int bufm_wait(struct vc *vc, unsigned int ms, unsigned long window)
{
	int ret = vchi_pump(vc, ms, &vc->bufm_reply_seen);

	if (ret == -ETIMEDOUT)
		vc_late_owe(&vc->bufm_late, jiffies, window);
	return ret;
}

static int bufm_write(struct vc *vc, u32 y, u32 h)
{
	u32 m[15] = { BUFM_WRITE_IMAGE, vc->resource,
		      rgb565 ? VC_IMG_BUF_565 : VC_IMG_BUF_TYPE, 0,
		      VC_W, VC_H, VC_PITCH, 0, y << 16, VC_W << 16, h << 16,
		      0, y, VC_W, h };
	u8 *data = vc->push + y * VC_PITCH;
	u32 status, nchunks, rows, csize, last, i, size, off, total, room;
	__le32 w[15];
	int ret;

	if (vc->transport_error)
		return vc->transport_error;
	/* the test pattern puts its frame straight into push */
	if (!vc->push_ready) {
		mutex_lock(&vc->fb_lock);
		memcpy(data, vc->fb + y * VC_PITCH, h * VC_PITCH);
		mutex_unlock(&vc->fb_lock);
	}

	for (i = 0; i < ARRAY_SIZE(m); i++)
		w[i] = cpu_to_le32(m[i]);
	vc_late_settle(vc, &vc->bufm_late);
	vc->bufm_reply_seen = false;
	ret = vchi_send(vc, FCC_BFMX, w, sizeof(w));
	if (!ret)
		ret = bufm_wait(vc, 2000, VC_LATE_WINDOW);
	if (ret)
		return ret;
	/* FUN_8033b248 skips word 0 (the message type, 3) */
	status = get_unaligned_le32(vc->bufm_reply + 4);
	nchunks = get_unaligned_le32(vc->bufm_reply + 8);
	rows = get_unaligned_le32(vc->bufm_reply + 12);
	csize = get_unaligned_le32(vc->bufm_reply + 16);
	last = get_unaligned_le32(vc->bufm_reply + 24);
	if (status) {
		dev_err(vc->dev, "bufman write: status %#x\n", status);
		return -EIO;
	}
	total = nchunks ? (nchunks - 1) * csize + last : 0;
	if (total > h * VC_PITCH)
		data = vc->push;
	room = VC_FB_SIZE - (data - (u8 *)vc->push);
	if (h < VC_H && vc->partial_log < 4) {
		vc->partial_log++;
		dev_info(vc->dev, "partial rows %u+%u: VC asked %u x %u rows, %u bytes -> data from row %u\n",
			 y, h, nchunks, rows, total,
			 (u32)((data - (u8 *)vc->push) / VC_PITCH));
	}
	for (i = 0; i < nchunks; i++) {
		size = i + 1 == nchunks ? last : csize;
		off = VC_PITCH * rows * i;
		if (off + size > room) {
			dev_err(vc->dev, "bufman chunk %u out of range\n", i);
			return -EINVAL;
		}
		ret = vchi_bulk_tx(vc, FCC_BFMX, data + off, size);
		if (ret)
			return ret;
	}
	vc->bufm_reply_seen = false;
	ret = bufm_wait(vc, 2000, VC_LATE_WINDOW);
	if (ret)
		return ret;
	status = get_unaligned_le32(vc->bufm_reply + 4);
	if (status) {
		dev_err(vc->dev, "bufman write done: status %#x\n", status);
		return -EIO;
	}
	return 0;
}

/* the display chipset's compose (FUN_8034d0f4) for one full-screen layer */
static int vc_display_setup(struct vc *vc)
{
	u32 a[16], update;
	int ret;

	ret = vchi_open(vc, FCC_DISP);
	if (!ret)
		ret = vchi_open(vc, FCC_UPDH);
	if (!ret)
		ret = vchi_open_flags(vc, FCC_BFMX, 0x1c);
	if (ret)
		return ret;

	a[0] = 0;
	ret = disp_cmd(vc, DISP_OPEN, a, 1, true, &vc->display);
	if (ret)
		return ret;
	if (!vc->display) {
		dev_err(vc->dev, "DisplayOpen(0) failed\n");
		return -ENODEV;
	}
	a[0] = rgb565 ? VC_IMG_RES_565 : VC_IMG_RES_TYPE;
	a[1] = VC_W;
	a[2] = VC_H;
	ret = disp_cmd(vc, DISP_RES_CREATE, a, 3, true, &vc->resource);
	if (ret)
		return ret;
	if (!vc->resource) {
		dev_err(vc->dev, "ResourceCreate failed\n");
		return -ENOMEM;
	}
	ret = bufm_write(vc, 0, VC_H);
	if (ret)
		return ret;

	a[0] = 1;
	ret = disp_cmd(vc, DISP_UPDATE_START, a, 1, true, &update);
	if (ret)
		return ret;
	a[0] = update;
	a[1] = vc->display;
	a[2] = (u32)-400;			/* layer */
	a[3] = 0;
	a[4] = 0;
	a[5] = VC_W;
	a[6] = VC_H;
	a[7] = vc->resource;
	a[8] = 0;
	a[9] = 0;
	a[10] = VC_W << 16;
	a[11] = VC_H << 16;
	a[12] = 1;				/* fixed alpha */
	a[13] = 0xff;
	a[14] = 0;
	a[15] = 0;				/* transform */
	ret = disp_cmd(vc, DISP_ELEMENT_ADD, a, 16, true, &vc->element);
	if (ret)
		return ret;
	a[0] = update;
	a[1] = vc->display;
	a[2] = 0;
	a[3] = 0;
	a[4] = 0;
	ret = disp_cmd(vc, DISP_SET_BG, a, 5, false, NULL);
	if (ret)
		return ret;
	a[0] = update;
	return disp_cmd(vc, DISP_SUBMIT_SYNC, a, 1, true, NULL);
}

/*
 * every later refresh (Symbian op 3, case 7): DCS 0x35 00 (tearing effect
 * line on, the first refresh leaves it off with 0x34), push the framebuffer,
 * then ElementModified with the dirty rect {update, element, x, y, w, h}
 */
static int vc_display_update(struct vc *vc, u32 y, u32 h)
{
	static const struct dcs te_on[] = { { 0x35, 1, { 0x00 } } };
	static const struct dcs first[] = {
		{ 0x3a, 1, { 0x70 } },
		{ 0x35, 1, { 0x00 } },
		{ 0x34, 0 },
	};
	u32 a[6], update;
	int ret;

	/* Symbian repeats 0x35 every refresh, the dma mode sends it once */
	ret = 0;
	if (vc->first_refresh)
		ret = dspc_batch(vc, first, ARRAY_SIZE(first));
	else if (!vc->dma_ok || !vc->te_on)
		ret = dspc_batch(vc, te_on, ARRAY_SIZE(te_on));
	if (!ret && !vc->first_refresh)
		vc->te_on = true;
	vc->first_refresh = false;
	if (ret)
		return ret;
	ret = bufm_write(vc, y, h);
	if (ret)
		return ret;
	a[0] = 1;
	ret = disp_cmd(vc, DISP_UPDATE_START, a, 1, true, &update);
	if (ret)
		return ret;
	a[0] = update;
	a[1] = vc->element;
	a[2] = 0;
	a[3] = y;
	a[4] = VC_W;
	a[5] = h;
	ret = disp_cmd(vc, DISP_ELEMENT_MOD, a, 6, false, NULL);
	if (ret)
		return ret;
	a[0] = update;
	return disp_cmd(vc, DISP_SUBMIT_SYNC, a, 1, true, NULL);
}

/* ---- thread ---- */

/* 8 colour bars over a white/black split for 3 s, drawn straight into push */
static void vc_mark_dirty(struct vc *vc, u32 y0, u32 y1);

static void vc_test_pattern(struct vc *vc)
{
	static const u32 bars[8] = { 0xffffff, 0xffff00, 0x00ffff, 0x00ff00,
				     0xff00ff, 0xff0000, 0x0000ff, 0x000000 };
	u8 *fb = vc->push;
	unsigned int x, y;
	u32 c;
	int ret;

	for (y = 0; y < VC_H; y++)
		for (x = 0; x < VC_W; x++) {
			c = y < VC_H * 3 / 4 ? bars[x * 8 / VC_W] :
			    (x < VC_W / 2 ? 0xffffff : 0);
			if (rgb565)
				((u16 *)fb)[y * VC_W + x] = vc_565(c);
			else
				((u32 *)fb)[y * VC_W + x] = c;
		}
	vc->push_ready = true;
	ret = vc_display_update(vc, 0, VC_H);
	vc->push_ready = false;
	if (!ret)
		vc->frames++;
	dev_info(vc->dev, "test pattern: %d\n", ret);
	vchi_pump(vc, 3000, NULL);
	/* whatever weston drew meanwhile is in fb: push all of it */
	vc_mark_dirty(vc, 0, VC_H);
}

/*
 * one ElementChangeAttributes (vcdispman FUN_80346198): {update, element,
 * flags, layer, opacity, mask, transform, [dest rect], [src rect (16.16)]},
 * the rects only when their flag is set, dest first
 */
static int vc_element_attr(struct vc *vc, const u32 *dst, const u32 *src)
{
	u32 a[15], update;
	unsigned int n = 7, i;
	int ret;

	a[0] = 1;
	ret = disp_cmd(vc, DISP_UPDATE_START, a, 1, true, &update);
	if (ret)
		return ret;
	a[0] = update;
	a[1] = vc->element;
	a[2] = (dst ? ELEM_CHANGE_DEST : 0) | (src ? ELEM_CHANGE_SRC : 0);
	a[3] = 0;
	a[4] = 0xff;
	a[5] = 0;
	a[6] = 0;
	for (i = 0; dst && i < 4; i++)
		a[n++] = dst[i];
	for (i = 0; src && i < 4; i++)
		a[n++] = src[i];
	ret = disp_cmd(vc, DISP_ELEMENT_ATTR, a, n, false, NULL);
	if (ret)
		return ret;
	a[0] = update;
	return disp_cmd(vc, DISP_SUBMIT_SYNC, a, 1, true, NULL);
}

/*
 * path 2 check, visible on the panel: the whole screen moves down 60 px
 * (dest rect) for 2 s, then scrolls up 60 px (src rect) for 2 s, then back.
 * if it moves, the VC can place/scroll elements with no pixels on the bus
 */
static void vc_disp_probe(struct vc *vc)
{
	static const u32 dst_down[4] = { 0, 60, VC_W, VC_H - 60 };
	static const u32 src_top[4] = { 0, 0, VC_W << 16, (VC_H - 60) << 16 };
	static const u32 dst_full[4] = { 0, 0, VC_W, VC_H };
	static const u32 src_scroll[4] = { 0, 60 << 16, VC_W << 16,
					   (VC_H - 60) << 16 };
	static const u32 dst_scroll[4] = { 0, 0, VC_W, VC_H - 60 };
	static const u32 src_full[4] = { 0, 0, VC_W << 16, VC_H << 16 };
	int ret;

	ret = vc_element_attr(vc, dst_down, src_top);
	dev_info(vc->dev, "disp probe: screen down 60 px: %d\n", ret);
	vchi_pump(vc, 2000, NULL);
	ret = vc_element_attr(vc, dst_scroll, src_scroll);
	dev_info(vc->dev, "disp probe: scrolled up 60 px: %d\n", ret);
	vchi_pump(vc, 2000, NULL);
	ret = vc_element_attr(vc, dst_full, src_full);
	dev_info(vc->dev, "disp probe: back: %d\n", ret);
}

/* khronos rpc on KHRN, the rpi merge buffer: a make current first, then the calls */
#define KHRN_MAKECURRENT 0x4008
#define KHRN_DESTROY_PID 0x4022
#define KHRN_CREATE_GLES20 0x4002
#define KHRN_DESTROY_GL 0x4005
#define KHRN_PID 0x6e6f6b69	/* any client id */
#define KHRN_CREATE_SURFACE 0x4000
#define KHRN_DESTROY_SURFACE 0x4004
#define KHRN_SWAP_BUFFERS 0x400a
/* VC III GLES 2 ids (khclient_vc3), the rpi 0x7xxx ones do not exist here */
#define GL_CLEAR_ID 0x202c
#define GL_CLEAR_COLOR_ID 0x2003
#define GL_COLOR_BUFFER_BIT 0x4000
#define KHRN_GL20 2		/* EGL_SERVER_GL20 */
/* khclient_vc3 config 13: RGB565, no depth, no mask */
#define KHRN_RGB_565 0xd20d
/* register a surface handle before it is shown, with reply */
#define DISP_REGISTER 0x1c
#define KHRN_FMT_NONE 0xffffffff
#define DISP_ELEMENT_REMOVE 0x15
/* GCE element add {update, surface, flags, key, display, layer, dst x y w h,
 * src 16.16, alpha flags, opacity, buffer index}, answers the element */
#define DISP_GCE_ELEMENT_ADD 0x1e
#define VC_IMG_TF_RGB565 25	/* rpi vc_image_types.h numbering */
#define KHRN_WINDOW 0xe6000001	/* any key, see vc_khrn_draw */
#define KHRN_GCE_SURFACE 0x96000001	/* one-handle GCE surface, id 1 */
#define KHRN_FLUSH_WAIT 0x4009
#define KHRN_CREATE_WRAPPED 0x4012
#define KHRN_CREATE_GLOBAL_IMAGE 0x4019
#define KHRN_DESTROY_GLOBAL_IMAGE 0x401c
#define KHRN_PIXEL_RGB_565 3		/* EGL_PIXEL_FORMAT_RGB_565_BRCM */
#define KHRN_PIXEL_RENDER_GLES2 (1 << 5)

/*
 * mc = the make current words after the pid {gltype, gl ctx, draw, read, vg
 * ctx, vg surf} (NULL = null make current), then n words of calls. with
 * reply: waits for one KHRN message (raw in vc->khrn_rx), *res = word 0
 */
static int khrn_send(struct vc *vc, const u32 *mc, const u32 *call,
		     unsigned int n, bool reply, u32 *res)
{
	__le32 w[9 + 24];
	unsigned int i;
	int ret;

	if (n > 24)
		return -E2BIG;
	memset(w, 0, sizeof(w));
	w[0] = cpu_to_le32(KHRN_MAKECURRENT);
	w[1] = cpu_to_le32(KHRN_PID);
	for (i = 0; mc && i < 6; i++)
		w[3 + i] = cpu_to_le32(mc[i]);
	for (i = 0; i < n; i++)
		w[9 + i] = cpu_to_le32(call[i]);
	vc->khrn_rx_seen = false;
	ret = vchi_send(vc, FCC_KHRN, w, 4 * (9 + n));
	if (ret || !reply)
		return ret;
	ret = vchi_pump(vc, 2000, &vc->khrn_rx_seen);
	if (ret)
		return ret;
	dev_info(vc->dev, "khrn: reply on %4.4s, %u bytes: %*ph\n",
		 (char *)&vc->khrn_rx_fcc, vc->khrn_rx_len,
		 min_t(u32, vc->khrn_rx_len, 32), vc->khrn_rx);
	if (vc->khrn_rx_len < 4)
		return -EPROTO;
	if (res)
		*res = get_unaligned_le32(vc->khrn_rx);
	return 0;
}

static int khrn_call(struct vc *vc, const u32 *call, unsigned int n, bool reply,
		     u32 *res)
{
	return khrn_send(vc, NULL, call, n, reply, res);
}

/*
 * khrn probe: open the services, create a GLES 2 context (0x4002) and
 * destroy it (0x4005). a handle back = the GL server talks
 */
static void vc_gl_element_remove(struct vc *vc, u32 el)
{
	u32 a[2], update;

	a[0] = 1;
	if (disp_cmd(vc, DISP_UPDATE_START, a, 1, true, &update))
		return;
	a[0] = update;
	a[1] = el;
	disp_cmd(vc, DISP_ELEMENT_REMOVE, a, 2, false, NULL);
	a[0] = update;
	disp_cmd(vc, DISP_SUBMIT_SYNC, a, 1, true, NULL);
}

/* reply word i of a "res" reply, the VC puts its length in front */
static u32 khrn_word(struct vc *vc, unsigned int i)
{
	if (vc->khrn_rx_len >= 4 &&
	    get_unaligned_le32(vc->khrn_rx) == vc->khrn_rx_len - 4)
		i++;
	return vc->khrn_rx_len >= 4 * (i + 1) ?
		get_unaligned_le32(vc->khrn_rx + 4 * i) : 0;
}

/* clear surf with rgba (float bits) and wait for the VC (0x4009 {1, 0}) */
static int vc_khrn_clear(struct vc *vc, u32 ctx, u32 surf, const u32 *rgba)
{
	u32 mc[6] = { KHRN_GL20, ctx, surf, surf, 0, 0 };
	u32 draw[10], r = 0;
	int ret;

	draw[0] = GL_CLEAR_COLOR_ID;
	memcpy(draw + 1, rgba, 16);
	draw[5] = GL_CLEAR_ID;
	draw[6] = GL_COLOR_BUFFER_BIT;
	draw[7] = KHRN_FLUSH_WAIT;
	draw[8] = 1;
	draw[9] = 0;
	ret = khrn_send(vc, mc, draw, 10, true, &r);
	dev_info(vc->dev, "khrn draw: clear + flush on %#x -> %d, %#x%s\n", surf,
		 ret, r, ret ? "" : "  THE VC RENDERED");
	return ret;
}

/* wrap an image the VC already has into an EGL surface (0x4012), 0 = failed */
static u32 vc_khrn_wrap(struct vc *vc, u32 h0, u32 h1)
{
	u32 ws[6] = { KHRN_CREATE_WRAPPED, h0, h1, KHRN_FMT_NONE,
		      KHRN_FMT_NONE, 0 };
	u32 surf;
	int ret;

	ret = khrn_call(vc, ws, 6, true, NULL);
	surf = ret ? 0 : khrn_word(vc, 0);
	dev_info(vc->dev, "khrn draw: wrap %#x %#x -> %d, %#x, handle %#x\n",
		 h0, h1, ret, surf, khrn_word(vc, 1));
	return surf;
}

static void vc_khrn_destroy_surface(struct vc *vc, u32 surf)
{
	u32 d[2] = { KHRN_DESTROY_SURFACE, surf };

	/* no reply on VC III (khclient FUN_0001ed98) */
	if (surf)
		khrn_call(vc, d, 2, false, NULL);
}

/* GCE element of a surface registered with DISP 0x1c, shown 10 s */
static void vc_gce_show(struct vc *vc, u32 sid, u32 handle, u32 w, u32 h)
{
	u32 a[17], update, el = 0;
	int ret;

	a[0] = 1;
	if (disp_cmd(vc, DISP_UPDATE_START, a, 1, true, &update))
		return;
	a[0] = update;
	a[1] = sid;
	a[2] = 0;
	a[3] = handle;
	a[4] = vc->display;
	a[5] = 10;			/* layer, ours is -400 */
	a[6] = (VC_W - w) / 2;
	a[7] = (VC_H - h) / 2;
	a[8] = w;
	a[9] = h;
	a[10] = 0;
	a[11] = 0;
	a[12] = w << 16;
	a[13] = h << 16;
	a[14] = 0;			/* bit 0 adds a slot check i did not follow */
	a[15] = 0xff;
	a[16] = 0;			/* buffer index */
	dev_info(vc->dev, "khrn draw: 2e GCE element of %#x, LOOK AT THE MIDDLE\n", sid);
	ret = disp_cmd(vc, DISP_GCE_ELEMENT_ADD, a, 17, true, &el);
	dev_info(vc->dev, "khrn draw: 2e GCE element add -> %d, %#x\n", ret, el);
	a[0] = update;
	disp_cmd(vc, DISP_SUBMIT_SYNC, a, 1, true, NULL);
	vchi_pump(vc, 10000, NULL);	/* 10 s, long enough to see */
	if (!ret && el && el != (u32)-1)
		vc_gl_element_remove(vc, el);
}

/*
 * khrn_draw test: a global image cleared green, then a 320x240 window
 * cleared magenta and shown as a GCE element for 10 s
 */
static void vc_khrn_draw(struct vc *vc)
{
	static const u32 green[4] = { 0, 0x3f800000, 0, 0x3f800000 };
	static const u32 magenta[4] = { 0x3f800000, 0, 0x3f800000, 0x3f800000 };
	const u32 W = 320, H = 240;
	u32 create[3] = { KHRN_CREATE_GLES20, 0, 1 };
	u32 gi[4] = { KHRN_CREATE_GLOBAL_IMAGE, W, H,
		      KHRN_PIXEL_RGB_565 | KHRN_PIXEL_RENDER_GLES2 };
	/* VC III layout (khclient_vc3 FUN_000096d4): {win, buffers, w, h,
	 * color, depth, mask, multi, largest, mipmap, sem avail, sem window} */
	u32 cs[13] = { KHRN_CREATE_SURFACE, 0, 1, W, H, KHRN_RGB_565,
		       KHRN_FMT_NONE, KHRN_FMT_NONE, 0, 0, 0, 0, 0 };
	u32 sw[6] = { KHRN_SWAP_BUFFERS, 0, W, H, 0, 0 };
	u32 mc[6] = { KHRN_GL20, 0, 0, 0, 0, 0 };
	u32 ctx = 0, id0, id1, surf, reg = 0, d[3], a[5];
	int ret;

	/* the same flags as /dev/vc-khrn (vc_khrn_serve), it reuses the services */
	if (vchi_open_flags(vc, FCC_KHRN, 0x1c) || vchi_open(vc, FCC_KHHN) ||
	    vchi_open(vc, FCC_KHAN)) {
		dev_info(vc->dev, "khrn draw: services not available\n");
		return;
	}
	vc->khrn_open = true;
	ret = khrn_call(vc, create, 3, true, &ctx);
	dev_info(vc->dev, "khrn draw: context -> %d, %#x\n", ret, ctx);
	if (ret || !ctx)
		return;

	ret = khrn_call(vc, gi, 4, true, NULL);
	id0 = ret ? 0 : khrn_word(vc, 0);
	id1 = ret ? 0 : khrn_word(vc, 1);
	dev_info(vc->dev, "khrn draw: 1 global image -> %d, id %#x %#x\n", ret, id0, id1);
	if (id0 || id1) {
		surf = vc_khrn_wrap(vc, id0, id1);
		if (surf && vc_khrn_clear(vc, ctx, surf, green))
			goto out_ctx;		/* the VC hangs, nothing more will answer */
		vc_khrn_destroy_surface(vc, surf);
		d[0] = KHRN_DESTROY_GLOBAL_IMAGE;
		d[1] = id0;
		d[2] = id1;
		khrn_call(vc, d, 3, true, NULL);
	}

	/*
	 * the window handle is only a key: the swap posts the buffer under it in
	 * the VC handle table, DISP 0x1c and 0x1e must use the same key
	 */
	cs[1] = KHRN_WINDOW;
	ret = khrn_call(vc, cs, 13, true, NULL);
	/* reply {w, h, serverbuffer, handle} */
	surf = ret ? 0 : khrn_word(vc, 2);
	dev_info(vc->dev, "khrn draw: 2 window surface -> %d, %#x, handle %#x\n",
		 ret, surf, khrn_word(vc, 3));
	if (!surf)
		goto out_ctx;
	/* one-handle GCE surface, TF_RGB565, answer (n << 28) | buffer size */
	a[0] = KHRN_GCE_SURFACE;
	a[1] = KHRN_WINDOW;
	a[2] = VC_IMG_TF_RGB565;
	a[3] = W;
	a[4] = H;
	ret = disp_cmd(vc, DISP_REGISTER, a, 5, true, &reg);
	dev_info(vc->dev, "khrn draw: register %#x -> %d, %#x (0x28000 = 565 tiled)\n",
		 KHRN_WINDOW, ret, reg);
	if (ret || (s32)reg < 0)	/* bad args answer -2 (0x43d34) */
		reg = 0;
	if (vc_khrn_clear(vc, ctx, surf, magenta))
		goto out_ctx;
	/* VC III swap {serverbuffer, w, h, window, preserve}, no reply */
	sw[1] = surf;
	sw[4] = KHRN_WINDOW;
	mc[1] = ctx;
	mc[2] = surf;
	mc[3] = surf;
	ret = khrn_send(vc, mc, sw, 6, false, NULL);
	dev_info(vc->dev, "khrn draw: 2a swap sent -> %d\n", ret);
	vchi_pump(vc, 500, NULL);	/* the worker posts the buffer */
	if (!ret && reg)
		vc_gce_show(vc, KHRN_GCE_SURFACE, KHRN_WINDOW, W, H);
	vc_khrn_destroy_surface(vc, surf);
out_ctx:
	d[0] = KHRN_DESTROY_GL;
	d[1] = ctx;
	khrn_call(vc, d, 2, false, NULL);
	vchi_pump(vc, 200, NULL);
	dev_info(vc->dev, "khrn draw: cleaned up\n");
}

static void vc_camera_probe(struct vc *vc)
{
	static const u32 fcc[] = {
		FOURCC('R', 'C', 'A', 'M'), FOURCC('M', 'A', 'C', 'R'),
		FOURCC('V', 'C', 'A', 'M'), FOURCC('C', 'A', 'M', 'R'),
		FOURCC('C', 'A', 'M', 'E'), FOURCC('C', 'A', 'M', 'H'),
	};
	static const u32 flags[] = { 0x10, 0x1c };
	unsigned int i, j;
	int ret;

	for (i = 0; i < ARRAY_SIZE(fcc); i++)
		for (j = 0; j < ARRAY_SIZE(flags); j++) {
			vc->svc_reply_flags = 0;
			ret = vchi_open_flags(vc, fcc[i], flags[j]);
			dev_info(vc->dev, "camera probe: %4.4s flags %#x -> %d, reply %4.4s flags %#x\n",
				 (char *)&fcc[i], flags[j], ret,
				 (char *)&vc->svc_reply_fourcc, vc->svc_reply_flags);
		}
}

static void vc_khrn_probe(struct vc *vc)
{
	static const u32 fcc[] = { FCC_KHRN, FCC_KHHN, FCC_KHAN };
	u32 create[3] = { KHRN_CREATE_GLES20, 0, 1 };
	u32 destroy[2] = { KHRN_DESTROY_GL, 0 };
	unsigned int i;
	u32 ctx = 0;
	int ret;

	for (i = 0; i < ARRAY_SIZE(fcc); i++) {
		ret = vchi_open(vc, fcc[i]);
		dev_info(vc->dev, "khrn probe: %4.4s -> %s (%d, flags %#x)\n",
			 (char *)&fcc[i], ret ? "NOT available" : "AVAILABLE",
			 ret, vc->svc_reply_flags);
		if (ret)
			return;
	}
	ret = khrn_call(vc, create, ARRAY_SIZE(create), true, &ctx);
	dev_info(vc->dev, "khrn probe: create GLES20 context -> %d, handle %#x%s\n",
		 ret, ctx, !ret && ctx ? "  THE GL SERVER ANSWERS" : "");
	if (ret || !ctx)
		return;
	destroy[1] = ctx;
	ret = khrn_call(vc, destroy, ARRAY_SIZE(destroy), false, NULL);
	vchi_pump(vc, 200, NULL);
	dev_info(vc->dev, "khrn probe: destroy context -> %d\n", ret);
}

static void vc_khrn_serve(struct vc *vc);

/* the rx has no interrupt: 2 ms polls while the VC talks, 20 ms after 100 ms of quiet */
static unsigned int vc_poll_ms(struct vc *vc)
{
	unsigned int ms = vc->panel_asleep ? 1000 : 50, client = READ_ONCE(vc->client_poll);

	if (vc->fsys_nopen)
		ms = time_before(jiffies, vc->rx_last + msecs_to_jiffies(100)) ? 2 : 20;
	return client ? min(ms, client) : ms;
}

static int vc_thread(void *arg)
{
	static const struct dcs disp_on[] = { { 0x29, 0 } };
	static const struct dcs first[] = {
		{ 0x3a, 1, { 0x70 } },
		{ 0x35, 1, { 0x00 } },
		{ 0x34, 0 },
	};
	struct vc *vc = arg;
	bool is_cold = false;
	int ret;

	vc->boot_started = jiffies;
	vc->boot_trace = true;
	ret = vc_boot(vc);
	vc->boot_trace = false;
	if (!ret)
		ret = vchi_connect(vc);
	if (!ret)
		ret = vc_panel_on(vc);
	if (ret > 0) {
		/* cold: compose, display on, op 8 three seconds later */
		is_cold = true;
		ret = vc_display_setup(vc);
		if (!ret)
			ret = dspc_batch(vc, disp_on, ARRAY_SIZE(disp_on));
		if (!ret) {
			vc_panel_status(vc);
			vchi_pump(vc, 3000, NULL);
			ret = vc_panel_op8(vc);
		}
	} else if (!ret) {
		/* warm: the first refresh (op 3) composes */
		ret = dspc_matrix(vc);
		if (!ret)
			ret = dspc_batch(vc, first, ARRAY_SIZE(first));
		if (!ret)
			ret = vc_display_setup(vc);
	}
	vc_boot_trace_dump(vc, ret);
	if (ret) {
		dev_err(vc->dev, "VideoCore bring-up failed: %d\n", ret);
		/* stay around for kthread_stop() */
		while (!kthread_should_stop())
			schedule_timeout_interruptible(HZ);
		return ret;
	}
	/* the cold path has not refreshed yet: op 3 with the first-refresh DCS */
	vc->first_refresh = is_cold;
	if (is_cold)
		WRITE_ONCE(vc->dirty, true);
	vc->ready = true;
	dev_info(vc->dev, "display up, %ux%u\n", VC_W, VC_H);
	if (khrn_probe)
		vc_khrn_probe(vc);
	if (camera_probe)
		vc_camera_probe(vc);
	vc->dma_ok = vc->gfx_ok;
	vc->st_next = jiffies + 10 * HZ;
	if (test_pattern)
		vc_test_pattern(vc);
	if (disp_probe)
		vc_disp_probe(vc);
	if (khrn_draw)
		vc_khrn_draw(vc);

	while (!kthread_should_stop()) {
		wait_event_interruptible_timeout(vc->wq,
						 READ_ONCE(vc->dirty) ||
						 READ_ONCE(vc->bl_pending) ||
						 READ_ONCE(vc->kreq) ||
						 kthread_should_stop(),
						 msecs_to_jiffies(vc_poll_ms(vc)));
		/* keep the VC's messages (and our rx credits) moving */
		vchi_pump(vc, 0, NULL);
		vchi_return_credits(vc);
		if (READ_ONCE(fsys) && !vc->fsys_up)
			vc_fsys_start(vc);
		vc_fsys_poll(vc, false);
		if (READ_ONCE(vc->kreq))
			vc_khrn_serve(vc);
		if (READ_ONCE(vc->bl_pending)) {
			WRITE_ONCE(vc->bl_pending, false);
			ret = vc_panel_light(vc, backlight_get_brightness(vc->bl));
			if (ret)
				dev_err_ratelimited(vc->dev,
						    "brightness: %d\n", ret);
		}
		if (time_after(jiffies, vc->st_next)) {
			if (vc->st_frames)
				dev_info(vc->dev, "%u frames in 10 s (%s): push avg %llu us, max %llu us, avg %u rows\n",
					 vc->st_frames, vc->transport_error ? "transport failed" : vc->dma_ok ? "dma" : "pio",
					 div_u64(vc->st_ns, vc->st_frames * 1000),
					 div_u64(vc->st_max, 1000),
					 vc->st_rows / vc->st_frames);
			vc->st_frames = vc->st_rows = 0;
			vc->st_ns = vc->st_max = 0;
			vc->st_next = jiffies + 10 * HZ;
		}
		if (READ_ONCE(vc->dirty)) {
			u32 y0 = 0, y1 = VC_H;
			unsigned long flags;
			u64 t0;

			spin_lock_irqsave(&vc->band_lock, flags);
			WRITE_ONCE(vc->dirty, false);
			/* the first refresh composes, it always goes out whole */
			if (partial && !vc->first_refresh &&
			    vc->band_y0 < vc->band_y1) {
				y0 = vc->band_y0;
				y1 = vc->band_y1;
			}
			vc->band_y0 = VC_H;
			vc->band_y1 = 0;
			spin_unlock_irqrestore(&vc->band_lock, flags);
			t0 = ktime_get_ns();
			ret = vc_display_update(vc, y0, y1 - y0);
			t0 = ktime_get_ns() - t0;
			if (!ret && vc->frames < UINT_MAX)
				vc->frames++;
			if (!ret) {
				vc->st_frames++;
				vc->st_rows += y1 - y0;
				vc->st_ns += t0;
				vc->st_max = max(vc->st_max, t0);
			}
			if (!ret && debug && vc->frames == 1)
				vc_panel_status(vc);
			if (ret)
				dev_err_ratelimited(vc->dev,
						    "frame update failed: %d\n",
						    ret);
		}
	}
	return 0;
}

/* ---- drm ---- */

/*
 * KMS on top of the push thread: one fixed 640x480 plane. a commit copies
 * the damage into vc->fb and wakes the thread, faster frames get merged. no
 * vblank irq, the atomic helpers fake the events
 */

static inline struct vc *to_vc(struct drm_device *drm)
{
	return container_of(drm, struct vc, drm);
}

/* rows [y0, y1) changed, the thread pushes their union */
static void vc_mark_dirty(struct vc *vc, u32 y0, u32 y1)
{
	unsigned long flags;

	spin_lock_irqsave(&vc->band_lock, flags);
	vc->band_y0 = min(vc->band_y0, y0);
	vc->band_y1 = max(vc->band_y1, y1);
	WRITE_ONCE(vc->dirty, true);
	spin_unlock_irqrestore(&vc->band_lock, flags);
	wake_up(&vc->wq);
}

/* pixels x1..x2 of one plane row into one vc->fb row (converting to 565) */
static void vc_row(struct vc *vc, u8 *d, const u8 *s,
		   const struct drm_format_info *f, u32 x1, u32 x2)
{
	u32 x;

	if (!rgb565 || f->format == DRM_FORMAT_RGB565) {
		memcpy(d + x1 * f->cpp[0], s + x1 * f->cpp[0],
		       (x2 - x1) * f->cpp[0]);
		return;
	}
	for (x = x1; x < x2; x++)
		((u16 *)d)[x] = vc_565(((const u32 *)s)[x]);
}

/*
 * weston sends a commit without clips (= whole screen) before every real
 * one, so diff the rows against what is on screen. fb_lock held
 */
static void vc_copy_changed_rows(struct vc *vc, const struct iosys_map *src,
				 const struct drm_framebuffer *fb)
{
	const u8 *s = src->vaddr;
	u8 *d = vc->fb;
	u32 y, y0 = VC_H, y1 = 0;

	for (y = 0; y < VC_H; y++, s += fb->pitches[0], d += VC_PITCH) {
		vc_row(vc, vc->row, s, fb->format, 0, VC_W);
		if (!memcmp(d, vc->row, VC_PITCH))
			continue;
		memcpy(d, vc->row, VC_PITCH);
		y0 = min(y0, y);
		y1 = y + 1;
	}
	if (y0 < y1)
		vc_mark_dirty(vc, y0, y1);
}

static void vc_copy_rect(struct vc *vc, struct drm_plane_state *state,
			 const struct drm_rect *rect, bool full)
{
	struct drm_shadow_plane_state *shadow = to_drm_shadow_plane_state(state);
	struct drm_framebuffer *fb = state->fb;
	const u8 *s = shadow->data[0].vaddr;
	u32 y;
	int idx;

	if (!drm_dev_enter(&vc->drm, &idx))
		return;
	if (!drm_gem_fb_begin_cpu_access(fb, DMA_FROM_DEVICE)) {
		mutex_lock(&vc->fb_lock);
		if (full)
			vc_copy_changed_rows(vc, &shadow->data[0], fb);
		else {
			for (y = rect->y1; y < rect->y2; y++)
				vc_row(vc, vc->fb + y * VC_PITCH,
				       s + y * fb->pitches[0], fb->format,
				       rect->x1, rect->x2);
			vc_mark_dirty(vc, rect->y1, rect->y2);
		}
		mutex_unlock(&vc->fb_lock);
		drm_gem_fb_end_cpu_access(fb, DMA_FROM_DEVICE);
	}
	drm_dev_exit(idx);
}

static void vc_pipe_enable(struct drm_simple_display_pipe *pipe,
			   struct drm_crtc_state *crtc_state,
			   struct drm_plane_state *plane_state)
{
	struct drm_rect rect = DRM_RECT_INIT(0, 0, VC_W, VC_H);
	struct vc *vc = to_vc(pipe->crtc.dev);

	vc_copy_rect(vc, plane_state, &rect, false);
}

static void vc_pipe_disable(struct drm_simple_display_pipe *pipe)
{
	struct vc *vc = to_vc(pipe->crtc.dev);

	mutex_lock(&vc->fb_lock);
	memset(vc->fb, 0, VC_FB_SIZE);
	mutex_unlock(&vc->fb_lock);
	vc_mark_dirty(vc, 0, VC_H);
}

static void vc_pipe_update(struct drm_simple_display_pipe *pipe,
			   struct drm_plane_state *old_state)
{
	struct drm_plane_state *state = pipe->plane.state;
	struct drm_rect rect;

	if (state->fb && drm_atomic_helper_damage_merged(old_state, state, &rect)) {
		if (debug > 1)
			dev_info(to_vc(pipe->crtc.dev)->dev,
				 "commit: %u clips, damage " DRM_RECT_FMT "\n",
				 drm_plane_get_damage_clips_count(state),
				 DRM_RECT_ARG(&rect));
		vc_copy_rect(to_vc(pipe->crtc.dev), state, &rect,
			     !drm_plane_get_damage_clips_count(state));
	}
}

static const struct drm_simple_display_pipe_funcs vc_pipe_funcs = {
	.enable = vc_pipe_enable,
	.disable = vc_pipe_disable,
	.update = vc_pipe_update,
	DRM_GEM_SIMPLE_DISPLAY_PIPE_SHADOW_PLANE_FUNCS,
};

static const u32 vc_formats[] = { DRM_FORMAT_XRGB8888, DRM_FORMAT_RGB565 };
static const u64 vc_modifiers[] = { DRM_FORMAT_MOD_LINEAR,
				    DRM_FORMAT_MOD_INVALID };

/* 2.46" VGA, 50 x 37 mm, 60 Hz */
static const struct drm_display_mode vc_mode = {
	DRM_MODE_INIT(60, VC_W, VC_H, 50, 37),
};

static int vc_conn_get_modes(struct drm_connector *conn)
{
	return drm_connector_helper_get_modes_fixed(conn, &vc_mode);
}

static const struct drm_connector_helper_funcs vc_conn_helper_funcs = {
	.get_modes = vc_conn_get_modes,
};

static const struct drm_connector_funcs vc_conn_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs vc_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

DEFINE_DRM_GEM_FOPS(vc_drm_fops);

static const struct drm_driver vc_drm_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.name = "rapuyama-vc",
	.desc = "Nokia RapuYama VideoCore display",
	.date = "20261018",
	.major = 1,
	.fops = &vc_drm_fops,
	DRM_GEM_SHMEM_DRIVER_OPS,
};

static int vc_drm_init(struct vc *vc)
{
	struct drm_device *drm = &vc->drm;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.min_width = drm->mode_config.max_width = VC_W;
	drm->mode_config.min_height = drm->mode_config.max_height = VC_H;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.funcs = &vc_mode_config_funcs;

	drm_connector_helper_add(&vc->conn, &vc_conn_helper_funcs);
	ret = drm_connector_init(drm, &vc->conn, &vc_conn_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ret;
	/* RGB565 only in rgb565 mode (vc->fb holds 565 then) */
	ret = drm_simple_display_pipe_init(drm, &vc->pipe, &vc_pipe_funcs,
					   vc_formats, rgb565 ? 2 : 1,
					   vc_modifiers, &vc->conn);
	if (ret)
		return ret;
	drm_plane_enable_fb_damage_clips(&vc->pipe.plane);
	drm_mode_config_reset(drm);
	return 0;
}

/* ---- backlight ---- */

/* the bus belongs to the thread, so only flag it. 0 when blanked/off */
static int vc_bl_update(struct backlight_device *bl)
{
	struct vc *vc = bl_get_data(bl);

	WRITE_ONCE(vc->bl_pending, true);
	wake_up(&vc->wq);
	return 0;
}

static const struct backlight_ops vc_bl_ops = {
	.update_status = vc_bl_update,
};

static int vc_bl_register(struct vc *vc)
{
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = 0xff,
		.brightness = min(brightness, 0xffu),
	};

	vc->bl = devm_backlight_device_register(vc->dev, "rapuyama-vc", vc->dev,
						vc, &vc_bl_ops, &props);
	return PTR_ERR_OR_ZERO(vc->bl);
}

/* ---- /dev/vc-khrn: khronos rpc for userspace ---- */

/* userspace builds the whole message, the driver only moves it (layout in
 * linux/vc-khrn/vc-khrn.h) */
struct vc_khrn_msg {
	__u32 fourcc;		/* 'KHRN' or 'DISP' */
	__u32 len;		/* message bytes */
	__u64 data;
	__u64 bulk;		/* the pieces back to back */
	__u64 bulk_sizes;	/* __u32 per piece, each one VCHI bulk */
	__u32 nbulk;
	__u32 reply_max;	/* 0 = no reply, else wait for one message */
	__u64 reply;
	__u32 reply_len;	/* out */
	__u32 pad;
};
#define VC_KHRN_IOC_MSG _IOWR('V', 1, struct vc_khrn_msg)
/* the dispman display the driver opened (DISP 0x1e and friends need it) */
#define VC_KHRN_IOC_DISPLAY _IOR('V', 2, __u32)
#define VC_KHRN_IOC_FEATURES _IOR('V', 3, __u32)
#define VC_KHRN_FEATURE_UPDH 1
#define VC_KHRN_MAX_BULK (1 << 20)
#define VC_KHRN_MAX_PIECES 64	/* glShaderSource sends one per string */

struct vc_khrn_req {
	u32 fourcc, len, nbulk, reply_max, reply_len;
	u8 msg[VCHI_MAX_MSG];
	u8 *bulk;
	u32 sizes[VC_KHRN_MAX_PIECES];
	u8 reply[0x200];
	u8 *rx_buf;
	u32 rx_size;
	int ret;
	struct completion done;
};

/* in the thread: the VCHI code is not reentrant */
static void vc_khrn_serve(struct vc *vc)
{
	struct vc_khrn_req *r = vc->kreq;
	bool *seen = r->fourcc == FCC_DISP ? &vc->disp_reply_seen :
		     &vc->khrn_rx_seen;
	u32 i, off;
	int ret = vc->transport_error;

	if (r->fourcc == FCC_CTRL) {
		if (!ret)
			ret = vchi_open_flags(vc, get_unaligned_le32(r->msg),
					      get_unaligned_le32(r->msg + 4));
		r->reply_len = 0;
		r->ret = ret;
		WRITE_ONCE(vc->kreq, NULL);
		complete(&r->done);
		return;
	}
	if (r->rx_buf) {
		if (!ret)
			ret = vchi_bulk_rx(vc, r->fourcc, r->msg, r->len,
					   r->rx_buf, r->rx_size);
		r->reply_len = 0;
		r->ret = ret;
		WRITE_ONCE(vc->kreq, NULL);
		complete(&r->done);
		return;
	}
	if (r->fourcc == FCC_UPDH) {
		if (!ret)
			ret = vc_update_wait(vc, get_unaligned_le32(r->msg));
		r->reply_len = 0;
		if (!ret) {
			memcpy(r->reply, r->msg, 4);
			r->reply_len = 4;
		}
		r->ret = ret;
		WRITE_ONCE(vc->kreq, NULL);
		complete(&r->done);
		return;
	}
	if (!ret && !vc->khrn_open && r->fourcc != FCC_RCAM &&
	    r->fourcc != FCC_STIO) {
		/* small bulks go inline like BFMX (open answer flags 0xd) */
		ret = vchi_open_flags(vc, FCC_KHRN, 0x1c);
		if (!ret)
			ret = vchi_open(vc, FCC_KHHN);
		if (!ret)
			ret = vchi_open(vc, FCC_KHAN);
		vc->khrn_open = !ret;
	}
	if (r->reply_max)
		vc_late_settle(vc, r->fourcc == FCC_DISP ? &vc->disp_late : &vc->khrn_late);
	*seen = false;
	if (!ret)
		ret = vchi_send(vc, r->fourcc, r->msg, r->len);
	for (i = 0, off = 0; !ret && i < r->nbulk; off += r->sizes[i++]) {
		const u8 *data = r->bulk + off;

		/* The gfx DMA cannot read kvmalloc memory. This thread also owns
		 * the framebuffer staging area; bufm_write repacks it next time.
		 */
		if (vc->dma_ok && r->sizes[i] <= VC_FB_SIZE) {
			memcpy(vc->push, data, r->sizes[i]);
			data = vc->push;
		}
		ret = vchi_bulk_tx(vc, r->fourcc, data, r->sizes[i]);
	}
	if (!ret && r->reply_max) {
		/* 2 s was too short while the camera loads its code */
		ret = vchi_pump(vc, 5000, seen);
		if (ret == -ETIMEDOUT)
			vc_late_owe(r->fourcc == FCC_DISP ? &vc->disp_late : &vc->khrn_late,
				    jiffies, VC_LATE_WINDOW);
	}
	r->reply_len = 0;
	if (!ret && r->reply_max) {
		if (r->fourcc == FCC_DISP) {
			put_unaligned_le32(vc->disp_reply, r->reply);
			r->reply_len = 4;
		} else {
			r->reply_len = min3(vc->khrn_rx_len, r->reply_max,
					    (u32)sizeof(r->reply));
			memcpy(r->reply, vc->khrn_rx, r->reply_len);
		}
	}
	r->ret = ret;
	WRITE_ONCE(vc->kreq, NULL);
	complete(&r->done);
}

struct vc_khrn_client {
	struct vc *vc;
	u32 pid;
};

static int vc_client_run(struct vc *vc, struct vc_khrn_req *r);

static int vc_khrn_open(struct inode *inode, struct file *f)
{
	struct vc_khrn_client *c = kzalloc(sizeof(*c), GFP_KERNEL);

	if (!c)
		return -ENOMEM;
	c->vc = container_of(f->private_data, struct vc, misc);
	c->pid = task_tgid_nr(current);
	f->private_data = c;
	return 0;
}

static void vc_khrn_reap(struct vc *vc, u32 pid)
{
	const u32 m[] = { KHRN_MAKECURRENT, pid, 0, 0, 0, 0, 0, 0, 0,
			  KHRN_DESTROY_PID, pid, 0 };
	struct vc_khrn_req *r = kzalloc(sizeof(*r), GFP_KERNEL);
	unsigned int i;

	if (!r)
		return;
	r->fourcc = FCC_KHRN;
	r->len = sizeof(m);
	for (i = 0; i < ARRAY_SIZE(m); i++)
		put_unaligned_le32(m[i], r->msg + i * 4);
	if (vc_client_run(vc, r))
		dev_warn(vc->dev, "khrn: pid %u not cleaned up\n", pid);
	kfree(r);
}

static int vc_khrn_release(struct inode *inode, struct file *f)
{
	struct vc_khrn_client *c = f->private_data;

	if (khrn_reap && (current->flags & PF_EXITING) &&
	    task_tgid_nr(current) == c->pid && READ_ONCE(c->vc->khrn_open))
		vc_khrn_reap(c->vc, c->pid);
	kfree(c);
	return 0;
}

static long vc_khrn_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct vc_khrn_client *c = f->private_data;
	struct vc *vc = c->vc;
	struct vc_khrn_msg m;
	struct vc_khrn_req *r;
	u32 i, total;
	long ret;

	if (READ_ONCE(vc->transport_error))
		return READ_ONCE(vc->transport_error);
	if (cmd == VC_KHRN_IOC_FEATURES)
		return put_user(VC_KHRN_FEATURE_UPDH, (__u32 __user *)arg);
	if (cmd == VC_KHRN_IOC_DISPLAY) {
		if (!READ_ONCE(vc->ready))
			return -EAGAIN;
		return put_user(vc->display, (__u32 __user *)arg);
	}
	if (cmd != VC_KHRN_IOC_MSG)
		return -ENOTTY;
	if (copy_from_user(&m, (void __user *)arg, sizeof(m)))
		return -EFAULT;
	if ((m.fourcc != FCC_KHRN && m.fourcc != FCC_DISP && m.fourcc != FCC_UPDH) ||
	    !m.len || m.len > VCHI_MAX_MSG || m.nbulk > VC_KHRN_MAX_PIECES ||
	    (m.nbulk && m.fourcc != FCC_KHRN))
		return -EINVAL;
	if (m.fourcc == FCC_UPDH && (m.len != 4 || m.nbulk || m.reply_max != 4))
		return -EINVAL;
	if (!READ_ONCE(vc->ready))
		return -EAGAIN;
	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	r->fourcc = m.fourcc;
	r->len = m.len;
	r->nbulk = m.nbulk;
	r->reply_max = m.reply_max;
	init_completion(&r->done);
	ret = -EFAULT;
	if (copy_from_user(r->msg, u64_to_user_ptr(m.data), m.len) ||
	    copy_from_user(r->sizes, u64_to_user_ptr(m.bulk_sizes),
			   m.nbulk * sizeof(u32)))
		goto out;
	for (i = 0, total = 0; i < m.nbulk; i++) {
		ret = -EINVAL;
		/* the bulk tail goes in one VCHI message, see vchi_bulk_tx */
		if (!r->sizes[i] || r->sizes[i] > VC_KHRN_MAX_BULK ||
		    total + r->sizes[i] > VC_KHRN_MAX_BULK)
			goto out;
		total += r->sizes[i];
	}
	if (total) {
		ret = -ENOMEM;
		r->bulk = kvmalloc(total, GFP_KERNEL);
		if (!r->bulk)
			goto out;
		ret = -EFAULT;
		if (copy_from_user(r->bulk, u64_to_user_ptr(m.bulk), total))
			goto out;
	}
	mutex_lock(&vc->khrn_lock);
	ret = READ_ONCE(vc->transport_error);
	if (ret) {
		mutex_unlock(&vc->khrn_lock);
		goto out;
	}
	WRITE_ONCE(vc->kreq, r);
	wake_up(&vc->wq);
	/* uninterruptible: the thread owns r until it completes */
	wait_for_completion(&r->done);
	mutex_unlock(&vc->khrn_lock);
	ret = r->ret;
	if (!ret && r->reply_len) {
		m.reply_len = r->reply_len;
		if (r->reply_len > m.reply_max ||
		    copy_to_user(u64_to_user_ptr(m.reply), r->reply, r->reply_len) ||
		    copy_to_user((void __user *)arg, &m, sizeof(m)))
			ret = -EFAULT;
	}
out:
	kvfree(r->bulk);
	kfree(r);
	return ret;
}

static const struct file_operations vc_khrn_fops = {
	.owner = THIS_MODULE,
	.open = vc_khrn_open,
	.release = vc_khrn_release,
	.unlocked_ioctl = vc_khrn_ioctl,
};

/* ---- client modules (videocore.h) ---- */

static struct vc *vc_client;

struct device *vc_client_get(void)
{
	struct vc *vc = READ_ONCE(vc_client);

	return vc && READ_ONCE(vc->ready) ? get_device(vc->dev) : NULL;
}
EXPORT_SYMBOL_GPL(vc_client_get);

static int vc_client_run(struct vc *vc, struct vc_khrn_req *r)
{
	int ret;

	init_completion(&r->done);
	mutex_lock(&vc->khrn_lock);
	ret = READ_ONCE(vc->transport_error);
	if (!ret) {
		WRITE_ONCE(vc->kreq, r);
		wake_up(&vc->wq);
		/* uninterruptible: the thread owns r until it completes */
		wait_for_completion(&r->done);
		ret = r->ret;
	}
	mutex_unlock(&vc->khrn_lock);
	return ret;
}

int vc_client_msg(struct device *dev, u32 fourcc, const void *msg, u32 len,
		  u32 *reply)
{
	struct vc *vc = dev_get_drvdata(dev);
	struct vc_khrn_req *r;
	int ret;

	if (fourcc != FCC_RCAM && fourcc != FCC_DISP && fourcc != FCC_UPDH &&
	    fourcc != FCC_CTRL && fourcc != FCC_STIO)
		return -EINVAL;
	if (!len || len > VCHI_MAX_MSG || (fourcc == FCC_UPDH && len != 4) ||
	    (fourcc == FCC_CTRL && len != 8))
		return -EINVAL;
	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	r->fourcc = fourcc;
	r->len = len;
	r->reply_max = reply && fourcc == FCC_DISP ? 4 : 0;
	memcpy(r->msg, msg, len);
	ret = vc_client_run(vc, r);
	if (!ret && r->reply_max)
		*reply = r->reply_len == 4 ? get_unaligned_le32(r->reply) : 0;
	kfree(r);
	return ret;
}
EXPORT_SYMBOL_GPL(vc_client_msg);

int vc_client_bulk_rx(struct device *dev, u32 fourcc, const void *msg, u32 len,
		      void *buf, u32 size)
{
	struct vc *vc = dev_get_drvdata(dev);
	struct vc_khrn_req *r;
	int ret;

	if ((fourcc != FCC_STIO && fourcc != FCC_RCAM) || len > VCHI_MAX_MSG || !size)
		return -EINVAL;
	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	r->fourcc = fourcc;
	r->len = len;
	if (len)
		memcpy(r->msg, msg, len);
	r->rx_buf = buf;
	r->rx_size = size;
	ret = vc_client_run(vc, r);
	kfree(r);
	return ret;
}
EXPORT_SYMBOL_GPL(vc_client_bulk_rx);

void vc_client_listen(struct device *dev,
		      void (*fn)(void *ctx, u32 fourcc, const u8 *msg, u32 len),
		      void *ctx)
{
	struct vc *vc = dev_get_drvdata(dev);

	spin_lock(&vc->client_lock);
	vc->client_fn = fn;
	vc->client_ctx = ctx;
	spin_unlock(&vc->client_lock);
}
EXPORT_SYMBOL_GPL(vc_client_listen);

void vc_client_poll(struct device *dev, unsigned int ms)
{
	struct vc *vc = dev_get_drvdata(dev);

	WRITE_ONCE(vc->client_poll, ms);
}
EXPORT_SYMBOL_GPL(vc_client_poll);

u32 vc_client_display(struct device *dev)
{
	struct vc *vc = dev_get_drvdata(dev);

	return vc->display;
}
EXPORT_SYMBOL_GPL(vc_client_display);

int vc_client_fsys(struct device *dev)
{
	struct vc *vc = dev_get_drvdata(dev);
	unsigned long end = jiffies + 15 * HZ;

	WRITE_ONCE(fsys, true);
	wake_up(&vc->wq);
	while (!READ_ONCE(vc->fsys_up)) {
		if (!READ_ONCE(fsys) || time_after(jiffies, end))
			return -EIO;
		msleep(20);
	}
	return 0;
}
EXPORT_SYMBOL_GPL(vc_client_fsys);

/* ---- platform ---- */

/* low ram right after the kernel (mach-rapuyama/lowmem.c), the gfx dma
 * doesn't read high ram */
extern phys_addr_t rapuyama_vc_push, rapuyama_vc_tx;

static void vc_push_release(struct vc *vc)
{
	/* the low buffer is reserved ram for good, nothing to give back */
	if (!vc->push_low)
		free_pages_exact(vc->push, VC_FB_SIZE);
	vc->push = NULL;
	vc->push_low = false;
}

static void vc_push_free(struct vc *vc)
{
	if (!vc->push)
		return;
	if (!dma) {
		vfree(vc->push);
		return;
	}
	dma_unmap_single(vc->dev, vc->push_phys, VC_FB_SIZE, DMA_TO_DEVICE);
	vc_push_release(vc);
}

static int rapuyama_videocore_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vc *vc;
	struct resource *res;
	int ret;

	vc = devm_drm_dev_alloc(dev, &vc_drm_driver, struct vc, drm);
	if (IS_ERR(vc))
		return PTR_ERR(vc);
	vc->dev = dev;
	vc->tx = rapuyama_vc_tx ? phys_to_virt(rapuyama_vc_tx) :
		 devm_kzalloc(dev, VCHI_SLOT, GFP_KERNEL);
	if (!vc->tx)
		return -ENOMEM;
	vc->dspc_token = 0x100;
	init_waitqueue_head(&vc->wq);
	init_completion(&vc->dma_done);
	spin_lock_init(&vc->band_lock);
	mutex_init(&vc->fb_lock);
	mutex_init(&vc->khrn_lock);
	spin_lock_init(&vc->client_lock);
	vc->band_y0 = VC_H;	/* empty band = push everything */
	platform_set_drvdata(pdev, vc);
	WRITE_ONCE(vc_client, vc);

	/* the gfx DMA engine shares the area, so no exclusive request */
	vc->bus = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(vc->bus))
		return PTR_ERR(vc->bus);
	/* the last mux word is also in the GPIO mapping */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 4);
	if (!res)
		return -EINVAL;
	vc->pads = devm_ioremap(dev, res->start, resource_size(res));
	if (!vc->pads)
		return -ENOMEM;
	vc->clk = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(vc->clk))
		return dev_err_probe(dev, PTR_ERR(vc->clk), "no ViSSI clock\n");
	vc->run = devm_gpiod_get(dev, "run", GPIOD_OUT_HIGH);
	if (IS_ERR(vc->run))
		return dev_err_probe(dev, PTR_ERR(vc->run), "no run gpio\n");

	vc->pitch = VC_W * (rgb565 ? 2 : 4);
	vc->fb = vzalloc(VC_FB_SIZE);
	if (!vc->fb)
		return -ENOMEM;
	/* dma: the push buffer must be physically contiguous */
	if (dma) {
		vc->gfx = devm_platform_ioremap_resource(pdev, 1);
		vc->pll = devm_platform_ioremap_resource(pdev, 2);
		vc->gdiv = devm_platform_ioremap_resource(pdev, 3);
		if (IS_ERR(vc->gfx) || IS_ERR(vc->pll) || IS_ERR(vc->gdiv) ||
		    dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(32))) {
			ret = IS_ERR(vc->gfx) ? PTR_ERR(vc->gfx) :
			      IS_ERR(vc->pll) ? PTR_ERR(vc->pll) :
			      IS_ERR(vc->gdiv) ? PTR_ERR(vc->gdiv) : -EIO;
			dev_err_probe(dev, ret, "required gfx DMA resources unavailable\n");
			goto err_fb;
		}
	}
	if (dma) {
		/* reserved, still in the linear map: dma_map_single takes it */
		if (rapuyama_vc_push) {
			vc->push = phys_to_virt(rapuyama_vc_push);
			vc->push_low = true;
			memset(vc->push, 0, VC_FB_SIZE);
		}
		if (!vc->push)
			vc->push = alloc_pages_exact(VC_FB_SIZE,
						     GFP_KERNEL | __GFP_ZERO);
		if (vc->push) {
			vc->push_phys = dma_map_single(dev, vc->push, VC_FB_SIZE,
						       DMA_TO_DEVICE);
			if (dma_mapping_error(dev, vc->push_phys))
				vc_push_release(vc);
			else
				/* only the submitted DMA lines leave CPU ownership */
				dma_sync_single_for_cpu(dev, vc->push_phys,
							VC_FB_SIZE, DMA_TO_DEVICE);
		}
		if (!vc->push) {
			ret = -ENOMEM;
			dev_err(dev, "required gfx DMA buffer unavailable\n");
			goto err_fb;
		}
		if (vc->push) {
			phys_addr_t tx = virt_to_phys(vc->tx);

			dev_info(dev, "gfx dma: push %pad%s, tx slot %pa\n",
				 &vc->push_phys, vc->push_low ? " (low)" : "",
				 &tx);
		}
	}
	if (!dma)
		vc->push = vzalloc(VC_FB_SIZE);
	if (!vc->push) {
		vfree(vc->fb);
		return -ENOMEM;
	}
	if (dma && dma_irq) {
		vc->gfx_irq = platform_get_irq_optional(pdev, 0);
		if (vc->gfx_irq == -EPROBE_DEFER) {
			ret = -EPROBE_DEFER;
			goto err_fb;
		}
		if (vc->gfx_irq > 0) {
			ret = devm_request_irq(dev, vc->gfx_irq, vc_dma_interrupt,
					      IRQF_NO_AUTOEN, "videocore-dma", vc);
			if (ret) {
				dev_warn(dev, "gfx IRQ unavailable (%d), completion by polling\n", ret);
				vc->gfx_irq = 0;
			} else {
				dev_info(dev, "gfx DMA completion on IRQ %d\n", vc->gfx_irq);
			}
		} else {
			vc->gfx_irq = 0;
			dev_info(dev, "no gfx IRQ in DT, completion by polling\n");
		}
	}
	ret = vc_drm_init(vc);
	if (!ret)
		ret = vc_bl_register(vc);
	if (ret)
		goto err_fb;

	vc->thread = kthread_run(vc_thread, vc, "videocore");
	if (IS_ERR(vc->thread)) {
		ret = PTR_ERR(vc->thread);
		goto err_fb;
	}
	set_user_nice(vc->thread, -5);
	ret = drm_dev_register(&vc->drm, 0);
	if (ret)
		goto err_thread;
	/* fbcon keeps working through the drm fbdev emulation */
	drm_fbdev_shmem_setup(&vc->drm, 32);
	vc->misc.minor = MISC_DYNAMIC_MINOR;
	vc->misc.name = "vc-khrn";
	vc->misc.fops = &vc_khrn_fops;
	vc->misc.mode = 0666;
	if (misc_register(&vc->misc))
		dev_warn(dev, "no /dev/vc-khrn\n");
	return 0;

err_thread:
	kthread_stop(vc->thread);
	vc_dma_irq_stop(vc);
err_fb:
	vc_push_free(vc);
	vfree(vc->fb);
	return ret;
}

static void rapuyama_videocore_remove(struct platform_device *pdev)
{
	struct vc *vc = platform_get_drvdata(pdev);
	unsigned int i;

	WRITE_ONCE(vc_client, NULL);
	if (vc->misc.this_device)
		misc_deregister(&vc->misc);
	drm_dev_unplug(&vc->drm);
	drm_atomic_helper_shutdown(&vc->drm);
	kthread_stop(vc->thread);
	for (i = 0; i < VC_FSYS_FILES; i++)
		release_firmware(vc->fsys_file[i]);
	vc_dma_irq_stop(vc);
	vc_push_free(vc);
	vfree(vc->fb);
}

static void rapuyama_videocore_shutdown(struct platform_device *pdev)
{
	struct vc *vc = platform_get_drvdata(pdev);

	drm_atomic_helper_shutdown(&vc->drm);
}

static const struct of_device_id rapuyama_videocore_of_match[] = {
	{ .compatible = "nokia,rapuyama-videocore" },
	{ }
};
MODULE_DEVICE_TABLE(of, rapuyama_videocore_of_match);

static struct platform_driver rapuyama_videocore_driver = {
	.probe = rapuyama_videocore_probe,
	.remove = rapuyama_videocore_remove,
	.shutdown = rapuyama_videocore_shutdown,
	.driver = {
		.name = "rapuyama-videocore",
		.of_match_table = rapuyama_videocore_of_match,
	},
};
/* late: drivers/soc links before drivers/gpu, drm core is not up at module_init */
static int __init rapuyama_videocore_init(void)
{
	return platform_driver_register(&rapuyama_videocore_driver);
}
late_initcall(rapuyama_videocore_init);

static void __exit rapuyama_videocore_exit(void)
{
	platform_driver_unregister(&rapuyama_videocore_driver);
}
module_exit(rapuyama_videocore_exit);

MODULE_DESCRIPTION("Nokia RapuYama BCM2727 VideoCore display driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE("vc/vc-loader-a.bin");
MODULE_FIRMWARE("vc/vc-loader-a.trl");
MODULE_FIRMWARE("vc/vc-main.bin");
MODULE_FIRMWARE("vc/vc-main.trl");