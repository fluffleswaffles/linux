// SPDX-License-Identifier: GPL-2.0-only
/*
 * Nokia E6 cameras: a client of the BCM2727 VideoCore camera service (RCAM)
 * that replays what Symbian's dcamera sends. Frames stay on the VC and are
 * shown through a GCE display element. All frames must be back before the
 * destroy, or the sensor stays busy until the VC reboots.
 */
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/rapuyama-vc-camera.h>

#include "videocore.h"

#define RCAM_HDR	0x70
#define RCAM_CREATE	0x0
#define RCAM_DESTROY	0x2
#define RCAM_SET_PROP	0x4
#define RCAM_RELEASE	0x6
#define RCAM_FRAME	0x7
#define RCAM_DATA	0x9
#define RCAM_BOOT	0xd
#define RCAM_HOLD	0x11

#define PROP_STOP	0x52
#define PROP_STILL	0x4f
#define STOP_TRIES	3

#define DISP_REPLY	0x80000000
#define DISP_UPDATE_START 0x10
#define DISP_SUBMIT	0x11
#define DISP_ELEMENT_REMOVE 0x15
#define DISP_REGISTER	0x1c
#define DISP_GCE_ADD	0x1e
#define DISP_GCE_BUFFER	0x1f

#define VF_SURFACE	0xcb000003
#define FRAME_QUEUE	64

#define STIO_HDR	0x14
#define STIO_DONE	1
#define STIO_OPEN	2
#define STIO_END	3
#define STIO_PUSH	5
#define STIO_READ	6
#define STIO_CHUNK	0x40000

#define EV_QUEUE	128
#define EV_PUSH		0
#define EV_END		1
#define EV_ANC		2
#define EV_VIDEO	3
#define EV_VIDEO_END	4

#define DATA_CMD	0x8
#define DATA_FRAME	1
#define DATA_VIDEO	6
#define DATA_FLAGS	0xc
#define DATA_VIDEO_END	0x4
#define DATA_ANC_SIZE	(0x28 + 0x22)
#define ANC_MAX		0x1000

#define PROP_CAPTURE	0x16
#define PROP_THUMB	0x44
#define PROP_ANC_DONE	0x51
#define PROP_RESOURCES	0x50
#define CAPTURE_MAX	(12 << 20)

#define PROP_PREPARE	0x32
#define PROP_RECORD	0x27
#define PROP_VIDEO_STOP	0x3a
#define VIDEO_RING	(4 << 20)
#define VIDEO_QUIET	(HZ * 3 / 10)

#define POLL_VIEW	10	/* ms */
#define POLL_RECORD	4

struct vccam_prop_init {
	u32 key, value, tag;
};

static const struct vccam_prop_init rear_props[] = {
	{ 0x2c, 0x0, 0x0 },
	{ 0x4c, 0x0, 0x12 },
	{ 0x7, 0x0, 0x10013 },
	{ 0x15, 0x1, 0x0 },
	{ 0x13, 0xcc00990, 0x0 },
	{ 0x6, 0x28001e0, 0x1001a },
	{ 0x4, 0x0, 0x10001 },
	{ 0x5, 0x0, 0x10002 },
	{ 0x14, 0x0, 0x10013 },
	{ 0x13, 0xcc00990, 0xffffffff },
	{ 0x45, 0x58, 0x1000e },
	{ 0xe, 0x0, 0x10003 },
	{ 0x19, 0x10000, 0x10004 },
	{ 0x20, 0x0, 0x10006 },
	{ 0x21, 0x0, 0x10036 },
	{ 0x12, 0x0, 0x10007 },
	{ 0x8, 0x0, 0x1000d },
	{ 0x9, 0x0, 0x1000a },
	{ 0xa, 0x0, 0x1000b },
	{ 0xb, 0x0, 0x1000c },
	{ 0xd, 0x0, 0x10014 },
	{ 0xc, 0x32, 0x10015 },
	{ 0x28, 0x0, 0x1000f },
	{ 0x11, 0x0, 0x1002b },
	{ 0x43, 0x200000, 0x10011 },
	{ 0x44, 0xa00078, 0x10012 },
	{ 0x4f, 0x0, 0x0 },
	{ 0x50, 0x1, 0x0 },
	{ 0x31, 0x2, 0x10037 },
	{ 0x34, 0x0, 0x10038 },
	{ 0x3b, 0x1, 0x10040 },
	{ 0x35, 0x0, 0x10041 },
	{ 0x45, 0x55, 0x1000e },
	{ 0x6, 0x28001e0, 0x1001a },
	{ 0x7, 0x0, 0x10013 },
	{ 0x29, 0x0, 0x10001 },
	{ 0x2a, 0x0, 0x10002 },
	{ 0x6, 0x28001e0, 0x1001a },
	{ 0x7, 0x0, 0x10013 },
	{ 0x6, 0x28001e0, 0x1001a },
	{ 0x6, 0x28001e0, 0x1001a },
};

static const struct vccam_prop_init front_props[] = {
	{ 0x2c, 0x0, 0x0 },
	{ 0x6, 0x28001e0, 0x1001a },
	{ 0x4c, 0x0, 0x12 },
	{ 0x15, 0x1, 0x0 },
	{ 0x13, 0x28001e0, 0x0 },
	{ 0x6, 0x28001e0, 0x1001a },
	{ 0x4, 0x0, 0x10001 },
	{ 0x5, 0x0, 0x10002 },
	{ 0x14, 0x0, 0x10013 },
	{ 0x13, 0x28001e0, 0xffffffff },
	{ 0x6, 0x28001e0, 0x1001a },
	{ 0x45, 0x58, 0x1000e },
	{ 0x7, 0x0, 0x10013 },
	{ 0xe, 0x0, 0x10003 },
	{ 0x19, 0x10000, 0x10004 },
	{ 0x20, 0x0, 0x10006 },
	{ 0x12, 0x0, 0x10007 },
	{ 0x8, 0x0, 0x1000d },
	{ 0x9, 0x0, 0x1000a },
	{ 0xa, 0x0, 0x1000b },
	{ 0xb, 0x0, 0x1000c },
	{ 0xd, 0x0, 0x10014 },
	{ 0xc, 0x32, 0x10015 },
	{ 0x11, 0x0, 0x1002b },
	{ 0x43, 0x200000, 0x10011 },
	{ 0x44, 0xa00078, 0x10012 },
	{ 0x29, 0x0, 0x10001 },
	{ 0x2a, 0x0, 0x10002 },
	{ 0x6, 0x28001e0, 0x1001a },
	{ 0x7, 0x0, 0x10013 },
	{ 0x6, 0x28001e0, 0x1001a },
	{ 0x6, 0x28001e0, 0x1001a },
	{ 0x31, 0x2, 0x10037 },
	{ 0x34, 0x0, 0x10038 },
	{ 0x3b, 0x1, 0x10040 },
	{ 0x35, 0x0, 0x10041 },
	{ 0x45, 0x4b, 0x1000e },
	{ 0x6, 0x28001e0, 0x1001a },
	{ 0x7, 0x0, 0x10013 },
	{ 0x6, 0x28001e0, 0x1001a },
	{ 0x29, 0x0, 0x10001 },
	{ 0x2a, 0x0, 0x10002 },
	{ 0x6, 0x28001e0, 0x1001a },
	{ 0x7, 0x0, 0x10013 },
	{ 0x6, 0x28001e0, 0x1001a },
	{ 0x6, 0x28001e0, 0x1001a },
};

static const struct vccam_prop_init video_props[] = {
	{ 0x2c, 0x0, 0x0 }, { 0x4c, 0x0, 0x12 }, { 0x7, 0x0, 0x10013 },
	{ 0x4, 0x0, 0x10001 }, { 0x5, 0x0, 0x10002 }, { 0x13, 0x50002d0, 0x1001a },
	{ 0x14, 0x0, 0x10013 }, { 0x13, 0x50002d0, 0xffffffff }, { 0x27, 0x0, 0x10028 },
	{ 0x40, 0xf0000, 0x1001c }, { 0x41, 0xf, 0x10026 }, { 0x10, 0xf0000, 0x1001c },
	{ 0x30, 0x42001f, 0x10027 }, { 0x39, 0x0, 0x10022 }, { 0x3e, 0x0, 0x10023 },
	{ 0x2f, 0x0, 0x10024 }, { 0x2e, 0xd59c00, 0x10025 }, { 0x41, 0xf, 0x10026 },
	{ 0x3d, 0x0, 0x10047 }, { 0xe, 0x0, 0x10003 }, { 0x19, 0x10000, 0x10004 },
	{ 0x20, 0x1, 0x10006 }, { 0x12, 0x0, 0x10007 }, { 0x8, 0x0, 0x1000d },
	{ 0x9, 0x0, 0x1000a }, { 0xa, 0x0, 0x1000b }, { 0xb, 0x0, 0x1000c },
	{ 0xd, 0x0, 0x10014 }, { 0xc, 0x32, 0x10015 }, { 0x36, 0x0, 0x10016 },
	{ 0x28, 0x0, 0x1000f }, { 0x37, 0x10001, 0x1003d }, { 0x38, 0x0, 0x1003e },
	{ 0x46, 0x0, 0x10049 }, { 0x13, 0x50002d0, 0x1001a }, { 0x29, 0x0, 0x10001 },
	{ 0x2a, 0x0, 0x10002 }, { 0x7, 0x0, 0x10013 }, { 0x30, 0x42001f, 0x10027 },
	{ 0x2e, 0xd59c00, 0x10025 }, { 0x3d, 0x1a, 0x10047 }, { 0x46, 0x1, 0x10049 },
	{ 0x41, 0x1e, 0x10026 }, { 0x2f, 0x0, 0x10024 }, { 0x2e, 0xb71800, 0x10025 },
	{ 0x40, 0x1e0000, 0x1001c }, { 0x41, 0x1e, 0x10026 }, { 0x10, 0x1e0000, 0x1001c },
	{ 0x41, 0x1e, 0x10026 }, { 0x7, 0x0, 0x10013 }, { 0x29, 0x0, 0x10001 },
	{ 0x2a, 0x0, 0x10002 }, { 0x7, 0x0, 0x10013 }, { 0x20, 0x0, 0x10006 },
	{ 0x12, 0x0, 0x10007 }, { 0x36, 0x1, 0x10016 }, { 0x28, 0x0, 0x1000f },
};

static const u32 video_create[39] = {
	1, 1920, 1088, 0, 0, 0, 0, 9, 0x050002d0, 1, 0x10002, 0x46,
	[22] = 1, [30] = 0x32, [31] = 1, [33] = 0x48323634, [34] = 0x0042001f,
	[35] = 0x00d59f80, [37] = 1, [38] = 0x02d00500,
};

struct vccam {
	struct device *vc;
	struct mutex lock;
	bool open;
	u32 handle, create_cookie;
	bool live;			/* reply_lock */
	bool stopping;			/* reply_lock */
	unsigned int stop_tries;
	bool destroy_sent;
	u32 lost_cookie, orphan;
	bool lost_done;
	unsigned long lost_at;

	struct mutex call_lock;
	spinlock_t reply_lock;
	wait_queue_head_t wq;
	u32 cookie, want_cookie, want_cmd;
	bool got;
	u32 reply[RCAM_HDR / 4];

	u32 queue[FRAME_QUEUE];
	unsigned int head, tail;
	u32 width, height;

	struct work_struct work;
	struct vccam_view want;
	struct vccam_view view;
	bool registered;
	u32 element, index, shown;
	u32 stale;
	bool disp_failed;
	unsigned long remove_retry;
	u32 frames, nshown, lost;

	struct work_struct stio_work;
	struct {
		u8 type;
		u32 arg;
	} ev_q[EV_QUEUE];
	unsigned int ev_head, ev_tail;
	bool stio_armed;
	bool stio_busy;			/* reply_lock */
	u32 stio_token;
	u8 *scratch;
	u8 *anc;

	/* cap_lock covers the buffer and the bulk into it */
	struct mutex cap_lock;
	u8 *cap;
	u32 cap_len, cap_dropped;
	bool cap_open;
	int cap_err;
	u32 stio_end;
	bool end_ack_owed;
	unsigned long cap_last;

	/* ring_lock */
	bool video, recording, draining;
	struct mutex ring_lock;
	u8 *ring;
	u32 ring_head, ring_tail;
	u32 rec_bytes, rec_dropped;
	int rec_err;
	bool rec_stop_failed, rec_end;
};

static struct vccam cam;

static bool cam_running(void)
{
	return cam.handle && READ_ONCE(cam.live) && !READ_ONCE(cam.stopping);
}

static bool anc_bulk = true;
module_param(anc_bulk, bool, 0644);
MODULE_PARM_DESC(anc_bulk, "receive the makernote bulk before 0x51 = 0 (Symbian's); 0: only send 0x51");

#define REAR_STILL_FALLBACK	(2592 << 16 | 1944)
static unsigned int rear_still = 3264 << 16 | 2448;
module_param(rear_still, uint, 0644);
MODULE_PARM_DESC(rear_still, "rear camera still size, width << 16 | height");

static unsigned int capture_timeout = 60;
module_param(capture_timeout, uint, 0644);
MODULE_PARM_DESC(capture_timeout, "seconds a photo may take in all, however the stream trickles");

static int rcam_send(u32 cmd, u32 handle, u32 cookie, u32 res, u32 tag,
		     const u32 *payload, unsigned int n)
{
	__le32 m[RCAM_HDR / 4 + 40] = { 0 };
	unsigned int i;

	if (n > 40)
		return -E2BIG;
	m[0] = cpu_to_le32(handle);
	m[2] = cpu_to_le32(cookie);
	m[3] = cpu_to_le32(cmd);
	m[5] = cpu_to_le32(res);
	m[7] = cpu_to_le32(tag);
	m[8] = cpu_to_le32(4 * n);
	for (i = 0; i < n; i++)
		m[RCAM_HDR / 4 + i] = cpu_to_le32(payload[i]);
	return vc_client_msg(cam.vc, VC_FCC_RCAM, m, RCAM_HDR + 4 * n, NULL);
}

static int rcam_call(u32 cmd, u32 cookie, u32 w6, u32 w7, const u32 *payload,
		     unsigned int n, unsigned int timeout_ms, u32 *status)
{
	__le32 m[RCAM_HDR / 4 + 40] = { 0 };
	unsigned long flags;
	unsigned int i;
	int ret;

	mutex_lock(&cam.call_lock);
	spin_lock_irqsave(&cam.reply_lock, flags);
	cam.want_cookie = cookie;
	cam.want_cmd = cmd;
	cam.got = false;
	spin_unlock_irqrestore(&cam.reply_lock, flags);
	m[0] = cpu_to_le32(cam.handle);
	m[2] = cpu_to_le32(cookie);
	m[3] = cpu_to_le32(cmd);
	m[5] = cpu_to_le32(0x55667788);
	m[6] = cpu_to_le32(w6);
	m[7] = cpu_to_le32(w7);
	m[8] = cpu_to_le32(4 * n);
	for (i = 0; i < n; i++)
		m[RCAM_HDR / 4 + i] = cpu_to_le32(payload[i]);
	ret = vc_client_msg(cam.vc, VC_FCC_RCAM, m, RCAM_HDR + 4 * n, NULL);
	if (!ret && !wait_event_timeout(cam.wq, READ_ONCE(cam.got),
					msecs_to_jiffies(timeout_ms)))
		ret = -ETIMEDOUT;
	if (!ret)
		*status = cam.reply[4];
	mutex_unlock(&cam.call_lock);
	return ret;
}

static u32 next_cookie(void)
{
	if (!++cam.cookie)
		cam.cookie = 1;
	return cam.cookie;
}

/* in the listener: under reply_lock */
static void ev_queue(u8 type, u32 arg)
{
	unsigned int i;

	if (cam.ev_head - cam.ev_tail >= EV_QUEUE) {
		dev_err_ratelimited(cam.vc, "camera: STIO event queue full\n");
		return;
	}
	i = cam.ev_head++ % EV_QUEUE;
	cam.ev_q[i].type = type;
	cam.ev_q[i].arg = arg;
	cam.stio_busy = true;
}

static void stio_listen(const u8 *msg, u32 len)
{
	unsigned long flags;
	u32 op;

	if (len < STIO_HDR)
		return;
	op = get_unaligned_le32(msg + 8);
	if (READ_ONCE(cam.video))
		return;
	if (op != STIO_END && (op != STIO_PUSH || len < STIO_HDR + 4))
		return;
	spin_lock_irqsave(&cam.reply_lock, flags);
	ev_queue(op == STIO_END ? EV_END : EV_PUSH,
		 op == STIO_END ? 0 : get_unaligned_le32(msg + STIO_HDR));
	spin_unlock_irqrestore(&cam.reply_lock, flags);
	schedule_work(&cam.stio_work);
}

/* in the VC thread, under its client lock */
static void vccam_listen(void *ctx, u32 fourcc, const u8 *msg, u32 len)
{
	unsigned long flags;
	u32 cmd, i;

	if (fourcc == VC_FCC_STIO) {
		stio_listen(msg, len);
		return;
	}
	if (len < RCAM_HDR)
		return;
	cmd = get_unaligned_le32(msg + 0xc);
	if (cmd == RCAM_DATA && READ_ONCE(cam.video)) {
		u32 size, flags_w;

		if (len < RCAM_HDR + DATA_FLAGS + 4 ||
		    get_unaligned_le32(msg + RCAM_HDR + DATA_CMD) != DATA_VIDEO)
			return;
		size = get_unaligned_le32(msg + RCAM_HDR);
		flags_w = get_unaligned_le32(msg + RCAM_HDR + DATA_FLAGS);
		spin_lock_irqsave(&cam.reply_lock, flags);
		if (size)
			ev_queue(EV_VIDEO, size);
		if (flags_w & DATA_VIDEO_END)
			ev_queue(EV_VIDEO_END, 0);
		spin_unlock_irqrestore(&cam.reply_lock, flags);
		schedule_work(&cam.stio_work);
		return;
	}
	if (cmd == RCAM_DATA) {
		if (len >= RCAM_HDR + DATA_ANC_SIZE + 2 &&
		    get_unaligned_le32(msg + RCAM_HDR + DATA_CMD) == DATA_FRAME &&
		    get_unaligned_le16(msg + RCAM_HDR + DATA_ANC_SIZE)) {
			spin_lock_irqsave(&cam.reply_lock, flags);
			ev_queue(EV_ANC, get_unaligned_le16(msg + RCAM_HDR + DATA_ANC_SIZE));
			spin_unlock_irqrestore(&cam.reply_lock, flags);
			schedule_work(&cam.stio_work);
		}
		return;
	}
	if (cmd == RCAM_FRAME && len >= RCAM_HDR + 0x14) {
		spin_lock_irqsave(&cam.reply_lock, flags);
		if (!cam.live) {
			spin_unlock_irqrestore(&cam.reply_lock, flags);
			return;
		}
		if (cam.head - cam.tail < FRAME_QUEUE) {
			cam.queue[cam.head++ % FRAME_QUEUE] =
				get_unaligned_le32(msg + RCAM_HDR);
			cam.width = get_unaligned_le16(msg + RCAM_HDR + 0x10);
			cam.height = get_unaligned_le16(msg + RCAM_HDR + 0x12);
		} else {
			/* more than the VC has buffers: it broke the protocol */
			cam.lost++;
			dev_err_ratelimited(cam.vc, "camera: frame queue full, %u frames not returned\n",
					    cam.lost);
		}
		cam.frames++;
		spin_unlock_irqrestore(&cam.reply_lock, flags);
		schedule_work(&cam.work);
		return;
	}
	spin_lock_irqsave(&cam.reply_lock, flags);
	if (cmd == RCAM_CREATE && cam.lost_cookie &&
	    get_unaligned_le32(msg + 8) == cam.lost_cookie) {
		cam.orphan = get_unaligned_le32(msg + 0x10) ? 0 :
			     get_unaligned_le32(msg);
		cam.lost_done = true;
	}
	if (!cam.got && cmd == cam.want_cmd &&
	    get_unaligned_le32(msg + 8) == cam.want_cookie) {
		for (i = 0; i < RCAM_HDR / 4; i++)
			cam.reply[i] = get_unaligned_le32(msg + 4 * i);
		cam.got = true;
		wake_up(&cam.wq);
	}
	spin_unlock_irqrestore(&cam.reply_lock, flags);
}

static int disp(u32 cmd, const u32 *args, unsigned int n, u32 *reply)
{
	__le32 w[18];
	unsigned int i;

	if (n >= ARRAY_SIZE(w))
		return -E2BIG;
	w[0] = cpu_to_le32(cmd | (reply ? DISP_REPLY : 0));
	for (i = 0; i < n; i++)
		w[1 + i] = cpu_to_le32(args[i]);
	return vc_client_msg(cam.vc, VC_FCC_DISP, w, 4 * (n + 1), reply);
}

/* the driver keeps update notes nobody waits for: wait for ours */
static int disp_submit(u32 update)
{
	u32 a[2] = { update, 1 };
	__le32 u = cpu_to_le32(update);
	int ret = disp(DISP_SUBMIT, a, 2, NULL);

	return ret ? ret : vc_client_msg(cam.vc, VC_FCC_UPDH, &u, 4, NULL);
}

static void frame_release(u32 buffer)
{
	if (!buffer || !cam.handle)
		return;
	if (rcam_send(RCAM_RELEASE, cam.handle, cam.create_cookie, buffer, 0, NULL, 0) ||
	    rcam_send(RCAM_RELEASE, cam.handle, cam.create_cookie, buffer, 0, NULL, 0))
		dev_err_ratelimited(cam.vc, "camera: release of %#x failed\n", buffer);
}

/* only a removal the VC confirmed frees the buffers it shows */
static int element_remove(void)
{
	u32 a[2], update;
	int ret;

	if (!cam.element)
		return 0;
	a[0] = 1;
	ret = disp(DISP_UPDATE_START, a, 1, &update);
	if (ret)
		return ret;
	a[0] = update;
	a[1] = cam.element;
	ret = disp(DISP_ELEMENT_REMOVE, a, 2, NULL);
	if (!ret)
		ret = disp_submit(update);
	else
		disp_submit(update);
	if (ret)
		return ret;
	cam.element = 0;
	return 0;
}

static int element_add(u32 buffer)
{
	u32 reg[5] = { VF_SURFACE, 0xd0000000, 0, 640, 640 };
	u32 a[17], update, r;
	int ret;

	if (!cam.registered) {
		ret = disp(DISP_REGISTER, reg, 5, &r);
		if (ret)
			return ret;
		cam.registered = true;
	}
	a[0] = 1;
	ret = disp(DISP_UPDATE_START, a, 1, &update);
	if (ret)
		return ret;
	a[0] = update;
	a[1] = VF_SURFACE;
	a[2] = 0;
	a[3] = buffer;
	a[4] = vc_client_display(cam.vc);
	a[5] = cam.view.layer;
	a[6] = cam.view.x;
	a[7] = cam.view.y;
	a[8] = cam.view.w;
	a[9] = cam.view.h;
	a[10] = 0;
	a[11] = 0;
	a[12] = (cam.width ?: 640) << 16;
	a[13] = (cam.height ?: 480) << 16;
	a[14] = 1;			/* fixed alpha */
	a[15] = 0xff;
	a[16] = 0;
	ret = disp(DISP_GCE_ADD, a, 17, &cam.element);
	if (ret || cam.element == U32_MAX)
		cam.element = 0;
	cam.index = 0;
	if (disp_submit(update))
		return cam.element ? 1 : -EIO;
	return cam.element ? 0 : ret ?: -EIO;
}

static int frame_show(u32 buffer)
{
	u32 a[4], update;
	int ret;

	if (!cam.element)
		return element_add(buffer);
	a[0] = 1;
	ret = disp(DISP_UPDATE_START, a, 1, &update);
	if (ret)
		return ret;
	cam.index ^= 1;
	a[0] = update;
	a[1] = cam.element;
	a[2] = cam.index;
	a[3] = buffer;
	ret = disp(DISP_GCE_BUFFER, a, 4, NULL);
	if (ret)
		cam.index ^= 1;
	if (disp_submit(update))
		return ret ? -EIO : 1;
	return ret;
}

static void vccam_work(struct work_struct *w)
{
	struct vccam_view want;
	unsigned long flags;
	u32 buffer;
	int ret;

	spin_lock_irqsave(&cam.reply_lock, flags);
	want = cam.want;
	spin_unlock_irqrestore(&cam.reply_lock, flags);
	if (memcmp(&want, &cam.view, sizeof(want)) &&
	    time_after_eq(jiffies, cam.remove_retry)) {
		if (element_remove()) {
			/* the VC may still scan them: keep them, show nothing */
			dev_err_ratelimited(cam.vc, "camera: viewfinder removal failed\n");
			cam.disp_failed = true;
			cam.remove_retry = jiffies + HZ / 2;
		} else {
			frame_release(cam.stale);
			cam.stale = 0;
			if (!want.on) {
				frame_release(cam.shown);
				cam.shown = 0;
			}
			cam.disp_failed = false;
			cam.view = want;
		}
	}
	for (;;) {
		bool behind;

		spin_lock_irqsave(&cam.reply_lock, flags);
		if (cam.tail == cam.head || !cam.live) {
			cam.tail = cam.head;
			spin_unlock_irqrestore(&cam.reply_lock, flags);
			return;
		}
		buffer = cam.queue[cam.tail++ % FRAME_QUEUE];
		behind = cam.tail != cam.head;
		spin_unlock_irqrestore(&cam.reply_lock, flags);
		if (rcam_send(RCAM_HOLD, cam.handle, cam.create_cookie, buffer, 0, NULL, 0))
			dev_err_ratelimited(cam.vc, "camera: hold of %#x failed\n", buffer);
		if (behind) {
			frame_release(buffer);
			continue;
		}
		ret = cam.view.on && !cam.disp_failed ? frame_show(buffer) : -EAGAIN;
		if (ret < 0) {
			frame_release(buffer);
			continue;
		}
		if (ret > 0) {
			dev_err(cam.vc, "camera: viewfinder update failed\n");
			cam.disp_failed = true;
			cam.stale = cam.shown;
			cam.shown = buffer;
			continue;
		}
		frame_release(cam.shown);
		cam.shown = buffer;
		cam.nshown++;
	}
}

static void stio_msg(__le32 *m, u32 op, u32 arg)
{
	m[0] = cpu_to_le32(1);
	m[1] = cpu_to_le32(1);
	m[2] = cpu_to_le32(op);
	m[3] = cpu_to_le32(++cam.stio_token);
	m[4] = cpu_to_le32(4);
	m[5] = cpu_to_le32(arg);
}

static int stio_send(u32 op, u32 arg)
{
	__le32 m[6];

	stio_msg(m, op, arg);
	return vc_client_msg(cam.vc, VC_FCC_STIO, m, sizeof(m), NULL);
}

static int stio_open(void)
{
	__le32 m[5] = { cpu_to_le32(1), cpu_to_le32(1), cpu_to_le32(STIO_OPEN),
			cpu_to_le32(++cam.stio_token) };

	return vc_client_msg(cam.vc, VC_FCC_STIO, m, sizeof(m), NULL);
}

static void stio_fail(int err)
{
	mutex_lock(&cam.cap_lock);
	if (cam.cap_open && !cam.cap_err)
		cam.cap_err = err;
	mutex_unlock(&cam.cap_lock);
	wake_up(&cam.wq);
}

static int set_prop_tag(u32 key, u32 value, u32 tag)
{
	u32 kv[2] = { key, value }, st;
	int ret = rcam_call(RCAM_SET_PROP, next_cookie(), 0, tag, kv, 2, 1000, &st);

	return ret ?: st ? -EIO : 0;
}

static int set_prop(u32 key, u32 value)
{
	return set_prop_tag(key, value, 0);
}

/* the VC waits for the 0x51 even after a failed bulk */
static void anc_fetch(u32 size)
{
	u8 *buf = size <= ANC_MAX ? cam.anc : kvmalloc(size, GFP_KERNEL);
	int ret = 0, done;

	if (anc_bulk)
		ret = buf ? vc_client_bulk_rx(cam.vc, VC_FCC_RCAM, NULL, 0, buf, size) : -ENOMEM;
	if (buf != cam.anc)
		kvfree(buf);
	if (ret < 0) {
		dev_err(cam.vc, "camera: makernote bulk %u -> %d\n", size, ret);
		stio_fail(ret);
	}
	done = set_prop(PROP_ANC_DONE, 0);
	if (done) {
		dev_err(cam.vc, "camera: makernote done -> %d\n", done);
		stio_fail(done);
	}
}

/* op 1 after every bulk, also a failed one: it is streamio's abort too */
static void ring_put(const u8 *p, u32 n)
{
	u32 at, first;

	mutex_lock(&cam.ring_lock);
	if (!cam.recording && !cam.draining) {
		mutex_unlock(&cam.ring_lock);
		return;
	}
	/* a chunk is kept whole or not at all: a cut NAL breaks the decoder anyway */
	if (VIDEO_RING - (cam.ring_head - cam.ring_tail) < n) {
		cam.rec_dropped += n;
		mutex_unlock(&cam.ring_lock);
		return;
	}
	at = cam.ring_head % VIDEO_RING;
	first = min(n, VIDEO_RING - at);
	memcpy(cam.ring + at, p, first);
	memcpy(cam.ring, p + first, n - first);
	cam.ring_head += n;
	mutex_unlock(&cam.ring_lock);
	wake_up(&cam.wq);
}

static void video_chunk(u32 size)
{
	__le32 m[6];
	int ret;

	if (READ_ONCE(cam.rec_err))
		return;
	if (size > STIO_CHUNK) {
		dev_err(cam.vc, "camera: video chunk of %u bytes\n", size);
		cam.rec_err = -EPROTO;
		wake_up(&cam.wq);
		return;
	}
	stio_msg(m, STIO_READ, size);
	ret = vc_client_bulk_rx(cam.vc, VC_FCC_STIO, m, sizeof(m), cam.scratch, size);
	if (ret < 0) {
		dev_err(cam.vc, "camera: video chunk %u -> %d\n", size, ret);
		cam.rec_err = ret;
		wake_up(&cam.wq);
		return;
	}
	ring_put(cam.scratch, ret);
}

static void stio_chunk(u32 size)
{
	u8 *to;
	int ret;

	if (!size || size > STIO_CHUNK) {
		dev_warn(cam.vc, "camera: STIO chunk of %u bytes\n", size);
		stio_send(STIO_DONE, 0);
		cam.stio_armed = false;
		stio_fail(-EPROTO);
		return;
	}
	if (!cam.stio_armed) {
		cam.stio_armed = !stio_send(STIO_READ, size);
		if (!cam.stio_armed)
			stio_fail(-EIO);
		return;
	}
	cam.stio_armed = false;
	mutex_lock(&cam.cap_lock);
	to = cam.cap_open && !cam.stio_end && cam.cap_len + size <= CAPTURE_MAX ?
		cam.cap + cam.cap_len : NULL;
	ret = vc_client_bulk_rx(cam.vc, VC_FCC_STIO, NULL, 0, to ?: cam.scratch, size);
	if (ret >= 0 && to)
		cam.cap_len += ret;
	else if (ret >= 0 && cam.cap_open && !cam.stio_end)
		cam.cap_dropped += ret;
	mutex_unlock(&cam.cap_lock);
	stio_send(STIO_DONE, 0);
	if (ret < 0) {
		dev_err(cam.vc, "camera: STIO bulk %u -> %d\n", size, ret);
		stio_fail(ret);
	}
}

static void stio_work(struct work_struct *w)
{
	unsigned long flags;
	u32 arg;
	u8 type;

	for (;;) {
		spin_lock_irqsave(&cam.reply_lock, flags);
		if (cam.ev_tail == cam.ev_head) {
			cam.stio_busy = cam.stio_armed;
			spin_unlock_irqrestore(&cam.reply_lock, flags);
			wake_up(&cam.wq);
			return;
		}
		type = cam.ev_q[cam.ev_tail % EV_QUEUE].type;
		arg = cam.ev_q[cam.ev_tail++ % EV_QUEUE].arg;
		spin_unlock_irqrestore(&cam.reply_lock, flags);
		if (type == EV_PUSH) {
			stio_chunk(arg);
		} else if (type == EV_ANC) {
			anc_fetch(arg);
		} else if (type == EV_VIDEO) {
			video_chunk(arg);
		} else if (type == EV_VIDEO_END) {
			WRITE_ONCE(cam.rec_end, true);
		} else {
			bool now;

			cam.stio_armed = false;
			spin_lock_irqsave(&cam.reply_lock, flags);
			cam.stio_end++;
			/* without op 1 after a stream's op 3 the VC never starts the thumbnail and stops answering RCAM */
			now = cam.stio_end == 1 || !READ_ONCE(cam.cap_open);
			if (!now)
				cam.end_ack_owed = true;
			spin_unlock_irqrestore(&cam.reply_lock, flags);
			if (now)
				stio_send(STIO_DONE, 0);
		}
		WRITE_ONCE(cam.cap_last, jiffies);
		wake_up(&cam.wq);
	}
}

static bool capture_quiet(void)
{
	return READ_ONCE(cam.cap_err) || !READ_ONCE(cam.stio_busy);
}

/* 0x44 needs the burst's tag, else the VC stalls at the thumbnail */
static int vccam_capture(struct vccam_capture *c)
{
	u32 thumb[2] = { PROP_THUMB, 0xa00078 }, st;
	unsigned long flags, image_end = 0, deadline;
	bool image_done = false, stale;
	int ret;

	if (!cam_running())
		return -ENODEV;
	if (cam.video)
		return -EBUSY;
	wait_event_timeout(cam.wq, !READ_ONCE(cam.stio_busy), 2 * HZ);
	flush_work(&cam.stio_work);
	/* an asked-for chunk that never came: its op 5 would be taken for this photo's push */
	spin_lock_irqsave(&cam.reply_lock, flags);
	stale = cam.stio_armed && cam.ev_head == cam.ev_tail;
	if (stale) {
		cam.stio_armed = false;
		cam.stio_busy = false;
	}
	spin_unlock_irqrestore(&cam.reply_lock, flags);
	if (stale) {
		dev_warn(cam.vc, "camera: an STIO chunk asked for never came; aborted\n");
		stio_send(STIO_DONE, 0);
	}
	mutex_lock(&cam.cap_lock);
	if (!cam.cap)
		cam.cap = vmalloc(CAPTURE_MAX);
	if (!cam.cap) {
		mutex_unlock(&cam.cap_lock);
		return -ENOMEM;
	}
	cam.cap_len = 0;
	cam.cap_dropped = 0;
	cam.cap_err = 0;
	cam.cap_last = jiffies;
	spin_lock_irqsave(&cam.reply_lock, flags);
	cam.stio_end = 0;
	cam.end_ack_owed = false;
	spin_unlock_irqrestore(&cam.reply_lock, flags);
	cam.cap_open = true;
	mutex_unlock(&cam.cap_lock);
	ret = rcam_call(RCAM_SET_PROP, next_cookie(), 0, 0x10012, thumb, 2, 1000, &st);
	if (!ret && st)
		ret = -EIO;
	if (!ret)
		ret = set_prop(PROP_CAPTURE, 0x80000001);
	deadline = jiffies + max(capture_timeout, 1u) * HZ;
	while (!ret) {
		wait_event_timeout(cam.wq, capture_quiet(), HZ / 10);
		if (READ_ONCE(cam.cap_err))
			break;
		if (!READ_ONCE(cam.stio_busy) && READ_ONCE(cam.stio_end) >= 2)
			break;
		if (!READ_ONCE(cam.stio_busy) && READ_ONCE(cam.stio_end)) {
			if (!image_done) {
				image_done = true;
				image_end = jiffies;
			} else if (time_after(jiffies, image_end + HZ)) {
				break;
			}
		}
		if (time_after(jiffies, READ_ONCE(cam.cap_last) + 15 * HZ) ||
		    time_after(jiffies, deadline)) {
			dev_err(cam.vc, "camera: capture: %u bytes, %u streams, no end\n",
				READ_ONCE(cam.cap_len), READ_ONCE(cam.stio_end));
			ret = -ETIMEDOUT;
		}
	}
	mutex_lock(&cam.cap_lock);
	cam.cap_open = false;
	if (!ret && cam.cap_err) {
		dev_err(cam.vc, "camera: capture: stream failed (%d) at %u bytes\n",
			cam.cap_err, cam.cap_len);
		ret = cam.cap_err;
	}
	if (cam.cap_dropped)
		dev_warn(cam.vc, "camera: capture: %u bytes dropped\n", cam.cap_dropped);
	c->size = cam.cap_len;
	mutex_unlock(&cam.cap_lock);
	if (set_prop(PROP_RESOURCES, 2) || set_prop(PROP_RESOURCES, 1))
		dev_err(cam.vc, "camera: 0x50 = 2, 1 after the capture refused\n");
	spin_lock_irqsave(&cam.reply_lock, flags);
	stale = cam.end_ack_owed;
	cam.end_ack_owed = false;
	spin_unlock_irqrestore(&cam.reply_lock, flags);
	if (stale)
		stio_send(STIO_DONE, 0);
	return ret ?: c->size ? 0 : -EIO;
}

static int set_view(const struct vccam_view *v)
{
	unsigned long flags;

	spin_lock_irqsave(&cam.reply_lock, flags);
	if (v->on && (!cam.live || cam.stopping)) {
		spin_unlock_irqrestore(&cam.reply_lock, flags);
		return -ENODEV;
	}
	cam.want = *v;
	spin_unlock_irqrestore(&cam.reply_lock, flags);
	schedule_work(&cam.work);
	flush_work(&cam.work);
	return !v->on && cam.element ? -EBUSY : 0;
}

static int view_off(void)
{
	struct vccam_view off = { 0 };
	int i, ret = 0;

	for (i = 0; i < 3; i++) {
		ret = set_view(&off);
		if (!ret)
			break;
		msleep(500);
	}
	return ret;
}

static int vccam_open_service(u32 fourcc, u32 flags)
{
	__le32 m[2] = { cpu_to_le32(fourcc), cpu_to_le32(flags) };

	return vc_client_msg(cam.vc, VC_FCC_CTRL, m, sizeof(m), NULL);
}

static int video_start(void)
{
	int ret;

	if (!cam_running() || !cam.video)
		return -ENODEV;
	if (cam.recording || cam.draining)
		return -EBUSY;
	mutex_lock(&cam.ring_lock);
	cam.ring_head = 0;
	cam.ring_tail = 0;
	cam.rec_bytes = 0;
	cam.rec_dropped = 0;
	cam.rec_err = 0;
	cam.rec_end = false;
	cam.recording = true;
	mutex_unlock(&cam.ring_lock);
	vc_client_poll(cam.vc, POLL_RECORD);
	ret = set_prop(PROP_PREPARE, 0) ?: set_prop_tag(PROP_RECORD, 1, 0x10028);
	if (ret) {
		vc_client_poll(cam.vc, POLL_VIEW);
		dev_err(cam.vc, "camera: record start -> %d\n", ret);
		mutex_lock(&cam.ring_lock);
		cam.recording = false;
		mutex_unlock(&cam.ring_lock);
		wake_up(&cam.wq);
	}
	return ret;
}

static bool video_quiet(void)
{
	return !READ_ONCE(cam.stio_busy) &&
	       time_after(jiffies, READ_ONCE(cam.cap_last) + VIDEO_QUIET);
}

static void video_settle(unsigned int ms)
{
	unsigned long end = jiffies + msecs_to_jiffies(ms);

	while (!(READ_ONCE(cam.rec_end) && !READ_ONCE(cam.stio_busy)) && !video_quiet() &&
	       time_before(jiffies, end))
		msleep(20);
}

static int video_stop(void)
{
	static const u32 stop[2] = { PROP_VIDEO_STOP, 0xd };
	int ret;

	if (!cam.recording && !cam.rec_stop_failed)
		return 0;
	mutex_lock(&cam.ring_lock);
	cam.recording = false;
	cam.draining = true;
	mutex_unlock(&cam.ring_lock);
	ret = set_prop_tag(PROP_RECORD, 0, 0x10028);
	WRITE_ONCE(cam.cap_last, jiffies);
	video_settle(3000);
	/* it doersnt answers 0x3a for some reason */
	if (rcam_send(RCAM_SET_PROP, cam.handle, next_cookie(), 0, 0, stop, 2) ||
	    set_prop_tag(PROP_RECORD, 0, 0x10028))
		ret = ret ?: -EIO;
	video_settle(1000);
	flush_work(&cam.stio_work);
	mutex_lock(&cam.ring_lock);
	cam.draining = false;
	mutex_unlock(&cam.ring_lock);
	wake_up(&cam.wq);
	cam.rec_stop_failed = ret;
	vc_client_poll(cam.vc, POLL_VIEW);
	if (ret)
		dev_err(cam.vc, "camera: record stop -> %d\n", ret);
	return ret;
}

/* without cam.lock: a stop runs while the reader drains */
static ssize_t video_read(char __user *buf, size_t n)
{
	u32 avail, at, first;
	ssize_t ret;

	if (wait_event_interruptible(cam.wq, cam.ring_head != READ_ONCE(cam.ring_tail) ||
				     (!READ_ONCE(cam.recording) && !READ_ONCE(cam.draining)) ||
				     READ_ONCE(cam.rec_err)))
		return -ERESTARTSYS;
	mutex_lock(&cam.ring_lock);
	avail = cam.ring_head - cam.ring_tail;
	if (!avail) {
		ret = cam.rec_err;
		mutex_unlock(&cam.ring_lock);
		return ret;
	}
	n = min_t(size_t, n, avail);
	at = cam.ring_tail % VIDEO_RING;
	first = min_t(u32, n, VIDEO_RING - at);
	if (copy_to_user(buf, cam.ring + at, first) ||
	    copy_to_user(buf + first, cam.ring, n - first)) {
		mutex_unlock(&cam.ring_lock);
		return -EFAULT;
	}
	cam.ring_tail += n;
	cam.rec_bytes += n;
	mutex_unlock(&cam.ring_lock);
	return n;
}

static void vccam_reset(void)
{
	unsigned long flags;

	vc_client_poll(cam.vc, 0);
	spin_lock_irqsave(&cam.reply_lock, flags);
	cam.live = false;
	cam.stopping = false;
	cam.head = 0;
	cam.tail = 0;
	cam.ev_head = 0;
	cam.ev_tail = 0;
	cam.stio_busy = false;
	spin_unlock_irqrestore(&cam.reply_lock, flags);
	cam.stio_armed = false;
	mutex_lock(&cam.ring_lock);
	cam.recording = false;
	cam.draining = false;
	mutex_unlock(&cam.ring_lock);
	cam.video = false;
	cam.rec_stop_failed = false;
	cam.stop_tries = 0;
	cam.destroy_sent = false;
	cam.end_ack_owed = false;
	cam.remove_retry = jiffies;
	wake_up(&cam.wq);
	WARN_ON(cam.element);
	if (cam.shown || cam.stale)
		dev_warn(cam.vc, "camera: buffers %#x %#x still on the display\n",
			 cam.shown, cam.stale);
	cam.shown = 0;
	cam.stale = 0;
}

/* Symbian's order: recording off, element gone, 0x52 = 1, then the destroy */
static int vccam_stop(void)
{
	unsigned long flags;
	int ret;
	u32 st;

	if (!cam.handle)
		return 0;
	spin_lock_irqsave(&cam.reply_lock, flags);
	cam.stopping = true;
	spin_unlock_irqrestore(&cam.reply_lock, flags);
	/* the VC took the stop before a destroy that timed out: resending it only gets it refused */
	if (cam.destroy_sent)
		goto destroy;
	ret = video_stop();
	if (view_off()) {
		dev_err(cam.vc, "camera: the viewfinder element is still shown; camera %#x kept\n",
			cam.handle);
		return -EBUSY;
	}
	if (set_prop(PROP_STOP, 1) && set_prop(PROP_STOP, 1)) {
		dev_err(cam.vc, "camera: stop property refused\n");
		ret = ret ?: -EIO;
	}
	/* without these a destroy after a photo times out */
	if (!ret && (set_prop(PROP_STILL, 0) || set_prop(PROP_RESOURCES, 1)))
		dev_warn(cam.vc, "camera: 0x4f = 0 / 0x50 = 1 refused before the destroy\n");
	if (ret && ++cam.stop_tries < STOP_TRIES) {
		dev_err(cam.vc, "camera: stop %u of %u failed (%d); camera %#x kept\n",
			cam.stop_tries, STOP_TRIES, ret, cam.handle);
		return -EBUSY;
	}
	if (ret)
		dev_warn(cam.vc, "camera: destroying %#x after %u failed stops\n",
			 cam.handle, cam.stop_tries);
	msleep(100);
destroy:
	flush_work(&cam.work);
	flush_work(&cam.stio_work);
	ret = rcam_call(RCAM_DESTROY, next_cookie(), 0, 0, NULL, 0, 5000, &st);
	if (ret || st) {
		dev_err(cam.vc, "camera: destroy %#x -> %d, status %u\n",
			cam.handle, ret, st);
		cam.destroy_sent = ret == -ETIMEDOUT;
		return ret ?: -EIO;
	}
	cam.destroy_sent = false;
	spin_lock_irqsave(&cam.reply_lock, flags);
	cam.live = false;
	spin_unlock_irqrestore(&cam.reply_lock, flags);
	flush_work(&cam.work);
	cam.handle = 0;
	vccam_reset();
	return 0;
}

static int vccam_reap(void)
{
	unsigned long flags;
	bool done;
	u32 orphan;

	if (!cam.lost_cookie)
		return 0;
	spin_lock_irqsave(&cam.reply_lock, flags);
	done = cam.lost_done;
	orphan = cam.orphan;
	spin_unlock_irqrestore(&cam.reply_lock, flags);
	/* a minute without its reply: the VC will not send one any more */
	if (!done && time_before(jiffies, cam.lost_at + 60 * HZ))
		return -EBUSY;
	if (!done)
		dev_warn(cam.vc, "camera: the lost create never answered; starting anyway\n");
	spin_lock_irqsave(&cam.reply_lock, flags);
	cam.lost_cookie = 0;
	cam.orphan = 0;
	spin_unlock_irqrestore(&cam.reply_lock, flags);
	cam.handle = orphan;
	return vccam_stop() ? -EBUSY : 0;
}

static int vccam_start(struct vccam_start *s)
{
	static const u32 boot[7] = { 8 };
	const struct vccam_prop_init *props;
	u32 c[33] = { 1 }, st, i, n, which = s->camera & ~VCCAM_VIDEO;
	bool video = s->camera & VCCAM_VIDEO;
	unsigned long flags;
	int ret;

	if (which > VCCAM_FRONT)
		return -EINVAL;
	if (video && which != VCCAM_REAR)
		return -EOPNOTSUPP;
	if (video && !cam.ring) {
		cam.ring = vmalloc(VIDEO_RING);
		if (!cam.ring)
			return -ENOMEM;
	}
	if (cam.handle && (!READ_ONCE(cam.stopping) || vccam_stop()))
		return -EBUSY;
	ret = vccam_reap();
	if (ret)
		return ret;
	vccam_reset();
	ret = vc_client_fsys(cam.vc);
	if (!ret)
		ret = vccam_open_service(VC_FCC_RCAM, 0x18);
	if (!ret)
		ret = vccam_open_service(VC_FCC_STIO, 0x1c);
	if (ret)
		return ret;
	ret = rcam_call(RCAM_BOOT, 0, 0x11112222, 0x33334444, boot, 7, 1000, &st);
	if (ret)
		return ret;

	c[1] = 640;
	c[2] = 480;
	c[3] = 640;
	c[4] = 480;
	c[5] = 1;
	c[6] = which;
	c[7] = 9;
	c[8] = which == VCCAM_REAR ? rear_still : 640 << 16 | 480;
	c[10] = 0x10002;
	c[11] = 0x46;
	c[12] = 2;
	c[13] = 2;
	c[14] = 0x14;
	c[15] = 0xea8080;
	c[16] = 0xea8080;
	c[17] = 1;
	c[18] = 0x903522;
	c[19] = 0x903522;
	c[20] = 0x515af0;
	c[21] = 0x515af0;
	c[22] = 1;
	c[30] = 0x32;
	c[31] = 1;
retry:
	cam.handle = 0;
	cam.create_cookie = next_cookie();
	ret = rcam_call(RCAM_CREATE, cam.create_cookie, 0, 0, video ? video_create : c,
			video ? ARRAY_SIZE(video_create) : ARRAY_SIZE(c), 30000, &st);
	if (!ret && st == 2 && !video && which == VCCAM_REAR && c[8] != REAR_STILL_FALLBACK) {
		dev_warn(cam.vc, "camera: no VC memory for %ux%u stills, %ux%u\n", c[8] >> 16,
			 c[8] & 0xffff, REAR_STILL_FALLBACK >> 16, REAR_STILL_FALLBACK & 0xffff);
		c[8] = REAR_STILL_FALLBACK;
		goto retry;
	}
	if (ret == -ETIMEDOUT) {
		/* the VC may still finish it: the next start destroys that one */
		spin_lock_irqsave(&cam.reply_lock, flags);
		cam.lost_cookie = cam.create_cookie;
		cam.lost_done = cam.got;
		cam.orphan = cam.got && !cam.reply[4] ? cam.reply[0] : 0;
		cam.lost_at = jiffies;
		spin_unlock_irqrestore(&cam.reply_lock, flags);
		dev_err(cam.vc, "camera: create %u timed out\n", which);
		return ret;
	}
	if (ret)
		return ret;
	if (st || !cam.reply[0]) {
		dev_err(cam.vc, "camera: create %u -> status %u\n", which, st);
		return st == 2 ? -EBUSY : -EIO;
	}
	cam.handle = cam.reply[0];
	cam.video = video;
	cam.frames = 0;
	cam.nshown = 0;
	vc_client_poll(cam.vc, POLL_VIEW);
	spin_lock_irqsave(&cam.reply_lock, flags);
	cam.live = true;
	spin_unlock_irqrestore(&cam.reply_lock, flags);

	if (video) {
		ret = stio_open();
		if (ret) {
			dev_err(cam.vc, "camera: stream open -> %d\n", ret);
			vccam_stop();
			return ret;
		}
	}
	props = video ? video_props : which == VCCAM_REAR ? rear_props : front_props;
	n = video ? ARRAY_SIZE(video_props) :
	    which == VCCAM_REAR ? ARRAY_SIZE(rear_props) : ARRAY_SIZE(front_props);
	for (i = 0; i < n; i++) {
		u32 kv[2] = { props[i].key, props[i].value };

		if (kv[0] == 0x13 && which == VCCAM_REAR && !video)
			kv[1] = c[8];

		ret = rcam_call(RCAM_SET_PROP, next_cookie(), 0, props[i].tag, kv,
				2, 1000, &st);
		if (ret || st) {
			dev_err(cam.vc, "camera: property %#x -> %d, status %u\n",
				kv[0], ret, st);
			vccam_stop();
			return ret ?: -EIO;
		}
	}
	s->handle = cam.handle;
	dev_info(cam.vc, "camera: %s%s camera %#x running\n",
		 which == VCCAM_REAR ? "rear" : "front", video ? " video" : "", cam.handle);
	return 0;
}

static long vccam_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	void __user *p = (void __user *)arg;
	struct vccam_start start;
	struct vccam_stats stats;
	struct vccam_prop prop;
	struct vccam_view view;
	struct vccam_capture capture = { 0 };
	struct vccam_record rec;
	u32 st;
	long ret = 0;

	if (cmd == VCCAM_IOC_VIEW) {
		if (copy_from_user(&view, p, sizeof(view)))
			return -EFAULT;
		if (view.on && (!view.w || !view.h || view.w > 2048 || view.h > 2048))
			return -EINVAL;
		view.on = !!view.on;
		return set_view(&view);
	}
	mutex_lock(&cam.lock);
	switch (cmd) {
	case VCCAM_IOC_START:
		ret = -EFAULT;
		if (copy_from_user(&start, p, sizeof(start)))
			break;
		ret = vccam_start(&start);
		if (!ret && copy_to_user(p, &start, sizeof(start)))
			ret = -EFAULT;
		break;
	case VCCAM_IOC_PROP:
		ret = -EFAULT;
		if (copy_from_user(&prop, p, sizeof(prop)))
			break;
		ret = -ENODEV;
		if (!cam_running())
			break;
		ret = rcam_call(RCAM_SET_PROP, next_cookie(), 0, 0, &prop.key, 2,
				1000, &st);
		if (!ret && st)
			ret = -EIO;
		break;
	case VCCAM_IOC_STOP:
		ret = vccam_stop();
		break;
	case VCCAM_IOC_CAPTURE:
		ret = vccam_capture(&capture);
		if (!ret && copy_to_user(p, &capture, sizeof(capture)))
			ret = -EFAULT;
		break;
	case VCCAM_IOC_RECORD:
		ret = -EFAULT;
		if (copy_from_user(&rec, p, sizeof(rec)))
			break;
		ret = rec.on ? video_start() : video_stop();
		rec.bytes = READ_ONCE(cam.rec_bytes);
		rec.dropped = READ_ONCE(cam.rec_dropped);
		if (copy_to_user(p, &rec, sizeof(rec)))
			ret = -EFAULT;
		break;
	case VCCAM_IOC_STATS:
		stats.frames = cam.frames;
		stats.shown = cam.nshown;
		stats.width = cam.width;
		stats.height = cam.height;
		ret = copy_to_user(p, &stats, sizeof(stats)) ? -EFAULT : 0;
		break;
	default:
		ret = -ENOTTY;
	}
	mutex_unlock(&cam.lock);
	return ret;
}

static ssize_t vccam_read(struct file *f, char __user *buf, size_t n,
			  loff_t *pos)
{
	ssize_t ret;

	if (READ_ONCE(cam.video))
		return video_read(buf, n);
	mutex_lock(&cam.lock);
	mutex_lock(&cam.cap_lock);
	ret = cam.cap ? simple_read_from_buffer(buf, n, pos, cam.cap, cam.cap_len) : 0;
	mutex_unlock(&cam.cap_lock);
	mutex_unlock(&cam.lock);
	return ret;
}

static int vccam_fopen(struct inode *inode, struct file *f)
{
	int ret = 0;

	mutex_lock(&cam.lock);
	if (cam.open)
		ret = -EBUSY;
	cam.open = !ret;
	mutex_unlock(&cam.lock);
	return ret;
}

static int vccam_frelease(struct inode *inode, struct file *f)
{
	mutex_lock(&cam.lock);
	vccam_stop();
	flush_work(&cam.stio_work);
	mutex_lock(&cam.cap_lock);
	vfree(cam.cap);
	cam.cap = NULL;
	cam.cap_len = 0;
	cam.cap_open = false;
	mutex_unlock(&cam.cap_lock);
	vfree(cam.ring);
	cam.ring = NULL;
	cam.open = false;
	mutex_unlock(&cam.lock);
	return 0;
}

static const struct file_operations vccam_fops = {
	.owner = THIS_MODULE,
	.open = vccam_fopen,
	.release = vccam_frelease,
	.read = vccam_read,
	.unlocked_ioctl = vccam_ioctl,
	.llseek = default_llseek,
};

static struct miscdevice vccam_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "vc-camera",
	.fops = &vccam_fops,
	.mode = 0666,
};

static int __init vccam_init(void)
{
	int ret;

	cam.vc = vc_client_get();
	if (!cam.vc)
		return -EAGAIN;
	mutex_init(&cam.lock);
	mutex_init(&cam.call_lock);
	mutex_init(&cam.cap_lock);
	mutex_init(&cam.ring_lock);
	spin_lock_init(&cam.reply_lock);
	init_waitqueue_head(&cam.wq);
	INIT_WORK(&cam.work, vccam_work);
	INIT_WORK(&cam.stio_work, stio_work);
	cam.scratch = vmalloc(STIO_CHUNK);
	cam.anc = kmalloc(ANC_MAX, GFP_KERNEL);
	if (!cam.scratch || !cam.anc) {
		vfree(cam.scratch);
		kfree(cam.anc);
		put_device(cam.vc);
		return -ENOMEM;
	}
	vc_client_listen(cam.vc, vccam_listen, &cam);
	ret = misc_register(&vccam_misc);
	if (ret) {
		vc_client_listen(cam.vc, NULL, NULL);
		vfree(cam.scratch);
		kfree(cam.anc);
		put_device(cam.vc);
	}
	return ret;
}

static void __exit vccam_exit(void)
{
	misc_deregister(&vccam_misc);
	mutex_lock(&cam.lock);
	vccam_stop();
	mutex_unlock(&cam.lock);
	vc_client_listen(cam.vc, NULL, NULL);
	vc_client_poll(cam.vc, 0);
	cancel_work_sync(&cam.work);
	cancel_work_sync(&cam.stio_work);
	vfree(cam.cap);
	vfree(cam.ring);
	vfree(cam.scratch);
	kfree(cam.anc);
	put_device(cam.vc);
}

module_init(vccam_init);
module_exit(vccam_exit);
MODULE_DESCRIPTION("Nokia E6 cameras through the BCM2727 VideoCore");
MODULE_LICENSE("GPL");
