/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/* /dev/vc-camera: the Nokia E6 cameras behind the BCM2727 VideoCore */
#ifndef _UAPI_LINUX_RAPUYAMA_VC_CAMERA_H
#define _UAPI_LINUX_RAPUYAMA_VC_CAMERA_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define VCCAM_REAR	0
#define VCCAM_FRONT	1
#define VCCAM_VIDEO	0x100	/* | VCCAM_REAR: the video camera, 1280x720 H.264 */

#define VCCAM_PROP_ZOOM	0x19	/* 16.16, 0x10000 = 1x */
#define VCCAM_PROP_NIGHT	0x20
#define VCCAM_PROP_FLASH	0x28	/* 0 off, 2 on, 3 with night mode */
#define VCCAM_PROP_QUALITY	0x45

struct vccam_start {
	__u32 camera;
	__u32 handle;
};

struct vccam_prop {
	__u32 key;
	__u32 value;
};

struct vccam_view {
	__s32 x, y;
	__u32 w, h;
	__s32 layer;
	__u32 on;
};

struct vccam_capture {
	__u32 size;
};

struct vccam_record {
	__u32 on;
	__u32 bytes;
	__u32 dropped;
};

struct vccam_stats {
	__u32 frames;
	__u32 shown;
	__u32 width, height;
};

#define VCCAM_IOC_START	_IOWR('C', 1, struct vccam_start)
#define VCCAM_IOC_PROP	_IOW('C', 2, struct vccam_prop)
#define VCCAM_IOC_VIEW	_IOW('C', 3, struct vccam_view)
#define VCCAM_IOC_STOP	_IO('C', 4)
#define VCCAM_IOC_STATS	_IOR('C', 5, struct vccam_stats)
/* waits until the VC has sent the photo; read() from offset 0 then gives the JPEG */
#define VCCAM_IOC_CAPTURE _IOR('C', 6, struct vccam_capture)
/* while recording, read() blocks for the H.264 stream; after a stop it returns the rest, then 0 */
#define VCCAM_IOC_RECORD _IOWR('C', 7, struct vccam_record)

#endif
