/* SPDX-License-Identifier: GPL-2.0-only */
/* the VideoCore driver's interface for client modules (vc-camera.c) */
#ifndef RAPUYAMA_VIDEOCORE_H
#define RAPUYAMA_VIDEOCORE_H

#include <linux/types.h>

struct device;

#define VC_FOURCC(a, b, c, d) ((a) | (b) << 8 | (c) << 16 | (d) << 24)
#define VC_FCC_CTRL VC_FOURCC('C', 'T', 'R', 'L')
#define VC_FCC_DISP VC_FOURCC('D', 'I', 'S', 'P')
#define VC_FCC_UPDH VC_FOURCC('U', 'P', 'D', 'H')
#define VC_FCC_RCAM VC_FOURCC('R', 'C', 'A', 'M')
#define VC_FCC_STIO VC_FOURCC('S', 'T', 'I', 'O')

struct device *vc_client_get(void);
/* DISP with reply set waits for the VC's answer, UPDH until that display update is done */
int vc_client_msg(struct device *dev, u32 fourcc, const void *msg, u32 len,
		  u32 *reply);
int vc_client_bulk_rx(struct device *dev, u32 fourcc, const void *msg, u32 len,
		      void *buf, u32 size);
/* RCAM and STIO messages from the VC, called in the VC thread: must not sleep */
void vc_client_listen(struct device *dev,
		      void (*fn)(void *ctx, u32 fourcc, const u8 *msg, u32 len),
		      void *ctx);
u32 vc_client_display(struct device *dev);
int vc_client_fsys(struct device *dev);
void vc_client_poll(struct device *dev, unsigned int ms);

#endif
