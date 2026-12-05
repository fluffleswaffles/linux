/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Replies the VC still owes for timed-out requests: DISP, KHRN and BFMX
 * replies carry no sequence, so one within the window after a timeout is
 * the late one and is dropped.
 */
#ifndef RAPUYAMA_VC_LATE_H
#define RAPUYAMA_VC_LATE_H

#ifdef __KERNEL__
#include <linux/jiffies.h>
#include <linux/types.h>
#endif

struct vc_late {
	unsigned int owed;
	unsigned long until;
};

static inline void vc_late_expire(struct vc_late *l, unsigned long now)
{
	if (l->owed && time_after(now, l->until))
		l->owed = 0;
}

static inline void vc_late_owe(struct vc_late *l, unsigned long now,
			       unsigned long window)
{
	vc_late_expire(l, now);
	l->owed++;
	l->until = now + window;
}

static inline bool vc_late_take(struct vc_late *l, unsigned long now)
{
	vc_late_expire(l, now);
	if (!l->owed)
		return false;
	l->owed--;
	return true;
}

static inline bool vc_late_pending(struct vc_late *l, unsigned long now)
{
	vc_late_expire(l, now);
	return l->owed;
}

#endif
