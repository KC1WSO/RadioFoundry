// SPDX-License-Identifier: MIT
#if RT4D_FIELD_YSF_TX || defined(RT4D_YSF_PTT_HOST)
#include "ysf_tx_payload.h"

#include "hal_time.h"

struct rt4d_ysf_ptt_session {
	ysf_tx_payload payload;
	ysf_tx_reservation loan;
};
_Static_assert(sizeof(rt4d_ysf_ptt_session) <= 0xffffu, "YSF workspace ABI");

uint16_t rt4d_ysf_ptt_workspace(void)
{
	return sizeof(rt4d_ysf_ptt_session);
}

#ifndef RT4D_YSF_PTT_HOST
static uintptr_t entry(const rt4d_ysf_ptt_session *s, unsigned slot)
{
	const uint8_t *p = s->loan.image + 12u + 2u * slot;
	return ((uintptr_t)s->loan.image + (p[0] | (unsigned)p[1] << 8)) | 1u;
}
#define ENTRY(session, slot, type, name) ((type)entry(session, slot))
#else
#define ENTRY(session, slot, type, name) ysf_payload_ ## name
#endif

typedef bool (*start_fn)(ysf_tx_payload *, const ysf_tx_request *);
typedef void (*event_fn)(ysf_tx_payload *, const air_event_t *, uint32_t);
typedef int (*service_fn)(ysf_tx_payload *, uint32_t);
typedef bool (*end_fn)(ysf_tx_payload *, bool);

bool rt4d_ysf_ptt_capable(const rt4d_ysf_ptt_ops *o, uint8_t mode)
{
	return mode == RADIO_MODE_YSF && o && o->flash && o->nor &&
	       o->nor->mode == MODE_PACK_ID_YSF && o->nor->api == YSF_TX_WINDOW_ABI &&
	       o->ready && o->held && o->permitted && o->approved &&
	       o->media && o->start && o->pump && o->detach && o->ready(o->context);
}

static void modem_event(const air_event_t *event, void *cookie)
{
	rt4d_ysf_ptt_session *s = ((rt4d_ysf_ptt_owner *)cookie)->session;
	if (s) ENTRY(s, YSF_PAYLOAD_EVENT, event_fn, event)(&s->payload, event, hal_millis());
}

static void finish(rt4d_ysf_ptt_owner *owner)
{
	rt4d_ysf_ptt_session *s = owner->session;
	const rt4d_ysf_ptt_ops *ops = s->payload.ops;
	owner->session = NULL;
	ops->detach(ops->context);
	(void)ysf_tx_return(&s->loan, true);
}

bool rt4d_ysf_ptt_down(rt4d_ysf_ptt_owner *owner, const rt4d_ysf_ptt_ops *ops,
                       uint32_t hz, uint8_t power)
{
	if (!owner || owner->session || !rt4d_ysf_ptt_capable(ops, RADIO_MODE_YSF) ||
	    !ops->held(ops->context) || !ops->permitted(ops->context)) return false;
	mode_storage_t slot;
	if (!rt4d_pack_slot_view(&slot, ops->flash, ops->nor)) return false;
	ysf_tx_reservation_cfg loader = {
		.source = &slot.source, .idle = ops->ready, .approved = ops->approved,
		.context = ops->context, .state_bytes = rt4d_ysf_ptt_workspace(),
	};
	ysf_tx_reservation loan = {0};
	if (!ysf_tx_reserve(&loan, &loader)) return false;
	if (!ops->held(ops->context) || !ops->permitted(ops->context)) {
		(void)ysf_tx_return(&loan, true);
		return false;
	}
	rt4d_ysf_ptt_session *s = loan.state;
	s->loan = loan;
	owner->session = s;
	const ysf_tx_request request = {ops, hal_millis, modem_event, owner, hz, power};
	if (ENTRY(s, YSF_PAYLOAD_START, start_fn, start)(&s->payload, &request)) return true;
	rt4d_ysf_ptt_end(owner, true);
	return false;
}

void rt4d_ysf_ptt_end(rt4d_ysf_ptt_owner *owner, bool abort)
{
	rt4d_ysf_ptt_session *s = owner->session;
	if (s && ENTRY(s, YSF_PAYLOAD_END, end_fn, end)(&s->payload, abort))
		finish(owner);
}

int rt4d_ysf_ptt_poll(rt4d_ysf_ptt_owner *owner, uint32_t now)
{
	rt4d_ysf_ptt_session *s = owner->session;
	if (!s) return 0;
	int rc = ENTRY(s, YSF_PAYLOAD_SERVICE, service_fn, service)(&s->payload, now);
	if (rc < 0) rt4d_ysf_ptt_end(owner, true);
	else if (!rc) finish(owner);
	return rc;
}
#endif
