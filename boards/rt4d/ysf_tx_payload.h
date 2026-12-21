// SPDX-License-Identifier: MIT
#ifndef RT4D_YSF_TX_PAYLOAD_H
#define RT4D_YSF_TX_PAYLOAD_H

#include "ysf_ptt_owner.h"

typedef struct {
	radio2_ysf_tx_t voice;
	const rt4d_ysf_ptt_ops *ops;
	uint32_t deadline;
	bool started, failed;
} ysf_tx_payload;

typedef struct {
	const rt4d_ysf_ptt_ops *ops;
	uint32_t (*clock)(void);
	air_event_cb_t event;
	void *cookie;
	uint32_t hz;
	uint8_t power;
} ysf_tx_request;

enum { YSF_PAYLOAD_START, YSF_PAYLOAD_EVENT, YSF_PAYLOAD_SERVICE, YSF_PAYLOAD_END };

bool ysf_payload_start(ysf_tx_payload *, const ysf_tx_request *);
void ysf_payload_event(ysf_tx_payload *, const air_event_t *, uint32_t now);
int ysf_payload_service(ysf_tx_payload *, uint32_t now);
// True when the resident owner can detach and return the loan.
bool ysf_payload_end(ysf_tx_payload *, bool abort);

#endif
