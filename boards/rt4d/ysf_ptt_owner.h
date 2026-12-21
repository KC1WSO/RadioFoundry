// SPDX-License-Identifier: MIT
#ifndef RT4D_YSF_PTT_OWNER_H
#define RT4D_YSF_PTT_OWNER_H

#include "mode/radio2_ysf_tx.h"
#include "mode/ysf_tx_reservation.h"
#include "rt4d_pack_slot.h"

typedef struct {
	const hal_flash_t *flash;
	const rt4d_pack_reservation_t *nor;
	// Approved board binding. These operations are responsible for the
	// qualified RF/modem/microphone path, interlocks and normal RX restore.
	bool (*ready)(void *context);
	bool (*held)(void *context);
	bool (*permitted)(void *context);
	bool (*approved)(void *context, const uint8_t *code, size_t length);
	bool (*media)(void *context, uint32_t hz, uint8_t power, radio2_ysf_tx_config_t *out,
	              air_event_cb_t cb, void *cookie);
	bool (*start)(void *context); // provider preflight/key/START, never bypass PTT
	void (*pump)(void *context);
	// Stop/unkey and detach callbacks synchronously. The board restores RX after the loan.
	void (*detach)(void *context);
	void *context;
} rt4d_ysf_ptt_ops;

typedef struct rt4d_ysf_ptt_session rt4d_ysf_ptt_session;
typedef struct {
	rt4d_ysf_ptt_session *session;
} rt4d_ysf_ptt_owner;

uint16_t rt4d_ysf_ptt_workspace(void);

const rt4d_ysf_ptt_ops *rt4d_ysf_board_binding(void);

bool rt4d_ysf_ptt_capable(const rt4d_ysf_ptt_ops *ops, uint8_t mode);
bool rt4d_ysf_ptt_down(rt4d_ysf_ptt_owner *, const rt4d_ysf_ptt_ops *,
                       uint32_t hz, uint8_t power);
void rt4d_ysf_ptt_end(rt4d_ysf_ptt_owner *, bool abort);
int rt4d_ysf_ptt_poll(rt4d_ysf_ptt_owner *, uint32_t now);
#endif
