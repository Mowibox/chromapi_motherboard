/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file    sts3215_hal.c
 * @brief   STS3215 — STM32 HAL layer implementation
 *
 * State machine summary. The RX DMA runs nonstop on the circular rx_buf, from Init (prv_start_rx).
 *
 *  [IDLE]
 *    │  SendFrame()
 *    │  ├─ copy frame → tx_buf
 *    │  ├─ replies expected: rx_tail = DMA position (older bytes are not replies to this frame)
 *    │  └─ HAL_UART_Transmit_DMA()
 *    ▼
 *  [TX_BUSY]   Process(): no TxCplt within tx_timeout_ms → abort the TX, on_error(TX_TIMEOUT), IDLE
 *    │  HAL_UART_TxCpltCallback → STS3215_HAL_TxCpltCallback()
 *    │  ├─ broadcast / no reply expected → IDLE (done)
 *    │  └─ otherwise → RX_BUSY, tx_timestamp_ms = now
 *    ▼
 *  [RX_BUSY]   Process() → prv_rx_pull(): bytes since rx_tail → rx_accum, parse → on_reply() each
 *    ├─ all expected replies parsed → IDLE
 *    └─ HAL_GetTick() - tx_timestamp_ms >= reply_timeout_ms → on_error(TIMEOUT), IDLE
 *
 *  Any state: HAL_UART_ErrorCallback → STS3215_HAL_ErrorCallback() → restart the RX DMA, on_error(), IDLE
 */

#include "sts3215_hal.h"
#include <string.h>

/* =========================================================================
 * Static instance registry (single-bus architecture)
 * ========================================================================= */

/**
 * Single registered instance, used by the overridden weak HAL callbacks.
 * Extend to an array if you need multiple buses.
 */
static STS3215_HAL_Handle_t *s_instance = NULL;

/* =========================================================================
 * Private helpers
 * ========================================================================= */

/**
 * @brief Arm DMA reception with the UART error interrupt (FE/NE/ORE) off.
 *
 * With DMAR set, the ST HAL treats any framing/noise error as blocking and aborts the
 * transfer: one glitch at a servo-to-servo turnaround on the half-duplex bus was enough to
 * drop the rest of a SyncRead. A corrupted byte is caught by the reply checksum instead,
 * and prv_parse_rx_buffer() resyncs past it.
 */
// The RX DMA runs nonstop on a circular rx_buf: stopping it between two replies (the old IDLE re-arm)
// lost the first bytes of the next one. Error interrupts stay off: the HAL would stop the DMA on an overrun.
static void prv_start_rx(STS3215_HAL_Handle_t *hservo)
{
	__HAL_UART_CLEAR_FLAG(hservo->huart, UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_OREF);
	HAL_UART_Receive_DMA(hservo->huart, hservo->rx_buf, STS3215_HAL_RX_BUF_SIZE);
	__HAL_DMA_DISABLE_IT(hservo->huart->hdmarx, DMA_IT_HT | DMA_IT_TC);
	CLEAR_BIT(hservo->huart->Instance->CR3, USART_CR3_EIE);
	hservo->rx_tail = 0U;
}

static uint16_t prv_rx_head(const STS3215_HAL_Handle_t *hservo)
{
	return (uint16_t)((STS3215_HAL_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(hservo->huart->hdmarx)) % STS3215_HAL_RX_BUF_SIZE);
}

/**
 * @brief Parse all expected reply frames from the RX buffer.
 * Called from IRQ context (RxEventCallback).
 */
static uint8_t prv_parse_rx_buffer(STS3215_HAL_Handle_t *hservo, uint16_t buf_len)
{
	uint16_t offset  = hservo->rx_consumed_len;
	uint8_t  parsed  = 0U;
	uint8_t  budget  = (uint8_t)(hservo->expected_replies - hservo->replies_parsed);

	while ((parsed < budget) && (offset < buf_len)) {

		uint16_t remaining = buf_len - offset;
		STS3215_Reply_t reply;

		STS3215_Status_t status = STS3215_ParseReply(
				&hservo->rx_accum[offset],
				remaining,
				&reply
		);

		if (status == STS3215_OK || status == STS3215_ERR_SERVO_FAULT) {
			if (hservo->on_reply != NULL) {
				hservo->on_reply(&reply, parsed, status, hservo->user_ctx);
			}

			offset += (uint16_t)(6U + (uint16_t)reply.data_len);
			parsed++;

		} else {
			if (status == STS3215_ERR_FRAME_SHORT || remaining < 6U) {
				break;
			}
			if (hservo->on_error != NULL) {
				hservo->on_error(STS3215_HAL_ERR_PARSE, hservo->user_ctx);
			}
			offset++;  // bad header/checksum: resync on the next byte instead of stalling
			continue;
		}
	}
	hservo->rx_consumed_len = offset;
	return parsed;
}

// Main loop: copy what the DMA wrote since the last call, parse it, finish when every reply is in.
static void prv_rx_pull(STS3215_HAL_Handle_t *hservo)
{
	__HAL_UART_CLEAR_FLAG(hservo->huart, UART_CLEAR_OREF);  // an overrun must not hold the receiver
	uint16_t head = prv_rx_head(hservo);
	if (head == hservo->rx_tail) return;
	while (hservo->rx_tail != head) {
		if (hservo->rx_accum_len >= STS3215_HAL_RX_BUF_SIZE) {  // more than any reply: garbage
			hservo->last_error = STS3215_HAL_ERR_PARSE;
			hservo->replies_parsed = hservo->expected_replies;
			break;
		}
		hservo->rx_accum[hservo->rx_accum_len++] = hservo->rx_buf[hservo->rx_tail];
		hservo->rx_tail = (uint16_t)((hservo->rx_tail + 1U) % STS3215_HAL_RX_BUF_SIZE);
	}
	hservo->rx_received_len = hservo->rx_accum_len;
	hservo->replies_parsed += prv_parse_rx_buffer(hservo, hservo->rx_accum_len);
	if (hservo->replies_parsed >= hservo->expected_replies) {
		hservo->state = STS3215_HAL_STATE_IDLE;
	}
}

/* =========================================================================
 * Public API
 * ========================================================================= */

void STS3215_HAL_Init(STS3215_HAL_Handle_t *hservo,
		UART_HandleTypeDef *huart,
		uint32_t reply_timeout_ms,
		STS3215_HAL_ReplyCallback_t  on_reply,
		STS3215_HAL_ErrorCallback_t  on_error,
		void *user_ctx)
{
	if (hservo == NULL || huart == NULL) { return; }

	memset(hservo, 0, sizeof(STS3215_HAL_Handle_t));

	hservo->huart = huart;
	hservo->reply_timeout_ms = (reply_timeout_ms > 0U)
                                												 ? reply_timeout_ms
                                														 : STS3215_HAL_REPLY_TIMEOUT_MS;
	hservo->tx_timeout_ms = STS3215_HAL_TX_TIMEOUT_MS;
	hservo->on_reply = on_reply;
	hservo->on_error  = on_error;
	hservo->user_ctx = user_ctx;
	hservo->state = STS3215_HAL_STATE_IDLE;
	hservo->last_error  = STS3215_HAL_ERR_NONE;
	prv_start_rx(hservo);
}

void STS3215_HAL_RegisterInstance(STS3215_HAL_Handle_t *hservo)
{
	s_instance = hservo;
}

STS3215_Status_t STS3215_HAL_SendFrame(STS3215_HAL_Handle_t *hservo,
		const uint8_t *frame,
		uint16_t len,
		bool is_broadcast,
		uint8_t expected_replies)
{
	if (hservo == NULL || frame == NULL) { return STS3215_ERR_NULL_PTR; }

	if (hservo->state != STS3215_HAL_STATE_IDLE) {
		if (hservo->on_error != NULL) {
			hservo->on_error(STS3215_HAL_ERR_BUSY, hservo->user_ctx);
		}
		return STS3215_ERR_INVALID_PARAM;
	}

	if (len > (uint16_t)STS3215_TX_BUF_SIZE) {
		return STS3215_ERR_INVALID_PARAM;
	}

	memcpy(hservo->tx_buf, frame, len);

	hservo->is_broadcast = is_broadcast;
	hservo->expected_replies  = (is_broadcast ? 0U : expected_replies);
	hservo->replies_parsed = 0U;
	hservo->rx_accum_len = 0U;
	hservo->rx_consumed_len = 0U;
	hservo->state = STS3215_HAL_STATE_TX_BUSY;
	hservo->tx_start_ms = HAL_GetTick();

	if (!is_broadcast && expected_replies > 0) {
		hservo->rx_received_len = 0U;
		hservo->rx_tail = prv_rx_head(hservo);  // whatever came before this request is not a reply to it
		__HAL_UART_CLEAR_FLAG(hservo->huart, UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_OREF);
	}

	HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(
			hservo->huart,
			hservo->tx_buf,
			len
	);

	if (status != HAL_OK) {
		hservo->state = STS3215_HAL_STATE_ERROR;
		hservo->last_error = STS3215_HAL_ERR_DMA_TX;
		if (hservo->on_error != NULL) {
			hservo->on_error(STS3215_HAL_ERR_DMA_TX, hservo->user_ctx);
		}
		hservo->state = STS3215_HAL_STATE_IDLE;
		return STS3215_ERR_INVALID_PARAM;
	}

	return STS3215_OK;
}

void STS3215_HAL_Process(STS3215_HAL_Handle_t *hservo)
{
	if (hservo == NULL) { return; }
	if (hservo->state == STS3215_HAL_STATE_TX_BUSY) {
		uint32_t elapsed = HAL_GetTick() - hservo->tx_start_ms;
		if (elapsed >= hservo->tx_timeout_ms) {
			HAL_UART_AbortTransmit(hservo->huart);

			hservo->last_error = STS3215_HAL_ERR_TX_TIMEOUT;
			hservo->state      = STS3215_HAL_STATE_IDLE;

			if (hservo->on_error != NULL) {
				hservo->on_error(STS3215_HAL_ERR_TX_TIMEOUT, hservo->user_ctx);
			}
		}
		return;

	}

	if (hservo->state == STS3215_HAL_STATE_RX_BUSY) {
		prv_rx_pull(hservo);
		if (hservo->state != STS3215_HAL_STATE_RX_BUSY) return;
		uint32_t elapsed = HAL_GetTick() - hservo->tx_timestamp_ms;
		if (elapsed >= hservo->reply_timeout_ms) {

			hservo->last_error = STS3215_HAL_ERR_TIMEOUT;
			hservo->state      = STS3215_HAL_STATE_IDLE;

			if (hservo->on_error != NULL) {
				hservo->on_error(STS3215_HAL_ERR_TIMEOUT, hservo->user_ctx);
			}
		}
	}
}

void STS3215_HAL_Abort(STS3215_HAL_Handle_t *hservo)
{
	if (hservo == NULL) { return; }

	HAL_UART_AbortTransmit(hservo->huart);

	hservo->state      = STS3215_HAL_STATE_IDLE;
	hservo->last_error = STS3215_HAL_ERR_NONE;
}

STS3215_HAL_State_t STS3215_HAL_GetState(const STS3215_HAL_Handle_t *hservo)
{
	return (hservo != NULL) ? hservo->state : STS3215_HAL_STATE_ERROR;
}

bool STS3215_HAL_IsIdle(const STS3215_HAL_Handle_t *hservo)
{
	return (hservo != NULL) && (hservo->state == STS3215_HAL_STATE_IDLE);
}

/* =========================================================================
 * IRQ-context entry points
 * ========================================================================= */

/**
 * @brief Called from HAL_UART_TxCpltCallback when DMA TX completes.
 * Runs in DMA IRQ context — keep processing minimal.
 */
void STS3215_HAL_TxCpltCallback(STS3215_HAL_Handle_t *hservo)
{
	if (hservo == NULL || hservo->state != STS3215_HAL_STATE_TX_BUSY) {
		return;
	}

	if (hservo->is_broadcast || hservo->expected_replies == 0U) {
		hservo->state = STS3215_HAL_STATE_IDLE;
	} else {
		hservo->state = STS3215_HAL_STATE_RX_BUSY;
		hservo->tx_timestamp_ms = HAL_GetTick();
	}
}

/**
 * @brief Called from HAL_UARTEx_RxEventCallback on IDLE or buffer-full event.
 * Runs in DMA IRQ context.
 *
 * @param size  Actual number of bytes received into rx_buf.
 */
void STS3215_HAL_RxEventCallback(STS3215_HAL_Handle_t *hservo, uint16_t size)
{
	(void)hservo;  // reception is pulled from the ring by STS3215_HAL_Process()
	(void)size;
}

/**
 * @brief Called from HAL_UART_ErrorCallback on DMA or UART peripheral error.
 * Runs in DMA/UART IRQ context.
 */
void STS3215_HAL_ErrorCallback(STS3215_HAL_Handle_t *hservo)
{
	if (hservo == NULL) { return; }

	HAL_UART_DMAStop(hservo->huart);
	prv_start_rx(hservo);

	STS3215_HAL_Error_t err = (hservo->state == STS3215_HAL_STATE_TX_BUSY)
                            												   ? STS3215_HAL_ERR_DMA_TX
                            														   : STS3215_HAL_ERR_DMA_RX;

	hservo->last_error = err;
	hservo->state      = STS3215_HAL_STATE_IDLE;

	if (hservo->on_error != NULL) {
		hservo->on_error(err, hservo->user_ctx);
	}
}

/* =========================================================================
 * Weak HAL callback overrides
 *
 * These override the __weak symbols defined in stm32xxxx_hal_uart.c.
 * If STS3215_HAL_NO_WEAK_OVERRIDE is defined in build flags, these
 * symbols are omitted and the user must call the entry points manually.
 * ========================================================================= */

#ifndef STS3215_HAL_NO_WEAK_OVERRIDE

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	if ((s_instance != NULL) && (s_instance->huart == huart)) {
		STS3215_HAL_TxCpltCallback(s_instance);
	}
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
	if ((s_instance != NULL) && (s_instance->huart == huart)) {
		STS3215_HAL_RxEventCallback(s_instance, size);
	}
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if ((s_instance != NULL) && (s_instance->huart == huart)) {
		STS3215_HAL_ErrorCallback(s_instance);
	}
}

#endif /* STS3215_HAL_NO_WEAK_OVERRIDE */
