#ifndef CAN_TX_H
#define CAN_TX_H

#include <stdint.h>

#define CAN_TX_QUEUE_LEN 16

#ifdef CAN_TX_HOST
typedef struct {} CAN_HandleTypeDef; // dummy handle type, NULL on host
#else
#include "main.h"
#endif

typedef struct {
    uint16_t std_id;
    uint8_t dlc;
    uint8_t data[8];
} can_tx_frame_t;

typedef struct {
    can_tx_frame_t queue[CAN_TX_QUEUE_LEN];
    uint8_t q_head;
    uint8_t q_tail;
    uint8_t q_count;
    uint16_t q_dropped;
} can_queue_t;

void can_tx_init(can_queue_t* self);

/* Queue standard CAN frame. Returns 0 if dropped. */
uint8_t can_tx_send(can_queue_t* self, uint16_t std_id, const uint8_t *data, uint8_t dlc);

void can_tx_pump(CAN_HandleTypeDef* hcan, can_queue_t* self);

uint16_t can_tx_dropped(const can_queue_t* self);
uint8_t can_tx_depth(const can_queue_t* self);

#endif /* CAN_TX_H */
