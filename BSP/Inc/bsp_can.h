#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "main.h"

void CAN_Init(void);
void CAN_TransmitData(uint32_t id, uint32_t ide, uint8_t *data, uint8_t length);
void CAN_TransmitRemote(uint32_t id, uint32_t ide);
void CAN_ReceiveCallback(void);

#endif
