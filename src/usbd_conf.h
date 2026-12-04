#ifndef __USBD_CONF_H
#define __USBD_CONF_H

#include "stm32f4xx_hal.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define USBD_MAX_NUM_INTERFACES        1
#define USBD_MAX_NUM_CONFIGURATION     1
#define USBD_MAX_STR_DESC_SIZ          512
#define USBD_SUPPORT_USER_STRING_DESC  0
#define USBD_SELF_POWERED              0
#define USBD_DEBUG_LEVEL               0
#define DEVICE_FS                      0


void Error_Handler(void);
void MX_USB_DEVICE_Init(void);

#define USBD_malloc   malloc
#define USBD_free     free
#define USBD_memset   memset
#define USBD_memcpy   memcpy
static inline void USBD_Delay(uint32_t ms) { while (ms--) { for (volatile uint32_t i = 0; i < 40000; i++); } }

#endif
