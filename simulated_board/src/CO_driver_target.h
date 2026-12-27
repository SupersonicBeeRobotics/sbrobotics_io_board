// CANopenNode settings for Linux.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "co_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CO_LITTLE_ENDIAN
#define CO_SWAP_16(x) x
#define CO_SWAP_32(x) x
#define CO_SWAP_64(x) x
typedef uint_fast8_t bool_t;
typedef float float32_t;
typedef double float64_t;

typedef struct {
  uint32_t ident;
  uint8_t DLC;
  uint8_t data[8];
} CO_CANrxMsg_t;

#define CO_CANrxMsg_readIdent(msg) \
  ((uint16_t)((const CO_CANrxMsg_t*)(msg))->ident)
#define CO_CANrxMsg_readDLC(msg) (((const CO_CANrxMsg_t*)(msg))->DLC)
#define CO_CANrxMsg_readData(msg) (((const CO_CANrxMsg_t*)(msg))->data)

typedef struct {
  uint16_t ident;
  uint16_t mask;
  void* object;
  void (*CANrx_callback)(void* object, void* message);
} CO_CANrx_t;

typedef struct {
  uint32_t ident;
  uint8_t DLC;
  uint8_t data[8];
  volatile bool_t bufferFull;
  volatile bool_t syncFlag;
} CO_CANtx_t;

typedef struct {
  void* CANptr;
  CO_CANrx_t* rxArray;
  uint16_t rxSize;
  CO_CANtx_t* txArray;
  uint16_t txSize;
  uint16_t CANerrorStatus;
  volatile bool_t CANnormal;
} CO_CANmodule_t;

// One thread does everything, so nothing needs a lock.
#define CO_LOCK_CAN_SEND(CAN_MODULE)
#define CO_UNLOCK_CAN_SEND(CAN_MODULE)
#define CO_LOCK_EMCY(CAN_MODULE)
#define CO_UNLOCK_EMCY(CAN_MODULE)
#define CO_LOCK_OD(CAN_MODULE)
#define CO_UNLOCK_OD(CAN_MODULE)
#define CO_FLAG_READ(rxNew) ((rxNew) != NULL)
#define CO_FLAG_SET(rxNew) \
  {                        \
    rxNew = (void*)1L;     \
  }
#define CO_FLAG_CLEAR(rxNew) \
  {                          \
    rxNew = NULL;            \
  }

#ifdef __cplusplus
}
#endif
