// CANopenNode features that the IO board uses. Included by CO_driver_target.h
// of every target.
#pragma once

// Static memory, no heap.
#define CO_USE_GLOBALS

// Number of objects in io_board.eds. The EDS format cannot store these labels.
#define OD_CNT_NMT 1
#define OD_CNT_EM 1
#define OD_CNT_EM_PROD 1
#define OD_CNT_HB_PROD 1
#define OD_CNT_SDO_SRV 1
#define OD_CNT_RPDO 4
#define OD_CNT_TPDO 5

// Not needed: one small device with a fixed node ID.
#define CO_CONFIG_LEDS (0)
#define CO_CONFIG_LSS (0)
#define CO_CONFIG_TIME (0)
#define CO_CONFIG_SYNC (0)
#define CO_CONFIG_HB_CONS (0)
#define CO_CONFIG_STORAGE (0)
#define CO_CONFIG_PDO                                            \
  (CO_CONFIG_RPDO_ENABLE | CO_CONFIG_TPDO_ENABLE |               \
   CO_CONFIG_RPDO_TIMERS_ENABLE | CO_CONFIG_TPDO_TIMERS_ENABLE | \
   CO_CONFIG_PDO_OD_IO_ACCESS)
