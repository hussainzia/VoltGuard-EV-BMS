/**
 * @file can_msgs.h
 * @brief CAN message packing / unpacking, matching can/voltguard.dbc.
 *
 * Safety-relevant frames carry E2E protection in the style of AUTOSAR E2E
 * profile 1: a 4-bit alive counter and a CRC-8 (SAE J1850) computed over the
 * 16-bit data ID (the CAN ID) followed by payload bytes 0..6, stored in byte 7.
 */
#ifndef CAN_MSGS_H
#define CAN_MSGS_H

#include <stdint.h>
#include "bms_types.h"

#define CAN_ID_VCU_COMMAND   0x100U
#define CAN_ID_BMS_STATUS    0x200U
#define CAN_ID_BMS_LIMITS    0x201U
#define CAN_ID_BMS_CELLSTATS 0x202U
#define CAN_ID_BMS_FAULTS    0x203U
#define CAN_ID_BMS_ISC       0x204U

typedef struct {
    uint8_t request;      /* vcu_request_t */
    uint8_t fault_reset;
    uint8_t isc_reset;    /* service tool only */
    uint8_t alive;
    uint8_t crc;
} vcu_command_t;

typedef enum {
    E2E_OK = 0,
    E2E_CRC_ERROR = 1,
    E2E_REPEATED = 2,
    E2E_WRONG_SEQUENCE = 3
} e2e_status_t;

uint8_t  crc8_sae_j1850(const uint8_t *data, uint32_t len);
uint8_t  e2e_crc(uint32_t can_id, const uint8_t *payload7);
void     e2e_protect(uint32_t can_id, uint8_t *data, uint8_t alive, uint32_t alive_start_bit);
e2e_status_t e2e_check(uint32_t can_id, const uint8_t *data, uint8_t alive, uint8_t last_alive,
                       uint8_t first);

void     can_put_bits(uint8_t *data, uint32_t start, uint32_t len, uint32_t value);
uint32_t can_get_bits(const uint8_t *data, uint32_t start, uint32_t len);

void vcu_command_unpack(const uint8_t *data, vcu_command_t *cmd);
void vcu_command_pack(const vcu_command_t *cmd, uint8_t *data);   /* for tests and SIL */

void bms_status_pack(const bms_outputs_t *o, float pack_v, float pack_i, uint8_t alive, can_frame_t *f);
void bms_limits_pack(const bms_outputs_t *o, uint8_t alive, can_frame_t *f);
void bms_cellstats_pack(const bms_outputs_t *o, can_frame_t *f);
void bms_faults_pack(const bms_outputs_t *o, uint8_t alive, can_frame_t *f);
void bms_isc_pack(const bms_outputs_t *o, uint8_t alive, can_frame_t *f);

#endif /* CAN_MSGS_H */
