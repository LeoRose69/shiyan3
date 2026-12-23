/* 临时验证桩: 仅供本机 MinGW 编译演示版时假冒 Linux 的 ecrt.h, 不进仓库 */
#pragma once
#include <cstdint>
#include <cstddef>
#include <cstring>

typedef struct ec_master_t { int dummy; } ec_master_t;
typedef struct ec_domain_t { int dummy; } ec_domain_t;
typedef struct ec_slave_config_t { int dummy; } ec_slave_config_t;
typedef struct ec_sdo_request_t { int dummy; } ec_sdo_request_t;
typedef struct { unsigned int slaves_responding; unsigned char al_states; unsigned int link_up; } ec_master_state_t;
typedef struct { unsigned int working_counter; unsigned int wc_state; } ec_domain_state_t;
typedef struct { unsigned char al_state; unsigned char online; unsigned char operational; } ec_slave_config_state_t;

enum { EC_DIR_OUTPUT = 0, EC_DIR_INPUT = 1, EC_WD_DISABLE = 0, EC_WD_ENABLE = 1, EC_END = 0 };

typedef struct {
    unsigned int alias, position, vendor_id, product_code, index;
    unsigned char subindex;
    unsigned int* offset;
} ec_pdo_entry_reg_t;
typedef struct { uint16_t index; uint8_t subindex; uint8_t bit_length; } ec_pdo_entry_info_t;
typedef struct { uint16_t index; uint8_t n_entries; ec_pdo_entry_info_t* entries; } ec_pdo_info_t;
typedef struct { uint8_t index; int dir; uint8_t n_pdos; ec_pdo_info_t* pdos; int watchdog; } ec_sync_info_t;

#define EC_READ_S32(a) (*(const int32_t*)(a))
#define EC_WRITE_U8(a, v) (*(uint8_t*)(a) = (uint8_t)(v))
#define EC_WRITE_U16(a, v) (*(uint16_t*)(a) = (uint16_t)(v))
#define EC_WRITE_S8(a, v) (*(int8_t*)(a) = (int8_t)(v))
#define EC_WRITE_S32(a, v) (*(int32_t*)(a) = (int32_t)(v))

static unsigned char stub_pd_buffer[16384];
static ec_master_t stub_master;
static ec_domain_t stub_domain;
static ec_slave_config_t stub_slave[8];
static ec_sdo_request_t stub_sdo;

static inline ec_master_t* ecrt_request_master(int) { return &stub_master; }
static inline ec_domain_t* ecrt_master_create_domain(ec_master_t*) { return &stub_domain; }
static inline ec_slave_config_t* ecrt_master_slave_config(ec_master_t*, unsigned int, unsigned int, unsigned int, unsigned int) { return &stub_slave[0]; }
static inline int ecrt_slave_config_pdos(ec_slave_config_t*, int, const ec_sync_info_t*) { return 0; }
static inline int ecrt_slave_config_sdo16(ec_slave_config_t*, unsigned int, unsigned char, unsigned int) { return 0; }
static inline int ecrt_domain_reg_pdo_entry_list(ec_domain_t*, const ec_pdo_entry_reg_t*) { return 0; }
static inline int ecrt_slave_config_dc(ec_slave_config_t*, unsigned int, unsigned int, unsigned int, unsigned int, unsigned int) { return 0; }
static inline int ecrt_master_activate(ec_master_t*) { return 0; }
static inline unsigned char* ecrt_domain_data(ec_domain_t*) { return stub_pd_buffer; }
static inline ec_sdo_request_t* ecrt_slave_config_create_sdo_request(ec_slave_config_t*, unsigned int, unsigned char, size_t) { return &stub_sdo; }
static inline unsigned char* ecrt_sdo_request_data(ec_sdo_request_t*) { return stub_pd_buffer + 8192; }
static inline int ecrt_sdo_request_write(ec_sdo_request_t*) { return 0; }
static inline void ecrt_master_application_time(ec_master_t*, uint64_t) {}
static inline int ecrt_master_receive(ec_master_t*) { return 0; }
static inline int ecrt_domain_process(ec_domain_t*) { return 0; }
static inline void ecrt_domain_state(ec_domain_t*, ec_domain_state_t* ds) { ds->working_counter = 1; ds->wc_state = 2; }
static inline void ecrt_master_state(ec_master_t*, ec_master_state_t* ms) { ms->slaves_responding = 8; ms->al_states = 8; ms->link_up = 1; }
static inline void ecrt_slave_config_state(ec_slave_config_t*, ec_slave_config_state_t* s) { s->al_state = 8; s->online = 1; s->operational = 1; }
static inline int ecrt_domain_queue(ec_domain_t*) { return 0; }
static inline int ecrt_master_send(ec_master_t*) { return 0; }
static inline int ecrt_master_sync_reference_clock(ec_master_t*) { return 0; }
static inline int ecrt_master_sync_slave_clocks(ec_master_t*) { return 0; }
