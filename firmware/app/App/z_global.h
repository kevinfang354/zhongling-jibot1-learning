#ifndef JIBOT_GLOBAL_H
#define JIBOT_GLOBAL_H

#include "z_type.h"

#define UART_BUF_SIZE 1024
#define DJ_NUM 8
#define PRE_CMD_SIZE 128

/* The factory W25Q64 record layout. Keep field widths and padding. */
typedef struct {
    u32 version;
    u32 dj_record_num;
    u8 pre_cmd[PRE_CMD_SIZE + 1];
    int dj_bias_pwm[DJ_NUM + 1];
    u8 color_base_flag;
    int color_red_base;
    int color_grn_base;
    int color_blu_base;
} eeprom_info_t;

extern u8 uart_receive_buf[UART_BUF_SIZE];
extern volatile u8 uart1_get_ok;
extern volatile u8 uart1_mode;

#endif
