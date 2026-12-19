#ifndef JIBOT_Z_USART_H
#define JIBOT_Z_USART_H

#include "z_global.h"

#define TB_USART1_COM 1
#define TB_USART2_COM 2
#define TB_USART3_COM 3

#define TB_USART_FLAG_ERR  0x0F
#define TB_USART_FLAG_RXNE 0x20
#define TB_USART_FLAG_TXE  0x80

#define tb_interrupt_open() __enable_irq()

void uart1_open(void);
void uart1_close(void);
void uart2_open(void);
void uart2_close(void);
void uart3_open(void);
void uart3_close(void);

void tb_usart_init(void);
void tb_usart1_init(u32 rate);
void tb_usart2_init(u32 rate);
void tb_usart3_init(u32 rate);

void tb_usart1_send_byte(u8 data);
void tb_usart1_send_nbyte(u8 *data, u16 size);
void tb_usart1_send_str(u8 *data);
void tb_usart2_send_byte(u8 data);
void tb_usart2_send_nbyte(u8 *data, u16 size);
void tb_usart2_send_str(u8 *data);
void tb_usart3_send_byte(u8 data);
void tb_usart3_send_nbyte(u8 *data, u16 size);
void tb_usart3_send_str(u8 *data);

int tb_usart1_interrupt(void);
int tb_usart2_interrupt(void);
int tb_usart3_interrupt(void);

void uart1_send_byte(u8 data);
void uart1_send_nbyte(u8 *data, u16 size);
void uart1_send_str(u8 *data);
void uart2_send_byte(u8 data);
void uart2_send_nbyte(u8 *data, u16 size);
void uart2_send_str(u8 *data);
void uart3_send_byte(u8 data);
void uart3_send_nbyte(u8 *data, u16 size);
void uart3_send_str(u8 *data);
void zx_uart_send_str(u8 *str);
int tb_flow_stop_pending(void);
int tb_flow_bus(u8 *str);

/* Queue one complete frame using the factory modes 1 ($), 2 (#), 3 ({), 4 (<). */
int tb_usart_submit_frame(const u8 *frame, u8 mode);

/* Read the current position of a single bus servo. Return 1 only for a valid reply. */
int tb_usart_read_servo_position(u8 id, u16 *position);

#define SERVO_PROBE_RAW_CAPACITY 32u

typedef struct {
    u32 elapsed_ms;
    u32 uart_errors;
    u16 received_count;
    u8 raw[SERVO_PROBE_RAW_CAPACITY];
    u8 transmitted;
} ServoPositionProbe;

/* Idle diagnostic with a longer reply window. Captures bytes even if parsing fails. */
int tb_usart_probe_servo_position(u8 id, u16 *position, ServoPositionProbe *probe);

#endif
