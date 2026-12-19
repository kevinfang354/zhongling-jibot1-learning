#include "z_usart.h"

#include "usart.h"
#include <stdbool.h>
#include <string.h>

typedef struct {
    UART_HandleTypeDef *handle;
    u8 received_byte;
    bool enabled;
} SerialPort;

typedef struct {
    SerialPort *owner;
    uint32_t last_byte_ms;
    size_t length;
    u8 mode;
    u8 terminator;
    bool discard;
    u8 bytes[UART_BUF_SIZE];
} SerialFrame;

typedef struct {
    bool active;
    volatile bool complete;
    u8 id_digits[3];
    bool base_legacy;
    u8 index;
    u16 position;
    ServoPositionProbe *probe;
} ServoQuery;

static SerialPort host_port = {.handle = &huart1};
static SerialPort accessory_port = {.handle = &huart2};
static SerialPort bus_port = {.handle = &huart3};
static SerialFrame incoming;
static ServoQuery servo_query;
static bool bus_transmitting;
static volatile u8 flow_stop;

int tb_flow_stop_pending(void)
{
    u32 key=__get_PRIMASK();
    int stop;
    __disable_irq();
    stop=flow_stop;
    flow_stop=0;
    __set_PRIMASK(key);
    return stop;
}

enum { FRAME_GAP_MS = 100, SERVO_REPLY_TIMEOUT_MS = 30, SERVO_PROBE_TIMEOUT_MS = 120 };

static uint32_t interrupt_lock(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}

static void interrupt_unlock(uint32_t mask)
{
    __set_PRIMASK(mask);
}

static void receive_one_byte(SerialPort *port)
{
    if (port->enabled) {
        (void)HAL_UART_Receive_IT(port->handle, &port->received_byte, 1);
    }
}

static void open_port(SerialPort *port)
{
    uint32_t mask = interrupt_lock();
    if (port->handle->Instance != NULL && !port->enabled) {
        __HAL_UART_CLEAR_OREFLAG(port->handle);
        port->enabled = true;
        receive_one_byte(port);
    }
    interrupt_unlock(mask);
}

static void close_port(SerialPort *port)
{
    uint32_t mask = interrupt_lock();
    if (port->enabled) {
        port->enabled = false;
        (void)HAL_UART_AbortReceive(port->handle);
        if (incoming.owner == port) {
            incoming.owner = NULL;
        }
    }
    interrupt_unlock(mask);
}

static void init_port(SerialPort *port, u32 rate)
{
    if (port->handle->Instance == NULL) {
        Error_Handler();
        return;
    }
    if (port->handle->Init.BaudRate != rate) {
        close_port(port);
        port->handle->Init.BaudRate = rate;
        if (HAL_UART_Init(port->handle) != HAL_OK) {
            Error_Handler();
            return;
        }
    }
    open_port(port);
}

static void send_bytes(SerialPort *port, const u8 *data, u16 size)
{
    if (port->handle->Instance != NULL && data != NULL && size != 0U) {
        u32 baud = port->handle->Init.BaudRate;
        if (baud != 0U) {
            /* 8N1 sends ten line bits per byte. Include time for the final stop bit. */
            u32 timeout_ms = ((u32)size * 10000U + baud - 1U) / baud + 20U;
            (void)HAL_UART_Transmit(port->handle, data, size, timeout_ms);
        }
    }
}

static void send_string(SerialPort *port, const u8 *data)
{
    if (data != NULL) {
        size_t size = strlen((const char *)data);
        if (size <= UINT16_MAX) {
            send_bytes(port, data, (u16)size);
        }
    }
}

static u8 frame_mode(u8 start)
{
    switch (start) {
    case '$': return 1;
    case '#': return 2;
    case '{': return 3;
    case '<': return 4;
    default: return 0;
    }
}

static u8 frame_terminator(u8 mode)
{
    static const u8 terminators[] = {0, '!', '!', '}', '>'};
    return terminators[mode];
}

/* Must run with interrupts masked. The main loop releases the slot after parsing. */
static int publish_frame(const u8 *bytes, size_t length, u8 mode)
{
    if (uart1_get_ok) {
        return 0;
    }
    memmove(uart_receive_buf, bytes, length);
    uart_receive_buf[length] = '\0';
    uart1_mode = mode;
    uart1_get_ok = 1;
    return 1;
}

int tb_usart_submit_frame(const u8 *frame, u8 mode)
{
    size_t length = 0;
    if (frame == NULL || mode == 0 || frame_mode(frame[0]) != mode) {
        return 0;
    }
    while (length < UART_BUF_SIZE && frame[length] != '\0') {
        ++length;
    }
    if (length < 2 || length == UART_BUF_SIZE || frame[length - 1] != frame_terminator(mode)) {
        return 0;
    }

    uint32_t mask = interrupt_lock();
    int published = publish_frame(frame, length, mode);
    interrupt_unlock(mask);
    return published;
}

static void begin_frame(SerialPort *port, u8 mode)
{
    incoming.owner = port;
    incoming.mode = mode;
    incoming.terminator = frame_terminator(mode);
    incoming.length = 0;
    incoming.discard = false;
}

static bool is_digit(u8 byte)
{
    return byte >= '0' && byte <= '9';
}

static bool is_position_reply(const u8 *frame, size_t length)
{
    if (length != 10 || frame[0] != '#' || frame[4] != 'P' || frame[9] != '!') {
        return false;
    }
    return is_digit(frame[1]) && is_digit(frame[2]) && is_digit(frame[3]) &&
           is_digit(frame[5]) && is_digit(frame[6]) && is_digit(frame[7]) && is_digit(frame[8]);
}

static void collect_byte(SerialPort *port, u8 byte)
{
    uint32_t now = HAL_GetTick();
    if (incoming.owner != NULL && now - incoming.last_byte_ms >= FRAME_GAP_MS) {
        incoming.owner = NULL;
    }
    if (incoming.owner != NULL && incoming.owner != port) {
        return;
    }

    u8 mode = frame_mode(byte);
    if (incoming.owner == NULL) {
        if (mode == 0) {
            return;
        }
        begin_frame(port, mode);
    } else if (!incoming.discard && (mode == 4 || (mode != 0 && incoming.mode <= 2))) {
        /* Retake sync when a new frame replaces an unfinished scalar frame. */
        begin_frame(port, mode);
    }
    incoming.last_byte_ms = now;

    if (byte == '\0' || incoming.length >= sizeof(incoming.bytes) - 1U) {
        incoming.discard = true;
    }
    if (!incoming.discard) {
        incoming.bytes[incoming.length++] = byte;
    }
    if (byte == incoming.terminator) {
        /* A late position reply is telemetry, so never submit it as a command. */
        if (!incoming.discard &&
            (port != &bus_port || !is_position_reply(incoming.bytes, incoming.length))) {
            if (port == &host_port && incoming.length==5u && !memcmp(incoming.bytes,"$DST!",5u))
                flow_stop=1;
            if (port == &host_port || incoming.length<3u || memcmp(incoming.bytes,"$IP",3u))
                (void)publish_frame(incoming.bytes, incoming.length, incoming.mode);
        }
        incoming.owner = NULL;
    }
}

static void collect_position_reply(u8 byte)
{
    ServoPositionProbe *probe = servo_query.probe;
    if (probe != NULL) {
        if (probe->received_count < SERVO_PROBE_RAW_CAPACITY) {
            probe->raw[probe->received_count] = byte;
        }
        if (probe->received_count < UINT16_MAX) {
            ++probe->received_count;
        }
    }
    if (servo_query.complete) {
        return;
    }
    /* A standard addressed #nnnPdddd! reply is valid on all devices.
       Only 000 also uses @000P-Pdddd!. Never turn a request echo, a frame
       for another ID or an out-of-range number into a position sample. */
    if (byte == '#' || byte == '@') {
        servo_query.base_legacy = byte == '@';
        servo_query.index = (!servo_query.base_legacy ||
                             memcmp(servo_query.id_digits, "000", 3) == 0) ? 1u : 0u;
        servo_query.position = 0;
        return;
    }
    const u8 k = servo_query.index;
    const u8 first = servo_query.base_legacy ? 7u : 5u;
    if (k == 0) return;
    if (k <= 3u) {
        if (byte != servo_query.id_digits[k-1u]) goto discard;
    } else if (k < first) {
        if (byte != (k == 5u ? '-' : 'P')) goto discard;
    } else if (k < first+4u) {
        if (!is_digit(byte)) goto discard;
        servo_query.position = (u16)(servo_query.position * 10u + (byte-'0'));
    } else {
        if (k == first+4u && byte == '!' && servo_query.position >= 500u &&
            servo_query.position <= 2500u) servo_query.complete = true;
        goto discard;
    }
    ++servo_query.index;
    return;
discard:
    servo_query.index = 0;
}

static SerialPort *callback_port(UART_HandleTypeDef *handle)
{
    if (handle == host_port.handle) {
        return &host_port;
    }
    if (handle == accessory_port.handle) {
        return &accessory_port;
    }
    if (handle == bus_port.handle) {
        return &bus_port;
    }
    return NULL;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *handle)
{
    SerialPort *port = callback_port(handle);
    if (port == NULL || handle->ErrorCode != HAL_UART_ERROR_NONE) {
        /* HAL calls the error callback after completing an errored byte. */
        return;
    }
    uint32_t mask = interrupt_lock();
    if (port == &bus_port && servo_query.active) {
        collect_position_reply(port->received_byte);
    } else if (port != &bus_port || !bus_transmitting) {
        collect_byte(port, port->received_byte);
    }
    receive_one_byte(port);
    interrupt_unlock(mask);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *handle)
{
    SerialPort *port = callback_port(handle);
    if (port == NULL) {
        return;
    }
    uint32_t mask = interrupt_lock();
    if (incoming.owner == port) {
        incoming.discard = true;
    }
    if (port == &bus_port && servo_query.active) {
        if (servo_query.probe != NULL) {
            servo_query.probe->uart_errors |= handle->ErrorCode;
        }
        servo_query.index = 0;
    }
    if (handle->RxState == HAL_UART_STATE_READY) {
        __HAL_UART_CLEAR_OREFLAG(handle);
        receive_one_byte(port);
    }
    interrupt_unlock(mask);
}

static int query_servo_position(u8 id, u16 *position, u32 timeout, ServoPositionProbe *probe)
{
    /* Both encodings use the same single-device #nnnPRAD! request. */
    if (id == 255 || position == NULL || __get_PRIMASK() != 0U || __get_IPSR() != 0U) {
        return 0;
    }
    u8 request[] = {'#', (u8)('0' + id / 100U), (u8)('0' + (id / 10U) % 10U),
                    (u8)('0' + id % 10U), 'P', 'R', 'A', 'D', '!'};
    uint32_t mask = interrupt_lock();
    if (!bus_port.enabled || bus_transmitting || servo_query.active) {
        interrupt_unlock(mask);
        return 0;
    }
    if (incoming.owner == &bus_port) {
        incoming.owner = NULL;
    }
    memcpy(servo_query.id_digits, &request[1], sizeof(servo_query.id_digits));
    servo_query.index = 0;
    servo_query.base_legacy = false;
    servo_query.position = 0;
    servo_query.complete = false;
    servo_query.probe = probe;
    servo_query.active = true;
    interrupt_unlock(mask);

    HAL_StatusTypeDef tx_status = HAL_UART_Transmit(&huart3, request, sizeof(request),
                                                    SERVO_REPLY_TIMEOUT_MS);
    const u32 reply_started = HAL_GetTick();
    if (tx_status == HAL_OK) {
        while (!servo_query.complete && HAL_GetTick() - reply_started < timeout) {
            /* The USART interrupt collects the reply while the SysTick tracks the deadline. */
        }
    }

    mask = interrupt_lock();
    bool complete = tx_status == HAL_OK && servo_query.complete;
    if (complete) {
        *position = servo_query.position;
    }
    if (probe != NULL) {
        probe->transmitted = tx_status == HAL_OK;
        probe->elapsed_ms = HAL_GetTick() - reply_started;
    }
    servo_query.active = false;
    servo_query.probe = NULL;
    interrupt_unlock(mask);
    return complete ? 1 : 0;
}

int tb_usart_read_servo_position(u8 id, u16 *position)
{
    return query_servo_position(id, position, SERVO_REPLY_TIMEOUT_MS, NULL);
}

int tb_usart_probe_servo_position(u8 id, u16 *position, ServoPositionProbe *probe)
{
    if (probe == NULL) {
        return 0;
    }
    memset(probe, 0, sizeof(*probe));
    return query_servo_position(id, position, SERVO_PROBE_TIMEOUT_MS, probe);
}

void tb_usart_init(void)
{
    tb_usart1_init(115200);
    tb_usart2_init(115200);
    tb_usart3_init(115200);
}

void tb_usart1_init(u32 rate) { init_port(&host_port, rate); }
void tb_usart2_init(u32 rate) { init_port(&accessory_port, rate); }
void tb_usart3_init(u32 rate) { init_port(&bus_port, rate); }

void uart1_open(void) { open_port(&host_port); }
void uart1_close(void) { close_port(&host_port); }
void uart2_open(void) { open_port(&accessory_port); }
void uart2_close(void) { close_port(&accessory_port); }
void uart3_open(void) { open_port(&bus_port); }
void uart3_close(void) { close_port(&bus_port); }

void tb_usart1_send_byte(u8 data) { send_bytes(&host_port, &data, 1); }
void tb_usart2_send_byte(u8 data) { send_bytes(&accessory_port, &data, 1); }
void tb_usart3_send_byte(u8 data) { send_bytes(&bus_port, &data, 1); }
void tb_usart1_send_nbyte(u8 *data, u16 size) { send_bytes(&host_port, data, size); }
void tb_usart2_send_nbyte(u8 *data, u16 size) { send_bytes(&accessory_port, data, size); }
void tb_usart3_send_nbyte(u8 *data, u16 size) { send_bytes(&bus_port, data, size); }
void tb_usart1_send_str(u8 *data) { send_string(&host_port, data); }
void tb_usart2_send_str(u8 *data) { send_string(&accessory_port, data); }
void tb_usart3_send_str(u8 *data) { send_string(&bus_port, data); }

int tb_usart1_interrupt(void) { HAL_UART_IRQHandler(&huart1); return 0; }
int tb_usart2_interrupt(void) { HAL_UART_IRQHandler(&huart2); return 0; }
int tb_usart3_interrupt(void) { HAL_UART_IRQHandler(&huart3); return 0; }

void uart1_send_byte(u8 data) { tb_usart1_send_byte(data); }
void uart2_send_byte(u8 data) { tb_usart2_send_byte(data); }
void uart3_send_byte(u8 data) { tb_usart3_send_byte(data); }
void uart1_send_nbyte(u8 *data, u16 size) { tb_usart1_send_nbyte(data, size); }
void uart2_send_nbyte(u8 *data, u16 size) { tb_usart2_send_nbyte(data, size); }
void uart3_send_nbyte(u8 *data, u16 size) { tb_usart3_send_nbyte(data, size); }
void uart1_send_str(u8 *data) { tb_usart1_send_str(data); }
void uart2_send_str(u8 *data) { tb_usart2_send_str(data); }
void uart3_send_str(u8 *data) { tb_usart3_send_str(data); }

/* Stream output is not echoed to the PC. Keep blocking TX bounded. */
int tb_flow_bus(u8 *str)
{
    HAL_StatusTypeDef status;
    uint32_t mask=interrupt_lock();
    if (flow_stop || !bus_port.enabled || bus_transmitting || servo_query.active) {
        interrupt_unlock(mask);
        return 0;
    }
    bus_transmitting=true;
    if (incoming.owner==&bus_port) incoming.owner=NULL;
    interrupt_unlock(mask);
    status=HAL_UART_Transmit(&huart3,str,15u,8u);
    mask=interrupt_lock();
    __HAL_UART_CLEAR_OREFLAG(&huart3);
    bus_transmitting=false;
    interrupt_unlock(mask);
    return status==HAL_OK;
}

void zx_uart_send_str(u8 *str)
{
    uint32_t mask = interrupt_lock();
    bus_transmitting = true;
    if (incoming.owner == &bus_port) {
        incoming.owner = NULL;
    }
    interrupt_unlock(mask);

    tb_usart3_send_str(str);

    mask = interrupt_lock();
    /* The final echoed byte may already be in DR when blocking TX completes. */
    if (huart3.Instance != NULL) {
        __HAL_UART_CLEAR_OREFLAG(&huart3);
    }
    bus_transmitting = false;
    interrupt_unlock(mask);

    tb_usart1_send_str(str);
}
