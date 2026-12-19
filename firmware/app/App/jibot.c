#include "jibot.h"
#include "jibot_flow.h"
#include "jibot_command_recorder.h"
#include "jibot_motion.h"
#include "jibot_trajectory.h"
#include "main.h"
#include "z_global.h"
#include "z_usart.h"
#include <string.h>

#define PS2_POLL_MS 50u
#define PS2_LOST_MS 120u
#define PS2_L3 0x0200u
#define PS2_R3 0x0400u
#define PS2_SELECT 0x0100u
#define PS2_START 0x0800u
#define PS2_DIRECTIONS 0xf0ffu
#define TEACH_LIMIT 16u
#define TEACH_SETTLE_MS 350u
#define TEACH_SEGMENT_MS 2200u

u8 uart_receive_buf[UART_BUF_SIZE];
volatile u8 uart1_get_ok;
volatile u8 uart1_mode;

typedef struct {
    u16 low_button;
    u16 high_button;
} JointButtons;

/* Same joint IDs, signs and active-low PS2 mapping as the factory source. */
static const JointButtons jog_buttons[JIBOT_JOINTS] = {
    {0x2000u, 0x8000u}, /* base: D-pad right / left */
    {0x1000u, 0x4000u}, /* shoulder: D-pad up / down */
    {0x0040u, 0x0010u}, /* elbow: cross / triangle */
    {0x0080u, 0x0020u}, /* pitch: square / circle */
    {0x0004u, 0x0008u}, /* roll: L1 / R1 */
    {0x0001u, 0x0002u}  /* clamp: L2 / R2 */
};

typedef struct {
    u16 buttons;
    u16 first;
    u16 last;
} GroupButtons;

static const GroupButtons auto_buttons[] = {
    {0x1000u, 3, 7}, {0x8000u, 8, 12}, {0x2000u, 13, 17},
    {0x0010u, 18, 21}, {0x0080u, 22, 26}, {0x0020u, 27, 31},
    {0x4000u | 0x0040u, 1, 1}
};

static int8_t jog_direction[JIBOT_JOINTS];
static u16 previous_buttons;
static u8 connected;
static u8 armed;
static u8 group_mode;
static u8 remote_motion;
static u32 last_poll;
static u32 last_valid;
static u32 last_jog;
static u32 manual_wait_until;
static u32 buzzer_tick;
static u16 buzzer_duration;

static u16 taught[TEACH_LIMIT][JIBOT_JOINTS];
static u8 taught_count;
static u8 capture_on;
static u8 capture_joint;
static u16 pending_pose[JIBOT_JOINTS];
static u8 playback_on;
static u8 replay_index;
static u32 replay_tick;

static int recording_active(void)
{
    return Trajectory_IsRecording() || CmdRec_IsRecording();
}

static int serial_playback_active(void)
{
    return Trajectory_IsPlaying() || CmdRec_IsPlaying();
}

static void cancel_serial_trajectory(void)
{
    if (CmdRec_IsRecording() || CmdRec_IsPlaying()) {
        CmdRec_Cancel();
    } else {
        Trajectory_Cancel();
    }
}

static void notify(u16 duration)
{
    buzzer_tick = HAL_GetTick();
    buzzer_duration = duration;
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET);
}

static void message(const char *msg)
{
    uart1_send_str((u8 *)msg);
}

static void delay_us(u32 microseconds)
{
    const u32 begin = DWT->CYCCNT;
    const u32 cycles = (SystemCoreClock / 1000000u) * microseconds;
    while (DWT->CYCCNT - begin < cycles) {
        __NOP();
    }
}

static u8 ps2_byte(u8 value)
{
    u8 mask;
    u8 reply = 0;
    for (mask = 1; mask != 0; mask <<= 1) {
        HAL_GPIO_WritePin(PS2_CMD_GPIO_Port, PS2_CMD_Pin, (value & mask) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        delay_us(10);
        HAL_GPIO_WritePin(PS2_CLK_GPIO_Port, PS2_CLK_Pin, GPIO_PIN_RESET);
        delay_us(10);
        HAL_GPIO_WritePin(PS2_CLK_GPIO_Port, PS2_CLK_Pin, GPIO_PIN_SET);
        if (HAL_GPIO_ReadPin(PS2_DAT_GPIO_Port, PS2_DAT_Pin) == GPIO_PIN_SET) {
            reply |= mask;
        }
    }
    return reply;
}

static int poll_ps2(u16 *buttons)
{
    const u8 request[9] = {0x01, 0x42, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
    u8 reply[9];
    u8 index;
    HAL_GPIO_WritePin(PS2_ATT_GPIO_Port, PS2_ATT_Pin, GPIO_PIN_RESET);
    delay_us(10);
    for (index = 0; index < sizeof(request); ++index) {
        reply[index] = ps2_byte(request[index]);
    }
    HAL_GPIO_WritePin(PS2_ATT_GPIO_Port, PS2_ATT_Pin, GPIO_PIN_SET);
    if (reply[1] != 0x73u || reply[2] != 0x5au) {
        return 0;
    }
    *buttons = (u16)~((u16)reply[3] << 8 | reply[4]);
    return 1;
}

static void cancel_remote_motion(void)
{
    if (remote_motion) {
        Motion_StopAll();
    }
    remote_motion = 0;
    capture_on = 0;
    playback_on = 0;
    memset(jog_direction, 0, sizeof(jog_direction));
}

static void jog(u16 buttons)
{
    u8 joint;
    const u8 count = group_mode ? 2u : JIBOT_JOINTS;
    for (joint = JIBOT_JOINTS - count; joint < JIBOT_JOINTS; ++joint) {
        const JointButtons *map = &jog_buttons[joint];
        const int8_t next = ((buttons & map->high_button) != 0) - ((buttons & map->low_button) != 0);
        if (next == jog_direction[joint]) {
            continue;
        }
        if (jog_direction[joint] != 0) {
            Motion_StopJoint(joint);
        }
        jog_direction[joint] = next;
        if (next != 0) {
            Motion_CancelGroup();
            Motion_SetJoint(joint, next < 0 ? 600u : 2400u, 2000u);
            remote_motion = 1;
        }
        last_jog = HAL_GetTick();
    }
}

static void capture_start(u32 now)
{
    if (taught_count == TEACH_LIMIT || now - last_jog < TEACH_SETTLE_MS ||
        (int32_t)(now - manual_wait_until) < 0 || Motion_IsBusy() || group_mode) {
        message("@TeachUnavailable!\r\n");
        notify(210);
        return;
    }
    capture_joint = 0;
    capture_on = 1;
}

static void teach_task(u32 now)
{
    if (capture_on) {
        if (!tb_usart_read_servo_position(capture_joint, &pending_pose[capture_joint])) {
            capture_on = 0;
            message("@TeachReadbackFailed!\r\n");
            notify(250);
            return;
        }
        if (++capture_joint == JIBOT_JOINTS) {
            memcpy(taught[taught_count++], pending_pose, sizeof(pending_pose));
            capture_on = 0;
            message("@TeachSaved!\r\n");
            notify(55);
        }
    }
    if (playback_on && now - replay_tick >= TEACH_SEGMENT_MS) {
        if (replay_index < taught_count) {
            Motion_SetPose(taught[replay_index++], 2000u);
            replay_tick = HAL_GetTick();
        } else {
            playback_on = 0;
            remote_motion = 0;
            message("@TeachDone!\r\n");
            notify(55);
        }
    }
}

static void handle_buttons(u16 buttons, u32 now)
{
    const u16 pressed = buttons & (u16)~previous_buttons;
    unsigned index;
    previous_buttons = buttons;

    if (recording_active()) {
        jog(buttons);
        return;
    }

    if (playback_on) {
        if (pressed) {
            cancel_remote_motion();
            /* Require release before another movement after cancelling playback. */
            armed = 0;
            message("@TeachStopped!\r\n");
            notify(55);
        }
        return;
    }
    if (capture_on && (buttons & PS2_DIRECTIONS)) {
        capture_on = 0;
    }
    if ((buttons & (PS2_L3 | PS2_R3)) == (PS2_L3 | PS2_R3) &&
        pressed && !(buttons & (PS2_DIRECTIONS | PS2_SELECT | PS2_START))) {
        capture_on = 0;
        taught_count = 0;
        armed = 0;
        message("@TeachCleared!\r\n");
        notify(100);
        return;
    }
    if (pressed & PS2_START) {
        cancel_remote_motion();
        Motion_Home();
        remote_motion = 1;
        manual_wait_until = now + 2200u;
        armed = 0;
        notify(55);
        return;
    }
    if (pressed & PS2_SELECT) {
        cancel_remote_motion();
        group_mode = !group_mode;
        armed = 0;
        message(group_mode ? "@GroupMode!\r\n" : "@ManualMode!\r\n");
        notify(55);
        return;
    }

    jog(buttons);

    if (buttons & PS2_DIRECTIONS) {
        if (group_mode) {
            for (index = 0; index < sizeof(auto_buttons) / sizeof(auto_buttons[0]); ++index) {
                if (pressed & auto_buttons[index].buttons) {
                    Motion_RunGroup(auto_buttons[index].first, auto_buttons[index].last, 1);
                    remote_motion = 1;
                    break;
                }
            }
        }
        return;
    }

    if (capture_on) {
        return;
    }
    if (pressed & PS2_L3) {
        capture_start(now);
    } else if (pressed & PS2_R3) {
        if (taught_count == 0 || now - last_jog < TEACH_SETTLE_MS ||
            (int32_t)(now - manual_wait_until) < 0 || Motion_IsBusy() || group_mode) {
            message("@TeachUnavailable!\r\n");
            notify(210);
            return;
        }
        Motion_CancelGroup();
        replay_index = 1;
        playback_on = 1;
        remote_motion = 1;
        Motion_SetPose(taught[0], 2000u);
        replay_tick = HAL_GetTick();
        message("@TeachPlaying!\r\n");
        notify(55);
    }
}

void Jibot_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    uart1_open();
    uart3_open();
    Motion_Init();
    Trajectory_Init();
    message("Jibot1 HAL ready (5s POS+CMD IP2)\r\n");
    notify(55);
}

static int recordable_command(const char *command, u8 mode)
{
    if (mode == 1u) {
        return strncmp(command, "$DST:", 5u) == 0;
    }
    if (mode != 2u || command[1] != '0' || command[2] != '0' ||
        command[3] < '0' || command[3] >= '0' + JIBOT_JOINTS || command[4] != 'P') {
        return 0;
    }
    if (strcmp(command + 5, "DST!") == 0) {
        return 1;
    }
    return strlen(command) == 15u &&
           strspn(command + 5, "0123456789") == 4u &&
           command[9] == 'T' &&
           strspn(command + 10, "0123456789") == 4u && command[14] == '!';
}

static void handle_serial(void)
{
    const char *frame = (const char *)uart_receive_buf;
    const int trajectory_active = recording_active() || serial_playback_active();
    if (Flow_Command(frame, trajectory_active || playback_on || capture_on ||
                     Motion_IsBusy() || (connected && previous_buttons != 0))) return;
    if (uart1_mode == 1u) {
        const int begin_record = strcmp(frame, "$REC!") == 0 || strcmp(frame, "$REC:CMD!") == 0;
        const int launch = begin_record || strcmp(frame, "$PLAY!") == 0 || strcmp(frame, "$PLAY:CMD!") == 0;
        if (launch && (trajectory_active || playback_on || capture_on || (connected && previous_buttons != 0))) {
            message("@TRAJ_BUSY!\r\n");
            return;
        }
        if (begin_record && group_mode) {
            message("@REC_MANUAL_MODE!\r\n");
            return;
        }
        if (trajectory_active && (strcmp(frame, "$DST!") == 0 || strcmp(frame, "$REC:CANCEL!") == 0)) {
            cancel_serial_trajectory();
            remote_motion = 0;
            cancel_remote_motion();
            armed = 0;
            return;
        }
        if (CmdRec_Handle(uart_receive_buf) || Trajectory_HandleCommand(uart_receive_buf)) {
            return;
        }
    }

    if (serial_playback_active() || (recording_active() && !recordable_command(frame, uart1_mode))) {
        message("@TRAJ_BUSY!\r\n");
        return;
    }

    /* Keep the previous L3/R3 behavior for ordinary serial commands. */
    if (playback_on || capture_on) {
        cancel_remote_motion();
        armed = 0;
    }
    if (uart1_mode == 1u && strcmp(frame, "$MODE!") == 0) {
        cancel_remote_motion();
        armed = 0;
        group_mode = !group_mode;
        message(group_mode ? "@GroupMode!\r\n" : "@ManualMode!\r\n");
    } else {
        Motion_Serial(uart_receive_buf, uart1_mode);
    }
}

void Jibot_Task(void)
{
    static u32 led_tick;
    u32 now = HAL_GetTick();
    u16 buttons;

    if (buzzer_duration && now - buzzer_tick >= buzzer_duration) {
        buzzer_duration = 0;
        HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET);
    }
    if (now - led_tick >= 500u) {
        led_tick = now;
        HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_13); /* SCK when Flash is selected. */
    }

    if (now - last_poll >= PS2_POLL_MS) {
        last_poll = now;
        if (poll_ps2(&buttons)) {
            last_valid = now;
            connected = 1;
            if (Flow_Active()) {
                if (buttons) {Flow_Abort(); armed=0;}
                previous_buttons=buttons;
            } else if (serial_playback_active()) {
                if (buttons & (u16)~previous_buttons) {
                    cancel_serial_trajectory();
                    armed = 0;
                }
                previous_buttons = buttons;
            } else if (!armed) {
                if (buttons == 0) {
                    previous_buttons = 0;
                    armed = 1;
                }
            } else {
                handle_buttons(buttons, now);
            }
        } else if (connected && now - last_valid >= PS2_LOST_MS) {
            if (Flow_Active()) Flow_Abort();
            cancel_serial_trajectory();
            cancel_remote_motion();
            connected = 0;
            armed = 0;
            message("@PS2Lost!\r\n");
        }
    }

    if (Flow_Active() && tb_flow_stop_pending()) Flow_Abort();
    if (uart1_get_ok) {
        handle_serial();
        uart1_mode = 0;
        uart1_get_ok = 0;
    }
    if (connected && last_poll == last_valid) {
        teach_task(HAL_GetTick());
    }
    if (tb_flow_stop_pending() && Flow_Active()) Flow_Abort();
    Flow_Task();
    Motion_Task();
    if (CmdRec_IsRecording() || CmdRec_IsPlaying()) {
        CmdRec_Task();
    } else {
        Trajectory_Task();
    }
    if (!playback_on && !(previous_buttons & PS2_DIRECTIONS) && !Motion_IsBusy()) {
        remote_motion = 0;
    }
}
