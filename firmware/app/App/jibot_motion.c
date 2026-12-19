#include "jibot_motion.h"
#include "jibot_flow.h"
#include "jibot_command_recorder.h"
#include "main.h"
#include "tim.h"
#include "z_global.h"
#include "z_kinematics.h"
#include "z_usart.h"
#include "z_w25q64.h"
#include <stdio.h>
#include <string.h>

#define FACTORY_VERSION 20220728u
#define FLASH_INFO_ADDR 0x7ff000u
#define FLASH_VALID 0x38
#define GROUP_SIZE 256u
#define GROUP_MAX 9999u
#define PWM_SLOT_US 2500u
#define PWM_MIN_US 500u
#define PWM_MAX_US 2497u

/* Set to 1 to restore the factory power-on bus centering and saved action. */
#ifndef JIBOT_FACTORY_AUTOSTART
#define JIBOT_FACTORY_AUTOSTART 0
#endif

typedef struct {
    float pulse;
    float target;
    float increment;
} PwmJoint;

static const u16 pwm_pin[JIBOT_JOINTS] = {
    SERVO_PWM0_Pin, SERVO_PWM1_Pin, SERVO_PWM2_Pin,
    SERVO_PWM3_Pin, SERVO_PWM4_Pin, SERVO_PWM5_Pin
};

static volatile PwmJoint pwm[DJ_NUM];
static volatile u8 pwm_active;
static u8 pwm_channel;
static u8 pwm_high;
static u16 pwm_width;
static u32 pwm_last_motion;
static u32 move_started;
static u16 move_duration;
static eeprom_info_t info;
static kinematics_t ik;
static u8 group_active;
static u16 group_first;
static u16 group_last;
static u16 group_current;
static u16 group_remaining;
static u8 group_repeat_forever;
static u8 group_finishing;
static u32 group_tick;
static u32 group_wait;
static u8 action[GROUP_SIZE + 1];

static void note_move(u16 duration)
{
    const u32 now = HAL_GetTick();
    const u32 elapsed = now - move_started;
    if (elapsed >= move_duration || duration >= move_duration - elapsed) {
        move_started = now;
        move_duration = duration;
    }
}

int Motion_IsBusy(void)
{
    return group_active || HAL_GetTick() - move_started < move_duration;
}

static void tx_bus(const char *text)
{
    zx_uart_send_str((u8 *)text);
}

static void tx_pc(const char *text)
{
    uart1_send_str((u8 *)text);
}

static u16 clamp_pwm(int pulse)
{
    if (pulse < (int)PWM_MIN_US) {
        return PWM_MIN_US;
    }
    if (pulse > (int)PWM_MAX_US) {
        return PWM_MAX_US;
    }
    return (u16)pulse;
}

static int digits(const char *text, u8 count)
{
    int value = 0;
    while (count--) {
        if (*text < '0' || *text > '9') {
            return -1;
        }
        value = value * 10 + (*text++ - '0');
    }
    return value;
}

static void pwm_set(u8 joint, u16 pulse, u16 time)
{
    const u32 key = __get_PRIMASK();
    __disable_irq();
    pwm[joint].target = clamp_pwm((int)pulse + info.dj_bias_pwm[joint]);
    if (time < 20u) {
        pwm[joint].pulse = pwm[joint].target;
        pwm[joint].increment = 0.0f;
    } else {
        pwm[joint].increment = (pwm[joint].target - pwm[joint].pulse) / (time / 20.0f);
    }
    pwm_last_motion = HAL_GetTick();
    if (!pwm_active) {
        pwm_channel = 0;
        pwm_high = 0;
        __HAL_TIM_SET_COUNTER(&htim2, 0);
        __HAL_TIM_SET_AUTORELOAD(&htim2, PWM_SLOT_US - 1u);
        __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
        HAL_TIM_Base_Start_IT(&htim2);
        pwm_active = 1;
    }
    __set_PRIMASK(key);
}

static void pwm_stop(u8 joint)
{
    const u32 key = __get_PRIMASK();
    __disable_irq();
    pwm[joint].target = pwm[joint].pulse;
    pwm[joint].increment = 0.0f;
    __set_PRIMASK(key);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
    volatile PwmJoint *joint;
    float next;

    if (timer->Instance != TIM2) {
        return;
    }
    joint = &pwm[pwm_channel];
    if (pwm_high) {
        if (pwm_channel < JIBOT_JOINTS) {
            HAL_GPIO_WritePin(GPIOB, pwm_pin[pwm_channel], GPIO_PIN_RESET);
        }
        __HAL_TIM_SET_AUTORELOAD(timer, PWM_SLOT_US - pwm_width - 1u);
        if (PWM_SLOT_US - pwm_width < 20u) {
            __HAL_TIM_SET_COUNTER(timer, 0);
        }
        pwm_channel = (pwm_channel + 1u) % DJ_NUM;
    } else {
        pwm_width = clamp_pwm((int)joint->pulse);
        __HAL_TIM_SET_AUTORELOAD(timer, pwm_width - 1u);
        if (pwm_channel < JIBOT_JOINTS) {
            HAL_GPIO_WritePin(GPIOB, pwm_pin[pwm_channel], GPIO_PIN_SET);
        }
        next = joint->pulse + joint->increment;
        if ((joint->increment > 0.0f && next >= joint->target) ||
            (joint->increment < 0.0f && next <= joint->target)) {
            joint->pulse = joint->target;
            joint->increment = 0.0f;
        } else {
            joint->pulse = next;
        }
    }
    pwm_high = !pwm_high;
}

uint32_t Flow_Clock(void) {return HAL_GetTick();}
void Flow_Halt(void) {Motion_StopAll();}
void Flow_Reply(const char *text) {tx_pc(text);}
int Flow_Write(unsigned axis, unsigned pulse, unsigned ms)
{
    char cmd[16];
    if (axis>=JIBOT_JOINTS || pulse<500 || pulse>2500 || ms<10 || ms>9999) return 0;
    snprintf(cmd,sizeof(cmd),"#%03uP%04uT%04u!",axis,pulse,ms);
    if (!tb_flow_bus((u8 *)cmd)) return 0;
    pwm_set((u8)axis,(u16)pulse,(u16)ms);
    note_move((u16)ms);
    return 1;
}

void Motion_SetJoint(u8 joint, u16 pulse, u16 time)
{
    char cmd[20];
    if (joint >= JIBOT_JOINTS || pulse < JIBOT_PULSE_MIN || pulse > JIBOT_PULSE_MAX || time > 9999u) {
        return;
    }
    snprintf(cmd, sizeof(cmd), "#%03uP%04uT%04u!", (unsigned)joint, (unsigned)pulse, (unsigned)time);
    CmdRec_Move(joint, pulse, time);
    pwm_set(joint, pulse, time);
    tx_bus(cmd);
    note_move(time);
}

void Motion_SetPose(const u16 pose[JIBOT_JOINTS], u16 time)
{
    char frame[2u + 15u * JIBOT_JOINTS + 1u];
    u8 joint;
    if (time > 9999u) {
        return;
    }
    for (joint = 0; joint < JIBOT_JOINTS; ++joint) {
        if (pose[joint] < JIBOT_PULSE_MIN || pose[joint] > JIBOT_PULSE_MAX) {
            return;
        }
    }
    frame[0] = '{';
    for (joint = 0; joint < JIBOT_JOINTS; ++joint) {
        snprintf(frame + 1u + 15u * joint, 16, "#%03uP%04uT%04u!",
                 (unsigned)joint, (unsigned)pose[joint], (unsigned)time);
        pwm_set(joint, pose[joint], time);
    }
    frame[sizeof(frame) - 2u] = '}';
    frame[sizeof(frame) - 1u] = '\0';
    tx_bus(frame);
    note_move(time);
}

void Motion_StopJoint(u8 joint)
{
    char cmd[12];
    if (joint >= DJ_NUM) {
        return;
    }
    CmdRec_Stop(joint);
    pwm_stop(joint);
    snprintf(cmd, sizeof(cmd), "#%03uPDST!", (unsigned)joint);
    tx_bus(cmd);
}

void Motion_CancelGroup(void)
{
    group_active = 0;
}

void Motion_StopAll(void)
{
    u8 joint;
    Motion_CancelGroup();
    move_duration = 0;
    for (joint = 0; joint < DJ_NUM; ++joint) {
        pwm_stop(joint);
    }
    tx_bus("#255PDST!");
}

void Motion_Home(void)
{
    u8 joint;
    Motion_CancelGroup();
    tx_bus("#255P1500T2000!");
    note_move(2000u);
    for (joint = 0; joint < DJ_NUM; ++joint) {
        pwm_set(joint, 1500u, 2000u);
    }
}

static int valid_group(u32 group)
{
    return group <= GROUP_MAX;
}

static int read_group(u16 group)
{
    if (!valid_group(group) || !SpiFlashIsAvailable()) {
        return 0;
    }
    memset(action, 0, sizeof(action));
    spiFlahsOn(1);
    w25x_read(action, (u32)group * GROUP_SIZE, GROUP_SIZE);
    spiFlahsOn(0);
    return action[0] == '{' && memchr(action, '}', GROUP_SIZE) != NULL;
}

static int save_verified(u8 *data, u32 address, u16 length)
{
    u8 check[GROUP_SIZE];
    spiFlahsOn(1);
    SpiFlashWrite(data, address, length);
    w25x_read(check, address, length);
    spiFlahsOn(0);
    return memcmp(check, data, length) == 0;
}

/* Preserve the original ASCII servo protocol and mirror valid commands to PWM. */
static u16 apply_action(const char *frame)
{
    const char *command = frame;
    const char *end = frame + strlen(frame);
    u16 longest = 0;
    int id;
    int pulse;
    int time;
    int bias;
    u8 joint;
    char item[16];

    while ((command = strchr(command, '#')) != NULL) {
        const char *finish = strchr(command, '!');
        if (finish == NULL || finish > end) {
            break;
        }
        id = finish - command >= 8 ? digits(command + 1, 3) : -1;
        if (id < 0 || id > 255 || command[4] != 'P') {
            ++command;
            continue;
        }
        if (finish - command == 14 && command[9] == 'T') {
            pulse = digits(command + 5, 4);
            time = digits(command + 10, 4);
            if (pulse >= JIBOT_PULSE_MIN && pulse <= JIBOT_PULSE_MAX && time >= 0) {
                memcpy(item, command, 15);
                item[15] = '\0';
                CmdRec_Move((u8)id, (u16)pulse, (u16)time);
                tx_bus(item);
                note_move((u16)time);
                if ((u16)time > longest) {
                    longest = (u16)time;
                }
                if (id < DJ_NUM) {
                    pwm_set((u8)id, (u16)pulse, (u16)time);
                } else if (id == 255) {
                    for (joint = 0; joint < DJ_NUM; ++joint) {
                        pwm_set(joint, (u16)pulse, (u16)time);
                    }
                }
            }
        } else if (finish - command == 8 && memcmp(command + 5, "DST", 3) == 0) {
            if (id == 255) {
                Motion_StopAll();
            } else if (id < DJ_NUM) {
                Motion_StopJoint((u8)id);
            } else {
                memcpy(item, command, 9);
                item[9] = '\0';
                tx_bus(item);
            }
        } else if (finish - command == 8 && memcmp(command + 5, "RAD", 3) == 0) {
            u16 position;
            if (tb_usart_read_servo_position((u8)id, &position)) {
                snprintf(item, sizeof(item), "#%03dP%04u!", id, (unsigned)position);
                tx_pc(item);
            } else {
                char error[28];
                snprintf(error, sizeof(error), "@PRAD_FAILED:%03d!\r\n", id);
                tx_pc(error);
            }
        } else if (finish - command == 12 && memcmp(command + 5, "SCK", 3) == 0) {
            bias = digits(command + 9, 3);
            if (!Motion_IsBusy() && bias >= 0 && bias <= 500 && (command[8] == '+' || command[8] == '-')) {
                memcpy(item, command, 13);
                item[13] = '\0';
                tx_bus(item);
                if (id < DJ_NUM) {
                    const int old_bias = info.dj_bias_pwm[id];
                    info.dj_bias_pwm[id] = command[8] == '-' ? -bias : bias;
                    pwm_set((u8)id, clamp_pwm((int)pwm[id].pulse - old_bias), 100u);
                    if (!save_verified((u8 *)&info, FLASH_INFO_ADDR, sizeof(info))) {
                        tx_pc("@FlashWriteFailed!");
                    }
                }
            }
        } else if (frame[0] == '#' && command == frame && finish[1] == '\0') {
            /* Servo-specific queries/settings from Zide use this same bus. */
            tx_bus(frame);
        }
        command = finish + 1;
    }
    return longest;
}

static int pack_action_group(const char *text, size_t length)
{
    size_t index;
    size_t used = 6;
    int pulse;
    if (length >= 12u && text[length - 6u] == 'B' && text[length - 2u] == '!' &&
        digits(text + length - 5u, 3) >= 0) {
        length -= 5u; /* Optional Zide buzzer field. Factory Jibot1 ignores it. */
    }
    if (length < 22u || text[1] != 'G' || digits(text + 2, 4) < 0 || (length - 7u) % 15u != 0u) {
        return 0;
    }
    memset(action, 0, sizeof(action));
    memcpy(action, text, 6u);
    action[0] = '{';
    for (index = 6; index + 1 < length; index += 15) {
        pulse = digits(text + index + 5, 4);
        if (text[index] != '#' || digits(text + index + 1, 3) < 0 ||
            text[index + 4] != 'P' || pulse < 0 || pulse > JIBOT_PULSE_MAX || text[index + 9] != 'T' ||
            digits(text + index + 10, 4) < 0 || text[index + 14] != '!') {
            return 0;
        }
        if (pulse == 0) {
            continue; /* An unused joint slot in the shipped INI files. */
        }
        if (pulse < JIBOT_PULSE_MIN || used + 15u + 2u > GROUP_SIZE) {
            return 0;
        }
        memcpy(action + used, text + index, 15u);
        used += 15u;
    }
    action[used] = '}';
    return used > 6u;
}

void Motion_RunGroup(u16 first, u16 last, u16 repeat)
{
    if (!valid_group(first) || !valid_group(last) || !SpiFlashIsAvailable()) {
        return;
    }
    group_first = first;
    group_current = first;
    group_last = last;
    group_remaining = repeat;
    group_repeat_forever = repeat == 0u;
    group_finishing = 0;
    group_wait = 0;
    group_tick = HAL_GetTick();
    group_active = 1;
}

void Motion_Task(void)
{
    u8 joint;
    u8 moving = 0;
    const u32 now = HAL_GetTick();

    if (group_active && now - group_tick >= group_wait) {
        if (group_finishing) {
            Motion_CancelGroup();
            tx_pc("@GroupDone!");
        } else if (read_group(group_current)) {
            group_wait = apply_action((const char *)action);
            if (group_wait == 0u) {
                group_wait = 20u;
            }
            group_tick = HAL_GetTick();
            if (group_current == group_last) {
                group_current = group_first;
                group_finishing = !group_repeat_forever && --group_remaining == 0u;
            } else if (group_first < group_last) {
                ++group_current;
            } else {
                --group_current;
            }
        } else {
            Motion_StopAll();
            tx_pc("@GroupMissing!");
        }
    }

    for (joint = 0; joint < DJ_NUM; ++joint) {
        if (pwm[joint].increment != 0.0f) {
            moving = 1;
        }
    }
    if (moving) {
        pwm_last_motion = now;
    } else if (pwm_active && now - pwm_last_motion > 500u) {
        HAL_TIM_Base_Stop_IT(&htim2);
        HAL_GPIO_WritePin(GPIOB, SERVO_PWM0_Pin | SERVO_PWM1_Pin | SERVO_PWM2_Pin |
                         SERVO_PWM3_Pin | SERVO_PWM4_Pin | SERVO_PWM5_Pin, GPIO_PIN_RESET);
        pwm_active = 0;
    }
}

static void save_group(char *frame)
{
    const size_t len = strlen(frame);
    int first;
    int last;
    int repeat;
    int used = 0;

    if (!SpiFlashIsAvailable() || Motion_IsBusy() || len < 4u || frame[len - 1u] != '>') {
        tx_pc("E");
        return;
    }
    if (strcmp(frame, "<$!>") == 0) {
        memset(info.pre_cmd, 0, sizeof(info.pre_cmd));
        tx_pc(save_verified((u8 *)&info, FLASH_INFO_ADDR, sizeof(info)) ? "@CLEAR PRE_CMD OK!" : "E");
    } else if (sscanf(frame, "<$DGT:%d-%d,%d!>%n", &first, &last, &repeat, &used) == 3 &&
               used == (int)len && valid_group(first) && valid_group(last) && repeat >= 0 && repeat <= 65535 &&
               len <= PRE_CMD_SIZE + 1u) {
        memset(info.pre_cmd, 0, sizeof(info.pre_cmd));
        memcpy(info.pre_cmd, frame + 1, len - 2u);
        info.pre_cmd[PRE_CMD_SIZE] = FLASH_VALID;
        tx_pc(save_verified((u8 *)&info, FLASH_INFO_ADDR, sizeof(info)) ? "@SET PRE_CMD OK!" : "E");
    } else if (pack_action_group(frame, len)) {
        const u32 addr = (u32)digits(frame + 2, 4) * GROUP_SIZE;
        tx_pc(save_verified(action, addr, GROUP_SIZE) ? "A" : "E");
    } else {
        tx_pc("E");
    }
}

static void move_xyz(int x, int y, int z, int duration)
{
    int alpha;
    int best = 1;
    u8 joint;
    if (x < -600 || x > 600 || y < 0 || y > 600 || z < 0 || z > 600 ||
        duration < 20 || duration > 9999) {
        tx_pc("@KMS_INVALID!");
        return;
    }
    for (alpha = 0; alpha >= -135; --alpha) {
        if (kinematics_analysis((float)x, (float)y, (float)z, (float)alpha, &ik) == 0) {
            best = alpha;
        }
    }
    if (best > 0 || kinematics_analysis((float)x, (float)y, (float)z, (float)best, &ik)) {
        tx_pc("@KMS_UNREACHABLE!");
        return;
    }
    for (joint = 0; joint < 4; ++joint) {
        Motion_SetJoint(joint, (u16)ik.servo_pwm[joint], (u16)duration);
    }
}

static void probe_servo(u8 id)
{
    static const char hex[] = "0123456789ABCDEF";
    ServoPositionProbe probe;
    u16 position;
    u16 index;
    char status[82];
    char raw[2u * SERVO_PROBE_RAW_CAPACITY + 4u];
    if (Motion_IsBusy()) {
        tx_pc("@BUS_BUSY!\r\n");
        return;
    }
    /* 000 diagnostics must stay a single @BUS frame for old hosts. */
    if (tb_usart_probe_servo_position(id, &position, &probe) && id != 0u) {
        snprintf(status, sizeof(status), "#%03uP%04u!\r\n", (unsigned)id, (unsigned)position);
        tx_pc(status);
    }
    snprintf(status, sizeof(status), "@BUS:%03u:TX=%u:RX=%u:ERR=%02lX:MS=%lu:HEX=",
             (unsigned)id, (unsigned)probe.transmitted, (unsigned)probe.received_count,
             (unsigned long)probe.uart_errors, (unsigned long)probe.elapsed_ms);
    tx_pc(status);
    for (index = 0; index < probe.received_count && index < SERVO_PROBE_RAW_CAPACITY; ++index) {
        raw[2u * index] = hex[probe.raw[index] >> 4];
        raw[2u * index + 1u] = hex[probe.raw[index] & 0x0fu];
    }
    memcpy(raw + 2u * index, "!\r\n", 4u);
    tx_pc(raw);
}

static void command(const char *frame)
{
    int first;
    int last;
    int repeat;
    int duration;
    int used = 0;
    char value[20];
    u8 joint;

    if (strcmp(frame, "$DST!") == 0) {
        Motion_StopAll();
    } else if (strcmp(frame, "$DJR!") == 0) {
        Motion_Home();
    } else if (strcmp(frame, "$RST!") == 0) {
        Motion_StopAll();
        NVIC_SystemReset();
    } else if (strcmp(frame, "$GETA!") == 0) {
        tx_pc("AAA");
    } else if (strlen(frame) == 9u && strncmp(frame, "$BUS:", 5u) == 0 && frame[8] == '!' &&
               (first = digits(frame + 5, 3)) >= 0 && first < 255) {
        probe_servo((u8)first);
    } else if (strcmp(frame, "$DRS!") == 0) {
        tx_pc("module:\r\nbias:");
        for (joint = 0; joint < DJ_NUM; ++joint) {
            snprintf(value, sizeof(value), "%d  ", info.dj_bias_pwm[joint]);
            tx_pc(value);
        }
        tx_pc("\r\npreCmd:");
        tx_pc((const char *)info.pre_cmd);
    } else if (sscanf(frame, "$DST:%d!%n", &first, &used) == 1 && used && first >= 0 && first < DJ_NUM) {
        Motion_StopJoint((u8)first);
    } else if (sscanf(frame, "$DGS:%d!%n", &first, &used) == 1 && used && valid_group(first)) {
        Motion_RunGroup((u16)first, (u16)first, 1);
    } else if (sscanf(frame, "$DGT:%d-%d,%d!%n", &first, &last, &repeat, &used) == 3 && used &&
               valid_group(first) && valid_group(last) && repeat >= 0 && repeat <= 65535) {
        Motion_RunGroup((u16)first, (u16)last, (u16)repeat);
    } else if (!Motion_IsBusy() && sscanf(frame, "$PTG:%d-%d!%n", &first, &last, &used) == 2 && used &&
               valid_group(first) && valid_group(last)) {
        if (first > last) {
            const int swap = first;
            first = last;
            last = swap;
        }
        while (first <= last) {
            if (read_group((u16)first)) {
                tx_pc((const char *)action);
                tx_pc("\r\n");
            }
            ++first;
        }
    } else if (sscanf(frame, "$KMS:%d,%d,%d,%d!%n", &first, &last, &repeat, &duration, &used) == 4 && used) {
        move_xyz(first, last, repeat, duration);
    } else if (strcmp(frame, "$QC!") == 0) {
        Motion_RunGroup(3, 7, 1);
    } else if (strcmp(frame, "$ZC!") == 0) {
        Motion_RunGroup(8, 12, 1);
    } else if (strcmp(frame, "$YC!") == 0) {
        Motion_RunGroup(13, 17, 1);
    } else if (strcmp(frame, "$QP!") == 0) {
        Motion_RunGroup(18, 21, 1);
    } else if (strcmp(frame, "$ZP!") == 0) {
        Motion_RunGroup(22, 26, 1);
    } else if (strcmp(frame, "$YP!") == 0) {
        Motion_RunGroup(27, 31, 1);
    } else if (strcmp(frame, "$QS!") == 0) {
        Motion_RunGroup(1, 1, 1);
    } else if (strcmp(frame, "$JQ!") == 0) {
        Motion_SetJoint(5, 1700, 1500);
    } else if (strcmp(frame, "$FX!") == 0) {
        Motion_SetJoint(5, 1200, 1500);
    }
}

void Motion_Serial(u8 *frame, u8 mode)
{
    if (mode == 1u) {
        command((const char *)frame);
    } else if (mode == 2u || mode == 3u) {
        apply_action((const char *)frame);
    } else if (mode == 4u) {
        save_group((char *)frame);
    }
}

static void read_info(void)
{
    u8 joint;
    w25x_init();
    w25x_read((u8 *)&info, FLASH_INFO_ADDR, sizeof(info));
    spiFlahsOn(0);
    if (info.version != FACTORY_VERSION) {
        info.version = FACTORY_VERSION;
        info.dj_record_num = 0;
    }
    if (info.pre_cmd[PRE_CMD_SIZE] != FLASH_VALID || memchr(info.pre_cmd, '\0', PRE_CMD_SIZE) == NULL) {
        memset(info.pre_cmd, 0, sizeof(info.pre_cmd));
    }
    for (joint = 0; joint < DJ_NUM; ++joint) {
        if (info.dj_bias_pwm[DJ_NUM] != FLASH_VALID ||
            info.dj_bias_pwm[joint] < -500 || info.dj_bias_pwm[joint] > 500) {
            info.dj_bias_pwm[joint] = 0;
        }
    }
    info.dj_bias_pwm[DJ_NUM] = FLASH_VALID;
}

void Motion_Init(void)
{
    u8 joint;
    setup_kinematics(110, 105, 75, 190, &ik);
    read_info();
    for (joint = 0; joint < DJ_NUM; ++joint) {
        pwm[joint].pulse = clamp_pwm(1500 + info.dj_bias_pwm[joint]);
        pwm[joint].target = pwm[joint].pulse;
    }
#if JIBOT_FACTORY_AUTOSTART
    Motion_Home();
    if (info.pre_cmd[PRE_CMD_SIZE] == FLASH_VALID) {
        u8 start[PRE_CMD_SIZE + 1];
        memcpy(start, info.pre_cmd, PRE_CMD_SIZE);
        start[PRE_CMD_SIZE] = '\0';
        Motion_Serial(start, start[0] == '$' ? 1u : 3u);
    }
#endif
}
