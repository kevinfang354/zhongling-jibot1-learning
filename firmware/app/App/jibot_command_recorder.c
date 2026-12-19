#include "jibot_command_recorder.h"
#include "jibot_motion.h"
#include "z_usart.h"
#include <stdio.h>
#include <string.h>

enum {
    RECORD_WINDOW_MS = 5000,
    COMMAND_CAPACITY = 256,
    MAX_LATE_MS = 100
};

typedef enum {
    IDLE,
    RECORDING,
    PLAYING
} RecorderState;

typedef enum {
    MOVE_JOINT,
    STOP_JOINT
} MoveKind;

typedef struct {
    u16 offset;
    u16 pulse;
    u16 duration;
    u8 id;
    u8 kind;
} CommandEvent;

typedef struct {
    u16 count;
    CommandEvent events[COMMAND_CAPACITY];
} CommandRecording;

static CommandRecording recordings[2];
static RecorderState state;
static u32 started;
static u16 next_event;
static u8 current_slot;

static void reply(const char *text)
{
    uart1_send_str((u8 *)text);
}

int CmdRec_IsRecording(void)
{
    return state == RECORDING;
}

int CmdRec_IsPlaying(void)
{
    return state == PLAYING;
}

void CmdRec_Cancel(void)
{
    if (state == IDLE) {
        return;
    }
    const RecorderState previous = state;
    state = IDLE;
    Motion_StopAll();
    reply(previous == PLAYING ? "@CMD_PLAY_STOPPED!\r\n" : "@CMD_REC_CANCELLED!\r\n");
}

int CmdRec_Handle(const u8 *frame)
{
    const char *text = (const char *)frame;
    if (strcmp(text, "$REC:CMD!") == 0) {
        if (state != IDLE || Motion_IsBusy()) {
            reply("@TRAJ_BUSY!\r\n");
        } else {
            recordings[1u - current_slot].count = 0;
            started = HAL_GetTick();
            state = RECORDING;
            reply("@CMD_REC_START:5000!\r\n");
        }
    } else if (strcmp(text, "$PLAY:CMD!") == 0) {
        if (state != IDLE || Motion_IsBusy()) {
            reply("@TRAJ_BUSY!\r\n");
        } else if (recordings[current_slot].count == 0) {
            reply("@CMD_PLAY_EMPTY!\r\n");
        } else {
            next_event = 0;
            started = HAL_GetTick();
            state = PLAYING;
            reply("@CMD_PLAY_START!\r\n");
        }
    } else {
        return 0;
    }
    return 1;
}

static void record_event(u8 kind, u8 id, u16 pulse, u16 duration)
{
    CommandRecording *draft = &recordings[1u - current_slot];
    const u32 elapsed = HAL_GetTick() - started;
    if (state != RECORDING || elapsed >= RECORD_WINDOW_MS || id >= JIBOT_JOINTS) {
        return;
    }
    if (draft->count == COMMAND_CAPACITY) {
        state = IDLE;
        reply("@CMD_REC_FULL!\r\n");
        return;
    }
    draft->events[draft->count++] = (CommandEvent){(u16)elapsed, pulse, duration, id, kind};
}

void CmdRec_Move(u8 id, u16 pulse, u16 time)
{
    record_event(MOVE_JOINT, id, pulse, time);
}

void CmdRec_Stop(u8 id)
{
    record_event(STOP_JOINT, id, 0, 0);
}

void CmdRec_Task(void)
{
    const u32 elapsed = HAL_GetTick() - started;
    if (state == RECORDING && elapsed >= RECORD_WINDOW_MS) {
        const u16 count = recordings[1u - current_slot].count;
        char result[30];
        state = IDLE;
        if (count == 0) {
            reply("@CMD_REC_EMPTY!\r\n");
            return;
        }
        current_slot = 1u - current_slot;
        snprintf(result, sizeof(result), "@CMD_REC_READY:%u!\r\n", (unsigned)count);
        reply(result);
    } else if (state == PLAYING) {
        const CommandRecording *take = &recordings[current_slot];
        if (elapsed >= RECORD_WINDOW_MS) {
            state = IDLE;
            Motion_StopAll();
            reply(next_event == take->count ? "@CMD_PLAY_DONE!\r\n" : "@CMD_PLAY_TIMING_LOST!\r\n");
            return;
        }
        if (next_event >= take->count || elapsed < take->events[next_event].offset) {
            return;
        }
        const CommandEvent *event = &take->events[next_event++];
        if (elapsed - event->offset > MAX_LATE_MS) {
            CmdRec_Cancel();
            reply("@CMD_PLAY_TIMING_LOST!\r\n");
        } else if (event->kind == MOVE_JOINT) {
            Motion_SetJoint(event->id, event->pulse, event->duration);
        } else {
            Motion_StopJoint(event->id);
        }
    }
}
