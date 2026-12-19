#include "jibot_trajectory.h"
#include "jibot_trajectory_store.h"
#include "z_usart.h"
#include <stdio.h>
#include <string.h>

enum {
    SAMPLE_INTERVAL_MS = 200,
    FINAL_SAMPLE_MIN_MS = TRAJECTORY_DURATION_MS - 2 * SAMPLE_INTERVAL_MS,
    CAPTURE_RESERVE_MS = 190,
    APPROACH_MS = 2000,
    APPROACH_PAUSE_MS = 200
};

typedef enum {
    TRAJECTORY_IDLE,
    TRAJECTORY_RECORDING,
    TRAJECTORY_APPROACH,
    TRAJECTORY_PLAYING
} TrajectoryState;

static Trajectory current;
static Trajectory candidate;
static TrajectoryState state;
static u32 phase_started;
static u32 sample_started;
static u32 next_segment_at;
static u8 sample_active;
static u8 joint_index;
static u8 replay_index;
static u8 save_pending;
static u8 saved_to_flash;

static void reply(const char *text)
{
    uart1_send_str((u8 *)text);
}

void Trajectory_Init(void)
{
    state = TRAJECTORY_IDLE;
    save_pending = 0;
    current.count = 0;
    saved_to_flash = TrajectoryStore_Load(&current) != 0;
}

int Trajectory_IsRecording(void)
{
    return state == TRAJECTORY_RECORDING;
}

int Trajectory_IsPlaying(void)
{
    return state == TRAJECTORY_APPROACH || state == TRAJECTORY_PLAYING;
}

void Trajectory_Cancel(void)
{
    if (Trajectory_IsPlaying()) {
        Motion_StopAll();
        reply("@PLAY_STOPPED!\r\n");
    } else if (Trajectory_IsRecording()) {
        Motion_StopAll();
        reply("@REC_CANCELLED!\r\n");
    }
    state = TRAJECTORY_IDLE;
}

static void send_status(void)
{
    char text[55];
    if (Trajectory_IsRecording()) {
        snprintf(text, sizeof(text), "@REC_STATUS:RECORDING,%u!\r\n", (unsigned)candidate.count);
    } else if (Trajectory_IsPlaying()) {
        snprintf(text, sizeof(text), "@REC_STATUS:PLAYING,%u!\r\n", (unsigned)current.count);
    } else if (current.count == 0) {
        reply("@REC_STATUS:EMPTY!\r\n");
        return;
    } else {
        snprintf(text, sizeof(text), "@REC_STATUS:READY,%u,%s!\r\n", (unsigned)current.count,
                 saved_to_flash ? "FLASH" : (save_pending ? "PENDING" : "RAM"));
    }
    reply(text);
}

int Trajectory_HandleCommand(const u8 *frame)
{
    const char *text = (const char *)frame;
    if (strcmp(text, "$REC:STATUS!") == 0) {
        send_status();
    } else if (strcmp(text, "$REC:CANCEL!") == 0) {
        if (state == TRAJECTORY_IDLE) {
            reply("@TRAJ_IDLE!\r\n");
        } else {
            Trajectory_Cancel();
        }
    } else if (strcmp(text, "$REC!") == 0) {
        if (state != TRAJECTORY_IDLE || Motion_IsBusy()) {
            reply("@TRAJ_BUSY!\r\n");
        } else {
            candidate.count = 0;
            sample_active = 0;
            phase_started = HAL_GetTick();
            state = TRAJECTORY_RECORDING;
            reply("@REC_START:5000!\r\n");
        }
    } else if (strcmp(text, "$PLAY!") == 0) {
        if (state != TRAJECTORY_IDLE || Motion_IsBusy()) {
            reply("@TRAJ_BUSY!\r\n");
        } else if (current.count < 2) {
            reply("@PLAY_EMPTY!\r\n");
        } else {
            state = TRAJECTORY_APPROACH;
            reply("@PLAY_START!\r\n");
            Motion_SetPose(current.points[0].position, APPROACH_MS);
            phase_started = HAL_GetTick();
        }
    } else {
        return 0;
    }
    return 1;
}

static void finish_recording(void)
{
    char text[30];
    state = TRAJECTORY_IDLE;
    if (candidate.count < 2 ||
        candidate.points[candidate.count - 1u].time_ms < FINAL_SAMPLE_MIN_MS) {
        reply("@REC_INCOMPLETE!\r\n");
        return;
    }

    current = candidate;
    save_pending = 1;
    saved_to_flash = 0;
    snprintf(text, sizeof(text), "@REC_READY:%u!\r\n", (unsigned)current.count);
    reply(text);
}

static void record_task(u32 now)
{
    const u32 elapsed = now - phase_started;
    TrajectoryPoint *sample;
    char text[34];

    if (elapsed >= TRAJECTORY_DURATION_MS) {
        finish_recording();
        return;
    }
    if (!sample_active) {
        const u32 sample_gap = candidate.count == 0 ? elapsed : now - sample_started;
        if (candidate.count == TRAJECTORY_MAX_POINTS ||
            elapsed > TRAJECTORY_DURATION_MS - CAPTURE_RESERVE_MS ||
            (candidate.count != 0 && sample_gap < SAMPLE_INTERVAL_MS)) {
            return;
        }
        if (sample_gap > 2u * SAMPLE_INTERVAL_MS) {
            state = TRAJECTORY_IDLE;
            reply("@REC_INCOMPLETE!\r\n");
            return;
        }
        sample_started = now;
        joint_index = 0;
        sample_active = 1;
        candidate.points[candidate.count].time_ms = candidate.count == 0 ? 0 : (u16)elapsed;
    }

    /* One bounded query per loop keeps PS2 polling and serial stop responsive. */
    sample = &candidate.points[candidate.count];
    if (!tb_usart_read_servo_position(joint_index, &sample->position[joint_index])) {
        state = TRAJECTORY_IDLE;
        snprintf(text, sizeof(text), "@REC_READBACK_FAILED:%03u!\r\n", (unsigned)joint_index);
        reply(text);
        return;
    }
    if (++joint_index == JIBOT_JOINTS && HAL_GetTick() - phase_started <= TRAJECTORY_DURATION_MS) {
        ++candidate.count;
        sample_active = 0;
    }
}

static void playback_task(u32 now)
{
    u32 segment_end;
    u16 duration;
    if (state == TRAJECTORY_APPROACH) {
        if (now - phase_started < APPROACH_MS + APPROACH_PAUSE_MS) {
            return;
        }
        state = TRAJECTORY_PLAYING;
        phase_started = now;
        replay_index = 1;
        next_segment_at = now;
    }
    if ((int32_t)(now - next_segment_at) < 0) {
        return;
    }

    if (replay_index < current.count) {
        segment_end = phase_started + current.points[replay_index].time_ms;
        if ((int32_t)(segment_end - now) < 20) {
            Trajectory_Cancel();
            reply("@PLAY_TIMING_LOST!\r\n");
            return;
        }
        duration = (u16)(segment_end - now);
        Motion_SetPose(current.points[replay_index].position, duration);
        next_segment_at = segment_end;
        ++replay_index;
    } else if (replay_index == current.count) {
        next_segment_at = phase_started + TRAJECTORY_DURATION_MS;
        ++replay_index;
    } else {
        state = TRAJECTORY_IDLE;
        reply("@PLAY_DONE!\r\n");
    }
}

void Trajectory_Task(void)
{
    const u32 now = HAL_GetTick();
    if (Trajectory_IsRecording()) {
        record_task(now);
    } else if (Trajectory_IsPlaying()) {
        playback_task(now);
    } else if (save_pending && !Motion_IsBusy()) {
        save_pending = 0;
        saved_to_flash = TrajectoryStore_Save(&current) != 0;
        reply(saved_to_flash ? "@REC_SAVED!\r\n" : "@REC_RAM_ONLY!\r\n");
    }
}
