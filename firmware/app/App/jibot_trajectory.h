#ifndef JIBOT_TRAJECTORY_H
#define JIBOT_TRAJECTORY_H

#include "jibot_motion.h"

#define TRAJECTORY_MAX_POINTS 26u
#define TRAJECTORY_DURATION_MS 5000u

typedef struct {
    u16 time_ms;
    u16 position[JIBOT_JOINTS];
} TrajectoryPoint;

typedef struct {
    u16 count;
    TrajectoryPoint points[TRAJECTORY_MAX_POINTS];
} Trajectory;

void Trajectory_Init(void);
void Trajectory_Task(void);
int Trajectory_HandleCommand(const u8 *frame);
void Trajectory_Cancel(void);
int Trajectory_IsRecording(void);
int Trajectory_IsPlaying(void);

#endif
