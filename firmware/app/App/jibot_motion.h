#ifndef JIBOT_MOTION_H
#define JIBOT_MOTION_H

#include "z_type.h"

#define JIBOT_JOINTS 6
#define JIBOT_PULSE_MIN 500
#define JIBOT_PULSE_MAX 2500

void Motion_Init(void);
void Motion_Task(void);
void Motion_SetJoint(u8 joint, u16 pulse, u16 time);
void Motion_SetPose(const u16 pose[JIBOT_JOINTS], u16 time);
void Motion_StopJoint(u8 joint);
void Motion_StopAll(void);
void Motion_Home(void);
int Motion_IsBusy(void);
void Motion_RunGroup(u16 first, u16 last, u16 repeat);
void Motion_CancelGroup(void);
void Motion_Serial(u8 *frame, u8 mode);

#endif
