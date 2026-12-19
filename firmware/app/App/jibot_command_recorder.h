#ifndef JIBOT_COMMAND_RECORDER_H
#define JIBOT_COMMAND_RECORDER_H

#include "z_type.h"

int CmdRec_Handle(const u8 *frame);
void CmdRec_Task(void);
void CmdRec_Cancel(void);
int CmdRec_IsRecording(void);
int CmdRec_IsPlaying(void);
void CmdRec_Move(u8 id, u16 pulse, u16 time);
void CmdRec_Stop(u8 id);

#endif
