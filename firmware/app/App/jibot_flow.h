#ifndef JIBOT_FLOW_H
#define JIBOT_FLOW_H
#include <stdint.h>
int Flow_Active(void);
void Flow_Abort(void);
int Flow_Command(const char *frame, int unavailable);
void Flow_Task(void);
/* Hardware hooks; the same planner is linked with a simulated bus in tests. */
uint32_t Flow_Clock(void);
int Flow_Write(unsigned axis, unsigned pulse, unsigned ms);
void Flow_Halt(void);
void Flow_Reply(const char *line);
#endif
