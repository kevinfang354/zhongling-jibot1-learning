#include "../app/App/jibot_flow.h"
#include <stdio.h>
uint32_t clock_ms;
int stopped,fail_tx;
unsigned n,events[32000][4];
char reply[96];
uint32_t Flow_Clock(void){return clock_ms;}
int Flow_Write(unsigned axis,unsigned p,unsigned dt){
    if(fail_tx||n>=32000) return 0;
    events[n][0]=clock_ms;events[n][1]=axis;events[n][2]=p;events[n][3]=dt;n++;
    return 1;
}
void Flow_Halt(void){stopped++;}
void Flow_Reply(const char *line){snprintf(reply,sizeof(reply),"%s",line);}
void tick(uint32_t t){clock_ms=t;Flow_Task();}
const char *request(const char *s,int busy){
    reply[0]=0;Flow_Command(s,busy);return reply;
}
void reset_fake(void){Flow_Abort();clock_ms=0;stopped=0;n=0;fail_tx=0;}
