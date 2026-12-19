/* Board-local replay. No heap, no flash writes, no interrupts used for motion. */
#include "jibot_flow.h"
#include <stdio.h>
#include <string.h>
#define CAP 192u
#define TICK 40u
#define LEASE 350u
typedef struct { uint16_t dt, p[6]; } Node;
enum { IDLE, LOADING, RUN, DONE, FAILED };
static Node path[CAP];
static unsigned phase, count, used, seg, part, parts;
static uint32_t start, last_contact, due;
static uint16_t digest;

int Flow_Active(void) { return phase == LOADING || phase == RUN; }

void Flow_Abort(void)
{
    int moving = phase == RUN;
    phase = FAILED;
    used = 0;
    if (moving) Flow_Halt();
}

static uint16_t crc(uint16_t c, const char *s, unsigned n)
{
    while (n--) {
        unsigned k;
        c ^= (uint16_t)((unsigned char)*s++ << 8);
        for (k=0;k<8;k++) c=(uint16_t)((c<<1)^((c&0x8000u)?0x1021u:0u));
    }
    return c;
}
static int number(const char *s, unsigned n, unsigned base)
{
    unsigned v=0;
    while(n--) {
        char ch=*s++;
        unsigned d;
        if (ch>='0' && ch<='9') d=(unsigned)(ch-'0');
        else if (ch>='A' && ch<='F') d=(unsigned)(ch-'A'+10);
        else return -1;
        if (d>=base) return -1;
        v=v*base+d;
    }
    return (int)v;
}
static int reject(void)
{
    Flow_Abort();
    Flow_Reply("@IPERR!\r\n");
    return 1;
}
static int expired(uint32_t now)
{
    return (phase==LOADING && now-last_contact>=1200u) ||
           (phase==RUN && now-last_contact>=LEASE);
}
static void begin_segment(void)
{
    part=0;
    parts=(path[seg].dt+TICK-1)/TICK;
    due=0;
}

/* Shape-preserving cubic Hermite: zero velocity at holds and direction changes.
   Same derivative on both sides of an interior knot, including unequal dt. */
static float tangent(unsigned i,unsigned j)
{
    float l,r,a,b;
    if (!i || i+1>=count) return 0;
    l=path[i].dt;
    r=path[i+1].dt;
    a=((int)path[i].p[j]-path[i-1].p[j])/l;
    b=((int)path[i+1].p[j]-path[i].p[j])/r;
    if (a*b<=0) return 0;
    return 3*(l+r)/((2*r+l)/a+(r+2*l)/b);
}
static unsigned sample(unsigned j,unsigned at)
{
    unsigned dt=path[seg].dt;
    int a=path[seg-1].p[j], b=path[seg].p[j];
    float x=(float)at/dt, y=1-x, p;
    if (at>=dt) return (unsigned)b;
    if (j==0 || j==5) p=a+(b-a)*x;
    else p=a+(b-a)*x*x*(3-2*x) + dt*x*y*(y*tangent(seg-1,j)-x*tangent(seg,j));
    if (p<(a<b?a:b)) p=(float)(a<b?a:b);
    if (p>(a>b?a:b)) p=(float)(a>b?a:b);
    return (unsigned)(p+0.5f);
}
static int validate_node(const char *f)
{
    static const int max_rate[]={200,320,320,280,300,220};
    int dt=number(f+7,4,10);
    unsigned j;
    if (used>=count || number(f+4,3,10)!=(int)used ||
        (used ? dt<120 : dt!=0)) return 0;
    path[used].dt=(uint16_t)dt;
    for(j=0;j<6;j++) {
        int p=number(f+11+4*j,4,10);
        if (p<500 || p>2500) return 0;
        if (used) {
            int dp=p-path[used-1].p[j];
            if (dp<0) dp=-dp;
            if ((!j && dp && dt<300) || dp*1000>max_rate[j]*dt) return 0;
        }
        path[used].p[j]=(uint16_t)p;
    }
    return 1;
}
int Flow_Command(const char *f,int unavailable)
{
    uint32_t now=Flow_Clock();
    char msg[56];
    unsigned n;
    if (expired(now)) Flow_Abort();
    if (!strcmp(f,"$IPV!")) { Flow_Reply("@IPV2!\r\n"); return 1; }
    if (!strcmp(f,"$IPQ!")) {
        if (phase==RUN) {
            unsigned i, at=now-start;
            last_contact=now;
            strcpy(msg,"@IPR:");
            for(i=0;i<6;i++) snprintf(msg+5+i*4,5,"%04u",sample(i,at));
            strcpy(msg+29,"!\r\n");
            Flow_Reply(msg);
        } else Flow_Reply(phase==DONE?"@IPDONE!\r\n":"@IPIDLE!\r\n");
        return 1;
    }
    if (strncmp(f,"$IP",3)) {
        if (!Flow_Active()) return 0;
        if (!strcmp(f,"$DST!")) {
            int was_run=phase==RUN;
            Flow_Abort();
            if (!was_run) Flow_Halt();
            return 1;
        }
        return reject();
    }
    n=(unsigned)strlen(f);
    if (n<10 || n>41 || f[n-1]!='!' || f[n-6]!='*' ||
        number(f+n-5,4,16)!=(int)crc(0xffff,f,n-6)) return reject();
    if (f[3]=='B' && n==13 && !Flow_Active() && !unavailable) {
        int size=number(f+4,3,10);
        if (size<2 || size>(int)CAP) return reject();
        count=(unsigned)size;
        used=0;
        digest=0xffff;
        phase=LOADING;
        last_contact=now;
        Flow_Reply("@IPB!\r\n");
        return 1;
    }
    if (phase!=LOADING || unavailable) return reject();
    if (f[3]=='D' && n==41 && validate_node(f)) {
        digest=crc(digest,f+4,31);
        snprintf(msg,sizeof(msg),"@IPD%03u!\r\n",used++);
        last_contact=now;
        Flow_Reply(msg);
        return 1;
    }
    if (f[3]=='G' && n==14 && used==count && number(f+4,4,16)==(int)digest) {
        seg=1;
        begin_segment();
        phase=RUN;
        start=last_contact=now;
        Flow_Reply("@IPGO!\r\n");
        return 1;
    }
    return reject();
}

void Flow_Task(void)
{
    uint32_t now=Flow_Clock(), elapsed;
    unsigned dt,next,look,j;
    if (expired(now)) {Flow_Abort();return;}
    if (phase!=RUN) return;
    elapsed=now-start;
    if (elapsed<due) return;
    if (elapsed-due>20u) {Flow_Abort();return;} /* never fire a backlog */
    if (part==parts) {
        start+=path[seg].dt;
        if (++seg>=count) {phase=DONE;return;}
        begin_segment();
        elapsed=now-start;
    }
    dt=path[seg].dt;
    next=((part+1)*dt)/parts;
    /* A small look-ahead keeps adjacent bus ramps overlapped, never across a knot. */
    look=next+8u<dt ? next+8u : dt;
    for(j=0;j<6;j++) {
        int native=j==0 || j==5;
        unsigned at=native?dt:look;
        unsigned pulse;
        if (path[seg-1].p[j]==path[seg].p[j] || (native && part)) continue;
        pulse=sample(j,at);
        if (!native && part && at<dt && pulse==sample(j,due+8u)) continue;
        if (at<=elapsed || !Flow_Write(j,pulse,native?dt:at-elapsed)) {
            Flow_Abort();return;
        }
    }
    due=next;
    part++;
}

