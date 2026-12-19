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
/* Opt-in elbow experiment. $IPG retains the original cubic scheduler. */
static unsigned elbow_mode, elbow_end, elbow_duration;
static uint32_t elbow_start;
static int elbow_from, elbow_to;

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
/* The cubic minus a straight line is itself a cubic. Bounding its four
   Bezier controls bounds the entire interval, including between knots. */
static int elbow_fits(unsigned end,unsigned total)
{
    unsigned i,offset=0;
    float a=path[seg-1].p[2];
    float v=(path[end].p[2]-a)/total;
    for(i=seg;i<=end;i++){
        float h=path[i].dt;
        float e0=path[i-1].p[2]-a-v*offset;
        float e3=path[i].p[2]-a-v*(offset+h);
        float e1=e0+(tangent(i-1,2)-v)*h/3;
        float e2=e3-(tangent(i,2)-v)*h/3;
        if(e0>3.99f || e0< -3.99f || e3>3.99f || e3< -3.99f) return 0;
        if(e1>3.99f || e1< -3.99f || e2>3.99f || e2< -3.99f){
            /* Subdivide at u=1/2 to tighten the convex hull near stops. */
            float a1=(e0+e1)*0.5f, a2=(e0+2*e1+e2)*0.25f;
            float b1=(e1+2*e2+e3)*0.25f, b2=(e2+e3)*0.5f;
            if(a1>3.99f || a1< -3.99f || a2>3.99f || a2< -3.99f ||
               b1>3.99f || b1< -3.99f || b2>3.99f || b2< -3.99f) return 0;
        }
        offset+=path[i].dt;
    }
    return 1;
}
static void elbow_prepare(void)
{
    unsigned i,total=0;
    int direction=(int)path[seg].p[2]-path[seg-1].p[2];
    if(!elbow_mode || seg<=elbow_end || !direction) return;
    for(i=seg;i<count;i++){
        int step=(int)path[i].p[2]-path[i-1].p[2];
        total+=path[i].dt;
        if(total>1350 || direction*step<=0) break;
        if(elbow_fits(i,total)){
            elbow_end=i;
            elbow_duration=total;
            elbow_from=path[seg-1].p[2];
            elbow_to=path[i].p[2];
            elbow_start=start;
        }
    }
}
static unsigned sample(unsigned j,unsigned at)
{
    if(elbow_mode && j==2 && seg<=elbow_end){
        unsigned t=start-elbow_start+at;
        if(t>=elbow_duration) return (unsigned)elbow_to;
        return (unsigned)((int)elbow_from+(elbow_to-elbow_from)*((float)t/elbow_duration)+0.5f);
    }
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
    if (!strcmp(f,"$IPEV!")) { Flow_Reply("@IPE1!\r\n"); return 1; }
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
    if ((f[3]=='G' || f[3]=='E') && n==14 && used==count && number(f+4,4,16)==(int)digest) {
        seg=1;
        elbow_mode=(f[3]=='E');
        elbow_end=0;
        begin_segment();
        phase=RUN;
        start=last_contact=now;
        elbow_prepare();
        Flow_Reply(elbow_mode?"@IPEGO!\r\n":"@IPGO!\r\n");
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
        elbow_prepare();
        elapsed=now-start;
    }
    /* A new E ramp owns its full validated time. Move the shared segment
       origin before writing any axis, never a live ramp or the lease clock. */
    if (elbow_mode && !part && seg<=elbow_end && start==elbow_start && elapsed) {
        start=elbow_start=now;
        elapsed=0;
    }
    dt=path[seg].dt;
    next=((part+1)*dt)/parts;
    /* A small look-ahead keeps adjacent bus ramps overlapped, never across a knot. */
    look=next+8u<dt ? next+8u : dt;
    for(j=0;j<6;j++) {
        int native=j==0 || j==5;
        unsigned at=native?dt:look;
        unsigned pulse;
        if(elbow_mode && j==2 && seg<=elbow_end){
            if(!part && start==elbow_start){
                unsigned duration=elbow_duration;
                int jump=elbow_to-elbow_from;
                if(jump<0) jump=-jump;
                if(elapsed>=elbow_duration || duration<120 || (unsigned)jump*1000u>320u*duration ||
                   !Flow_Write(2,(unsigned)elbow_to,duration)){
                    Flow_Abort();return;
                }
            }
            continue;
        }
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
