#include "pid.h"
#include <stdlib.h>

static struct _pid pid[4];

void PID_init(int id)
{
    pid[id].SetSpeed         =     0;
    pid[id].ActualSpeed      =     0.0;
    pid[id].err              =     0.0;
    pid[id].err_last         =     0.0;
    pid[id].current          =     0.0;
    pid[id].integral         =     0.0;
    pid[id].Kp               =     0.0085;
    pid[id].Ki               =     0.000075;         //这里加大了积分环节的值
    pid[id].Kd               =     0.000;
    pid[id].umax             =     100;
    pid[id].umin             =     -100;
}

float PID_realize(int id, float speed, float actual_speed)
{
    int index;
    pid[id].SetSpeed=speed;
    pid[id].ActualSpeed = actual_speed;
    pid[id].err=pid[id].SetSpeed-pid[id].ActualSpeed;

   if(pid[id].ActualSpeed>pid[id].umax)  
    {
       if(abs(pid[id].err)>100)      
        {
            index=0;
        }
        else
        {
            index=1;
            if(pid[id].err>0)
            {
              pid[id].integral+=pid[id].err;
            }
        }
    }
    else if(pid[id].ActualSpeed<pid[id].umin)
    {
        if(abs(pid[id].err)>100)      //积分分离过程
        {
            index=0;
        }
        else
        {
            index=1;
            if(pid[id].err>0)
            {
            pid[id].integral+=pid[id].err;
            }
        }
    }
    else
    {
        if(abs(pid[id].err)>200)                    //积分分离过程
        {
            index=0;
        }
        else
        {  
            index=1;
            pid[id].integral+=pid[id].err;
        }
    }

    pid[id].current=pid[id].Kp*pid[id].err+index*pid[id].Ki*pid[id].integral+pid[id].Kd*(pid[id].err-pid[id].err_last);
    pid[id].err_last=pid[id].err;
    return pid[id].current;
}
