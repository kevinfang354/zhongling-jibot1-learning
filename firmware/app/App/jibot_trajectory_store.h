#ifndef JIBOT_TRAJECTORY_STORE_H
#define JIBOT_TRAJECTORY_STORE_H

#include "jibot_trajectory.h"

/* Main-loop calls. A failed load leaves record unchanged. */
int TrajectoryStore_Load(Trajectory *record);
int TrajectoryStore_Save(const Trajectory *record);

#endif
