#include <stdlib.h>
#include <stdio.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <yaml.h>

#ifndef Run_H
#define Run_H
#include "loader.h"
#include "filters.h"


void FilterEstimator(
    Filter *filter,
    SensorDataList list,
    Results *results,
    int count,
    const char *Method,
    const char *Trajectory
);
#endif 