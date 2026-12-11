#include <stdlib.h>
#include <stdio.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <yaml.h>
#ifndef option_H
#define option_H
#include "filters.h"
#include "option.h"
#define MAX_PATH 512
#define MAX_Q 16

int update_params_from_yaml(const char *filename, Filter *filter);

#endif 