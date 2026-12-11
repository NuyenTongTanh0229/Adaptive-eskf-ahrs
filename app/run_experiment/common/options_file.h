#ifndef FUSION_OPTIONS_FILE_H
#define FUSION_OPTIONS_FILE_H
#include "fusion_options.h"
/* Transactional: errors leave options unchanged. Host filesystem adapter. */
int options_load_file(const char *path, fusion_options_t *options, char *error, size_t error_size);
#endif
