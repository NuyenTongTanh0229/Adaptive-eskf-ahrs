#include "fusion.h"
#include "options_file.h"
#include <stdio.h>
int main(int argc, char **argv) {
    fusion_options_t options;
    options_default(&options);
    char error[256];
    if (options_load_file(argc>1 ? argv[1] : "config/fusion.conf", &options, error, sizeof(error))) {
        fprintf(stderr,"%s\n",error); return 1;
    }
    Filter filter;
    if (filter_init(&filter,&options)) return 1;
    printf("Filter initialized: bias startup %.3f s\n",options.bias.stable_duration);
    return 0;
}
