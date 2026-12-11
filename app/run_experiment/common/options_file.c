#include "options_file.h"
#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static char *trim(char *s) {
    while (isspace((unsigned char)*s)) ++s;
    char *end=s+strlen(s);
    while (end>s && isspace((unsigned char)end[-1])) --end;
    *end=0; return s;
}
static int assign(fusion_options_t *o, const char *key, const char *value) {
    if (!strcmp(key,"ekf.frame")) {
        if (!strcmp(value,"ENU")) o->frame=FUSION_FRAME_ENU;
        else if (!strcmp(value,"NED")) o->frame=FUSION_FRAME_NED;
        else return -1;
        return 0;
    }
    char *end; errno=0;
    double v=strtod(value,&end);
    if (errno || end==value || *end) return -1;
    if (!strcmp(key,"ekf.DOF")) {
        if (v!=6 && v!=9) return -1;
        o->dof=(FusionDof)(int)v;
        return 0;
    }
#define SET(name, member) if (!strcmp(key,name)) {o->member=(float)v; return 0;}
    SET("init_P",eskf.init_P)
    /* Compatibility with the original flat gyro-bias keys. */
    SET("mag_norm_rel_tolerance",bias.mag_norm_rel_tolerance)
#define OPTION_FLOAT(member, value, lo, hi) SET(#member,member)
#define OPTION_NAMED_FLOAT(key, member, value, lo, hi) SET(#key,member)
#include "fusion_option_fields.def"
#undef OPTION_NAMED_FLOAT
#undef OPTION_FLOAT
#undef SET
    return -1;
}
int options_load_file(const char *path, fusion_options_t *options, char *error, size_t error_size) {
    const char *reason=NULL;
    FILE *file=NULL;
    unsigned line_no=0;
    if (error && error_size) *error=0;
    if (!path || !options) {reason="NULL path or options"; goto fail;}
    file=fopen(path,"r");
    if (!file) {reason="cannot open config"; goto fail;}
    fusion_options_t candidate=*options;
    char line[1024];
    while (fgets(line,sizeof(line),file)) {
        ++line_no;
        if (!strchr(line,'\n') && !feof(file)) {reason="line too long"; goto fail;}
        char *comment=strchr(line,'#'); if (comment) *comment=0;
        char *key=trim(line); if (!*key) continue;
        char *eq=strchr(key,'=');
        if (!eq) {reason="expected key = value"; goto fail;}
        *eq=0; key=trim(key); char *value=trim(eq+1);
        if (assign(&candidate,key,value)) {reason="unknown key or invalid value"; goto fail;}
    }
    if (ferror(file)) {reason="error reading config"; goto fail;}
    reason=options_validate(&candidate);
    if (reason) goto fail;
    fclose(file); *options=candidate; return 0;
fail:
    if (file) fclose(file);
    if (error && error_size) snprintf(error,error_size,"line %u: %s",line_no,reason);
    return -1;
}
