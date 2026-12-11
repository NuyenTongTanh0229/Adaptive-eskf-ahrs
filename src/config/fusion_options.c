#include "fusion_options.h"
#include "filter.h"
#include <math.h>
#define OPTION_NAMED_FLOAT(key, member, value, lo, hi) OPTION_FLOAT(member, value, lo, hi)
void options_default(fusion_options_t *o) {
    *o = (fusion_options_t){.frame=FUSION_FRAME_ENU, .dof=FUSION_DOF_9};
#define OPTION_FLOAT(member, value, lo, hi) o->member = value;
#include "fusion_option_fields.def"
#undef OPTION_FLOAT
}
const char *options_validate(const fusion_options_t *o) {
    if (!o) return "options is NULL";
    if (o->frame!=FUSION_FRAME_ENU && o->frame!=FUSION_FRAME_NED) return "invalid frame";
    if (o->dof!=FUSION_DOF_6 && o->dof!=FUSION_DOF_9) return "invalid DOF (expected 6 or 9)";
#define OPTION_FLOAT(member, value, lo, hi) if (!isfinite(o->member) || o->member < lo || o->member > hi) return "invalid " #member;
#include "fusion_option_fields.def"
#undef OPTION_FLOAT
    if (o->adaptive.gyro_floor>GYRO_CEILING || o->adaptive.accel_floor>ACCEL_CEILING || o->adaptive.mag_floor>MAG_CEILING) return "variance floor exceeds ceiling";
    return NULL;
}
