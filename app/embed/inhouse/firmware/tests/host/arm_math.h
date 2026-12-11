#ifndef HOST_ARM_MATH_H
#define HOST_ARM_MATH_H
/* Portable CMSIS reference operations for host numerical tests only.
 * Firmware continues to compile against the real CMSIS implementation. */
#include <assert.h>
#include <math.h>
#include <stdint.h>
typedef float float32_t;
typedef struct { uint16_t numRows, numCols; float *pData; } arm_matrix_instance_f32;
static inline void arm_mat_init_f32(arm_matrix_instance_f32 *m, uint16_t r, uint16_t c, float *p)
{ m->numRows=r; m->numCols=c; m->pData=p; }
static inline int arm_mat_add_f32(const arm_matrix_instance_f32 *a, const arm_matrix_instance_f32 *b, arm_matrix_instance_f32 *o)
{ for (unsigned i=0; i<(unsigned)a->numRows*a->numCols; ++i) o->pData[i]=a->pData[i]+b->pData[i]; return 0; }
static inline int arm_mat_mult_f32(const arm_matrix_instance_f32 *a, const arm_matrix_instance_f32 *b, arm_matrix_instance_f32 *o)
{
    assert(a->pData != o->pData && b->pData != o->pData);
    assert(a->numCols==b->numRows);
    for (unsigned i=0; i<a->numRows; ++i)
        for (unsigned j=0; j<b->numCols; ++j) {
            float s=0;
            for (unsigned k=0; k<a->numCols; ++k) s+=a->pData[i*a->numCols+k]*b->pData[k*b->numCols+j];
            o->pData[i*b->numCols+j]=s;
        }
    return 0;
}
static inline int arm_mat_trans_f32(const arm_matrix_instance_f32 *a, arm_matrix_instance_f32 *o)
{
    assert(a->pData!=o->pData);
    for (unsigned i=0; i<a->numRows; ++i)
        for (unsigned j=0; j<a->numCols; ++j) o->pData[j*a->numRows+i]=a->pData[i*a->numCols+j];
    return 0;
}
static inline void arm_scale_f32(const float *a, float s, float *o, uint32_t n)
{ for(uint32_t i=0; i<n; ++i) o[i]=a[i]*s; }
static inline void arm_power_f32(const float *a, uint32_t n, float *o)
{ float s=0; for(uint32_t i=0; i<n; ++i) s+=a[i]*a[i]; *o=s; }
static inline int arm_sqrt_f32(float x, float *o) { *o=sqrtf(x); return 0; }
#endif
