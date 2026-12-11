#include "vqf.hpp"

// Identical causal sensor sequence and magnetic freshness as the ERF replay.
static void run_impl(int dof, double dt, double mag_dt, unsigned long n, const double *gyro,
    const double *acc, const double *mag, const bool *fresh, double *q,
    double *bias, double *sigma, bool *rest, bool *disturbed)
{
    VQF filter(dt,dt,mag_dt);
    for (unsigned long i=0; i<n; ++i) {
        filter.updateGyr(gyro+3*i);
        filter.updateAcc(acc+3*i);
        if (dof == 9 && fresh[i]) filter.updateMag(mag+3*i);
        if (dof == 9) filter.getQuat9D(q+4*i);
        else filter.getQuat6D(q+4*i);
        sigma[i]=filter.getBiasEstimate(bias+3*i);
        rest[i]=filter.getRestDetected();
        disturbed[i]=filter.getMagDistDetected();
    }
}

extern "C" void run_vqf_mode(int dof, double dt, double mag_dt, unsigned long n,
    const double *gyro, const double *acc, const double *mag, const bool *fresh,
    double *q, double *bias, double *sigma, bool *rest, bool *disturbed)
{
    run_impl(dof, dt, mag_dt, n, gyro, acc, mag, fresh, q, bias, sigma, rest, disturbed);
}

// Keep the original 9D entry point for saved experiment scripts.
extern "C" void run_vqf(double dt, double mag_dt, unsigned long n, const double *gyro,
    const double *acc, const double *mag, const bool *fresh, double *q,
    double *bias, double *sigma, bool *rest, bool *disturbed)
{
    run_impl(9, dt, mag_dt, n, gyro, acc, mag, fresh, q, bias, sigma, rest, disturbed);
}
