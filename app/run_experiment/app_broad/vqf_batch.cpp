#include "vqf.hpp"

// Thin ABI adapter; all estimation is performed by the cloned VQF core.
extern "C" void broad_vqf(double dt, unsigned long n, const double* gyr,
                          const double* acc, const double* mag, double* quat,
                          double* bias, double* sigma, bool* rest, bool* disturbed)
{
    VQF filter(dt);
    filter.updateBatch(gyr, acc, mag, n, nullptr, quat, nullptr, bias, sigma,
                       rest, disturbed);
}

extern "C" void broad_vqf_configured(double dt, unsigned long n, const double* gyr,
                          const double* acc, const double* mag, double* quat,
                          double* bias, double* sigma, bool* rest, bool* disturbed,
                          double tauAcc, double tauMag)
{
    VQFParams params;
    params.tauAcc = tauAcc;
    params.tauMag = tauMag;
    VQF filter(params, dt);
    filter.updateBatch(gyr, acc, mag, n, nullptr, quat, nullptr, bias, sigma,
                       rest, disturbed);
}
