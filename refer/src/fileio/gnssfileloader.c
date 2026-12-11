#include "geometry.h"
#include "utils_math.h"
#include "loader.h"

void process_gnss_data(
        double *gnss_data,       // input 7 phần tử
        double *attitude,        // quaternion (4)
        double *gnss_ref_pos,    // vector (3)
        double *measurement_vector,    // output (7)
        double *measurement_noise_gnss      // output (7*7)
    )
{
    // --- 1. Lấy dữ liệu GNSS ---
    double x_gnss = gnss_data[1];
    double y_gnss = gnss_data[2];
    double z_gnss = gnss_data[3];

    double pos_noise = gnss_data[4] * gnss_data[4];
    double heading = gnss_data[5];
    double heading_noise = gnss_data[6] * gnss_data[6];

    // --- 2. Tính correction bằng quaternion ---
    double gnss_corr[3];
    quaternion_rotation(attitude, gnss_ref_pos, gnss_corr);
    // --- 3. Tọa độ robot origin ---
    double x = x_gnss - gnss_corr[0];
    double y = y_gnss - gnss_corr[1];
    double z = z_gnss - gnss_corr[2];

    // --- 4. measurement_vector = [x, y, z, 0, 0, 0, heading] ---
    measurement_vector[0] = x;
    measurement_vector[1] = y;
    measurement_vector[2] = z;
    measurement_vector[3] = 0.0;
    measurement_vector[4] = 0.0;
    measurement_vector[5] = 0.0;
    measurement_vector[6] = heading;

    // --- 5. measurement_noise vector ---
    double measurement_noise[7];
    measurement_noise[0] = pos_noise;
    measurement_noise[1] = pos_noise;
    measurement_noise[2] = pos_noise;
    measurement_noise[3] = 1e6;
    measurement_noise[4] = 1e6;
    measurement_noise[5] = 1e6;
    measurement_noise[6] = heading_noise;

    create_diagonal_matrix(measurement_noise,7, measurement_noise_gnss);
}

// ======================================================================
// Build covariance matrix: diag(noise)
// ======================================================================
void build_gnss_covariance_matrix(
        double *noise_vec,  // input (7)
        double *cov_out,          // output 7×7 diagonal matrix
        int dim
    )
{
    // Zero matrix
    for (int i = 0; i < dim * dim; i++)
        cov_out[i] = 0.0;

    // Write diagonal
    for (int i = 0; i < dim; i++)
        cov_out[i * dim + i] = noise_vec[i];
}
