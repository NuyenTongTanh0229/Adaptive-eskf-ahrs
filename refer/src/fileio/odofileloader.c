#include "loader.h"
#include "utils_math.h"




void compute_odometry_covariance(
    double roll,
    double pitch,
    double yaw,
    double *Vb,
    double delta_t_odo,
    double *cov_odo,   // 3x3 row-major
    double factor,
    double *cov_out          // 4x4 row-major
)
{  
    double R[9];
    get_rotation_euler_matrix(roll, pitch, yaw, R);

    double dR_dyaw[9];
    get_dR_dyaw(roll, pitch, yaw, dR_dyaw);

    // ∂V/∂dx = R(:,0)/dt -> column 0 of R: R[0], R[3], R[6]
    double dV_d_dx[3] = { R[0] / delta_t_odo, R[3] / delta_t_odo, R[6] / delta_t_odo };
    // ∂V/∂dy = R(:,1)/dt -> column 1: R[1], R[4], R[7]
    double dV_d_dy[3] = { R[1] / delta_t_odo, R[4] / delta_t_odo, R[7] / delta_t_odo };

    // ∂V/∂dyaw = dR_dyaw * Vb
    double dV_d_dyaw[3];
    matrix_multiply(dR_dyaw, Vb, dV_d_dyaw, 3,3,1);

    // Build Jacobian J (4 x 3) row-major:
    // rows: [d(Vx,Vy,Vz)/d(dx,dy,dyaw)] for Vx, Vy, Vz are rows 0..2
    // row 0 (Vx): [dV_dx[0], dV_dy[0], dV_d_dyaw[0]]
    // row 1 (Vy): [dV_dx[1], dV_dy[1], dV_d_dyaw[1]]
    // row 2 (Vz): [dV_dx[2], dV_dy[2], dV_d_dyaw[2]]
    // row 3 (yaw): [0, 0, factor]
    double J[4*3];
    J[0*3 + 0] = dV_d_dx[0];  J[0*3 + 1] = dV_d_dy[0];  J[0*3 + 2] = dV_d_dyaw[0];
    J[1*3 + 0] = dV_d_dx[1];  J[1*3 + 1] = dV_d_dy[1];  J[1*3 + 2] = dV_d_dyaw[1];
    J[2*3 + 0] = dV_d_dx[2];  J[2*3 + 1] = dV_d_dy[2];  J[2*3 + 2] = dV_d_dyaw[2];
    J[3*3 + 0] = 0.0;         J[3*3 + 1] = 0.0;         J[3*3 + 2] = factor;
    // temp = J (4x3) * cov_odo (3x3) -> temp (4x3)
    
    double temp[4*3];
    matrix_multiply(J, cov_odo, temp, 4, 3, 3);
    

    // cov4x4 = temp (4x3) * J^T (3x4) -> (4x4)
    // Note: matrix_multiply expects A(mxn), B(n x k). J^T is (3x4),
    // but we only have J (4x3). To multiply temp (4x3) * J^T(3x4),
    // treat J as transposed in B: we need B = J^T stored as 3x4.
    // Build Jt (3x4)
    double Jt[3*4];
    matrix_transpose(J, Jt, 4,3);
    double cov4x4[4*4];
    matrix_multiply(temp, Jt, cov4x4, 4, 3, 4);
    // add small diagonal regularization
    double diag_add_[4] = {1e-6, 1e-6, 1e-6, 1e-6};
    double diag_add[16];
    create_diagonal_matrix(diag_add_, 4, diag_add);
    matrix_add(cov4x4, diag_add, cov4x4,4, 4);
    
    // copy to output
    memcpy(cov_out, cov4x4, 16 * sizeof(double));
}


// ---------- main process_odometry_data ----------
/*
 odo_data: expected layout (row-major array)
   [t0, t1, dx, dy, dyaw, n00, n01, n02, n10, n11, n12, n20, n21, n22]
   -> from index 5 we have 9 numbers row-major (3x3)
 attitude: quaternion [4]
 dim_obs: measurement dimension (default 7)
 z_odo_out: array len 7 (output measurement)
 measurement_cov_out: array len dim_obs * dim_obs (row-major)
*/
void process_odometry_data(
    double *odo_data,
    double *attitude,
    double delta_t,
    int dim_obs,
    double *z_odo_out,
    double *measurement_cov_out
)
{    
    
    double t0 = odo_data[0];
    double t1 = odo_data[1];
    double dx = odo_data[2];
    double dy = odo_data[3];
    double dyaw = odo_data[4];

    double delta_t_odo = t1 - t0;
    if (delta_t_odo <= 0.0) delta_t_odo = 1e-2; // guard

    // extract 3x3 noise matrix (row-major) from odo_data[5..13]
    double cov_odo[9];
    for (int i = 0; i < 9; i++) {
        cov_odo[i] = odo_data[5 + i];
    }
    // get roll,pitch,yaw
    double euler[3];
    get_euler_angles(attitude, euler);

    double roll = euler[0];
    double pitch = euler[1];
    double yaw = euler[2];

    double factor = delta_t / delta_t_odo;
    double yaw_odo = yaw + dyaw * factor;

    // normalize to [-pi, pi]
    yaw_odo = fmod(yaw_odo + PI, 2.0 * PI);
    if (yaw_odo < 0.0) yaw_odo += 2.0 * PI;
    yaw_odo -= PI;

    // Vb
    double Vb[3] = { dx / delta_t_odo, dy / delta_t_odo, 0.0 };
    // Rotation matrix R(roll, pitch, yaw_odo)
    double R[9];
    get_rotation_euler_matrix(roll, pitch, yaw_odo, R);

    // V_world = R @ Vb
    double V_world[3];
    matrix_multiply(R, Vb, V_world, 3,3,1);

    // z_odo = [0,0,0, Vx, Vy, Vz, yaw_odo]
    z_odo_out[0] = 0.0;
    z_odo_out[1] = 0.0;
    z_odo_out[2] = 0.0;
    z_odo_out[3] = V_world[0];
    z_odo_out[4] = V_world[1];
    z_odo_out[5] = V_world[2];
    z_odo_out[6] = yaw_odo;
    

    // compute 4x4 covariance for [Vx Vy Vz yaw]
    double cov4x4[16];
    compute_odometry_covariance(roll, pitch, yaw_odo, Vb, delta_t_odo, cov_odo, factor, cov4x4);

    // build full measurement covariance dim_obs x dim_obs, default diag 1e6
    for (int i = 0; i < dim_obs; ++i)
        for (int j = 0; j < dim_obs; ++j)
            measurement_cov_out[i*dim_obs + j] = (i == j) ? 1e6 : 0.0;

    // insert cov4x4 into indices 3,4,5,6
    int idx[4] = {3,4,5,6};
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
            measurement_cov_out[idx[r]*dim_obs + idx[c]] = cov4x4[r*4 + c];
}