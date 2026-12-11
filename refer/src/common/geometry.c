#include "geometry.h"
#include "utils_math.h"

void lla2ecef(
    double lat,      // rad
    double lon,      // rad
    double alt,      // m
    double *result   // length = 3 → {x, y, z}
) {
    const double a  = 6378137.0;                 // WGS84 semi-major axis
    const double e2 = 6.69437999014e-3;          // first eccentricity squared

    double sin_phi = sin(lat);
    double cos_phi = cos(lat);
    double sin_lam = sin(lon);
    double cos_lam = cos(lon);

    // radius of curvature
    double N = a / sqrt(1.0 - e2 * sin_phi * sin_phi);

    double x = (N + alt) * cos_phi * cos_lam;
    double y = (N + alt) * cos_phi * sin_lam;
    double z = (N * (1.0 - e2) + alt) * sin_phi;

    result[0] = x;
    result[1] = y;
    result[2] = z;
}

void enu2ecef(double lat, double lon, double *result)
{
    double sin_lat = sin(lat);
    double cos_lat = cos(lat);
    double sin_lon = sin(lon);
    double cos_lon = cos(lon);

    // Row 0
    result[0] = -sin_lon;
    result[1] = -sin_lat * cos_lon;
    result[2] =  cos_lat * cos_lon;

    // Row 1
    result[3] =  cos_lon;
    result[4] = -sin_lat * sin_lon;
    result[5] =  cos_lat * sin_lon;

    // Row 2
    result[6] = 0.0;
    result[7] = cos_lat;
    result[8] = sin_lat;
}

void ecef2ned_matrix(double lat, double lon, double *result)
{
    double sin_lat = sin(lat);
    double cos_lat = cos(lat);
    double sin_lon = sin(lon);
    double cos_lon = cos(lon);

    // Row 0
    result[0] = -sin_lat * cos_lon;
    result[1] = -sin_lat * sin_lon;
    result[2] =  cos_lat;

    // Row 1
    result[3] = -sin_lon;
    result[4] =  cos_lon;
    result[5] =  0.0;

    // Row 2
    result[6] = -cos_lat * cos_lon;
    result[7] = -cos_lat * sin_lon;
    result[8] = -sin_lat;
}

void ecef2ned(double lat_ref, double lon_ref, double alt_ref,
                 double x, double y, double z,
                 double *ned_output)   // length = 3
{
    double ecef_ref[3];
    lla2ecef(lat_ref, lon_ref, alt_ref, ecef_ref);

    // ecef_relative = [x - x_ref, y - y_ref, z - z_ref]
    double ecef_rel[3] = {
        x - ecef_ref[0],
        y - ecef_ref[1],
        z - ecef_ref[2]
    };

    // Rotation matrix 3×3
    double R[9];
    ecef2ned_matrix(lat_ref, lon_ref, R);

    // ned = R * ecef_relative
    ned_output[0] = R[0] * ecef_rel[0] + R[1] * ecef_rel[1] + R[2] * ecef_rel[2];
    ned_output[1] = R[3] * ecef_rel[0] + R[4] * ecef_rel[1] + R[5] * ecef_rel[2];
    ned_output[2] = R[6] * ecef_rel[0] + R[7] * ecef_rel[1] + R[8] * ecef_rel[2];
}

void ned2ecef(double lat, double lon, double alt,
                 double north, double east, double down,
                 double *ecef_output)   // length = 3
{
    // reference ECEF coordinate
    double ecef_ref[3];
    lla2ecef(lat, lon, alt, ecef_ref);

    // NED -> ECEF rotation = transpose(ECEF->NED)
    double Rned[9];
    ecef2ned_matrix(lat, lon, Rned);

    double Rt[9] = {
        Rned[0], Rned[3], Rned[6],
        Rned[1], Rned[4], Rned[7],
        Rned[2], Rned[5], Rned[8]
    };

    double ned[3] = {north, east, down};

    // ecef = Rt * ned + ecef_ref
    ecef_output[0] = Rt[0] * ned[0] + Rt[1] * ned[1] + Rt[2] * ned[2] + ecef_ref[0];
    ecef_output[1] = Rt[3] * ned[0] + Rt[4] * ned[1] + Rt[5] * ned[2] + ecef_ref[1];
    ecef_output[2] = Rt[6] * ned[0] + Rt[7] * ned[1] + Rt[8] * ned[2] + ecef_ref[2];
}

void skew_matrix(double *q, double *result)   // q=3, result=9
{
    double x = q[0];
    double y = q[1];
    double z = q[2];

    result[0] =  0.0; result[1] = -z;  result[2] =  y;
    result[3] =  z;   result[4] =  0.0; result[5] = -x;
    result[6] = -y;   result[7] =  x;   result[8] = 0.0;
}

void quaternion_product(double *q1, double *q2, double *out)   // all length=4
{
    double w1 = q1[0], x1 = q1[1], y1 = q1[2], z1 = q1[3];
    double w2 = q2[0], x2 = q2[1], y2 = q2[2], z2 = q2[3];

    out[0] = w1*w2 - x1*x2 - y1*y2 - z1*z2;
    out[1] = w1*x2 + x1*w2 + y1*z2 - z1*y2;
    out[2] = w1*y2 - x1*z2 + y1*w2 + z1*x2;
    out[3] = w1*z2 + x1*y2 - y1*x2 + z1*w2;
}

void quaternion_normalize(const double *q, double *result)
{
    double norm = sqrt(q[0]*q[0] + q[1]*q[1] +
                       q[2]*q[2] + q[3]*q[3]);

    if (norm == 0.0) {
        result[0] = q[0];
        result[1] = q[1];
        result[2] = q[2];
        result[3] = q[3];
        return;
    }

    result[0] = q[0] / norm;
    result[1] = q[1] / norm;
    result[2] = q[2] / norm;
    result[3] = q[3] / norm;
}

void quaternion_conjugate(const double *q, double *result)
{
    // q = [w, x, y, z]
    result[0] = q[0];      // w  
    result[1] = -q[1];     // -x
    result[2] = -q[2];     // -y
    result[3] = -q[3];     // -z
}

void get_quat(double roll, double pitch, double yaw, double *q_out)
{
    double half_roll  = roll  * 0.5;
    double half_pitch = pitch * 0.5;
    double half_yaw   = yaw   * 0.5;

    // q_yaw = [cos(y/2), 0, 0, sin(y/2)]
    double q_yaw[4] = {
        cos(half_yaw),
        0.0,
        0.0,
        sin(half_yaw)
    };

    // q_pitch = [cos(p/2), 0, sin(p/2), 0]
    double q_pitch[4] = {
        cos(half_pitch),
        0.0,
        sin(half_pitch),
        0.0
    };

    // q_roll = [cos(r/2), sin(r/2), 0, 0]
    double q_roll[4] = {
        cos(half_roll),
        sin(half_roll),
        0.0,
        0.0
    };

    // temp = quaternion_product(q_pitch, q_roll)
    double temp[4];
    quaternion_product(q_pitch, q_roll, temp);

    // q = quaternion_product(q_yaw, temp)
    quaternion_product(q_yaw, temp, q_out);
}

// q = [q0, q1, q2, q3]
// T là matrix 3x3 dạng mảng 1 chiều: T[row * 3 + col]
void get_transformation_matrix(const double *q, double *T) {

    double q0 = q[0];
    double q1 = q[1];
    double q2 = q[2];
    double q3 = q[3];

    // Precompute reused terms (giảm số phép nhân y như PyTorch optimize)
    double q1q1 = q1 * q1;
    double q2q2 = q2 * q2;
    double q3q3 = q3 * q3;

    double q1q2 = q1 * q2;
    double q1q3 = q1 * q3;
    double q2q3 = q2 * q3;

    double q0q1 = q0 * q1;
    double q0q2 = q0 * q2;
    double q0q3 = q0 * q3;

    // Row 0
    T[0*3 + 0] = 1.0 - 2.0 * (q2q2 + q3q3);
    T[0*3 + 1] = 2.0 * (q1q2 - q0q3);
    T[0*3 + 2] = 2.0 * (q1q3 + q0q2);

    // Row 1
    T[1*3 + 0] = 2.0 * (q1q2 + q0q3);
    T[1*3 + 1] = 1.0 - 2.0 * (q1q1 + q3q3);
    T[1*3 + 2] = 2.0 * (q2q3 - q0q1);

    // Row 2
    T[2*3 + 0] = 2.0 * (q1q3 - q0q2);
    T[2*3 + 1] = 2.0 * (q2q3 + q0q1);
    T[2*3 + 2] = 1.0 - 2.0 * (q1q1 + q2q2);
}



void quaternion_rotation(const double *q, const double *v, double *out)
{
    double q0 = q[0];
    double q1 = q[1];
    double q2 = q[2];
    double q3 = q[3];

    // Precompute reused terms
    double q1q1 = q1*q1;
    double q2q2 = q2*q2;
    double q3q3 = q3*q3;

    double q1q2 = q1*q2;
    double q1q3 = q1*q3;
    double q2q3 = q2*q3;

    double q0q1 = q0*q1;
    double q0q2 = q0*q2;
    double q0q3 = q0*q3;

    // Build rotation matrix R (flattened 3×3)
    double R[9];

    R[0] = 1.0 - 2.0*(q2q2 + q3q3);
    R[1] = 2.0*(q1q2 - q0q3);
    R[2] = 2.0*(q1q3 + q0q2);

    R[3] = 2.0*(q1q2 + q0q3);
    R[4] = 1.0 - 2.0*(q1q1 + q3q3);
    R[5] = 2.0*(q2q3 - q0q1);

    R[6] = 2.0*(q1q3 - q0q2);
    R[7] = 2.0*(q2q3 + q0q1);
    R[8] = 1.0 - 2.0*(q1q1 + q2q2);

    // Matrix-vector multiply: out = R * v
    out[0] = R[0]*v[0] + R[1]*v[1] + R[2]*v[2];
    out[1] = R[3]*v[0] + R[4]*v[1] + R[5]*v[2];
    out[2] = R[6]*v[0] + R[7]*v[1] + R[8]*v[2];
}

void quaternion_jacobian_rotation(const double *q, const double *v, double *J, int normalize)
{
    double qn[4];

    const double *QQ = q;

    if (normalize) {
        quaternion_normalize(q, qn);
        QQ = qn;
    }

    double q0 = QQ[0];
    double q1 = QQ[1];
    double q2 = QQ[2];
    double q3 = QQ[3];

    double vx = v[0];
    double vy = v[1];
    double vz = v[2];

    // --- Row 0 ---
    J[0*4 + 0] = -2.0*q3*vy + 2.0*q2*vz;
    J[0*4 + 1] =  2.0*q2*vy + 2.0*q3*vz;
    J[0*4 + 2] = -4.0*q2*vx + 2.0*q1*vy + 2.0*q0*vz;
    J[0*4 + 3] = -4.0*q3*vx - 2.0*q0*vy + 2.0*q1*vz;

    // --- Row 1 ---
    J[1*4 + 0] =  2.0*q3*vx - 2.0*q1*vz;
    J[1*4 + 1] =  2.0*q2*vx - 4.0*q1*vy - 2.0*q0*vz;
    J[1*4 + 2] =  2.0*q1*vx + 2.0*q3*vz;
    J[1*4 + 3] =  2.0*q0*vx - 4.0*q3*vy + 2.0*q2*vz;

    // --- Row 2 ---
    J[2*4 + 0] = -2.0*q2*vx + 2.0*q1*vy;
    J[2*4 + 1] =  2.0*q3*vx + 2.0*q0*vy - 4.0*q1*vz;
    J[2*4 + 2] = -2.0*q0*vx + 2.0*q3*vy - 4.0*q2*vz;
    J[2*4 + 3] =  2.0*q1*vx + 2.0*q2*vy;
}

void get_euler_angles(const double *q, double *euler_out)
{
    double qn[4];
    quaternion_normalize(q, qn);

    double q0 = qn[0];
    double q1 = qn[1];
    double q2 = qn[2];
    double q3 = qn[3];

    // ------------------------
    // Roll (atan2)
    // roll = atan2(2(q0 q1 + q2 q3), 1 - 2(q1^2 + q2^2))
    // ------------------------
    double roll_num = 2.0 * (q0*q1 + q2*q3);
    double roll_den = 1.0 - 2.0 * (q1*q1 + q2*q2);
    double roll = atan2(roll_num, roll_den);

    // ------------------------
    // Pitch (asin)
    // pitch = asin(clamp(2(q0 q2 - q1 q3), -1, 1))
    // ------------------------
    double pitch_val = 2.0 * (q0*q2 - q1*q3);

    // clamp [-1, 1]
    if (pitch_val > 1.0) pitch_val = 1.0;
    if (pitch_val < -1.0) pitch_val = -1.0;

    double pitch = asin(pitch_val);

    // ------------------------
    // Yaw (atan2)
    // yaw = atan2(2(q0 q3 + q1 q2), 1 - 2(q2^2 + q3^2))
    // ------------------------
    double yaw_num = 2.0 * (q0*q3 + q1*q2);
    double yaw_den = 1.0 - 2.0 * (q2*q2 + q3*q3);
    double yaw = atan2(yaw_num, yaw_den);

    euler_out[0] = roll;
    euler_out[1] = pitch;
    euler_out[2] = yaw;
}


void get_rotation_euler_matrix(double roll, double pitch, double yaw, double *R_out)
{
    double cr = cos(roll);
    double sr = sin(roll);
    double cp = cos(pitch);
    double sp = sin(pitch);
    double cy = cos(yaw);
    double sy = sin(yaw);

    // R_x
    double R_x[9] = {
        1,   0,   0,
        0,  cr, -sr,
        0,  sr,  cr
    };

    // R_y
    double R_y[9] = {
         cp, 0, sp,
         0,  1, 0,
        -sp, 0, cp
    };

    // R_z
    double R_z[9] = {
         cy, -sy, 0,
         sy,  cy, 0,
         0,    0, 1
    };

    // temp = R_y * R_x
    double temp[9];
    matrix_multiply(R_y,R_x, temp, 3, 3, 3);
    // R_out = R_z * temp
    matrix_multiply(R_z,temp, R_out, 3, 3, 3);
}



void get_dR_dyaw(double roll, double pitch, double yaw, double *dR_out)
{
    double cr = cos(roll);
    double sr = sin(roll);
    double cp = cos(pitch);
    double sp = sin(pitch);
    double cy = cos(yaw);
    double sy = sin(yaw);

    // Derivative of Rz wrt yaw
    double dRz[9] = {
        -sy, -cy, 0,
         cy, -sy, 0,
          0,   0,  0
    };

    // Ry
    double Ry[9] = {
        cp, 0, sp,
        0,  1, 0,
       -sp, 0, cp
    };

    // Rx
    double Rx[9] = {
        1, 0, 0,
        0, cr, -sr,
        0, sr, cr
    };

    // temp = dRz * Ry
    double temp[9];
    matrix_multiply(dRz,Ry, temp, 3, 3, 3);

    // dR_out = temp * Rx
    matrix_multiply(temp,Rx, dR_out, 3, 3, 3);
}

double normalize_angle(double angle, double min_angle, double max_angle)
{
    double range_width = max_angle - min_angle;

    // Python modulo equivalent for floating-point:
    double normalized = fmod(angle - min_angle, range_width);

    if (normalized < 0)
        normalized += range_width;

    return normalized + min_angle;
}

