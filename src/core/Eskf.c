#include "filter.h"
#include "filter_internal.h"
#include "utils_math.h"

void init_params(Filter* filter) {
    fusion_options_t o; options_default(&o); (void)filter_init(filter, &o);
}
int filter_init(Filter *filter, const fusion_options_t *options) {
    if (!filter || options_validate(options)) return -1;
    /* Copy before clearing: options may point into the filter being reset. */
    fusion_options_t copy=*options;
    memset(filter,0,sizeof(*filter));
    filter->options=copy;
    adaptive_noise_init_config(&filter->noise,&copy.adaptive);
    filter->mag_sample_fresh=true;
    filter->dim_state=6;
    filter->dim_obs_acc=3;
    filter->dim_obs_mag=3;
    filter->q[0]=filter->gravity_gyro_q[0]=1;
    eye(filter->P,6);
    matrix_factor(filter->P,filter->P,6,6,copy.eskf.init_P);
    for (int i=3; i<6; ++i) filter->P[6*i+i]=filter->options.bias.sigma_init*filter->options.bias.sigma_init;
    filter->a_ref[2]=copy.frame==FUSION_FRAME_NED ? -1.0f : 1.0f;
    /* Magnetic north: +Y in ENU, +X in NED. Keep the historical ENU
     * horizontal scale; azimuth is independent of its magnitude. */
    filter->m_ref[copy.frame==FUSION_FRAME_NED ? 0 : 1]=0.866f;
    return 0;
}


void skew_symmetric(float x,float y,float z,float *w_out){

    w_out[0] =  0;
    w_out[1] = -z;
    w_out[2] = y;

    w_out[3] = z;
    w_out[4] = 0;
    w_out[5] = -x;

    w_out[6] = -y;
    w_out[7] = x;
    w_out[8] = 0;
}

void dcm(float qw, float qx, float qy, float qz, float *C_out) {

    float q_n[4] = {qw, qx,qy,qz};
    float norm_q = norm(q_n,4);
    if (norm_q > 1e-12) {
        qw /= norm_q;
        qx /= norm_q;
        qy /= norm_q;
        qz /= norm_q;
    }else {
        qw = 1.0f; qx = 0.0f; qy = 0.0f; qz = 0.0f;
    }

    float ww = qw * qw;
    float xx = qx * qx;
    float yy = qy * qy;
    float zz = qz * qz;
    float wx = qw * qx;
    float wy = qw * qy;
    float wz = qw * qz;
    float xy = qx * qy;
    float xz = qx * qz;
    float yz = qy * qz;

    // Direction Cosine Matrix (Row-major)
    C_out[0] = ww + xx - yy - zz;   // C11
    C_out[1] = 2.0 * (xy - wz);     // C12
    C_out[2] = 2.0 * (xz + wy);     // C13

    C_out[3] = 2.0 * (xy + wz);     // C21
    C_out[4] = ww - xx + yy - zz;   // C22
    C_out[5] = 2.0 * (yz - wx);     // C23

    C_out[6] = 2.0 * (xz - wy);     // C31
    C_out[7] = 2.0 * (yz + wx);     // C32
    C_out[8] = ww - xx - yy + zz;   // C33
}

// void F_matrix(Filter* filter,float w_x,float w_y,float w_z,float dt) {

//     float *F=filter->F;
//     eye(F,6);
//     float tx = dt * w_x;
//     float ty = dt * w_y;
//     float tz = dt * w_z;
//     // skew symmetric matrix
//     F[1] = tz; F[2] = -ty;
//     F[6] = -tz; F[8] = tx;
//     F[12] = ty; F[13] = -tx;
//     // for bias
//     F[3] = -dt; F[10] = -dt; F[17] = -dt;
// }

void F_matrix(Filter* filter,float w_x,float w_y,float w_z,float dt) {
    float phi[3]={w_x*dt,w_y*dt,w_z*dt};
    float theta2=phi[0]*phi[0]+phi[1]*phi[1]+phi[2]*phi[2];
    float theta=sqrtf(theta2), a,b,c;
    if (theta<1e-3f) {
        float theta4=theta2*theta2;
        a=1-theta2/6+theta4/120;
        b=0.5f-theta2/24+theta4/720;
        c=1.0f/6-theta2/120+theta4/5040;
    } else {
        a=sinf(theta)/theta;
        b=(1-cosf(theta))/theta2;
        c=(theta-sinf(theta))/(theta2*theta);
    }
    float skew[9], square[9];
    skew_symmetric(phi[0],phi[1],phi[2],skew);
    matrix_multiply(skew,skew,square,3,3,3);
    eye(filter->F,6);
    /* Match the exact quaternion propagation: Exp(-[phi]x) for attitude
     * and -dt*Jr(phi) for bias. A first-order F inflates P during rotation. */
    for (int i=0;i<3;++i)
        for (int j=0;j<3;++j) {
            float identity=i==j ? 1.0f : 0;
            filter->F[6*i+j]=identity-a*skew[3*i+j]+b*square[3*i+j];
            filter->F[6*i+j+3]=-dt*(identity-b*skew[3*i+j]+c*square[3*i+j]);
        }
}

/* Right-multiply an attitude increment, then restore a unit quaternion. */
static void apply_quaternion_increment(float q[4], const float dq[4])
{
    float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
    q[0] = q0*dq[0] - q1*dq[1] - q2*dq[2] - q3*dq[3];
    q[1] = q0*dq[1] + q1*dq[0] + q2*dq[3] - q3*dq[2];
    q[2] = q0*dq[2] - q1*dq[3] + q2*dq[0] + q3*dq[1];
    q[3] = q0*dq[3] + q1*dq[2] - q2*dq[1] + q3*dq[0];
    float n = norm(q,4);
    if (n < 1e-8f) {
        q[0] = 1.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 0.0f;
    } else {
        q[0] /= n; q[1] /= n; q[2] /= n; q[3] /= n;
    }
}

void predict(Filter* filter, float dt) {
    // print_matrix(filter->x,1, 6);
    float w_x = filter->u[0] - filter->bias[0];
    float w_y = filter->u[1] - filter->bias[1];
    float w_z = filter->u[2] - filter->bias[2];
    F_matrix(filter,w_x,w_y,w_z,dt);
    float w[3] = {w_x, w_y, w_z};
    float norm_w = norm(w, 3);
    float dq[4];
    if (norm_w < 1e-6f) {
        dq[0] = 1.0f;
        dq[1] = 0.5f * w_x * dt;
        dq[2] = 0.5f * w_y * dt;
        dq[3] = 0.5f * w_z * dt;
    } else {
        float half_theta = 0.5f *norm_w * dt;
        /* half_theta is radians; arm_sin_cos_f32 expects degrees. */
        float sin_val = sinf(half_theta), cos_val = cosf(half_theta);
        float s = sin_val / norm_w;
        dq[0] = cos_val;
        dq[1] = w_x * s;
        dq[2] = w_y * s;
        dq[3] = w_z * s;
    }
    apply_quaternion_increment(filter->q,dq);
    /* G = diag(-I3, I3): G*Q*G^T only changes the cross-block signs.
     * This also preserves full process-noise covariance matrices. */
    float Q_d[36];
    for (int i=0; i<6; ++i)
        for (int j=0; j<6; ++j)
            Q_d[6*i+j] = (i<3) == (j<3) ? filter->Q[6*i+j] : -filter->Q[6*i+j];
    // P = F * P * F^T + Q
    float FP[36];
    float FT[36];
    matrix_transpose(filter->F,FT,6,6);
    matrix_multiply(filter->F,filter->P,FP,filter->dim_state,filter->dim_state,filter->dim_state);
    float FPFt[36];
    matrix_multiply(FP,FT,FPFt,filter->dim_state,filter->dim_state,filter->dim_state);
    matrix_add(FPFt,Q_d,filter->P,filter->dim_state,filter->dim_state);
}

void H_matrix(Filter *filter, float *H_out)
{
    const int n = filter->dim_state;
    const int rows = filter->Mag
                   ? filter->dim_obs_acc + filter->dim_obs_mag
                   : filter->dim_obs_acc;

    // Initialize H matrix
    zeros(H_out, rows * n);

    // Accelerometer
    float a[3];

    matrix_multiply(filter->CT, filter->a_ref, a, 3, 3, 1);

    H_out[0*n + 1] = -a[2];
    H_out[0*n + 2] =  a[1];

    H_out[1*n + 0] =  a[2];
    H_out[1*n + 2] = -a[0];

    H_out[2*n + 0] = -a[1];
    H_out[2*n + 1] =  a[0];

    // Magnetometer
    if (filter->Mag)
    {
        float m[3];

        matrix_multiply(filter->CT, filter->m_ref, m, 3, 3, 1);

        H_out[3*n + 1] = -m[2];
        H_out[3*n + 2] =  m[1];

        H_out[4*n + 0] =  m[2];
        H_out[4*n + 2] = -m[0];

        H_out[5*n + 0] = -m[1];
        H_out[5*n + 1] =  m[0];
    }
}

void observation(Filter *filter, float *innov_out, float *z)
{
    const int dim_acc = filter->dim_obs_acc;
    const int dim_mag = filter->Mag ? filter->dim_obs_mag : 0;
    const int dim_obs = dim_acc + dim_mag;

    float h[dim_obs];

    // Accelerometer
    matrix_multiply(filter->CT, filter->a_ref,
                    h, dim_acc, dim_acc, 1);

    float ha_norm = norm(h, dim_acc);

    if (ha_norm >= 1e-8f)
    {
        for (int i = 0; i < dim_acc; i++)
            h[i] /= ha_norm;
    }
    else
    {
        for (int i = 0; i < dim_acc; i++)
            h[i] = 0.0f;
    }

    // Magnetometer
    if (filter->Mag)
    {
        float *hm = &h[dim_acc];

        matrix_multiply(filter->CT, filter->m_ref,
                        hm, dim_mag, dim_mag, 1);

        float hm_norm = norm(hm, dim_mag);

        if (hm_norm >= 1e-8f)
        {
            for (int i = 0; i < dim_mag; i++)
                hm[i] /= hm_norm;
        }
        else
        {
            for (int i = 0; i < dim_mag; i++)
                hm[i] = 0.0f;
        }
    }

    // Innovation = z - h
    difference_term_to_term(z, h, innov_out, dim_obs);
}

static void update_covariance(Filter *filter, float *K, float *H, float *R,
                              int dim_obs)
{
    const int n = filter->dim_state*filter->dim_state;
    float a[n], ap[n], at[n], p[n], kr[n], kt[n], krkt[n];
    matrix_multiply(K,H,a,filter->dim_state,dim_obs,filter->dim_state);
    for (int i=0; i<filter->dim_state; ++i)
        for (int j=0; j<filter->dim_state; ++j) a[filter->dim_state*i+j] = (i==j ? 1.0f : 0.0f)-a[filter->dim_state*i+j];
    matrix_multiply(a,filter->P,ap,filter->dim_state,filter->dim_state,filter->dim_state);
    matrix_transpose(a,at,filter->dim_state,filter->dim_state);
    matrix_multiply(ap,at,p,filter->dim_state,filter->dim_state,filter->dim_state);
    matrix_multiply(K,R,kr,filter->dim_state,dim_obs,dim_obs);
    matrix_transpose(K,kt,filter->dim_state,dim_obs);
    matrix_multiply(kr,kt,krkt,filter->dim_state,dim_obs,filter->dim_state);
    for (int i=0; i<filter->dim_state; ++i)
        for (int j=0; j<filter->dim_state; ++j)
            filter->P[filter->dim_state*i+j] = 0.5f*(p[filter->dim_state*i+j]+krkt[filter->dim_state*i+j]+p[filter->dim_state*j+i]+krkt[filter->dim_state*j+i]);
}


/* Align gravity with the shortest tilt rotation using K=H^T.
 * Gravity and heading do not update gyro bias. */
static void filtered_gravity_gain(Filter *filter, const float *H, const float *innovation, float *K, float *residual) {
    float gravity[3], observed[3];
    matrix_multiply(filter->CT,filter->a_ref,gravity,3,3,1);
    for (int i=0;i<3;++i) {
        observed[i]=gravity[i]+innovation[i];
        residual[i]=innovation[i];
    }
    float cross[3]={observed[1]*gravity[2]-observed[2]*gravity[1],
                    observed[2]*gravity[0]-observed[0]*gravity[2],
                    observed[0]*gravity[1]-observed[1]*gravity[0]};
    float dot=0;
    for (int i=0;i<3;++i) dot+=observed[i]*gravity[i];
    float sine=norm(cross,3);
    if (sine>1e-6f) {
        float scale=atan2f(sine,dot)/sine;
        for (int i=0;i<3;++i) residual[i]*=scale;
    } else if (dot<0) {
        /* Choose a perpendicular axis for the antipodal gravity case. */
        int axis=0;
        for (int i=1;i<3;++i)
            if (fabsf(gravity[i])<fabsf(gravity[axis])) axis=i;
        float tangent[3]={0}; tangent[axis]=1;
        float along=gravity[axis];
        for (int i=0;i<3;++i) tangent[i]-=along*gravity[i];
        float scale=(float)MATH_PI/norm(tangent,3);
        for (int i=0;i<3;++i) tangent[i]*=scale;
        for (int i=0;i<3;++i) {
            residual[i]=0;
            for (int j=0;j<3;++j) residual[i]+=H[6*i+j]*tangent[j];
        }
    }
    /* Preserve covariance-derived bias rows; replace attitude rows only. */
    for (int i=0;i<3;++i)
        for (int j=0;j<3;++j) K[3*i+j]=H[6*j+i];
}

static void update_measurement(Filter *filter, float *H, float *R, float *y, int dim_obs, bool use_standard_attitude_gain) {
    const int dim_state = filter->dim_state;
    float K[dim_obs*dim_state], gravity_residual[3];
    float *residual=y;
    bool filtered_tilt = dim_obs==3 && !use_standard_attitude_gain;
    /* Compute the full Kalman gain, including bias rows, for every accepted
     * observation. Filtered gravity retains its geometric attitude gain. */
    {
        float HT[dim_obs*dim_state];
        matrix_transpose(H,HT,dim_obs,dim_state);
        float PHT[dim_obs*dim_state], HPHT[dim_obs*dim_obs];
        if (dim_obs == 6) {
            /* Same operation order as in-house update_fus. */
            matrix_multiply(filter->P,HT,PHT,dim_state,dim_state,dim_obs);
            matrix_multiply(H,PHT,HPHT,dim_obs,dim_state,dim_obs);
        } else {
            float HP[dim_obs*dim_state];
            matrix_multiply(H,filter->P,HP,dim_obs,dim_state,dim_state);
            matrix_multiply(HP,HT,HPHT,dim_obs,dim_state,dim_obs);
            matrix_multiply(filter->P,HT,PHT,dim_state,dim_state,dim_obs);
        }
        matrix_add(HPHT,R,HPHT,dim_obs,dim_obs);
        float S_inv[dim_obs*dim_obs];
        if (!matrix_inverse(HPHT,S_inv,dim_obs)) return;
        matrix_multiply(PHT,S_inv,K,filter->dim_state,dim_obs,dim_obs);
    }
    if (filtered_tilt) {
        filtered_gravity_gain(filter,H,y,K,gravity_residual);
        residual=gravity_residual;
    }
    if (dim_obs == 1) {
        /* Heading may correct only rotation about the world Z axis (up in ENU, down in NED). Do not let a
         * disturbed magnetic field become tilt. Accepted heading observations
         * retain covariance-derived gyro-bias gain. The same constrained gain
         * is used in the Joseph covariance update. */
        float gain = H[0]*K[0]+H[1]*K[1]+H[2]*K[2];
        for (int i=0;i<3;++i) K[i]=H[i]*gain;
    }
    // x = x + K * y
    float Ky[dim_state];
    matrix_multiply(K,residual,Ky,filter->dim_state,dim_obs,1);
    matrix_add(filter->x,Ky,filter->x,filter->dim_state,1);
    update_covariance(filter,K,H,R,dim_obs);

    // Inject a local rotation vector with the exponential map.
    float dq[4];
    float theta2 = filter->x[0]*filter->x[0]+filter->x[1]*filter->x[1]+filter->x[2]*filter->x[2];
    float theta = sqrtf(theta2);
    float scale = theta < 1e-4f ? 0.5f-theta2/48.0f : sinf(0.5f*theta)/theta;
    dq[0] = cosf(0.5f*theta);
    for (int i=0;i<3;++i) dq[i+1]=scale*filter->x[i];
    // quaternion multiply: q = q ⊗ dq
    float q0 = filter->q[0], q1 = filter->q[1], q2 = filter->q[2], q3 = filter->q[3];
    filter->q[0] = q0*dq[0] - q1*dq[1] - q2*dq[2] - q3*dq[3];
    filter->q[1] = q0*dq[1] + q1*dq[0] + q2*dq[3] - q3*dq[2];
    filter->q[2] = q0*dq[2] - q1*dq[3] + q2*dq[0] + q3*dq[1];
    filter->q[3] = q0*dq[3] + q1*dq[2] - q2*dq[1] + q3*dq[0];
    // normalize
    float n = norm(filter->q,4);
    if (n < 1e-8f) {filter->q[0] = 1.0f;filter->q[1] = 0.0f;filter->q[2] = 0.0f;filter->q[3] = 0.0f;
    } else {filter->q[0] /= n;filter->q[1] /= n;filter->q[2] /= n;filter->q[3] /= n;}
    filter->bias[0] += filter->x[3];
    filter->bias[1] += filter->x[4];
    filter->bias[2] += filter->x[5];
    /* Right-error coordinates change after q <- q Exp(dx). Transform all
     * covariance blocks, including attitude/bias cross covariance, by Jr(dx).
     * Series avoid cancellation when the correction is small. */
    float a = theta < 1e-3f ? 0.5f-theta2/24.0f : (1-cosf(theta))/theta2;
    float b = theta < 1e-3f ? 1.0f/6.0f-theta2/120.0f : (theta-sinf(theta))/(theta2*theta);
    float skew[9], skew2[9], reset[36], reset_t[36], tmp[36], covariance[36];
    skew_symmetric(filter->x[0],filter->x[1],filter->x[2],skew);
    matrix_multiply(skew,skew,skew2,3,3,3);
    eye(reset,6);
    for (int i=0;i<3;++i)
        for (int j=0;j<3;++j) reset[6*i+j]+=-a*skew[3*i+j]+b*skew2[3*i+j];
    matrix_transpose(reset,reset_t,6,6);
    matrix_multiply(reset,filter->P,tmp,6,6,6);
    matrix_multiply(tmp,reset_t,covariance,6,6,6);
    for (int i=0;i<6;++i)
        for (int j=0;j<6;++j) filter->P[6*i+j]=0.5f*(covariance[6*i+j]+covariance[6*j+i]);
    for (uint8_t i = 0; i < 6; i++) {
        filter->x[i] = 0.0f;
    }
}

void update(Filter *filter, float *H, float *z, float *R, float *y)
{
    (void)z; /* Retained API: the caller supplies the innovation in y. */
    const int dim_obs = filter->dim_obs_acc + (filter->Mag ? filter->dim_obs_mag : 0);
    update_measurement(filter,H,R,y,dim_obs,true);
}

static void refresh_rotation(Filter *filter)
{
    dcm(filter->q[0],filter->q[1],filter->q[2],filter->q[3],filter->C);
    matrix_transpose(filter->C,filter->CT,3,3);
}

static void update_filter_noise(Filter *filter, const ImuSample *sample,
                                const float gyro_unbiased[3])
{
    const float *accel=sample->accel;
    float dt=sample->dt;
    /* Gravity prior from the main attitude only, propagated by unbiased gyro.
     * No auxiliary acceleration state, startup gate, or covariance exists. */
    float gravity[3], movement[3];
    dcm(filter->q[0],filter->q[1],filter->q[2],filter->q[3],filter->C);
    matrix_transpose(filter->C,filter->CT,3,3);
    matrix_multiply(filter->CT,filter->a_ref,gravity,3,3,1);
    float wx=gyro_unbiased[0],wy=gyro_unbiased[1],wz=gyro_unbiased[2];
    float x=gravity[0],y=gravity[1],z=gravity[2];
    gravity[0]=x+dt*(wz*y-wy*z);
    gravity[1]=y+dt*(wx*z-wz*x);
    gravity[2]=z+dt*(wy*x-wx*y);
    float gn=norm(gravity,3);
    for(int i=0;i<3;++i){gravity[i]/=gn;movement[i]=accel[i]-gravity[i];}
    for (int i=0; i<3; ++i) filter->noise.gyro_bias[i]=filter->bias[i];
    filter->noise.mag_sample_fresh=filter->options.dof==FUSION_DOF_9 && filter->mag_sample_fresh;
    adaptive_noise_update_sample(&filter->noise,sample,gravity,
        filter->attitude_initialized,movement);
    zeros(filter->Q,36);
    zeros(filter->R_acc,9);
    zeros(filter->R_mag,9);
    zeros(filter->R_fus,36);
    for (int i=0; i<3; ++i) {
        /* Sample gyro variance -> angle increment variance, rad^2. */
        filter->Q[6*i+i]            = filter->noise.gyro_variance[i]*dt*dt;
        filter->Q[6*(i+3)+i+3]      = filter->noise.bias_process_variance;
        filter->R_acc[3*i+i]        = filter->noise.accel_r[i];
        filter->R_mag[3*i+i]        = filter->noise.mag_r[i];
        filter->R_fus[6*i+i]        = filter->noise.accel_r[i];
        filter->R_fus[6*(i+3)+i+3]  = filter->noise.mag_r[i];
    }
    if (filter->noise.mag_reference_valid && !filter->noise.mag_disturbed) {
        /* Keep the EKF's magnetic dip consistent with the accepted reference.
         * Preserve the horizontal north direction selected by the world frame. */
        float horizontal = sqrtf(filter->m_ref[0]*filter->m_ref[0]+filter->m_ref[1]*filter->m_ref[1]);
        float scale = cosf(filter->noise.mag_ref_dip);
        if (horizontal > 1e-8f) {
            filter->m_ref[0] *= scale/horizontal;
            filter->m_ref[1] *= scale/horizontal;
        }
        filter->m_ref[2] = filter->a_ref[2]*sinf(filter->noise.mag_ref_dip);
    }
}

/* Startup bias needs stable body gravity AND magnetic direction: constant yaw
 * rotation can otherwise look exactly like a stationary gyro offset. */
static void initialize_gyro_bias(Filter *f, const ImuSample *sample)
{
    if (f->gyro_bias_initialized) return;
    const float *gyro=sample->gyro;
    float an=sample->accel_norm, mn=sample->mag_norm, dt=sample->dt;
    f->bias_mag_age = f->mag_sample_fresh && mn>1e-8f ? 0 : f->bias_mag_age+dt;
    double norm_var=accel_norm_variance(sample->accel_unit,f->noise.accel_variance);
    bool stable = an>1e-8f && (double)(an-1)*(an-1)<CHI2_99_1D*norm_var &&
        mn>1e-8f && f->bias_mag_age<BIAS_MAG_MAX_AGE;
    if (stable && f->bias_startup_time>0) {
        double gyro_nis=0;
        for (int i=0; i<3; ++i) {
            double delta=(double)gyro[i]-f->bias_startup_gyro[i];
            gyro_nis+=delta*delta/((double)f->noise.gyro_variance[i]+f->bias_startup_gyro_var[i]);
        }
        if (gyro_nis>CHI2_99_3D ||
            direction_anchor_nis(sample->accel_unit,f->bias_startup_acc,
                f->noise.accel_variance,f->bias_startup_acc_var,
                an,f->bias_startup_acc_norm)>CHI2_99_2D ||
            direction_anchor_nis(sample->mag_unit,f->bias_startup_mag,
                f->noise.mag_variance,f->bias_startup_mag_var,1,1)>CHI2_99_2D ||
            fabsf(mn/f->bias_startup_mag_norm-1)>f->options.bias.mag_norm_rel_tolerance) stable=false;
    }
    for (int i=0; i<3; ++i)
        if (fabsf(gyro[i])>BIAS_RATE_LIMIT) stable=false;
    if (!stable) {
        f->bias_startup_time=0;
        zeros(f->bias_startup_sum,3);
        return;
    }
    if (f->bias_startup_time==0) {
        for (int i=0; i<3; ++i) {
            f->bias_startup_acc[i]=sample->accel_unit[i];
            f->bias_startup_mag[i]=sample->mag_unit[i];
            f->bias_startup_gyro[i]=gyro[i];
            f->bias_startup_gyro_var[i]=f->noise.gyro_variance[i];
            f->bias_startup_acc_var[i]=f->noise.accel_variance[i];
            f->bias_startup_mag_var[i]=f->noise.mag_variance[i];
        }
        f->bias_startup_mag_norm=mn;
        f->bias_startup_acc_norm=an;
    }
    f->bias_startup_time+=dt;
    for (int i=0; i<3; ++i) f->bias_startup_sum[i]+=gyro[i]*dt;
    if (f->bias_startup_time<f->options.bias.stable_duration) return;
    for (int i=0; i<3; ++i) {
        f->bias[i]=f->bias_startup_sum[i]/f->bias_startup_time;
        /* Reinitialize bias uncertainty after this independent startup estimate. */
        for (int j=0; j<6; ++j) f->P[6*(i+3)+j]=f->P[6*j+i+3]=0;
        f->P[6*(i+3)+i+3]=f->noise.params.bias_sigma_rest*f->noise.params.bias_sigma_rest;
    }
    f->gyro_bias_initialized=true;
}
/* Average in a gyro-only frame: body-axis filtering would confuse real rotation
 * with translation. Neither attitude corrections nor magnetic measurements are
 * fed into this frame, so the observation does not reuse our own posterior. */
static float filtered_gravity(Filter *f, const float accel[3], const float w[3],
                              float dt, float body[3]) {
    float angle=norm(w,3)*dt, scale;
    scale=angle<1e-5f ? 0.5f*dt : sinf(0.5f*angle)*dt/angle;
    float dq[4]={cosf(0.5f*angle),w[0]*scale,w[1]*scale,w[2]*scale};
    float *q=f->gravity_gyro_q, a=q[0],b=q[1],c=q[2],d=q[3];
    q[0]=a*dq[0]-b*dq[1]-c*dq[2]-d*dq[3];
    q[1]=a*dq[1]+b*dq[0]+c*dq[3]-d*dq[2];
    q[2]=a*dq[2]-b*dq[3]+c*dq[0]+d*dq[1];
    q[3]=a*dq[3]+b*dq[2]-c*dq[1]+d*dq[0];
    float qn=norm(q,4);
    for (int i=0;i<4;++i) q[i]/=qn;
    float rotation[9], inverse[9], world[3], average[3];
    dcm(q[0],q[1],q[2],q[3],rotation);
    for (int i=0;i<3;++i)
        world[i]=rotation[3*i]*accel[0]+rotation[3*i+1]*accel[1]+rotation[3*i+2]*accel[2];
    noise_lowpass_update(&f->gravity_observation_filter,world,
                         f->options.eskf.gravity_observation_tau,dt,average);
    matrix_transpose(rotation,inverse,3,3);
    matrix_multiply(inverse,average,body,3,3,1);
    return norm(body,3);
}

static void initialize_attitude(Filter *filter, const ImuSample *sample)
{
    if (!filter->attitude_initialized) {

        float a[3], r[3];
        for (int i=0; i<3; ++i) {
            a[i]=sample->accel_unit[i];
            r[i]=(i==2 ? 1.0f : 0.0f); /* canonical ENU up */
        }
        float dot=a[0]*r[0]+a[1]*r[1]+a[2]*r[2];
        float cross[3]={a[1]*r[2]-a[2]*r[1],a[2]*r[0]-a[0]*r[2],a[0]*r[1]-a[1]*r[0]};
        if (dot < -0.999999f) {
            filter->q[0]=0; filter->q[1]=1; filter->q[2]=0; filter->q[3]=0;
        } else {
            float qn=sqrtf((1+dot)*(1+dot)+cross[0]*cross[0]+cross[1]*cross[1]+cross[2]*cross[2]);
            filter->q[0]=(1+dot)/qn;
            for (int i=0; i<3; ++i) filter->q[i+1]=cross[i]/qn;
        }
        if (filter->options.frame==FUSION_FRAME_NED) {
            const float s=0.7071067811865475f;
            float w=filter->q[0],x=filter->q[1],y=filter->q[2],z=filter->q[3];
            filter->q[0]=-s*(x+y);
            filter->q[1]=s*(w+z);
            filter->q[2]=s*(w-z);
            filter->q[3]=s*(y-x);
        }
        /* Anchor initial yaw to a fresh usable magnetic direction. This is
         * a world-Z rotation, so the gravity-based tilt stays unchanged. */
        if (filter->options.dof==FUSION_DOF_9 && filter->mag_sample_fresh &&
            sample->mag_norm>1e-8f) {
            float rotation[9], world_mag[3];
            dcm(filter->q[0],filter->q[1],filter->q[2],filter->q[3],rotation);
            matrix_multiply(rotation,sample->mag_unit,world_mag,3,3,1);
            float horizontal2=world_mag[0]*world_mag[0]+world_mag[1]*world_mag[1];
            if (horizontal2>HEADING_HORIZONTAL_MIN_SQ) {
                float yaw=atan2f(filter->m_ref[1],filter->m_ref[0])-
                          atan2f(world_mag[1],world_mag[0]);
                /* Convert the world-Z axis to body coordinates for q * dq. */
                float sine=sinf(0.5f*yaw);
                float dq[4]={cosf(0.5f*yaw),rotation[6]*sine,
                             rotation[7]*sine,rotation[8]*sine};
                apply_quaternion_increment(filter->q,dq);
            }
        }
        filter->attitude_initialized = true;
    }
}



static bool prepare_gravity_observation(Filter *filter, const ImuSample *sample,
    const float gyro_unbiased[3], bool filter_gravity, float observation[3])
{
    float raw_scale=fmaxf(sample->accel_norm*sample->accel_norm,0.01f);
    zeros(filter->R_acc,9);
    zeros(filter->R_mag,9);
    zeros(filter->R_fus,36);
    for (int i=0; i<3; ++i) {
        float r=filter->noise.accel_r[i]/raw_scale;
        filter->R_acc[3*i+i]=r;
        /* Retain the legacy combined measurement matrices for C callers. The
         * processing path below uses gravity and heading updates separately. */
        filter->R_mag[3*i+i]=filter->noise.mag_r[i];
        filter->R_fus[6*i+i]=r;
        filter->R_fus[6*(i+3)+i+3]=filter->noise.mag_r[i];
    }
    if (!filter_gravity) {
        memcpy(observation,sample->accel_unit,3*sizeof(float));
        return true;
    }
    /* Filter raw acceleration in a gyro-only frame, independently of the
     * current attitude and magnetic corrections. */
    float gravity[3];
    float gravity_norm=filtered_gravity(filter,sample->accel,gyro_unbiased,sample->dt,gravity);
    if (!isfinite(gravity_norm) || gravity_norm<1e-8f) return false;
    float deviation=gravity_norm-1;
    float scale=fmaxf(gravity_norm*gravity_norm,0.01f);
    for (int i=0; i<3; ++i) {
        observation[i]=gravity[i]/gravity_norm;
        filter->R_acc[3*i+i]=(filter->noise.accel_variance[i]+deviation*deviation)/scale;
    }
    return true;
}

static void correct_rest_bias(Filter *filter)
{
    if (!filter->noise.rest_detected) return;
    /* Qualified raw gyro mean directly observes bias, including the EKF's
     * attitude/bias cross-covariances. */
    float h[18]={0}, r[9]={0}, residual[3];
    for (int i=0; i<3; ++i) {
        h[6*i+i+3]=1;
        r[3*i+i]=filter->noise.bias_rest_variance;
        residual[i]=fminf(BIAS_RATE_LIMIT,
            fmaxf(-BIAS_RATE_LIMIT,filter->noise.gyro_lp[i]-filter->bias[i]));
    }
    update_measurement(filter,h,r,residual,3,true);
}

static void correct_gravity(Filter *filter, const float observation[3])
{
    refresh_rotation(filter);
    /* Compute CT*a_ref once for both the Jacobian and prediction. */
    float gravity[3], h[18]={0}, innovation[3];
    matrix_multiply(filter->CT,filter->a_ref,gravity,3,3,1);
    h[1]=-gravity[2]; h[2]=gravity[1];
    h[6]=gravity[2]; h[8]=-gravity[0];
    h[12]=-gravity[1]; h[13]=gravity[0];
    float length=norm(gravity,3);
    for (int i=0; i<3; ++i)
        innovation[i]=observation[i]-(length>=1e-8f ? gravity[i]/length : 0);
    update_measurement(filter,h,filter->R_acc,innovation,3,false);
}

/* Reference-style confidence using nominal (pre-inflation) heading NIS.
 * This is a robust influence rule, not a calibrated disturbance probability. */
static float heading_innovation_r_scale(const Filter *f,const float h[6],float r,float residual)
{
    double predicted=0;
    for(int i=0;i<6;i++)for(int j=0;j<6;j++)
        predicted+=(double)h[i]*f->P[6*i+j]*h[j];
    double variance=fmax(predicted,0)+fmaxf(r,HEADING_VARIANCE_FLOOR);
    double nis=(double)residual*residual/variance;
    if(nis<=CHI2_90_1D)return 1;
    /* Unlike refer/membership_function, very large residuals never regain
     * full confidence. Positive floor permits slow recovery without hard lock. */
    double confidence=(CHI2_99_1D-nis)/(CHI2_99_1D-CHI2_90_1D);
    confidence=fmax(1.0/HEADING_INNOVATION_MAX_R_SCALE,fmin(1,confidence));
    return (float)(1.0/confidence);
}

static bool correct_heading(Filter *filter, const ImuSample *sample)
{
    if(filter->mag_sample_fresh) filter->noise.mag_innovation_weight=0;
    refresh_rotation(filter);
    if (!filter->mag_sample_fresh || !(filter->noise.mag_weight>0) || sample->mag_norm<=1e-8f)
        return false;
    float world_mag[3];
    matrix_multiply(filter->C,sample->mag_unit,world_mag,3,3,1);
    float horizontal2=world_mag[0]*world_mag[0]+world_mag[1]*world_mag[1];
    if (!(horizontal2>HEADING_HORIZONTAL_MIN_SQ)) return false;
    float heading=atan2f(filter->m_ref[1],filter->m_ref[0])-atan2f(world_mag[1],world_mag[0]);
    float residual=atan2f(sinf(heading),cosf(heading));
    /* Heading observes rotation about world Z; tilt adds an R margin. */
    float h[6]={filter->C[6],filter->C[7],filter->C[8],0,0,0};
    float r=0;
    for (int j=0; j<3; ++j) {
        float derivative=(world_mag[0]*filter->C[3+j]-world_mag[1]*filter->C[j])/horizontal2;
        r+=derivative*derivative*filter->noise.mag_r[j];
    }
    r=fmaxf(r,HEADING_VARIANCE_FLOOR);
    /* Account for tilt uncertainty in the heading measurement variance. */
    float tilt_h[3], tilt_r=0;
    for (int j=0; j<3; ++j)
        tilt_h[j]=-world_mag[2]*(world_mag[0]*filter->C[j]+
                     world_mag[1]*filter->C[3+j])/horizontal2;
    for (int j=0; j<3; ++j)
        for (int k=0; k<3; ++k) tilt_r+=tilt_h[j]*filter->P[6*j+k]*tilt_h[k];
    r+=filter->options.eskf.heading_tilt_noise_scale*fmaxf(tilt_r,0);
    float innovation_scale=heading_innovation_r_scale(filter,h,r,residual);
    filter->noise.mag_innovation_weight=1/innovation_scale;
    r*=innovation_scale;
    update_measurement(filter,h,&r,&residual,1,true);
    return true;
}

static void limit_bias(Filter *filter)
{
    for (int i=0;i<3;++i) filter->bias[i]=fminf(BIAS_RATE_LIMIT,
        fmaxf(-BIAS_RATE_LIMIT,filter->bias[i]));
}

bool filter_step(Filter *filter, const float accel[3], const float gyro[3],
                 const float mag[3], float dt)
{

    const float no_mag[3]={0,0,0};
    const float *active_mag=filter->options.dof==FUSION_DOF_6 ? no_mag : mag;
    ImuSample sample;
    if (!imu_sample_prepare(&sample,accel,gyro,active_mag,dt,MAX_SAMPLE_DT) ||
        sample.accel_norm<1e-8f) return false;

    filter->Mag=false;
    memcpy(filter->u,gyro,sizeof(filter->u));
    initialize_attitude(filter,&sample);
    initialize_gyro_bias(filter,&sample);

    float gyro_unbiased[3];
    for (int i=0; i<3; ++i) gyro_unbiased[i]=gyro[i]-filter->bias[i];
    update_filter_noise(filter,&sample,gyro_unbiased);
    bool filter_gravity=filter->options.eskf.gravity_observation_tau>0;
    float gravity_observation[3];
    if (!prepare_gravity_observation(filter,&sample,gyro_unbiased,filter_gravity,gravity_observation))
        return false;

    predict(filter,dt);
    correct_rest_bias(filter);
    correct_gravity(filter,gravity_observation);
    filter->Mag=correct_heading(filter,&sample);
    limit_bias(filter);
    return true;
}
