#include "filters.h"
#include "arm_math.h"

// MATRIX
void zeros(float *out, size_t size) {
    memset(out, 0, size * sizeof(float));
}

void ones(float *out, size_t size) {
    for (size_t i = 0; i < size; i++) {
        out[i] = 1.0;
    }
}

void eye(float *out, size_t dim) {
    // clear matrix
    for (size_t i = 0; i < dim * dim; i++) {
        out[i] = 0.0;
    }

    // set diagonal
    for (size_t i = 0; i < dim; i++) {
        out[i * dim + i] = 1.0;
    }
}

void matrix_cpy(float *a,const float *b, int size){
    for (int i = 0; i < size; i++){
        a[i] = b[i];
    }
} 

void matrix_add(float32_t *a, float32_t *b, float32_t *result,
                      uint16_t rows, uint16_t cols)
{
    static arm_matrix_instance_f32 MatA, MatB, MatC;

    arm_mat_init_f32(&MatA, rows, cols, a);
    arm_mat_init_f32(&MatB, rows, cols, b);
    arm_mat_init_f32(&MatC, rows, cols, result);
    arm_mat_add_f32(&MatA, &MatB, &MatC);
}

void matrix_factor(float* matrix,float* matrix_out, int rows, int cols, float factor) {
    for (int i = 0; i < rows * cols; i++) {
        matrix_out[i] = matrix[i]*factor;
    }
}

void matrix_factor_plus(float* matrix, int rows, int cols, float factor) {
    for (int i = 0; i < rows * cols; i++) {
        matrix[i] +=  factor;
    }
}


void matrix_multiply(float32_t *a, float32_t *b, float32_t *result,
                     uint16_t rows_a, uint16_t cols_a, uint16_t cols_b)
{
    arm_matrix_instance_f32 matA, matB, matC;

    arm_mat_init_f32(&matA, rows_a, cols_a, a);
    arm_mat_init_f32(&matB, cols_a, cols_b, b);
    arm_mat_init_f32(&matC, rows_a, cols_b, result);

    arm_mat_mult_f32(&matA, &matB, &matC);
}



void matrix_transpose(float32_t *input, float32_t *output,
                            uint16_t rows_input, uint16_t cols_input)
{
    arm_matrix_instance_f32 MatIn;
    arm_matrix_instance_f32 MatOut;

    arm_mat_init_f32(&MatIn,  rows_input, cols_input, input);
    arm_mat_init_f32(&MatOut, cols_input, rows_input, output);

    arm_mat_trans_f32(&MatIn, &MatOut);
}

void difference_term_to_term(float *a, float *b, float *result, int size) {
    for (int i = 0; i < size; i++) {
        result[i] = a[i] - b[i];
    }
}

void swap_rows(float *A, int row1, int row2, int n) {
    for (int j = 0; j < n; j++) {
        float tmp = A[row1 * n + j];
        A[row1 * n + j] = A[row2 * n + j];
        A[row2 * n + j] = tmp;
    }
}
void forward_substitution(float *LU, float *b, float *y, int n) {
    for (int i = 0; i < n; i++) {
        y[i] = b[i];
        for (int j = 0; j < i; j++) {
            y[i] -= LU[i * n + j] * y[j];
        }
    }
}
void backward_substitution(float *LU, float *y, float *x, int n) {
    for (int i = n - 1; i >= 0; i--) {
        x[i] = y[i];
        for (int j = i + 1; j < n; j++) {
            x[i] -= LU[i * n + j] * x[j];
        }
        x[i] /= LU[i * n + i];
    }
}
int matrix_inverse(float *A, float *A_inv, int n)
{
    // NOTE:
    // optimized for small matrices (<= 6x6)
    // no dynamic allocation
    // suitable for STM32 realtime

    float LU[36];
    int P[6];

    float b[6];
    float y[6];
    float x[6];

    // Copy A -> LU
    for (int i = 0; i < n * n; i++) {
        LU[i] = A[i];
    }

    // Initialize permutation
    for (int i = 0; i < n; i++) {
        P[i] = i;
    }

    // LU decomposition with partial pivoting
    for (int k = 0; k < n; k++) {

        int pivot = k;
        float max_val = fabsf(LU[k * n + k]);

        // Find pivot
        for (int i = k + 1; i < n; i++) {

            float val = fabsf(LU[i * n + k]);

            if (val > max_val) {
                max_val = val;
                pivot = i;
            }
        }

        // Singular check
        if (max_val < EPSILON) {
            return 0;
        }

        // Row swap
        if (pivot != k) {

            for (int j = 0; j < n; j++) {

                float tmp = LU[k * n + j];
                LU[k * n + j] = LU[pivot * n + j];
                LU[pivot * n + j] = tmp;
            }

            int tmpP = P[k];
            P[k] = P[pivot];
            P[pivot] = tmpP;
        }

        // Elimination
        float pivot_inv = 1.0f / LU[k * n + k];

        for (int i = k + 1; i < n; i++) {

            LU[i * n + k] *= pivot_inv;

            float lik = LU[i * n + k];

            for (int j = k + 1; j < n; j++) {
                LU[i * n + j] -= lik * LU[k * n + j];
            }
        }
    }

    // Solve each column
    for (int col = 0; col < n; col++) {

        // b = P * e_col
        for (int i = 0; i < n; i++) {
            b[i] = (P[i] == col) ? 1.0f : 0.0f;
        }

        // Forward substitution
        for (int i = 0; i < n; i++) {

            float sum = b[i];

            for (int j = 0; j < i; j++) {
                sum -= LU[i * n + j] * y[j];
            }

            y[i] = sum;
        }

        // Backward substitution
        for (int i = n - 1; i >= 0; i--) {

            float sum = y[i];

            for (int j = i + 1; j < n; j++) {
                sum -= LU[i * n + j] * x[j];
            }

            x[i] = sum / LU[i * n + i];
        }

        // Store inverse column
        for (int i = 0; i < n; i++) {
            A_inv[i * n + col] = x[i];
        }
    }

    return 1;
}

// NORM
float norm(const float *vector, uint32_t size)
{
    float32_t power;
    float32_t result;

    arm_power_f32(vector, size, &power);

    arm_sqrt_f32(power, &result);

    return result;
}

void matrix_elementwise_mul(float *A, float *B, float *C, int rows, int cols) {
    for (int i = 0; i < rows; i++) {
        for (int j = 0; j < cols; j++) {
            C[i * cols + j] = A[i * cols + j] * B[i * cols + j];
        }
    }
}

void clip(float *arr, int size, float min, float max) {
    for (int i = 0; i < size; i++) {
        if (arr[i] < min) {
            arr[i] = min;
        } else if (arr[i] > max) {
            arr[i] = max;
        }
    }
}


void get_diagonal(float *input, int size, float *out) {
    for (int i = 0; i < size; i++) {
        out[i] = input[i * size + i];
    }
}

void create_diagonal_matrix(float *input, int size, float *out) {
    for (int i = 0; i < size * size; i++) {
        out[i] = 0.0;
    }
    for (int i = 0; i < size; i++) {
        out[i * size + i] = input[i];
    }
}

float membership_function(float q) {
    if (q <= 6.251389f) {
        return 1.0f;
    } else if (q > 6.251389f && q <= 11.344867f) {
        return (11.344867f - q) / (11.344867f - 6.251389f);
    } else {
        return 1.0f;
    }
}

