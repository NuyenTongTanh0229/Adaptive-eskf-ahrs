#include "utils_math.h"


// MATRIX
double *zeros(size_t size) {
    double *results;
    if (!(results = (double*)calloc(size, sizeof(double)))) {
        fprintf(stderr, "Memory allocation failed\n");
        return NULL;
    }
    return results;
}

double *ones(size_t size) {
    double *results;
    if (!(results = (double*)calloc(size, sizeof(double)))) {
        fprintf(stderr, "Memory allocation failed\n");
        return NULL;
    }
    for (size_t i = 0; i < size; i++) {
        results[i] = 1.0;
    }
    return results;
}

double *eye(size_t size) {
    double *results;
    if (!(results = (double*)calloc(size, sizeof(double)))) {
        fprintf(stderr, "Memory allocation failed\n");
        return NULL;
    }
    size_t dim = (size_t) sqrt(size);
    if (dim * dim != size) {
        fprintf(stderr, "Error: the size must correspond to a square matrix\n");
        return NULL;
    }
    for (int i = 0; i < dim; i++) {
        results[i*(dim + 1)] = 1.0;
    }
    return results;
}

void matrix_cpy(double *a,const double *b, int size){
    for (int i = 0; i < size; i++){
        a[i] = b[i];
    }
} 

void matrix_add(double *a, double *b, double *result, int rows, int cols) {
    for (int i = 0; i < rows; i++) {
        for (int j = 0; j < cols; j++) {
            result[i * cols + j] = a[i * cols + j] + b[i * cols + j];
        }
    }
}

void matrix_factor(double* matrix,double* matrix_out, int rows, int cols, double factor) {
    for (int i = 0; i < rows * cols; i++) {
        matrix_out[i] = matrix[i]*factor;
    }
}

void matrix_factor_plus(double* matrix, int rows, int cols, double factor) {
    for (int i = 0; i < rows * cols; i++) {
        matrix[i] +=  factor;
    }
}

void matrix_multiply(double *a, double *b, double *result, int rows_a, int cols_a, int cols_b) {
    for (int i = 0; i < rows_a; i++) {
        for (int j = 0; j < cols_b; j++) {
            result[i * cols_b + j] = 0;
            for (int k = 0; k < cols_a; k++) {
                result[i * cols_b + j] += a[i * cols_a + k] * b[k * cols_b + j];
            }
        }
    }
}
void matrix_transpose(double* input, double* output, int rows_input, int cols_input) {
    for (int i = 0; i < rows_input; ++i) {
        for (int j = 0; j < cols_input; ++j) {
            output[j * rows_input + i] = input[i * cols_input + j];
        }
    }
}
void difference_term_to_term(double *a, double *b, double *result, int size) {
    for (int i = 0; i < size; i++) {
        result[i] = a[i] - b[i];
    }
}

void swap_rows(double *A, int row1, int row2, int n) {
    for (int j = 0; j < n; j++) {
        double tmp = A[row1 * n + j];
        A[row1 * n + j] = A[row2 * n + j];
        A[row2 * n + j] = tmp;
    }
}
void forward_substitution(double *LU, double *b, double *y, int n) {
    for (int i = 0; i < n; i++) {
        y[i] = b[i];
        for (int j = 0; j < i; j++) {
            y[i] -= LU[i * n + j] * y[j];
        }
    }
}
void backward_substitution(double *LU, double *y, double *x, int n) {
    for (int i = n - 1; i >= 0; i--) {
        x[i] = y[i];
        for (int j = i + 1; j < n; j++) {
            x[i] -= LU[i * n + j] * x[j];
        }
        x[i] /= LU[i * n + i];
    }
}
int matrix_inverse(double *A, double *A_inv, int n) {
    double *LU = (double *)malloc(n * n * sizeof(double));
    if (!LU) return -1;
    for (int i = 0; i < n * n; i++) LU[i] = A[i];

    int *P = (int *)malloc(n * sizeof(int));
    if (!P) {
        free(LU);
        return -1;
    }
    for (int i = 0; i < n; i++) P[i] = i;
    for (int k = 0; k < n; k++) {
        int pivot = k;
        double max = fabs(LU[k * n + k]);
        for (int i = k + 1; i < n; i++) {
            double val = fabs(LU[i * n + k]);
            if (val > max) {
                max = val;
                pivot = i;
            }
        }
        if (max < EPSILON) {
            fprintf(stderr, "Matrix is singular or nearly singular.\n");
            free(LU); free(P);
            return 0;
        }
        if (pivot != k) {
            swap_rows(LU, k, pivot, n);
            int tmp = P[k]; P[k] = P[pivot]; P[pivot] = tmp;
        }
        for (int i = k + 1; i < n; i++) {
            LU[i * n + k] /= LU[k * n + k];
            for (int j = k + 1; j < n; j++) {
                LU[i * n + j] -= LU[i * n + k] * LU[k * n + j];
            }
        }
    }
    double *b = (double *)malloc(n * sizeof(double));
    double *y = (double *)malloc(n * sizeof(double));
    double *x = (double *)malloc(n * sizeof(double));
    if (!b || !y || !x) {
        free(LU); free(P);
        free(b); free(y); free(x);
        return -1;
    }
    for (int col = 0; col < n; col++) {
        // b = P e_col
        for (int i = 0; i < n; i++) {
            b[i] = (P[i] == col) ? 1.0 : 0.0;
        }

        forward_substitution(LU, b, y, n);
        backward_substitution(LU, y, x, n);

        for (int i = 0; i < n; i++) {
            A_inv[i * n + col] = x[i];
        }
    }
    free(LU); free(P);
    free(b); free(y); free(x);
    return 1;
}

// NORM
double norm_vec(const double *vector, int size) {
    double norm = 0.0;

    for (size_t i = 0; i < size; i++) {
        norm += vector[i] * vector[i];
    }
    return sqrt(norm);
}

// STATS
double get_mean(double* arr, int size) {
    double sum = 0.0;
    for (int i = 0; i < size; i++) {
        sum += arr[i];
    }
    return sum / size;
}

double get_std(double* arr, int size) {
    double mean_val = get_mean(arr, size);
    double sum_sq_diff = 0.0;
    for (int i = 0; i < size; i++) {
        sum_sq_diff += (arr[i] - mean_val) * (arr[i] - mean_val);
    }
    return sqrt(sum_sq_diff / size);
}

double get_max(double *arr, int size) {
    double max = arr[0];
    for (int i = 1; i < size; i++) {
        if (arr[i] > max) {
            max = arr[i];
        }
    }
    return max;
}
double get_min(double *arr, int size) {
    double min = arr[0];
    for (int i = 1; i < size; i++) {
        if (arr[i] < min) {
            min = arr[i];
        }
    }
    return min;
}

void matrix_elementwise_mul(double *A, double *B, double *C, int rows, int cols) {
    for (int i = 0; i < rows; i++) {
        for (int j = 0; j < cols; j++) {
            C[i * cols + j] = A[i * cols + j] * B[i * cols + j];
        }
    }
}

void clip(double *arr, int size, double min, double max) {
    for (int i = 0; i < size; i++) {
        if (arr[i] < min) {
            arr[i] = min;
        } else if (arr[i] > max) {
            arr[i] = max;
        }
    }
}

void clip2(double *arr, const double *min, const double *max, int size) {
    for (int i = 0; i < size; i++) {
        if (arr[i] < min[i]) {
            arr[i] = min[i];
        } else if (arr[i] > max[i]) {
            arr[i] = max[i];
        }
    }
}

void get_diagonal(double *input, int size, double *out) {
    for (int i = 0; i < size; i++) {
        out[i] = input[i * size + i];
    }
}


void create_diagonal_matrix(double *input, int size, double *out) {
    for (int i = 0; i < size * size; i++) {
        out[i] = 0.0;
    }
    for (int i = 0; i < size; i++) {
        out[i * size + i] = input[i];
    }
}

void max_normalisation(double *arr, int size){
    double max = get_max(arr, size);
    max = fabs(max);
    if (max != 0){
        for (int i = 0; i < size; i++){
            arr[i] = arr[i] / max;
        }
    }
}



void print_matrix(double *matrix, int rows, int cols) {
    printf(" Matrix (%dx%d):\n", rows, cols);
    for (int i = 0; i < rows; i++) {
        for (int j = 0; j < cols; j++) {
            printf("%lf ", matrix[i * cols + j]);
        }
        printf("\n");
    }
}

void create_Rx(double roll, double *Rx) {
    Rx[0] = 1; Rx[1] = 0;          Rx[2] = 0;
    Rx[3] = 0; Rx[4] = cos(roll);  Rx[5] = -sin(roll);
    Rx[6] = 0; Rx[7] = sin(roll);  Rx[8] = cos(roll);
}

void create_Ry(double pitch, double *Ry) {
    Ry[0] = cos(pitch);  Ry[1] = 0; Ry[2] = sin(pitch);
    Ry[3] = 0;           Ry[4] = 1; Ry[5] = 0;
    Ry[6] = -sin(pitch); Ry[7] = 0; Ry[8] = cos(pitch);
}

void create_Rz(double yaw, double *Rz) {
    Rz[0] = cos(yaw);  Rz[1] = -sin(yaw); Rz[2] = 0;
    Rz[3] = sin(yaw);  Rz[4] = cos(yaw);  Rz[5] = 0;
    Rz[6] = 0;         Rz[7] = 0;         Rz[8] = 1;
}
