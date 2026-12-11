
#ifndef utils_math_H
#define utils_math_H
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <stddef.h>
#include <stdint.h>



#ifndef EPSILON
#define EPSILON 1e-12
#endif

// Mathematical functions
void zeros(float *out, size_t size);
void ones(float *out, size_t size);
void eye(float *out, size_t dim);

void matrix_cpy(float *a, const float *b, int size);
void matrix_add(float *a, float *b, float *result, uint16_t rows, uint16_t cols);
void matrix_factor(float* matrix,float* matrix_out, int rows, int cols, float factor);
void matrix_factor_plus(float* matrix, int rows, int cols, float factor);
void matrix_multiply(const float *a, const float *b, float *result,uint16_t rows_a, uint16_t cols_a, uint16_t cols_b);
void matrix_transpose(float *input, float *output, uint16_t rows_input, uint16_t cols_input);
void difference_term_to_term(float *a, float *b, float *result, int size);
// int matrix_inverse(float *matrix, float *inverse, int n);
void swap_rows(float *mat, int row1, int row2, int n);
void forward_substitution(float *L, float *b, float *y, int n);
void backward_substitution(float *U, float *y, float *x, int n);
int matrix_inverse(float *A, float *A_inv, int n);
float norm(const float *vector, uint32_t size);
void matrix_elementwise_mul(float *A, float *B, float *C, int rows, int cols);
void clip(float *arr, int size, float min, float max);
void get_diagonal(float *input, int size, float *out);
void create_diagonal_matrix(float *input, int size, float *out);

#endif
