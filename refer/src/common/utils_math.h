#include <stdlib.h>
#include <stdio.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <yaml.h>

#ifndef utils_math_H
#define utils_math_H
#include "utils_math.h"
#include "filters.h"

// Mathematical functions
double *zeros(size_t size);
double *ones(size_t size);
double *eye(size_t size);
void matrix_cpy(double *a, const double *b, int size);
void matrix_add(double *a, double *b, double *result, int rows, int cols);
void matrix_factor(double* matrix,double* matrix_out, int rows, int cols, double factor);
void matrix_factor_plus(double* matrix, int rows, int cols, double factor);
void matrix_multiply(double *a, double *b, double *result, int rows_a, int cols_a, int cols_b);
void matrix_transpose(double* input, double* output, int rows_input, int cols_input);
void difference_term_to_term(double *a, double *b, double *result, int size);
// int matrix_inverse(double *matrix, double *inverse, int n);
void swap_rows(double *mat, int row1, int row2, int n);
void forward_substitution(double *L, double *b, double *y, int n);
void backward_substitution(double *U, double *y, double *x, int n);
int matrix_inverse(double *A, double *A_inv, int n);
double norm_vec(const double *vector, int size);
double get_mean(double* arr, int size);
double get_std(double* arr, int size);
double get_max(double *arr, int size);
double get_min(double *arr, int size);
void matrix_elementwise_mul(double *A, double *B, double *C, int rows, int cols);
void clip(double *arr, int size, double min, double max);
void clip2(double *arr, const double *min, const double *max, int size);
void get_diagonal(double *input, int size, double *out);
void create_diagonal_matrix(double *input, int size, double *out);
void max_normalisation(double *arr, int size);
void print_matrix(double *matrix, int rows, int cols);
void create_Rx(double roll, double *Rx);
void create_Ry(double pitch, double *Ry);
void create_Rz(double yaw, double *Rz);


#endif 