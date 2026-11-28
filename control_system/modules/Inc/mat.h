#ifndef MAT_H
#define MAT_H

#include "vec3.h"

//Row-major. Does not own its data: the caller provides the storage.
typedef struct{
    int rows;
    int cols;
    float *data;
} mat;

//Declares "float name_data[r*c]" and "mat name" pointing to it (not initialized)
#define MAT_DECLARE(name, r, c) \
    float name##_data[(r) * (c)]; \
    mat name = { .rows = (r), .cols = (c), .data = name##_data }

#define MAT_AT(M, i, j) ((M)->data[(i) * (M)->cols + (j)])

//All return 0 on success, -1 on a size mismatch
int mat_mul(const mat *A, const mat *B, mat *C);
int mat_sum(const mat *A, const mat *B, mat *C);
int mat_subtract(const mat *A, const mat *B, mat *C);
int mat_scale(const mat *A, float b, mat *C);
int mat_transpose(const mat *A, mat *C);
int mat_congruence(const mat *A, const mat *X, mat *C);
int mat_solve(const mat *A, const mat *B, mat *X);
int mat_vector_skew(vec3 v, mat *M);
int mat_initialize_identity(mat *A);
int mat_initialize_zeros(mat *A);
int mat_set_block(mat *dst, int row, int col, const mat *src);

#endif
