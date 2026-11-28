#include "mat.h"
#include <math.h>

static int same_size(const mat *A, const mat *B)
{
    return A->rows == B->rows && A->cols == B->cols;
}

//C must not alias A or B
int mat_mul(const mat *A, const mat *B, mat *C)
{
    if(A->cols != B->rows) return -1;
    if(C->rows != A->rows || C->cols != B->cols) return -1;
    if(C->data == A->data || C->data == B->data) return -1;

    for(int i = 0; i < A->rows; i++){
        for(int j = 0; j < B->cols; j++){
            float v = 0.0f;
            for(int k = 0; k < A->cols; k++){
                v = v + MAT_AT(A, i, k) * MAT_AT(B, k, j);
            }
            MAT_AT(C, i, j) = v;
        }
    }
    return 0;
}

//Element-wise: C may alias A or B
int mat_sum(const mat *A, const mat *B, mat *C)
{
    if(!same_size(A, B) || !same_size(A, C)) return -1;

    for(int i = 0; i < A->rows * A->cols; i++){
        C->data[i] = A->data[i] + B->data[i];
    }
    return 0;
}

int mat_subtract(const mat *A, const mat *B, mat *C)
{
    if(!same_size(A, B) || !same_size(A, C)) return -1;

    for(int i = 0; i < A->rows * A->cols; i++){
        C->data[i] = A->data[i] - B->data[i];
    }
    return 0;
}

int mat_scale(const mat *A, float b, mat *C)
{
    if(!same_size(A, C)) return -1;

    for(int i = 0; i < A->rows * A->cols; i++){
        C->data[i] = b * A->data[i];
    }
    return 0;
}

//C must not alias A
int mat_transpose(const mat *A, mat *C)
{
    if(C->rows != A->cols || C->cols != A->rows) return -1;
    if(C->data == A->data) return -1;

    for(int i = 0; i < A->rows; i++){
        for(int j = 0; j < A->cols; j++){
            MAT_AT(C, j, i) = MAT_AT(A, i, j);
        }
    }
    return 0;
}

int mat_initialize_identity(mat *A)
{
    for(int i=0; i < A->rows; i++)
    {
        for(int j=0; j < A->cols; j++)
        {
            if(i != j){
                MAT_AT(A, i, j) = 0;
            }else{
                MAT_AT(A, i, j) = 1;
            }
        }
    }
    return 0;
}

int mat_initialize_zeros(mat *A)
{
    int size = A->cols * A->rows;
    for(int i=0; i < size; i++){
        A->data[i] = 0.0f;
    }
    return 0;
}

//Solve A X = B (Gauss-Jordan, partial pivoting). X may alias B, not A.
//Returns -1 if A is singular.
int mat_solve(const mat *A, const mat *B, mat *X)
{
    const int n = A->rows;
    const int k = B->cols;
    if(A->cols != n) return -1;
    if(B->rows != n) return -1;
    if(X->rows != n || X->cols != k) return -1;
    if(X->data == A->data) return -1;

    MAT_DECLARE(W_mat, n, n);
    mat *W = &W_mat;
    for(int i = 0; i < n * n; i++) W->data[i] = A->data[i];

    if(X->data != B->data){
        for(int i = 0; i < n * k; i++) X->data[i] = B->data[i];
    }

    for(int col = 0; col < n; col++){
        int pivot = col;
        float max = fabsf(MAT_AT(W, col, col));
        for(int r = col + 1; r < n; r++){
            float v = fabsf(MAT_AT(W, r, col));
            if(v > max){ max = v; pivot = r; }
        }
        if(max < 1e-12f) return -1;

        if(pivot != col){
            for(int j = 0; j < n; j++){
                float t = MAT_AT(W, col, j);
                MAT_AT(W, col, j) = MAT_AT(W, pivot, j);
                MAT_AT(W, pivot, j) = t;
            }
            for(int j = 0; j < k; j++){
                float t = MAT_AT(X, col, j);
                MAT_AT(X, col, j) = MAT_AT(X, pivot, j);
                MAT_AT(X, pivot, j) = t;
            }
        }

        float inv_p = 1.0f / MAT_AT(W, col, col);
        for(int j = 0; j < n; j++) MAT_AT(W, col, j) *= inv_p;
        for(int j = 0; j < k; j++) MAT_AT(X, col, j) *= inv_p;

        for(int r = 0; r < n; r++){
            if(r == col) continue;
            float f = MAT_AT(W, r, col);
            if(f == 0.0f) continue;
            for(int j = 0; j < n; j++) MAT_AT(W, r, j) -= f * MAT_AT(W, col, j);
            for(int j = 0; j < k; j++) MAT_AT(X, r, j) -= f * MAT_AT(X, col, j);
        }
    }
    return 0;
}

//C = A X A^T, upper triangle mirrored so C is exactly symmetric. C must not alias A.
int mat_congruence(const mat *A, const mat *X, mat *C)
{
    const int m = A->rows;
    const int n = A->cols;

    if(X->rows != n || X->cols != n) return -1;
    if(C->rows != m || C->cols != m) return -1;
    if(C->data == A->data) return -1;

    MAT_DECLARE(tmp_mat, m, n);
    mat *tmp = &tmp_mat;

    mat_mul(A, X, tmp);

    for(int i = 0; i < m; i++){
        for(int j = i; j < m; j++){
            float v = 0.0f;
            for(int k = 0; k < n; k++){
                v += MAT_AT(tmp, i, k) * MAT_AT(A, j, k);
            }
            MAT_AT(C, i, j) = v;
            MAT_AT(C, j, i) = v;
        }
    }
    return 0;
}

//[v]x, so that [v]x * b = v x b. M must be 3x3.
int mat_vector_skew(vec3 v, mat *M)
{
    if(M->rows != 3 || M->cols != 3) return -1;

    float *d = M->data;
    d[0] = 0.0f;  d[1] = -v.z;  d[2] =  v.y;
    d[3] =  v.z;  d[4] = 0.0f;  d[5] = -v.x;
    d[6] = -v.y;  d[7] =  v.x;  d[8] = 0.0f;
    return 0;
}

int mat_set_block(mat *dst, int row, int col, const mat *src)
{
    if(row < 0 || col < 0) return -1;
    if(row + src->rows > dst->rows || col + src->cols > dst->cols) return -1;
    if(dst->data == src->data) return -1;

    for(int i = 0; i < src->rows; i++){
        for(int j = 0; j < src->cols; j++){
            MAT_AT(dst, row + i, col + j) = MAT_AT(src, i, j);
        }
    }
    return 0;
}
