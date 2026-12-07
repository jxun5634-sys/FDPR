#pragma once
double** matrix_init(int M, int N);
void matrix_tr(double** t, double** tr, int col, int row);
void matrix_delete(double** a, int M, int N);
void matrix_multi(double** a, double** b, double** c, int a_row, int a_col, int b_col);
void matrix_add(double** a, double** b, int col, int row);

bool GetMatrixInverse(double** a, int M, double** result);
void getM(double** t, double** tr, double** M, int n, int m);
bool getMk(double** p, double** q, double** Mk, int b, int d, int m, int n);
double sim_KLD(double** a, double** b, int col, int row, int D);
double trMatrix(double** a, int col);
void matrix_cov(double** a, double** b, int col, int row);
double getA(double** a, int size);

int** matrix_init_int(int M, int N);
