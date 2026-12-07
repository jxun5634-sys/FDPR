#include "stdafx.h"
#include<iostream> 
#include<fstream>
#include<stdio.h>
#include<string>
#include<vector>
#include<math.h>


using namespace std;

double** matrix_init(int M, int N)
{
    double** a = new double* [M];
    for (int j = 0; j < M; j++)
    {
        a[j] = new double[N]();
    }
    return a;
}

int** matrix_init_int(int M, int N)
{
    int** a = new int* [M];
    for (int j = 0; j < M; j++)
    {
        a[j] = new int[N]();
    }
    return a;
}


void matrix_tr(double** t, double** tr, int col, int row)
{
    for (int i = 0; i < col; ++i)
    {
        for (int j = 0; j < row; ++j)
        {
            tr[i][j] = t[j][i];
        }
    }
}

void matrix_delete(double** a, int M, int N)
{
    for (int j = 0; j < M; j++)
    {
        delete[] a[j];
    }
    delete[] a;
}

void matrix_multi(double** a, double** b, double** c, int a_row, int a_col, int b_col)
{
    for (int i = 0; i < a_row; i++)
    {
        for (int j = 0; j < b_col; j++)
        {
            for (int k = 0; k < a_col; k++)
            {
                c[i][j] += a[i][k] * b[k][j];
            }
        }
    }
}

void matrix_add(double** a, double** b, int col, int row)
{
    for (int i = 0; i < row; i++)
    {
        for (int j = 0; j < col; j++)
        {
            a[i][j] += b[i][j];
        }
    }
}





bool GetMatrixInverse(double** a, int M, double** result)
{
    int i, j, k;
    int N = 2 * M;
    double** b;
    b = matrix_init(M, N);
    for (i = 0; i < M; i++)
    {
        for (j = 0; j < M; j++)
        {
            b[i][j] = a[i][j];
        }
    }



    /*****************扩展矩阵***********************/
    for (i = 0; i < M; i++)
    {
        for (j = M; j < N; j++)
        {
            if (i == (j - M))
            {
                b[i][j] = 1;
            }
            else
            {
                b[i][j] = 0;
            }
        }
    }
    /*****************扩展矩阵***********************/

    /*****************求逆模块***********************/
    for (i = 0; i < M; i++)
    {
        if (b[i][i] == 0)
        {
            for (k = i; k < M; k++)
            {
                if (b[k][k] != 0)
                {
                    for (int j = 0; j < N; j++)
                    {
                        double temp;
                        temp = b[i][j];
                        b[i][j] = b[k][j];
                        b[k][j] = temp;
                    }
                    break;
                }
            }
            if (k == M)
            {
                cout << "该矩阵不可逆！" << endl;
                return false;
            }
        }
        for (j = N - 1; j >= i; j--)
        {
            b[i][j] /= b[i][i];
        }

        for (k = 0; k < M; k++)
        {
            if (k != i)
            {
                double temp = b[k][i];
                for (j = 0; j < N; j++)
                {
                    b[k][j] -= temp * b[i][j];
                }
            }
        }
    }


    /*****************求逆模块***********************/

    /*****************导出结果***********************/
    for (i = 0; i < M; i++)
    {
        for (j = M; j < N; j++)
        {
            result[i][j - M] = b[i][j];
        }
    }



    /*****************导出结果***********************/


}



void getM(double** t, double** tr, double** M, int n, int m)
{
    double** trt, ** mu_t_trt, ** mu_tr_trt, ** tr_trt_inv;
    bool flag;
    trt = matrix_init(n, m);
    mu_t_trt = matrix_init(m, m);
    mu_tr_trt = matrix_init(m, m);
    tr_trt_inv = matrix_init(m, m);
    matrix_tr(tr, trt, n, m);


    matrix_multi(t, trt, mu_t_trt, m, n, m);

    matrix_multi(tr, trt, mu_tr_trt, m, n, m);


    //matrixInversion(mu_tr_trt, m);


    flag = GetMatrixInverse(mu_tr_trt, m, tr_trt_inv);




    matrix_multi(mu_t_trt, tr_trt_inv, M, m, m, m);



    matrix_delete(trt, n, m);
    matrix_delete(mu_t_trt, m, m);
    matrix_delete(mu_tr_trt, m, m);
    matrix_delete(tr_trt_inv, m, m);
}

bool getMk(double** p, double** q, double** Mk, int b, int d, int m, int n)
{
    double** KP, ** KP_t, ** KP_KPt, ** KP_KPt_inv, ** p_t, ** pt_p, ** q_KPt;
    bool flag;
    KP = matrix_init(n, n);
    KP_t = matrix_init(n, n);
    KP_KPt = matrix_init(n, n);
    KP_KPt_inv = matrix_init(n, n);
    p_t = matrix_init(n, m);
    pt_p = matrix_init(n, n);
    q_KPt = matrix_init(m, n);

    matrix_tr(p, p_t, n, m);

    matrix_multi(p_t, p, pt_p, n, m, n);



    for (int i = 0; i < n; i++)
    {
        for (int j = 0; j < n; j++)
        {
            KP[i][j] = pow((pt_p[i][j] + b), d);
        }
    }



    matrix_tr(KP, KP_t, n, n);
    matrix_multi(KP, KP_t, KP_KPt, n, n, n);

    flag = GetMatrixInverse(KP_KPt, n, KP_KPt_inv);
    if (flag == false)
    {
        return false;
    }


    matrix_multi(q, KP_t, q_KPt, m, n, n);


    matrix_multi(q_KPt, KP_KPt_inv, Mk, m, n, n);


    /*matrix_delete(KP, n, n);
    matrix_delete(KP_t, n, m);
    matrix_delete(KP_KPt, n, m);
    matrix_delete(KP_KPt_inv, n, n);
    matrix_delete(p_t, n, m);
    matrix_delete(pt_p, n, n);
    matrix_delete(q_KPt, m, n);*/
}

double trMatrix(double** a, int col)
{
    double tr = 0;
    for (int i = 0; i < col; i++) {
        for (int j = 0; j < col; j++) {
            if (i == j) {
                tr += a[i][j];
            }
        }
    }
    return tr;
}

void matrix_cov(double** a, double** b, int col, int row)
{
    vector<double> E(col);
    for (int j = 0; j < col; ++j)
    {
        double sum = 0;
        for (int i = 0; i < row; ++i)
        {
            sum += a[i][j];
        }
        E[j] = sum / row;
    }

    vector<vector<double>> centerMatrix(row, vector<double>(col));
    vector<vector<double>> centerMatrixT(col, vector<double>(row));
    for (int i = 0; i < row; i++)
    {
        for (int j = 0; j < col; j++)
        {
            centerMatrix[i][j] = a[i][j] - E[j];
            centerMatrixT[j][i] = centerMatrix[i][j];
        }
    }

    for (int i = 0; i < col; ++i)
        for (int j = 0; j < col; ++j)
            for (int k = 0; k < row; ++k)
                b[i][j] += centerMatrixT[i][k] * centerMatrix[k][j];
    for (int i = 0; i < col; ++i)
    {
        for (int j = 0; j < col; ++j)
            b[i][j] /= (row - 1.0);
    }


}

double getA(double** a, int size) //输入代表矩阵的二维数组、矩阵阶数，返回矩阵的行列式
{
    int i, j, k, t;
    double result = 1;
    for (i = 0; i < size - 1; i++)
    {
        while (a[i][i] == 0)//while里边防止除数分母0
        {
            for (j = i + 1; j < size; j++)
                if (a[j][i] != 0 || j == size - 1)
                    break;
            for (k = i; k < size; k++)
            {
                t = a[i][k]; a[i][k] = a[j][k]; a[j][k] = -t;
            }
            if (j == size - 1)
                i++;
            if (i == size - 1)
                break;
        }
        for (k = i + 1; k < size; k++)
            for (j = size - 1; j > i - 1; j--)
                a[k][j] -= a[i][j] / a[i][i] * a[k][i];
    }

    for (i = 0; i < size; i++)
        result *= a[i][i];

    return result;
}

double sim_KLD(double** a, double** b, int col, int row, int D)
{
    double KLD1 = 0;
    double KLD2 = 0;
    double KLD3 = 0;
    double KLD = 0;
    double result;
    bool flag;
    double** pcov, ** qcov;
    pcov = matrix_init(col, col);

    qcov = matrix_init(col, col);

    matrix_cov(a, pcov, col, row);

    matrix_cov(b, qcov, col, row);




    vector<double> EP(col);
    for (int j = 0; j < col; ++j)
    {
        double sump = 0;
        for (int i = 0; i < row; ++i)
        {
            sump += a[i][j];
        }
        EP[j] = sump / row;
    }

    vector<double> EQ(col);
    for (int j = 0; j < col; ++j)
    {
        double sumq = 0;
        for (int i = 0; i < row; ++i)
        {
            sumq += b[i][j];
        }
        EQ[j] = sumq / row;
    }

    vector<double> mean(col);
    for (int i = 0; i < col; i++)
    {
        mean[i] = EP[i] - EQ[i];
    }

    vector<double> temp1(col);
    for (int i = 0; i < col; i++)
    {
        for (int j = 0; j < col; j++)
        {
            temp1[i] += mean[j];
        }
    }

    for (int i = 0; i < col; i++)
    {
        KLD3 += temp1[i] * mean[i];
    }

    KLD1 = 0;

    KLD2 = -63272;
    KLD = (KLD1 + KLD2 + KLD3 - D) * 0.5;
    return KLD;
}

