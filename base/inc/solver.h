#pragma once
#include <matrix.h>
#define MAX_ITER 100
namespace Engine
{
    class LCPsolver
    {
    public:
        static void solve(double *A, double *b, double *x, int n, int max_iter = MAX_ITER, double tol = 1e-9);
        static void solveContactFriction(const double *A,
                                         const double *b,
                                         double *x,
                                         int num_contacts,
                                         double mu,
                                         int max_iter = MAX_ITER,
                                         double tol = 1e-9);
    };

    class Solver
    {
    public:
        static bool choleskyFactorize(const double *A, double *L, int n);
        static void choleskyBackSolve(const double *L, const double *b, double *x, int n);
        static void choleskySolve(double *A, double *b, double *x, int n);
        static void LSolve(double *A, double *b, double *x, int n);
    };
}