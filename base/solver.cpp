#include <solver.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace Engine
{

    void LCPsolver::solve(double *A, double *b, double *x, int n, int max_iter, double tol)
    {
        if (n <= 0)
            return;

        for (int iter = 0; iter < max_iter; ++iter)
        {
            double max_diff = 0.0;
            for (int i = 0; i < n; ++i)
            {
                const double diag = A[i * n + i];
                if (diag <= 1e-12)
                {
                    max_diff = std::max(max_diff, std::abs(x[i]));
                    x[i] = 0.0;
                    continue;
                }

                double sum = b[i];
                const double *row = A + i * n;
                for (int j = 0; j < n; ++j)
                {
                    if (j != i)
                        sum += row[j] * x[j];
                }

                const double new_x = std::max(0.0, -sum / diag);
                max_diff = std::max(max_diff, std::abs(new_x - x[i]));
                x[i] = new_x;
            }
            if (max_diff < tol)
                break;
        }
    }

    void LCPsolver::solveContactFriction(const double *A,
                                         const double *b,
                                         double *x,
                                         int num_contacts,
                                         double mu,
                                         int max_iter,
                                         double tol)
    {
        if (num_contacts <= 0)
            return;

        const int m = num_contacts * 3;
        for (int iter = 0; iter < max_iter; ++iter)
        {
            double max_diff = 0.0;
            for (int c = 0; c < num_contacts; ++c)
            {
                const int in = 3 * c;
                const int it1 = 3 * c + 1;
                const int it2 = 3 * c + 2;

                // 1. Normal unilateral constraint: lambda_n >= 0
                const double diag_n = A[in * m + in];
                if (diag_n <= 1e-12)
                {
                    max_diff = std::max(max_diff, std::abs(x[in]));
                    x[in] = 0.0;
                }
                else
                {
                    double sum_n = b[in];
                    const double *row_n = A + in * m;
                    for (int j = 0; j < m; ++j)
                    {
                        if (j != in)
                            sum_n += row_n[j] * x[j];
                    }
                    const double new_xn = std::max(0.0, -sum_n / diag_n);
                    max_diff = std::max(max_diff, std::abs(new_xn - x[in]));
                    x[in] = new_xn;
                }

                // 2. Isotropic Coulomb friction cone: ||(lambda_t1, lambda_t2)||_2 <= mu * lambda_n
                const double limit = mu * x[in];
                if (limit <= 0.0)
                {
                    max_diff = std::max(max_diff, std::max(std::abs(x[it1]), std::abs(x[it2])));
                    x[it1] = 0.0;
                    x[it2] = 0.0;
                    continue;
                }

                const double a11 = A[it1 * m + it1];
                const double a22 = A[it2 * m + it2];
                const double a12 = A[it1 * m + it2];

                const double *row_t1 = A + it1 * m;
                const double *row_t2 = A + it2 * m;

                double r1 = b[it1];
                double r2 = b[it2];
                for (int j = 0; j < m; ++j)
                {
                    r1 += row_t1[j] * x[j];
                    r2 += row_t2[j] * x[j];
                }

                double new_t1 = 0.0;
                double new_t2 = 0.0;
                if (a11 <= 1e-12 && a22 <= 1e-12)
                {
                    new_t1 = 0.0;
                    new_t2 = 0.0;
                }
                else if (a22 <= 1e-12)
                {
                    new_t1 = std::clamp(x[it1] - r1 / a11, -limit, limit);
                    new_t2 = 0.0;
                }
                else if (a11 <= 1e-12)
                {
                    new_t1 = 0.0;
                    new_t2 = std::clamp(x[it2] - r2 / a22, -limit, limit);
                }
                else
                {
                    // Gershgorin upper bound on lambda_max(W_tt) guarantees contraction and isotropic direction
                    const double step_denom = std::max(a11, a22) + std::abs(a12);
                    new_t1 = x[it1] - r1 / step_denom;
                    new_t2 = x[it2] - r2 / step_denom;
                    const double norm_t = std::hypot(new_t1, new_t2);
                    if (norm_t > limit)
                    {
                        const double scale = limit / norm_t;
                        new_t1 *= scale;
                        new_t2 *= scale;
                    }
                }

                max_diff = std::max(max_diff, std::max(std::abs(new_t1 - x[it1]), std::abs(new_t2 - x[it2])));
                x[it1] = new_t1;
                x[it2] = new_t2;
            }

            if (max_diff < tol)
                break;
        }
    }

    bool Solver::choleskyFactorize(const double *A, double *L, int n)
    {
        if (n <= 0)
            return true;

        std::fill(L, L + n * n, 0.0);
        for (int i = 0; i < n; ++i)
        {
            for (int j = 0; j <= i; ++j)
            {
                double sum = 0.0;
                for (int k = 0; k < j; ++k)
                    sum += L[i * n + k] * L[j * n + k];

                if (i == j)
                {
                    double diag = A[i * n + i] - sum;
                    if (diag <= 0.0)
                        return false;
                    L[i * n + j] = std::sqrt(diag);
                }
                else
                {
                    L[i * n + j] = (A[i * n + j] - sum) / L[j * n + j];
                }
            }
        }
        return true;
    }

    void Solver::choleskyBackSolve(const double *L, const double *b, double *x, int n)
    {
        if (n <= 0)
            return;

        std::vector<double> y(n, 0.0);
        for (int i = 0; i < n; ++i)
        {
            double sum = 0.0;
            for (int k = 0; k < i; ++k)
                sum += L[i * n + k] * y[k];
            y[i] = (b[i] - sum) / L[i * n + i];
        }

        for (int i = n - 1; i >= 0; --i)
        {
            double sum = 0.0;
            for (int k = i + 1; k < n; ++k)
                sum += L[k * n + i] * x[k];
            x[i] = (y[i] - sum) / L[i * n + i];
        }
    }

    void Solver::choleskySolve(double *A, double *b, double *x, int n)
    {
        if (n <= 0)
            return;
        std::vector<double> L(static_cast<size_t>(n) * static_cast<size_t>(n), 0.0);
        if (!choleskyFactorize(A, L.data(), n))
            throw std::runtime_error("Matrix is not positive definite.");
        choleskyBackSolve(L.data(), b, x, n);
    }

    void Solver::LSolve(double *L, double *b, double *x, int n)
    {
        for (int i = 0; i < n; ++i)
        {
            double sum = 0.0;
            for (int k = 0; k < i; ++k)
                sum += L[i * n + k] * x[k];
            x[i] = (b[i] - sum) / L[i * n + i];
        }
    }
}