#pragma once
#include "matrix.h"
#include <cmath>
#include <stdexcept>
#include <type_traits>

namespace Engine
{
    template <typename T, typename Enable>
    struct DynamicMatrix;

    template <typename Type>
    struct DynamicMatrix<Type, typename std::enable_if<std::is_arithmetic<Type>::value>::type>;

    template <typename inst, template <typename...> typename tmpl>
    struct is_instantiation_of : std::false_type
    {
    };

    template <template <typename...> typename impl, typename... args>
    struct is_instantiation_of<impl<args...>, impl> : std::true_type
    {
    };

    template <typename T, typename enable = void>
    struct find_type
    {
        using type = T;
    };

    template <typename T>
    struct find_type<T, typename std::enable_if<is_instantiation_of<T, DynamicMatrix>::value>::type>
    {
        using type = typename find_type<typename T::value_type>::type;
    };

    template <typename T, typename enable = void>
    struct DynamicMatrix
    {
        int rows;
        int cols;
        T *data;
        using value_type = T;

        DynamicMatrix() : rows(0), cols(0), data(nullptr) {}

        DynamicMatrix(int r, int c) : rows(r), cols(c)
        {
            data = (rows * cols > 0) ? new T[rows * cols]() : nullptr;
        }

        DynamicMatrix(const DynamicMatrix &other) : rows(other.rows), cols(other.cols)
        {
            if (rows * cols > 0 && other.data != nullptr)
            {
                data = new T[rows * cols]();
                for (int i = 0; i < rows * cols; i++)
                    data[i] = other.data[i];
            }
            else
            {
                data = nullptr;
            }
        }

        DynamicMatrix(DynamicMatrix &&other) noexcept : rows(other.rows), cols(other.cols), data(other.data)
        {
            other.rows = 0;
            other.cols = 0;
            other.data = nullptr;
        }

        DynamicMatrix &operator=(const DynamicMatrix &other)
        {
            if (this == &other)
                return *this;
            delete[] data;
            rows = other.rows;
            cols = other.cols;
            if (rows * cols > 0 && other.data != nullptr)
            {
                data = new T[rows * cols]();
                for (int i = 0; i < rows * cols; i++)
                    data[i] = other.data[i];
            }
            else
            {
                data = nullptr;
            }
            return *this;
        }

        DynamicMatrix &operator=(DynamicMatrix &&other) noexcept
        {
            if (this == &other)
                return *this;
            delete[] data;
            rows = other.rows;
            cols = other.cols;
            data = other.data;
            other.rows = 0;
            other.cols = 0;
            other.data = nullptr;
            return *this;
        }

        Point2i get_size() const
        {
            int r = 0, c = 0;
            for (int i = 0; i < this->cols; i++)
                c += this->data[i].get_size()[1];
            for (int i = 0; i < rows; i++)
                r += this->data[i * this->cols].get_size()[0];
            return Point2i(r, c);
        }

        typename find_type<T>::type at(int row, int col) const
        {
            int target_row = 0, target_col = 0;
            for (int i = 0; i < this->rows; i++)
            {
                const int block_rows = data[i * this->cols].get_size()[0];
                if (row < block_rows)
                {
                    target_row = i;
                    break;
                }
                row -= block_rows;
            }
            for (int j = 0; j < this->cols; j++)
            {
                const int block_cols = data[j].get_size()[1];
                if (col < block_cols)
                {
                    target_col = j;
                    break;
                }
                col -= block_cols;
            }
            return data[this->cols * target_row + target_col].at(row, col);
        }

        void custom_free()
        {
            delete[] data;
            data = nullptr;
        }

        ~DynamicMatrix()
        {
            this->custom_free();
        }

        DynamicMatrix<typename find_type<T>::type> dense() const
        {
            Point2i size = this->get_size();
            using Type = typename find_type<T>::type;
            DynamicMatrix<Type> dense_matrix(size[0], size[1]);
            for (int i = 0; i < size[0]; i++)
                for (int j = 0; j < size[1]; j++)
                    dense_matrix.data[i * size[1] + j] = this->at(i, j);

            return dense_matrix;
        }
    };

    template <typename Type>
    struct DynamicMatrix<Type, typename std::enable_if<std::is_arithmetic<Type>::value>::type>
    {
        int rows;
        int cols;
        Type *data;
        using value_type = Type;

        DynamicMatrix() : rows(0), cols(0), data(nullptr) {}

        DynamicMatrix(int r, int c) : rows(r), cols(c)
        {
            if (rows * cols > 0)
            {
                data = (Type *)malloc(rows * cols * sizeof(Type));
                memset(data, 0, rows * cols * sizeof(Type));
            }
            else
            {
                data = nullptr;
            }
        }

        template <int r, int c>
        DynamicMatrix(const Matrix<Type, r, c> &x) : rows(r), cols(c)
        {
            data = (Type *)malloc(rows * cols * sizeof(Type));
            for (int i = 0; i < rows * cols; i++)
                data[i] = x[i];
        }

        DynamicMatrix(const DynamicMatrix<Type> &m) : rows(m.rows), cols(m.cols)
        {
            if (rows * cols > 0 && m.data != nullptr)
            {
                data = (Type *)malloc(rows * cols * sizeof(Type));
                memcpy(data, m.data, rows * cols * sizeof(Type));
            }
            else
            {
                data = nullptr;
            }
        }

        DynamicMatrix(DynamicMatrix<Type> &&m) noexcept : rows(m.rows), cols(m.cols), data(m.data)
        {
            m.rows = 0;
            m.cols = 0;
            m.data = nullptr;
        }

        void _impl_args(int index, const Type &t)
        {
            this->data[index] = t;
        }

        template <typename... Args>
        void _impl_args(int index, const Type &t, const Args &...rest)
        {
            this->data[index] = t;
            _impl_args(index + 1, rest...);
        }

        template <typename... Args>
        DynamicMatrix(const Type &t, const Args &...rest) : rows(1), cols(sizeof...(rest) + 1)
        {
            this->data = (Type *)malloc((sizeof...(rest) + 1) * sizeof(Type));
            this->data[0] = t;
            _impl_args(1, rest...);
        }

        DynamicMatrix &operator=(const DynamicMatrix<Type> &b)
        {
            if (this == &b)
                return *this;
            free(this->data);
            this->rows = b.rows;
            this->cols = b.cols;
            if (rows * cols > 0 && b.data != nullptr)
            {
                this->data = (Type *)malloc(rows * cols * sizeof(Type));
                memcpy(this->data, b.data, rows * cols * sizeof(Type));
            }
            else
            {
                this->data = nullptr;
            }
            return *this;
        }

        DynamicMatrix &operator=(DynamicMatrix<Type> &&b) noexcept
        {
            if (this == &b)
                return *this;
            free(this->data);
            this->data = b.data;
            this->rows = b.rows;
            this->cols = b.cols;
            b.rows = 0;
            b.cols = 0;
            b.data = nullptr;
            return *this;
        }

        Point2i get_size() const
        {
            return Point2i(rows, cols);
        }

        DynamicMatrix<Type> set_size(int r, int c)
        {
            this->rows = r;
            this->cols = c;
            return std::move(*this);
        }

        DynamicMatrix<Type> T() const
        {
            DynamicMatrix<Type> m(cols, rows);
            for (int r = 0; r < cols; r++)
                for (int c = 0; c < rows; c++)
                    m.data[r * rows + c] = this->data[c * cols + r];

            return m;
        }

        Type at(int row, int col) const
        {
            return data[row * cols + col];
        }

        void custom_free()
        {
            free(data);
            data = nullptr;
        }

        ~DynamicMatrix()
        {
            this->custom_free();
        }

        DynamicMatrix<Type> operator*(const DynamicMatrix<Type> &b) const
        {
            assert(this->cols == b.rows);
            auto res = DynamicMatrix<Type>(rows, b.cols);
            for (int m = 0; m < rows; m++)
                for (int s = 0; s < b.cols; s++)
                {
                    res.data[m * b.cols + s] = 0;
                    for (int n = 0; n < b.rows; n++)
                        res.data[m * b.cols + s] += this->data[m * cols + n] * b.data[n * b.cols + s];
                }
            return res;
        }
    };

    inline void solve(const DynamicMatrix<double> &A, const DynamicMatrix<double> &b, DynamicMatrix<double> &x)
    {
        int n = A.rows;
        if (A.cols != n || b.cols != 1 || b.rows != n)
        {
            throw std::invalid_argument("Incompatible dimensions for Cholesky solve.");
        }

        DynamicMatrix<double> L(n, n);
        for (int i = 0; i < n; ++i)
        {
            for (int j = 0; j <= i; ++j)
            {
                double sum = 0.0;
                for (int k = 0; k < j; ++k)
                    sum += L.at(i, k) * L.at(j, k);

                if (i == j)
                {
                    double diag = A.at(i, i) - sum;
                    if (diag <= 0.0)
                        throw std::runtime_error("Matrix is not positive definite.");
                    L.data[i * n + j] = std::sqrt(diag);
                }
                else
                {
                    L.data[i * n + j] = (A.at(i, j) - sum) / L.at(j, j);
                }
            }
        }

        DynamicMatrix<double> y(n, 1);
        for (int i = 0; i < n; ++i)
        {
            double sum = 0.0;
            for (int k = 0; k < i; ++k)
                sum += L.at(i, k) * y.at(k, 0);
            y.data[i] = (b.at(i, 0) - sum) / L.at(i, i);
        }

        for (int i = n - 1; i >= 0; --i)
        {
            double sum = 0.0;
            for (int k = i + 1; k < n; ++k)
                sum += L.at(k, i) * x.at(k, 0);
            x.data[i] = (y.at(i, 0) - sum) / L.at(i, i);
        }
    }

}