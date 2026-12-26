/*
 * Matrix.cpp
 *
 *  Copyright (c) 2015, Norman Alan Oursland
 *  All rights reserved.
 */

#include "cognitoware/math/data/Matrix.h"
#include "cognitoware/math/data/Vector.h"

#include <algorithm>

namespace cognitoware {
namespace math {
namespace data {

Matrix::Matrix() :
    rows_(0), cols_(0), m_(), row_based_(true) {
}

Matrix::Matrix(std::size_t rows, std::size_t cols) :
    rows_(rows), cols_(cols), m_(rows * cols), row_based_(true) {
}

Matrix::Matrix(std::size_t rows, std::size_t cols, std::vector<double> values) :
    rows_(rows), cols_(cols), m_(values), row_based_(true) {
}

Matrix::Matrix(std::size_t rows, std::size_t cols, std::vector<double> values,
               bool row_based) :
    rows_(rows), cols_(cols), m_(values), row_based_(row_based) {
}

Matrix::Matrix(const Matrix& that) :
    rows_(that.rows_),
        cols_(that.cols_),
        m_(that.m_),
        row_based_(that.row_based_) {
}

Matrix::Matrix(Matrix&& that) :
    rows_(that.rows_),
        cols_(that.cols_),
        m_(std::move(that.m_)),
        row_based_(that.row_based_) {
}

Matrix::~Matrix() {
}

std::size_t Matrix::rows() const {
  return rows_;
}

std::size_t Matrix::cols() const {
  return cols_;
}

std::size_t Matrix::order() const {
  if (rows_ != cols_) {
    throw std::runtime_error("Matrix must be square.");
  }
  return rows_;
}

double Matrix::at(std::size_t row, std::size_t col) const {
  return m_[GetIndex(row, col)];
}

Vector Matrix::GetColumn(std::size_t col) const {
  Vector result;
  std::vector<double> a(rows_);
  if (row_based_) {
    for (std::size_t i = 0; i < a.size(); i++) {
      a[i] = at(i, col);
    }
  } else {
    std::size_t col_start = GetIndex(0, col);
    std::size_t col_end = col_start + a.size();
    std::copy(
        m_.begin() + col_start,
        m_.begin() + col_end,
        a.begin());
  }
  return Vector(a);
}

Matrix& Matrix::operator=(Matrix&& that) {
  rows_ = that.rows_;
  cols_ = that.cols_;
  m_ = std::move(that.m_);
  row_based_ = that.row_based_;
  return *this;
}

Matrix& Matrix::operator+=(const Matrix& that) {
  if (rows_ != that.rows_ || cols_ != that.cols_) {
    throw std::runtime_error("Matrix sizes not compatible.");
  }

  if (row_based_ == that.row_based_) {
    for (std::size_t i = 0; i < m_.size(); i++) {
      m_[i] += that.m_[i];
    }
  } else {
    for (std::size_t row = 0; row < rows(); row++) {
      for (std::size_t col = 0; col < cols(); col++) {
        std::size_t this_index = GetIndex(row, col);
        std::size_t that_index = that.GetIndex(row, col);
        m_[this_index] += that.m_[that_index];
      }
    }
  }

  return *this;
}

Matrix Matrix::operator+(const Matrix& that) const {
  if (rows_ != that.rows_ || cols_ != that.cols_ || row_based_ != that.row_based_) {
    throw std::runtime_error("Matrix sizes not compatible.");
  }
  std::vector<double> m(m_.size());
  for (std::size_t i = 0; i < m_.size(); i++) {
    m[i] = m_[i] + that.m_[i];
  }
  return Matrix(rows_, cols_, m, row_based_);
}

Matrix Matrix::operator-(const Matrix& that) const {
  if (rows_ != that.rows_ || cols_ != that.cols_ || row_based_ != that.row_based_) {
    throw std::runtime_error("Matrix sizes not compatible.");
  }
  std::vector<double> m(m_.size());
  for (std::size_t i = 0; i < m_.size(); i++) {
    m[i] = m_[i] - that.m_[i];
  }
  return Matrix(rows_, cols_, m, row_based_);
}

Matrix Matrix::operator*(const Matrix& that) const {
  if (cols_ != that.rows_) {
    throw std::runtime_error("Matrix sizes not compatible.");
  }
  const std::size_t m = rows_;
  const std::size_t k_dim = cols_;
  const std::size_t n = that.cols_;
  Matrix result(m, n);
  if (m == 0 || k_dim == 0 || n == 0) {
    return result;
  }
  const double* a = m_.data();
  const double* b = that.m_.data();
  double* c = result.m_.data();

  if (row_based_ && that.row_based_) {
    for (std::size_t row = 0; row < m; ++row) {
      double* c_row = c + row * n;
      const double* a_row = a + row * k_dim;
      for (std::size_t k = 0; k < k_dim; ++k) {
        const double aik = a_row[k];
        const double* b_row = b + k * n;
        for (std::size_t col = 0; col < n; ++col) {
          c_row[col] += aik * b_row[col];
        }
      }
    }
  } else if (row_based_ && !that.row_based_) {
    for (std::size_t row = 0; row < m; ++row) {
      double* c_row = c + row * n;
      const double* a_row = a + row * k_dim;
      std::size_t col = 0;
      for (; col + 4 <= n; col += 4) {
        const double* b_col0 = b + (col + 0) * k_dim;
        const double* b_col1 = b + (col + 1) * k_dim;
        const double* b_col2 = b + (col + 2) * k_dim;
        const double* b_col3 = b + (col + 3) * k_dim;
        double sum0 = 0.0;
        double sum1 = 0.0;
        double sum2 = 0.0;
        double sum3 = 0.0;
        for (std::size_t k = 0; k < k_dim; ++k) {
          const double aik = a_row[k];
          sum0 += aik * b_col0[k];
          sum1 += aik * b_col1[k];
          sum2 += aik * b_col2[k];
          sum3 += aik * b_col3[k];
        }
        c_row[col + 0] = sum0;
        c_row[col + 1] = sum1;
        c_row[col + 2] = sum2;
        c_row[col + 3] = sum3;
      }
      for (; col < n; ++col) {
        const double* b_col = b + col * k_dim;
        double sum = 0.0;
        for (std::size_t k = 0; k < k_dim; ++k) {
          sum += a_row[k] * b_col[k];
        }
        c_row[col] = sum;
      }
    }
  } else if (!row_based_ && that.row_based_) {
    for (std::size_t k = 0; k < k_dim; ++k) {
      const double* a_col = a + k * m;
      const double* b_row = b + k * n;
      for (std::size_t row = 0; row < m; ++row) {
        const double aik = a_col[row];
        double* c_row = c + row * n;
        for (std::size_t col = 0; col < n; ++col) {
          c_row[col] += aik * b_row[col];
        }
      }
    }
  } else {
    std::vector<double> col_buf(m);
    double* cb = col_buf.data();
    for (std::size_t col = 0; col < n; ++col) {
      std::fill(cb, cb + m, 0.0);
      const double* b_col = b + col * k_dim;
      for (std::size_t k = 0; k < k_dim; ++k) {
        const double bkc = b_col[k];
        const double* a_col = a + k * m;
        for (std::size_t row = 0; row < m; ++row) {
          cb[row] += a_col[row] * bkc;
        }
      }
      for (std::size_t row = 0; row < m; ++row) {
        c[row * n + col] = cb[row];
      }
    }
  }
  return result;
}

Matrix Matrix::Transpose() const {
  return Matrix(cols_, rows_, m_, !row_based_);
}

Matrix Matrix::Inverse() const {
  if (rows_ != cols_) {
    throw std::runtime_error("Matrix must be square.");
  }
  // set up mean as identity
  Matrix result(rows_, cols_);
  for (std::size_t i = 0; i < cols_; i++) {
    result.m_[result.GetIndex(i, i)] = 1.0;
  }

  Matrix working(rows_, cols_, m_);  // creates a copy of m_
  // Eliminate L
  for (std::size_t col = 0; col < cols_; col++) {
    double diag = working.at(col, col);
    for (std::size_t row = col + 1; row < rows_; row++) {
      double target = working.at(row, col);
      double a = -target / diag;
      working.CombineRow(col, row, a);
      result.CombineRow(col, row, a);
    }
    working.ScaleRow(col, 1.0 / diag);
    result.ScaleRow(col, 1.0 / diag);
  }
  // Eliminate U
  for (std::size_t col = cols_ - 1; col >= 1; col--) {
    double diag = working.at(col, col);  // 1.0
    for (std::size_t row_plus_one = col; row_plus_one > 0; row_plus_one--) {
      std::size_t row = row_plus_one - 1;
      double target = working.at(row, col);
      double a = -target / diag;
      working.CombineRow(col, row, a);
      result.CombineRow(col, row, a);
    }
  }
  return result;
}

Matrix Matrix::Sqrt() const {
  // The matrix square root should be calculated using numerically efficient and stable methods such as the Cholesky decomposition
  if (rows_ != cols_) {
    throw std::runtime_error("Matrix must be square.");
  }
  return CholeskyDecomposition();
}

double Matrix::Determinant() const {
  if (rows() != cols()) {
    throw std::runtime_error("Matrix must be square.");
  }
  switch (rows()) {
    case 0:
      return 1;
    case 1:
      return m_[0];
    case 2: {
      return m_[0] * m_[3] - m_[1] * m_[2];
    }
    case 3: {
      double a = at(0, 0);
      double b = at(0, 1);
      double c = at(0, 2);
      double d = at(1, 0);
      double e = at(1, 1);
      double f = at(1, 2);
      double g = at(2, 0);
      double h = at(2, 1);
      double i = at(2, 2);
      return a * e * i + b * f * g + c * d * h - a * f * h - b * d * i
          - c * e * g;
    }
    default: {
      int swapCount;
      std::vector<std::size_t> pivot;
      Matrix LU = LUDecompositionByGE(&swapCount, &pivot);
      double result = 1.0;
      for (std::size_t k = 0; k < LU.order(); k++) {
        result *= LU.at(pivot[k], k);
      }
      if (swapCount % 2 == 1) {
        result = -result;
      }
      return result;
    }
  }
}

void Matrix::ScaleRow(std::size_t r, double k) {
  for (std::size_t c = 0; c < cols_; c++) {
    m_[GetIndex(r, c)] = k * at(r, c);
  }
}

void Matrix::CombineRow(std::size_t srcRow, std::size_t dstRow, double k) {
  for (std::size_t c = 0; c < cols_; c++) {
    m_[GetIndex(dstRow, c)] = at(dstRow, c) + k * at(srcRow, c);
  }
}

Matrix Matrix::LUDecompositionByGE(int* p_swap_count,
                                   std::vector<std::size_t>* p_pivot) const {
  if (rows_ != cols_) {
    throw std::runtime_error("Matrix must be square.");
  }
  std::vector<std::size_t>& pivot = *p_pivot;
  *p_swap_count = 0;
  std::size_t n = rows();

  // Make a copy of the matrix.
  // We never change the original matrix because the backing array may be reused.
  std::vector<double> a(m_);
  Matrix m(n, n, a);

  InitPivots(n, p_pivot);
  for (std::size_t k = 0; k < n - 1; k++) {
    double maxValue = m.PartialPivot(p_pivot, k, p_swap_count);
    if (maxValue == 0) {
      throw std::runtime_error("Matrix is singular.");
    }
    double m_kk = m.at(pivot[k], k);
    for (std::size_t i = k + 1; i < n; i++) {
      std::size_t ik = m.GetIndex(pivot[i], k);
      m.m_[ik] /= m_kk;
    }
    double* m_data = m.m_.data();
    const double* row_k = m_data + pivot[k] * n;
    for (std::size_t i = k + 1; i < n; i++) {
      double* row_i = m_data + pivot[i] * n;
      const double m_ik = row_i[k];
      for (std::size_t j = k + 1; j < n; j++) {
        row_i[j] -= m_ik * row_k[j];
      }
    }
  }
  if (m.at(pivot[n - 1], n - 1) == 0) {
    throw std::runtime_error("Matrix is singular.");
  }
  return m;
}

Matrix Matrix::RoundSymmetry() {
  std::vector<double> a(m_.size());
  for (std::size_t i = 0; i < rows_; i++) {
    std::size_t diagIndex = GetIndex(i, i);
    a[diagIndex] = m_[diagIndex];
    for (std::size_t j = i + 1; j < cols_; j++) {
      std::size_t i1 = GetIndex(i, j);
      std::size_t i2 = GetIndex(j, i);
      double mean = (m_[i1] + m_[i2]) / 2;
      a[i1] = a[i2] = mean;
    }
  }
  return Matrix(rows_, cols_, a);
}

std::size_t Matrix::GetIndex(std::size_t row, std::size_t col) const {
  if (row_based_) return row * cols_ + col;
  else return col * rows_ + row;
}

/* static */
void Matrix::InitPivots(std::size_t n, std::vector<std::size_t>* p_pivot) {
  std::vector<std::size_t>& pivot = *p_pivot;
  pivot.resize(n);
  for (std::size_t i = 0; i < pivot.size(); i++) {
    pivot[i] = i;
  }
}

double Matrix::PartialPivot(std::vector<std::size_t>* p_pivot, std::size_t k,
                            int* p_swap_count) const {
  std::vector<std::size_t>& pivot = *p_pivot;
  int& swap_count = *p_swap_count;
  double maxValue = fabs(at(pivot[k], k));
  std::size_t maxIndex = k;
  for (std::size_t i = k + 1; i < pivot.size(); i++) {
    std::size_t rowIndex = pivot[i];
    double rowValue = fabs(at(rowIndex, k));
    if (rowValue > maxValue) {
      maxValue = rowValue;
      maxIndex = i;
    }
  }
  if (maxIndex != k) {
    std::size_t temp = pivot[maxIndex];
    pivot[maxIndex] = pivot[k];
    pivot[k] = temp;
    swap_count++;
  }
  return maxValue;
}

bool Matrix::IsSymmetric() const {
  if (rows_ != cols_) {
    return false;
  }
  for (std::size_t i = 1; i < rows(); i++) {
    for (std::size_t j = 1; j < i; j++) {
      if (at(i, j) != at(j, i)) {
        return false;
      }
    }
  }
  return true;
}

Matrix Matrix::CholeskyDecomposition() const {
  // returns an upper diagonal matrix
  if (rows_ != cols_) {
    throw std::runtime_error("Matrix must be square.");
  }
  if (!IsSymmetric()) {
    throw std::runtime_error("Matrix must be symmetric.");
  }
  std::size_t n = rows();
  std::vector<double> a(m_);
  for (std::size_t i = 0; i < n; i++) {
    std::size_t ii = GetIndex(i, i);
    for (std::size_t k = 0; k < i; k++) {
      std::size_t ki = GetIndex(k, i);
      a[ii] = a[ii] - a[ki] * a[ki];
    }
    if (a[ii] < 0) {
      throw std::runtime_error("Matrix is not positive definite.");
    }
    a[ii] = sqrt(a[ii]);
    for (std::size_t j = i + 1; j < n; j++) {
      std::size_t ij = GetIndex(i, j);
      for (std::size_t k = 0; k < i; k++) {
        std::size_t ki = GetIndex(k, i);
        std::size_t kj = GetIndex(k, j);
        a[ij] = a[ij] - a[ki] * a[kj];
      }
      if (a[ij] != 0) a[ij] = a[ij] / a[ii];
    }
  }
  // Clear out the lower matrix
  for (std::size_t i = 1; i < n; i++) {
    for (std::size_t j = 0; j < i; j++) {
      std::size_t ij = GetIndex(i, j);
      a[ij] = 0;
    }
  }
  return Matrix(n, n, a);
}

std::ostream& operator<<(std::ostream& os, const Matrix& m) {
  os << m.rows() << "x" << m.cols() << ":{";
  for (std::size_t row = 0; row < m.rows(); row++) {
    if (row > 0) os << ", ";
    os << "{";
    for (std::size_t col = 0; col < m.cols(); col++) {
      if (col > 0) os << ", ";
      os << m.at(row, col);
    }
    os << "}";
  }
  os << "}";
  return os;

}

}  // namespace data
}  // namespace math
}  // namespace cognitoware
