/*
 * MatrixVectorOperators.cpp
 *
 *  Copyright (c) 2015, Norman Alan Oursland
 *  All rights reserved.
 */

#include "cognitoware/math/data/Matrix.h"
#include "cognitoware/math/data/MatrixVectorOperators.h"
#include "cognitoware/math/data/Vector.h"

#include <iostream>
#include <stdexcept>

namespace cognitoware {
namespace math {
namespace data {

Vector operator*(const Matrix& m, const Vector& v) {
  if (m.cols() != v.order()) {
    std::stringstream error_message;
    error_message << "Matrix and Vector sizes not compatible "
                  << "(" << m << " * " << v << ")";
    throw std::runtime_error(error_message.str());
  }
  const std::size_t nrows = m.rows_;
  const std::size_t ncols = m.cols_;
  std::vector<double> result(nrows, 0.0);
  const double* mp = m.m_.data();
  const double* vp = v.a_.data();
  double* rp = result.data();

  if (m.row_based_) {
    for (std::size_t row = 0; row < nrows; ++row) {
      const double* m_row = mp + row * ncols;
      double s0 = 0.0, s1 = 0.0, s2 = 0.0, s3 = 0.0;
      std::size_t col = 0;
      for (; col + 4 <= ncols; col += 4) {
        s0 += m_row[col + 0] * vp[col + 0];
        s1 += m_row[col + 1] * vp[col + 1];
        s2 += m_row[col + 2] * vp[col + 2];
        s3 += m_row[col + 3] * vp[col + 3];
      }
      double value = (s0 + s1) + (s2 + s3);
      for (; col < ncols; ++col) {
        value += m_row[col] * vp[col];
      }
      rp[row] = value;
    }
  } else {
    for (std::size_t col = 0; col < ncols; ++col) {
      const double vc = vp[col];
      const double* m_col = mp + col * nrows;
      for (std::size_t row = 0; row < nrows; ++row) {
        rp[row] += m_col[row] * vc;
      }
    }
  }
  return Vector(std::move(result));
}

Vector operator*(const Vector& v, const Matrix& m) {
  if (v.order() != m.rows()) {
    throw std::runtime_error("Matrix size is not compatible with Vector size.");
  }
  std::vector<double> result(v.order());
  for (std::size_t col = 0; col < m.cols(); col++) {
    for (std::size_t row = 0; row < m.rows(); row++) {
      result[row] += v[row] * m.at(row, col);
    }
  }
  return Vector(result);

}

Matrix operator*(double scalar, const Matrix& m) {
  const std::vector<double>& ma = m.m_;
  std::vector<double> a(ma.size());
  for (std::size_t i = 0; i < a.size(); i++) {
    a[i] = ma[i] * scalar;
  }
  return Matrix(m.rows(), m.cols(), a);

}

double operator*(const Vector& v1, const Vector& v2) {
  return v1.Dot(v2);
}

}  // namespace data
}  // namespace math
}  // namespace cognitoware

