/*
 * Matrix_test.cpp
 *
 *  Copyright (c) 2015, Norman Alan Oursland
 *  All rights reserved.
 */

#include "cognitoware/math/data/Matrix.h"
#include "cognitoware/math/data/MatrixVectorOperators.h"
#include "cognitoware/math/data/Vector.h"
#include "gtest/gtest.h"

#include <vector>

namespace cognitoware {
namespace math {
namespace data {

namespace {

Matrix ToColumnBased(const Matrix& row_major) {
  const std::size_t rows = row_major.rows();
  const std::size_t cols = row_major.cols();
  std::vector<double> col_data(rows * cols);
  for (std::size_t c = 0; c < cols; ++c) {
    for (std::size_t r = 0; r < rows; ++r) {
      col_data[c * rows + r] = row_major.at(r, c);
    }
  }
  return Matrix(rows, cols, col_data, false);
}

}  // namespace

TEST(MatrixTest, multiplyPreservesSummationOrderAcrossLayouts) {
  Vector v({1.0, 0.0, 1.0, 1.0});

  Matrix m1_row(1, 4, {1e16, 1.0, -1e16, 1.0}, true);
  Matrix m1_col = ToColumnBased(m1_row);
  ASSERT_EQ(1.0, (m1_row * v)[0]);
  ASSERT_EQ(1.0, (m1_col * v)[0]);

  Matrix b1_row(4, 1, {1.0, 0.0, 1.0, 1.0}, true);
  Matrix b1_col = ToColumnBased(b1_row);
  ASSERT_EQ(1.0, (m1_row * b1_row).at(0, 0));
  ASSERT_EQ(1.0, (m1_row * b1_col).at(0, 0));
  ASSERT_EQ(1.0, (m1_col * b1_row).at(0, 0));
  ASSERT_EQ(1.0, (m1_col * b1_col).at(0, 0));

  std::vector<double> m5_data;
  for (std::size_t r = 0; r < 5; ++r) {
    double scale = static_cast<double>(r + 1);
    m5_data.push_back(1e16 * scale);
    m5_data.push_back(1.0);
    m5_data.push_back(-1e16 * scale);
    m5_data.push_back(scale);
  }
  Matrix m5_row(5, 4, m5_data, true);
  Matrix m5_col = ToColumnBased(m5_row);
  Vector mv5_row = m5_row * v;
  Vector mv5_col = m5_col * v;
  for (std::size_t r = 0; r < 5; ++r) {
    double expected = static_cast<double>(r + 1);
    ASSERT_EQ(expected, mv5_row[r]);
    ASSERT_EQ(expected, mv5_col[r]);
  }

  std::vector<double> b5_data(4 * 5);
  for (std::size_t c = 0; c < 5; ++c) {
    b5_data[0 * 5 + c] = 1.0;
    b5_data[1 * 5 + c] = 0.0;
    b5_data[2 * 5 + c] = 1.0;
    b5_data[3 * 5 + c] = static_cast<double>(c + 1);
  }
  Matrix b5_row(4, 5, b5_data, true);
  Matrix b5_col = ToColumnBased(b5_row);
  Matrix p_rr = m5_row * b5_row;
  Matrix p_rc = m5_row * b5_col;
  Matrix p_cr = m5_col * b5_row;
  Matrix p_cc = m5_col * b5_col;
  for (std::size_t r = 0; r < 5; ++r) {
    for (std::size_t c = 0; c < 5; ++c) {
      double expected = static_cast<double>((r + 1) * (c + 1));
      ASSERT_EQ(expected, p_rr.at(r, c));
      ASSERT_EQ(expected, p_rc.at(r, c));
      ASSERT_EQ(expected, p_cr.at(r, c));
      ASSERT_EQ(expected, p_cc.at(r, c));
    }
  }
}

TEST(MatrixTest, determinantLU4x4) {
  Matrix m(4, 4, {
    4.0, 1.0, 0.0, 0.0,
    1.0, 4.0, 1.0, 0.0,
    0.0, 1.0, 4.0, 1.0,
    0.0, 0.0, 1.0, 4.0
  }, true);
  ASSERT_NEAR(209.0, m.Determinant(), 1e-12);
}

}  // namespace data
}  // namespace math
}  // namespace cognitoware
