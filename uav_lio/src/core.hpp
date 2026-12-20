#pragma once
#include <Eigen/Geometry>
#include <vector>
namespace lio {
using Vec = Eigen::Vector3d;
using Points = std::vector<Vec>;
using Rows = Eigen::MatrixXd;
struct State {
  Vec p, v;
  Eigen::Quaterniond q;
  Eigen::Matrix<double, 6, 6> covariance;
};
struct Match {
  int count = 0;
  double mean = 0;
  double observable = 0;
};
void initialize(Vec acc, Vec gyro);
void predict(double dt, Vec acc, Vec gyro);
State state();
bool correct(const Points &points);
void build(const Points &points, double leaf);
void insert(const Points &points, const State &s);
Match planes(const Points &points, const State &s, Rows &H, Eigen::VectorXd &h);
extern Match match;
} // namespace lio
