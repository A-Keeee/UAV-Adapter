// Adapted from FAST-LIO2 laserMapping.cpp h_share_model, map_incremental.
// Body-frame input, calibrated extrinsics, PCA planes including planes through
// zero.
#include "core.hpp"
#include <Eigen/Eigenvalues>
#include <ikd-Tree/ikd_Tree.h>
namespace lio {
using Point = pcl::PointXYZ;
using Tree = KD_TREE<Point>;
static Tree tree;
static double voxel;
static Vec center;

static Point xyz(const Vec &p) { return Point(p.x(), p.y(), p.z()); }
void build(const Points &points, double leaf) {
  voxel = leaf;
  center.setZero();
  tree.set_downsample_param(voxel);
  Tree::PointVector batch;
  for (auto &p : points)
    batch.push_back(xyz(p));
  tree.Build(batch);
}
static std::vector<Tree::PointVector> near;
void insert(const Points &points, const State &s) {
  Tree::PointVector batch;
  for (size_t i = 0; i < points.size(); i++) {
    Vec p = s.q * points[i] + s.p;
    Vec c = ((p / voxel).array().floor() + .5) * voxel;
    bool add = true;
    for (auto &n : near[i]) {
      Vec v = n.getVector3fMap().cast<double>();
      if ((v - c).cwiseAbs().maxCoeff() < .5 * voxel &&
          (v - c).squaredNorm() <= (p - c).squaredNorm()) {
        add = false;
        break;
      }
    }
    if (add)
      batch.push_back(xyz(p));
  }
  if (!batch.empty())
    tree.Add_Points(batch, true);
  if ((s.p - center).lpNorm<Eigen::Infinity>() > 10) {
    center = s.p;
    std::vector<BoxPointType> slabs;
    for (int axis = 0; axis < 3; axis++)
      for (int sign : {-1, 1}) {
        BoxPointType box{{-1e5f, -1e5f, -1e5f}, {1e5f, 1e5f, 1e5f}};
        if (sign < 0)
          box.vertex_max[axis] = center[axis] - 45;
        else
          box.vertex_min[axis] = center[axis] + 45;
        slabs.push_back(box);
      }
    tree.Delete_Point_Boxes(slabs);
    Tree::PointVector discarded;
    tree.acquire_removed_points(discarded);
  }
}
Match planes(const Points &points, const State &s, Rows &H,
             Eigen::VectorXd &h) {
  H.setZero(points.size(), 12);
  h.resize(points.size());
  near.resize(points.size());
  std::vector<float> distances;
  Match m;
  const auto R = s.q.toRotationMatrix();
  for (size_t i = 0; i < points.size(); ++i) {
    const Vec &b = points[i];
    Vec p = R * b + s.p;
    auto &nn = near[i];
    tree.Nearest_Search(xyz(p), 5, nn, distances, 1.5);
    if (nn.size() != 5 || distances.back() > 1.5)
      continue;
    Vec mean = Vec::Zero();
    for (auto &q : nn)
      mean += q.getVector3fMap().cast<double>();
    mean /= 5;
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (auto &q : nn) {
      Vec v = q.getVector3fMap().cast<double>() - mean;
      cov.noalias() += v * v.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es;
    es.computeDirect(cov);
    auto eig = es.eigenvalues();
    if (eig[1] < 1.e-5 || eig[0] > .12 * eig[1] || eig[0] > .01)
      continue;
    Vec n = es.eigenvectors().col(0);
    double d = n.dot(p - mean);
    if (std::abs(d) > .12 * std::sqrt(b.norm()))
      continue;
    H.block<1, 6>(m.count, 0) << n.transpose(),
        b.cross(R.transpose() * n).transpose();
    h[m.count++] = -d;
    m.mean += std::abs(d);
  }
  H.conservativeResize(m.count, 12);
  h.conservativeResize(m.count);
  if (m.count) {
    m.mean /= m.count;
    Eigen::Matrix3d information =
        H.leftCols<3>().transpose() * H.leftCols<3>() / m.count;
    m.observable = Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(information)
                       .eigenvalues()[0];
  }
  return m;
}
} // namespace lio
