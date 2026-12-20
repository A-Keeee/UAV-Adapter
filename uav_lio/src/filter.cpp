// FAST-LIO2 (hku-mars/FAST_LIO) filter adapter for instantaneous simulated
// scans. Positions are IMU/body origins. Fixed extrinsics are applied before
// matching.
#include "core.hpp"
#include <chrono>
#include <cmath>
// The upstream filter only uses the OpenMP timer for diagnostics.
static double omp_get_wtime() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
using namespace std;
using namespace Eigen;
#include <use-ikfom.hpp>

namespace lio {
using Filter = esekfom::esekf<state_ikfom, 12, input_ikfom>;
static Filter kf;
static auto noise = process_noise_cov();
static const Points *scan;
Match match;

static void h_share_model(state_ikfom &x,
                          esekfom::dyn_share_datastruct<double> &data) {
  match =
      planes(*scan, {x.pos, x.vel, Quaterniond(x.rot), {}}, data.h_x, data.h);
  data.valid =
      match.count >= 30 && match.mean < .09 && std::isfinite(match.observable);
}
void initialize(Vec acc, Vec gyro) {
  double limit[23];
  std::fill_n(limit, 23, 0.0002);
  kf.init_dyn_share(get_f, df_dx, df_dw, h_share_model, 3, limit);
  state_ikfom x;
  x.grav = S2(Vec(0, 0, -9.809));
  x.rot = SO3(Quaterniond::FromTwoVectors(acc, Vec::UnitZ()));
  x.bg = gyro;
  x.ba = acc.normalized() * (acc.norm() - 9.809);
  kf.change_x(x);
  Filter::cov P = Filter::cov::Identity() * 1.e-4;
  P.block<6, 6>(6, 6) *= 1.e-6;
  P.block<3, 3>(15, 15) *= .001;
  P.block<2, 2>(21, 21) *= .001;
  kf.change_P(P);
  // X500 simulated IMU plus integration margin. A genuine plane still
  // constrains its normal and attitude. Keep propagated uncertainty in the null
  // space.
  noise.diagonal() << 4e-6, 4e-6, 4e-6, .001, .001, .001, 1.e-10, 1.e-10,
      1.e-10, 1.e-8, 1.e-8, 1.e-8;
}
void predict(double dt, Vec acc, Vec gyro) {
  input_ikfom u;
  u.acc = acc;
  u.gyro = gyro;
  kf.predict(dt, noise, u);
}
State state() {
  const auto &x = kf.get_x();
  return {x.pos, x.vel, Quaterniond(x.rot), kf.get_P().topLeftCorner<6, 6>()};
}
bool correct(const Points &points) {
  auto x = kf.get_x();
  auto P = kf.get_P();
  scan = &points;
  double elapsed = 0;
  kf.update_iterated_dyn_share_modified(.0025, elapsed);
  scan = nullptr;
  auto updated = state();
  if (match.count < 30 || match.mean >= .09 ||
      !std::isfinite(match.observable) || !updated.p.allFinite() ||
      !updated.v.allFinite() || !updated.covariance.allFinite() ||
      !updated.q.coeffs().allFinite() || (updated.p - x.pos).norm() > .25 ||
      updated.q.angularDistance(Quaterniond(x.rot)) > .12) {
    kf.change_x(x);
    kf.change_P(P);
    return false;
  }
  return true;
}
} // namespace lio
