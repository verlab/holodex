#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>

namespace pointcloud_odometry {

// Amostra de velocidade angular Z da IMU ja rotacionada para o referencial base_link.
struct ImuSample {
    double timestamp{0.0};
    double wz_base{0.0};  // rad/s em torno de +Z do base_link
};

// Ancora de dead-reckoning: par de poses (ICP, referencia) no ultimo frame BOM.
// A referencia e uma odometria independente do ICP (rodas ou EKF), em qualquer referencial odom proprio.
struct DeadReckoningAnchor {
    bool active{false};
    bool has_ref{false};
    double stamp{0.0};
    Eigen::Isometry3d icp_pose{Eigen::Isometry3d::Identity()};
    Eigen::Isometry3d ref_pose{Eigen::Isometry3d::Identity()};
};

// Propaga a pose do ICP desde a ancora usando o incremento (no corpo) da referencia:
//   T_icp_agora = T_icp_ancora * (T_ref_ancora^-1 * T_ref_agora)
inline Eigen::Isometry3d propagateFromAnchor(const DeadReckoningAnchor& a, const Eigen::Isometry3d& ref_now) {
    return a.icp_pose * (a.ref_pose.inverse() * ref_now);
}

inline double rotationAngle(const Eigen::Isometry3d& from, const Eigen::Isometry3d& to) {
    return std::abs(Eigen::AngleAxisd(from.linear().transpose() * to.linear()).angle());
}

// Projeta uma pose 3D para o plano horizontal SE(2): z = 0, roll = 0, pitch = 0, preservando (x, y, yaw).
inline Eigen::Isometry3d projectToSE2(const Eigen::Isometry3d& T) {
    const Eigen::Matrix3d& R = T.linear();
    const double yaw = std::atan2(R(1, 0), R(0, 0));
    Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
    out.translation() = Eigen::Vector3d(T.translation().x(), T.translation().y(), 0.0);
    out.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return out;
}

// Velocidade linear e angular no referencial do corpo (child_frame_id = base_link) entre dois frames aceitos.
// dt_good deve ser o intervalo desde o ultimo frame ACEITO (limitado a >= 1e-3 s), evitando picos apos rejeicoes.
struct BodyTwist {
    Eigen::Vector3d linear{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular{Eigen::Vector3d::Zero()};
};

inline BodyTwist computeBodyTwist(const Eigen::Isometry3d& prev_pose,
                                  const Eigen::Isometry3d& curr_pose,
                                  double dt_good) {
    const double safe_dt = std::max(dt_good, 1e-3);
    BodyTwist tw;
    tw.linear = curr_pose.linear().transpose() *
                ((curr_pose.translation() - prev_pose.translation()) / safe_dt);
    const Eigen::AngleAxisd delta_rot(prev_pose.linear().transpose() * curr_pose.linear());
    tw.angular = delta_rot.axis() * (delta_rot.angle() / safe_dt);
    return tw;
}

// Integra a taxa angular wz (em base_link) pelo metodo dos trapezios no intervalo [t_from, t_to].
// Retorna false se o buffer nao cobrir o intervalo dentro de max_gap ou houver lacuna > max_gap.
inline bool integrateImuYawDelta(const std::deque<ImuSample>& buf,
                                 double t_from,
                                 double t_to,
                                 double& delta_yaw,
                                 double max_gap = 0.10) {
    if (buf.empty()) return false;
    if (std::abs(t_to - t_from) < 1e-9) {
        delta_yaw = 0.0;
        return true;
    }
    if (t_to < t_from) return false;
    if (buf.front().timestamp > t_from + max_gap || buf.back().timestamp < t_to - max_gap) {
        return false;
    }

    auto sampleAt = [&](double t) -> double {
        if (t <= buf.front().timestamp) return buf.front().wz_base;
        if (t >= buf.back().timestamp) return buf.back().wz_base;
        auto it = std::lower_bound(
            buf.begin(), buf.end(), t,
            [](const ImuSample& s, double val) { return s.timestamp < val; });
        if (it == buf.begin()) return it->wz_base;
        const auto prev = std::prev(it);
        const double span = it->timestamp - prev->timestamp;
        if (span <= 1e-12) return it->wz_base;
        const double alpha = (t - prev->timestamp) / span;
        return prev->wz_base + alpha * (it->wz_base - prev->wz_base);
    };

    double sum = 0.0;
    double prev_t = t_from;
    double prev_w = sampleAt(t_from);

    auto it = std::upper_bound(
        buf.begin(), buf.end(), t_from,
        [](double val, const ImuSample& s) { return val < s.timestamp; });

    for (; it != buf.end() && it->timestamp < t_to; ++it) {
        const double dt_seg = it->timestamp - prev_t;
        if (dt_seg <= 0.0) continue;
        if (dt_seg > max_gap) return false;
        sum += 0.5 * (prev_w + it->wz_base) * dt_seg;
        prev_t = it->timestamp;
        prev_w = it->wz_base;
    }

    const double tail_dt = t_to - prev_t;
    if (tail_dt > max_gap) return false;
    const double end_w = sampleAt(t_to);
    sum += 0.5 * (prev_w + end_w) * tail_dt;

    if (!std::isfinite(sum)) return false;
    delta_yaw = sum;
    return true;
}

// Combina a translacao relativa das rodas (no corpo) com a variacao de yaw medida pela IMU (em base_link).
inline Eigen::Isometry3d composeWheelImuDelta(const Eigen::Isometry3d& delta_wheel,
                                              double imu_delta_yaw) {
    Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
    delta.translation() = delta_wheel.translation();
    delta.linear() = Eigen::AngleAxisd(imu_delta_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return delta;
}

// Fator de inflacao de covariancia por degenerescencia horizontal (parede unica, corredor liso, chao vazio).
// Mede o menor autovalor do bloco (x, y) da Hessiana GICP por inlier.
// Ordem do small_gicp: [rx(0), ry(1), rz(2), tx(3), ty(4), tz(5)].
inline double horizontalDegeneracyScale(const Eigen::Matrix<double, 6, 6>& H,
                                        size_t num_inliers,
                                        double min_degen_score = 2.0,
                                        double max_inflation = 100.0) {
    if (!H.allFinite() || num_inliers == 0) return max_inflation;
    if (min_degen_score <= 0.0) return 1.0;
    const Eigen::Matrix2d H_xy = 0.5 * (H.block<2, 2>(3, 3) + H.block<2, 2>(3, 3).transpose());
    const double tr = H_xy(0, 0) + H_xy(1, 1);
    const double diff = H_xy(0, 0) - H_xy(1, 1);
    const double disc = std::sqrt(diff * diff + 4.0 * H_xy(0, 1) * H_xy(1, 0));
    const double lambda_min_xy = 0.5 * (tr - disc);
    const double score = lambda_min_xy / static_cast<double>(num_inliers);
    if (score >= min_degen_score) return 1.0;
    if (score <= 1e-6) return max_inflation;
    const double ratio = min_degen_score / score;
    return std::min(ratio * ratio, max_inflation);
}

// Porta adaptativa: aceita o resultado do ICP se o desvio em relacao a predicao for compativel com a
// incerteza da predicao, que cresce com o deslocamento previsto (deslizamento das rodas Mecanum).
//   max_desvio = base + slip_ratio * deslocamento_previsto
struct GateParams {
    double base_trans{0.08};          // m
    double base_rot_rad{5.0 * M_PI / 180.0};
    double lost_trans{0.30};          // m   (base usada durante dead-reckoning / LOST)
    double lost_rot_rad{25.0 * M_PI / 180.0};
    double slip_ratio{0.5};           // fracao do deslocamento previsto tolerada como erro
};

inline bool withinGate(const Eigen::Isometry3d& prediction, const Eigen::Isometry3d& result,
                       double predicted_trans, double predicted_rot, bool dead_reckoning,
                       const GateParams& g) {
    const double dev_t = (result.translation() - prediction.translation()).norm();
    const double dev_r = rotationAngle(prediction, result);
    const double max_t = (dead_reckoning ? g.lost_trans : g.base_trans) + g.slip_ratio * predicted_trans;
    const double max_r = (dead_reckoning ? g.lost_rot_rad : g.base_rot_rad) + g.slip_ratio * predicted_rot;
    return dev_t <= max_t && dev_r <= max_r;
}

} // namespace pointcloud_odometry
