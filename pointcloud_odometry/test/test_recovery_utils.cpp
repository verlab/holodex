// Teste standalone (sem gtest): g++ -std=c++17 -I include -I /usr/include/eigen3 test/test_recovery_utils.cpp
#include <cstdio>
#include "pointcloud_odometry/recovery_utils.hpp"

using namespace pointcloud_odometry;
static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FALHOU: %s (linha %d)\n", #c, __LINE__); ++fails; } } while (0)

static Eigen::Isometry3d pose(double x, double y, double yaw) {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translate(Eigen::Vector3d(x, y, 0));
    T.rotate(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
    return T;
}

int main() {
    // Referencia (rodas/EKF) esta num referencial diferente do ICP (origem e yaw distintos).
    DeadReckoningAnchor a;
    a.active = true;
    a.icp_pose = pose(2.0, 1.0, 0.5);
    a.ref_pose = pose(10.0, -3.0, -1.0);

    // Robo anda 1 m para frente (corpo) e gira 0.3 rad na referencia.
    Eigen::Isometry3d ref_now = a.ref_pose * pose(1.0, 0.0, 0.0) * pose(0.0, 0.0, 0.3);
    Eigen::Isometry3d g = propagateFromAnchor(a, ref_now);
    Eigen::Isometry3d expected = a.icp_pose * pose(1.0, 0.0, 0.0) * pose(0.0, 0.0, 0.3);
    CHECK((g.matrix() - expected.matrix()).norm() < 1e-9);

    // Sem movimento: a propagacao devolve a pose ancorada.
    CHECK((propagateFromAnchor(a, a.ref_pose).matrix() - a.icp_pose.matrix()).norm() < 1e-9);

    // Strafe lateral puro (holonomico) e preservado no corpo.
    Eigen::Isometry3d g2 = propagateFromAnchor(a, a.ref_pose * pose(0.0, 0.5, 0.0));
    CHECK(((a.icp_pose.inverse() * g2).translation() - Eigen::Vector3d(0, 0.5, 0)).norm() < 1e-9);

    GateParams gp;
    // Normal, quase parado: desvio de 3 cm aceito, 20 cm rejeitado.
    CHECK(withinGate(pose(0, 0, 0), pose(0.03, 0, 0), 0.0, 0.0, false, gp));
    CHECK(!withinGate(pose(0, 0, 0), pose(0.20, 0, 0), 0.0, 0.0, false, gp));
    // Mesmo desvio de 20 cm e aceito se o robo previu andar 0.3 m (tolerancia cresce com o deslocamento).
    CHECK(withinGate(pose(0.3, 0, 0), pose(0.5, 0, 0), 0.3, 0.0, false, gp));
    // Rotacao: 10 graus rejeitado no normal, aceito em dead-reckoning.
    CHECK(!withinGate(pose(0, 0, 0), pose(0, 0, 10 * M_PI / 180), 0.0, 0.0, false, gp));
    CHECK(withinGate(pose(0, 0, 0), pose(0, 0, 10 * M_PI / 180), 0.0, 0.0, true, gp));
    // Dead-reckoning nao aceita saltos absurdos (1 m).
    CHECK(!withinGate(pose(0, 0, 0), pose(1.0, 0, 0), 0.0, 0.0, true, gp));

    // --- projectToSE2 ---
    {
        Eigen::Isometry3d T3d = Eigen::Isometry3d::Identity();
        T3d.translation() = Eigen::Vector3d(1.5, -2.25, 0.42);
        const double yaw_true = -2.3;
        T3d.linear() = (Eigen::AngleAxisd(yaw_true, Eigen::Vector3d::UnitZ()) *
                        Eigen::AngleAxisd(0.12, Eigen::Vector3d::UnitY()) *
                        Eigen::AngleAxisd(-0.08, Eigen::Vector3d::UnitX())).toRotationMatrix();
        const Eigen::Isometry3d T2d = projectToSE2(T3d);
        CHECK(std::abs(T2d.translation().x() - 1.5) < 1e-9);
        CHECK(std::abs(T2d.translation().y() - (-2.25)) < 1e-9);
        CHECK(std::abs(T2d.translation().z()) < 1e-12);
        const double yaw_out = std::atan2(T2d.linear()(1, 0), T2d.linear()(0, 0));
        CHECK(std::abs(yaw_out - yaw_true) < 1e-9);
        // Roll e pitch zerados: eixo Z da rotacao e exatamente (0, 0, 1).
        CHECK((T2d.linear().col(2) - Eigen::Vector3d::UnitZ()).norm() < 1e-12);
        CHECK(std::abs(T2d.linear()(2, 0)) < 1e-12 && std::abs(T2d.linear()(2, 1)) < 1e-12);
    }

    // --- computeBodyTwist (frame base_link + dt_good apos rejeicoes) ---
    {
        // Robo apontando para +Y (yaw = +90 deg) anda 0.20 m em +Y no odom em dt_good = 0.40 s
        // (ex.: 7 frames rejeitados a 20 Hz). Velocidade no corpo deve ser vx = +0.5 m/s, vy = 0.
        const Eigen::Isometry3d p_prev = pose(1.0, 2.0, M_PI / 2.0);
        const Eigen::Isometry3d p_curr = pose(1.0, 2.2, M_PI / 2.0);
        const BodyTwist tw = computeBodyTwist(p_prev, p_curr, 0.40);
        CHECK(std::abs(tw.linear.x() - 0.5) < 1e-9);
        CHECK(std::abs(tw.linear.y()) < 1e-9);
        CHECK(std::abs(tw.linear.z()) < 1e-9);
        CHECK(tw.angular.norm() < 1e-9);

        // Rotacao pura de +0.20 rad em 0.10 s -> wz = +2.0 rad/s.
        const BodyTwist tw_rot = computeBodyTwist(pose(0, 0, 0.3), pose(0, 0, 0.5), 0.10);
        CHECK(std::abs(tw_rot.angular.z() - 2.0) < 1e-9);
        CHECK(std::abs(tw_rot.angular.x()) < 1e-9 && std::abs(tw_rot.angular.y()) < 1e-9);

        // dt_good == 0 nao gera NaN/Inf (clamped a 1e-3 s).
        const BodyTwist tw_zero_dt = computeBodyTwist(p_prev, p_curr, 0.0);
        CHECK(tw_zero_dt.linear.allFinite() && tw_zero_dt.angular.allFinite());
    }

    // --- integrateImuYawDelta + composeWheelImuDelta ---
    {
        // Rampa linear wz(t) = 2*t em [0.0, 0.20]: integral em [0.05, 0.15] = [t^2]_0.05^0.15 = 0.02 rad.
        std::deque<ImuSample> imu_buf;
        for (int k = 0; k <= 20; ++k) {
            const double t = 0.01 * k;
            imu_buf.push_back({t, 2.0 * t});
        }
        double dyaw = 0.0;
        CHECK(integrateImuYawDelta(imu_buf, 0.05, 0.15, dyaw, 0.10));
        CHECK(std::abs(dyaw - 0.02) < 1e-9);

        // Intervalo desalinhado dos timestamps da IMU (interpolacao linear nos extremos).
        CHECK(integrateImuYawDelta(imu_buf, 0.055, 0.145, dyaw, 0.10));
        const double expected_dyaw = 0.145 * 0.145 - 0.055 * 0.055;
        CHECK(std::abs(dyaw - expected_dyaw) < 1e-9);

        // Lacuna maior que max_gap falha.
        std::deque<ImuSample> gappy = {{0.0, 1.0}, {0.25, 1.0}};
        CHECK(!integrateImuYawDelta(gappy, 0.0, 0.25, dyaw, 0.10));

        // Fora de cobertura falha.
        CHECK(!integrateImuYawDelta(imu_buf, 0.50, 0.60, dyaw, 0.10));

        // Composicao rodas (translacao + yaw escorregado) + IMU (yaw real):
        const Eigen::Isometry3d delta_wheel = pose(0.04, -0.02, 0.01);  // rodas subestimaram rotacao
        const double imu_dyaw = 0.15;                                   // IMU mediu 0.15 rad reais
        const Eigen::Isometry3d delta = composeWheelImuDelta(delta_wheel, imu_dyaw);
        CHECK((delta.translation() - Eigen::Vector3d(0.04, -0.02, 0.0)).norm() < 1e-12);
        CHECK(std::abs(std::atan2(delta.linear()(1, 0), delta.linear()(0, 0)) - imu_dyaw) < 1e-12);

        // Propagacao a partir da ancora combinando delta das rodas + yaw da IMU:
        const Eigen::Isometry3d base = pose(1.0, 0.0, M_PI / 2.0);
        const Eigen::Isometry3d g_imu = base * delta;
        const double yaw_g = std::atan2(g_imu.linear()(1, 0), g_imu.linear()(0, 0));
        CHECK(std::abs(yaw_g - (M_PI / 2.0 + imu_dyaw)) < 1e-9);
        CHECK(std::abs(g_imu.translation().x() - (1.0 + 0.02)) < 1e-9);  // -dy rotacionado +90 deg -> +x
        CHECK(std::abs(g_imu.translation().y() - 0.04) < 1e-9);          // +dx rotacionado +90 deg -> +y
    }

    // --- horizontalDegeneracyScale ---
    {
        Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Identity() * 10000.0;
        // Bem condicionado: lambda_min(H_xy) / 1000 = 10.0 >= 2.0 -> fator 1.0
        CHECK(std::abs(horizontalDegeneracyScale(H, 1000, 2.0, 100.0) - 1.0) < 1e-12);

        // Degenerado em X (ex.: parede paralela a X): H_xx = 500 -> score = 0.5 -> (2.0/0.5)^2 = 16.0
        H(3, 3) = 500.0;
        CHECK(std::abs(horizontalDegeneracyScale(H, 1000, 2.0, 100.0) - 16.0) < 1e-9);

        // Totalmente degenerado: teto max_inflation = 100.0
        H(3, 3) = 0.0;
        CHECK(std::abs(horizontalDegeneracyScale(H, 1000, 2.0, 100.0) - 100.0) < 1e-9);
    }

    std::printf(fails ? "%d falha(s)\n" : "OK: todos os testes passaram\n", fails);
    return fails ? 1 : 0;
}
