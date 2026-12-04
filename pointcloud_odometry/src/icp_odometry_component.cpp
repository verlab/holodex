#include "pointcloud_odometry/icp_odometry_component.hpp"
#include <rclcpp_components/register_node_macro.hpp>
#include <small_gicp/ros/ros2.hpp>
#include <small_gicp/util/normal_estimation_omp.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/util/fast_floor.hpp>
#include <small_gicp/util/downsampling_omp.hpp>
#include <small_gicp/factors/gicp_factor.hpp>
#include <small_gicp/registration/reduction_omp.hpp>
#include <small_gicp/registration/registration.hpp>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <fstream>
#include <iomanip>
#include <chrono>
#include <algorithm>
#include <cmath>

namespace pointcloud_odometry {

IcpOdometryComponent::IcpOdometryComponent(const rclcpp::NodeOptions& options)
    : Node("icp_odometry_component", options) {
    // Parameters declaration
    input_cloud_topic_ = this->declare_parameter<std::string>("input_cloud_topic", "/camera/filtered_points");
    odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/icp/odom");
    initial_guess_topic_ = this->declare_parameter<std::string>("initial_guess_topic", "/odom/wheel");
    odom_frame_id_ = this->declare_parameter<std::string>("odom_frame_id", "odom");
    base_frame_id_ = this->declare_parameter<std::string>("base_frame_id", "base_link");
    publish_tf_ = this->declare_parameter<bool>("publish_tf", false); // RIGIDLY FALSE by default to avoid collision with robot_localization
    use_tf_extrinsic_ = this->declare_parameter<bool>("use_tf_extrinsic", false);
    use_imu_guess_ = this->declare_parameter<bool>("use_imu_guess", true);
    imu_topic_ = this->declare_parameter<std::string>("imu_topic", "/imu/data");
    planar_constraint_ = this->declare_parameter<bool>("planar_constraint", true);
    // Pisos de variancia (m^2 / rad^2): H^-1 sozinho e otimista; o EKF deve ponderar o ICP de forma realista.
    min_pos_variance_ = this->declare_parameter<double>("min_pos_variance", 1.0e-4);   // 1 cm
    min_rot_variance_ = this->declare_parameter<double>("min_rot_variance", 1.0e-3);   // ~1.8 deg
    // Variancia usada quando a medicao e invalida (frame rejeitado / TRACKING_LOST): faz o EKF ignora-la.
    lost_variance_ = this->declare_parameter<double>("lost_variance", 1.0e3);
    degen_threshold_ = this->declare_parameter<double>("degen_threshold", 2.0);
    // Recuperacao de rastreio (dead-reckoning durante frames rejeitados / LOST)
    // O EKF so e usado como referencia enquanto o ICP esta rejeitado (peso ~0 no EKF), sem realimentacao.
    // Mantenha false enquanto a IMU nao estiver validada: o EKF herdaria o erro do giroscopio.
    use_ekf_for_recovery_ = this->declare_parameter<bool>("use_ekf_for_recovery", false);
    recovery_ref_topic_ = this->declare_parameter<std::string>("recovery_ref_topic", "/odometry/filtered");
    gate_.base_trans = this->declare_parameter<double>("gate_base_trans", 0.08);
    gate_.base_rot_rad = this->declare_parameter<double>("gate_base_rot_deg", 5.0) * M_PI / 180.0;
    gate_.lost_trans = this->declare_parameter<double>("gate_lost_trans", 0.30);
    gate_.lost_rot_rad = this->declare_parameter<double>("gate_lost_rot_deg", 25.0) * M_PI / 180.0;
    gate_.slip_ratio = this->declare_parameter<double>("gate_slip_ratio", 0.5);
    voxel_resolution_ = this->declare_parameter<double>("voxel_resolution", 0.15); // 15 cm otimizado para ruído de profundidade RGB-D indoor
    keyframe_delta_trans_ = this->declare_parameter<double>("keyframe_delta_trans", 0.15); // 15 cm
    keyframe_delta_rot_rad_ = this->declare_parameter<double>("keyframe_delta_rot_deg", 5.0) * M_PI / 180.0; // 5 degrees
    num_threads_ = this->declare_parameter<int>("num_threads", 4);
    max_iterations_ = this->declare_parameter<int>("max_iterations", 30);
    max_corr_dist_ = this->declare_parameter<double>("max_corr_dist", 0.30);
    translation_eps_ = this->declare_parameter<double>("translation_eps", 0.005); // 5 mm
    rotation_eps_rad_ = this->declare_parameter<double>("rotation_eps_deg", 0.5) * M_PI / 180.0; // 0.5 deg
    default_map_path_ = this->declare_parameter<std::string>("default_map_path", "/home/orangepi/submap_cloud.ply");
    save_on_shutdown_ = this->declare_parameter<bool>("save_on_shutdown", false);
    publish_submap_cloud_ = this->declare_parameter<bool>("publish_submap_cloud", true);
    submap_cloud_topic_ = this->declare_parameter<std::string>("submap_cloud_topic", "/icp/submap_cloud");
    submap_publish_interval_sec_ = this->declare_parameter<double>("submap_publish_interval_sec", 1.0);

    // TF Broadcaster & Listener (inicializado antes das subscriptions para evitar corrida em container_mt)
    if (publish_tf_) {
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        RCLCPP_WARN(this->get_logger(), "ATENCAO: publish_tf está ATIVADO. Certifique-se de que nao haja conflito com o robot_localization!");
    } else {
        RCLCPP_INFO(this->get_logger(), "TF Publishing DESATIVADO (Seguro: evita colisão destrutiva com EKF das rodas Mecanum).");
    }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Communication setup
    rclcpp::SensorDataQoS sensor_qos;
    pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
    pub_telemetry_ = this->create_publisher<std_msgs::msg::String>("/icp/telemetry", 10);
    if (publish_submap_cloud_) {
        pub_submap_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(submap_cloud_topic_, 10);
    }

    sub_cloud_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        input_cloud_topic_, sensor_qos,
        std::bind(&IcpOdometryComponent::cloudCallback, this, std::placeholders::_1));

    sub_initial_guess_ = this->create_subscription<nav_msgs::msg::Odometry>(
        initial_guess_topic_, 10,
        std::bind(&IcpOdometryComponent::initialGuessCallback, this, std::placeholders::_1));

    if (use_imu_guess_) {
        sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
            imu_topic_, sensor_qos,
            std::bind(&IcpOdometryComponent::imuCallback, this, std::placeholders::_1));
    }

    if (use_ekf_for_recovery_) {
        sub_recovery_ref_ = this->create_subscription<nav_msgs::msg::Odometry>(
            recovery_ref_topic_, 10,
            std::bind(&IcpOdometryComponent::recoveryRefCallback, this, std::placeholders::_1));
    }

    // Services to export pointcloud map for scientific paper figures
    srv_save_map_ = this->create_service<std_srvs::srv::Trigger>(
        "/icp/save_map",
        std::bind(&IcpOdometryComponent::handleSaveMap, this, std::placeholders::_1, std::placeholders::_2));

    srv_save_submap_ = this->create_service<std_srvs::srv::Trigger>(
        "/icp/save_submap",
        std::bind(&IcpOdometryComponent::handleSaveMap, this, std::placeholders::_1, std::placeholders::_2));

    srv_save_map_alias_ = this->create_service<std_srvs::srv::Trigger>(
        "/save_pointcloud_map",
        std::bind(&IcpOdometryComponent::handleSaveMap, this, std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(this->get_logger(),
        "IcpOdometryComponent inicializado: in=%s, out=%s, guess=%s, imu=%s(%s), planar=%s, submap_res=%.2fm, kf=(%.2fm, %.1f deg), eps=(%.1fmm, %.2f deg)",
        input_cloud_topic_.c_str(), odom_topic_.c_str(), initial_guess_topic_.c_str(),
        imu_topic_.c_str(), use_imu_guess_ ? "ON" : "OFF",
        planar_constraint_ ? "SE2" : "SE3",
        voxel_resolution_, keyframe_delta_trans_, keyframe_delta_rot_rad_ * 180.0 / M_PI,
        translation_eps_ * 1e3, rotation_eps_rad_ * 180.0 / M_PI);
}

IcpOdometryComponent::~IcpOdometryComponent() {
    if (save_on_shutdown_ && !accumulated_map_points_.empty()) {
        RCLCPP_INFO(this->get_logger(), "Shutdown acionado: salvando submapa consolidado...");
        saveMapToFile(default_map_path_);
    }
}

void IcpOdometryComponent::initialGuessCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    double t = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;

    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(
        msg->pose.pose.position.x,
        msg->pose.pose.position.y,
        msg->pose.pose.position.z);
    pose.linear() = Eigen::Quaterniond(
        msg->pose.pose.orientation.w,
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z).toRotationMatrix();

    initial_guess_buffer_.push_back({t, pose});
    if (initial_guess_buffer_.size() > 500) {
        initial_guess_buffer_.pop_front();
    }
}

void IcpOdometryComponent::imuCallback(const sensor_msgs::msg::Imu::ConstSharedPtr& msg) {
    const Eigen::Vector3d omega_imu(
        msg->angular_velocity.x,
        msg->angular_velocity.y,
        msg->angular_velocity.z);
    if (!omega_imu.allFinite()) return;

    // Velocidade angular de corpo rigido independe da posicao da IMU; basta rotacionar para base_link.
    Eigen::Matrix3d R_base_imu = Eigen::Matrix3d::Identity();
    const std::string& frame_id = msg->header.frame_id;
    if (!frame_id.empty() && frame_id != base_frame_id_) {
        if (imu_tf_cached_ && imu_frame_id_ == frame_id) {
            R_base_imu = R_base_imu_;
        } else if (tf_buffer_) {
            try {
                geometry_msgs::msg::TransformStamped tf_stamped = tf_buffer_->lookupTransform(
                    base_frame_id_, frame_id, tf2::TimePointZero);
                R_base_imu_ = tf2::transformToEigen(tf_stamped.transform).linear();
                imu_frame_id_ = frame_id;
                imu_tf_cached_ = true;
                R_base_imu = R_base_imu_;
            } catch (const tf2::TransformException& ex) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                    "[ICP] TF lookup %s -> %s falhou para IMU (%s). Usando identidade como fallback.",
                    base_frame_id_.c_str(), frame_id.c_str(), ex.what());
            }
        }
    }

    const Eigen::Vector3d omega_base = R_base_imu * omega_imu;
    const double t = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;

    std::lock_guard<std::mutex> lock(odom_mutex_);
    if (!imu_buffer_.empty() && t <= imu_buffer_.back().timestamp) {
        return;
    }
    imu_buffer_.push_back({t, omega_base.z()});
    if (imu_buffer_.size() > 2000) {
        imu_buffer_.pop_front();
    }
}

void IcpOdometryComponent::recoveryRefCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
    pose.linear() = Eigen::Quaterniond(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                                       msg->pose.pose.orientation.y, msg->pose.pose.orientation.z)
                        .normalized().toRotationMatrix();
    recovery_ref_buffer_.push_back({msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9, pose});
    if (recovery_ref_buffer_.size() > 500) recovery_ref_buffer_.pop_front();
}

namespace {
// Amostra mais proxima de t; defasagem maxima de 100 ms em relacao ao carimbo da camera.
const OdomSample* findClosestSample(const std::deque<OdomSample>& buf, double t) {
    const OdomSample* best = nullptr;
    double min_diff = std::numeric_limits<double>::max();
    for (const auto& sample : buf) {
        const double diff = std::abs(sample.timestamp - t);
        if (diff < min_diff) { min_diff = diff; best = &sample; }
    }
    return (min_diff <= 0.10) ? best : nullptr;
}
}  // namespace

bool IcpOdometryComponent::lookupRecoveryRef(double t, Eigen::Isometry3d& pose) {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    const auto& buf = (use_ekf_for_recovery_ && !recovery_ref_buffer_.empty()) ? recovery_ref_buffer_
                                                                              : initial_guess_buffer_;
    const OdomSample* s = findClosestSample(buf, t);
    if (!s || !s->pose.matrix().allFinite()) return false;
    pose = s->pose;
    return true;
}

bool IcpOdometryComponent::lookupImuYawDelta(double t_from, double t_to, double& delta_yaw) {
    if (!use_imu_guess_) return false;
    std::lock_guard<std::mutex> lock(odom_mutex_);
    return integrateImuYawDelta(imu_buffer_, t_from, t_to, delta_yaw, 0.10);
}

IcpOdometryComponent::GuessInfo IcpOdometryComponent::computeInitialGuess(double current_stamp,
                                                                          Eigen::Isometry3d& guess_pose) {
    GuessInfo info;

    // A) Dead-reckoning: ha uma ancora (frames rejeitados / LOST). Propaga a pose do ICP desde o ultimo
    //    frame bom com o incremento TOTAL da referencia (translacao das rodas + yaw da IMU se disponivel).
    if (dr_anchor_.active) {
        Eigen::Isometry3d ref_now;
        const bool has_ref = dr_anchor_.has_ref && lookupRecoveryRef(current_stamp, ref_now);
        double imu_dyaw = 0.0;
        const bool has_imu = use_imu_guess_ && dr_anchor_.stamp > 0.0 &&
                             lookupImuYawDelta(dr_anchor_.stamp, current_stamp, imu_dyaw);

        if (has_ref || has_imu) {
            Eigen::Isometry3d g = dr_anchor_.icp_pose;
            if (has_ref && has_imu) {
                const Eigen::Isometry3d delta_ref = dr_anchor_.ref_pose.inverse() * ref_now;
                g = dr_anchor_.icp_pose * composeWheelImuDelta(delta_ref, imu_dyaw);
            } else if (has_ref) {
                g = propagateFromAnchor(dr_anchor_, ref_now);
            } else {
                g = dr_anchor_.icp_pose * composeWheelImuDelta(Eigen::Isometry3d::Identity(), imu_dyaw);
            }
            if (g.matrix().allFinite()) {
                if (planar_constraint_) {
                    g = projectToSE2(g);
                }
                guess_pose = g;
                info.available = true;
                info.dead_reckoning = true;
                info.pred_trans = (g.translation() - dr_anchor_.icp_pose.translation()).norm();
                info.pred_rot = rotationAngle(dr_anchor_.icp_pose, g);
                return info;
            }
        }
        guess_pose = planar_constraint_ ? projectToSE2(current_pose_) : current_pose_;
        return info;  // sem referencia utilizavel agora
    }

    // B) Normal: incremento relativo entre o frame anterior e o atual (translacao das rodas + yaw da IMU).
    if (last_cloud_stamp_ > 0.0) {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        bool wheel_ok = false;
        Eigen::Isometry3d delta_wheel = Eigen::Isometry3d::Identity();
        if (initial_guess_buffer_.size() >= 2) {
            const OdomSample* s_prev = findClosestSample(initial_guess_buffer_, last_cloud_stamp_);
            const OdomSample* s_curr = findClosestSample(initial_guess_buffer_, current_stamp);
            if (s_prev && s_curr) {
                delta_wheel = s_prev->pose.inverse() * s_curr->pose;
                const double step_wheel_trans = delta_wheel.translation().norm();
                // Validar consistencia do incremento das rodas (< 0.10m em ~33-50ms)
                if (step_wheel_trans < 0.10 && delta_wheel.matrix().allFinite()) {
                    wheel_ok = true;
                }
            }
        }

        double imu_dyaw = 0.0;
        const bool imu_ok = use_imu_guess_ &&
                            integrateImuYawDelta(imu_buffer_, last_cloud_stamp_, current_stamp, imu_dyaw, 0.10) &&
                            std::abs(imu_dyaw) < 1.0;

        if (wheel_ok || imu_ok) {
            Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
            if (wheel_ok && imu_ok) {
                delta = composeWheelImuDelta(delta_wheel, imu_dyaw);
            } else if (wheel_ok) {
                delta = delta_wheel;
            } else {
                delta = composeWheelImuDelta(Eigen::Isometry3d::Identity(), imu_dyaw);
            }
            guess_pose = current_pose_ * delta;
            if (planar_constraint_) {
                guess_pose = projectToSE2(guess_pose);
            }
            info.available = true;
            info.pred_trans = delta.translation().norm();
            info.pred_rot = std::abs(Eigen::AngleAxisd(delta.linear()).angle());
            return info;
        }
    }

    // Sem odometria utilizavel: identidade como incremento (guess = current_pose_).
    guess_pose = planar_constraint_ ? projectToSE2(current_pose_) : current_pose_;
    return info;
}

void IcpOdometryComponent::cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) {
    auto t0 = std::chrono::high_resolution_clock::now();
    double current_stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;

    // 1. Converter PointCloud2 para small_gicp::PointCloud
    small_gicp::PointCloud::Ptr source_cloud = small_gicp::from_ros_msg(*msg);
    if (!source_cloud || source_cloud->empty() || source_cloud->size() < 40) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
            "[ICP] Nuvem de pontos recebida possui dados insuficientes (%zu pts). Ignorando.",
            source_cloud ? source_cloud->size() : 0);
        return;
    }

    // 2. Transformar nuvem para base_frame_id se extrínseca estiver ativa
    if (use_tf_extrinsic_) {
        try {
            // A extrinseca e rigida, mas o driver da Astra publica camera_link -> optical como TF dinamico a 10 Hz:
            // pedir no stamp da nuvem extrapolava para o futuro e descartava frames. Usa o ultimo TF e guarda em cache.
            if (cam_frame_id_ != msg->header.frame_id) {
                geometry_msgs::msg::TransformStamped tf_stamped = tf_buffer_->lookupTransform(
                    base_frame_id_, msg->header.frame_id, tf2::TimePointZero);
                T_base_cam_ = tf2::transformToEigen(tf_stamped.transform);
                cam_frame_id_ = msg->header.frame_id;
            }
            for (size_t i = 0; i < source_cloud->size(); ++i) {
                source_cloud->points[i] = T_base_cam_ * source_cloud->points[i];
            }
        } catch (const tf2::TransformException& ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                "[ICP] TF lookup %s -> %s falhou: %s. Ignorando frame para nao misturar frames no submapa.",
                base_frame_id_.c_str(), msg->header.frame_id.c_str(), ex.what());
            return;
        }
    }

    // 3. Estimar normais e covariâncias (OpenMP multithreaded)
    int k_neighbors = std::min(20, static_cast<int>(source_cloud->size()) - 1);
    small_gicp::estimate_normals_covariances_omp(*source_cloud, k_neighbors, num_threads_);

    // 4. Inicialização do Primeiro Frame
    if (is_first_frame_) {
        // Calcular bounding box apenas no primeiro frame para diagnóstico
        float min_x = 1e9f, max_x = -1e9f;
        float min_y = 1e9f, max_y = -1e9f;
        float min_z = 1e9f, max_z = -1e9f;
        for (size_t i = 0; i < source_cloud->size(); ++i) {
            const auto& pt = source_cloud->points[i];
            min_x = std::min(min_x, static_cast<float>(pt.x()));
            max_x = std::max(max_x, static_cast<float>(pt.x()));
            min_y = std::min(min_y, static_cast<float>(pt.y()));
            max_y = std::max(max_y, static_cast<float>(pt.y()));
            min_z = std::min(min_z, static_cast<float>(pt.z()));
            max_z = std::max(max_z, static_cast<float>(pt.z()));
        }

        submap_voxelmap_ = std::make_shared<small_gicp::GaussianVoxelMap>(voxel_resolution_);
        current_pose_ = Eigen::Isometry3d::Identity();
        last_pose_ = current_pose_;
        last_keyframe_pose_ = current_pose_;

        submap_voxelmap_->insert(*source_cloud, current_pose_);
        keyframe_count_++;

        {
            std::lock_guard<std::mutex> lock(map_export_mutex_);
            for (size_t i = 0; i < source_cloud->size(); ++i) {
                Eigen::Vector4d pt = source_cloud->points[i];
                accumulated_map_points_.emplace_back(pt.x(), pt.y(), pt.z());
            }
        }

        is_first_frame_ = false;
        last_cloud_stamp_ = current_stamp;
        last_good_stamp_ = current_stamp;

        RCLCPP_INFO(this->get_logger(),
            "[ICP First Frame] Inseridos %zu pontos -> Submapa consolidou %zu voxels (resolucao=%.2fm). BBox: X=[%.3f, %.3f] Y=[%.3f, %.3f] Z=[%.3f, %.3f] m",
            source_cloud->size(), submap_voxelmap_->size(), voxel_resolution_, min_x, max_x, min_y, max_y, min_z, max_z);

        publishOdometry(msg->header.stamp, current_pose_, Eigen::Matrix<double, 6, 6>::Identity() * 100.0,
                        Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), true, 1.0, 0.033);

        if (publish_submap_cloud_) {
            publishSubmapCloud(msg->header.stamp);
        }
        return;
    }

    // 5. Calcular Chute Inicial (Initial Guess) via Sensor Fusion (rodas + IMU)
    Eigen::Isometry3d guess_pose = current_pose_;
    const GuessInfo guess = computeInitialGuess(current_stamp, guess_pose);
    if (planar_constraint_) {
        guess_pose = projectToSE2(guess_pose);
    }

    // 6. Alinhamento Frame-to-Submap (VGICP via small_gicp::Registration direto)
    // small_gicp::align(GaussianVoxelMap, ...) ignora setting.max_correspondence_distance; usar Registration direto
    // garante que rejector.max_dist_sq seja realmente aplicado.
    double align_max_corr_dist = max_corr_dist_; // 0.30 m por padrão
    if (tracking_state_ == TrackingState::LOST && relocalize_attempt_counter_ < 5) {
        align_max_corr_dist = 0.50; // Raio expandido para relocalização no submapa
        relocalize_attempt_counter_++;
    }

    size_t submap_voxels_before_align = submap_voxelmap_->size();
    if (submap_voxels_before_align <= 5) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1500,
            "[ICP ALERTA] Submapa com poucos voxels (%zu voxels)! Verifique se a resolucao (%.2fm) nao esta muito larga para o campo de visao.",
            submap_voxels_before_align, voxel_resolution_);
    }

    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP> registration;
    registration.rejector.max_dist_sq = align_max_corr_dist * align_max_corr_dist;
    registration.reduction.num_threads = num_threads_;
    registration.criteria.translation_eps = translation_eps_;
    registration.criteria.rotation_eps = rotation_eps_rad_;
    registration.optimizer.max_iterations = max_iterations_;

    small_gicp::RegistrationResult result = registration.align(*submap_voxelmap_, *source_cloud, *submap_voxelmap_, guess_pose);

    double dt = (last_cloud_stamp_ > 0.0) ? (current_stamp - last_cloud_stamp_) : 0.033;
    if (dt <= 0.0) dt = 0.033;

    Eigen::Vector3d linear_vel = Eigen::Vector3d::Zero();
    Eigen::Vector3d angular_vel = Eigen::Vector3d::Zero();

    // 1. Validar convergência numérica básica do solver
    bool solver_ok = result.converged && result.T_target_source.matrix().allFinite();
    if (planar_constraint_ && result.T_target_source.matrix().allFinite()) {
        result.T_target_source = projectToSE2(result.T_target_source);
    }

    // 2. Validação Cinemática ANTES de atualizar pose ou avaliar Keyframe:
    double step_trans = (result.T_target_source.translation() - current_pose_.translation()).norm();
    Eigen::AngleAxisd step_aa(current_pose_.linear().transpose() * result.T_target_source.linear());
    double step_rot = std::abs(step_aa.angle());

    // Limites cinemáticos físicos para o robô a ~30Hz (dt ~ 33ms):
    // Durante relocalização (LOST), permite raio maior (até 0.30m e 25 deg) para reconectar ao submapa
    double max_allowed_trans = (tracking_state_ == TrackingState::LOST) ? 0.30 : (guess.available ? 0.20 : 0.12);
    double max_allowed_rot = (tracking_state_ == TrackingState::LOST) ? (25.0 * M_PI / 180.0) :
                             (guess.available ? (20.0 * M_PI / 180.0) : (15.0 * M_PI / 180.0));

    // Com predicao disponivel (rodas ou dead-reckoning), a porta e adaptativa: mede o desvio do ICP em
    // relacao a PREDICAO (tolerancia = base + slip_ratio * deslocamento previsto). Isso permite
    // relocalizar apos o robo ter andado/girado durante a perda, e evita falsos LOST em curvas rapidas.
    // Sem predicao, mantem os limites absolutos antigos (relativos a ultima pose).
    bool kinematic_sane = guess.available
        ? withinGate(guess_pose, result.T_target_source, guess.pred_trans, guess.pred_rot,
                     guess.dead_reckoning, gate_)
        : ((step_trans <= max_allowed_trans) && (step_rot <= max_allowed_rot));
    double inlier_ratio = (source_cloud->size() > 0) ? (static_cast<double>(result.num_inliers) / source_cloud->size()) : 0.0;

    // Condição de frame aceitável para tracking
    bool is_good_frame = solver_ok && kinematic_sane && (inlier_ratio >= 0.25);

    // Gerenciamento de estado de Tracking e Relocalização
    if (is_good_frame) {
        lost_frames_counter_ = 0;
        if (tracking_state_ == TrackingState::LOST) {
            RCLCPP_INFO(this->get_logger(),
                "============================================================");
            RCLCPP_INFO(this->get_logger(),
                "[ICP RECOVERY] Relocalizado com sucesso contra o submapa! Inliers=%.0f%% | Submap Voxels=%zu",
                inlier_ratio * 100.0, submap_voxelmap_->size());
            RCLCPP_INFO(this->get_logger(),
                "============================================================");
            tracking_state_ = TrackingState::TRACKING;
            relocalize_attempt_counter_ = 0;
        }
    } else {
        lost_frames_counter_++;
        if (lost_frames_counter_ > 10) {
            if (tracking_state_ != TrackingState::LOST) {
                RCLCPP_WARN(this->get_logger(),
                    "[ICP TRACKING_LOST] Perda de rastreio detectada (>10 frames consecutivos com inliers < 25%%)! Ativando busca com raio expandido (0.50m)...");
                tracking_state_ = TrackingState::LOST;
                relocalize_attempt_counter_ = 0;
            }
        }
    }

    bool valid_convergence = is_good_frame;

    // Calcular dt_good ANTES de atualizar last_good_stamp_, evitando picos de velocidade apos rejeicoes.
    const double dt_good = std::max((last_good_stamp_ > 0.0) ? (current_stamp - last_good_stamp_) : dt, 1e-3);

    // Ancora de dead-reckoning: desligada em frame bom; armada no primeiro frame rejeitado com a ultima
    // pose boa (current_pose_ ainda e a ultima boa) e a referencia no instante daquele frame bom.
    if (is_good_frame) {
        dr_anchor_.active = false;
        last_good_stamp_ = current_stamp;
    } else if (!dr_anchor_.active && last_good_stamp_ > 0.0) {
        Eigen::Isometry3d ref_at_good;
        const bool has_ref = lookupRecoveryRef(last_good_stamp_, ref_at_good);
        if (has_ref || use_imu_guess_) {
            dr_anchor_.icp_pose = current_pose_;
            dr_anchor_.ref_pose = has_ref ? ref_at_good : Eigen::Isometry3d::Identity();
            dr_anchor_.has_ref = has_ref;
            dr_anchor_.stamp = last_good_stamp_;
            dr_anchor_.active = true;
            RCLCPP_INFO(this->get_logger(), "[ICP] Frame rejeitado: dead-reckoning armado (ref=%s, imu=%s).",
                        has_ref ? (use_ekf_for_recovery_ ? "EKF" : "rodas") : "nenhuma",
                        use_imu_guess_ ? "ON" : "OFF");
        }
    }

    if (valid_convergence) {
        last_pose_ = current_pose_;
        current_pose_ = result.T_target_source;

        const BodyTwist tw = computeBodyTwist(last_pose_, current_pose_, dt_good);
        linear_vel = tw.linear;
        angular_vel = tw.angular;
    } else {
        if (!kinematic_sane && solver_ok) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "[ICP WARN] Salto cinematico anomalo descartado! step_d=%.3fm (> %.2fm), step_rot=%.1f deg. Mantendo pose anterior.",
                step_trans, max_allowed_trans, step_rot * 180.0 / M_PI);
        } else {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1500,
                "[ICP WARN] small_gicp nao convergiu confiavelmente! Inliers: %zu (%.0f%%), Submap voxels: %zu%s. Mantendo pose anterior.",
                result.num_inliers, inlier_ratio * 100.0, submap_voxelmap_->size(),
                (tracking_state_ == TrackingState::LOST ? " [STATE: LOST]" : ""));
        }
        // Pose mantida intacta; nenhum ponto espúrio será inserido no submapa
    }

    // 7. Avaliar Critério de Keyframe para Submapa em RAM
    // Condição para adicionar um novo Keyframe ao GaussianVoxelMap:
    // 1) O ICP convergiu e passou na validação cinemática (valid_convergence == true);
    // 2) Inliers mínimos razoáveis para aceitar o frame: inlier_ratio > 0.35 (35%);
    // 3) Deslocamento atingido: delta_d > 0.15m OU delta_theta > 8.0 deg em relação ao último keyframe.
    bool can_be_keyframe = valid_convergence && (inlier_ratio > 0.35);

    if (can_be_keyframe) {
        double delta_dist = (current_pose_.translation() - last_keyframe_pose_.translation()).norm();
        Eigen::AngleAxisd aa(last_keyframe_pose_.linear().transpose() * current_pose_.linear());
        double delta_rot = std::abs(aa.angle());

        if (delta_dist > keyframe_delta_trans_ || delta_rot > keyframe_delta_rot_rad_) {
            submap_voxelmap_->insert(*source_cloud, current_pose_);
            last_keyframe_pose_ = current_pose_;
            keyframe_count_++;

            std::lock_guard<std::mutex> lock(map_export_mutex_);
            for (size_t i = 0; i < source_cloud->size(); ++i) {
                Eigen::Vector4d world_pt = current_pose_ * source_cloud->points[i];
                accumulated_map_points_.emplace_back(world_pt.x(), world_pt.y(), world_pt.z());
            }

            // Otimização SWaP: Mantém a memória de pontos acumulados limitada (< 5 MB RAM)
            // aplicando voxelgrid downsampling in-place a cada 80.000 pontos
            if (accumulated_map_points_.size() > 80000) {
                small_gicp::PointCloud raw_cloud;
                raw_cloud.resize(accumulated_map_points_.size());
                for (size_t i = 0; i < accumulated_map_points_.size(); ++i) {
                    raw_cloud.points[i] = Eigen::Vector4d(accumulated_map_points_[i].x(), accumulated_map_points_[i].y(), accumulated_map_points_[i].z(), 1.0);
                }
                auto ds_cloud = small_gicp::voxelgrid_sampling_omp(raw_cloud, 0.05, num_threads_);
                accumulated_map_points_.clear();
                accumulated_map_points_.reserve(ds_cloud->size());
                for (size_t i = 0; i < ds_cloud->size(); ++i) {
                    accumulated_map_points_.emplace_back(ds_cloud->points[i].x(), ds_cloud->points[i].y(), ds_cloud->points[i].z());
                }
            }

            RCLCPP_INFO(this->get_logger(),
                "[Keyframe #%zu] delta_d=%.3fm, delta_theta=%.1f deg, inliers=%.0f%% -> Submap Voxels=%zu",
                keyframe_count_, delta_dist, delta_rot * 180.0 / M_PI, inlier_ratio * 100.0, submap_voxelmap_->size());

            if (publish_submap_cloud_) {
                rclcpp::Time current_time = msg->header.stamp;
                if ((current_time - last_submap_pub_time_).seconds() >= submap_publish_interval_sec_) {
                    publishSubmapCloud(current_time);
                }
            }
        }
    }

    // 8. Publicar Odometria ROS 2
    // Medicao so e confiavel se o frame foi aceito E o rastreio nao esta perdido. Caso contrario a pose
    // publicada e a ultima conhecida (obsoleta): a covariancia e inflada para o EKF ignora-la.
    const bool measurement_valid = valid_convergence && tracking_state_ != TrackingState::LOST;
    // Escala de residuo: sigma^2 ~ erro_total / (3*inliers - 6) (GICP, 3 graus de liberdade por correspondencia).
    // Nunca abaixo de 1, para nao tornar a covariancia mais otimista que H^-1.
    const double dof = std::max(1.0, 3.0 * static_cast<double>(result.num_inliers) - 6.0);
    const double residual_scale = std::clamp(result.error / dof, 1.0, 100.0);
    const double degen_scale = horizontalDegeneracyScale(result.H, result.num_inliers, degen_threshold_, 100.0);
    publishOdometry(msg->header.stamp, current_pose_, result.H, linear_vel, angular_vel,
                    measurement_valid, residual_scale * degen_scale, dt_good);

    last_cloud_stamp_ = current_stamp;

    auto t1 = std::chrono::high_resolution_clock::now();
    double time_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    double inlier_pct = (source_cloud->size() > 0) ? (100.0 * result.num_inliers / source_cloud->size()) : 0.0;

    // Monitoramento de Throughput Real (mensagens reais processadas por segundo)
    throughput_frame_count_++;
    auto now_tp = std::chrono::steady_clock::now();
    double tp_dt = std::chrono::duration<double>(now_tp - last_throughput_time_).count();
    if (tp_dt >= 1.0) {
        real_throughput_hz_ = throughput_frame_count_ / tp_dt;
        throughput_frame_count_ = 0;
        last_throughput_time_ = now_tp;
    }

    // Calcular Roll, Pitch, Yaw em graus a partir da matriz de rotação
    Eigen::Matrix3d R = current_pose_.linear();
    double roll_deg = std::atan2(R(2, 1), R(2, 2)) * 180.0 / M_PI;
    double pitch_deg = std::asin(std::clamp(-R(2, 0), -1.0, 1.0)) * 180.0 / M_PI;
    double yaw_deg = std::atan2(R(1, 0), R(0, 0)) * 180.0 / M_PI;

    std::string lost_tag = (tracking_state_ == TrackingState::LOST) ? " | [TRACKING_LOST]" : "";

    // Telemetria Completa no Log (exibe Throughput real medido em msg/s e tempo de cálculo ICP)
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 200,
        "[ICP Odometria] Throughput=%.1f msg/s | Pts=%zu | Inliers=%zu (%.0f%%) | ICP=%.1f ms | Pose=[%.2f, %.2f, %.2f] RPY=[%.1f, %.1f, %.1f] deg | Submap Voxels=%zu%s",
        real_throughput_hz_, source_cloud->size(), result.num_inliers, inlier_pct, time_ms,
        current_pose_.translation().x(), current_pose_.translation().y(), current_pose_.translation().z(),
        roll_deg, pitch_deg, yaw_deg, submap_voxelmap_->size(), lost_tag.c_str());

    if (pub_telemetry_) {
        auto t_msg = std_msgs::msg::String();
        t_msg.data = "state:" + std::string(tracking_state_ == TrackingState::LOST ? "TRACKING_LOST" : "TRACKING_OK") +
                     ";inliers:" + std::to_string(result.num_inliers) +
                     ";inlier_pct:" + std::to_string(inlier_pct) +
                     ";points:" + std::to_string(source_cloud->size()) +
                     ";submap_voxels:" + std::to_string(submap_voxelmap_->size()) +
                     ";keyframes:" + std::to_string(keyframe_count_) +
                     ";icp_ms:" + std::to_string(time_ms) +
                     ";throughput_hz:" + std::to_string(real_throughput_hz_);
        pub_telemetry_->publish(t_msg);
    }
}

void IcpOdometryComponent::publishOdometry(const rclcpp::Time& stamp,
                                          const Eigen::Isometry3d& pose,
                                          const Eigen::Matrix<double, 6, 6>& H,
                                          const Eigen::Vector3d& linear_vel,
                                          const Eigen::Vector3d& angular_vel,
                                          bool measurement_valid,
                                          double residual_scale,
                                          double dt) {
    auto odom_msg = std::make_unique<nav_msgs::msg::Odometry>();
    odom_msg->header.stamp = stamp;
    odom_msg->header.frame_id = odom_frame_id_;
    odom_msg->child_frame_id = base_frame_id_;

    odom_msg->pose.pose.position.x = pose.translation().x();
    odom_msg->pose.pose.position.y = pose.translation().y();
    odom_msg->pose.pose.position.z = pose.translation().z();

    Eigen::Quaterniond q(pose.linear());
    odom_msg->pose.pose.orientation.x = q.x();
    odom_msg->pose.pose.orientation.y = q.y();
    odom_msg->pose.pose.orientation.z = q.z();
    odom_msg->pose.pose.orientation.w = q.w();

    odom_msg->twist.twist.linear.x = linear_vel.x();
    odom_msg->twist.twist.linear.y = linear_vel.y();
    odom_msg->twist.twist.linear.z = linear_vel.z();
    odom_msg->twist.twist.angular.x = angular_vel.x();
    odom_msg->twist.twist.angular.y = angular_vel.y();
    odom_msg->twist.twist.angular.z = angular_vel.z();

    odom_msg->pose.covariance.fill(0.0);
    odom_msg->twist.covariance.fill(0.0);

    // Covariancia: pose = sigma^2 * H^-1 (piso de variancia aplicado). Ordem do small_gicp: [rot(0-2), trans(3-5)].
    // Medicao invalida (frame rejeitado / TRACKING_LOST): variancia enorme na diagonal, para o EKF ignorar.
    auto& pc = odom_msg->pose.covariance;
    auto& tc = odom_msg->twist.covariance;
    bool cov_valid = false;
    if (measurement_valid && H.allFinite() && std::abs(H.determinant()) > 1e-6) {
        const Eigen::Matrix<double, 6, 6> cov_gicp = H.inverse() * residual_scale;
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                pc[r * 6 + c] = cov_gicp(3 + r, 3 + c);
                pc[(3 + r) * 6 + (3 + c)] = cov_gicp(r, c);
            }
        }
        for (int i = 0; i < 3; ++i) {
            pc[i * 6 + i] = std::clamp(pc[i * 6 + i], min_pos_variance_, lost_variance_);
            pc[(3 + i) * 6 + (3 + i)] = std::clamp(pc[(3 + i) * 6 + (3 + i)], min_rot_variance_, lost_variance_);
        }
        cov_valid = true;
    }

    if (!cov_valid) {
        pc.fill(0.0);
        const double v = measurement_valid ? std::min(1.0e-2 * std::max(residual_scale, 1.0), lost_variance_)
                                           : lost_variance_;  // fallback conservador se H e singular
        for (int i = 0; i < 6; ++i) pc[i * 6 + i] = v;
    }

    // Twist por diferenca finita: var(v) ~ 2 * var(pos) / dt^2 (inclui o ruido de dois frames consecutivos).
    const double inv_dt2 = 1.0 / std::max(dt * dt, 1e-6);
    for (int i = 0; i < 6; ++i) {
        tc[i * 6 + i] = measurement_valid ? std::min(2.0 * pc[i * 6 + i] * inv_dt2, lost_variance_)
                                          : lost_variance_;
    }

    pub_odom_->publish(std::move(odom_msg));

    if (publish_tf_ && tf_broadcaster_) {
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp = stamp;
        tf_msg.header.frame_id = odom_frame_id_;
        tf_msg.child_frame_id = base_frame_id_;
        tf_msg.transform.translation.x = pose.translation().x();
        tf_msg.transform.translation.y = pose.translation().y();
        tf_msg.transform.translation.z = pose.translation().z();
        tf_msg.transform.rotation.x = q.x();
        tf_msg.transform.rotation.y = q.y();
        tf_msg.transform.rotation.z = q.z();
        tf_msg.transform.rotation.w = q.w();
        tf_broadcaster_->sendTransform(tf_msg);
    }
}

void IcpOdometryComponent::publishSubmapCloud(const rclcpp::Time& stamp) {
    if (!submap_voxelmap_ || submap_voxelmap_->size() == 0 || !pub_submap_cloud_) {
        return;
    }

    auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
    msg->header.stamp = stamp;
    msg->header.frame_id = odom_frame_id_;
    msg->height = 1;
    msg->is_bigendian = false;
    msg->is_dense = true;

    msg->fields.resize(3);
    msg->fields[0].name = "x";
    msg->fields[0].offset = 0;
    msg->fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
    msg->fields[0].count = 1;

    msg->fields[1].name = "y";
    msg->fields[1].offset = 4;
    msg->fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
    msg->fields[1].count = 1;

    msg->fields[2].name = "z";
    msg->fields[2].offset = 8;
    msg->fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
    msg->fields[2].count = 1;

    msg->point_step = 12;

    size_t num_voxels = submap_voxelmap_->flat_voxels.size();
    msg->width = static_cast<uint32_t>(num_voxels);
    msg->row_step = msg->point_step * msg->width;
    msg->data.resize(msg->row_step);

    float* data_ptr = reinterpret_cast<float*>(msg->data.data());
    for (size_t i = 0; i < num_voxels; ++i) {
        const Eigen::Vector4d& mean = submap_voxelmap_->flat_voxels[i]->second.mean;
        data_ptr[i * 3 + 0] = static_cast<float>(mean.x());
        data_ptr[i * 3 + 1] = static_cast<float>(mean.y());
        data_ptr[i * 3 + 2] = static_cast<float>(mean.z());
    }

    last_submap_pub_time_ = stamp;
    pub_submap_cloud_->publish(std::move(msg));
}

void IcpOdometryComponent::handleSaveMap(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
    std::string filename = default_map_path_;
    size_t saved_points = 0;
    if (saveMapToFile(filename, &saved_points)) {
        res->success = true;
        res->message = "Submapa de nuvem de pontos salvo com sucesso em: " + filename +
                       " (" + std::to_string(saved_points) + " pontos consolidados e filtrados via SOR)";
    } else {
        res->success = false;
        res->message = "Falha ao gravar arquivo do submapa em: " + filename;
    }
}

std::vector<Eigen::Vector3f> IcpOdometryComponent::applySORFilter(
    const std::vector<Eigen::Vector3f>& input_points,
    int k_neighbors,
    double std_ratio,
    int num_threads) {
    if (input_points.size() <= static_cast<size_t>(k_neighbors + 1)) {
        return input_points;
    }

    small_gicp::PointCloud kdtree_cloud;
    kdtree_cloud.resize(input_points.size());
    for (size_t i = 0; i < input_points.size(); ++i) {
        kdtree_cloud.points[i] = Eigen::Vector4d(input_points[i].x(), input_points[i].y(), input_points[i].z(), 1.0);
    }

    small_gicp::UnsafeKdTree<small_gicp::PointCloud> tree(kdtree_cloud);

    std::vector<double> mean_dists(input_points.size(), 0.0);

    #pragma omp parallel for num_threads(num_threads)
    for (size_t i = 0; i < input_points.size(); ++i) {
        std::vector<size_t> k_indices(k_neighbors + 1);
        std::vector<double> k_sq_dists(k_neighbors + 1);
        size_t found = tree.knn_search(kdtree_cloud.points[i], k_neighbors + 1, k_indices.data(), k_sq_dists.data());

        double dist_sum = 0.0;
        int count = 0;
        for (size_t j = 1; j < found; ++j) {
            dist_sum += std::sqrt(k_sq_dists[j]);
            count++;
        }
        mean_dists[i] = (count > 0) ? (dist_sum / count) : 1e6;
    }

    double total_mean = 0.0;
    for (double d : mean_dists) total_mean += d;
    total_mean /= mean_dists.size();

    double total_var = 0.0;
    for (double d : mean_dists) total_var += (d - total_mean) * (d - total_mean);
    double std_dev = std::sqrt(total_var / mean_dists.size());

    double max_distance_threshold = total_mean + std_ratio * std_dev;

    std::vector<Eigen::Vector3f> filtered;
    filtered.reserve(input_points.size());
    for (size_t i = 0; i < input_points.size(); ++i) {
        if (mean_dists[i] <= max_distance_threshold) {
            filtered.push_back(input_points[i]);
        }
    }
    return filtered;
}

bool IcpOdometryComponent::saveMapToFile(const std::string& filepath, size_t* out_saved_points) {
    std::lock_guard<std::mutex> lock(map_export_mutex_);
    if (accumulated_map_points_.empty() && (!submap_voxelmap_ || submap_voxelmap_->size() == 0)) {
        RCLCPP_WARN(this->get_logger(), "Nenhum ponto de submapa acumulado para salvar!");
        return false;
    }

    std::vector<Eigen::Vector3f> candidate_points;
    candidate_points.reserve(accumulated_map_points_.size());

    // 1. Filtragem por Persistência Espacial (N_hits >= 2)
    // Voxels que só foram observados 1 vez ao longo dos keyframes são descartados como transitórios
    if (submap_voxelmap_ && keyframe_count_ >= 3) {
        double inv_leaf = submap_voxelmap_->inv_leaf_size;
        for (const auto& pt : accumulated_map_points_) {
            Eigen::Vector4d p4(pt.x(), pt.y(), pt.z(), 1.0);
            Eigen::Vector3i coord = small_gicp::fast_floor(p4 * inv_leaf).head<3>();
            auto found = submap_voxelmap_->voxels.find(coord);
            if (found != submap_voxelmap_->voxels.end()) {
                size_t v_idx = found->second;
                if (submap_voxelmap_->flat_voxels[v_idx]->second.num_observations >= 2) {
                    candidate_points.push_back(pt);
                }
            }
        }
    } else {
        candidate_points = accumulated_map_points_;
    }

    if (candidate_points.empty()) {
        candidate_points = accumulated_map_points_;
    }

    RCLCPP_INFO(this->get_logger(),
        "[Salvar Mapa] Pontos acumulados brutos: %zu | Apos persistencia (N_hits >= 2): %zu",
        accumulated_map_points_.size(), candidate_points.size());

    // 2. Voxelgrid Downsampling (4 cm) para eliminar camadas duplicadas de múltiplos keyframes
    std::vector<Eigen::Vector3f> downsampled_pts;
    if (candidate_points.size() > 100) {
        small_gicp::PointCloud raw_cloud;
        raw_cloud.resize(candidate_points.size());
        for (size_t i = 0; i < candidate_points.size(); ++i) {
            raw_cloud.points[i] = Eigen::Vector4d(candidate_points[i].x(), candidate_points[i].y(), candidate_points[i].z(), 1.0);
        }
        auto ds_cloud = small_gicp::voxelgrid_sampling_omp(raw_cloud, 0.04, num_threads_);
        downsampled_pts.reserve(ds_cloud->size());
        for (size_t i = 0; i < ds_cloud->size(); ++i) {
            downsampled_pts.emplace_back(ds_cloud->points[i].x(), ds_cloud->points[i].y(), ds_cloud->points[i].z());
        }
    } else {
        downsampled_pts = candidate_points;
    }

    // 3. Aplicar Filtro Statistical Outlier Removal (SOR)
    RCLCPP_INFO(this->get_logger(), "[Salvar Mapa] Aplicando filtro Statistical Outlier Removal (SOR)...");
    std::vector<Eigen::Vector3f> final_map_points = applySORFilter(downsampled_pts, 16, 1.2, num_threads_);

    RCLCPP_INFO(this->get_logger(),
        "[Salvar Mapa] Pontos finais apos SOR: %zu (removidos %zu outliers residuais)",
        final_map_points.size(), downsampled_pts.size() - final_map_points.size());

    // 3. Gravar arquivo .ply estritamente no padrão de nuvem de pontos com orientação vertical corrigida (+Y para cima)
    float min_up_y = 1e9f, max_up_y = -1e9f;
    for (const auto& pt : final_map_points) {
        float up_y = -pt.y(); // Inverte o eixo óptico Y para que UP seja positivo
        min_up_y = std::min(min_up_y, up_y);
        max_up_y = std::max(max_up_y, up_y);
    }
    float y_span = std::max(0.01f, max_up_y - min_up_y);

    std::ofstream ofs(filepath);
    if (!ofs.is_open()) {
        RCLCPP_ERROR(this->get_logger(), "Nao foi possivel criar o arquivo de saida: %s", filepath.c_str());
        return false;
    }

    ofs << "ply\n";
    ofs << "format ascii 1.0\n";
    ofs << "comment Consolidated 3D point cloud exported by pointcloud_odometry (small_gicp)\n";
    ofs << "comment Orientation: X=Right, Y=Up (corrected for 3D viewers), Z=Forward\n";
    ofs << "element vertex " << final_map_points.size() << "\n";
    ofs << "property float x\n";
    ofs << "property float y\n";
    ofs << "property float z\n";
    ofs << "property uchar red\n";
    ofs << "property uchar green\n";
    ofs << "property uchar blue\n";
    ofs << "element face 0\n";
    ofs << "property list uchar int vertex_indices\n";
    ofs << "end_header\n";

    ofs << std::fixed << std::setprecision(4);
    for (const auto& pt : final_map_points) {
        float out_x = pt.x();
        float out_y = -pt.y(); // Invertido: teto no topo (+Y), chão na base (-Y)
        float out_z = pt.z();

        float t = (out_y - min_up_y) / y_span; // 0.0 (chão) até 1.0 (teto)
        int r = static_cast<int>(std::clamp(255.0f * (1.5f - 4.0f * std::abs(t - 0.75f)), 0.0f, 255.0f));
        int g = static_cast<int>(std::clamp(255.0f * (1.5f - 4.0f * std::abs(t - 0.50f)), 0.0f, 255.0f));
        int b = static_cast<int>(std::clamp(255.0f * (1.5f - 4.0f * std::abs(t - 0.25f)), 0.0f, 255.0f));

        ofs << out_x << " " << out_y << " " << out_z << " " << r << " " << g << " " << b << "\n";
    }
    ofs.close();

    // Também exportar formato universal .xyz (sem qualquer suporte a polígonos/faces)
    std::string xyz_filepath = filepath;
    size_t ext_pos = xyz_filepath.find_last_of('.');
    if (ext_pos != std::string::npos) {
        xyz_filepath = xyz_filepath.substr(0, ext_pos) + ".xyz";
    } else {
        xyz_filepath += ".xyz";
    }

    std::ofstream ofs_xyz(xyz_filepath);
    if (ofs_xyz.is_open()) {
        ofs_xyz << std::fixed << std::setprecision(4);
        for (const auto& pt : final_map_points) {
            float out_x = pt.x();
            float out_y = -pt.y();
            float out_z = pt.z();
            float t = (out_y - min_up_y) / y_span;
            int r = static_cast<int>(std::clamp(255.0f * (1.5f - 4.0f * std::abs(t - 0.75f)), 0.0f, 255.0f));
            int g = static_cast<int>(std::clamp(255.0f * (1.5f - 4.0f * std::abs(t - 0.50f)), 0.0f, 255.0f));
            int b = static_cast<int>(std::clamp(255.0f * (1.5f - 4.0f * std::abs(t - 0.25f)), 0.0f, 255.0f));
            ofs_xyz << out_x << " " << out_y << " " << out_z << " " << r << " " << g << " " << b << "\n";
        }
        ofs_xyz.close();
    }

    RCLCPP_INFO(this->get_logger(),
        "============================================================");
    RCLCPP_INFO(this->get_logger(),
        "MAPA EXPORTADO COM SUCESSO PARA O ARTIGO!");
    RCLCPP_INFO(this->get_logger(),
        "  Arquivo: %s", filepath.c_str());
    RCLCPP_INFO(this->get_logger(),
        "  Total de pontos filtrados: %zu", final_map_points.size());
    RCLCPP_INFO(this->get_logger(),
        "  Keyframes acumulados: %zu", keyframe_count_);
    RCLCPP_INFO(this->get_logger(),
        "============================================================");
    if (out_saved_points) {
        *out_saved_points = final_map_points.size();
    }
    return true;
}

} // namespace pointcloud_odometry

RCLCPP_COMPONENTS_REGISTER_NODE(pointcloud_odometry::IcpOdometryComponent)
