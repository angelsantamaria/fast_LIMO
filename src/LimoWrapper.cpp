/*
 Copyright (c) 2024 Oriol Martínez @fetty31

 This program is free software: you can redistribute it and/or modify
 it under the terms of the GNU General Public License as published by
 the Free Software Foundation, either version 3 of the License, or
 (at your option) any later version.

 This program is distributed in the hope that it will be useful,
 but WITHOUT ANY WARRANTY; without even the implied warranty of
 MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 GNU General Public License for more details.

 You should have received a copy of the GNU General Public License
 along with this program. If not, see <https://www.gnu.org/licenses/>.
 */

#include "ROSutils.hpp"
#include "fast_limo/OutputGate.hpp"
#include "fast_limo/StartupGate.hpp"
#include "fast_limo/StationaryGate.hpp"
#include <unistd.h>
#include <cstdlib>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

namespace ros2wrap {

    class LimoWrapper : public rclcpp::Node
    {

        // VARIABLES

        public:
            std::string world_frame;
            std::string body_frame;

            bool publish_tf;
            double tf_frequency_hz_ = 500.0;
            std::atomic<bool> restart_requested{false};
            std::atomic<bool> startup_failed{false};

        private:
            fast_limo::OutputGate output_gate_;
            fast_limo::StartupGate startup_gate_;
            std::mutex startup_mutex_;
            bool startup_enabled_ = false;
            bool validation_enabled_ = false;
            int max_retries_ = 3;
            fast_limo::StationaryGate stationary_gate_;
            std::mutex validation_mutex_;
            std::atomic<bool> validated_{false};
            bool end_of_sweep_ = false;
            double last_input_imu_stamp_ = 0.0;
            rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr health_pub_;
            rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_status_pub_;
            bool was_healthy_ = false;
            rclcpp::TimerBase::SharedPtr health_timer_;

                // subscribers
            rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
            rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr         imu_sub_;

                // main publishers
            rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pc_pub;
            rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr       state_pub;

                // debug publishers
            rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr orig_pub;
            rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr desk_pub;
            rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr match_pub;
            rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr finalraw_pub;
            rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr body_pub;
            rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr map_bb_pub;
            rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr match_points_pub;

                // TF
            std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
            rclcpp::TimerBase::SharedPtr tf_timer_;
            std::mutex tf_mutex_;
            geometry_msgs::msg::TransformStamped latest_tf_;
            bool latest_tf_valid_ = false;

        // FUNCTIONS

        public:

            LimoWrapper() : Node("fast_limo", 
                                rclcpp::NodeOptions()
                                .automatically_declare_parameters_from_overrides(true) ) 
                {

                    // Declare the one and only Localizer and Mapper objects
                    fast_limo::Localizer& LOC = fast_limo::Localizer::getInstance();
                    fast_limo::Mapper& MAP = fast_limo::Mapper::getInstance();

                    // Load config
                    fast_limo::Config config;
                    this->loadConfig(&config);
                    end_of_sweep_ = config.end_of_sweep;
                    auto parameter = [this](const std::string& name, auto fallback) {
                        if (!has_parameter(name)) declare_parameter(name, fallback);
                        return get_parameter(name);
                    };
                    validation_enabled_ = parameter("calibration.validate_stationary", false).as_bool();
                    stationary_gate_.duration = parameter("calibration.validation_time_sec", 5.0).as_double();
                    stationary_gate_.translation = parameter("calibration.max_initial_translation_m", 0.15).as_double();
                    stationary_gate_.rotation = parameter("calibration.max_initial_rotation_deg", 3.0).as_double() * M_PI / 180.0;
                    max_retries_ = parameter("calibration.max_startup_retries", 3).as_int();
                    if (!std::isfinite(stationary_gate_.duration) || stationary_gate_.duration <= 0 ||
                        !std::isfinite(stationary_gate_.translation) || stationary_gate_.translation <= 0 ||
                        !std::isfinite(stationary_gate_.rotation) || stationary_gate_.rotation <= 0 || max_retries_ < 0)
                        throw std::runtime_error("Invalid stationary validation thresholds");
                    startup_enabled_ = parameter("calibration.freshness_gate", false).as_bool();
                    startup_gate_.max_age = parameter("calibration.max_sensor_delay_sec", 0.1).as_double();
                    startup_gate_.settle_time = parameter("calibration.settle_time_sec", 2.0).as_double();
                    startup_gate_.max_gap = parameter("calibration.max_sensor_gap_sec", 0.25).as_double();
                    if (!std::isfinite(startup_gate_.max_age) || startup_gate_.max_age <= 0 ||
                        !std::isfinite(startup_gate_.settle_time) || startup_gate_.settle_time < 0 ||
                        !std::isfinite(startup_gate_.max_gap) || startup_gate_.max_gap <= 0)
                        throw std::runtime_error("Invalid calibration freshness thresholds");

                    rclcpp::Parameter tf_pub = this->get_parameter("frames.tf_pub");
                    this->publish_tf = tf_pub.as_bool();
                    const double default_tf_frequency_hz = 500.0;
                    if (!this->has_parameter("tf_frequency")) {
                        this->declare_parameter("tf_frequency", default_tf_frequency_hz);
                    }
                    if (this->has_parameter("frames.tf_frequency")) {
                        tf_frequency_hz_ = this->get_parameter("frames.tf_frequency").as_double();
                    } else {
                        tf_frequency_hz_ = this->get_parameter("tf_frequency").as_double();
                    }
                    if (!std::isfinite(tf_frequency_hz_) || tf_frequency_hz_ < 0.0) {
                        throw std::runtime_error("Invalid TF publish frequency");
                    }
                    if (this->publish_tf && tf_frequency_hz_ > 0.0) {
                        tf_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / tf_frequency_hz_),
                            [this]() {
                                this->publishLatestTF();
                            });
                    }

                    // Define two callback groups (ensure parallel execution of lidar_callback & imu_callback)
                    rclcpp::SubscriptionOptions lidar_opt, imu_opt;
                    lidar_opt.callback_group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
                    imu_opt.callback_group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

                    // Set up subscribers
		    auto sensor_qos = rclcpp::SensorDataQoS();

                    lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                                    config.topics.lidar, sensor_qos, std::bind(&LimoWrapper::lidar_callback, this, std::placeholders::_1), lidar_opt);
                    imu_sub_   = this->create_subscription<sensor_msgs::msg::Imu>(
                                    config.topics.imu, sensor_qos, std::bind(&LimoWrapper::imu_callback, this, std::placeholders::_1), imu_opt);
                    
                    // Set up publishers
                    pc_pub      = this->create_publisher<sensor_msgs::msg::PointCloud2>("fast_limo/pointcloud", 1);
                    state_pub   = this->create_publisher<nav_msgs::msg::Odometry>("fast_limo/state", 1);

                    orig_pub     = this->create_publisher<sensor_msgs::msg::PointCloud2>("fast_limo/original", 1);
                    desk_pub     = this->create_publisher<sensor_msgs::msg::PointCloud2>("fast_limo/deskewed", 1);
                    match_pub    = this->create_publisher<sensor_msgs::msg::PointCloud2>("fast_limo/match", 1);
                    finalraw_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("fast_limo/final_raw", 1);
                    body_pub     = this->create_publisher<nav_msgs::msg::Odometry>("fast_limo/body", 1);
                    match_points_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("fast_limo/match_points", 1);

                    // Init TF broadcaster
                    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

                    // Initialize Localizer
                    LOC.init(config);
                    health_pub_ = create_publisher<std_msgs::msg::Bool>("fast_limo/localization_healthy", 1);
                    health_status_pub_ = create_publisher<std_msgs::msg::String>("fast_limo/localization_status", 1);
                    health_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {
                        std_msgs::msg::Bool health;
                        std_msgs::msg::String status;
                        validate_startup();
                        health.data = output_ready(&status.data);
                        health_pub_->publish(health);
                        health_status_pub_->publish(status);
                        if (was_healthy_ && !health.data)
                            RCLCPP_WARN(get_logger(), "Localization health lost: %s", status.data.c_str());
                        was_healthy_ = health.data;
                        if (startup_failed) rclcpp::shutdown();
                    });
                }
            
            private:
            
            /* ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////// 
               ///////////////////////////////////////             Callbacks            ///////////////////////////////////////////////////////////// 
               ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////// */

            static double steady_seconds() {
                return std::chrono::duration<double>(
                    std::chrono::steady_clock::now().time_since_epoch()).count();
            }

            void validate_startup() {
                if (!validation_enabled_ || validated_ || startup_failed) return;
                auto& loc = fast_limo::Localizer::getInstance();
                if (!loc.is_calibrated()) return;
                std::lock_guard<std::mutex> lock(validation_mutex_);
                if (validated_ || startup_failed) return;
                const auto state = loc.getWorldState();
                stationary_gate_.observe(steady_seconds(), state.p, state.q,
                    output_gate_.ready(true, get_clock()->now().seconds(), steady_seconds()));
                if (stationary_gate_.failed) {
                    startup_failed = true;
                    const char* retry = std::getenv("FAST_LIMO_STARTUP_RETRY");
                    const int attempt = retry ? std::atoi(retry) : 0;
                    restart_requested = attempt < max_retries_;
                    RCLCPP_ERROR(get_logger(), "Stationary startup validation failed (position norm %.3f m). %s; retry %d/%d",
                        state.p.norm(), restart_requested ? "Restarting clean estimator" : "Retry limit reached",
                        attempt, max_retries_);
                } else if (stationary_gate_.passed) {
                    validated_ = true;
                    RCLCPP_INFO(get_logger(), "Stationary startup validation passed; releasing localization");
                } else {
                    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                        "Validating stationary startup; keep robot still, localization withheld");
                }
            }

            bool output_ready(std::string* reason = nullptr) {
                if (startup_failed || (validation_enabled_ && !validated_)) {
                    if (reason) *reason = startup_failed ? "Stationary startup validation failed" :
                        "Stationary startup validation incomplete";
                    return false;
                }
                return output_gate_.ready(fast_limo::Localizer::getInstance().is_calibrated(),
                                          get_clock()->now().seconds(), steady_seconds(), reason);
            }

            void lidar_callback(const sensor_msgs::msg::PointCloud2 & msg) {
                
                fast_limo::Localizer& loc = fast_limo::Localizer::getInstance();
                static bool pc_in_good_shape = this->checkPointcloudStructure(msg, loc.get_sensor_type());

                if(not pc_in_good_shape){
                    throw std::runtime_error("FAST_LIMO::FATAL ERROR: invalid pointcloud structure\n\n");
                }

                pcl::PointCloud<PointType>::Ptr pc_ (std::make_shared<pcl::PointCloud<PointType>>());
                pcl::fromROSMsg(msg, *pc_);

                if (startup_enabled_) {
                    std::lock_guard<std::mutex> lock(startup_mutex_);
                    if (!loc.is_calibrated()) {
                        double end = -INFINITY;
                        const double header = rclcpp::Time(msg.header.stamp).seconds();
                        for (const auto& point : pc_->points) {
                            double stamp = point.timestamp;
                            const auto sensor = loc.get_sensor_type();
                            const double sign = end_of_sweep_ ? -1.0 : 1.0;
                            if (sensor == fast_limo::SensorType::OUSTER) stamp = header + sign * point.t * 1e-9;
                            else if (sensor == fast_limo::SensorType::VELODYNE) stamp = header + sign * point.time;
                            else if (sensor == fast_limo::SensorType::LIVOX) stamp = header + sign * point.timestamp * 1e-9;
                            if (!std::isfinite(stamp)) { end = NAN; break; }
                            end = std::max(end, stamp);
                        }
                        startup_gate_.observe(0, end, get_clock()->now().seconds(), steady_seconds());
                        if (!startup_gate_.ready(steady_seconds())) loc.reset_initial_calibration();
                        return; // Never queue scans from settling or partial calibration.
                    }
                }

                const bool corrected = loc.updatePointCloud(pc_, rclcpp::Time(msg.header.stamp).seconds());
                output_gate_.record(corrected, loc.get_scan_stamp(), steady_seconds());
                validate_startup();
                std::string health_reason;
                if (!output_ready(&health_reason)) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                        "Localization output withheld: %s", health_reason.c_str());
                    return;
                }

                // Publish output pointcloud
                sensor_msgs::msg::PointCloud2 pc_ros;
                pcl::toROSMsg(*loc.get_pointcloud(), pc_ros);
                pc_ros.header.stamp = rclcpp::Time(static_cast<int64_t>(loc.get_scan_stamp() * 1e9));
                pc_ros.header.frame_id = this->world_frame;
                this->pc_pub->publish(pc_ros);

                // Publish debugging pointclouds
                sensor_msgs::msg::PointCloud2 orig_msg;
                pcl::toROSMsg(*loc.get_orig_pointcloud(), orig_msg);
                orig_msg.header.stamp = pc_ros.header.stamp;
                orig_msg.header.frame_id = this->body_frame;
                this->orig_pub->publish(orig_msg);

                sensor_msgs::msg::PointCloud2 deskewed_msg;
                pcl::toROSMsg(*loc.get_deskewed_pointcloud(), deskewed_msg);
                deskewed_msg.header.stamp = pc_ros.header.stamp;
                deskewed_msg.header.frame_id = this->world_frame;
                this->desk_pub->publish(deskewed_msg);

                sensor_msgs::msg::PointCloud2 match_msg;
                pcl::toROSMsg(*loc.get_pc2match_pointcloud(), match_msg);
                match_msg.header.stamp = pc_ros.header.stamp;
                match_msg.header.frame_id = this->body_frame;
                this->match_pub->publish(match_msg);

                sensor_msgs::msg::PointCloud2 finalraw_msg;
                pcl::toROSMsg(*loc.get_finalraw_pointcloud(), finalraw_msg);
                finalraw_msg.header.stamp = pc_ros.header.stamp;
                finalraw_msg.header.frame_id = this->world_frame;
                this->finalraw_pub->publish(finalraw_msg);

                // Visualize current matches
                visualization_msgs::msg::MarkerArray match_markers = this->getMatchesMarker(loc.get_matches(), 
                                                                                        this->world_frame
                                                                                        );
                this->match_points_pub->publish(match_markers);
            }

            void imu_callback(const sensor_msgs::msg::Imu & msg) {

                fast_limo::Localizer& loc = fast_limo::Localizer::getInstance();

                fast_limo::IMUmeas imu;
                this->fromROStoLimo(msg, imu);

                std::unique_lock<std::mutex> startup_lock(startup_mutex_);
                if (startup_enabled_ && !loc.is_calibrated()) {
                    const double stamp = imu.lin_accel.allFinite() && imu.ang_vel.allFinite() ? imu.stamp : NAN;
                    startup_gate_.observe(1, stamp, get_clock()->now().seconds(), steady_seconds());
                    if (!startup_gate_.ready(steady_seconds())) {
                        loc.reset_initial_calibration();
                        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                            "Waiting for fresh sensors before IMU calibration: lidar age %.3f s, IMU age %.3f s; keep robot stationary",
                            startup_gate_.ages[0], startup_gate_.ages[1]);
                        return;
                    }
                    loc.updateIMU(imu);
                    validate_startup();
                    return;
                }
                startup_lock.unlock();
                const double age = get_clock()->now().seconds() - imu.stamp;
                if (!std::isfinite(imu.stamp) || imu.stamp <= last_input_imu_stamp_ ||
                    age < -0.05 || age > fast_limo::OutputGate::timeout ||
                    !imu.lin_accel.allFinite() || !imu.ang_vel.allFinite()) {
                    output_gate_.reject_input("Invalid, stale or non-increasing IMU input");
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                        "Rejecting invalid, stale or non-increasing IMU input; localization withheld");
                    return;
                }
                last_input_imu_stamp_ = imu.stamp;

                // Propagate IMU measurement
                loc.updateIMU(imu);
                validate_startup();
                if (!output_ready()) return;

                // State publishing
                nav_msgs::msg::Odometry state_msg, body_msg;
                this->fromLimoToROS(loc.getWorldState(), loc.getPoseCovariance(), loc.getTwistCovariance(), state_msg);
                this->fromLimoToROS(loc.getBodyState(), loc.getPoseCovariance(), loc.getTwistCovariance(), body_msg);

                this->state_pub->publish(state_msg);
                this->body_pub->publish(body_msg);

                // Keep the latest TF transform for the dedicated broadcaster timer.
                if (this->publish_tf) {
                    this->updateLatestTF(loc.getWorldState(), world_frame, body_frame, false);
                }
            }

        /* ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////// 
           ///////////////////////////////////////             Load params          ///////////////////////////////////////////////////////////// 
           ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////// */

           void loadConfig(fast_limo::Config* config){

                // Topics
                rclcpp::Parameter lidar_topic_p = this->get_parameter("topics.input.lidar");
                rclcpp::Parameter imu_topic_p   = this->get_parameter("topics.input.imu");
                config->topics.lidar = lidar_topic_p.as_string();
                config->topics.imu = imu_topic_p.as_string();

                // Frames
                rclcpp::Parameter world_p = this->get_parameter("frames.world");
                rclcpp::Parameter body_p = this->get_parameter("frames.body");
                this->world_frame = world_p.as_string();
                this->body_frame = body_p.as_string();

                // General
                rclcpp::Parameter n_thread_p = this->get_parameter("num_threads");
                config->num_threads = n_thread_p.as_int();
                rclcpp::Parameter sensor_p = this->get_parameter("sensor_type");
                config->sensor_type = sensor_p.as_int();
                rclcpp::Parameter debug_p = this->get_parameter("debug");
                config->debug = debug_p.as_bool();
                rclcpp::Parameter verbose_p = this->get_parameter("verbose");
                config->verbose = verbose_p.as_bool();
                rclcpp::Parameter extr_p = this->get_parameter("estimate_extrinsics");
                config->ikfom.estimate_extrinsics = extr_p.as_bool();
                rclcpp::Parameter offset_p = this->get_parameter("time_offset");
                config->time_offset = offset_p.as_bool();
                rclcpp::Parameter eos_p = this->get_parameter("end_of_sweep");
                config->end_of_sweep = eos_p.as_bool();

                // Calibration
                rclcpp::Parameter grav_p = this->get_parameter("calibration.gravity_align");
                config->gravity_align = grav_p.as_bool();
                rclcpp::Parameter est_accel_p = this->get_parameter("calibration.accel");
                config->calibrate_accel = est_accel_p.as_bool();
                rclcpp::Parameter est_gyro_p = this->get_parameter("calibration.gyro");
                config->calibrate_gyro = est_gyro_p.as_bool();
                rclcpp::Parameter est_time_p = this->get_parameter("calibration.time");
                config->imu_calib_time = est_time_p.as_double();

                // Extrinsics
                rclcpp::Parameter extr_imu_t_p = this->get_parameter("extrinsics.imu.t");
                std::vector<double> imu2baselink_t = extr_imu_t_p.as_double_array();
                config->extrinsics.imu2baselink_t = std::vector<float>(imu2baselink_t.begin(), imu2baselink_t.end());
                rclcpp::Parameter extr_imu_R_p = this->get_parameter("extrinsics.imu.R");
                std::vector<double> imu2baselink_R = extr_imu_R_p.as_double_array();
                config->extrinsics.imu2baselink_R = std::vector<float>(imu2baselink_R.begin(), imu2baselink_R.end());
                rclcpp::Parameter extr_lidar_t_p = this->get_parameter("extrinsics.lidar.t");
                std::vector<double> lidar2baselink_t = extr_lidar_t_p.as_double_array();
                config->extrinsics.lidar2baselink_t = std::vector<float>(lidar2baselink_t.begin(), lidar2baselink_t.end());
                rclcpp::Parameter extr_lidar_R_p = this->get_parameter("extrinsics.lidar.R");
                std::vector<double> lidar2baselink_R = extr_lidar_R_p.as_double_array();
                config->extrinsics.lidar2baselink_R = std::vector<float>(lidar2baselink_R.begin(), lidar2baselink_R.end());

                // Intrinsics
                rclcpp::Parameter intr_accel_bias_p = this->get_parameter("intrinsics.accel.bias");
                std::vector<double> accel_bias = intr_accel_bias_p.as_double_array();
                config->intrinsics.accel_bias = std::vector<float>(accel_bias.begin(), accel_bias.end());
                rclcpp::Parameter intr_accel_sm_p = this->get_parameter("intrinsics.accel.sm");
                std::vector<double> imu_sm = intr_accel_sm_p.as_double_array();
                config->intrinsics.imu_sm = std::vector<float>(imu_sm.begin(), imu_sm.end());
                rclcpp::Parameter intr_gyro_bias_p = this->get_parameter("intrinsics.gyro.bias");
                std::vector<double> gyro_bias = intr_gyro_bias_p.as_double_array();
                config->intrinsics.gyro_bias = std::vector<float>(gyro_bias.begin(), gyro_bias.end());

                // Crop Box filter
                rclcpp::Parameter filt_crop_flag_p = this->get_parameter("filters.cropBox.active");
                config->filters.crop_active = filt_crop_flag_p.as_bool();
                rclcpp::Parameter filt_crop_min_p = this->get_parameter("filters.cropBox.box.min");
                std::vector<double> cropBoxMin = filt_crop_min_p.as_double_array();
                config->filters.cropBoxMin = std::vector<float>(cropBoxMin.begin(), cropBoxMin.end());
                rclcpp::Parameter filt_crop_max_p = this->get_parameter("filters.cropBox.box.max");
                std::vector<double> cropBoxMax = filt_crop_max_p.as_double_array();
                config->filters.cropBoxMax = std::vector<float>(cropBoxMax.begin(), cropBoxMax.end());

                // Voxel Grid filter
                rclcpp::Parameter filt_voxel_flag_p = this->get_parameter("filters.voxelGrid.active");
                config->filters.voxel_active = filt_voxel_flag_p.as_bool();
                rclcpp::Parameter filt_voxel_size_p = this->get_parameter("filters.voxelGrid.leafSize");
                std::vector<double> leafSize = filt_voxel_size_p.as_double_array();
                config->filters.leafSize = std::vector<float>(leafSize.begin(), leafSize.end());

                // Sphere crop filter
                rclcpp::Parameter filt_dist_flag_p = this->get_parameter("filters.minDistance.active");
                config->filters.dist_active = filt_dist_flag_p.as_bool();
                rclcpp::Parameter filt_dist_val_p = this->get_parameter("filters.minDistance.value");
                config->filters.min_dist = filt_dist_val_p.as_double();

                // FoV filter
                rclcpp::Parameter filt_fov_flag_p = this->get_parameter("filters.FoV.active");
                config->filters.fov_active = filt_fov_flag_p.as_bool();
                rclcpp::Parameter filt_fov_val_p = this->get_parameter("filters.FoV.value");
                config->filters.fov_angle = static_cast<float>(filt_fov_val_p.as_double()*M_PI/360.0); // half of FoV (bc. is divided by the x-axis)

                // Sampling Rate filter
                rclcpp::Parameter filt_rate_flag_p = this->get_parameter("filters.rateSampling.active");
                config->filters.rate_active = filt_rate_flag_p.as_bool();
                rclcpp::Parameter filt_rate_val_p = this->get_parameter("filters.rateSampling.value");
                config->filters.rate_value = filt_rate_val_p.as_int();

                // iKFoM config
                rclcpp::Parameter max_iters_p = this->get_parameter("iKFoM.MAX_NUM_ITERS");
                config->ikfom.MAX_NUM_ITERS = max_iters_p.as_int();
                rclcpp::Parameter max_match_p = this->get_parameter("iKFoM.MAX_NUM_MATCHES");
                config->ikfom.mapping.MAX_NUM_MATCHES = max_match_p.as_int();
                rclcpp::Parameter max_pc_p = this->get_parameter("iKFoM.MAX_NUM_PC2MATCH");
                config->ikfom.mapping.MAX_NUM_PC2MATCH = max_pc_p.as_int();
                rclcpp::Parameter limits_p = this->get_parameter("iKFoM.LIMITS");
                config->ikfom.LIMITS = std::vector<double>(23, limits_p.as_double());

                // Mapping
                rclcpp::Parameter match_point_p = this->get_parameter("iKFoM.Mapping.NUM_MATCH_POINTS");
                config->ikfom.mapping.NUM_MATCH_POINTS = match_point_p.as_int();
                rclcpp::Parameter max_plane_dist_p = this->get_parameter("iKFoM.Mapping.MAX_DIST_PLANE");
                config->ikfom.mapping.MAX_DIST_PLANE = max_plane_dist_p.as_double();
                rclcpp::Parameter plane_thr_p = this->get_parameter("iKFoM.Mapping.PLANES_THRESHOLD");
                config->ikfom.mapping.PLANE_THRESHOLD = plane_thr_p.as_double();

                // iOcTree 
                rclcpp::Parameter bucket_size = this->get_parameter("iKFoM.Mapping.Octree.bucket_size");
                config->ikfom.mapping.octree.bucket_size = bucket_size.as_int();
                rclcpp::Parameter min_extent = this->get_parameter("iKFoM.Mapping.Octree.min_extent");
                config->ikfom.mapping.octree.min_extent = static_cast<float>(min_extent.as_double());
                rclcpp::Parameter downsampling = this->get_parameter("iKFoM.Mapping.Octree.downsampling");
                config->ikfom.mapping.octree.downsampling = downsampling.as_bool();

                // Covariance
                rclcpp::Parameter gyro_p = this->get_parameter("iKFoM.covariance.gyro");
                config->ikfom.cov_gyro = gyro_p.as_double();
                rclcpp::Parameter accel_p = this->get_parameter("iKFoM.covariance.accel");
                config->ikfom.cov_acc = accel_p.as_double();
                rclcpp::Parameter gyro_bias_p = this->get_parameter("iKFoM.covariance.bias_gyro");
                config->ikfom.cov_bias_gyro = gyro_bias_p.as_double();
                rclcpp::Parameter accel_bias_p = this->get_parameter("iKFoM.covariance.bias_accel");
                config->ikfom.cov_bias_acc = accel_bias_p.as_double();
           }

        
        /* ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////// 
           ///////////////////////////////////////             Aux. func.           ///////////////////////////////////////////////////////////// 
           ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////// */

            void fromROStoLimo(const sensor_msgs::msg::Imu& in, fast_limo::IMUmeas& out){
                out.stamp = rclcpp::Time(in.header.stamp).seconds();

                out.ang_vel(0) = in.angular_velocity.x;
                out.ang_vel(1) = in.angular_velocity.y;
                out.ang_vel(2) = in.angular_velocity.z;

                out.lin_accel(0) = in.linear_acceleration.x;
                out.lin_accel(1) = in.linear_acceleration.y;
                out.lin_accel(2) = in.linear_acceleration.z;

                Eigen::Quaterniond qd(in.orientation.w, 
                                    in.orientation.x, 
                                    in.orientation.y, 
                                    in.orientation.z );
                out.q = qd.cast<float>();
            }

            void fromLimoToROS(const fast_limo::State& in, nav_msgs::msg::Odometry& out){
                out.header.stamp = rclcpp::Time(static_cast<int64_t>(in.time * 1e9));
                out.header.frame_id = this->world_frame;
                out.child_frame_id = this->body_frame;

                // Pose/Attitude
                Eigen::Vector3d pos = in.p.cast<double>();
                out.pose.pose.position.x = pos(0);
                out.pose.pose.position.y = pos(1);
                out.pose.pose.position.z = pos(2);

                Eigen::Quaterniond quat = in.q.cast<double>();
                out.pose.pose.orientation.x = quat.x();
                out.pose.pose.orientation.y = quat.y();
                out.pose.pose.orientation.z = quat.z();
                out.pose.pose.orientation.w = quat.w();

                // Twist
                Eigen::Vector3d lin_v = in.v.cast<double>();
                out.twist.twist.linear.x  = lin_v(0);
                out.twist.twist.linear.y  = lin_v(1);
                out.twist.twist.linear.z  = lin_v(2);

                Eigen::Vector3d ang_v = in.w.cast<double>();
                out.twist.twist.angular.x = ang_v(0);
                out.twist.twist.angular.y = ang_v(1);
                out.twist.twist.angular.z = ang_v(2);
            }

            void fromLimoToROS(const fast_limo::State& in, const std::vector<double>& cov_pose,
                                const std::vector<double>& cov_twist, nav_msgs::msg::Odometry& out){

                this->fromLimoToROS(in, out);

                // Covariances
                for(long unsigned int i=0; i<cov_pose.size(); i++){
                    out.pose.covariance[i]  = cov_pose[i];
                    out.twist.covariance[i] = cov_twist[i];
                }
            }

            void updateLatestTF(const fast_limo::State& in, std::string parent_name, std::string child_name, bool now){

                geometry_msgs::msg::TransformStamped tf_msg;
                tf_msg.header.stamp    = (now) ? this->get_clock()->now() : rclcpp::Time(static_cast<int64_t>(in.time * 1e9));
                // Preserve acquisition time; the output gate rejects stale localization.
                tf_msg.header.frame_id = parent_name;
                tf_msg.child_frame_id  = child_name;

                // Translation
                Eigen::Vector3d pos = in.p.cast<double>();
                tf_msg.transform.translation.x = pos(0);
                tf_msg.transform.translation.y = pos(1);
                tf_msg.transform.translation.z = pos(2);

                // Rotation
                Eigen::Quaterniond quat = in.q.cast<double>();
                tf_msg.transform.rotation.x = quat.x();
                tf_msg.transform.rotation.y = quat.y();
                tf_msg.transform.rotation.z = quat.z();
                tf_msg.transform.rotation.w = quat.w();

                std::lock_guard<std::mutex> lock(tf_mutex_);
                latest_tf_ = tf_msg;
                latest_tf_valid_ = true;
            }

            void publishLatestTF(){
                geometry_msgs::msg::TransformStamped tf_msg;
                {
                    std::lock_guard<std::mutex> lock(tf_mutex_);
                    if (!publish_tf || !latest_tf_valid_) {
                        return;
                    }
                    tf_msg = latest_tf_;
                }
                tf_broadcaster_->sendTransform(tf_msg);
            }

            bool checkPointcloudStructure(const sensor_msgs::msg::PointCloud2 & msg, fast_limo::SensorType sensor){

                using sensor_msgs::msg::PointField;

                if (sensor == fast_limo::SensorType::OUSTER) {
                    for(size_t i=0; i < msg.fields.size(); i++){
                        if( (msg.fields[i].name == "t") && (msg.fields[i].datatype == PointField::UINT32) )
                            return true;
                    }
            
                    RCLCPP_ERROR_STREAM(this->get_logger(), "\n-------------------------------------------------------------------\n" 
                                        << "FAST_LIMO::FATAL ERROR: the received pointcloud MUST have a timestamp field available!\n"
                                        << "          Remember that for OUSTER alike pointclouds, the expected fields are:\n"
                                        << "                  x: FLOAT32 (x coordinate in meters)\n"
                                        << "                  y: FLOAT32 (y coordinate in meters)\n"
                                        << "                  z: FLOAT32 (z coordinate in meters)\n"
                                        << "                  t: UINT32 (time since beginning of scan in nanoseconds)\n"
                                        << "-------------------------------------------------------------------\n"
                                        );
            
                } else if (sensor == fast_limo::SensorType::VELODYNE) {
                    for(size_t i=0; i < msg.fields.size(); i++){
                        if( (msg.fields[i].name == "time") && (msg.fields[i].datatype == PointField::FLOAT32)  )
                            return true;
                    }

                    RCLCPP_ERROR_STREAM(this->get_logger(), "\n-------------------------------------------------------------------\n" 
                                        << "FAST_LIMO::FATAL ERROR: the received pointcloud MUST have a timestamp field available!\n"
                                        << "          Remember that for VELODYNE alike pointclouds, the expected fields are:\n"
                                        << "                  x: FLOAT32 (x coordinate in meters)\n"
                                        << "                  y: FLOAT32 (y coordinate in meters)\n"
                                        << "                  z: FLOAT32 (z coordinate in meters)\n"
                                        << "                  time: FLOAT32 (time since beginning of scan in seconds)\n"
                                        << "-------------------------------------------------------------------\n"
                                        );
            
                } else if ( (sensor == fast_limo::SensorType::HESAI) || (sensor == fast_limo::SensorType::LIVOX) ) {
                    for(size_t i=0; i < msg.fields.size(); i++){
                        if( (msg.fields[i].name == "timestamp") && (msg.fields[i].datatype == PointField::FLOAT64) )
                            return true;
                    }

                    RCLCPP_ERROR_STREAM(this->get_logger(), "\n-------------------------------------------------------------------\n" 
                                        << "FAST_LIMO::FATAL ERROR: the received pointcloud MUST have a timestamp field available!\n"
                                        << "          Remember that for HESAI/LIVOX alike pointclouds, the expected fields are:\n"
                                        << "                  x: FLOAT32 (x coordinate in meters)\n"
                                        << "                  y: FLOAT32 (y coordinate in meters)\n"
                                        << "                  z: FLOAT32 (z coordinate in meters)\n"
                                        << "                  timestamp: FLOAT64 (global time in seconds/nanoseconds if HESAI/LIVOX)\n"
                                        << "-------------------------------------------------------------------\n"
                                        );
            
                } else {
                    RCLCPP_ERROR_STREAM(this->get_logger(), "\n-------------------------------------------------------------------\n" 
                                        << "FAST_LIMO::FATAL ERROR: LiDAR sensor type unknown or not specified!\n"
                                        << "-------------------------------------------------------------------\n"
                                        );
                }
                
                return false;
            }

            visualization_msgs::msg::MarkerArray getMatchesMarker(Matches& matches, std::string frame_id){
                visualization_msgs::msg::MarkerArray m_array;
                visualization_msgs::msg::Marker m;

                m_array.markers.reserve(matches.size());

                m.ns = "fast_limo_match";
                m.type = visualization_msgs::msg::Marker::SPHERE;
                m.action = visualization_msgs::msg::Marker::ADD;

                m.color.r = 0.0f;
                m.color.g = 0.0f;
                m.color.b = 1.0f;
                m.color.a = 1.0f;

                m.lifetime = rclcpp::Duration::from_seconds(0.0);
                m.header.frame_id = frame_id;
                m.header.stamp = this->get_clock()->now();

                m.pose.orientation.w = 1.0;

                m.scale.x = 0.2;
                m.scale.y = 0.2;
                m.scale.z = 0.2;

                for(int i=0; i < matches.size(); i++){
                    m.id = i;
                    Eigen::Vector3f match_p = matches[i].get_global_point();
                    m.pose.position.x = match_p(0);
                    m.pose.position.y = match_p(1);
                    m.pose.position.z = match_p(2);

                    m_array.markers.push_back(m);
                }

                return m_array;
            }

    };

}

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    auto limo = std::make_shared<ros2wrap::LimoWrapper>();

    rclcpp::executors::MultiThreadedExecutor executor; // by default using all available cores
    executor.add_node(limo);
    executor.spin();

    if (rclcpp::ok()) rclcpp::shutdown();
    if (limo->restart_requested) {
        const char* previous = std::getenv("FAST_LIMO_STARTUP_RETRY");
        const std::string next = std::to_string((previous ? std::atoi(previous) : 0) + 1);
        setenv("FAST_LIMO_STARTUP_RETRY", next.c_str(), 1);
        // Replace the entire process image: clears singleton map/filter, static
        // calibration state, queues and DDS participants while preserving launch PID.
        execv("/proc/self/exe", argv);
        perror("FAST-LIMO restart failed");
        return 1;
    }
    return limo->startup_failed ? 1 : 0;
}
