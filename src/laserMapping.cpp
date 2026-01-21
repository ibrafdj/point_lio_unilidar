// Point-LIO ROS2 Lifecycle Component
// Ported from ROS1 Noetic to ROS2 Humble

#include <omp.h>
#include <mutex>
#include <math.h>
#include <thread>
#include <fstream>
#include <csignal>
#include <so3_math.h>
#include <Eigen/Core>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>

// ROS2 includes
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>

#include "IMU_Processing.hpp"
#include "parameters.h"
#include "Estimator.h"

#define MAXN (720000)
#define PUBFRAME_PERIOD (20)

namespace point_lio_unilidar
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class PointLIOComponent : public rclcpp_lifecycle::LifecycleNode
{
public:
    explicit PointLIOComponent(const rclcpp::NodeOptions & options)
        : rclcpp_lifecycle::LifecycleNode("pointlio_mapping", options)
    {
        RCLCPP_INFO(get_logger(), "PointLIOComponent created");
    }

    ~PointLIOComponent()
    {
        if (processing_thread_.joinable()) {
            flg_exit_ = true;
            sig_buffer_.notify_all();
            processing_thread_.join();
        }
    }

    // Lifecycle callbacks
    CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
    CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
    CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
    CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
    // Processing thread main loop
    void processingLoop();
    
    // Callbacks
    void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
    void imu_cbk(const sensor_msgs::msg::Imu::SharedPtr msg_in);
    
    // Helper functions
    void dump_lio_state_to_log(FILE *fp);
    void pointBodyLidarToIMU(PointType const *const pi, PointType *const po);
    void points_cache_collect();
    void lasermap_fov_segment();
    bool sync_packages(MeasureGroup &meas);
    void map_incremental();
    void publish_init_kdtree();
    void publish_frame_world();
    void publish_frame_body();
    template <typename T> void set_posestamp(T &out);
    void publish_odometry();
    void publish_path();

    // ========== Private member variables (formerly globals) ==========
    
    // Threading and synchronization
    std::mutex mtx_buffer_;
    std::condition_variable sig_buffer_;
    std::thread processing_thread_;
    
    // Root directory
    std::string root_dir_;
    
    // Counters and indices
    int feats_down_size_ = 0;
    int time_log_counter_ = 0;
    int scan_count_ = 0;
    int publish_count_ = 0;
    int frame_ct_ = 0;
    int points_cache_size_ = 0;
    
    // Time variables
    double time_update_last_ = 0.0;
    double time_current_ = 0.0;
    double time_predict_last_const_ = 0.0;
    double t_last_ = 0.0;
    
    // IMU processor
    std::shared_ptr<ImuProcess> p_imu_;
    
    // Point cloud preprocessor
    std::shared_ptr<Preprocess> p_pre;
    
    // Flags
    bool init_map_ = false;
    bool flg_first_scan_ = true;
    bool lidar_pushed_ = false;
    bool flg_reset_ = false;
    bool flg_exit_ = false;
    bool Localmap_Initialized_ = false;
    
    // Point cloud for concatenation
    PointCloudXYZI::Ptr ptr_con_;
    
    // Timing arrays
    double T1_[MAXN];
    double s_plot_[MAXN];
    double s_plot2_[MAXN];
    double s_plot3_[MAXN];
    double s_plot11_[MAXN];
    
    // Performance metrics
    double match_time_ = 0;
    double solve_time_ = 0;
    double propag_time_ = 0;
    double update_time_ = 0;
    
    // Boxes to remove
    std::vector<BoxPointType> cub_needrm_;
    
    // Buffers
    std::deque<PointCloudXYZI::Ptr> lidar_buffer_;
    std::deque<double> time_buffer_;
    std::deque<sensor_msgs::msg::Imu::SharedPtr> imu_deque_;
    
    // Point clouds
    PointCloudXYZI::Ptr feats_undistort_;
    PointCloudXYZI::Ptr feats_down_body_space_;
    PointCloudXYZI::Ptr init_feats_world_;
    PointCloudXYZI::Ptr pcl_wait_pub_;
    PointCloudXYZI::Ptr pcl_wait_save_;
    
    // Voxel filters
    pcl::VoxelGrid<PointType> downSizeFilterSurf_;
    pcl::VoxelGrid<PointType> downSizeFilterMap_;
    
    // Euler angles
    V3D euler_cur_;
    
    // Measurement group
    MeasureGroup Measures_;
    
    // IMU messages
    sensor_msgs::msg::Imu imu_last_, imu_next_;
    sensor_msgs::msg::Imu::SharedPtr imu_last_ptr_;
    
    // Path and odometry messages
    nav_msgs::msg::Path path_;
    nav_msgs::msg::Odometry odomAftMapped_;
    geometry_msgs::msg::PoseStamped msg_body_pose_;
    
    // Local map points
    BoxPointType LocalMap_Points_;
    
    // FOV parameters
    double FOV_DEG_;
    double HALF_FOV_COS_;
    const float MOV_THRESHOLD_ = 1.5f;
    
    // Kalman filter matrices
    Eigen::Matrix<double, 24, 24> Q_input_;
    Eigen::Matrix<double, 30, 30> Q_output_;
    
    // Debug file handles
    FILE *fp_;
    std::ofstream fout_out_;
    std::ofstream fout_imu_pbp_;
    
    // ========== ROS2 Publishers/Subscribers/Broadcaster ==========
    
    // Lifecycle publishers
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFullRes_;
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFullRes_body_;
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudEffect_;
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudMap_;
    rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped_;
    rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr pubPath_;
    rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::Marker>::SharedPtr plane_pub_;
    
    // Subscribers
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    
    // TF broadcaster
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

// ============== Lifecycle Callbacks ==============

CallbackReturn PointLIOComponent::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
    RCLCPP_INFO(get_logger(), "Configuring PointLIOComponent...");
    
    // Initialize pointers
    p_imu_ = std::make_shared<ImuProcess>();
    p_imu_->setLogger(get_logger());
    p_pre = std::make_shared<Preprocess>();
    ptr_con_ = std::make_shared<PointCloudXYZI>();
    feats_undistort_ = std::make_shared<PointCloudXYZI>();
    feats_down_body_space_ = std::make_shared<PointCloudXYZI>();
    init_feats_world_ = std::make_shared<PointCloudXYZI>();
    pcl_wait_pub_ = std::make_shared<PointCloudXYZI>(500000, 1);
    pcl_wait_save_ = std::make_shared<PointCloudXYZI>();
    
    // Get root directory
    root_dir_ = std::string(ROOT_DIR);
    
    // Load parameters
    auto node_ptr = std::dynamic_pointer_cast<rclcpp_lifecycle::LifecycleNode>(shared_from_this());
    readParameters(node_ptr);
    RCLCPP_INFO(get_logger(), "lidar_type: %d", lidar_type);
    
    // Initialize path header
    path_.header.stamp = rclcpp::Time(static_cast<int64_t>(lidar_end_time * 1e9));
    path_.header.frame_id = "camera_init";
    
    // Calculate FOV parameters
    FOV_DEG_ = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
    HALF_FOV_COS_ = cos((FOV_DEG_) * 0.5 * PI_M / 180.0);
    
    // Initialize point selection
    memset(point_selected_surf, true, sizeof(point_selected_surf));
    
    // Setup voxel filters
    downSizeFilterSurf_.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
    downSizeFilterMap_.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);
    
    // Setup extrinsics
    Lidar_T_wrt_IMU << VEC_FROM_ARRAY(extrinT);
    Lidar_R_wrt_IMU << MAT_FROM_ARRAY(extrinR);
    
    if (extrinsic_est_en) {
        if (!use_imu_as_input) {
            kf_output.x_.offset_R_L_I = Lidar_R_wrt_IMU;
            kf_output.x_.offset_T_L_I = Lidar_T_wrt_IMU;
        } else {
            kf_input.x_.offset_R_L_I = Lidar_R_wrt_IMU;
            kf_input.x_.offset_T_L_I = Lidar_T_wrt_IMU;
        }
    }
    
    // Setup IMU and preprocessor
    p_imu_->lidar_type = p_pre->lidar_type = lidar_type;
    p_imu_->imu_en = imu_en;
    
    // Initialize Kalman filters
    kf_input.init_dyn_share_modified(get_f_input, df_dx_input, h_model_input);
    kf_output.init_dyn_share_modified_2h(get_f_output, df_dx_output, h_model_output, h_model_IMU_output);
    
    // Set initial covariance for input filter
    Eigen::Matrix<double, 24, 24> P_init = MD(24, 24)::Identity() * 0.01;
    P_init.block<3, 3>(21, 21) = MD(3, 3)::Identity() * 0.0001;
    P_init.block<6, 6>(15, 15) = MD(6, 6)::Identity() * 0.001;
    P_init.block<6, 6>(6, 6) = MD(6, 6)::Identity() * 0.0001;
    kf_input.change_P(P_init);
    
    // Set initial covariance for output filter
    Eigen::Matrix<double, 30, 30> P_init_output = MD(30, 30)::Identity() * 0.01;
    P_init_output.block<3, 3>(21, 21) = MD(3, 3)::Identity() * 0.0001;
    P_init_output.block<6, 6>(6, 6) = MD(6, 6)::Identity() * 0.0001;
    P_init_output.block<6, 6>(24, 24) = MD(6, 6)::Identity() * 0.001;
    kf_input.change_P(P_init);
    kf_output.change_P(P_init_output);
    
    // Get process noise covariances
    Q_input_ = process_noise_cov_input();
    Q_output_ = process_noise_cov_output();
    
    // Open debug log files
    std::string pos_log_dir = root_dir_ + "/Log/pos_log.txt";
    fp_ = fopen(pos_log_dir.c_str(), "w");
    
    fout_out_.open(DEBUG_FILE_DIR("mat_out.txt"), std::ios::out);
    fout_imu_pbp_.open(DEBUG_FILE_DIR("imu_pbp.txt"), std::ios::out);
    if (fout_out_ && fout_imu_pbp_)
        RCLCPP_INFO(get_logger(), "~~~~ %s file opened", ROOT_DIR);
    else
        RCLCPP_WARN(get_logger(), "~~~~ %s doesn't exist", ROOT_DIR);
    
    RCLCPP_INFO(get_logger(), "PointLIOComponent configured successfully");
    return CallbackReturn::SUCCESS;
}

CallbackReturn PointLIOComponent::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
    RCLCPP_INFO(get_logger(), "Activating PointLIOComponent...");
    
    // Create QoS profile for sensor data - best effort for real-time performance
    auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(200000))
        .best_effort()
        .durability_volatile();
    
    auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(100000))
        .best_effort()
        .durability_volatile();
    
    // Create lifecycle publishers
    pubLaserCloudFullRes_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "cloud_registered", pub_qos);
    pubLaserCloudFullRes_body_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "cloud_registered_body", pub_qos);
    pubLaserCloudEffect_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "cloud_effected", pub_qos);
    pubLaserCloudMap_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "laser_map", pub_qos);
    pubOdomAftMapped_ = this->create_publisher<nav_msgs::msg::Odometry>(
        "odom", pub_qos);
    pubPath_ = this->create_publisher<nav_msgs::msg::Path>(
        "path", pub_qos);
    plane_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
        "planner_normal", rclcpp::QoS(1000));
    
    // Create subscribers
    sub_pcl_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        lid_topic, sensor_qos,
        std::bind(&PointLIOComponent::standard_pcl_cbk, this, std::placeholders::_1));
    
    sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, sensor_qos,
        std::bind(&PointLIOComponent::imu_cbk, this, std::placeholders::_1));
    
    // Create TF broadcaster
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(shared_from_this());
    
    // Activate all lifecycle publishers
    pubLaserCloudFullRes_->on_activate();
    pubLaserCloudFullRes_body_->on_activate();
    pubLaserCloudEffect_->on_activate();
    pubLaserCloudMap_->on_activate();
    pubOdomAftMapped_->on_activate();
    pubPath_->on_activate();
    plane_pub_->on_activate();
    
    // Reset exit flag and start processing thread
    flg_exit_ = false;
    processing_thread_ = std::thread(&PointLIOComponent::processingLoop, this);
    
    RCLCPP_INFO(get_logger(), "PointLIOComponent activated successfully");
    return CallbackReturn::SUCCESS;
}

CallbackReturn PointLIOComponent::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
    RCLCPP_INFO(get_logger(), "Deactivating PointLIOComponent...");
    
    // Signal thread to exit
    flg_exit_ = true;
    sig_buffer_.notify_all();
    
    // Wait for thread to finish
    if (processing_thread_.joinable()) {
        processing_thread_.join();
    }
    
    // Deactivate all lifecycle publishers
    pubLaserCloudFullRes_->on_deactivate();
    pubLaserCloudFullRes_body_->on_deactivate();
    pubLaserCloudEffect_->on_deactivate();
    pubLaserCloudMap_->on_deactivate();
    pubOdomAftMapped_->on_deactivate();
    pubPath_->on_deactivate();
    plane_pub_->on_deactivate();
    
    RCLCPP_INFO(get_logger(), "PointLIOComponent deactivated");
    return CallbackReturn::SUCCESS;
}

CallbackReturn PointLIOComponent::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
    RCLCPP_INFO(get_logger(), "Cleaning up PointLIOComponent...");
    
    // Reset publishers
    pubLaserCloudFullRes_.reset();
    pubLaserCloudFullRes_body_.reset();
    pubLaserCloudEffect_.reset();
    pubLaserCloudMap_.reset();
    pubOdomAftMapped_.reset();
    pubPath_.reset();
    plane_pub_.reset();
    
    // Reset subscribers
    sub_pcl_.reset();
    sub_imu_.reset();
    
    // Reset TF broadcaster
    tf_broadcaster_.reset();
    
    // Clear buffers
    lidar_buffer_.clear();
    time_buffer_.clear();
    imu_deque_.clear();
    
    // Reset point clouds
    if (ptr_con_) ptr_con_->clear();
    if (feats_undistort_) feats_undistort_->clear();
    if (init_feats_world_) init_feats_world_->clear();
    if (pcl_wait_pub_) pcl_wait_pub_->clear();
    if (pcl_wait_save_) pcl_wait_save_->clear();
    
    // Clear path
    path_.poses.clear();
    
    // Close log files
    if (fp_) {
        fclose(fp_);
        fp_ = nullptr;
    }
    if (fout_out_.is_open()) fout_out_.close();
    if (fout_imu_pbp_.is_open()) fout_imu_pbp_.close();
    
    // Reset state flags
    init_map_ = false;
    flg_first_scan_ = true;
    lidar_pushed_ = false;
    flg_reset_ = false;
    Localmap_Initialized_ = false;
    
    RCLCPP_INFO(get_logger(), "PointLIOComponent cleaned up");
    return CallbackReturn::SUCCESS;
}

CallbackReturn PointLIOComponent::on_shutdown(const rclcpp_lifecycle::State & /*state*/)
{
    RCLCPP_INFO(get_logger(), "Shutting down PointLIOComponent...");
    
    // Save PCD if enabled
    if (pcl_wait_save_ && pcl_wait_save_->size() > 0 && pcd_save_en) {
        std::string file_name = "scans.pcd";
        std::string all_points_dir = root_dir_ + "PCD/" + file_name;
        RCLCPP_INFO(get_logger(), "Saving map to file: %s", all_points_dir.c_str());
        pcl::PCDWriter pcd_writer;
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_);
    }
    
    // Perform cleanup
    on_cleanup(rclcpp_lifecycle::State());
    
    RCLCPP_INFO(get_logger(), "PointLIOComponent shut down");
    return CallbackReturn::SUCCESS;
}

// ============== Callback Functions ==============

void PointLIOComponent::standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mtx_buffer_);
    
    scan_count_++;
    
    double preprocess_start_time = omp_get_wtime();
    
    double msg_time = rclcpp::Time(msg->header.stamp).seconds();
    
    if (msg_time < last_timestamp_lidar) {
        RCLCPP_ERROR(get_logger(), "lidar loop back, clear buffer");
        return;
    }
    
    last_timestamp_lidar = msg_time;
    
    PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
    PointCloudXYZI::Ptr ptr_div(new PointCloudXYZI());
    
    double time_div = msg_time;
    
    // Convert ROS2 message for preprocessor
    p_pre->process(msg, ptr);
    
    if (cut_frame) {
        sort(ptr->points.begin(), ptr->points.end(), time_list);
        
        for (size_t i = 0; i < ptr->size(); i++) {
            ptr_div->push_back(ptr->points[i]);
            
            if (ptr->points[i].curvature / double(1000) + msg_time - time_div > cut_frame_time_interval) {
                if (ptr_div->size() < 1)
                    continue;
                
                PointCloudXYZI::Ptr ptr_div_i(new PointCloudXYZI());
                *ptr_div_i = *ptr_div;
                
                lidar_buffer_.push_back(ptr_div_i);
                time_buffer_.push_back(time_div);
                time_div += ptr->points[i].curvature / double(1000);
                ptr_div->clear();
            }
        }
        
        if (!ptr_div->empty()) {
            lidar_buffer_.push_back(ptr_div);
            time_buffer_.push_back(time_div);
        }
    }
    else if (con_frame) {
        if (frame_ct_ == 0) {
            time_con = last_timestamp_lidar;
        }
        
        if (frame_ct_ < con_frame_num) {
            for (size_t i = 0; i < ptr->size(); i++) {
                ptr->points[i].curvature += (last_timestamp_lidar - time_con) * 1000;
                ptr_con_->push_back(ptr->points[i]);
            }
            frame_ct_++;
        }
        else {
            PointCloudXYZI::Ptr ptr_con_i(new PointCloudXYZI());
            *ptr_con_i = *ptr_con_;
            lidar_buffer_.push_back(ptr_con_i);
            double time_con_i = time_con;
            time_buffer_.push_back(time_con_i);
            ptr_con_->clear();
            frame_ct_ = 0;
        }
    }
    else {
        lidar_buffer_.emplace_back(ptr);
        time_buffer_.emplace_back(msg_time);
    }
    
    s_plot11_[scan_count_] = omp_get_wtime() - preprocess_start_time;
    sig_buffer_.notify_all();
}

void PointLIOComponent::imu_cbk(const sensor_msgs::msg::Imu::SharedPtr msg_in)
{
    publish_count_++;
    
    auto msg = std::make_shared<sensor_msgs::msg::Imu>(*msg_in);
    
    double original_time = rclcpp::Time(msg_in->header.stamp).seconds();
    msg->header.stamp = rclcpp::Time(static_cast<int64_t>((original_time - time_lag_imu_to_lidar) * 1e9));
    
    double timestamp = rclcpp::Time(msg->header.stamp).seconds();
    
    std::lock_guard<std::mutex> lock(mtx_buffer_);
    
    if (timestamp < last_timestamp_imu) {
        RCLCPP_ERROR(get_logger(), "imu loop back, clear deque");
        return;
    }
    
    imu_deque_.emplace_back(msg);
    last_timestamp_imu = timestamp;
    
    sig_buffer_.notify_all();
}

// ============== Helper Functions ==============

void PointLIOComponent::dump_lio_state_to_log(FILE *fp)
{
    V3D rot_ang;
    if (!use_imu_as_input) {
        rot_ang = SO3ToEuler(kf_output.x_.rot);
    } else {
        rot_ang = SO3ToEuler(kf_input.x_.rot);
    }
    
    fprintf(fp, "%lf ", Measures_.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));
    
    if (use_imu_as_input) {
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.pos(0), kf_input.x_.pos(1), kf_input.x_.pos(2));
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.vel(0), kf_input.x_.vel(1), kf_input.x_.vel(2));
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.bg(0), kf_input.x_.bg(1), kf_input.x_.bg(2));
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.ba(0), kf_input.x_.ba(1), kf_input.x_.ba(2));
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.gravity(0), kf_input.x_.gravity(1), kf_input.x_.gravity(2));
    } else {
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.pos(0), kf_output.x_.pos(1), kf_output.x_.pos(2));
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.vel(0), kf_output.x_.vel(1), kf_output.x_.vel(2));
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.bg(0), kf_output.x_.bg(1), kf_output.x_.bg(2));
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.ba(0), kf_output.x_.ba(1), kf_output.x_.ba(2));
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.gravity(0), kf_output.x_.gravity(1), kf_output.x_.gravity(2));
    }
    fprintf(fp, "\r\n");
    fflush(fp);
}

void PointLIOComponent::pointBodyLidarToIMU(PointType const *const pi, PointType *const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu;
    
    if (extrinsic_est_en) {
        if (!use_imu_as_input) {
            p_body_imu = kf_output.x_.offset_R_L_I.normalized() * p_body_lidar + kf_output.x_.offset_T_L_I;
        } else {
            p_body_imu = kf_input.x_.offset_R_L_I.normalized() * p_body_lidar + kf_input.x_.offset_T_L_I;
        }
    } else {
        p_body_imu = Lidar_R_wrt_IMU * p_body_lidar + Lidar_T_wrt_IMU;
    }
    
    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void PointLIOComponent::points_cache_collect()
{
    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);
    points_cache_size_ = points_history.size();
}

void PointLIOComponent::lasermap_fov_segment()
{
    cub_needrm_.shrink_to_fit();
    
    V3D pos_LiD;
    if (use_imu_as_input) {
        pos_LiD = kf_input.x_.pos + kf_input.x_.rot.normalized() * Lidar_T_wrt_IMU;
    } else {
        pos_LiD = kf_output.x_.pos + kf_output.x_.rot.normalized() * Lidar_T_wrt_IMU;
    }
    
    if (!Localmap_Initialized_) {
        for (int i = 0; i < 3; i++) {
            LocalMap_Points_.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points_.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized_ = true;
        return;
    }
    
    float dist_to_map_edge[3][2];
    bool need_move = false;
    for (int i = 0; i < 3; i++) {
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points_.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points_.vertex_max[i]);
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD_ * DET_RANGE || 
            dist_to_map_edge[i][1] <= MOV_THRESHOLD_ * DET_RANGE)
            need_move = true;
    }
    
    if (!need_move)
        return;
    
    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points_;
    float mov_dist = std::max((cube_len - 2.0 * MOV_THRESHOLD_ * DET_RANGE) * 0.5 * 0.9, 
                              double(DET_RANGE * (MOV_THRESHOLD_ - 1)));
    
    for (int i = 0; i < 3; i++) {
        tmp_boxpoints = LocalMap_Points_;
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD_ * DET_RANGE) {
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points_.vertex_max[i] - mov_dist;
            cub_needrm_.emplace_back(tmp_boxpoints);
        }
        else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD_ * DET_RANGE) {
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points_.vertex_min[i] + mov_dist;
            cub_needrm_.emplace_back(tmp_boxpoints);
        }
    }
    LocalMap_Points_ = New_LocalMap_Points;
    
    points_cache_collect();
    if (cub_needrm_.size() > 0)
        ikdtree.Delete_Point_Boxes(cub_needrm_);
}

bool PointLIOComponent::sync_packages(MeasureGroup &meas)
{
    if (!imu_en) {
        if (!lidar_buffer_.empty()) {
            meas.lidar = lidar_buffer_.front();
            meas.lidar_beg_time = time_buffer_.front();
            time_buffer_.pop_front();
            lidar_buffer_.pop_front();
            
            if (meas.lidar->points.size() < 1) {
                RCLCPP_WARN(get_logger(), "lose lidar");
                return false;
            }
            
            double end_time = meas.lidar->points.back().curvature;
            for (auto pt : meas.lidar->points) {
                if (pt.curvature > end_time) {
                    end_time = pt.curvature;
                }
            }
            lidar_end_time = meas.lidar_beg_time + end_time / double(1000);
            meas.lidar_last_time = lidar_end_time;
            
            return true;
        }
        return false;
    }
    
    if (lidar_buffer_.empty() || imu_deque_.empty()) {
        return false;
    }
    
    // Push a lidar scan
    if (!lidar_pushed_) {
        meas.lidar = lidar_buffer_.front();
        
        if (meas.lidar->points.size() < 1) {
            RCLCPP_WARN(get_logger(), "lose lidar");
            lidar_buffer_.pop_front();
            time_buffer_.pop_front();
            return false;
        }
        
        meas.lidar_beg_time = time_buffer_.front();
        
        double end_time = meas.lidar->points.back().curvature;
        for (auto pt : meas.lidar->points) {
            if (pt.curvature > end_time) {
                end_time = pt.curvature;
            }
        }
        lidar_end_time = meas.lidar_beg_time + end_time / double(1000);
        meas.lidar_last_time = lidar_end_time;
        lidar_pushed_ = true;
    }
    
    if (last_timestamp_imu < lidar_end_time) {
        return false;
    }
    
    // Push imu data
    if (p_imu_->imu_need_init_) {
        double imu_time = rclcpp::Time(imu_deque_.front()->header.stamp).seconds();
        meas.imu.shrink_to_fit();
        while ((!imu_deque_.empty()) && (imu_time < lidar_end_time)) {
            imu_time = rclcpp::Time(imu_deque_.front()->header.stamp).seconds();
            if (imu_time > lidar_end_time)
                break;
            meas.imu.emplace_back(imu_deque_.front());
            imu_last_ = *imu_deque_.front();
            imu_last_ptr_ = imu_deque_.front();
            imu_next_ = *imu_deque_.front();
            imu_deque_.pop_front();
        }
    }
    else if (!init_map_) {
        double imu_time = rclcpp::Time(imu_deque_.front()->header.stamp).seconds();
        meas.imu.shrink_to_fit();
        meas.imu.emplace_back(imu_last_ptr_);
        
        while ((!imu_deque_.empty()) && (imu_time < lidar_end_time)) {
            imu_time = rclcpp::Time(imu_deque_.front()->header.stamp).seconds();
            if (imu_time > lidar_end_time)
                break;
            meas.imu.emplace_back(imu_deque_.front());
            imu_last_ = *imu_deque_.front();
            imu_last_ptr_ = imu_deque_.front();
            imu_next_ = *imu_deque_.front();
            imu_deque_.pop_front();
        }
    }
    
    lidar_buffer_.pop_front();
    time_buffer_.pop_front();
    lidar_pushed_ = false;
    return true;
}

void PointLIOComponent::map_incremental()
{
    PointVector PointToAdd;
    PointVector PointNoNeedDownsample;
    PointToAdd.reserve(feats_down_size_);
    PointNoNeedDownsample.reserve(feats_down_size_);
    
    for (int i = 0; i < feats_down_size_; i++) {
        if (!Nearest_Points[i].empty()) {
            const PointVector &points_near = Nearest_Points[i];
            bool need_add = true;
            PointType mid_point;
            mid_point.x = floor(feats_down_world->points[i].x / filter_size_map_min) * filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.y = floor(feats_down_world->points[i].y / filter_size_map_min) * filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.z = floor(feats_down_world->points[i].z / filter_size_map_min) * filter_size_map_min + 0.5 * filter_size_map_min;
            
            if (fabs(points_near[0].x - mid_point.x) > 1.732 * filter_size_map_min ||
                fabs(points_near[0].y - mid_point.y) > 1.732 * filter_size_map_min ||
                fabs(points_near[0].z - mid_point.z) > 1.732 * filter_size_map_min) {
                PointNoNeedDownsample.emplace_back(feats_down_world->points[i]);
                continue;
            }
            
            for (size_t readd_i = 0; readd_i < points_near.size(); readd_i++) {
                if (fabs(points_near[readd_i].x - mid_point.x) < 0.5 * filter_size_map_min &&
                    fabs(points_near[readd_i].y - mid_point.y) < 0.5 * filter_size_map_min &&
                    fabs(points_near[readd_i].z - mid_point.z) < 0.5 * filter_size_map_min) {
                    need_add = false;
                    break;
                }
            }
            if (need_add)
                PointToAdd.emplace_back(feats_down_world->points[i]);
        }
        else {
            PointNoNeedDownsample.emplace_back(feats_down_world->points[i]);
        }
    }
    ikdtree.Add_Points(PointToAdd, true);
    ikdtree.Add_Points(PointNoNeedDownsample, false);
}

void PointLIOComponent::publish_init_kdtree()
{
    if (!pubLaserCloudMap_->is_activated()) return;
    
    int size_init_ikdtree = ikdtree.size();
    PointCloudXYZI::Ptr laserCloudInit(new PointCloudXYZI(size_init_ikdtree, 1));
    
    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    PointVector().swap(ikdtree.PCL_Storage);
    ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);
    
    laserCloudInit->points = ikdtree.PCL_Storage;
    pcl::toROSMsg(*laserCloudInit, laserCloudmsg);
    
    laserCloudmsg.header.stamp = rclcpp::Time(static_cast<int64_t>(lidar_end_time * 1e9));
    laserCloudmsg.header.frame_id = "camera_init";
    pubLaserCloudMap_->publish(laserCloudmsg);
}

void PointLIOComponent::publish_frame_world()
{
    if (scan_pub_en && pubLaserCloudFullRes_->is_activated()) {
        PointCloudXYZI::Ptr laserCloudFullRes(feats_down_body);
        int size = laserCloudFullRes->points.size();
        
        PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));
        
        for (int i = 0; i < size; i++) {
            laserCloudWorld->points[i].x = feats_down_world->points[i].x;
            laserCloudWorld->points[i].y = feats_down_world->points[i].y;
            laserCloudWorld->points[i].z = feats_down_world->points[i].z;
            laserCloudWorld->points[i].intensity = feats_down_world->points[i].intensity;
        }
        
        sensor_msgs::msg::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        
        laserCloudmsg.header.stamp = rclcpp::Time(static_cast<int64_t>(lidar_end_time * 1e9));
        laserCloudmsg.header.frame_id = "camera_init";
        pubLaserCloudFullRes_->publish(laserCloudmsg);
        publish_count_ -= PUBFRAME_PERIOD;
    }
    
    // Save map if enabled
    if (pcd_save_en) {
        int size = feats_down_world->points.size();
        PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));
        
        for (int i = 0; i < size; i++) {
            laserCloudWorld->points[i].x = feats_down_world->points[i].x;
            laserCloudWorld->points[i].y = feats_down_world->points[i].y;
            laserCloudWorld->points[i].z = feats_down_world->points[i].z;
            laserCloudWorld->points[i].intensity = feats_down_world->points[i].intensity;
        }
        
        *pcl_wait_save_ += *laserCloudWorld;
        
        static int scan_wait_num = 0;
        scan_wait_num++;
        if (pcl_wait_save_->size() > 0 && pcd_save_interval > 0 && scan_wait_num >= pcd_save_interval) {
            pcd_index++;
            std::string all_points_dir = root_dir_ + "PCD/scans_" + std::to_string(pcd_index) + ".pcd";
            pcl::PCDWriter pcd_writer;
            RCLCPP_INFO(get_logger(), "current scan saved to /PCD/%s", all_points_dir.c_str());
            pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_);
            pcl_wait_save_->clear();
            scan_wait_num = 0;
        }
    }
}

void PointLIOComponent::publish_frame_body()
{
    if (!pubLaserCloudFullRes_body_->is_activated()) return;
    
    int size = feats_undistort_->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));
    
    for (int i = 0; i < size; i++) {
        pointBodyLidarToIMU(&feats_undistort_->points[i], &laserCloudIMUBody->points[i]);
    }
    
    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = rclcpp::Time(static_cast<int64_t>(lidar_end_time * 1e9));
    laserCloudmsg.header.frame_id = "body";
    pubLaserCloudFullRes_body_->publish(laserCloudmsg);
    publish_count_ -= PUBFRAME_PERIOD;
}

template <typename T>
void PointLIOComponent::set_posestamp(T &out)
{
    if (!use_imu_as_input) {
        out.position.x = kf_output.x_.pos(0);
        out.position.y = kf_output.x_.pos(1);
        out.position.z = kf_output.x_.pos(2);
        out.orientation.x = kf_output.x_.rot.coeffs()[0];
        out.orientation.y = kf_output.x_.rot.coeffs()[1];
        out.orientation.z = kf_output.x_.rot.coeffs()[2];
        out.orientation.w = kf_output.x_.rot.coeffs()[3];
    } else {
        out.position.x = kf_input.x_.pos(0);
        out.position.y = kf_input.x_.pos(1);
        out.position.z = kf_input.x_.pos(2);
        out.orientation.x = kf_input.x_.rot.coeffs()[0];
        out.orientation.y = kf_input.x_.rot.coeffs()[1];
        out.orientation.z = kf_input.x_.rot.coeffs()[2];
        out.orientation.w = kf_input.x_.rot.coeffs()[3];
    }
}

void PointLIOComponent::publish_odometry()
{
    if (!pubOdomAftMapped_->is_activated()) return;
    
    odomAftMapped_.header.frame_id = "camera_init";
    odomAftMapped_.child_frame_id = "aft_mapped";
    
    if (publish_odometry_without_downsample) {
        odomAftMapped_.header.stamp = rclcpp::Time(static_cast<int64_t>(time_current_ * 1e9));
    } else {
        odomAftMapped_.header.stamp = rclcpp::Time(static_cast<int64_t>(lidar_end_time * 1e9));
    }
    
    set_posestamp(odomAftMapped_.pose.pose);
    pubOdomAftMapped_->publish(odomAftMapped_);
    
    // Broadcast TF
    geometry_msgs::msg::TransformStamped transform;
    transform.header = odomAftMapped_.header;
    transform.child_frame_id = "aft_mapped";
    
    transform.transform.translation.x = odomAftMapped_.pose.pose.position.x;
    transform.transform.translation.y = odomAftMapped_.pose.pose.position.y;
    transform.transform.translation.z = odomAftMapped_.pose.pose.position.z;
    transform.transform.rotation = odomAftMapped_.pose.pose.orientation;
    
    tf_broadcaster_->sendTransform(transform);
}

void PointLIOComponent::publish_path()
{
    if (!pubPath_->is_activated()) return;
    
    set_posestamp(msg_body_pose_.pose);
    msg_body_pose_.header.stamp = rclcpp::Time(static_cast<int64_t>(lidar_end_time * 1e9));
    msg_body_pose_.header.frame_id = "camera_init";
    
    path_.poses.emplace_back(msg_body_pose_);
    pubPath_->publish(path_);
}

// ============== Main Processing Loop ==============

void PointLIOComponent::processingLoop()
{
    RCLCPP_INFO(get_logger(), "Processing loop started");
    
    int frame_num = 0;
    double aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0;
    double aver_time_solve = 0, aver_time_propag = 0;
    
    rclcpp::Rate rate(5000);
    
    while (!flg_exit_ && rclcpp::ok()) {
        // Process pending callbacks
        rclcpp::spin_some(get_node_base_interface());
        
        // Try to sync packages
        {
            std::unique_lock<std::mutex> lock(mtx_buffer_);
            if (!sync_packages(Measures_)) {
                lock.unlock();
                rate.sleep();
                continue;
            }
        }
        
        if (flg_first_scan_) {
            first_lidar_time = Measures_.lidar_beg_time;
            flg_first_scan_ = false;
            RCLCPP_INFO(get_logger(), "first lidar time %f", first_lidar_time);
        }
        
        if (flg_reset_) {
            RCLCPP_WARN(get_logger(), "reset when rosbag play back");
            p_imu_->Reset();
            flg_reset_ = false;
            continue;
        }
        
        double t0, t1, t2, t3, t5;
        match_time_ = 0;
        solve_time_ = 0;
        propag_time_ = 0;
        update_time_ = 0;
        t0 = omp_get_wtime();
        
        p_imu_->Process(Measures_, feats_undistort_);
        
        if (feats_undistort_->empty() || feats_undistort_ == nullptr) {
            continue;
        }
        
        if (imu_en) {
            if (!p_imu_->gravity_align_) {
                while (Measures_.lidar_beg_time > rclcpp::Time(imu_next_.header.stamp).seconds()) {
                    imu_last_ = imu_next_;
                    imu_next_ = *imu_deque_.front();
                    imu_deque_.pop_front();
                }
                
                if (non_station_start) {
                    state_in.gravity << VEC_FROM_ARRAY(gravity_init);
                    state_out.gravity << VEC_FROM_ARRAY(gravity_init);
                    state_out.acc << VEC_FROM_ARRAY(gravity_init);
                    state_out.acc *= -1;
                } else {
                    state_in.gravity = -1 * p_imu_->mean_acc * G_m_s2 / acc_norm;
                    state_out.gravity = -1 * p_imu_->mean_acc * G_m_s2 / acc_norm;
                    state_out.acc = p_imu_->mean_acc * G_m_s2 / acc_norm;
                }
                
                if (gravity_align) {
                    Eigen::Matrix3d rot_init;
                    p_imu_->gravity_ << VEC_FROM_ARRAY(gravity);
                    p_imu_->Set_init(state_in.gravity, rot_init);
                    state_in.gravity = state_out.gravity = p_imu_->gravity_;
                    state_in.rot = state_out.rot = rot_init;
                    state_in.rot.normalize();
                    state_out.rot.normalize();
                    state_out.acc = -rot_init.transpose() * state_out.gravity;
                }
                
                kf_input.change_x(state_in);
                kf_output.change_x(state_out);
            }
        } else {
            if (!p_imu_->gravity_align_) {
                state_in.gravity << VEC_FROM_ARRAY(gravity_init);
                state_out.gravity << VEC_FROM_ARRAY(gravity_init);
                state_out.acc << VEC_FROM_ARRAY(gravity_init);
                state_out.acc *= -1;
            }
        }
        
        // Segment the map in lidar FOV
        lasermap_fov_segment();
        
        t1 = omp_get_wtime();
        
        if (space_down_sample) {
            downSizeFilterSurf_.setInputCloud(feats_undistort_);
            downSizeFilterSurf_.filter(*feats_down_body);
            sort(feats_down_body->points.begin(), feats_down_body->points.end(), time_list);
        } else {
            feats_down_body = Measures_.lidar;
            sort(feats_down_body->points.begin(), feats_down_body->points.end(), time_list);
        }
        
        time_seq = time_compressing<int>(feats_down_body);
        feats_down_size_ = feats_down_body->points.size();
        
        // Initialize the map kdtree
        if (!init_map_) {
            if (ikdtree.Root_Node == nullptr) {
                ikdtree.set_downsample_param(filter_size_map_min);
            }
            
            feats_down_world->resize(feats_down_size_);
            for (int i = 0; i < feats_down_size_; i++) {
                pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
            }
            
            for (size_t i = 0; i < feats_down_world->size(); i++) {
                init_feats_world_->points.emplace_back(feats_down_world->points[i]);
            }
            
            if (static_cast<int>(init_feats_world_->size()) < init_map_size)
                continue;
            
            ikdtree.Build(init_feats_world_->points);
            init_map_ = true;
            
            publish_init_kdtree();
            continue;
        }
        
        // ICP and Kalman filter update
        normvec->resize(feats_down_size_);
        feats_down_world->resize(feats_down_size_);
        Nearest_Points.resize(feats_down_size_);
        
        t2 = omp_get_wtime();
        
        // Iterated state estimation
        crossmat_list.reserve(feats_down_size_);
        pbody_list.reserve(feats_down_size_);
        
        for (size_t i = 0; i < feats_down_body->size(); i++) {
            V3D point_this(feats_down_body->points[i].x,
                          feats_down_body->points[i].y,
                          feats_down_body->points[i].z);
            pbody_list[i] = point_this;
            
            if (extrinsic_est_en) {
                if (!use_imu_as_input) {
                    point_this = kf_output.x_.offset_R_L_I.normalized() * point_this + kf_output.x_.offset_T_L_I;
                } else {
                    point_this = kf_input.x_.offset_R_L_I.normalized() * point_this + kf_input.x_.offset_T_L_I;
                }
            } else {
                point_this = Lidar_R_wrt_IMU * point_this + Lidar_T_wrt_IMU;
            }
            
            M3D point_crossmat;
            point_crossmat << SKEW_SYM_MATRX(point_this);
            crossmat_list[i] = point_crossmat;
        }
        
        if (!use_imu_as_input) {
            bool imu_upda_cov = false;
            effct_feat_num = 0;
            
            double pcl_beg_time = Measures_.lidar_beg_time;
            idx = -1;
            
            for (k = 0; k < static_cast<int>(time_seq.size()); k++) {
                PointType &point_body = feats_down_body->points[idx + time_seq[k]];
                time_current_ = point_body.curvature / 1000.0 + pcl_beg_time;
                
                if (is_first_frame) {
                    if (imu_en) {
                        while (time_current_ > rclcpp::Time(imu_next_.header.stamp).seconds()) {
                            imu_last_ = imu_next_;
                            imu_next_ = *imu_deque_.front();
                            imu_deque_.pop_front();
                        }
                        
                        angvel_avr << imu_last_.angular_velocity.x, imu_last_.angular_velocity.y, imu_last_.angular_velocity.z;
                        acc_avr << imu_last_.linear_acceleration.x, imu_last_.linear_acceleration.y, imu_last_.linear_acceleration.z;
                    }
                    is_first_frame = false;
                    imu_upda_cov = true;
                    time_update_last_ = time_current_;
                    time_predict_last_const_ = time_current_;
                }
                
                if (imu_en) {
                    bool imu_comes = time_current_ > rclcpp::Time(imu_next_.header.stamp).seconds();
                    while (imu_comes) {
                        imu_upda_cov = true;
                        angvel_avr << imu_next_.angular_velocity.x, imu_next_.angular_velocity.y, imu_next_.angular_velocity.z;
                        acc_avr << imu_next_.linear_acceleration.x, imu_next_.linear_acceleration.y, imu_next_.linear_acceleration.z;
                        
                        imu_last_ = imu_next_;
                        imu_next_ = *imu_deque_.front();
                        imu_deque_.pop_front();
                        double dt = rclcpp::Time(imu_last_.header.stamp).seconds() - time_predict_last_const_;
                        kf_output.predict(dt, Q_output_, input_in, true, false);
                        time_predict_last_const_ = rclcpp::Time(imu_last_.header.stamp).seconds();
                        imu_comes = time_current_ > rclcpp::Time(imu_next_.header.stamp).seconds();
                        
                        {
                            double dt_cov = rclcpp::Time(imu_last_.header.stamp).seconds() - time_update_last_;
                            if (dt_cov > 0.0) {
                                time_update_last_ = rclcpp::Time(imu_last_.header.stamp).seconds();
                                double propag_imu_start = omp_get_wtime();
                                kf_output.predict(dt_cov, Q_output_, input_in, false, true);
                                propag_time_ += omp_get_wtime() - propag_imu_start;
                                double solve_imu_start = omp_get_wtime();
                                kf_output.update_iterated_dyn_share_IMU();
                                solve_time_ += omp_get_wtime() - solve_imu_start;
                            }
                        }
                    }
                }
                
                double dt = time_current_ - time_predict_last_const_;
                double propag_state_start = omp_get_wtime();
                if (!prop_at_freq_of_imu) {
                    double dt_cov = time_current_ - time_update_last_;
                    if (dt_cov > 0.0) {
                        kf_output.predict(dt_cov, Q_output_, input_in, false, true);
                        time_update_last_ = time_current_;
                    }
                }
                kf_output.predict(dt, Q_output_, input_in, true, false);
                propag_time_ += omp_get_wtime() - propag_state_start;
                time_predict_last_const_ = time_current_;
                
                double t_update_start = omp_get_wtime();
                
                if (feats_down_size_ < 1) {
                    RCLCPP_WARN(get_logger(), "No point, skip this scan!");
                    idx += time_seq[k];
                    continue;
                }
                
                if (!kf_output.update_iterated_dyn_share_modified()) {
                    idx = idx + time_seq[k];
                    continue;
                }
                
                if (prop_at_freq_of_imu) {
                    double dt_cov = time_current_ - time_update_last_;
                    if (!imu_en && (dt_cov >= imu_time_inte)) {
                        double propag_cov_start = omp_get_wtime();
                        kf_output.predict(dt_cov, Q_output_, input_in, false, true);
                        imu_upda_cov = false;
                        time_update_last_ = time_current_;
                        propag_time_ += omp_get_wtime() - propag_cov_start;
                    }
                }
                
                double solve_start = omp_get_wtime();
                
                if (publish_odometry_without_downsample) {
                    publish_odometry();
                    if (runtime_pos_log) {
                        state_out = kf_output.x_;
                        euler_cur_ = SO3ToEuler(state_out.rot);
                        fout_out_ << std::setw(20) << Measures_.lidar_beg_time - first_lidar_time << " "
                                  << euler_cur_.transpose() << " " << state_out.pos.transpose() << " "
                                  << state_out.vel.transpose() << " " << state_out.omg.transpose() << " "
                                  << state_out.acc.transpose() << " " << state_out.gravity.transpose() << " "
                                  << state_out.bg.transpose() << " " << state_out.ba.transpose() << " "
                                  << feats_undistort_->points.size() << std::endl;
                    }
                }
                
                for (int j = 0; j < time_seq[k]; j++) {
                    PointType &point_body_j = feats_down_body->points[idx + j + 1];
                    PointType &point_world_j = feats_down_world->points[idx + j + 1];
                    pointBodyToWorld(&point_body_j, &point_world_j);
                }
                
                solve_time_ += omp_get_wtime() - solve_start;
                update_time_ += omp_get_wtime() - t_update_start;
                idx += time_seq[k];
            }
        } else {
            // use_imu_as_input == true
            bool imu_prop_cov = false;
            effct_feat_num = 0;
            
            double pcl_beg_time = Measures_.lidar_beg_time;
            idx = -1;
            
            for (k = 0; k < static_cast<int>(time_seq.size()); k++) {
                PointType &point_body = feats_down_body->points[idx + time_seq[k]];
                time_current_ = point_body.curvature / 1000.0 + pcl_beg_time;
                
                if (is_first_frame) {
                    while (time_current_ > rclcpp::Time(imu_next_.header.stamp).seconds()) {
                        imu_last_ = imu_next_;
                        imu_next_ = *imu_deque_.front();
                        imu_deque_.pop_front();
                    }
                    imu_prop_cov = true;
                    is_first_frame = false;
                    t_last_ = time_current_;
                    time_update_last_ = time_current_;
                    
                    input_in.gyro << imu_last_.angular_velocity.x,
                                     imu_last_.angular_velocity.y,
                                     imu_last_.angular_velocity.z;
                    input_in.acc << imu_last_.linear_acceleration.x,
                                    imu_last_.linear_acceleration.y,
                                    imu_last_.linear_acceleration.z;
                    input_in.acc = input_in.acc * G_m_s2 / acc_norm;
                }
                
                while (time_current_ > rclcpp::Time(imu_next_.header.stamp).seconds()) {
                    imu_last_ = imu_next_;
                    imu_next_ = *imu_deque_.front();
                    imu_deque_.pop_front();
                    input_in.gyro << imu_last_.angular_velocity.x, imu_last_.angular_velocity.y, imu_last_.angular_velocity.z;
                    input_in.acc << imu_last_.linear_acceleration.x, imu_last_.linear_acceleration.y, imu_last_.linear_acceleration.z;
                    input_in.acc = input_in.acc * G_m_s2 / acc_norm;
                    double dt = rclcpp::Time(imu_last_.header.stamp).seconds() - t_last_;
                    
                    double dt_cov = rclcpp::Time(imu_last_.header.stamp).seconds() - time_update_last_;
                    if (dt_cov > 0.0) {
                        kf_input.predict(dt_cov, Q_input_, input_in, false, true);
                        time_update_last_ = rclcpp::Time(imu_last_.header.stamp).seconds();
                    }
                    kf_input.predict(dt, Q_input_, input_in, true, false);
                    t_last_ = rclcpp::Time(imu_last_.header.stamp).seconds();
                    imu_prop_cov = true;
                }
                
                double dt = time_current_ - t_last_;
                t_last_ = time_current_;
                double propag_start = omp_get_wtime();
                
                if (!prop_at_freq_of_imu) {
                    double dt_cov = time_current_ - time_update_last_;
                    if (dt_cov > 0.0) {
                        kf_input.predict(dt_cov, Q_input_, input_in, false, true);
                        time_update_last_ = time_current_;
                    }
                }
                kf_input.predict(dt, Q_input_, input_in, true, false);
                propag_time_ += omp_get_wtime() - propag_start;
                
                double t_update_start = omp_get_wtime();
                
                if (feats_down_size_ < 1) {
                    RCLCPP_WARN(get_logger(), "No point, skip this scan!");
                    idx += time_seq[k];
                    continue;
                }
                
                if (!kf_input.update_iterated_dyn_share_modified()) {
                    idx = idx + time_seq[k];
                    continue;
                }
                
                double solve_start = omp_get_wtime();
                
                if (publish_odometry_without_downsample) {
                    publish_odometry();
                    if (runtime_pos_log) {
                        state_in = kf_input.x_;
                        euler_cur_ = SO3ToEuler(state_in.rot);
                        fout_out_ << std::setw(20) << Measures_.lidar_beg_time - first_lidar_time << " "
                                  << euler_cur_.transpose() << " " << state_in.pos.transpose() << " "
                                  << state_in.vel.transpose() << " " << state_in.bg.transpose() << " "
                                  << state_in.ba.transpose() << " " << state_in.gravity.transpose() << " "
                                  << feats_undistort_->points.size() << std::endl;
                    }
                }
                
                for (int j = 0; j < time_seq[k]; j++) {
                    PointType &point_body_j = feats_down_body->points[idx + j + 1];
                    PointType &point_world_j = feats_down_world->points[idx + j + 1];
                    pointBodyToWorld(&point_body_j, &point_world_j);
                }
                
                solve_time_ += omp_get_wtime() - solve_start;
                update_time_ += omp_get_wtime() - t_update_start;
                idx = idx + time_seq[k];
            }
        }
        
        // Publish odometry downsample
        if (!publish_odometry_without_downsample) {
            publish_odometry();
        }
        
        // Add the feature points to map kdtree
        t3 = omp_get_wtime();
        
        if (feats_down_size_ > 4) {
            map_incremental();
        }
        
        t5 = omp_get_wtime();
        
        // Publish points
        if (path_en)
            publish_path();
        
        if (scan_pub_en || pcd_save_en)
            publish_frame_world();
        
        if (scan_pub_en && scan_body_pub_en)
            publish_frame_body();
        
        // Debug variables logging
        if (runtime_pos_log) {
            frame_num++;
            aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
            aver_time_icp = aver_time_icp * (frame_num - 1) / frame_num + update_time_ / frame_num;
            aver_time_match = aver_time_match * (frame_num - 1) / frame_num + match_time_ / frame_num;
            aver_time_solve = aver_time_solve * (frame_num - 1) / frame_num + solve_time_ / frame_num;
            aver_time_propag = aver_time_propag * (frame_num - 1) / frame_num + propag_time_ / frame_num;
            
            T1_[time_log_counter_] = Measures_.lidar_beg_time;
            s_plot_[time_log_counter_] = t5 - t0;
            s_plot2_[time_log_counter_] = feats_undistort_->points.size();
            s_plot3_[time_log_counter_] = aver_time_consu;
            time_log_counter_++;
            
            RCLCPP_INFO(get_logger(), 
                "[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f ave ICP: %0.6f map incre: %0.6f ave total: %0.6f icp: %0.6f propogate: %0.6f",
                t1 - t0, aver_time_match, aver_time_solve, t3 - t1, t5 - t3, aver_time_consu, aver_time_icp, aver_time_propag);
            
            if (!publish_odometry_without_downsample) {
                if (!use_imu_as_input) {
                    state_out = kf_output.x_;
                    euler_cur_ = SO3ToEuler(state_out.rot);
                    fout_out_ << std::setw(20) << Measures_.lidar_beg_time - first_lidar_time << " "
                              << euler_cur_.transpose() << " " << state_out.pos.transpose() << " "
                              << state_out.vel.transpose() << " " << state_out.omg.transpose() << " "
                              << state_out.acc.transpose() << " " << state_out.gravity.transpose() << " "
                              << state_out.bg.transpose() << " " << state_out.ba.transpose() << " "
                              << feats_undistort_->points.size() << std::endl;
                } else {
                    state_in = kf_input.x_;
                    euler_cur_ = SO3ToEuler(state_in.rot);
                    fout_out_ << std::setw(20) << Measures_.lidar_beg_time - first_lidar_time << " "
                              << euler_cur_.transpose() << " " << state_in.pos.transpose() << " "
                              << state_in.vel.transpose() << " " << state_in.bg.transpose() << " "
                              << state_in.ba.transpose() << " " << state_in.gravity.transpose() << " "
                              << feats_undistort_->points.size() << std::endl;
                }
            }
            dump_lio_state_to_log(fp_);
        }
        
        rate.sleep();
    }
    
    RCLCPP_INFO(get_logger(), "Processing loop ended");
}

}  // namespace point_lio_unilidar

// Register the component
RCLCPP_COMPONENTS_REGISTER_NODE(point_lio_unilidar::PointLIOComponent)
