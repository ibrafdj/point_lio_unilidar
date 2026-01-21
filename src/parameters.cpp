// Point-LIO ROS2 Parameters Implementation
#include "parameters.h"

bool is_first_frame = true;

double lidar_end_time = 0.0;
double first_lidar_time = 0.0;
double time_con = 0.0;

double last_timestamp_lidar = -1.0;
double last_timestamp_imu = -1.0;

int pcd_index = 0;

std::string lid_topic;
std::string imu_topic;

bool prop_at_freq_of_imu;
bool check_satu;
bool con_frame;
bool cut_frame;

bool use_imu_as_input;
bool space_down_sample;
bool publish_odometry_without_downsample;

int init_map_size;
int con_frame_num;

double match_s;
double satu_acc;
double satu_gyro;
double cut_frame_time_interval;

float plane_thr;

double filter_size_surf_min;
double filter_size_map_min;
double fov_deg;

double cube_len;
float DET_RANGE;

bool imu_en;
bool gravity_align;
bool non_station_start;

double imu_time_inte;

double laser_point_cov;
double acc_norm;

double vel_cov;
double acc_cov_input;
double gyr_cov_input;

double gyr_cov_output;
double acc_cov_output;
double b_gyr_cov;
double b_acc_cov;

double imu_meas_acc_cov;
double imu_meas_omg_cov;

int lidar_type;
int pcd_save_interval;

std::vector<double> gravity_init;
std::vector<double> gravity;

std::vector<double> extrinT;
std::vector<double> extrinR;

bool runtime_pos_log;
bool pcd_save_en;
bool path_en;
bool extrinsic_est_en = true;

bool scan_pub_en;
bool scan_body_pub_en;

std::shared_ptr<Preprocess> p_pre;
double time_lag_imu_to_lidar = 0.0;

// Helper function to declare and get parameter
template<typename T>
T declare_and_get(rclcpp_lifecycle::LifecycleNode::SharedPtr node, 
                  const std::string& name, const T& default_value)
{
    node->declare_parameter<T>(name, default_value);
    return node->get_parameter(name).get_value<T>();
}

void readParameters(rclcpp_lifecycle::LifecycleNode::SharedPtr node)
{
    p_pre.reset(new Preprocess());
    
    // Basic algorithm parameters
    prop_at_freq_of_imu = declare_and_get<bool>(node, "prop_at_freq_of_imu", true);
    use_imu_as_input = declare_and_get<bool>(node, "use_imu_as_input", true);
    check_satu = declare_and_get<bool>(node, "check_satu", true);
    init_map_size = declare_and_get<int>(node, "init_map_size", 100);
    space_down_sample = declare_and_get<bool>(node, "space_down_sample", true);
    
    // Mapping parameters
    satu_acc = declare_and_get<double>(node, "mapping.satu_acc", 3.0);
    satu_gyro = declare_and_get<double>(node, "mapping.satu_gyro", 35.0);
    acc_norm = declare_and_get<double>(node, "mapping.acc_norm", 1.0);
    plane_thr = static_cast<float>(declare_and_get<double>(node, "mapping.plane_thr", 0.05));
    
    // Point filter
    p_pre->point_filter_num = declare_and_get<int>(node, "point_filter_num", 2);
    
    // Common parameters - topics with defaults for Livox compatibility
    lid_topic = declare_and_get<std::string>(node, "common.lid_topic", "/livox/lidar");
    imu_topic = declare_and_get<std::string>(node, "common.imu_topic", "/livox/imu");
    
    // Frame processing modes
    con_frame = declare_and_get<bool>(node, "common.con_frame", false);
    con_frame_num = declare_and_get<int>(node, "common.con_frame_num", 1);
    cut_frame = declare_and_get<bool>(node, "common.cut_frame", false);
    cut_frame_time_interval = declare_and_get<double>(node, "common.cut_frame_time_interval", 0.1);
    time_lag_imu_to_lidar = declare_and_get<double>(node, "common.time_lag_imu_to_lidar", 0.0);
    
    // Filter sizes
    filter_size_surf_min = declare_and_get<double>(node, "filter_size_surf", 0.5);
    filter_size_map_min = declare_and_get<double>(node, "filter_size_map", 0.5);
    cube_len = declare_and_get<double>(node, "cube_side_length", 200.0);
    
    // Detection range and FOV
    DET_RANGE = static_cast<float>(declare_and_get<double>(node, "mapping.det_range", 300.0));
    fov_deg = declare_and_get<double>(node, "mapping.fov_degree", 180.0);
    
    // IMU settings
    imu_en = declare_and_get<bool>(node, "mapping.imu_en", true);
    non_station_start = declare_and_get<bool>(node, "mapping.start_in_aggressive_motion", false);
    extrinsic_est_en = declare_and_get<bool>(node, "mapping.extrinsic_est_en", true);
    imu_time_inte = declare_and_get<double>(node, "mapping.imu_time_inte", 0.005);
    
    // Covariance parameters
    laser_point_cov = declare_and_get<double>(node, "mapping.lidar_meas_cov", 0.1);
    acc_cov_input = declare_and_get<double>(node, "mapping.acc_cov_input", 0.1);
    vel_cov = declare_and_get<double>(node, "mapping.vel_cov", 20.0);
    gyr_cov_input = declare_and_get<double>(node, "mapping.gyr_cov_input", 0.1);
    gyr_cov_output = declare_and_get<double>(node, "mapping.gyr_cov_output", 0.1);
    acc_cov_output = declare_and_get<double>(node, "mapping.acc_cov_output", 0.1);
    b_gyr_cov = declare_and_get<double>(node, "mapping.b_gyr_cov", 0.0001);
    b_acc_cov = declare_and_get<double>(node, "mapping.b_acc_cov", 0.0001);
    imu_meas_acc_cov = declare_and_get<double>(node, "mapping.imu_meas_acc_cov", 0.1);
    imu_meas_omg_cov = declare_and_get<double>(node, "mapping.imu_meas_omg_cov", 0.1);
    
    // Preprocessing
    p_pre->blind = declare_and_get<double>(node, "preprocess.blind", 1.0);
    lidar_type = declare_and_get<int>(node, "preprocess.lidar_type", 1);
    p_pre->N_SCANS = declare_and_get<int>(node, "preprocess.scan_line", 16);
    p_pre->SCAN_RATE = declare_and_get<int>(node, "preprocess.scan_rate", 10);
    p_pre->time_unit = declare_and_get<int>(node, "preprocess.timestamp_unit", 1);
    
    // Matching and gravity
    match_s = declare_and_get<double>(node, "mapping.match_s", 81.0);
    gravity_align = declare_and_get<bool>(node, "mapping.gravity_align", true);
    
    // Vector parameters need special handling
    std::vector<double> default_gravity = {0.0, 0.0, -9.81};
    gravity = declare_and_get<std::vector<double>>(node, "mapping.gravity", default_gravity);
    gravity_init = declare_and_get<std::vector<double>>(node, "mapping.gravity_init", default_gravity);
    
    std::vector<double> default_extrinT = {0.0, 0.0, 0.0};
    std::vector<double> default_extrinR = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    extrinT = declare_and_get<std::vector<double>>(node, "mapping.extrinsic_T", default_extrinT);
    extrinR = declare_and_get<std::vector<double>>(node, "mapping.extrinsic_R", default_extrinR);
    
    // Odometry publishing
    publish_odometry_without_downsample = declare_and_get<bool>(node, "odometry.publish_odometry_without_downsample", false);
    
    // Publishing options
    path_en = declare_and_get<bool>(node, "publish.path_en", true);
    scan_pub_en = declare_and_get<bool>(node, "publish.scan_publish_en", true);
    scan_body_pub_en = declare_and_get<bool>(node, "publish.scan_bodyframe_pub_en", true);
    
    // Logging and saving
    runtime_pos_log = declare_and_get<bool>(node, "runtime_pos_log_enable", false);
    pcd_save_en = declare_and_get<bool>(node, "pcd_save.pcd_save_en", false);
    pcd_save_interval = declare_and_get<int>(node, "pcd_save.interval", -1);
}
