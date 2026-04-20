#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <exception>
#include <memory>
#include <mutex>
#include <thread>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

#ifdef HAVE_UNITREE_GO_MSG
#include "unitree_go_msg/msg/low_cmd.hpp"
#else
namespace unitree_go_msg
{
namespace msg
{
struct MotorCmd
{
  double q = 0.0;
  double dq = 0.0;
  double kp = 0.0;
  double kd = 0.0;
  double tau = 0.0;
};

struct LowCmd
{
  std::array<MotorCmd, 20> motor_cmd;
};
}  // namespace msg
}  // namespace unitree_go_msg
#endif

namespace g1_mujoco_bridge
{

class G1MujocoBridge : public rclcpp::Node
{
public:
  G1MujocoBridge()
  : Node("g1_mujoco_bridge"),
    running_(true),
    target_linear_x_(0.0),
    target_angular_z_(0.0),
    hip_kp_current_(60.0),
    sim_linear_x_(0.0),
    sim_angular_z_(0.0),
    sim_yaw_(0.0),
    sim_accel_x_(0.0),
    bridge_start_tp_(std::chrono::steady_clock::now())
  {
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel",
      rclcpp::QoS(20),
      std::bind(&G1MujocoBridge::cmd_vel_callback_, this, std::placeholders::_1));

    emergency_stop_sub_ = this->create_subscription<std_msgs::msg::Empty>(
      "/g1/emergency_stop",
      rclcpp::QoS(10),
      std::bind(&G1MujocoBridge::emergency_stop_callback_, this, std::placeholders::_1));

    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(
      "/imu/data",
      rclcpp::SensorDataQoS());

    low_cmd_debug_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/g1_mujoco/low_cmd_debug",
      rclcpp::QoS(20));

    imu_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(10),
      std::bind(&G1MujocoBridge::publish_imu_callback_, this));

    last_auto_tune_tp_ = std::chrono::steady_clock::now() - std::chrono::seconds(1);

    sim_thread_ = std::thread(&G1MujocoBridge::simulation_loop_, this);

    RCLCPP_INFO(this->get_logger(), "Node g1_mujoco_bridge da khoi dong");
    RCLCPP_INFO(this->get_logger(), "So do: /cmd_vel (Twist) -> LowCmd -> MuJoCo(mock) -> /imu/data (Imu)");
  }

  ~G1MujocoBridge()
  {
    running_ = false;
    if (sim_thread_.joinable()) {
      sim_thread_.join();
    }
  }

private:
  struct SimSnapshot
  {
    double linear_x = 0.0;
    double angular_z = 0.0;
    double yaw = 0.0;
    double accel_x = 0.0;
  };

  void cmd_vel_callback_(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (emergency_stop_active_) {
      return;
    }

    target_linear_x_ = msg->linear.x;
    target_angular_z_ = msg->angular.z;
  }

  void emergency_stop_callback_(const std_msgs::msg::Empty::SharedPtr /*msg*/)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);

    emergency_stop_active_ = true;
    target_linear_x_ = 0.0;
    target_angular_z_ = 0.0;

    RCLCPP_ERROR(
      this->get_logger(),
      "EMERGENCY STOP kich hoat! Dat vx=0, wz=0 va chuyen sang tu the ngoi bet an toan.");
  }

  unitree_go_msg::msg::LowCmd map_cmd_vel_to_lowcmd_(double linear_x, double angular_z)
  {
    (void)linear_x;
    (void)angular_z;

    unitree_go_msg::msg::LowCmd low_cmd;

    // -------------------------------------------------------------------------
    // GIAI THICH ANH XA JOINT (Joint mapping) CHI TIET:
    //
    // Muc tieu: Chuyen /cmd_vel (linear.x, angular.z) thanh bo lenh joint level
    // de bo mo phong MuJoCo nhan duoc lenh giong kieu LowCmd cua Unitree.
    //
    // Gia su mo hinh G1 trong MuJoCo co 8 khop chan chinh can tac dong truc tiep:
    //   - Chan trai:
    //       + Joint 0: hip_pitch_left   (dua chan ra truoc/sau)
    //       + Joint 1: knee_left        (co/duoi goi)
    //       + Joint 2: ankle_pitch_left (on dinh tiep dat)
    //       + Joint 6: hip_roll_left    (dang/khép chan theo phuong ngang)
    //   - Chan phai:
    //       + Joint 3: hip_pitch_right
    //       + Joint 4: knee_right
    //       + Joint 5: ankle_pitch_right
    //       + Joint 7: hip_roll_right
    //
    // Nguyen ly mapping don gian cho simulation:
    //   1) linear.x dieu khien bien do buoc (stride command) tren 2 hip_pitch.
    //      - linear.x > 0: robot buoc tien, hip trai/phai dao nguoc pha.
    //      - linear.x < 0: robot buoc lui, chieu dao bi dao nguoc.
    //   2) angular.z dieu khien chenh lech giua ben trai va ben phai de quay than.
    //      - angular.z > 0: quay trai (tang tau ben trai, giam ben phai).
    //      - angular.z < 0: quay phai.
    //   3) knee va ankle dat gia tri q trung tinh + do cung kp/kd de giu tu the.
    //
    // Luu y: Day la mapping mo phong MUC TOI THIEU de cau noi cmd_vel -> LowCmd.
    // Khi tich hop Unitree SDK v2 that, can thay bang bang mapping dung theo URDF/SDK
    // cua G1 va bo dieu khien quy dao buoc day du.
    // -------------------------------------------------------------------------

    constexpr double k_hip_pitch_target = 0.25;
    constexpr double k_knee_target = -0.60;
    constexpr double k_ankle_target = 0.35;
    constexpr double k_kp_hip_fixed = 60.0;
    constexpr double k_kp_knee_default = 60.0;
    constexpr double k_kp_ankle_default = 80.0;
    constexpr double k_kp_hip_roll_default = 60.0;
    constexpr double k_kd_leg = 4.0;
    constexpr double k_kd_ankle = 5.0;
    constexpr double k_shoulder_pitch_forward = 0.8;
    constexpr double k_kp_shoulder = 50.0;
    constexpr double k_kd_shoulder = 2.0;

    hip_kp_current_ = k_kp_hip_fixed;

    // Che do dung yen noi sinh: bo qua cmd_vel, ep truc tiep bo thong so Vang.
    double hip_left_cmd = k_hip_pitch_target;
    double hip_right_cmd = k_hip_pitch_target;
    double knee_left_cmd = k_knee_target;
    double knee_right_cmd = k_knee_target;
    double ankle_left_cmd = k_ankle_target;
    double ankle_right_cmd = k_ankle_target;
    double hip_roll_left_cmd = 0.10;
    double hip_roll_right_cmd = -0.10;
    double knee_kp = k_kp_knee_default;
    double ankle_kp = k_kp_ankle_default;
    double hip_roll_kp = k_kp_hip_roll_default;

    if (emergency_stop_active_) {
      // "Nut do" khan cap: bo qua lenh di chuyen, ha robot ngoi bet voi 2 goi gap toi da.
      // Gia tri q phu thuoc mo hinh, o day chon muc gap lon cho simulation de tao tu the ngoi.
      hip_left_cmd = 0.0;
      hip_right_cmd = 0.0;
      knee_left_cmd = 1.35;
      knee_right_cmd = 1.35;
      ankle_left_cmd = -0.45;
      ankle_right_cmd = -0.45;
      hip_roll_left_cmd = 0.10;
      hip_roll_right_cmd = -0.10;

      knee_kp = k_kp_knee_default;
      ankle_kp = k_kp_ankle_default;
      hip_roll_kp = k_kp_hip_roll_default;
    }

    low_cmd.motor_cmd[0].q = hip_left_cmd;
    low_cmd.motor_cmd[0].kp = hip_kp_current_;
    low_cmd.motor_cmd[0].kd = k_kd_leg;

    low_cmd.motor_cmd[1].q = knee_left_cmd;
    low_cmd.motor_cmd[1].kp = knee_kp;
    low_cmd.motor_cmd[1].kd = k_kd_leg;

    low_cmd.motor_cmd[2].q = ankle_left_cmd;
    low_cmd.motor_cmd[2].kp = ankle_kp;
    low_cmd.motor_cmd[2].kd = k_kd_ankle;

    low_cmd.motor_cmd[3].q = hip_right_cmd;
    low_cmd.motor_cmd[3].kp = hip_kp_current_;
    low_cmd.motor_cmd[3].kd = k_kd_leg;

    low_cmd.motor_cmd[4].q = knee_right_cmd;
    low_cmd.motor_cmd[4].kp = knee_kp;
    low_cmd.motor_cmd[4].kd = k_kd_leg;

    low_cmd.motor_cmd[5].q = ankle_right_cmd;
    low_cmd.motor_cmd[5].kp = ankle_kp;
    low_cmd.motor_cmd[5].kd = k_kd_ankle;

    low_cmd.motor_cmd[6].q = hip_roll_left_cmd;
    low_cmd.motor_cmd[6].kp = hip_roll_kp;
    low_cmd.motor_cmd[6].kd = k_kd_leg;

    low_cmd.motor_cmd[7].q = hip_roll_right_cmd;
    low_cmd.motor_cmd[7].kp = hip_roll_kp;
    low_cmd.motor_cmd[7].kd = k_kd_leg;

    // Dua 2 tay ra truoc de day trong tam (CoM) ve phia mui chan.
    // Index actuator theo g1_29dof.xml: left_shoulder_pitch=15, right_shoulder_pitch=22.
    low_cmd.motor_cmd[15].q = k_shoulder_pitch_forward;
    low_cmd.motor_cmd[15].kp = k_kp_shoulder;
    low_cmd.motor_cmd[15].kd = k_kd_shoulder;

    low_cmd.motor_cmd[22].q = k_shoulder_pitch_forward;
    low_cmd.motor_cmd[22].kp = k_kp_shoulder;
    low_cmd.motor_cmd[22].kd = k_kd_shoulder;

    return low_cmd;
  }

  void monitor_hip_oscillation_and_auto_tune_(double hip_left_q, double hip_right_q)
  {
    // Giam sat dao dong hip trong cua so ngan va giam Kp 10% neu dao dong tan so cao.
    const auto now_tp = std::chrono::steady_clock::now();

    hip_history_.push_back({now_tp, hip_left_q, hip_right_q});

    constexpr auto k_window = std::chrono::milliseconds(250);
    while (!hip_history_.empty() && (now_tp - hip_history_.front().tp) > k_window) {
      hip_history_.pop_front();
    }

    if (hip_history_.size() < 12) {
      return;
    }

    int direction_change_count = 0;
    double prev_delta = 0.0;
    bool has_prev_delta = false;

    constexpr double k_delta_threshold = 0.004;

    for (size_t i = 1; i < hip_history_.size(); ++i) {
      const double left_delta = hip_history_[i].hip_left_q - hip_history_[i - 1].hip_left_q;
      const double right_delta = hip_history_[i].hip_right_q - hip_history_[i - 1].hip_right_q;
      const double avg_delta = 0.5 * (left_delta + right_delta);

      if (std::fabs(avg_delta) < k_delta_threshold) {
        continue;
      }

      if (has_prev_delta && (prev_delta * avg_delta) < 0.0) {
        direction_change_count++;
      }

      prev_delta = avg_delta;
      has_prev_delta = true;
    }

    constexpr int k_high_frequency_change_threshold = 8;
    constexpr auto k_tune_cooldown = std::chrono::milliseconds(500);

    if (direction_change_count >= k_high_frequency_change_threshold &&
      (now_tp - last_auto_tune_tp_) >= k_tune_cooldown)
    {
      constexpr double k_kp_min = 5.0;
      hip_kp_current_ = std::max(k_kp_min, hip_kp_current_ * 0.9);
      last_auto_tune_tp_ = now_tp;

      RCLCPP_WARN(
        this->get_logger(),
        "Phat hien dao dong hip tan so cao (%d doi chieu/250ms). Auto-tuning: giam Kp hip xuong %.3f",
        direction_change_count,
        hip_kp_current_);
    }
  }

  void simulation_loop_()
  {
    const auto dt = std::chrono::milliseconds(5);

    while (running_ && rclcpp::ok()) {
      double target_linear_x_local = 0.0;
      double target_angular_z_local = 0.0;

      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        target_linear_x_local = target_linear_x_;
        target_angular_z_local = target_angular_z_;
      }

      // Tao LowCmd tu /cmd_vel de gui cho MuJoCo simulation API (mock).
      const auto low_cmd = map_cmd_vel_to_lowcmd_(target_linear_x_local, target_angular_z_local);

      // Mock phan hoi cam bien tu MuJoCo: dong hoc bac 1 cho van toc than.
      const double alpha = 0.08;
      const double dt_sec = 0.005;

      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        const double prev_linear_x = sim_linear_x_;
        sim_linear_x_ += alpha * (target_linear_x_local - sim_linear_x_);
        sim_angular_z_ += alpha * (target_angular_z_local - sim_angular_z_);
        sim_yaw_ += sim_angular_z_ * dt_sec;
        sim_accel_x_ = (sim_linear_x_ - prev_linear_x) / dt_sec;

        last_low_cmd_ = low_cmd;
      }

      publish_low_cmd_debug_(low_cmd);

      std::this_thread::sleep_for(dt);
    }
  }

  void publish_low_cmd_debug_(const unitree_go_msg::msg::LowCmd & low_cmd)
  {
    std_msgs::msg::Float64MultiArray debug_msg;

    // Thu tu gia tri q khop cho de doc:
    // [0] hip_pitch_left, [1] knee_left, [2] ankle_pitch_left,
    // [3] hip_pitch_right, [4] knee_right, [5] ankle_pitch_right,
    // [6] kp_hien_tai_cho_2_khop_hip, [7] kp_cua_ankle, [8] kd_thuc_te_dang_gui_cho_khop_chan.
    debug_msg.data = {
      low_cmd.motor_cmd[0].q,
      low_cmd.motor_cmd[1].q,
      low_cmd.motor_cmd[2].q,
      low_cmd.motor_cmd[3].q,
      low_cmd.motor_cmd[4].q,
      low_cmd.motor_cmd[5].q,
      low_cmd.motor_cmd[0].kp,
      low_cmd.motor_cmd[2].kp,
      low_cmd.motor_cmd[0].kd};

    low_cmd_debug_pub_->publish(debug_msg);
  }

  void publish_imu_callback_()
  {
    SimSnapshot snapshot;

    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      snapshot.linear_x = sim_linear_x_;
      snapshot.angular_z = sim_angular_z_;
      snapshot.yaw = sim_yaw_;
      snapshot.accel_x = sim_accel_x_;
    }

    sensor_msgs::msg::Imu imu_msg;
    imu_msg.header.stamp = this->now();
    imu_msg.header.frame_id = "imu_link";

    // Quaternion tu yaw (roll = pitch = 0 trong mock).
    const double half_yaw = 0.5 * snapshot.yaw;
    imu_msg.orientation.x = 0.0;
    imu_msg.orientation.y = 0.0;
    imu_msg.orientation.z = std::sin(half_yaw);
    imu_msg.orientation.w = std::cos(half_yaw);

    imu_msg.orientation_covariance = {
      0.0001, 0.0, 0.0,
      0.0, 0.0001, 0.0,
      0.0, 0.0, 0.0001};

    imu_msg.angular_velocity.x = 0.0;
    imu_msg.angular_velocity.y = 0.0;
    imu_msg.angular_velocity.z = snapshot.angular_z;

    imu_msg.angular_velocity_covariance = {
      0.0001, 0.0, 0.0,
      0.0, 0.0001, 0.0,
      0.0, 0.0, 0.0001};

    imu_msg.linear_acceleration.x = snapshot.accel_x;
    imu_msg.linear_acceleration.y = 0.0;
    imu_msg.linear_acceleration.z = 9.81;

    imu_msg.linear_acceleration_covariance = {
      0.001, 0.0, 0.0,
      0.0, 0.001, 0.0,
      0.0, 0.0, 0.001};

    imu_pub_->publish(imu_msg);
  }

  std::mutex data_mutex_;
  std::atomic<bool> running_;
  std::thread sim_thread_;

  double target_linear_x_;
  double target_angular_z_;
  double hip_kp_current_;
  bool emergency_stop_active_ = false;

  double sim_linear_x_;
  double sim_angular_z_;
  double sim_yaw_;
  double sim_accel_x_;
  std::chrono::steady_clock::time_point bridge_start_tp_;

  unitree_go_msg::msg::LowCmd last_low_cmd_;

  struct HipHistorySample
  {
    std::chrono::steady_clock::time_point tp;
    double hip_left_q = 0.0;
    double hip_right_q = 0.0;
  };

  std::deque<HipHistorySample> hip_history_;
  std::chrono::steady_clock::time_point last_auto_tune_tp_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr emergency_stop_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr low_cmd_debug_pub_;
  rclcpp::TimerBase::SharedPtr imu_timer_;
};

}  // namespace g1_mujoco_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<g1_mujoco_bridge::G1MujocoBridge>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("g1_mujoco_bridge"), "Loi khoi tao node: %s", e.what());
  }

  rclcpp::shutdown();
  return 0;
}
