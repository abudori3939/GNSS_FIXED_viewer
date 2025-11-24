// Copyright 2025 Abudori
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "ublox_msgs/msg/nav_pvt.hpp"

struct AntennaStatus {
  std::string name;
  std::string navpvt_topic;
  std::string fix_topic;
  bool has_fix;
  uint8_t fix_type;
  uint8_t carrier_phase_status;  // 0=No RTK, 64=Float, 128=Fixed
  double horizontal_accuracy;
  bool navpvt_received;
  bool fix_received;
  rclcpp::Time navpvt_last_update;
  rclcpp::Time fix_last_update;

  AntennaStatus()
    : has_fix(false),
      fix_type(0),
      carrier_phase_status(0),
      horizontal_accuracy(0.0),
      navpvt_received(false),
      fix_received(false),
      navpvt_last_update(rclcpp::Time(0)),
      fix_last_update(rclcpp::Time(0)) {}
};

class GNSSFixedViewer : public rclcpp::Node
{
public:
  GNSSFixedViewer()
  : Node("gnss_fixed_viewer")
  {
    // Declare parameters for antenna configurations
    this->declare_parameter<std::vector<std::string>>("antenna_names",
      std::vector<std::string>{"base_gps_left", "base_gps_right", "rover_gps_left", "rover_gps_right"});
    this->declare_parameter<std::vector<std::string>>("navpvt_topics",
      std::vector<std::string>{"/base_gps_left/navpvt", "/base_gps_right/navpvt",
                                "/rover_gps_left/navpvt", "/rover_gps_right/navpvt"});
    this->declare_parameter<std::vector<std::string>>("fix_topics",
      std::vector<std::string>{"/base_gps_left/fix", "/base_gps_right/fix",
                                "/rover_gps_left/fix", "/rover_gps_right/fix"});

    // Get parameters
    auto antenna_names = this->get_parameter("antenna_names").as_string_array();
    auto navpvt_topics = this->get_parameter("navpvt_topics").as_string_array();
    auto fix_topics = this->get_parameter("fix_topics").as_string_array();

    // Validate parameters
    if (antenna_names.size() != navpvt_topics.size() ||
        antenna_names.size() != fix_topics.size()) {
      RCLCPP_ERROR(this->get_logger(),
        "パラメータ配列のサイズが一致しません: antenna_names(%zu), navpvt_topics(%zu), fix_topics(%zu)",
        antenna_names.size(), navpvt_topics.size(), fix_topics.size());
      throw std::runtime_error("無効なパラメータ設定です");
    }

    // Initialize antenna statuses and create subscriptions
    for (size_t i = 0; i < antenna_names.size(); ++i) {
      AntennaStatus status;
      status.name = antenna_names[i];
      status.navpvt_topic = navpvt_topics[i];
      status.fix_topic = fix_topics[i];
      antenna_statuses_.push_back(status);

      // Create NavPVT subscriber
      auto navpvt_callback = [this, i](const ublox_msgs::msg::NavPVT::SharedPtr msg) {
        this->handleNavPVT(i, msg);
      };
      navpvt_subs_.push_back(
        this->create_subscription<ublox_msgs::msg::NavPVT>(
          navpvt_topics[i], 10, navpvt_callback));

      // Create NavSatFix subscriber
      auto fix_callback = [this, i](const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
        this->handleFix(i, msg);
      };
      fix_subs_.push_back(
        this->create_subscription<sensor_msgs::msg::NavSatFix>(
          fix_topics[i], 10, fix_callback));

      RCLCPP_INFO(this->get_logger(), "%s を購読開始: navpvt=%s, fix=%s",
                  antenna_names[i].c_str(), navpvt_topics[i].c_str(), fix_topics[i].c_str());
    }

    RCLCPP_INFO(this->get_logger(), "==== GNSS Fixed Viewer ====");
    RCLCPP_INFO(this->get_logger(), "トピック受信待機中...");
    RCLCPP_INFO(this->get_logger(), "詳細ログを表示するにはログレベルをDEBUGに設定してください");

    // Create timer for periodic status update (every 5 seconds)
    timer_ = this->create_wall_timer(
      std::chrono::seconds(5),
      std::bind(&GNSSFixedViewer::printStatus, this));
  }

private:
  void handleNavPVT(size_t index, const ublox_msgs::msg::NavPVT::SharedPtr msg)
  {
    antenna_statuses_[index].fix_type = msg->fix_type;
    antenna_statuses_[index].has_fix = (msg->fix_type >= 2);  // 2D or 3D fix
    antenna_statuses_[index].navpvt_received = true;
    antenna_statuses_[index].navpvt_last_update = this->now();

    // Extract carrier phase status from flags (bits 6-7)
    // FLAGS_CARRIER_PHASE_MASK = 192 (0xC0)
    antenna_statuses_[index].carrier_phase_status = msg->flags & 192;

    // Debug log for every navpvt message received
    std::string rtk_status;
    if (antenna_statuses_[index].carrier_phase_status == 0) {
      rtk_status = "RTKなし";
    } else if (antenna_statuses_[index].carrier_phase_status == 64) {
      rtk_status = "RTK Float";
    } else if (antenna_statuses_[index].carrier_phase_status == 128) {
      rtk_status = "RTK Fixed";
    } else {
      rtk_status = "不明";
    }

    std::string fix_status_str;
    switch (msg->fix_type) {
      case 0: fix_status_str = "FIXなし"; break;
      case 1: fix_status_str = "推測航法"; break;
      case 2: fix_status_str = "2D"; break;
      case 3: fix_status_str = "3D"; break;
      case 4: fix_status_str = "GNSS+DR"; break;
      case 5: fix_status_str = "時刻のみ"; break;
      default: fix_status_str = "不明"; break;
    }

    RCLCPP_DEBUG(this->get_logger(),
      "[%s] NavPVT受信 - GNSS: %s, RTK: %s (fix_type=%d, flags=0x%02X)",
      antenna_statuses_[index].name.c_str(),
      fix_status_str.c_str(),
      rtk_status.c_str(),
      msg->fix_type,
      msg->flags);
  }

  void handleFix(size_t index, const sensor_msgs::msg::NavSatFix::SharedPtr msg)
  {
    // Calculate horizontal accuracy from covariance matrix
    // position_covariance is a 3x3 matrix stored row-major
    // [0]=xx, [1]=xy, [2]=xz, [3]=yx, [4]=yy, [5]=yz, [6]=zx, [7]=zy, [8]=zz
    double cov_xx = msg->position_covariance[0];
    double cov_yy = msg->position_covariance[4];

    antenna_statuses_[index].horizontal_accuracy = std::sqrt(cov_xx + cov_yy);
    antenna_statuses_[index].fix_received = true;
    antenna_statuses_[index].fix_last_update = this->now();

    // Debug log for every fix message received
    RCLCPP_DEBUG(this->get_logger(),
      "[%s] Fix受信 - 水平精度: %.3f m (cov_xx=%.6f, cov_yy=%.6f)",
      antenna_statuses_[index].name.c_str(),
      antenna_statuses_[index].horizontal_accuracy,
      cov_xx, cov_yy);
  }

  void printStatus()
  {
    RCLCPP_INFO(this->get_logger(), "==== 現在の状態 ====");
    auto current_time = this->now();

    for (const auto& status : antenna_statuses_) {
      RCLCPP_INFO(this->get_logger(), "");
      RCLCPP_INFO(this->get_logger(), "アンテナ: %s", status.name.c_str());

      // NavPVT status
      if (status.navpvt_received) {
        double elapsed = (current_time - status.navpvt_last_update).seconds();
        std::string warning = (elapsed > 10.0) ? " [警告: データが古い]" : "";

        std::string fix_str;
        switch (status.fix_type) {
          case 0: fix_str = "FIXなし"; break;
          case 1: fix_str = "推測航法"; break;
          case 2: fix_str = "2D"; break;
          case 3: fix_str = "3D"; break;
          case 4: fix_str = "GNSS+DR"; break;
          case 5: fix_str = "時刻のみ"; break;
          default: fix_str = "不明"; break;
        }

        std::string rtk_str;
        if (status.carrier_phase_status == 0) {
          rtk_str = "RTKなし";
        } else if (status.carrier_phase_status == 64) {
          rtk_str = "RTK Float";
        } else if (status.carrier_phase_status == 128) {
          rtk_str = "RTK Fixed";
        } else {
          rtk_str = "不明";
        }

        RCLCPP_INFO(this->get_logger(),
          "  GNSS: %s, RTK: %s, 最終更新 %.1f秒前%s",
          fix_str.c_str(), rtk_str.c_str(), elapsed, warning.c_str());
      } else {
        RCLCPP_INFO(this->get_logger(), "  NavPVT: データ未受信");
      }

      // Fix status
      if (status.fix_received) {
        double elapsed = (current_time - status.fix_last_update).seconds();
        std::string warning = (elapsed > 10.0) ? " [警告: データが古い]" : "";
        RCLCPP_INFO(this->get_logger(),
          "  Fix: 水平精度 %.3f m, 最終更新 %.1f秒前%s",
          status.horizontal_accuracy, elapsed, warning.c_str());
      } else {
        RCLCPP_INFO(this->get_logger(), "  Fix: データ未受信");
      }
    }
    RCLCPP_INFO(this->get_logger(), "==================");
  }

  std::vector<AntennaStatus> antenna_statuses_;
  std::vector<rclcpp::Subscription<ublox_msgs::msg::NavPVT>::SharedPtr> navpvt_subs_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr> fix_subs_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<GNSSFixedViewer>();
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("gnss_fixed_viewer"), "例外が発生しました: %s", e.what());
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
