#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <chrono>

using namespace std::chrono_literals;

class VisionTimerTestNode : public rclcpp::Node {
public:
    VisionTimerTestNode() : Node("vision_timer_test_node") {
        // 1. MediaPipe（または色検知）からの /target_point を購読
        sub_point_ = this->create_subscription<geometry_msgs::msg::Point>(
            "/target_point", 10,
            std::bind(&VisionTimerTestNode::point_callback, this, std::placeholders::_1));

        // 2. ブロック認識からの /target_block_info を購読
        sub_block_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "/target_block_info", 10,
            std::bind(&VisionTimerTestNode::block_callback, this, std::placeholders::_1));

        // 3. 0.1秒(100ms)ごとに両方の見失い時間をチェックするタイマー
        watchdog_timer_ = this->create_wall_timer(
            100ms, std::bind(&VisionTimerTestNode::check_lost_time, this));

        rclcpp::Time now = this->now();
        last_point_time_ = now;
        last_block_time_ = now;
        is_point_lost_ = true;
        is_block_lost_ = true;

        RCLCPP_INFO(this->get_logger(), "=== MediaPipe & ブロック認識 同時受信・タイマーテスト起動 ===");
        RCLCPP_INFO(this->get_logger(), "/target_point と /target_block_info の受信を待機しています...");
    }

private:
    rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr sub_point_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr sub_block_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;

    rclcpp::Time last_point_time_;
    rclcpp::Time last_block_time_;
    bool is_point_lost_;
    bool is_block_lost_;

    // /target_point（指・色）受信時のコールバック
    void point_callback(const geometry_msgs::msg::Point::SharedPtr msg) {
        last_point_time_ = this->now();

        if (is_point_lost_) {
            RCLCPP_INFO(this->get_logger(), "★ [Point] 指/色を検出しました！");
            is_point_lost_ = false;
        }

        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 500,
            "[Point] x: %.3f, y: %.3f, z(距離/ID): %.3f",
            msg->x, msg->y, msg->z);
    }

    // /target_block_info（ブロック認識）受信時のコールバック
    void block_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
        // 配列要素数チェック（最低5要素、RealSense距離付きなら6要素）
        if (msg->data.size() < 5) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 1000,
                "[Block] データ長不足: %zu 要素", msg->data.size());
            return;
        }

        last_block_time_ = this->now();

        if (is_block_lost_) {
            RCLCPP_INFO(this->get_logger(), "★ [Block] ブロックを検出しました！");
            is_block_lost_ = false;
        }

        float norm_x = msg->data[0];
        float norm_y = msg->data[1];
        float angle  = msg->data[2];
        float width  = msg->data[3];
        bool is_locked = (msg->data[4] >= 0.5f);
        float depth_m = (msg->data.size() >= 6) ? msg->data[5] : 0.0f;

        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 500,
            "[Block] 位置:(%.2f, %.2f) 距離:%.2fm 角度:%.0f° 幅:%.0fpx [%s]",
            norm_x, norm_y, depth_m, angle, width,
            is_locked ? "ロック中" : "計測中");
    }

    // 0.1秒ごとに両方の見失い経過時間を監視
    void check_lost_time() {
        rclcpp::Time now = this->now();
        double point_lost_sec = (now - last_point_time_).seconds();
        double block_lost_sec = (now - last_block_time_).seconds();

        // --- 1. MediaPipe / 色検知のタイムアウト監視 ---
        if (point_lost_sec >= 3.0) {
            if (!is_point_lost_) {
                RCLCPP_WARN(this->get_logger(), "⚠️ [Point] 3.0秒以上映っていません！");
                is_point_lost_ = true;
            }
        } else if (!is_point_lost_ && point_lost_sec >= 0.3) {
            RCLCPP_INFO_THROTTLE(
                this->get_logger(), *this->get_clock(), 300,
                "[Point] 見失いカウント中... %.1f 秒", point_lost_sec);
        }

        // --- 2. ブロック認識のタイムアウト監視 ---
        if (block_lost_sec >= 3.0) {
            if (!is_block_lost_) {
                RCLCPP_WARN(this->get_logger(), "⚠️ [Block] 3.0秒以上ブロックが映っていません！");
                is_block_lost_ = true;
            }
        } else if (!is_block_lost_ && block_lost_sec >= 0.3) {
            RCLCPP_INFO_THROTTLE(
                this->get_logger(), *this->get_clock(), 300,
                "[Block] 見失いカウント中... %.1f 秒", block_lost_sec);
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<VisionTimerTestNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
