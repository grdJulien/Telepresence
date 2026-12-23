// Manipulator node: owns the Dynamixel bus and nothing else.
//
//   subscribes  /<device_name>/cmd    std_msgs/Int32MultiArray  goal position per motor
//   publishes   /<device_name>/state  std_msgs/Int32MultiArray  goals actually applied (clamped)
//
// The server node (or any other ROS node) talks to it only through these topics.

#include "dynamixel_sdk/dynamixel_sdk.h"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

// ---------------- Robot configuration ----------------
constexpr uint16_t ADDR_TORQUE_ENABLE = 24;
constexpr uint16_t ADDR_GOAL_POSITION = 30;
constexpr uint16_t ADDR_MOVING_SPEED  = 32;

constexpr int POS_CENTER = 512;
constexpr int POS_HALF   = 307;
constexpr int POS_MIN    = POS_CENTER - POS_HALF;  // 205
constexpr int POS_MAX    = POS_CENTER + POS_HALF;  // 819

// ---------------- Dynamixel wrapper ----------------
class Robot {
public:
    bool dryRun = false;
    std::vector<uint8_t> ids;
    dynamixel::PortHandler *port = nullptr;
    dynamixel::PacketHandler *packet = nullptr;
    dynamixel::GroupSyncWrite *sync = nullptr;
    std::mutex mtx;

    bool init(const std::string &dev, int baud, int speed,
              const std::vector<uint8_t> &motorIds, bool dry) {
        ids = motorIds;
        dryRun = dry;
        if (dryRun) {
            std::cout << "[dry-run] no serial port opened\n";
            return true;
        }

        port = dynamixel::PortHandler::getPortHandler(dev.c_str());
        packet = dynamixel::PacketHandler::getPacketHandler(1.0);

        if (!port || !packet) {
            std::cerr << "Could not create Dynamixel SDK handlers\n";
            return false;
        }
        if (!port->openPort()) {
            std::cerr << "Failed to open serial port " << dev << "\n";
            return false;
        }
        if (!port->setBaudRate(baud)) {
            std::cerr << "Failed to set baud rate " << baud << "\n";
            port->closePort();
            return false;
        }

        bool allOk = true;
        for (uint8_t id : ids) {
            uint8_t err = 0;
            int speedResult = packet->write2ByteTxRx(
                port, id, ADDR_MOVING_SPEED,
                static_cast<uint16_t>(std::clamp(speed, 0, 1023)), &err);

            if (speedResult != COMM_SUCCESS) {
                std::cerr << "[ID " << static_cast<int>(id) << "] speed: "
                          << packet->getTxRxResult(speedResult) << "\n";
                allOk = false;
                continue;
            }
            if (err != 0) {
                std::cerr << "[ID " << static_cast<int>(id) << "] speed: "
                          << packet->getRxPacketError(err) << "\n";
                allOk = false;
                continue;
            }

            err = 0;
            int torqueResult = packet->write1ByteTxRx(
                port, id, ADDR_TORQUE_ENABLE, 1, &err);

            if (torqueResult != COMM_SUCCESS) {
                std::cerr << "[ID " << static_cast<int>(id) << "] torque: "
                          << packet->getTxRxResult(torqueResult) << "\n";
                allOk = false;
            } else if (err != 0) {
                std::cerr << "[ID " << static_cast<int>(id) << "] torque: "
                          << packet->getRxPacketError(err) << "\n";
                allOk = false;
            } else {
                std::cout << "Dynamixel #" << static_cast<int>(id)
                          << " initialized\n";
            }
        }

        sync = new dynamixel::GroupSyncWrite(
            port, packet, ADDR_GOAL_POSITION, 2);
        return allOk;
    }

    void send(const std::vector<int> &goals) {
        if (goals.size() != ids.size()) {
            std::cerr << "Expected exactly " << ids.size()
                      << " motor goals\n";
            return;
        }

        std::lock_guard<std::mutex> lock(mtx);
        std::vector<int> safeGoals;
        safeGoals.reserve(goals.size());
        for (int goal : goals) {
            safeGoals.push_back(std::clamp(goal, POS_MIN, POS_MAX));
        }

        if (dryRun) {
            std::cout << "[dry-run] goals:";
            for (int goal : safeGoals) std::cout << " " << goal;
            std::cout << "\n";
            return;
        }

        if (!sync) {
            std::cerr << "Dynamixel SyncWrite is not initialized\n";
            return;
        }

        sync->clearParam();
        for (size_t i = 0; i < ids.size(); ++i) {
            const uint16_t goal = static_cast<uint16_t>(safeGoals[i]);
            uint8_t param[2] = {DXL_LOBYTE(goal), DXL_HIBYTE(goal)};
            if (!sync->addParam(ids[i], param)) {
                std::cerr << "Failed to add SyncWrite parameter for ID "
                          << static_cast<int>(ids[i]) << "\n";
                sync->clearParam();
                return;
            }
        }

        const int result = sync->txPacket();
        if (result != COMM_SUCCESS) {
            std::cerr << "GroupSyncWrite failed: "
                      << packet->getTxRxResult(result) << "\n";
        }
        sync->clearParam();
    }

    void shutdown() {
        std::lock_guard<std::mutex> lock(mtx);
        if (dryRun || !port) {
            delete sync;
            sync = nullptr;
            return;
        }

        if (packet && port) {
            for (uint8_t id : ids) {
                uint8_t err = 0;
                packet->write1ByteTxRx(
                    port, id, ADDR_TORQUE_ENABLE, 0, &err);
            }
        }

        if (port) port->closePort();
        delete sync;
        sync = nullptr;
        port = nullptr;
    }

    ~Robot() {
        delete sync;
        sync = nullptr;
    }
};

// ---------------- ROS 2 node ----------------
class ManipulatorNode : public rclcpp::Node {
public:
    ManipulatorNode() : Node("manipulator") {
        // Read once at startup, so they are read-only at runtime.
        rcl_interfaces::msg::ParameterDescriptor ro;
        ro.read_only = true;

        declare_parameter<std::string>("device_name", "manipulator", ro);
        declare_parameter<std::string>("serial_port", "/dev/ttyUSB0", ro);
        declare_parameter<int>("baud_rate", 1000000, ro);
        declare_parameter<int>("motor_speed", 200, ro);
        declare_parameter<bool>("dry_run", false, ro);
        declare_parameter<std::vector<int64_t>>(
            "motor_ids", std::vector<int64_t>{1, 2, 3}, ro);
        declare_parameter<int>("state_rate_hz", 5, ro);

        const std::string device = get_parameter("device_name").as_string();
        const std::string dev    = get_parameter("serial_port").as_string();
        const int baud           = static_cast<int>(get_parameter("baud_rate").as_int());
        const int speed          = static_cast<int>(get_parameter("motor_speed").as_int());
        const bool dryRun        = get_parameter("dry_run").as_bool();
        const int rateHz         = std::max<int>(
            1, static_cast<int>(get_parameter("state_rate_hz").as_int()));

        const std::vector<int64_t> rawIds = get_parameter("motor_ids").as_integer_array();
        std::vector<uint8_t> ids;
        for (int64_t id : rawIds) {
            if (id < 0 || id > 252) {
                throw std::runtime_error("motor_ids must be in the range 0..252");
            }
            ids.push_back(static_cast<uint8_t>(id));
        }
        if (ids.empty()) throw std::runtime_error("motor_ids must not be empty");
        nMotors_ = ids.size();

        if (!robot_.init(dev, baud, speed, ids, dryRun)) {
            robot_.shutdown();
            throw std::runtime_error("Dynamixel initialisation failed");
        }

        lastGoals_.assign(nMotors_, POS_CENTER);

        cmdTopic_   = "/" + device + "/cmd";
        stateTopic_ = "/" + device + "/state";

        statePub_ = create_publisher<std_msgs::msg::Int32MultiArray>(stateTopic_, 10);
        cmdSub_ = create_subscription<std_msgs::msg::Int32MultiArray>(
            cmdTopic_, 10,
            [this](std_msgs::msg::Int32MultiArray::ConstSharedPtr msg) {
                onCommand(*msg);
            });

        // Periodic state so the server can tell this node is alive.
        timer_ = create_wall_timer(
            std::chrono::milliseconds(1000 / rateHz), [this]() { publishState(); });

        RCLCPP_INFO(get_logger(),
                    "Ready: %zu motors, cmd=%s state=%s%s",
                    nMotors_, cmdTopic_.c_str(), stateTopic_.c_str(),
                    dryRun ? " (dry-run)" : "");
    }

    ~ManipulatorNode() override { robot_.shutdown(); }

private:
    // Callbacks run on the single-threaded executor, so lastGoals_ needs no lock.
    void onCommand(const std_msgs::msg::Int32MultiArray &msg) {
        if (msg.data.size() != nMotors_) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "Expected %zu goals on %s; received %zu",
                nMotors_, cmdTopic_.c_str(), msg.data.size());
            return;
        }
        std::vector<int> goals(msg.data.begin(), msg.data.end());
        for (int &g : goals) g = std::clamp(g, POS_MIN, POS_MAX);

        robot_.send(goals);
        lastGoals_ = goals;
        publishState();
    }

    void publishState() {
        std_msgs::msg::Int32MultiArray msg;
        msg.data.assign(lastGoals_.begin(), lastGoals_.end());
        statePub_->publish(msg);
    }

    Robot robot_;
    size_t nMotors_ = 0;
    std::vector<int> lastGoals_;
    std::string cmdTopic_, stateTopic_;
    rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr statePub_;
    rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr cmdSub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

// ---------------- Main ----------------
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);

    std::shared_ptr<ManipulatorNode> node;
    try {
        node = std::make_shared<ManipulatorNode>();
    } catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("manipulator"), "Startup failed: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::spin(node);

    node.reset();  // destructor disables motor torque and closes the port
    rclcpp::shutdown();
    return 0;
}