/*
 * Node ROS 2 - RPLidar A1
 * Publie sur /pen_position (geometry_msgs/PointStamped, en metres)
 * la moyenne des points detectes dans la zone, a chaque tour (ou tous les N tours).
 *
 * Affichage SDL optionnel (parametre "display") :
 *   gris = points bruts, bleu = position moyenne publiee.
 */

#include <math.h>
#include <stdio.h>
#include <unistd.h>

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <SDL2/SDL.h>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"

#include "sl_lidar.h"
#include "sl_lidar_driver.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

using namespace sl;
using namespace std::chrono_literals;

class LidarPenNode : public rclcpp::Node
{
public:
	LidarPenNode() : Node("lidar_pen_node")
	{
		// ---- PARAMETRES ROS ----
		serial_port_ = declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
		baudrate_    = declare_parameter<int>("baudrate", 115200);
		frame_id_    = declare_parameter<std::string>("frame_id", "lidar");
		display_     = declare_parameter<bool>("display", true);
		scans_avg_   = declare_parameter<int>("scans_for_average", 1);
		motor_speed_ = declare_parameter<int>("motor_speed", 660); // 660 approx. 10 Hz pour RPLidar A1

		x_min_ = declare_parameter<double>("view_x_min_mm", -770.0);
		x_max_ = declare_parameter<double>("view_x_max_mm", 665.0);
		y_min_ = declare_parameter<double>("view_y_min_mm", 100.0);
		y_max_ = declare_parameter<double>("view_y_max_mm", 980.0);
		min_dist_mm_ = declare_parameter<double>("min_valid_distance_mm", 80.0);

		publisher_ = create_publisher<geometry_msgs::msg::PointStamped>("pen_position", 10);

		init_lidar();
		if (display_) init_display();

		// grabScanDataHq bloque jusqu'a un tour complet : le timer sert juste a relancer la lecture
		timer_ = create_wall_timer(1ms, std::bind(&LidarPenNode::scan_callback, this));
	}

	~LidarPenNode()
	{
		if (renderer_) SDL_DestroyRenderer(renderer_);
		if (window_) SDL_DestroyWindow(window_);
		if (display_) SDL_Quit();

		if (drv_) {
			drv_->stop();
			usleep(20 * 1000);
			drv_->setMotorSpeed(0);
			delete drv_;
		}
	}

private:
	struct Pt { float x, y; };

	// ---- INIT ----
	void init_lidar()
	{
		drv_ = *createLidarDriver();
		if (!drv_) throw std::runtime_error("Memoire insuffisante");

		RCLCPP_INFO(get_logger(), "Connexion sur %s...", serial_port_.c_str());
		IChannel* channel = *createSerialPortChannel(serial_port_.c_str(), baudrate_);

		if (!channel || SL_IS_FAIL(drv_->connect(channel)))
			throw std::runtime_error("Erreur de connexion serie");

		// Fixe la vitesse du moteur pour viser 10 Hz (ajustable via le parametre motor_speed)
		drv_->setMotorSpeed(motor_speed_);

		if (SL_IS_FAIL(drv_->startScan(0, 1)))
			throw std::runtime_error("Impossible de lancer le scan");

		usleep(1000 * 1000);
	}

	void init_display()
	{
		if (SDL_Init(SDL_INIT_VIDEO) != 0)
			throw std::runtime_error(std::string("SDL_Init: ") + SDL_GetError());

		window_ = SDL_CreateWindow("LIDAR - pen_position",
			SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, WIN_SIZE, WIN_SIZE, 0);
		renderer_ = window_ ? SDL_CreateRenderer(window_, -1, 0) : nullptr;

		if (!window_ || !renderer_)
			throw std::runtime_error(std::string("Fenetre SDL: ") + SDL_GetError());
	}

	// ---- GEOMETRIE ----
	static bool angle_is_valid(float a) { return (a >= 270.0f || a <= 90.0f); }

	// Polaire -> repere avec rotation fixe de 90 deg horaire
	static void polar_to_transformed(float dist_mm, float angle_deg, float& x, float& y)
	{
		float a = angle_deg * (float)M_PI / 180.0f;
		float raw_x = dist_mm * cosf(a);
		float raw_y = dist_mm * sinf(a);
		x = -raw_y;
		y = raw_x;
	}

	bool within_limits(float x, float y) const
	{
		return (x >= x_min_ && x <= x_max_ && y >= y_min_ && y <= y_max_);
	}

	void world_to_screen(float x_mm, float y_mm, int& px, int& py) const
	{
		px = (int)((x_mm - x_min_) / (x_max_ - x_min_) * WIN_SIZE);
		py = (int)((y_mm - y_min_) / (y_max_ - y_min_) * WIN_SIZE);
	}

	// ---- BOUCLE PRINCIPALE ----
	void scan_callback()
	{
		if (display_) handle_events();

		size_t count = sizeof(nodes_) / sizeof(nodes_[0]);
		if (SL_IS_FAIL(drv_->grabScanDataHq(nodes_, count, 0))) return;
		drv_->ascendScanData(nodes_, count);

		// Points valides de ce tour
		raw_points_.clear();
		for (size_t i = 0; i < count; ++i) {
			float dist_mm = nodes_[i].dist_mm_q2 / 4.0f;
			if (dist_mm < min_dist_mm_) continue;

			float angle_deg = nodes_[i].angle_z_q14 * 360.0f / 65536.0f;
			if (!angle_is_valid(angle_deg)) continue;

			float x, y;
			polar_to_transformed(dist_mm, angle_deg, x, y);
			if (!within_limits(x, y)) continue;

			raw_points_.push_back({x, y});
			sum_x_ += x;
			sum_y_ += y;
			sum_n_++;
		}

		scans_done_++;

		// Moyenne + publication apres N tours
		if (scans_done_ >= scans_avg_) {
			if (sum_n_ > 0) {
				avg_x_ = (float)(sum_x_ / sum_n_);
				avg_y_ = (float)(sum_y_ / sum_n_);
				has_avg_ = true;
				publish_position(avg_x_, avg_y_);
			} else {
				has_avg_ = false;   // rien dans la zone : on ne publie rien
			}
			sum_x_ = sum_y_ = 0;
			sum_n_ = 0;
			scans_done_ = 0;
		}

		if (display_) draw();
	}

	void publish_position(float x_mm, float y_mm)
	{
		geometry_msgs::msg::PointStamped msg;
		msg.header.stamp = now();
		msg.header.frame_id = frame_id_;
		msg.point.x = x_mm / 1000.0;   // mm -> m
		msg.point.y = y_mm / 1000.0;
		msg.point.z = 0.0;
		publisher_->publish(msg);
	}

	// ---- AFFICHAGE SDL ----
	void handle_events()
	{
		SDL_Event e;
		while (SDL_PollEvent(&e)) {
			if (e.type == SDL_QUIT ||
			    (e.type == SDL_KEYDOWN && e.key.keysym.sym == SDLK_ESCAPE)) {
				rclcpp::shutdown();
				return;
			}
			if (e.type == SDL_MOUSEBUTTONDOWN && e.button.button == SDL_BUTTON_LEFT) {
				float vx = x_min_ + ((float)e.button.x / WIN_SIZE) * (x_max_ - x_min_);
				float vy = y_min_ + ((float)e.button.y / WIN_SIZE) * (y_max_ - y_min_);
				RCLCPP_INFO(get_logger(), "[CLIC] Pixel (%d, %d) | X=%.1f mm, Y=%.1f mm",
				            e.button.x, e.button.y, vx, vy);
			}
		}
	}

	void draw()
	{
		SDL_SetRenderDrawColor(renderer_, 15, 15, 20, 255);
		SDL_RenderClear(renderer_);

		SDL_SetRenderDrawColor(renderer_, 120, 120, 120, 255);
		for (const auto& p : raw_points_) {
			int px, py;
			world_to_screen(p.x, p.y, px, py);
			if (px < 0 || px >= WIN_SIZE || py < 0 || py >= WIN_SIZE) continue;
			SDL_Rect r = { px - 1, py - 1, 2, 2 };
			SDL_RenderFillRect(renderer_, &r);
		}

		if (has_avg_) {
			SDL_SetRenderDrawColor(renderer_, 0, 120, 255, 255);
			int px, py;
			world_to_screen(avg_x_, avg_y_, px, py);
			if (px >= 0 && px < WIN_SIZE && py >= 0 && py < WIN_SIZE) {
				SDL_Rect r = { px - 4, py - 4, 8, 8 };
				SDL_RenderFillRect(renderer_, &r);
			}
		}

		SDL_RenderPresent(renderer_);
	}

	// ---- MEMBRES ----
	static constexpr int WIN_SIZE = 800;

	std::string serial_port_, frame_id_;
	int baudrate_, scans_avg_, motor_speed_;
	bool display_;
	double x_min_, x_max_, y_min_, y_max_, min_dist_mm_;

	ILidarDriver* drv_ = nullptr;
	sl_lidar_response_measurement_node_hq_t nodes_[8192];
	std::vector<Pt> raw_points_;

	double sum_x_ = 0, sum_y_ = 0;
	long sum_n_ = 0;
	int scans_done_ = 0;
	bool has_avg_ = false;
	float avg_x_ = 0, avg_y_ = 0;

	SDL_Window* window_ = nullptr;
	SDL_Renderer* renderer_ = nullptr;

	rclcpp::TimerBase::SharedPtr timer_;
	rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr publisher_;
};

int main(int argc, char* argv[])
{
	rclcpp::init(argc, argv);
	try {
		rclcpp::spin(std::make_shared<LidarPenNode>());
	} catch (const std::exception& e) {
		fprintf(stderr, "Erreur: %s\n", e.what());
	}
	rclcpp::shutdown();
	return 0;
}
