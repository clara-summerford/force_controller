#include "force_controller/force_controller.hpp"
#include "force_controller/utils/controller_utils.hpp"

namespace twist_force_controller {

using namespace controller_utils;

constexpr auto ROS_THROTTLE_PERIOD =
    std::chrono::milliseconds(1000).count();

// Constructor
ForceController::ForceController(const rclcpp::Node::SharedPtr& node)
    : node_(node) {}

// Destructor
ForceController::~ForceController() {
  if(timer_) {timer_->cancel(); timer_.reset(); } 
  if(node_){node_.reset(); }
}

bool ForceController::setTargetForce(const double target_force) {
  // Check if target_force is non-zero & within a valid range
  if (isValidTargetForce(target_force)) {
    target_force_ = target_force; /*Update the target force*/
    RCLCPP_INFO(node_->get_logger(), "Target force set to %f", target_force_);
  } else {
    RCLCPP_ERROR(node_->get_logger(), "Invalid target force value: %f",
                 target_force);
    return false;
  }
  return true;
}

bool ForceController::setTargetWrench(
    const std::vector<double>& target_wrench) {
  // Check if target_wrench is valid
  if (isValidTargetWrench(target_wrench)) {
    target_wrench_ = target_wrench; /*Update the target wrench*/
    controller_utils::logWrenchVector(target_wrench_, node_,
                                      "Target wrench set to");
  } else {
    RCLCPP_ERROR(node_->get_logger(), "Invalid target wrench value");
    return false;
  }
  return true;
}

bool ForceController::setControllerParams(
    const std::vector<double>& param_val, const std::string& param_name,
    std::vector<double>& controller_param) {
  const double minimum_threshold = 1e-3;
  for (auto& param : param_val) {
    if (param <= minimum_threshold) {
      RCLCPP_ERROR(node_->get_logger(),
                   "Invalid %s value; must be > 0. Aborting initialization.",
                   param_name.c_str());

      return false;
    }
  }

  if (fc_params_.control_wrench) {
    if (param_val.size() != NUM_DIMS) {
      RCLCPP_ERROR(node_->get_logger(),
                   "Invalid %s size. Aborting initialization.",
                   param_name.c_str());
      return false;
    }
    controller_param.resize(NUM_DIMS, 0);
    controller_param = param_val;
  } else {
    controller_param = param_val;
  }
  return true;
}

bool ForceController::setDamping(const std::vector<double>& damping) {
  return setControllerParams(damping, "damping", damping_);
}

bool ForceController::setStiffness(const std::vector<double>& stiffness) {
  return setControllerParams(stiffness, "stiffness", stiffness_);
}

bool ForceController::setMaxTwist(const double max_twist) {
  const double minimum_threshold{1e-3};
  if (max_twist <= minimum_threshold) {
    RCLCPP_ERROR(
        node_->get_logger(),
        "Invalid max twist value; must be > 0. Aborting initialization.");
    return false;
  }

  const double maximum_threshold{0.5};
  if (max_twist > maximum_threshold) {
    RCLCPP_WARN(node_->get_logger(),
                "Max twist value exceeds the maximum allowed value. Setting to "
                "the maximum allowed value.");
    max_twist_ = maximum_threshold;
    return true;
  }

  max_twist_ = max_twist;
  return true;
}

bool ForceController::initialize(const ForceControllerParams& params) {

	fc_params_ = params;

	if (!fc_params_.has_ft_sensor) {
		RCLCPP_WARN(node_->get_logger(), "No FT sensor present. Aborting.");
		return false;
	}

	// Get the required parameters
	dimension_ = convertToDimension(fc_params_.dimension_str);

	// Handle 1D/6D control parameters
	if (fc_params_.control_wrench) {
		if (!setTargetWrench(fc_params_.wrench_setpoint)) {
		return false;
		}

		if (!setDamping(fc_params_.damping_6D)) {
		return false;
		}

		if (!setStiffness(fc_params_.stiffness_6D)) {
		return false;
		}

		displacement_.assign(NUM_DIMS, 0.0);  // Init displacement vector to 6D

	} else {
		if (!setTargetForce(fc_params_.force_setpoint)) {
		return false;
		}

		if (!setDamping(fc_params_.damping_1D)) {
		return false;
		}

		if (!setStiffness(fc_params_.stiffness_1D)) {
		return false;
		}

		displacement_.assign(1, 0.0);  // Init displacement vector to 1D
	}

	// Set the maximum twist
	if (!setMaxTwist(fc_params_.max_twist)) {
		return false;
	}

	if (!fc_params_.add_restoring_force_term) {
		for (auto& stiff : stiffness_) {
		stiff = 0.0;
		}
	}

	if (fc_params_.compensate_for_ee_weight) {
		// Get the EE weight in the gravitational frame
		ee_weight_.vector.z = -1 * fc_params_.ee_weight;

		// Get and validate the EE CoM
		ee_com_ = fc_params_.ee_com;
		const int com_dim{3};
		if (ee_com_.size() != com_dim) {
		RCLCPP_ERROR(node_->get_logger(),
					"Invalid EE CoM size. Aborting initialization.");
		return false;
		}
	}

	// Setup the transform listener for gravity compensation and wrench transforms
	tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
	tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);


	// Initialize PID control vars
	if (fc_params_.control_wrench){
		integral_.resize(NUM_DIMS, 0.0);
		previous_error_.resize(NUM_DIMS, 0.0);
		prev_error_signal_.resize(NUM_DIMS, 0.0);
	}

	// Compute Butterworth filter coefficients once upon initialization
	filter_.initialize(fc_params_.filter_params);

	// TESTING
	wrench_log_pub_ = node_->create_publisher<geometry_msgs::msg::WrenchStamped>(
		"wrench_log_pub", rclcpp::QoS(rclcpp::KeepLast(10)));

	wrench_tare_pub_ = node_->create_publisher<geometry_msgs::msg::WrenchStamped>(
		"wrench_tare_pub", rclcpp::QoS(rclcpp::KeepLast(10)));

	return true;
}

void ForceController::updateWrench(
    const geometry_msgs::msg::WrenchStamped::SharedPtr wrench,
    bool &wrench_data_flag) {

	// Verify that the wrench data is valid
	if (wrench == nullptr) {
		RCLCPP_ERROR(node_->get_logger(), "Wrench pointer is null!");
		return;
	}

	if (controller_utils::isWrenchNan(wrench)) {
		RCLCPP_WARN(node_->get_logger(),
					"Invalid wrench (NaN) data received. Ignoring input.");
		return;
	}

	try {
		cur_wrench_ = *wrench;
	} catch (const std::exception &e) {
			RCLCPP_ERROR(node_->get_logger(), "Failed to update wrench: %s",
						e.what());
			return;
		}

	wrench_data_flag = true;

	// Compensate for gravity on EE
	if (fc_params_.compensate_for_ee_weight) {

		// Copy of ee_weight_ to transform every iteration, original ee_weight_ stays 
		// in the gravity frame
		auto ee_weight_sensor = ee_weight_;  

		// Get the updated ee_weight in the ft_sensor_frame
		if (!ft_sensor_utils::transformVector(ee_weight_sensor, *tf_buffer_,
											fc_params_.ft_sensor_frame, 
											fc_params_.gravity_frame))
		return;

		// Get the wrench due to the ee_weight in the ft_sensor_frame
		geometry_msgs::msg::WrenchStamped ee_weight_wrench;
		ee_weight_wrench.header = cur_wrench_.header;
		ft_sensor_utils::getEEWeightWrench(ee_weight_wrench, ee_weight_sensor, ee_com_);

		// Bias the sensor data by the EE weight
		ft_sensor_utils::biasWrench(ee_weight_wrench, cur_wrench_);
	}

	// Collect first 200 samples for taring
	if (!tare_computed_) {
		tare_data_.push_back(cur_wrench_.wrench);
		if (tare_data_.size() > tare_samples_) {
		tare_data_.pop_front();
		}
		if (tare_data_.size() == tare_samples_) {
		avg_tare_wrench_ = ft_sensor_utils::computeAverageFtsTare(tare_data_);
		tare_computed_ = true;
		start_time_ = std::chrono::steady_clock::now();
		}
	}

	// Tare the FTS readings
	if (tare_computed_) {
		// Apply the tare correction to the ft sensor readings in the ft frame
		ft_sensor_utils::applyTareCorrection(avg_tare_wrench_, cur_wrench_.wrench);
		wrench_tare_pub_->publish(cur_wrench_);  


		// Transform wrench into twist publish frame for consistency --> done AFTER tare is computed
		// using transform from world/gravity frame to FT sensor frame
		if (!ft_sensor_utils::transformWrench(cur_wrench_, *tf_buffer_,
										fc_params_.twist_pub_frame,
										fc_params_.ft_sensor_frame)) {
		return;
		};

		wrench_log_pub_->publish(cur_wrench_);  

	}
}

bool ForceController::isValidTargetForce(const double& target_force) const {
	// Check if target_force is a valid number
	if (std::isnan(target_force)) {
		RCLCPP_WARN(node_->get_logger(),
					"Invalid target force value received. Ignoring input.");
		return false;
	}

	// Check if target_force is within the valid range
	if (!controller_utils::isInRange(target_force, -fc_params_.max_force, fc_params_.max_force)) {
		RCLCPP_WARN(node_->get_logger(),
					"Target force value out of force range. Ignoring input.");
		return false;
	}

	return true;
}

bool ForceController::isValidTargetWrench(
	const std::vector<double>& target_wrench) const {
	if (target_wrench.size() != NUM_DIMS) {
		RCLCPP_WARN(node_->get_logger(),
					"Invalid target wrench size received. Make sure to set the "
					"correct force and torque fields. Ignoring input.");
		return false;
	}

	if (controller_utils::isWrenchNan(target_wrench)) {
		RCLCPP_WARN(node_->get_logger(),
					"Invalid target wrench (NaN) value received. Ignoring input.");
		return false;
	}

	// Check if target_wrench is within the valid range
	if (!controller_utils::isWrenchInRange(target_wrench, fc_params_.max_force,
											fc_params_.max_torque)) {
		RCLCPP_WARN(node_->get_logger(),
					"Target wrench value out of range. Ignoring input.");
		return false;
	}

	return true;
}

bool ForceController::isValidSensorWrench() {

  const double max_wrench_percent{0.9};
        
  if (
    std::abs(cur_wrench_.wrench.force.x) > max_wrench_percent * fc_params_.max_force ||
    std::abs(cur_wrench_.wrench.force.y) > max_wrench_percent * fc_params_.max_force ||
    std::abs(cur_wrench_.wrench.force.z) > max_wrench_percent * fc_params_.max_force ||
    std::abs(cur_wrench_.wrench.torque.x) > max_wrench_percent * fc_params_.max_torque ||
    std::abs(cur_wrench_.wrench.torque.y) > max_wrench_percent * fc_params_.max_torque ||
    std::abs(cur_wrench_.wrench.torque.z) > max_wrench_percent * fc_params_.max_torque
  ) {
      RCLCPP_ERROR_STREAM_THROTTLE(
        node_->get_logger(), *node_->get_clock(), ROS_THROTTLE_PERIOD,
        "Current force or torque close to wrench limits. Stopping motion!");
    //   return false;
  }

  // Check if the wrench data is zero
	// double wrench_mag = controller_utils::wrenchMagnitude(cur_wrench_);
	// const double wrench_threshold = 1e-6;
	// if (fabs(wrench_mag) < wrench_threshold) {
	// 	RCLCPP_WARN_STREAM_THROTTLE(node_->get_logger(), *node_->get_clock(),
	// 								ROS_THROTTLE_PERIOD,
	// 								"Zero wrench data received. Ignoring input.");

	// 	RCLCPP_WARN(node_->get_logger(), "Wrench magnitude: %f", wrench_mag);
	// 	controller_utils::logWrenchMsg(cur_wrench_.wrench, node_);

	// 	return false;
	// }

  return true;
}

geometry_msgs::msg::TwistStamped ForceController::computeTwist() {

	// Stop if very close to max force/torque or zero wrench
	if (!isValidSensorWrench()) {
		// RCLCPP_ERROR(node_->get_logger(), "Invalid sensor wrench from force controller!");
		setTwistToZero();
		// return twist_;
	}
	
	if(!tare_computed_) {
		RCLCPP_ERROR(node_->get_logger(), "FT tare not computed.");
		setTwistToZero();
		return twist_; // return stale twist value or 0? 
	}
	
	// Apply filters
	filter_.filterWrench(cur_wrench_, fc_params_.filter_params);

	if (!fc_params_.control_wrench) {  // Simple, 1D case

		//  Construct the dimension object in each iteration to ensure that the
		//  dimension is updated
		DimensionHandler dim_handler(dimension_);
		double cur_wrench = dim_handler.getWrenchValue(cur_wrench_);

		// Compute the desired twist
		double twist_desired = computeAdmittanceLaw({cur_wrench}).at(0);

		// Clamp the desired twist to the twist max
		twist_desired = fabs(twist_desired) > max_twist_
							? clamp(twist_desired, -max_twist_, max_twist_)
							: twist_desired;

		// Set the twist value
		dim_handler.setTwistValue(twist_desired, twist_.twist);

	} else {  // 6D case	

		// Compute the desired twist
		std::vector<double> twist_desired =
			computeAdmittanceLaw(controller_utils::toWrenchVector(cur_wrench_));

		// Clamp the desired twist to the twist max
		for (size_t i = 0; i < NUM_DIMS; i++) {
			twist_desired.at(i) =
				(fabs(twist_desired.at(i)) > max_twist_)
					? clamp(twist_desired.at(i), -max_twist_, max_twist_)
					: twist_desired.at(i);

			// Deadband twists to 0 for small values
			if (abs(twist_desired.at(i)) < 1e-5) {
				twist_desired.at(i) = 0.0;
			} 
		}

		// Set the twist value
		controller_utils::toTwistMsg(twist_, twist_desired);
	}

	// Add in header to twist msg
	twist_.header.frame_id = fc_params_.twist_pub_frame;
	twist_.header.stamp = node_->get_clock()->now();

	return twist_;
}

void ForceController::setTwistToZero() {
  twist_.twist = geometry_msgs::msg::Twist();
  twist_.header.stamp = node_->get_clock()->now();
}

double ForceController::computePIDControlSignal(const double measured_force, double idx) {
	/*PID control: The proportional term adjusts the control action based on the
		current error, the integral term integrates past errors to eliminate
		steady-state errors, and the derivative term anticipates future errors
		based on the rate of change of the error.*/

	// Compute the error
	double error = measured_force - target_force_;

	//In Moveit Pro implementation, it seems that this is needed to ensure 
	//that the function is triggered for all 6D values
	// RCLCPP_WARN(node_->get_logger(), "target force  %f", target_force_);  
	
	/*Compute the integral term
	Apply anti-windup limit to prevent the integral term
	from accumulating excessively and causing overshoot or instability. This
	usually happens if the system is saturated/unable to achieve the desired
	output.*/
	if (fabs(error) < fc_params_.anti_windup_error_threshold) {  // Anti-windup
		integral_[idx] += error * delta_time_;
	}

	// Compute the derivative term
	double derivative = (error - previous_error_[idx] )/ delta_time_;

	// Compute the control signal, u(t), using the PID control law
	double control_signal = fc_params_.kp * error + fc_params_.ki * integral_[idx] 
			+ fc_params_.kd * derivative;

	previous_error_[idx] = error;  // Update the previous error

	// Compute the feedforward term
	double feedforward_term{0.0};
	feedforward_term = fc_params_.ff_gain * target_force_;

	return control_signal + feedforward_term;
}


std::vector<double> ForceController::computeForceError(
		const std::vector<double>& measured_wrench) {

	std::vector<double> force_error(measured_wrench.size(), 0.0);

	for (size_t i = 0; i < measured_wrench.size(); i++) {
		if (measured_wrench.size() == target_wrench_.size()) {
		force_error.at(i) = measured_wrench.at(i) - target_wrench_.at(i);
	} else {
		force_error.at(i) = measured_wrench.at(i) - target_force_;
		}
	}
	return force_error;
}


std::vector<double> ForceController::computeAdmittanceLaw(
    const std::vector<double>& measured_wrench) {
	/*
	Assumption: The robot is in full contact with the environment.

	Main equation:  v = (F_error - kx) / b 
	where, F_target is the desired force, k is the stiffness, x is the
	displacement, b is the damping, and v is the velocity. This ensures that
	both the restoring force, kx, and the damping force, bv, act in directions
	that oppose displacement and velocity, respectively, leading to a stable
	equilibrium and controlled motion. F_error = F_measured - F_target
	*/

	std::vector<double> twist(measured_wrench.size(), 0.0);

	// Initialize previous error signal vector
	if (prev_error_signal_.empty()) {
		prev_error_signal_.resize(measured_wrench.size(), 0.0);
	}

	//  Get the time delta
	double cur_time = node_->get_clock()->now().seconds();
	delta_time_ = cur_time - prev_time_;
	prev_time_ = cur_time;

	//  Handle the first iter when prev_time_ is zero or delta_time deviates wildly
	if ((delta_time_ > 2*TIME_STEP) || (delta_time_ <= 1e-6) || (prev_time_ == 0.0)) {
		RCLCPP_WARN(node_->get_logger(), "Delta time defaulted to constant. dt: %f", delta_time_);
		delta_time_ = TIME_STEP;
	}  


	// Adaptive stiffness demo from LANL
	if (fc_params_.fc_mode == "adaptive_stiffness")  
	{
		// Finding contact boundary
		if (measured_wrench.at(2) > 0.5) {
			x_e_ = ...
		}

  		// Target force not reached yet
		if (measured_wrench.at(2) < 0.9 * target_wrench_.at(2)) {
			twist.at(2) == 0.001; // 1mm / s approach in Z only

		} else {
			F_err = computeForceError(measured_wrench).at(2);

			if (abs(measured_wrench.at(2)) > 1e-4) {
				twist.at(2) = F_err + stiffness_.at(2) * (x_e-x) * 
					(1-(target_wrench_.at(2)/measured_wrench.at(2)));

			} else {
				twist.at(2) = F_err + stiffness_.at(2) * (x_e-x);
			}
		}




	} else {

	// Compute the twist
	for (size_t i = 0; i < measured_wrench.size(); i++) {
		double error_signal{0.0};
		if (fc_params_.use_pid) { 
			if(fc_params_.control_wrench){

				// 6D PID case
				target_force_ = target_wrench_.at(i);
				error_signal = computePIDControlSignal(measured_wrench.at(i), i);
			}
			else { 
				
				// 1D PID case
				DimensionHandler dim_handler(dimension_);
				error_signal = computePIDControlSignal(dim_handler.getWrenchValue(cur_wrench_));
			}
		} 
		else {

			// Raw force error
			error_signal = computeForceError(measured_wrench).at(i);
		}	

		// Admittance law (spring-damper)
		twist.at(i) = (error_signal - (stiffness_.at(i) * displacement_.at(i))) /
					damping_.at(i);
	
		// Cap the twist value to avoid excessively large updates
		if (fabs(twist.at(i)) > max_twist_) {
			twist.at(i) = std::copysign(max_twist_, twist.at(i));
		}

		double max_displacement_ = 0.5; // testing

		// Update the displacement
		displacement_.at(i) += twist.at(i) * delta_time_;

		if (abs(displacement_.at(i)) > max_displacement_) {
			displacement_.at(i) = std::clamp(displacement_.at(i), -max_displacement_, max_displacement_);
			std::cout << "Capping spring displacement!" << std::endl;
		}

		// Reset condition for long contact task displacement: small twist, small error signal, or
		// error signal sign change
		if (fc_params_.fc_mode == "contact_task") {
			if (fabs(twist.at(i)) < 1e-4 || fabs(error_signal) < 1e-4 ||
				(prev_error_signal_.at(i) * error_signal < 0)) {

				displacement_.at(i) = 0.0;
			}
		}


		// Update previous error signal
		prev_error_signal_.at(i) = error_signal;

	}
	}

	return twist;
}

}  // namespace twist_force_controller
