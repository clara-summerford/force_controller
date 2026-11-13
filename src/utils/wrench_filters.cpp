#include "force_controller/utils/wrench_filters.hpp"
#include "force_controller/utils/controller_utils.hpp"

namespace filter_utils {

FilterType stringToFilterType(const std::string& str) {
  static const std::unordered_map<std::string, FilterType> filterTypeMap = {
      {"EMA", FilterType::EMA},
      {"Butterworth", FilterType::Butterworth},
      {"Kalman", FilterType::Kalman}};

  auto it = filterTypeMap.find(str);
  return (it != filterTypeMap.end())
             ? it->second
             : FilterType::EMA;  // Default to EMA if not found
}

// Calculate Butterworth filter coefficients
ButterworthCoeffs ButterworthCoeffs::initCoeffs(double cutoff_hz, double dt) {
	const double K    = std::tan(M_PI * cutoff_hz * dt);
	const double norm = 1.0 / (1.0 + std::sqrt(2.0) * K + K * K);

	ButterworthCoeffs c;
	c.b0 = K * K * norm;
	c.b1 = 2.0 * c.b0;
	c.b2 = c.b0;
	c.a1 = 2.0 * (K * K - 1.0) * norm;
	c.a2 = (1.0 - std::sqrt(2.0) * K + K * K) * norm;
	return c;
}

// Constructor
FilterUtils::FilterUtils() {}

double FilterUtils::applyDeadband(double input, double deadband) {
  // Ensure deadband is non-negative
  deadband = std::max(deadband, 0.0);

  // Apply deadband
  return (fabs(input) > deadband) ? input : 0.0;
}

double FilterUtils::applyEMAFilter(double alpha, double input, size_t idx) {
  // Exponential moving average filter
  double output = alpha * input + (1.0 - alpha) * prev_value[idx];
  // Update previous value for the next iteration
  prev_value[idx] = output;
  return output;
}

double FilterUtils::applyButterworthFilter(double x, size_t idx) {
	// Book: "Digital Signal Processing: Principles, Algorithms, and Applications"
	// by John G. Proakis and Dimitris G. Manolakis.

  	// Using coeffs struct
	auto c = bw_coeffs_;   

	// Apply filter
	double y = c.b0 * x + c.b1 * x1[idx] + c.b2 * x2[idx] - c.a1 * y1[idx] - c.a2 * y2[idx];

	// Update state
	x2[idx] = x1[idx];
	x1[idx] = x;
	y2[idx] = y1[idx];
	y1[idx] = y;

	return y;
}

double FilterUtils::applyKalmanFilter(double process_noise, double measurement_noise, 
										double input, size_t idx) {
  // Prediction
  double predicted_estimate = estimate[idx];
  double predicted_error_covariance = error_covariance[idx] + process_noise;

  // Update
  double kalman_gain = predicted_error_covariance /
                       (predicted_error_covariance + measurement_noise);
  estimate[idx] = predicted_estimate + kalman_gain * (input - predicted_estimate);
  error_covariance[idx] = (1.0 - kalman_gain) * predicted_error_covariance;

  return estimate[idx];
}


void FilterUtils::initialize(const FilterWrenchParams& params) {
	bw_coeffs_ = ButterworthCoeffs::initCoeffs(params.cut_off_frequency, params.dt);
}

void FilterUtils::filterWrenchAxis(double& wrench, const FilterWrenchParams& params,
									size_t index) {
	// Apply deadband
	wrench = applyDeadband(wrench, params.deadband_threshold);

	// Apply filters in the specified order
	for (const auto& filter_type : params.filter_order) {
		switch (filter_type) {
			case FilterType::EMA:
          		wrench = applyEMAFilter(params.alpha, wrench, index);
				break;

			case FilterType::Butterworth:
          		wrench = applyButterworthFilter(wrench, index);	

				break;

			case FilterType::Kalman:
          		wrench = applyKalmanFilter(params.process_noise,
											params.measurement_noise, wrench, index);
				break;

			default:
			RCLCPP_WARN(rclcpp::get_logger("controller_filter_utils"), 
						"Unknown or empty filter type");
			break;
		}
	}
}

void FilterUtils::filterWrench(geometry_msgs::msg::WrenchStamped& wrench,
                               const FilterWrenchParams& params) {
  
  auto wrench_vec = controller_utils::toWrenchVector(wrench);

  for (size_t i = 0; i < wrench_vec.size(); i++) {
    filterWrenchAxis(wrench_vec[i], params, i);  
  }

  // Convert updated wrench vec back to an updated wrench message
  controller_utils::toWrenchMsg(wrench, wrench_vec);
}

}  // namespace filter_utils
