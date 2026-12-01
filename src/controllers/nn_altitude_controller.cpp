#include "controllers/nn_altitude_controller.hpp"
#include "sensors/ideal_barometer.hpp"

#include <algorithm>
#include <cmath>

/*
NN controller 
this one actually replaces all the altitude controllwith a NN
*/
namespace {
constexpr double Pi = 3.14159265358979323846;
constexpr double TwoPi = 2.0 * Pi;

constexpr double tilt_gain = 0.05f;

constexpr double PositionTargetRateFtPerSecond = 10.0;
constexpr double AltitudeTargetRateFtPerSecond = 1.0;
constexpr double MaxHorizontalTilt = 0.21255656; // tan(12 degrees)

const vec3d world_up{0, 0, -1}; // in ned
const vec3d body_up{0, 0, -1}; // in body

constexpr PidConfig TiltPidConfig{
		0.10f,
		0.0f,
		0.02f,
};

constexpr PidConfig PositionPidConfig{
		0.025f,
		0.001f,
		0.060f,
		-15.0f,
		15.0f,
};

float KeyAxis(bool positive, bool negative) {
	return positive - negative;
}

float WrapAngle(float angle) { return std::remainder(angle, TwoPi); }

double UpdatePositionAxis(double error, double velocity, float timestep, float &integral) {
	integral = std::clamp(static_cast<float>(integral + error * timestep),
												PositionPidConfig.minimum_integral, PositionPidConfig.maximum_integral);
	return PositionPidConfig.proportional * error + PositionPidConfig.integral * integral - PositionPidConfig.derivative * velocity;
}

void MixMotorTargets(ControllerOutput &output, float throttle,
										 float pitch_correction, float roll_correction,
										 float yaw_correction) {
	// F450 order: front-right, aft-left, front-left, aft-right.
	output.SetMotor(0, throttle + pitch_correction - roll_correction + yaw_correction);
	output.SetMotor(1, throttle - pitch_correction + roll_correction + yaw_correction);
	output.SetMotor(2, throttle + pitch_correction + roll_correction - yaw_correction);
	output.SetMotor(3, throttle - pitch_correction - roll_correction - yaw_correction);
}

} // namespace

NnAltitudeController::NnAltitudeController()
		: pitch_pid_(TiltPidConfig),
			roll_pid_(TiltPidConfig) {}

void NnAltitudeController::Reset() {
	state = WakeUp;
	exact_target_.reset();
	altitude_commands_ = {};
	throttle_command_ = 0;
	altitude_target = 10;
	pitch_pid_.Reset();
	roll_pid_.Reset();
}

void NnAltitudeController::Update(const ControllerInput &input, ControllerOutput &output) {
	timestep = input.timestep_seconds;
	if (timestep <= 0) return;

	if (state == WakeUp || state == Initializing) {
		SetWorldEstimate(input);
		state = Armed;
	}

	UpdateAttitudeEstimate(input);
	ApplyCorrections(input, output);

	const double vertical_alignment = -RotateVector(body_to_ned_, body_up).z;
	const float throttle = vertical_alignment > 0
			? std::min(1.0, altitude_commands_.throttle_command / vertical_alignment)
			: 0;
	MixMotorTargets(output, throttle, pitch_correction, roll_correction, 0);
}

void NnAltitudeController::UpdateAttitudeEstimate(const ControllerInput &input) {
	const vec3d &gyro = input.imu.body_gyro_rad_per_second;

	const vec3d rotation_vector{
			gyro.x * timestep,
			gyro.y * timestep,
			gyro.z * timestep};

	body_to_ned_ = NormalizeQuaternion(MultiplyQuaternions(
			body_to_ned_, QuaternionFromRotationVector(rotation_vector)));
}

void NnAltitudeController::ApplyCorrections(const ControllerInput &input, ControllerOutput &output) {
	const vec3d &gyro = input.imu.body_gyro_rad_per_second;
	const vec3d &position = input.gps.position_ned_ft;
	const vec3d &velocity = input.gps.velocity_ned_ft_per_second;

	if (exact_target_) {
		north_target_ft_ = exact_target_->north_ft;
		east_target_ft_ = exact_target_->east_ft;
		altitude_target = exact_target_->height_ft;
	} else {
		north_target_ft_ += PositionTargetRateFtPerSecond * KeyAxis(input.keys.w, input.keys.s) * timestep;
		east_target_ft_ += PositionTargetRateFtPerSecond * KeyAxis(input.keys.d, input.keys.a) * timestep;
		altitude_target += AltitudeTargetRateFtPerSecond * KeyAxis(input.keys.r, input.keys.f) * timestep;
	}
	altitude_commands_ = {0, 0, AltitudeCorrection()};

	const double north_tilt = UpdatePositionAxis(north_target_ft_ - position.x, velocity.x, timestep, north_integral_);
	const double east_tilt = UpdatePositionAxis(east_target_ft_ - position.y, velocity.y, timestep, east_integral_);
	const double horizontal_scale = MaxHorizontalTilt / std::max(MaxHorizontalTilt, std::hypot(north_tilt, east_tilt));
	const vec3d target_up_in_ned = NormalizeVector({north_tilt * horizontal_scale, east_tilt * horizontal_scale, -1.0});

	// where the GPS-adjusted world-up target appears in body axes
	const vec3d target_up_in_body = RotateVector(ConjugateQuaternion(body_to_ned_), target_up_in_ned);

	// “what body-frame rotation tilts the drone toward the target?”
	const Quaternion tilt_correction_q = QuaternionFromTwoUnitVectors(body_up, target_up_in_body);
	const vec3d tilt_correction = QuaternionToRotationVector(tilt_correction_q);

	pitch_correction = pitch_pid_.Update(tilt_correction.y, gyro.y, timestep);
	roll_correction = roll_pid_.Update(tilt_correction.x, gyro.x, timestep);
}

void NnAltitudeController::SetWorldEstimate(const ControllerInput &input) {
	const vec3d &position = input.gps.position_ned_ft;
	north_target_ft_ = position.x;
	east_target_ft_ = position.y;
	north_integral_ = 0.0f;
	east_integral_ = 0.0f;

	const vec3d body_down = -NormalizeVector(input.imu.body_specific_force_ft_per_second_squared);
	body_to_ned_ = QuaternionFromTwoUnitVectors(body_down, -world_up);
	const vec3d field = RotateVector(body_to_ned_, input.magnetometer.body_magnetic_field_microteslas);
	const Quaternion align_north = QuaternionFromRotationVector({0.0, 0.0, -std::atan2(field.y, field.x)});
	body_to_ned_ = NormalizeQuaternion(MultiplyQuaternions(align_north, body_to_ned_));
}

float NnAltitudeController::AltitudeCorrection() const {
	return std::clamp(throttle_command_, 0.0f, 1.0f);
}

std::array<double, 2> NnAltitudeController::Observe(const BarometerSample &barometer, const GpsSample &gps) const {
	const double target = exact_target_ ? exact_target_->height_ft : altitude_target;
	return {target - BarometricAltitudeFt(barometer.pressure_psf), -gps.velocity_ned_ft_per_second.z};
}
