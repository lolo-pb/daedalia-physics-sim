#pragma once

#include "controllers/controller_io.hpp"
#include "controllers/position_hold_controller.hpp"
#include "controllers/quaternion.hpp"

#include "controllers/position_target.hpp"
#include <array>
#include <optional>

class NnBaseThrottleController {
public:
	NnBaseThrottleController();

	void Reset();
	// Absolute sensor coordinates: GPS north/east and barometric altitude.
	void SetTarget(PositionTarget target) { exact_target_ = target; }
	AltitudeCommands GetAltitudeCommands() const { return altitude_commands_; }
	void Update(const ControllerInput &input, ControllerOutput &output);

	void SetThrottleCommand(float command);
	std::array<double, 2> Observe(const BarometerSample &barometer, const GpsSample &gps) const;

private:
	static constexpr float DefaultBaseThrottle = 0.40675f;
	float base_throttle_ = DefaultBaseThrottle;
	void UpdateAttitudeEstimate(const ControllerInput &input);
	void ApplyCorrections(const ControllerInput &input);
	void SetWorldEstimate(const ControllerInput &input);

	enum ControllerState {
		WakeUp,
		Initializing,
		Armed,
	};
	ControllerState state = WakeUp;

	Quaternion body_to_ned_;

	Pid altitude_pid_;
	Pid pitch_pid_;
	Pid roll_pid_;

	float timestep;
	double altitude_target = 10;
	float north_target_ft_ = 0.0f;
	float east_target_ft_ = 0.0f;
	float north_integral_ = 0.0f;
	float east_integral_ = 0.0f;

	std::optional<PositionTarget> exact_target_;
	AltitudeCommands altitude_commands_;
	float pitch_correction;
	float roll_correction;

};
