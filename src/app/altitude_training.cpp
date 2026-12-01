#include "altitude_training.hpp"
#include "simulation.hpp"
#include "sensors/ideal_barometer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
using Frame = std::array<double, 3>;
constexpr int EpisodeTicks = 3600;

class Episode {
public:
    explicit Episode(double mass) : aircraft_(GetAircraftDefinition(AircraftType::F450)) {
        aircraft_.empty_mass_kg = mass;
        sim_ = std::make_unique<Simulation>(aircraft_);
        const auto controllers = aircraft_.available_controllers;
        const auto slot = std::ranges::find(controllers, ControllerType::F450NnAltitude);
        if (slot == controllers.end()) throw std::runtime_error("NN altitude controller unavailable");
        sim_->SelectController(static_cast<int>(slot - controllers.begin()) + 1);
        origin_ = sim_->GetLatestGpsSample().position_ned_ft;
        initial_height_ = BarometricAltitudeFt(sim_->GetLatestBarometerSample().pressure_psf);
        SetTarget();
        history_.assign(67, ReadFrame(0));
    }

    void Step(float throttle_command) {
        if (tick_ >= EpisodeTicks) throw std::runtime_error("Episode is complete; reset before stepping");
        sim_->SetNnThrottleCommand(throttle_command);
        sim_->Step({});
        ++tick_;
        SetTarget();
        history_.push_front(ReadFrame(sim_->GetAltitudeCommands().collective));
        history_.pop_back();
    }

    void Print() const {
        const auto &current = history_.front();
        std::cout << std::setprecision(17) << "DAEDALIA {\"tick\":" << tick_
                  << ",\"mass_kg\":" << sim_->GetMassKg()
                  << ",\"target_index\":" << segment_
                  << ",\"reward\":" << -current[0] * current[0]
                  << ",\"done\":" << (tick_ == EpisodeTicks ? "true" : "false")
                  << ",\"observation\":[";
        for (int frame = 0; frame < 12; ++frame) {
            for (int field = 0; field < 3; ++field) {
                if (frame || field) std::cout << ',';
                std::cout << history_[frame * 6][field];
            }
        }
        std::cout << "]}" << std::endl;
    }
private:
    void SetTarget() {
        while (segment_ + 1 < BaselineTrajectory.size() && tick_ >= BaselineTrajectory[segment_ + 1].tick) ++segment_;
        const auto &target = BaselineTrajectory[segment_].target;
        sim_->SetPositionTarget({origin_.x + target.north_ft, origin_.y + target.east_ft, initial_height_ + target.height_ft});
    }
    Frame ReadFrame(double previous_throttle_command) const {
        const auto observation = sim_->GetNnAltitudeObservation();
        return {observation[0], observation[1], previous_throttle_command};
    }
    AircraftDefinition aircraft_;
    std::unique_ptr<Simulation> sim_;
    SensorVector3 origin_{};
    double initial_height_ = 0;
    int tick_ = 0;
    std::size_t segment_ = 0;
    std::deque<Frame> history_;
};
}

void RunAltitudeTraining() {
    std::unique_ptr<Episode> episode;
    std::string command;
    while (std::cin >> command) {
        if (command == "quit") return;
        double value;
        if (!(std::cin >> value) || !std::isfinite(value)) throw std::runtime_error("Expected a finite numeric value");
        if (command == "reset") {
            if (value <= 0) throw std::runtime_error("Mass must be positive");
            episode.reset();
            episode = std::make_unique<Episode>(value);
        } else if (command == "step") {
            if (!episode) throw std::runtime_error("Reset before stepping");
            if (value < 0 || value > 1) throw std::runtime_error("Throttle command must be between 0 and 1");
            episode->Step(static_cast<float>(value));
        } else {
            throw std::runtime_error("Unknown training command");
        }
        episode->Print();
    }
}
