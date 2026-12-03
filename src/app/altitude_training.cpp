#include "altitude_training.hpp"
#include "simulation.hpp"
#include "sensors/ideal_barometer.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <cstdint>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>

namespace {
constexpr int EpisodeTicks = 3600;

class Episode {
public:
    Episode(double mass, std::optional<std::uint32_t> seed, ControllerType controller)
        : aircraft_(GetAircraftDefinition(AircraftType::F450)) {
        if (seed) {
            std::mt19937 rng(*seed);
            std::uniform_int_distribution<int> horizontal(-15, 15), altitude(6, 20);
            for (std::size_t i = 1; i + 1 < trajectory_.size(); ++i) {
                auto &target = trajectory_[i].target;
                target.north_ft = horizontal(rng);
                target.east_ft = horizontal(rng);
                do {
                    target.height_ft = altitude(rng);
                } while (std::abs(target.height_ft - trajectory_[i - 1].target.height_ft) < 3);
            }
        }
        aircraft_.empty_mass_kg = mass;
        sim_ = std::make_unique<Simulation>(aircraft_);
        const auto controllers = aircraft_.available_controllers;
        const auto slot = std::ranges::find(controllers, controller);
        if (slot == controllers.end()) throw std::runtime_error("NN altitude controller unavailable");
        sim_->SelectController(static_cast<int>(slot - controllers.begin()) + 1);
        origin_ = sim_->GetLatestGpsSample().position_ned_ft;
        initial_height_ = BarometricAltitudeFt(sim_->GetLatestBarometerSample().pressure_psf);
        SetTarget();
    }

    void Step(float throttle_command) {
        if (tick_ >= EpisodeTicks) throw std::runtime_error("Episode is complete; reset before stepping");
        sim_->SetNnThrottleCommand(throttle_command);
        sim_->Step({});
        ++tick_;
        SetTarget();
        previous_throttle_command_ = throttle_command;
    }

    void Print() const {
        const auto [height_error, vertical_speed] = sim_->GetNnAltitudeObservation();
        std::cout << std::setprecision(17) << "DAEDALIA {\"tick\":" << tick_
                  << ",\"mass_kg\":" << sim_->GetMassKg()
                  << ",\"target_index\":" << segment_
                  << ",\"reward\":" << -height_error * height_error
                  << ",\"done\":" << (tick_ == EpisodeTicks ? "true" : "false")
                  << ",\"observation\":[" << height_error << ',' << vertical_speed
                  << ',' << previous_throttle_command_ << ']';
        if (tick_ == 0) {
            std::cout << ",\"targets\":[";
            for (std::size_t i = 0; i < trajectory_.size(); ++i) {
                const auto &[north, east, height] = trajectory_[i].target;
                if (i) std::cout << ',';
                std::cout << '[' << north << ',' << east << ',' << height << ']';
            }
            std::cout << ']';
        }
        std::cout << '}' << std::endl;
    }
private:
    void SetTarget() {
        while (segment_ + 1 < trajectory_.size() && tick_ >= trajectory_[segment_ + 1].tick) ++segment_;
        const auto &target = trajectory_[segment_].target;
        sim_->SetPositionTarget({origin_.x + target.north_ft, origin_.y + target.east_ft, initial_height_ + target.height_ft});
    }
    AircraftDefinition aircraft_;
    std::array<TimedPositionTarget, BaselineTrajectory.size()> trajectory_ = BaselineTrajectory;
    std::unique_ptr<Simulation> sim_;
    SensorVector3 origin_{};
    double initial_height_ = 0;
    int tick_ = 0;
    std::size_t segment_ = 0;
    float previous_throttle_command_ = 0;
};
}

void RunAltitudeTraining(ControllerType controller) {
    std::unique_ptr<Episode> episode;
    std::string command;
    while (std::cin >> command) {
        if (command == "quit") return;
        double value;
        if (!(std::cin >> value) || !std::isfinite(value)) throw std::runtime_error("Expected a finite numeric value");
        if (command == "reset" || command == "reset_seeded") {
            if (value <= 0) throw std::runtime_error("Mass must be positive");
            std::optional<std::uint32_t> seed;
            if (command == "reset_seeded") {
                long long number;
                if (!(std::cin >> number) || number < 0 || number > UINT32_MAX)
                    throw std::runtime_error("Expected a 32-bit unsigned trajectory seed");
                seed = number;
            }
            episode.reset();
            episode = std::make_unique<Episode>(value, seed, controller);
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
