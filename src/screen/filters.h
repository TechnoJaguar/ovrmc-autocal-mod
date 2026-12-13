// Smoothing filters for the six output axes (TX, TY, TZ in cm; yaw, pitch, roll in degrees).
// Accela and EWMA are ports of opentrack's filter-accela and filter-ewma2 (ISC, see filters.cpp);
// they take the time step explicitly instead of reading a timer, which makes them testable.
#pragma once
#include <array>
#include "spline.h"

namespace ovrmc::screen {

using Axes = std::array<double, 6>; // TX, TY, TZ, yaw, pitch, roll
enum AxisIndex { kTX = 0, kTY = 1, kTZ = 2, kYawAxis = 3, kPitchAxis = 4, kRollAxis = 5 };

enum class FilterKind { None = 0, Smoothness = 1, Ewma = 2, Accela = 3 };

struct SmoothingSettings {
	FilterKind kind = FilterKind::None;
	// Smoothness: one-pole low-pass time constants, seconds (0 = off).
	double smoothRotation = 0.05;
	double smoothTranslation = 0.05;
	// EWMA (opentrack defaults / ranges: min .02 [.01..1], max .7 [.01..1], curve .8 [.1..5]).
	double ewmaMin = 0.02;
	double ewmaMax = 0.7;
	double ewmaCurve = 0.8;
	// Accela (opentrack defaults / ranges: rot sens 1.5 [.05..2.5], pos sens 1 [.05..1.5],
	// rot deadzone .03 [0..0.2], pos deadzone .1 [0..1]).
	double accelaRotSensitivity = 1.5;
	double accelaPosSensitivity = 1.0;
	double accelaRotDeadzone = 0.03;
	double accelaPosDeadzone = 0.1;
	bool operator==(const SmoothingSettings&) const = default;
};

class Filter {
public:
	Filter();
	void configure(const SmoothingSettings& settings);
	void reset(); // next sample passes through and seeds the state
	// dt: seconds since the previous call (ignored on the first call after reset()).
	Axes apply(const Axes& input, double dt);

private:
	Axes applyAccela(const Axes& input, double dt);
	Axes applyEwma(const Axes& input, double dt);
	Axes applySmooth(const Axes& input, double dt);

	SmoothingSettings s_;
	bool first_ = true;
	Axes last_{};
	// EWMA
	double noiseRc_ = 0;
	Axes lastDelta_{}, lastNoise_{};
	// Accela
	Spline splineRot_, splinePos_;
};

} // namespace ovrmc::screen
