/* Smoothing filters. Accela is ported from opentrack's filter-accela:
 *
 * Copyright (c) 2012-2016 Stanislaw Halik
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * EWMA is ported from opentrack's filter-ewma2:
 *
 * Copyright (c) 2014 Donovan Baarda <abo@minkirri.apana.org.au>
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 */
#include "filters.h"

#include <algorithm>
#include <cmath>

namespace ovrmc::screen {

namespace {

constexpr double kFullTurn = 360.0;
constexpr double kHalfTurn = 180.0;
constexpr double kMaxDt = 0.25; // a stalled thread must not turn into one huge step

double signum(double x) { return x > 0 ? 1.0 : (x < 0 ? -1.0 : 0.0); }

// opentrack accela-settings.hpp
constexpr SplinePoint kAccelaRotGains[] = {{9, 300}, {8, 200}, {5, 100}, {2.5, 35}, {1.5, 8}, {1, 1.5}, {.5, .4}};
constexpr SplinePoint kAccelaPosGains[] = {{9, 200},    {8, 150},     {7, 110},   {5, 60},     {3, 24}, {2, 7.5},
                                           {1.66, 4.5}, {1.33, 2.25}, {.66, .75}, {.33, .375}, {0, 0}};

template <typename F> void doDeltas(const double* deltas, double* output, F&& fun) {
	constexpr unsigned N = 3;
	double norm[N];
	double dist = 0;
	for (unsigned k = 0; k < N; k++) dist += deltas[k] * deltas[k];
	dist = std::sqrt(dist);

	const double value = fun(dist);

	for (unsigned k = 0; k < N; k++) norm[k] = dist > 1e-6 ? std::clamp(std::fabs(deltas[k]) / dist, 0., 1.) : 0;

	double n = 0;
	for (unsigned k = 0; k < N; k++) n += norm[k];

	if (n > 1e-6) {
		const double ret = 1. / n;
		for (unsigned k = 0; k < N; k++) norm[k] *= ret;
	} else {
		for (unsigned k = 0; k < N; k++) norm[k] = 0;
	}

	for (unsigned k = 0; k < N; k++) output[k] = signum(deltas[k]) * norm[k] * value;
}

} // namespace

Filter::Filter() {
	for (const SplinePoint& p : kAccelaRotGains) splineRot_.addPoint(p);
	for (const SplinePoint& p : kAccelaPosGains) splinePos_.addPoint(p);
}

void Filter::configure(const SmoothingSettings& settings) {
	if (settings.kind != s_.kind) first_ = true;
	s_ = settings;
}

void Filter::reset() { first_ = true; }

Axes Filter::apply(const Axes& input, double dt) {
	for (double v : input)
		if (!std::isfinite(v)) return last_; // nan/inf would corrupt the state
	if (s_.kind == FilterKind::None) {
		last_ = input;
		first_ = false;
		return input;
	}
	if (first_) {
		first_ = false;
		last_ = input;
		noiseRc_ = 0;
		lastDelta_.fill(0);
		lastNoise_.fill(0);
		return input;
	}
	if (!(dt > 0)) return last_;
	dt = std::min(dt, kMaxDt);
	switch (s_.kind) {
	case FilterKind::Smoothness: return applySmooth(input, dt);
	case FilterKind::Ewma: return applyEwma(input, dt);
	case FilterKind::Accela: return applyAccela(input, dt);
	default: return input;
	}
}

Axes Filter::applySmooth(const Axes& input, double dt) {
	for (size_t i = 0; i < 6; i++) {
		const double rc = std::max(0.0, i >= 3 ? s_.smoothRotation : s_.smoothTranslation);
		double delta = input[i] - last_[i];
		if (i >= 3 && std::fabs(delta) > kHalfTurn) delta -= std::copysign(kFullTurn, delta);
		const double alpha = rc > 1e-6 ? dt / (dt + rc) : 1.0;
		last_[i] += alpha * delta;
		if (i >= 3 && std::fabs(last_[i]) > kHalfTurn) last_[i] -= std::copysign(kFullTurn, last_[i]);
	}
	return last_;
}

// Exponentially Weighted Moving Average (EWMA) Filter with dynamic smoothing.
//
// This filter tries to adjust the amount of filtering to minimize lag when
// moving, and minimize noise when still. It uses the delta filtered over the
// last 1/60sec (16ms) compared to the delta's average noise variance over
// the last 60sec to try and detect movement vs noise. As the delta increases
// from 0 to 3 stdevs of the noise, the filtering scales down from maxSmooth
// to minSmooth at a rate controlled by the powCurve setting.
Axes Filter::applyEwma(const Axes& input, double dt) {
	constexpr double deltaRc = 1. / 60; // Deltas are smoothed over the last 1/60sec.
	constexpr double noiseRcMax = 60.0; // Noise is smoothed over the last 60sec.

	// Calculate delta_alpha and noise_alpha from dt.
	noiseRc_ = std::min(noiseRc_ + dt, noiseRcMax);
	const double deltaAlpha = dt / (dt + deltaRc);
	const double noiseAlpha = dt / (dt + noiseRc_);

	const double scaleCurve = std::clamp(s_.ewmaCurve, 0.1, 5.0);
	const double minSmoothing = std::clamp(s_.ewmaMin, 0.01, 1.0);
	const double maxSmoothing = std::fmax(minSmoothing, std::clamp(s_.ewmaMax, 0.01, 1.0));

	Axes out{};
	for (size_t i = 0; i < 6; i++) {
		// Calculate the current and smoothed delta.
		double inputValue = input[i];
		double delta = inputValue - last_[i];
		if (i >= 3 && std::fabs(delta) > kHalfTurn) {
			delta -= std::copysign(kFullTurn, delta);
			inputValue -= std::copysign(kFullTurn, inputValue);
		}
		lastDelta_[i] += deltaAlpha * (delta - lastDelta_[i]);
		// Calculate the current and smoothed noise variance.
		const double noise = lastDelta_[i] * lastDelta_[i];
		lastNoise_[i] = noiseAlpha * noise + (1.0 - noiseAlpha) * lastNoise_[i];
		// Normalise the noise between 0->1 for 0->9 variances (0->3 stddevs).
		const double normNoise = lastNoise_[i] < 1e-10 ? 0 : std::fmin(noise / (9.0 * lastNoise_[i]), 1.0);
		// Calculate the smoothing 0.0->1.0 from the normalized noise.
		const double smoothing = 1.0 - std::pow(normNoise, scaleCurve);
		const double rc = (minSmoothing + smoothing * (maxSmoothing - minSmoothing));
		// Calculate the dynamic alpha.
		const double alpha = dt / (dt + rc);
		// Calculate the new output position.
		last_[i] += alpha * (inputValue - last_[i]);
		out[i] = last_[i];
	}
	return out;
}

Axes Filter::applyAccela(const Axes& input, double dt) {
	const double rotThres = std::clamp(s_.accelaRotSensitivity, 0.05, 2.5);
	const double posThres = std::clamp(s_.accelaPosSensitivity, 0.05, 1.5);
	const double rotDz = std::clamp(s_.accelaRotDeadzone, 0.0, 0.2);
	const double posDz = std::clamp(s_.accelaPosDeadzone, 0.0, 1.0);

	double deltas[6]{};
	double output[6]{};

	// rot
	for (size_t i = 3; i < 6; i++) {
		double d = input[i] - last_[i];
		if (std::fabs(d) > kHalfTurn) d -= std::copysign(kFullTurn, d);

		if (std::fabs(d) > rotDz)
			d -= std::copysign(rotDz, d);
		else
			d = 0;

		deltas[i] = d / rotThres;
	}
	doDeltas(&deltas[3], &output[3], [this](double x) { return splineRot_.value(x); });

	// pos
	for (size_t i = 0; i < 3; i++) {
		double d = input[i] - last_[i];
		if (std::fabs(d) > posDz)
			d -= std::copysign(posDz, d);
		else
			d = 0;

		deltas[i] = d / posThres;
	}
	doDeltas(&deltas[0], &output[0], [this](double x) { return splinePos_.value(x); });

	// end
	Axes out{};
	for (size_t k = 0; k < 6; k++) {
		double step = output[k] * dt;
		// Port note: opentrack relies on its fixed 4 ms step here. With an arbitrary dt the speed
		// curve could step past the target and ring, so the step is limited to the remaining
		// (dead-zone reduced) distance.
		const double remaining = deltas[k] * (k >= 3 ? rotThres : posThres);
		if (std::fabs(step) > std::fabs(remaining)) step = remaining;
		double v = last_[k] + step;
		if (k >= 3 && std::fabs(v) > kHalfTurn) v -= std::copysign(kFullTurn, v);
		last_[k] = v;
		out[k] = v;
	}
	return out;
}

} // namespace ovrmc::screen
