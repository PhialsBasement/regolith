// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "regolith/exact_math.hpp"
#include "test.hpp"

namespace ex = regolith::exact;

namespace {

// How far exact:: may stray from the system library, in units in the last
// place: both are near the true value, the system to about half a unit.
constexpr double SIN_COS_EXP_LOG_ATAN_ULPS = 2.0;
constexpr double TAN_ULPS = 4.0;      // a quotient of two results
constexpr double POW_ULPS = 64.0;     // exp(y log x): log's error grows by y log x
constexpr int SWEEP_SAMPLES = 200000;

uint64_t bits(double p_value) {
	uint64_t b;
	std::memcpy(&b, &p_value, sizeof(b));
	return b;
}

// Distance between two doubles of the same sign in units in the last place.
double ulps(double p_a, double p_b) {
	if (p_a == p_b) {
		return 0.0;
	}
	const double unit = std::ldexp(1.0, std::ilogb(std::fmax(std::fabs(p_a), std::fabs(p_b))) - 52);
	return std::fabs(p_a - p_b) / unit;
}

// The largest distance from p_system over SWEEP_SAMPLES points evenly over [p_lo, p_hi].
template <typename Exact, typename System>
double worst_ulps(double p_lo, double p_hi, Exact p_exact, System p_system) {
	double worst = 0.0;
	for (int k = 0; k < SWEEP_SAMPLES; ++k) {
		const double x = p_lo + (p_hi - p_lo) * (k + 0.5) / SWEEP_SAMPLES;
		worst = std::fmax(worst, ulps(p_exact(x), p_system(x)));
	}
	return worst;
}

} // namespace

TEST_CASE(exact_math_is_near_the_system_library) {
	const double sin_worst = worst_ulps(-2000.0, 2000.0, ex::sin, [](double x) { return std::sin(x); });
	const double cos_worst = worst_ulps(-2000.0, 2000.0, ex::cos, [](double x) { return std::cos(x); });
	const double tan_worst = worst_ulps(-1.5, 1.5, ex::tan, [](double x) { return std::tan(x); });
	const double exp_worst = worst_ulps(-700.0, 700.0, ex::exp, [](double x) { return std::exp(x); });
	const double log_worst = worst_ulps(1e-300, 1e300, ex::log, [](double x) { return std::log(x); });
	const double log_near_one = worst_ulps(0.5, 2.0, ex::log, [](double x) { return std::log(x); });
	const double atan_worst = worst_ulps(-50.0, 50.0, ex::atan, [](double x) { return std::atan(x); });
	const double pow_worst = worst_ulps(0.01, 100.0, [](double x) { return ex::pow(x, 1.7); }, [](double x) { return std::pow(x, 1.7); });
	std::printf("  worst ulps: sin %.1f cos %.1f tan %.1f exp %.1f log %.1f (near 1: %.1f) atan %.1f pow %.1f\n", sin_worst, cos_worst, tan_worst,
			exp_worst, log_worst, log_near_one, atan_worst, pow_worst);
	CHECK(sin_worst <= SIN_COS_EXP_LOG_ATAN_ULPS);
	CHECK(cos_worst <= SIN_COS_EXP_LOG_ATAN_ULPS);
	CHECK(tan_worst <= TAN_ULPS);
	CHECK(exp_worst <= SIN_COS_EXP_LOG_ATAN_ULPS);
	CHECK(log_worst <= SIN_COS_EXP_LOG_ATAN_ULPS);
	CHECK(log_near_one <= SIN_COS_EXP_LOG_ATAN_ULPS);
	CHECK(atan_worst <= SIN_COS_EXP_LOG_ATAN_ULPS);
	CHECK(pow_worst <= POW_ULPS);
}

TEST_CASE(exact_math_special_values) {
	CHECK(ex::sin(0.0) == 0.0);
	CHECK(ex::cos(0.0) == 1.0);
	CHECK(ex::exp(0.0) == 1.0);
	CHECK(ex::log(1.0) == 0.0);
	CHECK(ex::atan2(0.0, -1.0) == ex::PI);
	CHECK(ex::atan2(1.0, 0.0) == ex::HALF_PI);
	CHECK(ex::pow(-2.0, 3.0) == -8.0);
	CHECK(std::isnan(ex::pow(-2.0, 0.5)));
	CHECK(std::isnan(ex::log(-1.0)));
	CHECK(ex::exp(1000.0) == INFINITY);
	CHECK(ex::exp(-1000.0) == 0.0);
}

// Every platform must give these bits: recorded from gcc -O2 and checked
// the same under gcc -O0 and clang -O3 -march=native, all on x86-64 Linux.
// A failure here on another platform means that platform's build rounds
// differently (check -ffp-contract=off) and its terrain would differ.
TEST_CASE(exact_math_gives_the_same_bits_everywhere) {
	enum Function { SIN, COS, TAN, EXP, LOG, ATAN };
	struct Expected {
		int function;
		double x;
		uint64_t bits;
	};
	const Expected expected[] = {
		{ 0, 0.5, 0x3fdeaee8744b05f0ull }, // sin
		{ 1, 0.5, 0x3fec1528065b7d50ull }, // cos
		{ 2, 0.5, 0x3fe17b4f5bf3474aull }, // tan
		{ 3, 0.5, 0x3ff0148802529619ull }, // exp
		{ 4, 0.5, 0xbfe62e42fefa39efull }, // log
		{ 5, 0.5, 0x3fddac670561bb4full }, // atan
		{ 0, -1.25, 0xbfee5e14fe11418cull }, // sin
		{ 1, -1.25, 0x3fd42e3dd88bd952ull }, // cos
		{ 2, -1.25, 0xc008139943e231a8ull }, // tan
		{ 3, -1.25, 0x3fef9a3cc26c0f05ull }, // exp
		{ 4, -1.25, 0x3fcc8ff7c79a9a22ull }, // log
		{ 5, -1.25, 0xbfecac7c57846f9eull }, // atan
		{ 0, 3, 0x3fc210386db6d55bull }, // sin
		{ 1, 3, 0xbfefae04be85e5d2ull }, // cos
		{ 2, 3, 0xbfc23ef71254b86full }, // tan
		{ 3, 3, 0x3ff07cbde4b58641ull }, // exp
		{ 4, 3, 0x3ff193ea7aad030aull }, // log
		{ 5, 3, 0x3ff3fc176b7a8560ull }, // atan
		{ 0, 100, 0xbfe03425b78c4db8ull }, // sin
		{ 1, 100, 0x3feb981dbf665fdfull }, // cos
		{ 2, 100, 0xbfe2ca74d62b5d38ull }, // tan
		{ 3, 100, 0x4005bf0a8b14576aull }, // exp
		{ 4, 100, 0x40126bb1bbb55516ull }, // log
		{ 5, 100, 0x3ff8f905eb2def22ull }, // atan
		{ 0, 1234.5678, 0x3fb3fa00084ee3ddull }, // sin
		{ 1, 1234.5678, 0xbfefe7053dc31387ull }, // cos
		{ 2, 1234.5678, 0xbfb409a448794f2aull }, // tan
		{ 3, 1234.5678, 0x410c125fe69b9015ull }, // exp
		{ 4, 1234.5678, 0x401c7951d51791d7ull }, // log
		{ 5, 1234.5678, 0x3ff91ea9fb93a10cull }, // atan
		{ 0, 100000, 0x3fa24daa9c527e96ull }, // sin
		{ 1, 100000, 0xbfeffac3841b3da7ull }, // cos
		{ 2, 100000, 0xbfa250a9d503313cull }, // tan
		{ 3, 100000, 0x7ff0000000000000ull }, // exp
		{ 4, 100000, 0x4027069e2aa2aa5bull }, // log
		{ 5, 100000, 0x3ff921f0d7e968a8ull }, // atan
	};
	for (const Expected &e : expected) {
		double got = 0.0;
		switch (e.function) {
			case SIN: got = ex::sin(e.x); break;
			case COS: got = ex::cos(e.x); break;
			case TAN: got = ex::tan(e.x); break;
			case EXP: got = ex::exp(e.x / 100.0); break; // in range at every x
			case LOG: got = ex::log(std::fabs(e.x)); break;
			default: got = ex::atan(e.x); break;
		}
		if (bits(got) != e.bits) {
			std::printf("  function %d at %.17g: got 0x%016llx, expected 0x%016llx\n", e.function, e.x, (unsigned long long)bits(got),
					(unsigned long long)e.bits);
		}
		CHECK(bits(got) == e.bits);
	}
	CHECK(bits(ex::pow(2.5, 1.7)) == 0x4012fdcf53f3e6f4ull);
	CHECK(bits(ex::atan2(-0.3, -2.0)) == 0xc007f10e1dc6b048ull);
}
