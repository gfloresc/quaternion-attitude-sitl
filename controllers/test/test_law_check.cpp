/*
 * Open-loop check of the three controller cores against the Python reference:
 *   law_check.csv       proposed law (43), SPEC Sec. 3: max|err| < 1e-5 (float), < 1e-9 (double)
 *   baseline_check.csv  PD and QFTSMC-raw regulation torques
 */
#include <gtest/gtest.h>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include "csv.hpp"
#include "QuatLipschitzAttitudeControl.hpp"
#include "QuatPDAttitudeControl.hpp"
#include "QuatFTSMCAttitudeControl.hpp"

using namespace quat_ctrl;

static std::string data_dir()
{
	const char *d = std::getenv("REF_DIR");
	return d ? std::string(d) : std::string(REF_DIR_DEFAULT);
}

template<typename T>
static Mat3<T> x500_inertia()
{
	Mat3<T> J;
	J.setZero();
	J(0, 0) = T(0.02166666666666667); J(1, 1) = T(0.02166666666666667); J(2, 2) = T(0.04);
	return J;
}

template<typename T>
static Quat<T> quat(const CsvTable &t, size_t r, const char *p)
{
	std::string s(p);
	return Quat<T>(T(t.at(r, s + "0")), T(t.at(r, s + "1")), T(t.at(r, s + "2")), T(t.at(r, s + "3")));
}

template<typename T>
static Vec3<T> vec3(const CsvTable &t, size_t r, const char *p)
{
	std::string s(p);
	return Vec3<T>(T(t.at(r, s + "1")), T(t.at(r, s + "2")), T(t.at(r, s + "3")));
}

struct LawCheckResult { double max_tau_err{0}, max_qe_err{0}, max_wt_err{0}; };

template<typename T>
static LawCheckResult run_law_check()
{
	const CsvTable t = CsvTable::load(data_dir() + "/law_check.csv");
	const Mat3<T> J = x500_inertia<T>();
	LipschitzGains<T> g;
	g.k1 = T(0.05); g.k3 = T(2.0); g.k4 = T(0.35); g.kappa = T(0.3); g.b = T(0.05);
	g.tau_max = T(0); /* law_check is unsaturated */
	LawCheckResult r;

	for (size_t i = 0; i < t.rows.size(); i++) {
		const auto out = lipschitz_control<T>(quat<T>(t, i, "q"), vec3<T>(t, i, "w"), quat<T>(t, i, "qd"),
						      vec3<T>(t, i, "wd"), vec3<T>(t, i, "wdd"), J, g, /*shortest_path=*/false);

		for (int k = 0; k < 3; k++) {
			r.max_tau_err = std::fmax(r.max_tau_err, std::fabs((double)out.tau(k) - t.at(i, "tau" + std::to_string(k + 1))));
			r.max_wt_err = std::fmax(r.max_wt_err, std::fabs((double)out.err.omega_tilde(k) - t.at(i, "wt" + std::to_string(k + 1))));
		}

		for (int k = 0; k < 4; k++) {
			r.max_qe_err = std::fmax(r.max_qe_err, std::fabs((double)out.err.Qe(k) - t.at(i, "qe" + std::to_string(k))));
		}
	}

	printf("[law_check %s] n=%zu  max|tau err| = %.3e  max|Qe err| = %.3e  max|Omega~ err| = %.3e\n",
	       sizeof(T) == 4 ? "float " : "double", t.rows.size(), r.max_tau_err, r.max_qe_err, r.max_wt_err);
	return r;
}

TEST(LawCheck, ProposedFloat)
{
	const auto r = run_law_check<float>();
	EXPECT_LT(r.max_tau_err, 1e-5);
	EXPECT_LT(r.max_qe_err, 1e-5);
	EXPECT_LT(r.max_wt_err, 1e-5);
}

TEST(LawCheck, ProposedDouble)
{
	const auto r = run_law_check<double>();
	EXPECT_LT(r.max_tau_err, 1e-9);
	EXPECT_LT(r.max_qe_err, 1e-12);
	EXPECT_LT(r.max_wt_err, 1e-12);
}

TEST(LawCheck, RegulationIsSpecialCase)
{
	/* (38) == (43) with Qd = identity, Omega_d = dOmega_d = 0 */
	const CsvTable t = CsvTable::load(data_dir() + "/law_check.csv");
	const Mat3<double> J = x500_inertia<double>();
	LipschitzGains<double> g; g.tau_max = 0;
	const Quat<double> I(1, 0, 0, 0);
	const Vec3<double> z(0, 0, 0);

	for (size_t i = 0; i < 100; i++) {
		const Quat<double> Q = quat<double>(t, i, "q");
		const Vec3<double> O = vec3<double>(t, i, "w");
		const auto out = lipschitz_control<double>(Q, O, I, z, z, J, g, false);
		/* explicit (38) */
		const Vec3<double> q(Q(1), Q(2), Q(3));
		const Vec3<double> coupling(std::fabs(O(0)) * q(0), std::fabs(O(1)) * q(1), std::fabs(O(2)) * q(2));
		const Vec3<double> tau38 = O.cross(J * O) - coupling * g.k1 - O * (g.kappa * std::sqrt(std::fmax(1 - Q(0), 0.0)))
					   - q * g.k3 - O * g.k4;

		for (int k = 0; k < 3; k++) { EXPECT_NEAR(out.tau(k), tau38(k), 1e-14); }

		for (int k = 0; k < 4; k++) { EXPECT_NEAR(out.err.Qe(k), Q(k), 1e-14); }
	}
}

TEST(LawCheck, SaturationFlag)
{
	const Mat3<float> J = x500_inertia<float>();
	LipschitzGains<float> g; g.tau_max = 0.01f;
	const Quat<float> Q(0.7071068f, 0.7071068f, 0, 0), I(1, 0, 0, 0);
	const Vec3<float> z(0, 0, 0);
	const auto out = lipschitz_control<float>(Q, z, I, z, z, J, g, true);
	EXPECT_TRUE(out.saturated);
	EXPECT_NEAR(out.tau(0), -0.01f, 1e-7f);
	EXPECT_LT(out.tau_unsat(0), -1.0f);
}

TEST(LawCheck, ShortestPathFlip)
{
	const Quat<double> Q(-0.5, 0.5, 0.5, 0.5), I(1, 0, 0, 0);
	const Vec3<double> z(0, 0, 0);
	const auto e = attitude_error<double>(Q, I, z, z, true);
	EXPECT_GT(e.Qe(0), 0);
	EXPECT_NEAR(e.Qe(1), -0.5, 1e-15);
}

template<typename T>
static void run_baseline_check(double tol_pd, double tol_sm)
{
	const CsvTable t = CsvTable::load(data_dir() + "/baseline_check.csv");
	const Mat3<T> J = x500_inertia<T>();
	PDGains<T> pg; pg.Kq = T(1.0); pg.Kw = T(0.2); pg.tau_max = T(0);
	FTSMCGains<T> fg; fg.tau_max = T(0);
	const Quat<T> I(1, 0, 0, 0);
	const Vec3<T> z(0, 0, 0);
	double epd = 0, esm = 0, eS = 0;

	for (size_t i = 0; i < t.rows.size(); i++) {
		const Quat<T> Q = quat<T>(t, i, "q");
		const Vec3<T> O = vec3<T>(t, i, "w");
		const auto pd = pd_control<T>(Q, O, I, z, J, pg);
		const auto sm = ftsmc_control<T>(Q, O, I, z, J, fg, false);

		for (int k = 0; k < 3; k++) {
			epd = std::fmax(epd, std::fabs((double)pd.tau(k) - t.at(i, "pd" + std::to_string(k + 1))));
			/* relative tolerance for the SMC: |qe|^(p-1) can be huge near qe_i = 0 */
			const double ref = t.at(i, "sm" + std::to_string(k + 1));
			esm = std::fmax(esm, std::fabs((double)sm.tau(k) - ref) / std::fmax(1.0, std::fabs(ref)));
			eS = std::fmax(eS, std::fabs((double)sm.S(k) - t.at(i, "S" + std::to_string(k + 1))));
		}
	}

	printf("[baseline_check %s] n=%zu  max|PD err| = %.3e  max rel|SMC err| = %.3e  max|S err| = %.3e\n",
	       sizeof(T) == 4 ? "float " : "double", t.rows.size(), epd, esm, eS);
	EXPECT_LT(epd, tol_pd);
	EXPECT_LT(esm, tol_sm);
	EXPECT_LT(eS, tol_sm);
}

TEST(BaselineCheck, Float) { run_baseline_check<float>(1e-5, 1e-4); }
TEST(BaselineCheck, Double) { run_baseline_check<double>(1e-9, 1e-9); }
