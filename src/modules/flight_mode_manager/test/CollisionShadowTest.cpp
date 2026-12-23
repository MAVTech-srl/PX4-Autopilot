// Standalone observer and active filter checks using the generated SITL uORB structures.
#include "../CollisionShadow.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

int main()
{
	using namespace sphere3d;
	Observer obs;
	vehicle_local_position_s p{};
	p.v_xy_valid = p.v_z_valid = p.heading_good_for_control = true;
	p.timestamp_sample = 1000000;
	obstacle_sphere_s scan{};
	scan.max_distance_cm = MaxDistanceCm;
	scan.layout_id = LayoutId;
	constexpr int front = 33, up = 12, down = 17;
	auto near = [](float x, float y) { return fabsf(x - y) < .00001f; };
	assert(near(Directions[front][0], 1.f) && near(Directions[up][2], -1.f) && near(Directions[down][2], 1.f));
	Limits limits{.5f, .4f, 3.f, 4.f, 3.f, 8.f};
	const auto check = [&](const float *v, Mode mode = Mode::Position) {
		scan.timestamp_sample = ++p.timestamp_sample;
		obs.record(p);
		assert(obs.receive(scan, p.timestamp_sample));
		return obs.evaluate(p, v, p.timestamp_sample + 10000, limits, mode);
	};

	for (auto &value : scan.distances_cm) { value = ClearCode; }

	const float v[3] = {1.f, .5f, -.5f};
	const float climb[3] = {0.f, 0.f, -1.f};
	const float descend[3] = {0.f, 0.f, 1.f};
	const float retreat[3] = {-1.f, 0.f, 0.f};
	auto result = check(v);
	assert(!result.status && near(result.suggested[0], 1.f) && !result.braking);
	// 501 is now an obstacle. A packet from the old 5 m publisher must be rejected.
	static_assert(MaxDistanceCm == 800 && ClearCode == 801, "Indoor 5 range");
	scan.max_distance_cm = 500;
	assert(check(v).status == 2);
	scan.max_distance_cm = MaxDistanceCm;

	for (uint16_t cm : {501, 700, 800}) {
		scan.distances_cm[front] = cm;
		result = check(v);
		assert(!result.status && result.hit_count == 1 && near(result.closest_m, cm * .01f));
	}

	// A confirmed obstacle beyond 5 m must constrain fast approaches.
	const float rapid[3] = {8.f, 0.f, 0.f};
	scan.distances_cm[front] = 650;
	result = check(rapid);
	assert(result.limiting_index == front);
	assert(near(result.suggested[0], math::trajectory::computeMaxSpeedFromDistance(8.f, 3.f, 6.f, 0.f)));
	scan.distances_cm[front] = ClearCode;
	assert(near(check(rapid).suggested[0], math::trajectory::computeMaxSpeedFromDistance(8.f, 3.f, 7.5f, 0.f)));
	scan.distances_cm[front] = 32768 + 800;
	result = check(v);
	assert(!result.status && result.unknown_count == 1 && !result.hit_count);
	scan.distances_cm[front] = 32768 + 801;
	assert(check(v).status == 2);
	scan.distances_cm[front] = ClearCode;
	result = check(v);
	assert(!result.status && !result.unknown_count && !result.hit_count);
	puts("PASS: 8 m hits, clear, unknown prefix and incompatible 5 m publisher");
	scan.distances_cm[down] = 5;
	assert(near(check(climb).suggested[2], -1.f));
	assert(near(check(descend).suggested[2], 0.f));
	vehicle_status_s status{};
	status.nav_state = status.nav_state_user_intention = vehicle_status_s::NAVIGATION_STATE_AUTO_LAND;
	assert(modeFor(status, true) == Mode::Land && modeFor(status, false) == Mode::Inactive);
	status.failsafe = true;
	assert(modeFor(status, true) == Mode::Inactive);
	status.failsafe = false;
	status.nav_state_user_intention = vehicle_status_s::NAVIGATION_STATE_AUTO_RTL;
	assert(modeFor(status, true) == Mode::Inactive);

	for (uint8_t state : {vehicle_status_s::NAVIGATION_STATE_AUTO_RTL, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION,
			      vehicle_status_s::NAVIGATION_STATE_AUTO_PRECLAND, vehicle_status_s::NAVIGATION_STATE_DESCEND}) {
		status.nav_state = status.nav_state_user_intention = state;
		assert(modeFor(status, true) == Mode::Inactive);
		assert(check(descend, modeFor(status, true)).status == 4);
	}

	result = check(descend, Mode::Land);
	assert(result.land_descent && near(result.suggested[2], 1.f));
	assert(near(result.suggested[0], 0.f) && near(result.suggested[1], 0.f));
	const float hold[3] = {NAN, NAN, .3f};
	scan.distances_cm[down] = UINT16_MAX;
	result = check(hold, Mode::Land);
	assert(result.land_descent && isnan(result.suggested[0]) && isnan(result.suggested[1]));
	assert(near(result.suggested[2], .3f));
	result = obs.evaluate(p, hold, p.timestamp_sample + 250000, limits, Mode::Land);
	assert(result.status == 1 && !result.land_descent && isnan(result.suggested[2]));
	status.nav_state = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	result = check(descend, modeFor(status, false));
	assert(!result.land_descent && near(result.suggested[2], 0.f));
	scan.distances_cm[down] = 5;
	scan.distances_cm[front] = 10;
	const float diagonal[3] = {.4f, .2f, .3f};
	result = check(diagonal, Mode::Land);
	assert(result.land_descent && near(result.suggested[0], 0.f));
	assert(near(result.suggested[1], .2f) && near(result.suggested[2], .3f));
	scan.distances_cm[front] = ClearCode;
	scan.distances_cm[up] = 40;
	result = check(climb, Mode::Land);
	assert(!result.land_descent && near(result.suggested[2], 0.f));
	assert(near(check(climb).suggested[2], 0.f));
	scan.distances_cm[up] = UINT16_MAX;
	assert(near(check(climb).suggested[2], 0.f));
	scan.distances_cm[up] = scan.distances_cm[down] = ClearCode;
	scan.distances_cm[front] = 20;
	result = check(v);
	assert(near(result.suggested[0], 0.f) && near(result.suggested[1], .5f) && near(result.suggested[2], -.5f));
	assert(near(check(retreat).suggested[0], -1.f));
	scan.distances_cm[front] = 100;
	const float bound = math::trajectory::computeMaxSpeedFromDistance(8.f, 3.f, .5f, 0.f);
	assert(near(check(v).suggested[0], bound));
	limits.margin = .8f;
	assert(check(v).suggested[0] < bound);
	limits.margin = .5f;
	p.vx = 2.f;
	result = check(v);
	assert(result.braking && near(result.suggested[0], 0.f));
	p.vx = 0.f;
	scan.distances_cm[front] = ClearCode;
	scan.distances_cm[up] = scan.distances_cm[down] = 100;
	assert(near(check(climb).suggested[2], -bound));
	assert(near(check(descend).suggested[2], math::trajectory::computeMaxSpeedFromDistance(8.f, 4.f, .5f, 0.f)));
	assert(!obs.receive(scan, p.timestamp_sample));
	assert(obs.evaluate(p, v, p.timestamp_sample + 250000, limits).status == 1);
	assert(obs.evaluate(p, nullptr, p.timestamp_sample, limits).status == 4);
	++p.heading_reset_counter;
	assert(obs.evaluate(p, v, p.timestamp_sample, limits).status == 3);
	p.heading = 1.57079633f;
	scan.distances_cm[front] = 20;
	result = check(v);
	assert(near(result.suggested[0], 1.f) && near(result.suggested[1], 0.f));
	scan.layout_id = 0;
	assert(check(v).status == 2);
	scan.layout_id = LayoutId;
	scan.distances_cm[front] = ClearCode + 1;
	assert(check(v).status == 2);
	p.v_z_valid = false;
	scan.distances_cm[front] = 100;
	assert(check(v).status == 5);
	p.v_z_valid = true;

	for (auto &value : scan.distances_cm) { value = UINT16_MAX; }

	result = check(v);
	assert(result.unknown_count == 162 && near(result.suggested[0], 0.f));

	for (auto &value : scan.distances_cm) { value = 32768 + 30; }

	assert(near(check(v).suggested[0], 0.f));
	assert(near(v[0], 1.f) && near(v[1], .5f) && near(v[2], -.5f));
	estimator_status_flags_s flags{};
	estimator_aid_source1d_s yaw{};
	flags.timestamp = yaw.time_last_fuse = 1000000;
	flags.cs_tilt_align = flags.cs_ev_yaw = flags.cs_ev_pos = yaw.fused = true;
	assert(localYawValid(flags, yaw, 1010000));
	assert(!localYawValid(flags, yaw, 1400000));
	yaw.innovation_rejected = true;
	assert(!localYawValid(flags, yaw, 1010000));
	yaw.innovation_rejected = false;
	flags.cs_ev_yaw_fault = true;
	assert(!localYawValid(flags, yaw, 1010000));

	trajectory_setpoint_s sp{};
	vehicle_constraints_s constraints{};
	constraints.want_takeoff = true;
	sp.velocity[2] = -1.f;
	result = check(climb);
	apply(result, sp, constraints, Mode::Position, false);
	assert(!result.enabled && near(sp.velocity[2], -1.f) && constraints.want_takeoff);
	apply(result, sp, constraints, Mode::Inactive, true);
	assert(!result.enabled);
	apply(result, sp, constraints, Mode::Position, true);
	assert(result.enabled && result.intervened && near(sp.velocity[2], 0.f) && !constraints.want_takeoff);
	Observer missing;
	result = missing.evaluate(p, climb, p.timestamp_sample, limits);
	sp.velocity[0] = NAN;
	sp.velocity[2] = -1.f;
	constraints.want_takeoff = true;
	apply(result, sp, constraints, Mode::Position, true);
	assert(result.status == 1 && isnan(sp.velocity[0]) && near(sp.velocity[2], 0.f) && !constraints.want_takeoff);
	result = check(descend, Mode::Land);
	sp.velocity[2] = 1.f;
	apply(result, sp, constraints, Mode::Land, true);
	assert(result.enabled && result.land_descent && near(sp.velocity[2], 1.f));

	StopLock lock;
	p.xy_valid = p.z_valid = true;
	p.z = -.7f;
	sp.velocity[0] = 0.f;
	sp.velocity[2] = .08f;
	result = check(descend);
	lock.update(p, result, sp);
	assert(near(sp.position[2], -.7f) && near(sp.velocity[2], 0.f));
	p.z = -.65f;
	result.requested[2] = 0.f;
	sp.position[2] = p.z;
	lock.update(p, result, sp);
	assert(near(sp.position[2], -.7f));
	++p.z_reset_counter;
	lock.update(p, result, sp);
	assert(near(sp.position[2], -.65f));
	result = check(climb);
	sp.position[2] = NAN;
	sp.velocity[2] = -1.f;
	lock.update(p, result, sp);
	assert(isnan(sp.position[2]) && near(sp.velocity[2], -1.f) && isnan(lock.z));
	puts("PASS: active filter, disabled, missing, local EV yaw, Land, stop lock, estimator reset and escape");
	// Synthetic obstructions on the live 162-ray layout.
	Guidance guide;
	p.heading = 0.f;
	const float forward[3] = {.8f, 0.f, 0.f};
	const float zero[3] = {};
	const auto guided = [&](float angle = 30.f, const float *command = nullptr, Mode mode = Mode::Position) {
		p.timestamp_sample += 10000;
		scan.timestamp_sample = p.timestamp_sample;
		obs.record(p);
		assert(obs.receive(scan, p.timestamp_sample));
		return obs.evaluate(p, command ? command : forward, p.timestamp_sample + 10000, limits,
				    mode, false, &guide, angle, .6f);
	};

	const auto settle = [&](float angle = 30.f, const float *command = nullptr) {
		for (int step = 0; step < 120; ++step) { guided(angle, command); }
		return guided(angle, command);
	};

	// With the same obstacle and stick, 3D must reduce to 2D for a level command.
	using matrix::Vector2f;
	using matrix::Vector3f;
	const auto a2 = collision_control::constrainAcceleration(Vector2f{.8f, .6f}, Vector2f{1.f, 0.f}, 3.f,
			.25f, [](const Vector2f &) { return 1.f; });
	const auto a3 = collision_control::constrainAcceleration(Vector3f{.8f, .6f, 0.f}, Vector3f{1.f, 0.f, 0.f}, 3.f,
			.25f, [](const Vector3f &) { return 1.f; });
	assert(near(a2(0), a3(0)) && near(a2(1), a3(1)) && near(a3(0), .6f) && near(a3(1), 1.8f));
	const auto slide = collision_control::constrainAcceleration(Vector3f{.8f, 0.f, -.6f}, Vector3f{1.f, 0.f, 0.f},
			   3.f, 0.f, [](const Vector3f &) { return 1.f; });
	assert(near(slide(0), 0.f) && near(slide(2), -1.8f));
	assert(near(collision_control::compensation(.8f, 1.2f, 2.f), -.8f));
	puts("PASS: shared 2D/3D control law, vertical tangent, braking compensation");

	for (auto &value : scan.distances_cm) { value = ClearCode; }

	// Only X can be changed. Four projections onto the full 3D normal
	// used to leave a residual violation and incorrectly zero this command.
	scan.distances_cm[11] = 70;
	const float oblique_bound = math::trajectory::computeMaxSpeedFromDistance(8.f, 3.f, .2f, 0.f);
	result = check(forward);
	assert(result.limiting_index == 11 && result.suggested[0] > 0.f && result.suggested[0] < forward[0]);
	assert(near(result.suggested[0] * Directions[11][0], oblique_bound) && near(result.suggested[1], 0.f));
	scan.distances_cm[11] = 50;
	assert(near(check(forward).suggested[0], 0.f));
	scan.distances_cm[11] = ClearCode;
	puts("PASS: oblique braking on one available axis, no alternating zero command");

	// At 2.90 m slow flight is still straight. At the same distance a
	// faster approach should already yield a bounded deviation.
	const float slow[3] = {.45f, 0.f, 0.f};
	const float fast[3] = {1.2f, 0.f, 0.f};
	const float start_slow = Guidance::activationDistance(.45f, .5f, 30.f, .41f, 3.f, 8.f);
	const float start_fast = Guidance::activationDistance(1.2f, .5f, 30.f, .41f, 3.f, 8.f);
	assert(start_slow < 2.9f && start_fast > 2.9f);
	assert(Guidance::activationDistance(1.2f, .5f, 30.f, .6f, 3.f, 8.f) > start_fast);
	assert(Guidance::activationDistance(.45f, .5f, 15.f, .41f, 3.f, 8.f) > start_slow);
	assert(Guidance::activationDistance(5.f, .5f, 30.f, .41f, 3.f, 8.f) > 5.f);
	assert(near(Guidance::activationDistance(9.f, .5f, 30.f, .41f, 3.f, 8.f), 8.f));
	scan.distances_cm[front] = 290;
	p.vx = slow[0];
	result = guided(30.f, slow);
	assert(near(result.suggested[0], slow[0]) && near(result.suggested[1], 0.f));
	p.vx = fast[0];
	result = settle(30.f, fast);
	assert(fabsf(result.suggested[1]) > .05f && result.suggested[0] < fast[0]);
	const float first_side = result.suggested[1];
	// The opposite opening becomes much more attractive, but the
	// current one still clears the obstacle. A braked velocity must
	// not erase the selected side.
	const int chosen = first_side > 0.f ? 157 : 156;
	scan.distances_cm[chosen] = scan.distances_cm[chosen + 2] = 370;
	guide.commit(zero, 0.f);
	result = settle(30.f, fast);
	assert(result.suggested[1] * first_side > 0.f && near(result.suggested[2], 0.f));
	guided(30.f, zero);
	result = settle(30.f, fast);
	assert(result.suggested[1] * first_side < 0.f);
	scan.distances_cm[chosen] = scan.distances_cm[chosen + 2] = ClearCode;
	guided(30.f, zero);
	result = settle(30.f, fast);
	assert(result.suggested[1] * first_side > 0.f);
	puts("PASS: prefer observed side through score changes and braking, forget on stick release");
	scan.distances_cm[first_side > 0.f ? 41 : 40] = UINT16_MAX;
	scan.distances_cm[up] = UINT16_MAX;
	result = settle(30.f, fast);
	assert(result.suggested[1] * first_side < 0.f);
	scan.distances_cm[40] = scan.distances_cm[41] = scan.distances_cm[up] = ClearCode;
	result = guided(30.f, slow);
	assert(hypotf(result.suggested[0], result.suggested[1]) <= slow[0] + .00001f);
	guided(30.f, zero);
	scan.distances_cm[front] = ClearCode;
	p.vx = 0.f;
	puts("PASS: dynamic activation, delay, cone, re-selection after loss of support, stick reduction");

	result = settle();
	assert(near(result.suggested[0], .8f) && near(result.suggested[2], 0.f));
	scan.distances_cm[front] = 220;
	result = guided(0.f);
	assert(near(result.suggested[0], .8f) && near(result.suggested[1], 0.f));
	result = settle();
	assert(result.suggested[0] > 0.f && fabsf(result.suggested[1]) > .05f && near(result.suggested[2], 0.f));
	assert(fabsf(result.suggested[1]) <= result.suggested[0] * tanf(.5236f));
	result = guided(30.f, zero);
	assert(near(result.suggested[0], 0.f) && near(result.suggested[1], 0.f) && near(result.suggested[2], 0.f));
	scan.distances_cm[40] = scan.distances_cm[41] = 40;
	result = settle();
	assert(result.suggested[2] < -.05f && near(result.suggested[1], 0.f));
	sp = {};
	sp.position[2] = p.z;
	sp.velocity[0] = forward[0];
	apply(result, sp, constraints, Mode::Position, true);
	lock.update(p, result, sp);
	assert(isnan(sp.position[2]) && sp.velocity[2] < 0.f);
	p.z -= .45f;
	sp.velocity[2] = 0.f;
	result = guided(30.f, zero);
	lock.update(p, result, sp);
	assert(near(sp.position[2], p.z));
	scan.distances_cm[up] = UINT16_MAX;
	assert(near(guided().suggested[2], 0.f));
	scan.distances_cm[up] = ClearCode;
	assert(near(guided(30.f, descend).suggested[0], 0.f));
	assert(near(guided(30.f, forward, Mode::Land).suggested[2], 0.f));
	scan.distances_cm[front] = UINT16_MAX;
	assert(near(guided().suggested[2], 0.f));
	scan.distances_cm[front] = 220;
	scan.distances_cm[40] = scan.distances_cm[41] = ClearCode;
	scan.distances_cm[158] = scan.distances_cm[159] = 225;
	scan.distances_cm[160] = scan.distances_cm[161] = UINT16_MAX;
	result = settle();
	assert(near(result.suggested[1], 0.f) && result.suggested[2] < -.05f);
	scan.distances_cm[up] = 30;
	result = settle();
	assert(result.suggested[0] > 0.f && near(result.suggested[2], 0.f));
	result = guided(30.f, zero);
	assert(near(result.suggested[0], 0.f) && near(result.suggested[2], 0.f));
	// Reproduce a pillar entering one of the two narrow oblique
	// sectors. Mirror the geometry to check both choices of side.
	for (int sign : {-1, 1}) {
		const int flank = sign > 0 ? 41 : 40;
		const int other = sign > 0 ? 40 : 41;
		const int lower = sign > 0 ? 159 : 158;
		const int outer = sign > 0 ? 161 : 160;
		const auto enter = [&]() {
			guided(30.f, zero);
			for (auto &value : scan.distances_cm) { value = ClearCode; }

			scan.distances_cm[front] = 201;
			scan.distances_cm[other] = UINT16_MAX;
			scan.distances_cm[sign > 0 ? 71 : 70] = UINT16_MAX; // no alternate steeper pair on that side
			scan.distances_cm[up] = UINT16_MAX;
			assert(settle(30.f, fast).suggested[1] * sign > .05f);
			scan.distances_cm[other] = ClearCode;
			scan.distances_cm[lower] = 206;
			scan.distances_cm[outer] = 32768 | 321;
		};

		enter();
		result = guided(30.f, fast);
		assert(near(result.suggested[0], 0.f) && result.suggested[1] * sign > .05f && near(result.suggested[2], 0.f));
		result = settle(30.f, fast);
		assert(near(result.suggested[0], 0.f) && result.suggested[1] * sign > .05f);
		scan.distances_cm[lower] = ClearCode;
		result = settle(30.f, fast);
		assert(result.suggested[0] > .1f && result.suggested[1] * sign > .05f);
		// During braking the mixed setpoint passes through a blind
		// diagonal. The independently observed side must remain usable.
		scan.distances_cm[front] = 113;
		scan.distances_cm[other] = UINT16_MAX;
		scan.distances_cm[sign > 0 ? 99 : 94] = UINT16_MAX;
		scan.distances_cm[sign > 0 ? 100 : 95] = UINT16_MAX;
		bool slid = false;

		for (int step = 0; step < 150; ++step) {
			result = guided(30.f, fast);
			slid |= near(result.suggested[0], 0.f) && result.suggested[1] * sign > .10f;
			assert(result.suggested[1] * sign > 0.f);
		}

		assert(slid);
		scan.distances_cm[flank] = UINT16_MAX;
		assert(near(guided(30.f, fast).suggested[1], 0.f));
		enter();
		scan.distances_cm[flank] = UINT16_MAX;
		assert(guided(30.f, fast).suggested[1] * sign <= 0.f);
		enter();
		scan.distances_cm[flank] = 45;
		assert(guided(30.f, fast).suggested[1] * sign <= 0.f);
		enter();
		scan.distances_cm[outer] = UINT16_MAX;
		assert(guided(30.f, fast).suggested[1] * sign <= 0.f);
		enter();
		scan.distances_cm[outer] = 32768 | 235; // known prefix ends at the front face
		assert(guided(30.f, fast).suggested[1] * sign <= 0.f);
		enter();
		++p.xy_reset_counter;
		assert(guided(30.f, fast).suggested[1] * sign <= 0.f);
		enter();
		assert(near(guided(0.f, fast).suggested[1], 0.f));
		guided(30.f, zero);
	}

	puts("PASS: lateral slide on both sides, restore advance, veto blind/short sectors, reset and disable");

	// The front range jumps from an edge to the back wall during a
	// climb. Never reaccelerate through the edge if the lower rays blink.
	for (auto &value : scan.distances_cm) { value = ClearCode; }

	const float initial_x = p.x, initial_z = p.z;
	scan.distances_cm[front] = 100;
	scan.distances_cm[40] = scan.distances_cm[41] = 40;
	assert(settle().suggested[2] < -.05f);
	p.x += .45f;
	p.z -= .25f;
	scan.distances_cm[front] = 365;
	scan.distances_cm[79] = UINT16_MAX;
	result = settle();
	assert(near(result.suggested[0], 0.f) && result.suggested[2] < -.05f);
	scan.distances_cm[up] = UINT16_MAX;
	result = guided();
	assert(near(result.suggested[0], 0.f) && near(result.suggested[2], 0.f));
	scan.distances_cm[up] = ClearCode;
	p.z = initial_z - .61f;
	result = settle();
	assert(result.suggested[0] > .5f && near(result.suggested[2], 0.f));
	p.x = initial_x;
	p.z = initial_z;
	guided(30.f, zero);
	puts("PASS: remembered edge caps advance after range jump, veto blind climb, release after clearance");

	// A mixed command may end up between the front and upper fields of view.
	// Retain the climb only if the corresponding vertical vector is feasible.
	for (auto &value : scan.distances_cm) { value = ClearCode; }

	scan.distances_cm[front] = 220;
	scan.distances_cm[40] = scan.distances_cm[41] = 40;
	assert(settle().suggested[2] < -.05f);
	p.x = initial_x + 1.49f;
	scan.distances_cm[front] = 365;
	scan.distances_cm[110] = UINT16_MAX;
	result = settle();
	assert(result.limiting_index == 110 && near(result.suggested[0], 0.f) && near(result.suggested[1], 0.f));
	assert(result.suggested[2] < -.05f && result.suggested[2] >= -.6f);
	scan.distances_cm[4] = 40; // rear/up, cannot use forward motion to offset closing speed
	result = guided();
	assert(result.limiting_index == 110 && near(result.suggested[2], 0.f));
	scan.distances_cm[4] = ClearCode;
	scan.distances_cm[up] = UINT16_MAX;
	assert(near(guided().suggested[2], 0.f));
	scan.distances_cm[up] = ClearCode;
	const float manual_diagonal[3] = {.26f, 0.f, -.42f};
	result = guided(30.f, manual_diagonal);
	assert(near(result.suggested[0], 0.f) && near(result.suggested[2], 0.f));
	guided(30.f, zero);
	p.x = initial_x;
	puts("PASS: unknown mixed sector, verified vertical climb, blind ceiling, rear overhang and manual Z");

	// A lower edge creates a blind tangent even when the chosen
	// forward-up sector and the vertical are both observed.
	for (auto &value : scan.distances_cm) { value = ClearCode; }

	scan.distances_cm[40] = scan.distances_cm[41] = 40;
	scan.distances_cm[80] = 90;
	scan.distances_cm[23] = UINT16_MAX;
	result = settle();
	assert(near(result.suggested[0], 0.f) && near(result.suggested[1], 0.f) && result.suggested[2] < -.05f);
	scan.distances_cm[up] = UINT16_MAX;
	assert(near(guided().suggested[2], 0.f));
	guided(30.f, zero);
	puts("PASS: blind tangent above lower edge retains only observed climb");

	// Only the upper left oblique sees beyond the wall. The diagonal
	// tangent between port and up must also have its own observation.
	for (int k = 0; k < 162; ++k) {
		const float x = Directions[k][0];
		scan.distances_cm[k] = x > .5f ? static_cast<uint16_t>(180.f / x) : ClearCode;
	}

	scan.distances_cm[156] = ClearCode;
	scan.distances_cm[112] = UINT16_MAX;
	result = settle();
	assert(near(result.suggested[1], 0.f) && near(result.suggested[2], 0.f));
	scan.distances_cm[112] = ClearCode;
	result = settle();
	assert(result.suggested[1] < -.05f && result.suggested[2] < -.05f);
	scan.distances_cm[112] = UINT16_MAX;
	result = guided();
	assert(near(result.suggested[1], 0.f) && near(result.suggested[2], 0.f));
	guided(30.f, zero);
	puts("PASS: diagonal needs observed tangent and immediately drops on loss of coverage");

	// The centre clears the top edge before the safety sphere does.
	for (auto &value : scan.distances_cm) { value = ClearCode; }

	scan.distances_cm[79] = 110;
	scan.distances_cm[158] = scan.distances_cm[159] = 110;
	result = settle();
	assert(result.suggested[2] < -.05f && near(result.suggested[1], 0.f));
	// At 2 m the lower ray is 54.7 cm below the path. Only an
	// already active climb may continue within this release band.
	scan.distances_cm[79] = 200;
	scan.distances_cm[158] = scan.distances_cm[159] = 250;
	assert(settle().suggested[2] < -.05f);
	guided(30.f, zero);
	assert(near(settle().suggested[2], 0.f));
	scan.distances_cm[79] = 110;
	assert(settle().suggested[2] < -.05f);
	scan.distances_cm[79] = 200;
	++p.heading_reset_counter;
	assert(near(guided().suggested[2], 0.f));
	scan.distances_cm[79] = 110;
	assert(settle().suggested[2] < -.05f);
	puts("PASS: hold through a one-cell edge band, no fresh acquisition there, clear on heading reset");
	scan.distances_cm[79] = 250;
	scan.distances_cm[158] = scan.distances_cm[159] = 250;
	result = guided();
	assert(near(result.suggested[2], 0.f));
	guided(30.f, zero);
	puts("PASS: protect swept radius after centre clears an edge, release outside the margin");

	// All forward-looking rays hit the same wall. A longer slant range does
	// not imply a way around it.
	for (int k = 0; k < 162; ++k) {
		const float x = Directions[k][0];
		scan.distances_cm[k] = x > .5f ? static_cast<uint16_t>(180.f / x) : ClearCode;
	}

	result = settle();
	assert(near(result.suggested[1], 0.f) && near(result.suggested[2], 0.f));

	for (auto &value : scan.distances_cm) { value = ClearCode; }

	scan.distances_cm[front] = 220;
	scan.distances_cm[down] = 10;
	result = settle();
	assert(near(result.suggested[1], 0.f) && near(result.suggested[2], 0.f));
	scan.distances_cm[down] = ClearCode;
	const float manual_descent[3] = {.6f, 0.f, .2f};
	result = guided(30.f, manual_descent);
	assert(near(result.suggested[1], 0.f) && near(result.suggested[2], .2f));
	result = guided(15.f);
	assert(result.suggested[0] > 0.f && fabsf(result.suggested[1]) <= result.suggested[0] * tanf(.26181f));
	assert(near(guided(30.f, retreat).suggested[0], -1.f));
	puts("PASS: guidance, release, altitude lock, corridor, unknown, angle, wall, ground, pilot override and mode");
	puts("PASS: explicit Land, mode transitions, XY hold, floor and wall, raw ranges, floor escape, ceiling, retreat, margin, delay, XYZ braking, stale, invalid, unknown");
}
