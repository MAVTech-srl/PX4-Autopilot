#pragma once

// SITL-only velocity constraints. Evaluation is separate from application to the active task.
#include "SphereLayout.hpp"
#include "SphereGuidance.hpp"
#include <math.h>
#include <lib/mathlib/mathlib.h>
#include <lib/matrix/matrix/math.hpp>
#include <lib/mathlib/math/TrajMath.hpp>
#include <uORB/topics/obstacle_sphere.h>
#include <uORB/topics/collision_shadow.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/vehicle_constraints.h>
#include <uORB/topics/estimator_aid_source1d.h>
#include <uORB/topics/estimator_status_flags.h>

namespace sphere3d
{
enum class Mode { Inactive, Position, Land };

inline Mode modeFor(const vehicle_status_s &status, bool auto_task)
{
	if (status.nav_state == vehicle_status_s::NAVIGATION_STATE_POSCTL) {
		return Mode::Position;
	}

	// A mission landing, RTL descent or failsafe must not inherit a pilot-selected Land exception.
	if (auto_task && !status.failsafe && status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LAND
	    && status.nav_state_user_intention == vehicle_status_s::NAVIGATION_STATE_AUTO_LAND) {
		return Mode::Land;
	}

	return Mode::Inactive;
}

// EKF2 intentionally clears global yaw alignment when fusing LOCAL_FRAME_FRD.
// A fresh local yaw is sufficient for a heading-relative sphere in this single-EKF SITL profile.
inline bool localYawValid(const estimator_status_flags_s &flags, const estimator_aid_source1d_s &yaw, uint64_t now)
{
	return flags.timestamp && now >= flags.timestamp && now - flags.timestamp < 1500000
	       && flags.cs_tilt_align && flags.cs_ev_yaw && flags.cs_ev_pos && !flags.cs_ev_yaw_fault && !flags.reject_yaw
	       && yaw.estimator_instance == 0 && yaw.fused && !yaw.innovation_rejected && yaw.time_last_fuse
	       && now >= yaw.time_last_fuse && now - yaw.time_last_fuse < 400000;
}

struct Limits {
	float margin;
	float delay;
	float horizontal;
	float up;
	float down;
	float jerk;

	bool valid() const
	{
		return isfinite(margin) && margin > 0.f && isfinite(delay) && delay >= 0.f
		       && isfinite(horizontal) && horizontal > 0.f && isfinite(up) && up > 0.f
		       && isfinite(down) && down > 0.f && isfinite(jerk) && jerk > 0.f;
	}
};

// Only the direct manual task has velocity authority with no acceleration feed-forward.
// In Land the autopilot retains the descent and position target. Never mutate other modes.
inline void apply(collision_shadow_s &report, trajectory_setpoint_s &sp, vehicle_constraints_s &constraints,
                  Mode mode, bool selected)
{
	if (!selected || mode == Mode::Inactive) { return; }

	report.enabled = true;

	if (report.status != 0) {
		// Keep invalid flight-task outputs intact for the native PX4 failsafe.
		if (mode == Mode::Position) {
			constraints.want_takeoff = false;

			for (int k = 0; k < 3; ++k) {
				if (isfinite(sp.velocity[k])) {
					sp.velocity[k] = 0.f;
					report.intervened = true;
				}
			}
		}

		return;
	}

	for (int k = 0; k < 3; ++k) {
		if (report.land_descent && k == 2) { continue; }

		if (isfinite(sp.velocity[k]) && isfinite(report.suggested[k])
		    && fabsf(sp.velocity[k] - report.suggested[k]) > 1.e-5f) {
			sp.velocity[k] = report.suggested[k];
			report.intervened = true;

			if (mode == Mode::Land && k < 2) {
				sp.acceleration[0] = sp.acceleration[1] = NAN;
			}
		}
	}

	if (mode == Mode::Position && !(sp.velocity[2] < -1.e-3f)) {
		constraints.want_takeoff = false;
	}
}

// A deflected stick disables the manual task's position lock. Near a stop,
// velocity control alone can drift through the margin. Capture a fixed target
// through stick release, otherwise the native lock re-anchors at the drifted pose.
struct StopLock {
	float x{NAN}, y{NAN}, z{NAN};
	uint8_t xy_reset{}, z_reset{};
	bool climbing{};

	void update(const vehicle_local_position_s &p, collision_shadow_s &r, trajectory_setpoint_s &sp)
	{
		const float requested_xy = hypotf(r.requested[0], r.requested[1]);
		const float limited_xy = hypotf(sp.velocity[0], sp.velocity[1]);
		const float limited_z = fabsf(sp.velocity[2]);

		const bool hold_xy = isfinite(x) && requested_xy < 1.e-6f;
		const bool hold_z = (isfinite(z) || climbing) && fabsf(r.requested[2]) < 1.e-6f;
		// With the throttle centred ManualAltitude still holds the old height.
		// Release that target during the climb and re-anchor when guidance ends.
		climbing = !r.status && fabsf(r.requested[2]) < 1.e-6f && sp.velocity[2] < -1.e-5f;

		if (p.xy_valid && isfinite(p.x) && isfinite(p.y) && (hold_xy || requested_xy > limited_xy + 1.e-5f)
		    && (limited_xy < 1.e-6f || (limited_z < 1.e-6f && limited_xy < (isfinite(x) ? .20f : .10f)))) {
			if (!isfinite(x) || xy_reset != p.xy_reset_counter) {
				x = p.x;
				y = p.y;
				xy_reset = p.xy_reset_counter;
			}

			sp.position[0] = x;
			sp.position[1] = y;
			sp.velocity[0] = sp.velocity[1] = 0.f;
			if (!r.status) { r.suggested[0] = r.suggested[1] = 0.f; }
			r.intervened = true;

		} else {
			x = y = NAN;
		}

		if (climbing) {
			sp.position[2] = z = NAN;

		} else if (p.z_valid && isfinite(p.z) && (hold_z || fabsf(r.requested[2]) > limited_z + 1.e-5f)
		    && (limited_z < 1.e-6f || (limited_xy < 1.e-6f && limited_z < (isfinite(z) ? .20f : .10f)))) {
			if (!isfinite(z) || z_reset != p.z_reset_counter) {
				z = p.z;
				z_reset = p.z_reset_counter;
			}

			sp.position[2] = z;
			sp.velocity[2] = 0.f;
			if (!r.status) { r.suggested[2] = 0.f; }
			r.intervened = true;

		} else {
			z = NAN;
		}
	}
};

class Observer
{
public:
	void record(const vehicle_local_position_s &p)
	{
		_history[_next] = {p.timestamp_sample, p.heading, p.heading_reset_counter};
		_next = (_next + 1) % 20;
	}

	bool receive(const obstacle_sphere_s &s, uint64_t now)
	{
		if (!s.timestamp_sample || s.timestamp_sample > now || s.timestamp_sample <= _scan.timestamp_sample) {
			return false;
		}

		_scan = s;
		return true;
	}

	bool active() const { return _scan.timestamp_sample != 0; }

	collision_shadow_s evaluate(const vehicle_local_position_s &p, const float *requested, uint64_t now,
				    const Limits &limits, Mode mode = Mode::Position, bool local_yaw = false,
				    Guidance *guide = nullptr, float angle_deg = 0.f, float max_climb = 0.f) const
	{
		collision_shadow_s r{};
		r.timestamp = now;
		r.timestamp_sample = _scan.timestamp_sample;
		r.age_s = static_cast<float>(now - r.timestamp_sample) * 1.e-6f;
		r.closest_m = NAN;
		r.margin_m = limits.margin;
		r.limiting_index = UINT16_MAX;
		r.measured[0] = p.vx;
		r.measured[1] = p.vy;
		r.measured[2] = p.vz;

		for (int k = 0; k < 3; ++k) {
			r.requested[k] = requested ? requested[k] : NAN;
			r.suggested[k] = NAN;
		}

		if (!active() || now < r.timestamp_sample || now - r.timestamp_sample >= 250000) {
			r.status = 1;
			return r;
		}

		if (_scan.layout_id != LayoutId || _scan.max_distance_cm != MaxDistanceCm) {
			r.status = 2;
			return r;
		}

		for (uint16_t value : _scan.distances_cm) {
			if (value == UINT16_MAX) {
				++r.unknown_count;

			} else if (value >= 32768 && (value & 32767) <= MaxDistanceCm) {
				++r.unknown_count;

			} else if (value <= MaxDistanceCm) {
				++r.hit_count;
				r.closest_m = fminf(r.closest_m, value * .01f);

			} else if (value != ClearCode) {
				r.status = 2;
				return r;
			}
		}

		if (!requested || mode == Mode::Inactive) {
			r.status = 4;
			return r;
		}

		// In Land, FlightTaskAuto can hold XY by position with both velocity fields unset.
		const bool land_descent = mode == Mode::Land && isfinite(requested[2]) && requested[2] > 0.f;
		const bool hold_xy = land_descent && isnan(requested[0]) && isnan(requested[1]);

		if (!limits.valid() || !p.v_xy_valid || !p.v_z_valid || (!p.heading_good_for_control && !local_yaw)
		    || !isfinite(p.heading)
		    || (!hold_xy && !finite3(requested)) || !finite3(r.measured)) {
			r.status = 5;
			return r;
		}

		uint64_t best = 40001;
		float yaw = NAN;

		for (const Sample &sample : _history) {
			const uint64_t dt = sample.t > r.timestamp_sample ? sample.t - r.timestamp_sample : r.timestamp_sample - sample.t;

			if (sample.t && dt < best && sample.reset == p.heading_reset_counter) {
				best = dt;
				yaw = sample.yaw;
			}
		}

		if (!isfinite(yaw)) {
			r.status = 3;
			return r;
		}

		const float c = cosf(yaw);
		const float s = sinf(yaw);
		// Keep PX4's own descent separate from the horizontal projection. This also
		// prevents oblique floor returns from turning a descent into a lateral command.
		r.land_descent = land_descent;
		const float x = hold_xy ? 0.f : requested[0];
		const float y = hold_xy ? 0.f : requested[1];
		float v[3] = {c * x + s * y, -s * x + c * y, land_descent ? 0.f : requested[2]};
		const float measured[3] = {c * p.vx + s * p.vy, -s * p.vx + c * p.vy,
					  land_descent ? fminf(p.vz, 0.f) : p.vz};
		float worst = 0.f;
		float bounds[162];

		for (int i = 0; i < 162; ++i) {
			bounds[i] = limit(_scan.distances_cm[i], r.age_s, limits, Directions[i], measured);
		}

		if (guide && mode == Mode::Position) {
			guide->steer(p, _scan.distances_cm, bounds, limits.margin, angle_deg, max_climb,
				     limits.delay + r.age_s, limits.horizontal, limits.jerk, measured, yaw, v);
		}

		// Project onto the half spaces of confirmed hits. Reject a residual violation
		// after the bounded iteration count instead of suggesting an unchecked vector.
		for (int pass = 0; pass < 4; ++pass) {
			bool changed = false;

			for (int i = 0; i < 162; ++i) {
				const uint16_t cm = _scan.distances_cm[i];

				if (cm > MaxDistanceCm) { continue; }

				const float *d = Directions[i];
				const float bound = bounds[i];
				r.braking |= dot(measured, d) > bound + .001f;
				const float excess = dot(v, d) - bound;

				if (excess > .0001f) {
					if (excess > worst) {
						worst = excess;
						r.limiting_index = i;
					}

					// Project in the subspace that can actually brake. If a
					// command is purely forward, a diagonal hit must limit it
					// to bound/d.x in one step, without inventing lateral motion.
					// Drop each saturated axis and redistribute the residual.
					for (int step = 0; step < 3; ++step) {
						const float remaining = dot(v, d) - bound;

						if (remaining <= .0001f) { break; }

						float norm_sq = 0.f;

						for (int k = 0; k < 3; ++k) {
							if (v[k] * d[k] > 0.f) { norm_sq += d[k] * d[k]; }
						}

						if (norm_sq < 1.e-8f) { break; }

						for (int k = 0; k < 3; ++k) {
							if (v[k] * d[k] > 0.f) {
								v[k] = math::constrain(v[k] - remaining * d[k] / norm_sq,
										       fminf(0.f, v[k]), fmaxf(0.f, v[k]));
							}
						}
					}

					changed = true;
				}
			}

			if (!changed) { break; }
		}

		for (int i = 0; i < 162; ++i) {
			const uint16_t cm = _scan.distances_cm[i];

			if (cm <= MaxDistanceCm && dot(v, Directions[i]) > bounds[i] + .001f) {
				v[0] = v[1] = v[2] = 0.f;
				r.limiting_index = i;
				break;
			}
		}

		// The nearest sampled direction must support the residual movement.
		const int i = nearest(v);
		const float speed = sqrtf(dot(v, v));
		const float bound = bounds[i];

		if (speed > bound) {
			r.limiting_index = i;

			// Braking can rotate an assisted climb into a gap between ToFs.
			// Only retain an existing climb, never add one or override pilot Z.
			if (guide && mode == Mode::Position && fabsf(requested[2]) < 1.e-6f
			    && v[2] < -1.e-5f && _scan.distances_cm[i] == UINT16_MAX) {
				v[0] = v[1] = 0.f;
				v[2] = -limitClimb(-v[2], bounds);

			} else {
				for (float &component : v) { component *= bound / speed; }
			}
		}

		if (guide && mode == Mode::Position) { guide->commit(v, yaw); }

		r.braking |= sqrtf(dot(measured, measured)) > bounds[nearest(measured)] + .001f;
		if (!hold_xy) {
			r.suggested[0] = c * v[0] - s * v[1];
			r.suggested[1] = s * v[0] + c * v[1];
		}

		r.suggested[2] = land_descent ? requested[2] : v[2];
		return r;
	}

private:
	// Dropping XY can remove motion away from an overhead obstacle.
	// Recheck the vertical ray and every confirmed hit for the new vector.
	float limitClimb(float climb, const float *bounds) const
	{
		constexpr int up = 12; // FRD, (0, 0, -1) on SphereLayout
		climb = fminf(climb, bounds[up]);

		for (int k = 0; k < 162; ++k) {
			const float projection = -Directions[k][2];

			if (_scan.distances_cm[k] <= MaxDistanceCm && projection > 0.f) {
				climb = fminf(climb, bounds[k] / projection);
			}
		}

		return climb;
	}

	static float limit(uint16_t code, float age, const Limits &limits, const float *d, const float *measured)
	{
		if (code == UINT16_MAX) { return 0.f; }

		// Raw range is measured from the vehicle centre. Subtract the envelope exactly once.
		const float distance = (code == ClearCode ? MaxDistanceCm : (code & 32767)) * .01f;
		const float closing = fmaxf(0.f, dot(measured, d));
		const float remaining = distance - limits.margin - closing * (age + limits.delay);

		if (remaining <= 0.f) { return 0.f; }

		// FRD: stopping a descent (+Z) requires upward acceleration, and vice versa.
		// Use a conservative ellipsoid for directions combining XY and Z.
		const float vertical = d[2] > 0.f ? limits.up : limits.down;
		const float a = 1.f / sqrtf((d[0] * d[0] + d[1] * d[1]) / (limits.horizontal * limits.horizontal)
					      + d[2] * d[2] / (vertical * vertical));
		return math::trajectory::computeMaxSpeedFromDistance(limits.jerk, a, remaining, 0.f);
	}

	static bool finite3(const float *v) { return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]); }
	static float dot(const float *a, const float *b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
	static int nearest(const float *v)
	{
		int best = 0;

		for (int i = 1; i < 162; ++i) {
			if (dot(v, Directions[i]) > dot(v, Directions[best])) { best = i; }
		}

		return best;
	}

	struct Sample { uint64_t t; float yaw; uint8_t reset; };
	Sample _history[20]{};
	unsigned _next{0};
	obstacle_sphere_s _scan{};
};
}
