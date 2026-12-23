#pragma once

#include "SphereLayout.hpp"
#include <lib/collision_prevention/CollisionControl.hpp>
#include <lib/matrix/matrix/math.hpp>
#include <lib/mathlib/math/TrajMath.hpp>
#include <uORB/topics/vehicle_local_position.h>

namespace sphere3d
{
class Guidance
{
	using Vec = matrix::Vector3f;
public:
	void reset()
	{
		_last = 0;
		_edge = {};
		_previous = Vec{};
		_acceleration = Vec{};
		_preferred = Vec{};
	}

	void configure(float speed, float position_gain, float velocity_gain)
	{
		_speed = speed;
		_position_gain = position_gain;
		_velocity_gain = velocity_gain;
	}

	static float activationDistance(float approach, float margin, float angle_deg,
					float delay, float accel, float jerk)
	{
		const float geometry = (margin + .30f) / tanf(fminf(angle_deg, 20.f) * DegToRad);
		const float brake = math::trajectory::computeBrakingDistanceFromVelocity(approach, jerk, accel, 2.f * accel);
		const float turn = geometry + approach * accel / jerk;
		return fminf(MaxDistanceCm * .01f, approach * delay + fmaxf(turn, margin + brake));
	}

	// Adapt the pilot's horizontal command in the heading frame of the scan.
	// Manual Z takes priority. The final braking envelope always runs afterwards.
	void steer(const vehicle_local_position_s &p, const uint16_t *ranges, const float *bounds,
		   float margin, float angle_deg, float max_climb, float delay, float accel, float jerk,
		   const float *measured, float yaw, float *command)
	{
		const float speed = hypotf(command[0], command[1]);

		if (speed < .15f || fabsf(command[2]) > 1.e-5f || !p.xy_valid || !p.z_valid
		    || !isfinite(p.x) || !isfinite(p.y) || !isfinite(p.z) || !(_speed > 0.f)
		    || !(_position_gain > 0.f && _velocity_gain > 0.f)) {
			reset();
			return;
		}

		const Vec stick{command[0] / speed, command[1] / speed, 0.f};
		const int centre = nearest(stick);
		const Vec velocity{measured};
		const float approach = fmaxf(speed, velocity.dot(stick));
		const Vec reference = rotate(stick, yaw);
		const bool continuous = _last && p.timestamp_sample > _last && p.timestamp_sample - _last <= 100000
					&& _reset == p.xy_reset_counter && _z_reset == p.z_reset_counter && _heading_reset == p.heading_reset_counter
					&& _reference.dot(reference) > .98f;

		// Remember the chosen transverse direction in NED independently of
		// braking. A slow turn of the stick can accumulate over many cycles.
		if (!continuous || _entry_stick.dot(reference) < .98f) { _preferred = Vec{}; }

		// During a climb, a suddenly longer front range does not certify
		// clearance below the aircraft. Keep the last front face as a
		// braking constraint in local coordinates for this stick command.
		const Vec position{p.x, p.y, p.z};

		if (!continuous || _edge.heading.dot(reference) < .98f || _edge.point(2) - p.z >= margin + .10f) {
			_edge = {};
		}

		const float closing = fmaxf(0.f, velocity.dot(stick));
		float edge_distance = _edge.active ? (_edge.point - position).dot(_edge.heading) : INFINITY;
		const Vec preferred = rotate(_preferred, -yaw);
		const Vec side{-stick(1), stick(0), 0.f};
		Vec direction = stick;
		bool lateral_only = false;

		if (angle_deg > 0.f && angle_deg <= 30.f && ranges[centre] != UINT16_MAX && metres(ranges[17]) > margin) {
			const float start = activationDistance(approach, margin, angle_deg, delay, accel, jerk);
			// A one-cell release band prevents a barely cleared edge from
			// repeatedly cancelling a valid choice. Never acquire in this band.
			const float radius = margin + (preferred.norm_squared() > .5f ? .10f : 0.f);
			// A centre ray can clear an edge while the protected radius still
			// intersects it. Use confirmed hits in the forward swept cylinder.
			int obstacle = -1;
			float ahead = start;
			bool release_band = true;

			for (int i = 0; i < 162; ++i) {
				if (ranges[i] > MaxDistanceCm) { continue; }

				const Vec hit = Vec{Directions[i]} * metres(ranges[i]);
				const float along = hit.dot(stick);
				const float lateral_sq = (hit - stick * along).norm_squared();
				const bool in_band = lateral_sq >= margin * margin;

				if (along <= .001f || along > start || lateral_sq >= radius * radius) { continue; }

				// A hit in the release band must never hide a threat inside the margin.
				if ((release_band && !in_band) || (release_band == in_band && along <= ahead)) {
					obstacle = i;
					ahead = along;
					release_band = in_band;
				}
			}

			// Only continue an already selected climb, with fresh coverage
			// on every commanded axis, when the edge falls between rays.
			if (edge_distance < ahead && preferred(2) < -KeepCosine && edge_distance > 0.f) {
				obstacle = centre;
				ahead = edge_distance;
				release_band = true;
			}

			if (obstacle >= 0 && metres(ranges[centre]) + .01f >= ahead) {
				const Vec ray{Directions[obstacle]};
				direction = select(stick, centre, ranges, bounds, margin, angle_deg, max_climb,
						   preferred, ahead, ray, release_band);

				// A narrow forward opening can close while the side remains
				// clear. Before reversing, try only the lateral part of an
				// established level detour. The boundary ray is evidence of a
				// gap, never a new steering command outside the guide cone.
				const float held = preferred.dot(side);

				if (fabsf(held) >= KeepCosine && direction.dot(side) * held <= 0.f) {
					const Vec axis = held > 0.f ? side : -side;
					const float angle = angle_deg * DegToRad;
					const int flank = nearest(axis);
					const int outer = nearest(stick * cosf(angle) + axis * sinf(angle));
					const Vec probe{Directions[outer]};

					if (fabsf(probe(2)) < .001f && probe.dot(axis) > .001f
					    && bounds[flank] > 0.f && metres(ranges[flank]) >= margin + .20f
					    && bounds[outer] > 0.f && metres(ranges[outer]) * probe.dot(stick) >= ahead + .18f) {
						direction = axis * fminf(_lateral_fraction, sinf(angle));
						lateral_only = true;
					}
				}
			}
		}

		const Vec offset = direction - stick * direction.dot(stick);

		if (offset.norm_squared() > 1.e-6f) {
			const Vec selected = rotate(offset.normalized(), yaw);

			if (selected.dot(_preferred) < KeepCosine) { _entry_stick = reference; }

			_preferred = selected;
			_lateral_fraction = fabsf(direction.dot(side));

		} else {
			_preferred = Vec{};
		}

		// Never move the remembered face farther away on a discontinuity.
		// A nearer front hit can raise the height needed to pass the edge.
		const float front = metres(ranges[centre]) * Vec{Directions[centre]}.dot(stick);

		if (_preferred(2) < -KeepCosine && ranges[centre] <= MaxDistanceCm && front <= edge_distance + .25f
		    && front <= activationDistance(approach, margin, angle_deg, delay, accel, jerk)) {
			if (!_edge.active) {
				_edge.heading = reference;
				_edge.point = position + reference * front;
				_edge.active = true;
			}

			edge_distance = fminf(front, edge_distance);
			_edge.point(0) = p.x + _edge.heading(0) * edge_distance;
			_edge.point(1) = p.y + _edge.heading(1) * edge_distance;
			_edge.point(2) = fminf(p.z, _edge.point(2));
		}

		float forward_limit = speed;

		if (_edge.active) {
			const float room = edge_distance - margin - .10f - closing * delay;
			forward_limit = room > 0.f ? fminf(speed, math::trajectory::computeMaxSpeedFromDistance(jerk, accel, room, 0.f)) : 0.f;
		}

		// In 3D the nearest return is often the floor. Select the nearest
		// *approaching* return and independently find the worst speed excess.
		float closest = INFINITY;
		Vec normal{}, brake{};
		float compensation = 0.f;

		for (int i = 0; i < 162; ++i) {
			if (ranges[i] > MaxDistanceCm) { continue; }

			const Vec ray{Directions[i]};
			const float distance = metres(ranges[i]);

			if (distance < closest && direction.dot(ray) > .001f) {
				closest = distance;
				normal = ray;
			}

			const float correction = collision_control::compensation(bounds[i], velocity.dot(ray), _velocity_gain);

			if (correction < compensation) {
				compensation = correction;
				brake = ray * correction;
			}
		}

		const auto scale = [&](float distance) {
			// Don't reverse a pilot command inside the envelope.
			return fmaxf(0.f, collision_control::scale(distance, margin, _speed, _position_gain));
		};
		const float drag = 2.f * accel / _speed;
		bool vertical_only = false;
		Vec drive = collision_control::constrainAcceleration(direction, normal, drag * speed,
				scale(closest), [&](const Vec &tangent) {
			const uint16_t code = ranges[nearest(tangent)];
			vertical_only = normal(2) > 0.f && direction(2) < -.001f && tangent(2) < -.001f && code == UINT16_MAX;
			return scale(metres(code));
		});

		// Above a lower edge the tangent can fall between ToFs. Drop XY
		// and keep only the selected climb, scaled by the measured ceiling.
		// The velocity limiter still checks all approaching returns.
		if (vertical_only) {
			drive = Vec{0.f, 0.f, drag * speed * direction(2) * scale(metres(ranges[12]))};
		}

		// ManualPosition consumes velocity. Integrate the modified acceleration
		// with PX4's stick drag and a vector jerk limit, storing state in NED.
		// Only the actually permitted velocity is fed back (see commit()).
		const float dt = continuous ? (p.timestamp_sample - _last) * 1.e-6f : .01f;
		const Vec prior = continuous ? _previous : reference * speed;

		if (!continuous) { _acceleration = Vec{}; }

		const Vec delta = rotate(drive + brake, yaw) - prior * drag - _acceleration;
		_acceleration += delta * fminf(1.f, jerk * dt / fmaxf(delta.norm(), 1.e-6f));
		Vec next = rotate(prior + _acceleration * dt, -yaw);
		_last = p.timestamp_sample;
		_reset = p.xy_reset_counter;
		_z_reset = p.z_reset_counter;
		_heading_reset = p.heading_reset_counter;
		_reference = reference;

		// A preference cannot generate motion on its own. Veto a generated
		// component immediately, including when a previously open ray closes.
		const float lateral = next.dot(side);
		const float along = lateral_only ? 0.f : math::constrain(next.dot(stick), 0.f, forward_limit);
		const float cross = lateral * direction.dot(side) > 1.e-6f ? lateral : 0.f;
		const float up = direction(2) < -.001f ? math::constrain(-next(2), 0.f, max_climb) : 0.f;
		next = vertical_only ? Vec{0.f, 0.f, -up} : stick * along + side * cross + Vec{0.f, 0.f, -up};
		// Braking can rotate an observed level detour into a blind sector.
		// The flank was independently validated above. Drop forward motion
		// before the full velocity checks, without releasing the stop lock
		// or manufacturing a new lateral component.
		if (fabsf(direction(2)) < 1.e-6f && along > 0.f && fabsf(cross) > 1.e-5f && ranges[nearest(next)] == UINT16_MAX) {
			next = side * cross;
		}

		next *= fminf(1.f, speed / fmaxf(next.norm(), 1.e-6f));
		next.copyTo(command);
	}

	void commit(const float *velocity, float yaw)
	{
		if (_last) { _previous = rotate(Vec{velocity}, yaw); }
	}

private:
	static constexpr float KeepCosine = .97f; // less than one sphere step
	static constexpr float DegToRad = .01745329252f;
	static float metres(uint16_t code) { return code == UINT16_MAX ? 0.f : .01f * (code == ClearCode ? MaxDistanceCm : (code & 32767)); }

	static Vec rotate(const Vec &v, float yaw)
	{
		const float c = cosf(yaw), s = sinf(yaw);
		return Vec{c * v(0) - s * v(1), s * v(0) + c * v(1), v(2)};
	}

	static int nearest(const Vec &v)
	{
		int best = 0;
		float score = -INFINITY;

		for (int i = 0; i < 162; ++i) {
			const float alignment = v.dot(Vec{Directions[i]});

			if (alignment > score) {
				best = i;
				score = alignment;
			}
		}

		return best;
	}

	static float meanDepth(const Vec &dir, const uint16_t *ranges, float margin)
	{
		float total = 0.f;
		int count = 0;

		for (int i = 0; i < 162; ++i) {
			if (dir.dot(Vec{Directions[i]}) > .936f) {
				total += ranges[i] == UINT16_MAX ? margin : metres(ranges[i]);
				++count;
			}
		}

		return count ? total / count : 0.f;
	}

	Vec select(const Vec &stick, int centre, const uint16_t *ranges, const float *bounds,
		   float margin, float angle_deg, float max_climb, const Vec &preferred,
		   float ahead, const Vec &obstacle, bool release_band) const
	{
		const float min_dot = cosf(angle_deg * DegToRad);
		const Vec side{-stick(1), stick(0), 0.f};
		bool keeping = false;
		Vec best = stick;
		float cost = collision_control::cost(ahead, meanDepth(stick, ranges, margin), margin, 0.f);

		// Inspect the whole upper half-cone, including diagonal climbs.
		// A level candidate between staggered rows must be clear in both.
		for (int i = 0; i < 162; ++i) {
			const Vec ray{Directions[i]};

			if (i == centre || ray(2) > 0.f || ray.dot(stick) < min_dot - .025f || bounds[i] <= 0.f) { continue; }

			for (int level = 1; level >= 0; --level) {
				Vec dir = ray;
				float mean = meanDepth(ray, ranges, margin);
				float reach = metres(ranges[i]) * ray.dot(stick);

				if (level && ray(2) < 0.f) {
					const int mirror = nearest(Vec{ray(0), ray(1), -ray(2)});
					mean = .5f * (mean + meanDepth(Vec{Directions[mirror]}, ranges, margin));
					reach = fminf(reach, metres(ranges[mirror]) * Vec{Directions[mirror]}.dot(stick));
					dir(2) = 0.f;
					dir.normalize();

				} else if (!level && (ray(2) >= 0.f || !(max_climb > 0.f) || bounds[12] <= 0.f)) {
					continue;
				}

				const float forward = dir.dot(stick);
				const float lateral = dir.dot(side);

				if (forward < min_dot || forward > .9999f || reach < ahead + .18f) { continue; }

				// As forward motion is braked the velocity approaches this
				// tangent. Independent side and ceiling coverage cannot prove
				// a diagonal between them is observed.
				const Vec offset = dir - stick * forward;

				if (offset.dot(obstacle) > .005f) { continue; }

				const int tangent = nearest(offset);

				if (bounds[tangent] <= 0.f || metres(ranges[tangent]) < margin + .20f) { continue; }

				if (fabsf(lateral) > .001f) {
					const int axis = nearest(lateral > 0.f ? side : -side);

					if (bounds[axis] <= 0.f || metres(ranges[axis]) < margin + .20f) { continue; }
				}

				if (dir(2) < 0.f && metres(ranges[12]) < margin + .20f) { continue; }

				// Revalidate the gap, tangent and both axes before giving
				// the current detour priority over newly scored alternatives.
				const bool matches = preferred.dot(offset.normalized()) >= KeepCosine;

				if (!matches && (keeping || release_band)) { continue; }

				const float steps = acosf(forward) / (16.f * DegToRad);
				float score = collision_control::cost(reach, mean, margin, steps);
				// Prefer a level opening on ties.
				if (!level) { score += .15f; }

				if ((matches && !keeping) || score < cost) {
					keeping = matches;
					cost = score;
					best = dir;
				}
			}
		}

		return best;
	}

	float _speed{1.2f}, _position_gain{1.f}, _velocity_gain{1.8f};
	uint64_t _last{};
	uint8_t _reset{}, _z_reset{}, _heading_reset{};
	struct Edge {
		bool active{};
		Vec point{}, heading{};
	} _edge{};
	float _lateral_fraction{};
	Vec _preferred{}, _entry_stick{};
	Vec _previous{}, _acceleration{}, _reference{};
};
}
