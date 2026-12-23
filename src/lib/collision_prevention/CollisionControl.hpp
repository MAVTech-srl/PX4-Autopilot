/****************************************************************************
 *
 *   Copyright (c) 2018-2024 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#pragma once

#include <mathlib/mathlib.h>

// Dimension-independent parts of the PX4 collision prevention controller.
// The caller supplies the range lookup, in the same frame as the stick direction.
namespace collision_control
{
inline float cost(float range, float mean, float margin, float steps)
{
	return .5f * margin * steps - mean - range;
}

inline float scale(float distance, float margin, float speed, float position_gain)
{
	const float remaining = distance - margin;
	const float span = math::max(margin, speed / position_gain);
	return math::min(remaining > 0.f ? powf(remaining / span, 2.f) : remaining, 1.f);
}

template<typename Vector, typename TangentScale>
Vector constrainAcceleration(const Vector &direction, const Vector &normal, float magnitude,
			     float normal_scale, TangentScale tangent_scale)
{
	const float closing = direction.dot(normal);

	if (closing <= 0.f) { return direction * magnitude; }

	const Vector perpendicular = normal * closing;
	const Vector tangent = direction - perpendicular;
	return (tangent * tangent_scale(tangent) + perpendicular * normal_scale) * magnitude;
}

inline float compensation(float max_speed, float closing, float gain)
{
	return gain * math::min(max_speed - closing, 0.f);
}
}
