// Copyright (c) 2026, Team SOBITS
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// * Redistributions of source code must retain the above copyright notice, this
//   list of conditions and the following disclaimer.
//
// * Redistributions in binary form must reproduce the above copyright notice,
//   this list of conditions and the following disclaimer in the documentation
//   and/or other materials provided with the distribution.
//
// * Neither the name of the copyright holder nor the names of its
//   contributors may be used to endorse or promote products derived from this
//   software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.


#ifndef SOBITS_VLA_COMMON__JOY_BUTTON_HPP_
#define SOBITS_VLA_COMMON__JOY_BUTTON_HPP_

#include <cstddef>

#include <sensor_msgs/msg/joy.hpp>

namespace sobits_vla
{

// Index of a control in the button mapping:
//   n >= 0       button n
//   -n           axis n, pressed when > 0.5 (n = 2 .. 99; -1 means "not mapped")
//   -(100 + n)   axis n, pressed when < -0.5 (the other direction of a D-pad axis)
inline bool joyPressed(const sensor_msgs::msg::Joy & msg, int idx)
{
  if (idx == -1) {
    return false;
  }
  if (idx >= 0) {
    return static_cast<size_t>(idx) < msg.buttons.size() && msg.buttons[idx] != 0;
  }
  const bool reversed = idx <= -100;
  const size_t axis = static_cast<size_t>(reversed ? -idx - 100 : -idx);
  if (axis >= msg.axes.size()) {
    return false;
  }
  return reversed ? msg.axes[axis] < -0.5f : msg.axes[axis] > 0.5f;
}

}  // namespace sobits_vla

#endif  // SOBITS_VLA_COMMON__JOY_BUTTON_HPP_
