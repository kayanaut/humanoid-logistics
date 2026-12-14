# Copyright 2026 The humanoid-logistics authors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Contact settings of the physics-only grasp, frozen by the P1 contact tuning (issue #9).

DART in Gazebo Harmonic combines two friction coefficients with their minimum and ignores the
ODE soft-contact parameters. The palm pads keep the SDF default of 1.0, so the box friction sets
the grip. The skill server reads these values as parameter defaults; the reasons and the
measurements are in docs/performance/p1_contact_tuning.md.
"""

# Friction coefficient of the lumped palm-pad collisions: the SDF default, as no surface is set.
PALM_PAD_MU = 1.0

PHYSICS_GRASP = {
    # Palm travel into the box past first contact [m]. At 0.04 m the elbows came within
    # 1 mm of the torso; 0.01 m keeps the 5 mm self-clearance that the planner requires.
    'squeeze_m': 0.01,
    # Shift of the lift targets along the face, away from the torso [m]. Zero keeps the palms
    # where they touched the box.
    'lift_contact_offset': 0.0,
    # The waist stays fixed: turning it during the squeeze tilted the box by 16-33 degrees.
    'physics_use_waist': False,
    # A fixed palm roll keeps the box level; a free roll is tried only when no fixed-roll plan
    # keeps the self-clearance.
    'physics_free_roll': False,
    'physics_roll_fallback': True,
}
