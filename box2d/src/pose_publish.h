// SPDX-License-Identifier: MIT
#pragma once

#include <stdint.h>

/* WeedJS W15: the pose WeedJS draws from (x, y, rotC, rotS) and the previous one, copied out of the state channels for the
   slots that hold a body. One bit a slot, 64 slots a word, so a word is also a block of the rotation stamps
   (B2_WEED_ROTATION_BLOCK_SHIFT). */

/* No slot holds a body yet. state: the channels b2BindWeedExport takes, capacity floats each; stamps: the rotation stamps. */
void bind_pose_slots( const float* state, int capacity, const int32_t* stamps );
void set_pose_slot( int slot, int hasBody );
