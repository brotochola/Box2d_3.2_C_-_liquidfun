// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "box2d/math_functions.h"

#include <stdint.h>

/* WeedJS-shaped SoA: x, y, rotation(rad), vx, vy, angularVelocity, rotC, rotS, speed */
#define B2_STATE_EXPORT_CHANNELS 9

enum b2WeedStateChannel
{
	b2_weed_x = 0,
	b2_weed_y = 1,
	b2_weed_rotation = 2,
	b2_weed_vx = 3,
	b2_weed_vy = 4,
	b2_weed_angular_velocity = 5,
	b2_weed_rot_c = 6,
	b2_weed_rot_s = 7,
	/* WeedJS E-353: the length of the exported linear velocity, sqrt(vx * vx + vy * vy) (WeedJS's RigidBody.speed),
	   written with the velocities while b2WeedEnableSpeedExport has it on. */
	b2_weed_speed = 8,
};

void b2BindStateExportBuffer( float* buffer, int bodyCount );
void b2BindWeedExport( float* x, float* y, float* rotation, float* vx, float* vy, float* angularVelocity,
					   float* rotC, float* rotS, float* speed, uint8_t* sleeping, int entityCapacity );
/* WeedJS E-353: whether each export of a body's velocities also writes its speed channel. Off by default, so a scene
   that reads no speed pays nothing; while off the channel keeps what it holds. The setting is kept across binds. */
void b2WeedEnableSpeedExport( int enabled );
int b2GetStateExportCapacity( void );
void b2ExportBodyState( int entityIndex, b2WorldTransform transform, b2Vec2 linearVelocity, float angularVelocity );

/* WeedJS E-325: the step's moved bodies by awake index (the finalize's sim index), which step_world's export compacts in
   order into WeedJS's moved list: an awake body's slot when its export found the pose changed, -1 when it did not (or
   the body has no slot), and the slot with B2_WEED_MOVED_FELL_ASLEEP for a body the step put to sleep. */
#define B2_WEED_MOVED_FELL_ASLEEP 0x40000000
/* Room for a step's awake bodies (the solver's setup, serial). Nothing without bound channels. */
void b2WeedPrepareMoved( int awakeBodyCount );
/* The array and how many entries it holds (0 and NULL before the first step with awake bodies). */
const int32_t* b2WeedMovedBodies( int* capacity );
/* WeedJS E-181, E-325: the export of an awake body at the end of its step (the finalize, or the bullet stage after a
   fast bullet's time of impact), with the body's userData (its slot): b2ExportBodyState, except that a pose equal to the
   one the channels hold writes the velocities only; the slot or -1 goes to the step's moved entry at simIndex.
   E-353: linearSpeed is b2Length( linearVelocity ), which the finalize computes anyway for its sleep test. */
void b2WeedExportAwakeBody( int simIndex, intptr_t userData, b2WorldTransform transform, b2Vec2 linearVelocity,
							float angularVelocity, float linearSpeed );
/* WeedJS E-325: a body put to sleep (b2TrySleepIsland) with its move index in the step that finalized it
   (B2_NULL_INDEX when none): that step's moved entry gets B2_WEED_MOVED_FELL_ASLEEP. */
void b2WeedBodyFellAsleep( int moveIndex, intptr_t userData );
/* WeedJS E-327: rotation stamps, one word per block of 1 << B2_WEED_ROTATION_BLOCK_SHIFT slots, and the epoch word they
   take. Whenever an export writes a slot's rotation (the step's export of a body that turned, and every whole export:
   commands, creation, a body that fell asleep), its block gets the epoch, so WeedJS's publishPose copies rotations only in
   the blocks stamped since the pose buffer it writes was last written; WeedJS advances the epoch after each publish.
   NULL stamps (or none bound): nothing is stamped. */
#define B2_WEED_ROTATION_BLOCK_SHIFT 6
void b2BindWeedRotationStamps( int32_t* stamps, int32_t* epoch, int blockCount );
/* WeedJS E-181: the velocity channels alone. */
void b2ExportBodyVelocity( int entityIndex, b2Vec2 linearVelocity, float angularVelocity );
void b2ExportBodySleeping( int entityIndex, int sleeping );

/* WeedJS E-288: logic's accelerations, the RigidBody columns of the slots (entity index = body userData). The weed glue
   binds them before a step (bodies_apply_accelerations); that step's first substep takes them and, in its velocity
   integration, adds to each awake body's force ax, ay times its mass (1 when not positive) and to its torque
   angularAccel times its inertia (its mass when not positive) unless its rotation is fixed: what one
   b2Body_ApplyForceToCenter and b2Body_ApplyTorque per body did. inertia and fixedRotation may be NULL. */
typedef struct b2WeedAccelColumns
{
	const float* ax;
	const float* ay;
	const float* angularAccel;
	const float* mass;
	const float* inertia;
	const uint8_t* fixedRotation;
	int capacity;
} b2WeedAccelColumns;

void b2BindWeedAccelerations( const b2WeedAccelColumns* columns );
/* The columns bound for the step about to run, or NULL; clears the binding, so one step applies them once. */
const b2WeedAccelColumns* b2TakeWeedAccelerations( void );
