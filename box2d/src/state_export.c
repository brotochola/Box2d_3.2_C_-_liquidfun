// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

#include "state_export.h"

#include "platform.h"

#include <stdlib.h>
#include <string.h>

static float* g_channels[B2_STATE_EXPORT_CHANNELS];
static uint8_t* g_sleeping = NULL;
static int g_capacity;
/* WeedJS E-353: the bound speed channel, and whether the exports write it (g_channels[b2_weed_speed] is NULL while off). */
static float* g_speed_channel = NULL;
static int g_speed_export = 0;
/* WeedJS E-325: the step's moved entries by sim index (b2WeedMovedBodies), and how many it has room for. */
static int32_t* g_moved = NULL;
static int g_moved_capacity = 0;

/* WeedJS E-327: the rotation stamps and their epoch (b2BindWeedRotationStamps), b2AtomicInt over WeedJS's int32 words. */
static b2AtomicInt* g_rotation_stamps = NULL;
static b2AtomicInt* g_rotation_epoch = NULL;
static int g_rotation_stamp_count = 0;

void b2BindWeedRotationStamps( int32_t* stamps, int32_t* epoch, int blockCount )
{
	int bound = stamps != NULL && epoch != NULL && blockCount > 0;
	g_rotation_stamps = bound ? (b2AtomicInt*)stamps : NULL;
	g_rotation_epoch = bound ? (b2AtomicInt*)epoch : NULL;
	g_rotation_stamp_count = bound ? blockCount : 0;
}

/* E-327: the block of a slot whose rotation an export writes takes the epoch. Read before it is written, so the bodies of
   a block that turn together on several workers write its word once a step, not once each. */
static inline void b2StampRotation( int entityIndex )
{
	int block = entityIndex >> B2_WEED_ROTATION_BLOCK_SHIFT;
	if ( block >= g_rotation_stamp_count )
	{
		return;
	}
	int epoch = b2AtomicLoadInt( g_rotation_epoch );
	if ( b2AtomicLoadInt( g_rotation_stamps + block ) != epoch )
	{
		b2AtomicStoreInt( g_rotation_stamps + block, epoch );
	}
}

/* WeedJS E-288: the accelerations bound for the next step (b2BindWeedAccelerations), taken once by its solver. */
static b2WeedAccelColumns g_accel;
static int g_accel_bound = 0;

void b2BindWeedAccelerations( const b2WeedAccelColumns* columns )
{
	g_accel = *columns;
	g_accel_bound = 1;
}

const b2WeedAccelColumns* b2TakeWeedAccelerations( void )
{
	if ( g_accel_bound == 0 )
	{
		return NULL;
	}
	g_accel_bound = 0;
	return &g_accel;
}

int b2GetStateExportCapacity( void )
{
	return g_capacity;
}

void b2BindWeedExport( float* x, float* y, float* rotation, float* vx, float* vy, float* angularVelocity,
					   float* rotC, float* rotS, float* speed, uint8_t* sleeping, int entityCapacity )
{
	g_capacity = entityCapacity;
	g_channels[b2_weed_x] = x;
	g_channels[b2_weed_y] = y;
	g_channels[b2_weed_rotation] = rotation;
	g_channels[b2_weed_vx] = vx;
	g_channels[b2_weed_vy] = vy;
	g_channels[b2_weed_angular_velocity] = angularVelocity;
	g_channels[b2_weed_rot_c] = rotC;
	g_channels[b2_weed_rot_s] = rotS;
	g_speed_channel = speed;
	g_channels[b2_weed_speed] = g_speed_export ? speed : NULL;
	g_sleeping = sleeping;
	if ( entityCapacity <= 0 )
	{
		for ( int i = 0; i < B2_STATE_EXPORT_CHANNELS; ++i )
		{
			g_channels[i] = NULL;
		}
		g_speed_channel = NULL;
		g_sleeping = NULL;
		g_capacity = 0;
	}
}

void b2WeedEnableSpeedExport( int enabled )
{
	g_speed_export = enabled != 0;
	g_channels[b2_weed_speed] = g_speed_export ? g_speed_channel : NULL;
}

/* WeedJS E-353: a body's speed, stored only when it changed, so a still body's line stays in the cache of the WeedJS
   workers that read it. The caller has checked the index. */
static inline void b2ExportSpeed( int entityIndex, float speed )
{
	float* channel = g_channels[b2_weed_speed];
	if ( channel != NULL && channel[entityIndex] != speed )
	{
		channel[entityIndex] = speed;
	}
}

/* E-353: the speed of a velocity exported without its length at hand (commands, the step's serial re-exports). */
static inline void b2ExportSpeedOf( int entityIndex, b2Vec2 linearVelocity )
{
	if ( g_channels[b2_weed_speed] != NULL )
	{
		b2ExportSpeed( entityIndex, b2Length( linearVelocity ) );
	}
}

void b2BindStateExportBuffer( float* buffer, int bodyCount )
{
	if ( buffer == NULL || bodyCount <= 0 )
	{
		b2BindWeedExport( NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, 0 );
		return;
	}

	b2BindWeedExport( buffer + 0 * bodyCount, buffer + 1 * bodyCount, buffer + 2 * bodyCount, buffer + 3 * bodyCount,
					  buffer + 4 * bodyCount, buffer + 5 * bodyCount, buffer + 6 * bodyCount, buffer + 7 * bodyCount,
					  buffer + 8 * bodyCount, NULL, bodyCount );
}

/* WeedJS E-308: the step's export of a body that moved. One that moved without turning (a fixed rotation: Predator's
   people) keeps the rotation the channels hold, so its angle (an atan2) is not computed again and the three columns
   WeedJS's other workers read are not written with the values they hold (each write takes the line from a reader's
   cache). Only from the step: there the channels hold what the last export wrote, while a command (setRotationCS) may
   have written rotC and rotS for the export that follows it to complete with the angle. The caller has checked the
   channels and the index. */
static void b2ExportMovedBodyState( int entityIndex, b2WorldTransform transform, b2Vec2 linearVelocity, float angularVelocity,
									float linearSpeed )
{
	g_channels[b2_weed_x][entityIndex] = transform.p.x;
	g_channels[b2_weed_y][entityIndex] = transform.p.y;
	g_channels[b2_weed_vx][entityIndex] = linearVelocity.x;
	g_channels[b2_weed_vy][entityIndex] = linearVelocity.y;
	g_channels[b2_weed_angular_velocity][entityIndex] = angularVelocity;
	b2ExportSpeed( entityIndex, linearSpeed );
	float* rotC = g_channels[b2_weed_rot_c];
	float* rotS = g_channels[b2_weed_rot_s];
	if ( rotC[entityIndex] != transform.q.c || rotS[entityIndex] != transform.q.s )
	{
		if ( g_channels[b2_weed_rotation] != NULL )
		{
			g_channels[b2_weed_rotation][entityIndex] = b2Atan2( transform.q.s, transform.q.c );
		}
		rotC[entityIndex] = transform.q.c;
		rotS[entityIndex] = transform.q.s;
		b2StampRotation( entityIndex );
	}
	b2ExportBodySleeping( entityIndex, 0 );
}

/* WeedJS E-181: the export of an awake body at the end of its step; 1 when it wrote the pose (the body moved), 0 when the
   pose was the one the channels hold (only the velocities written). The caller has checked the index. */
static int b2ExportBodyStateIfMoved( int entityIndex, b2WorldTransform transform, b2Vec2 linearVelocity, float angularVelocity,
									 float linearSpeed )
{
	if ( g_channels[b2_weed_x] == NULL || g_channels[b2_weed_rot_c] == NULL || g_channels[b2_weed_rot_s] == NULL )
	{
		b2ExportBodyState( entityIndex, transform, linearVelocity, angularVelocity );
		return 1;
	}

	/* The channels hold what the last export wrote (WeedJS reads them as Transform.x, y, rotC and rotS), and Box2D
	   finalizes every awake body every step, moved or not. */
	if ( g_channels[b2_weed_x][entityIndex] == (float)transform.p.x && g_channels[b2_weed_y][entityIndex] == (float)transform.p.y &&
		 g_channels[b2_weed_rot_c][entityIndex] == transform.q.c && g_channels[b2_weed_rot_s][entityIndex] == transform.q.s )
	{
		g_channels[b2_weed_vx][entityIndex] = linearVelocity.x;
		g_channels[b2_weed_vy][entityIndex] = linearVelocity.y;
		g_channels[b2_weed_angular_velocity][entityIndex] = angularVelocity;
		b2ExportSpeed( entityIndex, linearSpeed );
		b2ExportBodySleeping( entityIndex, 0 );
		return 0;
	}

	b2ExportMovedBodyState( entityIndex, transform, linearVelocity, angularVelocity, linearSpeed );
	return 1;
}

void b2WeedPrepareMoved( int awakeBodyCount )
{
	if ( g_capacity <= 0 || awakeBodyCount <= g_moved_capacity )
	{
		return;
	}
	int capacity = awakeBodyCount + awakeBodyCount / 2;
	int32_t* moved = (int32_t*)realloc( g_moved, sizeof( int32_t ) * (size_t)capacity );
	if ( moved != NULL )
	{
		g_moved = moved;
		g_moved_capacity = capacity;
	}
}

const int32_t* b2WeedMovedBodies( int* capacity )
{
	*capacity = g_moved_capacity;
	return g_moved;
}

void b2WeedExportAwakeBody( int simIndex, intptr_t userData, b2WorldTransform transform, b2Vec2 linearVelocity,
							float angularVelocity, float linearSpeed )
{
	int32_t moved = -1;
	if ( userData >= 0 && userData < g_capacity &&
		 b2ExportBodyStateIfMoved( (int)userData, transform, linearVelocity, angularVelocity, linearSpeed ) )
	{
		moved = (int32_t)userData;
	}
	if ( simIndex < g_moved_capacity )
	{
		g_moved[simIndex] = moved;
	}
}

void b2WeedBodyFellAsleep( int moveIndex, intptr_t userData )
{
	if ( moveIndex >= 0 && moveIndex < g_moved_capacity && userData >= 0 && userData < g_capacity )
	{
		g_moved[moveIndex] = (int32_t)userData | B2_WEED_MOVED_FELL_ASLEEP;
	}
}

void b2ExportBodyVelocity( int entityIndex, b2Vec2 linearVelocity, float angularVelocity )
{
	if ( g_channels[b2_weed_vx] == NULL || entityIndex < 0 || entityIndex >= g_capacity )
	{
		return;
	}
	g_channels[b2_weed_vx][entityIndex] = linearVelocity.x;
	g_channels[b2_weed_vy][entityIndex] = linearVelocity.y;
	g_channels[b2_weed_angular_velocity][entityIndex] = angularVelocity;
	b2ExportSpeedOf( entityIndex, linearVelocity );
}

void b2ExportBodySleeping( int entityIndex, int sleeping )
{
	if ( g_sleeping == NULL || entityIndex < 0 || entityIndex >= g_capacity )
	{
		return;
	}
	g_sleeping[entityIndex] = sleeping ? 1 : 0;
}

void b2ExportBodyState( int entityIndex, b2WorldTransform transform, b2Vec2 linearVelocity, float angularVelocity )
{
	if ( g_channels[b2_weed_x] == NULL || entityIndex < 0 || entityIndex >= g_capacity )
	{
		return;
	}

	g_channels[b2_weed_x][entityIndex] = transform.p.x;
	g_channels[b2_weed_y][entityIndex] = transform.p.y;
	/* Angle for JS API; facing for render stays in rotC/rotS. */
	if ( g_channels[b2_weed_rotation] != NULL )
	{
		g_channels[b2_weed_rotation][entityIndex] = b2Atan2( transform.q.s, transform.q.c );
	}
	g_channels[b2_weed_vx][entityIndex] = linearVelocity.x;
	g_channels[b2_weed_vy][entityIndex] = linearVelocity.y;
	g_channels[b2_weed_angular_velocity][entityIndex] = angularVelocity;
	b2ExportSpeedOf( entityIndex, linearVelocity );
	if ( g_channels[b2_weed_rot_c] != NULL )
	{
		g_channels[b2_weed_rot_c][entityIndex] = transform.q.c;
	}
	if ( g_channels[b2_weed_rot_s] != NULL )
	{
		g_channels[b2_weed_rot_s][entityIndex] = transform.q.s;
	}
	/* E-327: always, not only when the rotation changed: before a command WeedJS's logic may already have written the
	   rotation it sets (setRotationCS), and the pose buffers still need it. */
	b2StampRotation( entityIndex );
	b2ExportBodySleeping( entityIndex, 0 );
}
