// SPDX-License-Identifier: MIT
#include "pose_publish.h"

#include "state_export.h"

#include <emscripten.h>
#include <stddef.h>
#include <stdlib.h>

// SIMD or no SIMD (NO_SIMD_BUILD.md): without SIMD every copy here is the plain loop of copy_bodies_only.
#if !defined( BOX2D_DISABLE_SIMD )
#include <wasm_simd128.h>
#endif

#define BLOCK_SLOTS ( 1 << B2_WEED_ROTATION_BLOCK_SHIFT )
#define EVERY_SLOT ( ~(uint64_t)0 )

_Static_assert( BLOCK_SLOTS == 64, "a word of body bits is a block of the rotation stamps" );

static const float* s_state = NULL;
static const int32_t* s_stamps = NULL;
static uint64_t* s_bodies = NULL;
static int s_capacity = 0;

void bind_pose_slots( const float* state, int capacity, const int32_t* stamps )
{
	free( s_bodies );
	s_bodies = (uint64_t*)calloc( (size_t)( capacity + BLOCK_SLOTS - 1 ) / BLOCK_SLOTS, sizeof( uint64_t ) );
	s_state = state;
	s_stamps = stamps;
	s_capacity = s_bodies == NULL ? 0 : capacity;
}

void set_pose_slot( int slot, int hasBody )
{
	if ( slot < 0 || slot >= s_capacity )
	{
		return;
	}
	const uint64_t bit = (uint64_t)1 << ( slot % BLOCK_SLOTS );
	if ( hasBody )
	{
		s_bodies[slot / BLOCK_SLOTS] |= bit;
	}
	else
	{
		s_bodies[slot / BLOCK_SLOTS] &= ~bit;
	}
}

static inline const float* channel( int index )
{
	return s_state + (size_t)index * s_capacity;
}

static inline void copy_block( float* restrict out, const float* restrict in )
{
#if defined( BOX2D_DISABLE_SIMD )
	for ( int k = 0; k < BLOCK_SLOTS; ++k )
	{
		out[k] = in[k];
	}
#else
	for ( int k = 0; k < BLOCK_SLOTS; k += 8 )
	{
		v128_t a = wasm_v128_load( in + k );
		v128_t b = wasm_v128_load( in + k + 4 );
		wasm_v128_store( out + k, a );
		wasm_v128_store( out + k + 4, b );
	}
#endif
}

/* Two columns of a block for its bodies; the other slots are neither read nor written. */
static inline void copy_bodies_only( float* outA, float* outB, const float* a, const float* b, uint64_t bodies )
{
	if ( bodies == EVERY_SLOT )
	{
		copy_block( outA, a );
		copy_block( outB, b );
		return;
	}
	/* A counted loop: taking each four out of the word as it is copied is a chain every step waits for. */
	for ( int k = 0; k < BLOCK_SLOTS; k += 4 )
	{
		uint32_t four = (uint32_t)( bodies >> k ) & 15u;
#if !defined( BOX2D_DISABLE_SIMD )
		if ( four == 15 )
		{
			wasm_v128_store( outA + k, wasm_v128_load( a + k ) );
			wasm_v128_store( outB + k, wasm_v128_load( b + k ) );
			continue;
		}
#endif
		for ( ; four != 0; four &= four - 1 )
		{
			const int i = k + __builtin_ctz( four );
			outA[i] = a[i];
			outB[i] = b[i];
		}
	}
}

/* The same in fours, which writes back the value a slot without a body holds: for columns only this worker writes. */
static inline void copy_bodies( float* outA, float* outB, const float* a, const float* b, uint64_t bodies )
{
#if defined( BOX2D_DISABLE_SIMD )
	copy_bodies_only( outA, outB, a, b, bodies );
#else
	if ( bodies == EVERY_SLOT )
	{
		copy_block( outA, a );
		copy_block( outB, b );
		return;
	}
	const v128_t lane = wasm_i32x4_const( 1, 2, 4, 8 );
	for ( int k = 0; k < BLOCK_SLOTS; k += 4 )
	{
		const int four = (int)( bodies >> k ) & 15;
		if ( four == 0 )
		{
			continue;
		}
		const v128_t mask = wasm_i32x4_eq( wasm_v128_and( wasm_i32x4_splat( four ), lane ), lane );
		wasm_v128_store( outA + k, wasm_v128_bitselect( wasm_v128_load( a + k ), wasm_v128_load( outA + k ), mask ) );
		wasm_v128_store( outB + k, wasm_v128_bitselect( wasm_v128_load( b + k ), wasm_v128_load( outB + k ), mask ) );
	}
#endif
}

/* x and y of every body into two columns of a float a slot. */
static void copy_positions( float* outX, float* outY )
{
	const float* x = channel( b2_weed_x );
	const float* y = channel( b2_weed_y );
	const int whole = s_capacity / BLOCK_SLOTS;
	for ( int w = 0; w < whole; ++w )
	{
		const int at = w * BLOCK_SLOTS;
		if ( s_bodies[w] != 0 )
		{
			copy_bodies( outX + at, outY + at, x + at, y + at, s_bodies[w] );
		}
	}
	/* The last slots of a table that is no multiple of 64: a four could reach past the column, into one that others write. */
	if ( whole * BLOCK_SLOTS < s_capacity )
	{
		const int at = whole * BLOCK_SLOTS;
		copy_bodies_only( outX + at, outY + at, x + at, y + at, s_bodies[whole] );
	}
}

/* Before the step: where every body is, into RigidBody's px and py. */
EMSCRIPTEN_KEEPALIVE
void snapshot_previous_pose( float* px, float* py )
{
	copy_positions( px, py );
}

/* After the step: every body's pose into a published buffer, the columns x, y, rotC and rotS of a float a slot. Rotations
   only in the blocks stamped after `since`, the epoch this buffer was last published at (WeedJS E-327), and only over the
   bodies' slots: a logic worker clears a slot's published rotation when it gives the slot a new life, at any time. */
EMSCRIPTEN_KEEPALIVE
void publish_pose( float* out, int since )
{
	const size_t column = (size_t)s_capacity;
	copy_positions( out, out + column );
	const float* c = channel( b2_weed_rot_c );
	const float* s = channel( b2_weed_rot_s );
	float* outC = out + column * 2;
	float* outS = out + column * 3;
	for ( int w = 0; w * BLOCK_SLOTS < s_capacity; ++w )
	{
		if ( s_bodies[w] == 0 || (int32_t)( (uint32_t)s_stamps[w] - (uint32_t)since ) <= 0 )
		{
			continue;
		}
		const int at = w * BLOCK_SLOTS;
		copy_bodies_only( outC + at, outS + at, c + at, s + at, s_bodies[w] );
	}
}
