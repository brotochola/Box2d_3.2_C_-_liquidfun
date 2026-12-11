// liquidfun-c - src/lf_contact_search.c
// SPDX-License-Identifier: Zlib

// Every later pass works from these contacts' bits, and -ffast-math lets a compiler order the arithmetic as it likes. This
// file is built without it (wasm/CMakeLists.txt): the order is the one written, so the lanes, the plain loop and the next
// compiler give the same bits.

#include "lf_contact_search.h"

#include <math.h>
#include <stdlib.h>

// SIMD or no SIMD (NO_SIMD_BUILD.md): the run's search below is written both ways.
#if defined( __EMSCRIPTEN__ ) && !defined( BOX2D_DISABLE_SIMD )
#define LF_WASM_LANES
#include <wasm_simd128.h>
#endif

// Particles nearer than this (squared) have no direction to push each other in.
#define LEAST_DISTANCE_SQR 1e-9f

bool lfContactList_Reserve( lfContactList* list, int need )
{
	if ( need <= list->capacity )
	{
		return true;
	}
	int capacity = list->capacity < 256 ? 256 : list->capacity;
	while ( capacity < need )
	{
		capacity *= 2;
	}
	lfParticleContact* grown = (lfParticleContact*)realloc( list->at, (size_t)capacity * sizeof( lfParticleContact ) );
	if ( grown == NULL )
	{
		return false;
	}
	list->at = grown;
	list->capacity = capacity;
	return true;
}

typedef struct Reach
{
	float diameterSqr;
	float invDiameter;
} Reach;

// Particle i at (px, py) against the places [from, to) of the sorted particles. Contacts go to `out`, which has room for
// one a place and LF_LANES more; returns where the next one goes.
#if defined( LF_WASM_LANES )

static inline lfParticleContact* SearchRun( const lfCells* cells, int i, float px, float py, uint32_t from, uint32_t to,
											Reach reach, lfParticleContact* out )
{
	const v128_t x = wasm_f32x4_splat( px );
	const v128_t y = wasm_f32x4_splat( py );
	const v128_t a = wasm_i32x4_splat( i );
	const v128_t one = wasm_f32x4_splat( 1.0f );
	for ( uint32_t at = from; at < to; at += LF_LANES )
	{
		const v128_t dx = wasm_f32x4_sub( wasm_v128_load( cells->x + at ), x );
		const v128_t dy = wasm_f32x4_sub( wasm_v128_load( cells->y + at ), y );
		const v128_t d = wasm_f32x4_add( wasm_f32x4_mul( dx, dx ), wasm_f32x4_mul( dy, dy ) );
		const v128_t b = wasm_u32x4_load16x4( cells->id + at );
		const v128_t inReach = wasm_v128_and( wasm_f32x4_lt( d, wasm_f32x4_splat( reach.diameterSqr ) ),
										   wasm_f32x4_gt( d, wasm_f32x4_splat( LEAST_DISTANCE_SQR ) ) );
		uint32_t hits = wasm_i32x4_bitmask( wasm_v128_and( inReach, wasm_i32x4_gt( b, a ) ) );
		if ( to - at < LF_LANES )
		{
			hits &= ( 1u << ( to - at ) ) - 1u;
		}
		if ( hits == 0 )
		{
			continue;
		}
		const v128_t rough = wasm_f32x4_div( one, wasm_f32x4_sqrt( d ) );
		const v128_t inv = wasm_f32x4_mul(
			wasm_f32x4_add( wasm_f32x4_mul( wasm_f32x4_mul( rough, rough ), wasm_f32x4_mul( d, wasm_f32x4_splat( -0.5f ) ) ),
							wasm_f32x4_splat( 1.5f ) ),
			rough );
		const v128_t ab = wasm_v128_or( a, wasm_i32x4_shl( b, 16 ) );
		const v128_t nx = wasm_f32x4_mul( dx, inv );
		const v128_t ny = wasm_f32x4_mul( dy, inv );
		const v128_t weight =
			wasm_f32x4_sub( one, wasm_f32x4_mul( wasm_f32x4_mul( d, wasm_f32x4_splat( reach.invDiameter ) ), inv ) );
		const v128_t low = wasm_i32x4_shuffle( ab, nx, 0, 4, 1, 5 );
		const v128_t high = wasm_i32x4_shuffle( ab, nx, 2, 6, 3, 7 );
		const v128_t low2 = wasm_i32x4_shuffle( ny, weight, 0, 4, 1, 5 );
		const v128_t high2 = wasm_i32x4_shuffle( ny, weight, 2, 6, 3, 7 );
		// All four are written, and `out` moves on only past a contact.
		wasm_v128_store( out, wasm_i64x2_shuffle( low, low2, 0, 2 ) );
		out += hits & 1;
		wasm_v128_store( out, wasm_i64x2_shuffle( low, low2, 1, 3 ) );
		out += ( hits >> 1 ) & 1;
		wasm_v128_store( out, wasm_i64x2_shuffle( high, high2, 0, 2 ) );
		out += ( hits >> 2 ) & 1;
		wasm_v128_store( out, wasm_i64x2_shuffle( high, high2, 1, 3 ) );
		out += hits >> 3;
	}
	return out;
}

#else

static inline lfParticleContact* SearchRun( const lfCells* cells, int i, float px, float py, uint32_t from, uint32_t to,
											Reach reach, lfParticleContact* out )
{
	for ( uint32_t at = from; at < to; ++at )
	{
		const int b = cells->id[at];
		const float dx = cells->x[at] - px;
		const float dy = cells->y[at] - py;
		const float d = dx * dx + dy * dy;
		if ( b > i && d < reach.diameterSqr && d > LEAST_DISTANCE_SQR )
		{
			const float rough = 1.0f / sqrtf( d );
			const float inv = ( ( rough * rough ) * ( d * -0.5f ) + 1.5f ) * rough;
			out->a = (uint16_t)i;
			out->b = (uint16_t)b;
			out->normal = ( b2Vec2 ){ dx * inv, dy * inv };
			out->weight = 1.0f - ( d * reach.invDiameter ) * inv;
			out++;
		}
	}
	return out;
}

#endif

void lfFindContacts( const lfCells* cells, const float* x, const float* y, float diameter, int first, int last,
					 lfContactList* list )
{
	const Reach reach = { diameter * diameter, cells->invSize };
	for ( int i = first; i < last; ++i )
	{
		const uint32_t bucket = cells->bucketOf[i];
		for ( int row = -1; row <= 1; ++row )
		{
			const uint16_t* run = cells->start + ( ( bucket + (uint32_t)row * cells->stride - 1u ) & cells->mask );
			const uint32_t from = run[0];
			const uint32_t to = run[3];
			if ( !lfContactList_Reserve( list, list->count + (int)( to - from ) + LF_LANES ) )
			{
				return;
			}
			lfParticleContact* out = list->at + list->count;
			list->count += (int)( SearchRun( cells, i, x[i], y[i], from, to, reach, out ) - out );
		}
	}
}
