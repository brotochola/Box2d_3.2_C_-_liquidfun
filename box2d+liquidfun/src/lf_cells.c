// liquidfun-c - src/lf_cells.c
// SPDX-License-Identifier: Zlib

// A position can be NaN: -ffast-math would drop the order of the comparisons that keep it inside the table, so
// wasm/CMakeLists.txt builds this file without it.

#include "lf_cells.h"

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

// SIMD or no SIMD (NO_SIMD_BUILD.md): each loop's tail, one particle at a time, is all of it without SIMD.
#if defined( __EMSCRIPTEN__ ) && !defined( BOX2D_DISABLE_SIMD )
#define LF_WASM_LANES
#include <wasm_simd128.h>
#endif

#define MIN_BUCKETS 256
// A run of three cells ends at most this far past the last bucket.
#define END_BUCKETS 3
// Cell numbers stay within this, so that one more or a step never overflows.
#define CELL_LIMIT ( 1 << 30 )

static int MinInt( int a, int b )
{
	return a < b ? a : b;
}

static int MaxInt( int a, int b )
{
	return a > b ? a : b;
}

static int CellOf( float position, float invSize )
{
	float cell = floorf( position * invSize );
	return cell >= (float)CELL_LIMIT ? CELL_LIMIT : cell > (float)-CELL_LIMIT ? (int)cell : -CELL_LIMIT;
}

// At least four buckets a particle: a power of two, and more than twice the particles (see StartAtGap).
static int MostBuckets( int count )
{
	int buckets = MIN_BUCKETS;
	while ( buckets < count * 4 )
	{
		buckets *= 2;
	}
	return buckets;
}

bool lfCells_Reserve( lfCells* cells, int capacity )
{
	const size_t places = (size_t)capacity + LF_LANES;
	const size_t starts = (size_t)MostBuckets( capacity ) + END_BUCKETS;
	float* block = (float*)malloc( places * ( 2 * sizeof( float ) + sizeof( uint16_t ) ) +
								   (size_t)capacity * ( 2 * sizeof( float ) + sizeof( uint32_t ) ) +
								   starts * sizeof( uint16_t ) );
	if ( block == NULL )
	{
		return false;
	}
	free( cells->x );
	cells->x = block;
	cells->y = block + places;
	cells->seenX = cells->y + places;
	cells->seenY = cells->seenX + capacity;
	cells->hasSeen = false;
	cells->bucketOf = (uint32_t*)( cells->seenY + capacity );
	cells->start = (uint16_t*)( cells->bucketOf + capacity );
	cells->id = cells->start + starts;
	cells->count = 0;
	cells->x1 = cells->x0 - 1;
	return true;
}

void lfCells_Free( lfCells* cells )
{
	free( cells->x );
	*cells = ( lfCells ){ 0 };
}

static void FindBox( lfCells* cells, const float* x, const float* y, int count )
{
	float lowX = FLT_MAX, lowY = FLT_MAX, highX = -FLT_MAX, highY = -FLT_MAX;
	int i = 0;
#if defined( LF_WASM_LANES )
	v128_t low = wasm_f32x4_splat( FLT_MAX ), high = wasm_f32x4_splat( -FLT_MAX );
	v128_t lowRow = low, highRow = high;
	for ( ; i + 4 <= count; i += 4 )
	{
		const v128_t px = wasm_v128_load( x + i );
		const v128_t py = wasm_v128_load( y + i );
		low = wasm_f32x4_pmin( low, px );
		high = wasm_f32x4_pmax( high, px );
		lowRow = wasm_f32x4_pmin( lowRow, py );
		highRow = wasm_f32x4_pmax( highRow, py );
	}
	float lanes[4][4];
	wasm_v128_store( lanes[0], low );
	wasm_v128_store( lanes[1], high );
	wasm_v128_store( lanes[2], lowRow );
	wasm_v128_store( lanes[3], highRow );
	for ( int k = 0; k < 4; ++k )
	{
		lowX = lanes[0][k] < lowX ? lanes[0][k] : lowX;
		highX = lanes[1][k] > highX ? lanes[1][k] : highX;
		lowY = lanes[2][k] < lowY ? lanes[2][k] : lowY;
		highY = lanes[3][k] > highY ? lanes[3][k] : highY;
	}
#endif
	for ( ; i < count; ++i )
	{
		lowX = x[i] < lowX ? x[i] : lowX;
		highX = x[i] > highX ? x[i] : highX;
		lowY = y[i] < lowY ? y[i] : lowY;
		highY = y[i] > highY ? y[i] : highY;
	}
	cells->x0 = CellOf( lowX, cells->invSize );
	cells->y0 = CellOf( lowY, cells->invSize );
	cells->x1 = MaxInt( cells->x0, CellOf( highX, cells->invSize ) );
	cells->y1 = MaxInt( cells->y0, CellOf( highY, cells->invSize ) );
}

static uint32_t BucketOf( const lfCells* cells, int ix, int iy )
{
	return ( cells->origin + (uint32_t)ix + (uint32_t)iy * cells->stride ) & cells->mask;
}

static void FindBuckets( lfCells* cells, const float* x, const float* y, int first, int last )
{
	uint32_t* bucketOf = cells->bucketOf;
	int i = first;
#if defined( LF_WASM_LANES )
	const v128_t invSize = wasm_f32x4_splat( cells->invSize );
	const v128_t x0 = wasm_i32x4_splat( cells->x0 ), x1 = wasm_i32x4_splat( cells->x1 );
	const v128_t y0 = wasm_i32x4_splat( cells->y0 ), y1 = wasm_i32x4_splat( cells->y1 );
	const v128_t origin = wasm_u32x4_splat( cells->origin );
	const v128_t stride = wasm_u32x4_splat( cells->stride );
	const v128_t mask = wasm_u32x4_splat( cells->mask );
	for ( ; i + 4 <= last; i += 4 )
	{
		v128_t ix = wasm_i32x4_trunc_sat_f32x4( wasm_f32x4_floor( wasm_f32x4_mul( wasm_v128_load( x + i ), invSize ) ) );
		v128_t iy = wasm_i32x4_trunc_sat_f32x4( wasm_f32x4_floor( wasm_f32x4_mul( wasm_v128_load( y + i ), invSize ) ) );
		ix = wasm_i32x4_min( wasm_i32x4_max( ix, x0 ), x1 );
		iy = wasm_i32x4_min( wasm_i32x4_max( iy, y0 ), y1 );
		const v128_t bucket = wasm_i32x4_add( wasm_i32x4_add( origin, ix ), wasm_i32x4_mul( iy, stride ) );
		wasm_v128_store( bucketOf + i, wasm_v128_and( bucket, mask ) );
	}
#endif
	for ( ; i < last; ++i )
	{
		const int ix = MinInt( MaxInt( CellOf( x[i], cells->invSize ), cells->x0 ), cells->x1 );
		const int iy = MinInt( MaxInt( CellOf( y[i], cells->invSize ), cells->y0 ), cells->y1 );
		bucketOf[i] = BucketOf( cells, ix, iy );
	}
}

static void CountBuckets( lfCells* cells, int first, int last, int buckets )
{
	memset( cells->start, 0, (size_t)( buckets + END_BUCKETS ) * sizeof( uint16_t ) );
	for ( int i = first; i < last; ++i )
	{
		cells->start[cells->bucketOf[i]]++;
	}
}

// Moves the first bucket to one that is empty and followed by another empty one, so that a run past the table's end would
// have nothing to read at its beginning. With more than twice as many buckets as particles there is always such a pair.
static void StartAtGap( lfCells* cells, int first, int last )
{
	uint32_t gap = 0;
	while ( cells->start[gap] != 0 || cells->start[( gap + 1 ) & cells->mask] != 0 )
	{
		gap++;
	}
	cells->origin -= gap;
	for ( int i = first; i < last; ++i )
	{
		cells->bucketOf[i] = ( cells->bucketOf[i] - gap ) & cells->mask;
	}
}

void lfCells_Sort( lfCells* cells, const float* x, const float* y, int first, int count, float invSize )
{
	const int last = first + count;
	cells->hasSeen = false;
	cells->count = count;
	cells->invSize = invSize;
	FindBox( cells, x + first, y + first, count );

	// With an empty cell round the box, the runs of every particle's 3x3 cells are inside the table.
	const int64_t width = (int64_t)cells->x1 - cells->x0 + 3;
	const int64_t height = (int64_t)cells->y1 - cells->y0 + 3;
	int buckets = MostBuckets( count );
	cells->shared = width * height > buckets;
	if ( cells->shared )
	{
		// Rows a golden section of the table apart: the rows of one body of water stay clear of each other.
		cells->stride = (uint32_t)( (float)buckets * 0.618034f ) | 1u;
		cells->mask = (uint32_t)buckets - 1;
		cells->origin = 0;
	}
	else
	{
		buckets = (int)( width * height );
		cells->stride = (uint32_t)width;
		cells->mask = UINT32_MAX;
		cells->origin = (uint32_t)( 1 - cells->x0 ) + (uint32_t)( 1 - cells->y0 ) * cells->stride;
	}
	FindBuckets( cells, x, y, first, last );
	CountBuckets( cells, first, last, buckets );
	if ( cells->shared )
	{
		StartAtGap( cells, first, last );
		CountBuckets( cells, first, last, buckets );
	}

	uint16_t* start = cells->start;
	uint32_t end = 0;
	for ( int bucket = 0; bucket < buckets + END_BUCKETS; ++bucket )
	{
		end += start[bucket];
		start[bucket] = (uint16_t)end;
	}
	// A bucket's end comes down to its start as its particles go in from the last place back.
	for ( int i = first; i < last; ++i )
	{
		const uint32_t at = --start[cells->bucketOf[i]];
		cells->x[at] = x[i];
		cells->y[at] = y[i];
		cells->id[at] = (uint16_t)i;
	}
}

// Whether two arrays have the same bits: a NaN is itself, and 0 is not -0.
static bool SameBits( const float* a, const float* b, int count )
{
	for ( int from = 0; from < count; from += 1024 )
	{
		const int to = MinInt( from + 1024, count );
		uint32_t differ = 0;
		for ( int i = from; i < to; ++i )
		{
			uint32_t p, q;
			memcpy( &p, a + i, sizeof( p ) );
			memcpy( &q, b + i, sizeof( q ) );
			differ |= p ^ q;
		}
		if ( differ != 0 )
		{
			return false;
		}
	}
	return true;
}

void lfCells_SortIfMoved( lfCells* cells, const float* x, const float* y, int count, float invSize )
{
	if ( cells->hasSeen && cells->count == count && cells->invSize == invSize && SameBits( x, cells->seenX, count ) &&
		 SameBits( y, cells->seenY, count ) )
	{
		return;
	}
	// Copied before they are sorted: another thread may write one meanwhile, and the next call then sorts again.
	memcpy( cells->seenX, x, (size_t)count * sizeof( float ) );
	memcpy( cells->seenY, y, (size_t)count * sizeof( float ) );
	lfCells_Sort( cells, cells->seenX, cells->seenY, 0, count, invSize );
	cells->hasSeen = true;
}

lfCellWalk lfCells_Walk( const lfCells* cells, float lowX, float lowY, float highX, float highY )
{
	lfCellWalk walk = { 0 };
	walk.x0 = MaxInt( cells->x0, CellOf( lowX, cells->invSize ) );
	walk.x1 = MinInt( cells->x1, CellOf( highX, cells->invSize ) );
	walk.y = MaxInt( cells->y0, CellOf( lowY, cells->invSize ) );
	walk.y1 = walk.x0 <= walk.x1 ? MinInt( cells->y1, CellOf( highY, cells->invSize ) ) : walk.y - 1;
	// A row of cells that share no bucket is one run.
	walk.step = cells->shared ? 1 : walk.x1 - walk.x0 + 1;
	walk.x = walk.x0 - walk.step;
	return walk;
}

int lfCells_Next( const lfCells* cells, lfCellWalk* walk )
{
	for ( ;; )
	{
		while ( walk->at < walk->end )
		{
			const uint32_t at = walk->at++;
			if ( !cells->shared || ( CellOf( cells->x[at], cells->invSize ) == walk->x &&
									 CellOf( cells->y[at], cells->invSize ) == walk->y ) )
			{
				return cells->id[at];
			}
		}
		walk->x += walk->step;
		if ( walk->x > walk->x1 )
		{
			walk->x = walk->x0;
			walk->y++;
		}
		if ( walk->y > walk->y1 )
		{
			return -1;
		}
		const uint32_t bucket = BucketOf( cells, walk->x, walk->y );
		walk->at = cells->start[bucket];
		walk->end = cells->start[bucket + (uint32_t)walk->step];
	}
}
