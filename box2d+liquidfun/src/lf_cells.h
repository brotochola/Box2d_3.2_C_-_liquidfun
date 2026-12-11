// liquidfun-c - src/lf_cells.h
// SPDX-License-Identifier: Zlib
#pragma once

#include <stdbool.h>
#include <stdint.h>

// Particles read in fours may be read this far past the last one.
#define LF_LANES 4

// The particles of a system sorted by grid cell (WeedJS E-608). A cell is as wide as a particle's diameter, so every
// particle within a diameter of another is in the 3x3 cells round it.
//
// The cell (ix, iy) has the bucket ( origin + ix + iy * stride ) & mask: cells that follow each other in a row have buckets
// that do, and the particles of a row's three cells are one run of x, y and id. Each cell keeps its particles from the
// last made back, the order contacts are found, and so solved, in.
typedef struct lfCells
{
	int count;			// particles at the last sort
	float invSize;		// cells a unit
	int x0, y0, x1, y1; // the cells the particles are in, from and to
	uint32_t origin;
	uint32_t stride;
	uint32_t mask;
	bool shared; // particles so far apart that cells share buckets: a run may hold particles of other cells too

	// One allocation, at x.
	float* x; // in the order of the cells, like y and id
	float* y;
	uint32_t* bucketOf; // by particle
	uint16_t* start;	// by bucket: its first place in x, y and id
	uint16_t* id;

	// The positions of the last lfCells_SortIfMoved, by particle, while `hasSeen`: no other sort came after it.
	float* seenX;
	float* seenY;
	bool hasSeen;
} lfCells;

// Room for `capacity` particles, or false with what there was left as it is. The cells are empty until the next sort.
bool lfCells_Reserve( lfCells* cells, int capacity );
void lfCells_Free( lfCells* cells );

// Sorts the particles [first, first + count). Nothing is allocated.
void lfCells_Sort( lfCells* cells, const float* x, const float* y, int first, int count, float invSize );

// Sorts the particles [0, count) unless the last call here had the same ones in the same places, to the bit. For readers that
// come many at a time between steps: whoever moves a particle, a game through the shared arrays too, has nothing to tell.
void lfCells_SortIfMoved( lfCells* cells, const float* x, const float* y, int count, float invSize );

// The particles in the cells a box touches, row by row and cell by cell:
// for ( lfCellWalk walk = lfCells_Walk( ... ); ( i = lfCells_Next( cells, &walk ) ) >= 0; )
typedef struct lfCellWalk
{
	int x0, x1, y1;
	int x, y;
	int step;
	uint32_t at, end;
} lfCellWalk;

lfCellWalk lfCells_Walk( const lfCells* cells, float lowX, float lowY, float highX, float highY );
int lfCells_Next( const lfCells* cells, lfCellWalk* walk );
