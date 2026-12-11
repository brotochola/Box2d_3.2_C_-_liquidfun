// liquidfun-c - src/lf_contact_search.h
// SPDX-License-Identifier: Zlib
#pragma once

#include "lf_cells.h"

#include "box2d/math_functions.h"

typedef struct lfParticleContact
{
	uint16_t a, b; // a < b, indices into the particle buffers
	b2Vec2 normal; // unit vector pointing from particle a to particle b
	float weight;  // 1 - distance / diameter, in (0, 1]
} lfParticleContact;

typedef struct lfContactList
{
	lfParticleContact* at;
	int count;
	int capacity;
} lfContactList;

// Room for `need` contacts, or false with the list as it is.
bool lfContactList_Reserve( lfContactList* list, int need );

// Adds the contacts of the particles [first, last) with those of higher index, in the order of the first one, then of the
// second one's cell. `cells` holds the particles of x and y, sorted into cells of `diameter`.
void lfFindContacts( const lfCells* cells, const float* x, const float* y, float diameter, int first, int last,
					 lfContactList* list );
