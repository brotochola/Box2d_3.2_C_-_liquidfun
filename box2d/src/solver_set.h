// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "contact.h"
#include "container.h"
#include "island.h"
#include "joint.h"

typedef struct b2Body b2Body;
typedef struct b2World b2World;

// The solver set type by index
enum b2SolverSetType
{
	// Static set for static bodies and joints between static bodies
	b2_staticSet = 0,

	// Disabled set for disabled bodies and their joints
	b2_disabledSet = 1,

	// Awake set for awake bodies and awake non-touching contacts. Awake touching contacts
	// and awake joints live in the constraint graph
	b2_awakeSet = 2,

	// The index of the first sleeping set. Each island that goes to sleep is put into
	// a sleeping set. This holds all bodies, contacts, and joints from the sleeping island.
	// A separate set for each sleeping island makes it very efficient to wake a single island.
	b2_firstSleepingSet = 3,
};

// This holds solver set data. The following sets are used:
// - static set for all static bodies and joints between static bodies
// - active set for all active bodies with body states (no contacts or joints)
// - disabled set for disabled bodies and their joints
// - all further sets are sleeping island sets along with their contacts and joints
// The purpose of solver sets is to achieve high memory locality.
// https://www.youtube.com/watch?v=nZNd5FjSquk
typedef struct b2SolverSet
{
	// Body array. Empty for unused set.
	b2Array( b2BodySim ) bodySims;

	// Body state only exists for active set
	b2Array( b2BodyState ) bodyStates;

	// This holds sleeping/disabled joints. Empty for static/active set.
	b2Array( b2JointSim ) jointSims;

	// This holds all contacts for sleeping sets.
	// This holds non-touching contacts for the awake set.
	b2Array( b2ContactSim ) contactSims;

	// The awake set has an array of islands. Sleeping sets normally have a single islands. However, joints
	// created between sleeping sets causes the sets to merge, leaving them with multiple islands. These sleeping
	// islands will be naturally merged with the set is woken.
	// The static and disabled sets have no islands.
	// Islands live in the solver sets to limit the number of islands that need to be considered for sleeping.
	b2Array( b2IslandSim ) islandSims;

	// Aligns with b2World::solverSetIdPool. Used to create a stable id for body/contact/joint/islands.
	int setIndex;
} b2SolverSet;

void b2DestroySolverSet( b2World* world, int setIndex );

void b2WakeSolverSet( b2World* world, int setIndex );
void b2TrySleepIsland( b2World* world, int islandId );

// Merge set 2 into set 1 then destroy set 2.
// Warning: any pointers into these sets will be orphaned.
void b2MergeSolverSets( b2World* world, int setIndex1, int setIndex2 );

b2Body* b2RemoveBodySim( b2World* world, b2SolverSet* set, int localIndex );

void b2TransferBody( b2World* world, b2SolverSet* targetSet, b2SolverSet* sourceSet, b2Body* body );
void b2TransferJoint( b2World* world, b2SolverSet* targetSet, b2SolverSet* sourceSet, b2Joint* joint );

// WeedJS E-322: put the awake set's bodies in body id order and each graph color's contacts in body order. Call these
// only while no task runs: between steps, or at the start of a step before the broad-phase update. Their passes run on
// the world's workers (b2ParallelFor), so the caller resets the task slots after them, as at the start of a step.
void b2ReorderAwakeSet( b2World* world );

// The two halves of b2ReorderAwakeSet, which a step can run apart (b2World_Step spreads a reorder over a few steps).
// b2ReorderAwakeBodySims puts the awake bodies in id order and remaps the awake indices the contacts hold.
// b2ReorderAwakeContactSims sorts the contact arrays from firstSegment on (0 is the awake set's non-touching contacts,
// 1 + c is graph color c; the overflow keeps its order), as many whole arrays as fit in contactBudget contacts (at least
// one), and returns the segment to go on from, or -1 after the last one.
void b2ReorderAwakeBodySims( b2World* world );
int b2ReorderAwakeContactSims( b2World* world, int firstSegment, int contactBudget );

// Contacts per step that a spread reorder sorts after the step that reordered the bodies, in whole arrays (one larger
// than this goes alone in its step). In the crowd harness (38 000 walkers, 4 workers) such a slice takes under half of
// the bodies' step, which stays the longest step of the reorder.
#define B2_REORDER_SLICE_CONTACTS 16384

b2DeclareArray( b2SolverSet );
