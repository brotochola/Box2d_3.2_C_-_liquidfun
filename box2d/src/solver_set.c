// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

#include "solver_set.h"

#include "body.h"
#include "constraint_graph.h"
#include "contact.h"
#include "core.h"
#include "island.h"
#include "joint.h"
#include "parallel_for.h"
#include "physics_world.h"
#include "state_export.h"

#include <limits.h>
#include <string.h>

void b2DestroySolverSet( b2World* world, int setIndex )
{
	b2SolverSet* set = b2Array_Get( world->solverSets, setIndex );
	b2Array_Destroy( set->bodySims );
	b2Array_Destroy( set->bodyStates );
	b2Array_Destroy( set->contactSims );
	b2Array_Destroy( set->jointSims );
	b2Array_Destroy( set->islandSims );
	b2FreeId( &world->solverSetIdPool, setIndex );
	*set = (b2SolverSet){ 0 };
	set->setIndex = B2_NULL_INDEX;
}

// Wake a solver set. Does not merge islands.
// Contacts can be in several places:
// 1. non-touching contacts in the disabled set
// 2. non-touching contacts already in the awake set
// 3. touching contacts in the sleeping set
// This handles contact types 1 and 3. Type 2 doesn't need any action.
void b2WakeSolverSet( b2World* world, int setIndex )
{
	B2_ASSERT( setIndex >= b2_firstSleepingSet );
	b2SolverSet* set = b2Array_Get( world->solverSets, setIndex );
	b2SolverSet* awakeSet = b2Array_Get( world->solverSets, b2_awakeSet );
	b2SolverSet* disabledSet = b2Array_Get( world->solverSets, b2_disabledSet );

	b2Body* bodies = world->bodies.data;

	int bodyCount = set->bodySims.count;
	for ( int i = 0; i < bodyCount; ++i )
	{
		b2BodySim* simSrc = set->bodySims.data + i;

		b2Body* body = bodies + simSrc->bodyId;
		B2_ASSERT( body->setIndex == setIndex );
		body->setIndex = b2_awakeSet;
		body->localIndex = awakeSet->bodySims.count;

		// Reset sleep timer
		body->sleepTime = 0.0f;

		b2BodySim* simDst = b2Array_Emplace( awakeSet->bodySims );
		memcpy( simDst, simSrc, sizeof( b2BodySim ) );

		b2BodyState* state = b2Array_Emplace( awakeSet->bodyStates );
		*state = b2_identityBodyState;
		state->flags = body->flags;

		// Move non-touching contacts from disabled set to awake set.
		int encodedBodySimIndex = body->localIndex;
		int contactKey = body->headContactKey;
		while ( contactKey != B2_NULL_INDEX )
		{
			int edgeIndex = contactKey & 1;
			int contactId = contactKey >> 1;

			b2Contact* contact = b2Array_Get( world->contacts, contactId );

			contactKey = contact->edges[edgeIndex].nextKey;

			if ( contact->setIndex != b2_disabledSet )
			{
				B2_ASSERT( contact->setIndex == b2_awakeSet || contact->setIndex == setIndex );

				// If this contact is awake but not touching I need to fixup the body sim index here.
				if ( contact->setIndex == b2_awakeSet )
				{
					B2_ASSERT( contact->colorIndex == B2_NULL_INDEX );
					b2ContactSim* awakeContactSim = b2Array_Get( awakeSet->contactSims, contact->localIndex );
					if ( edgeIndex == 0 )
					{
						awakeContactSim->encodedBodySimA = encodedBodySimIndex;
					}
					else
					{
						awakeContactSim->encodedBodySimB = encodedBodySimIndex;
					}
				}

				continue;
			}

			int localIndex = contact->localIndex;
			b2ContactSim* contactSim = b2Array_Get( disabledSet->contactSims, localIndex );

			B2_ASSERT( ( contact->flags & b2_contactTouchingFlag ) == 0 && contactSim->manifold.pointCount == 0 );

			contact->setIndex = b2_awakeSet;
			contact->localIndex = awakeSet->contactSims.count;
			b2ContactSim* awakeContactSim = b2Array_Emplace( awakeSet->contactSims );
			memcpy( awakeContactSim, contactSim, sizeof( b2ContactSim ) );

			if ( edgeIndex == 0 )
			{
				awakeContactSim->encodedBodySimA = encodedBodySimIndex;
			}
			else
			{
				awakeContactSim->encodedBodySimB = encodedBodySimIndex;
			}

			int movedLocalIndex = b2Array_RemoveSwap( disabledSet->contactSims, localIndex );
			if ( movedLocalIndex != B2_NULL_INDEX )
			{
				// fix moved element
				b2ContactSim* movedContactSim = disabledSet->contactSims.data + localIndex;
				b2Contact* movedContact = b2Array_Get( world->contacts, movedContactSim->contactId );
				B2_ASSERT( movedContact->localIndex == movedLocalIndex );
				movedContact->localIndex = localIndex;
			}
		}
	}

	// transfer touching contacts from sleeping set to contact graph
	{
		int contactCount = set->contactSims.count;
		for ( int i = 0; i < contactCount; ++i )
		{
			b2ContactSim* contactSim = set->contactSims.data + i;
			b2Contact* contact = b2Array_Get( world->contacts, contactSim->contactId );
			B2_ASSERT( contact->flags & b2_contactTouchingFlag );
			B2_ASSERT( contactSim->simFlags & b2_simTouchingFlag );
			B2_ASSERT( contactSim->manifold.pointCount > 0 );
			B2_ASSERT( contact->setIndex == setIndex );
			b2AddContactToGraph( world, contactSim, contact );
			contact->setIndex = b2_awakeSet;
		}
	}

	// transfer joints from sleeping set to awake set
	{
		int jointCount = set->jointSims.count;
		for ( int i = 0; i < jointCount; ++i )
		{
			b2JointSim* jointSim = set->jointSims.data + i;
			b2Joint* joint = b2Array_Get( world->joints, jointSim->jointId );
			B2_ASSERT( joint->setIndex == setIndex );
			b2AddJointToGraph( world, jointSim, joint );
			joint->setIndex = b2_awakeSet;
		}
	}

	// transfer island from sleeping set to awake set
	// Usually a sleeping set has only one island, but it is possible
	// that joints are created between sleeping islands and they
	// are moved to the same sleeping set.
	{
		int islandCount = set->islandSims.count;
		for ( int i = 0; i < islandCount; ++i )
		{
			b2IslandSim* islandSrc = set->islandSims.data + i;
			b2Island* island = b2Array_Get( world->islands, islandSrc->islandId );
			island->setIndex = b2_awakeSet;
			island->localIndex = awakeSet->islandSims.count;
			b2IslandSim* islandDst = b2Array_Emplace( awakeSet->islandSims );
			memcpy( islandDst, islandSrc, sizeof( b2IslandSim ) );
		}
	}

	// destroy the sleeping set
	b2DestroySolverSet( world, setIndex );
}

// Islands need to have a deterministic order because data is moved to a sleeping set according
// to island order.
void b2TrySleepIsland( b2World* world, int islandId )
{
	b2Island* island = b2Array_Get( world->islands, islandId );
	B2_ASSERT( island->setIndex == b2_awakeSet );

	// Cannot put an island to sleep while it has a pending split and more than one body.
	if ( island->constraintRemoveCount > 0 && island->bodies.count > 1 )
	{
		return;
	}

	// island is sleeping
	// - create new sleeping solver set
	// - move island to sleeping solver set
	// - identify non-touching contacts that should move to sleeping solver set or disabled set
	// - remove old island
	// - fix island
	int sleepSetId = b2AllocId( &world->solverSetIdPool );
	if ( sleepSetId == world->solverSets.count )
	{
		b2SolverSet set = { 0 };
		set.setIndex = B2_NULL_INDEX;
		b2Array_Push( world->solverSets, set );
	}

	b2SolverSet* sleepSet = b2Array_Get( world->solverSets, sleepSetId );
	*sleepSet = (b2SolverSet){ 0 };

	// grab awake set after creating the sleep set because the solver set array may have been resized
	b2SolverSet* awakeSet = b2Array_Get( world->solverSets, b2_awakeSet );
	B2_ASSERT( 0 <= island->localIndex && island->localIndex < awakeSet->islandSims.count );

	sleepSet->setIndex = sleepSetId;
	b2Array_CreateN( sleepSet->bodySims, island->bodies.count );
	b2Array_CreateN( sleepSet->contactSims, island->contacts.count );
	b2Array_CreateN( sleepSet->jointSims, island->joints.count );

	// move awake bodies to sleeping set
	// this shuffles around bodies in the awake set
	{
		b2SolverSet* disabledSet = b2Array_Get( world->solverSets, b2_disabledSet );
		for ( int i = 0; i < island->bodies.count; ++i )
		{
			int bodyId = island->bodies.data[i];
			b2Body* body = b2Array_Get( world->bodies, bodyId );
			B2_ASSERT( body->setIndex == b2_awakeSet );
			B2_ASSERT( body->islandId == islandId );
			B2_ASSERT( body->islandIndex == i );

			body->flags &= ~b2_bodyTransientFlags;

			// Update the body move event to indicate this body fell asleep
			// It could happen the body is forced asleep before it ever moves.
			if ( body->bodyMoveIndex != B2_NULL_INDEX )
			{
				b2BodyMoveEvent* moveEvent = b2Array_Get( world->bodyMoveEvents, body->bodyMoveIndex );
				B2_ASSERT( moveEvent->bodyId.index1 - 1 == bodyId );
				B2_ASSERT( moveEvent->bodyId.generation == body->generation );
				moveEvent->fellAsleep = true;
				// WeedJS E-325: the step's moved entry too (step_world's export compacts those, not the move events).
				b2WeedBodyFellAsleep( body->bodyMoveIndex, (intptr_t)body->userData );
				body->bodyMoveIndex = B2_NULL_INDEX;
			}

			int awakeBodyIndex = body->localIndex;
			b2BodySim* awakeSim = b2Array_Get( awakeSet->bodySims, awakeBodyIndex );
			awakeSim->flags &= ~b2_bodyTransientFlags;

			// move body sim to sleep set
			int sleepBodyIndex = sleepSet->bodySims.count;
			b2BodySim* sleepBodySim = b2Array_Emplace( sleepSet->bodySims );
			memcpy( sleepBodySim, awakeSim, sizeof( b2BodySim ) );

			b2Body* movedBody = b2RemoveBodySim( world, awakeSet, awakeBodyIndex );
			if ( movedBody != NULL && movedBody->islandId != islandId )
			{
				// Update the contact sims for the moved body.
				b2RefreshBodyContactIndices( world, movedBody );
			}

			// Destroy state, no need to clone.
			(void)b2Array_RemoveSwap( awakeSet->bodyStates, awakeBodyIndex );

			body->setIndex = sleepSetId;
			body->localIndex = sleepBodyIndex;

			// Move non-touching contacts to the disabled set.
			// Non-touching contacts may exist between sleeping islands and there is no clear ownership.
			int contactKey = body->headContactKey;
			while ( contactKey != B2_NULL_INDEX )
			{
				int contactId = contactKey >> 1;
				int edgeIndex = contactKey & 1;

				b2Contact* contact = b2Array_Get( world->contacts, contactId );

				B2_ASSERT( contact->setIndex == b2_awakeSet );

				contactKey = contact->edges[edgeIndex].nextKey;

				if ( contact->colorIndex != B2_NULL_INDEX )
				{
					// contact is touching and will be moved separately
					B2_ASSERT( ( contact->flags & b2_contactTouchingFlag ) != 0 );
					continue;
				}

				int localIndex = contact->localIndex;
				b2ContactSim* contactSim = b2Array_Get( awakeSet->contactSims, localIndex );

				if ( edgeIndex == 0 )
				{
					contactSim->encodedBodySimA = B2_NULL_INDEX;
				}
				else
				{
					contactSim->encodedBodySimB = B2_NULL_INDEX;
				}

				// the other body may still be awake, it still may go to sleep and then it will be responsible
				// for moving this contact to the disabled set.
				int otherEdgeIndex = edgeIndex ^ 1;
				int otherBodyId = contact->edges[otherEdgeIndex].bodyId;
				b2Body* otherBody = b2Array_Get( world->bodies, otherBodyId );
				if ( otherBody->setIndex == b2_awakeSet )
				{
					continue;
				}

				B2_ASSERT( contactSim->manifold.pointCount == 0 );
				B2_ASSERT( ( contact->flags & b2_contactTouchingFlag ) == 0 );

				// move the non-touching contact to the disabled set
				contact->setIndex = b2_disabledSet;
				contact->localIndex = disabledSet->contactSims.count;
				b2ContactSim* disabledContactSim = b2Array_Emplace( disabledSet->contactSims );
				memcpy( disabledContactSim, contactSim, sizeof( b2ContactSim ) );

				int movedLocalIndex = b2Array_RemoveSwap( awakeSet->contactSims, localIndex );
				if ( movedLocalIndex != B2_NULL_INDEX )
				{
					// fix moved element
					b2ContactSim* movedContactSim = awakeSet->contactSims.data + localIndex;
					b2Contact* movedContact = b2Array_Get( world->contacts, movedContactSim->contactId );
					B2_ASSERT( movedContact->localIndex == movedLocalIndex );
					movedContact->localIndex = localIndex;
				}
			}
		}
	}

	// move touching contacts
	// this shuffles contacts in the awake set
	{
		for ( int i = 0; i < island->contacts.count; ++i )
		{
			b2ContactLink* link = island->contacts.data + i;
			b2Contact* contact = b2Array_Get( world->contacts, link->contactId );
			B2_ASSERT( contact->setIndex == b2_awakeSet );
			B2_ASSERT( contact->islandId == islandId );
			int colorIndex = contact->colorIndex;
			B2_ASSERT( 0 <= colorIndex && colorIndex < B2_GRAPH_COLOR_COUNT );

			b2GraphColor* color = world->constraintGraph.colors + colorIndex;

			// Remove bodies from graph coloring associated with this constraint
			if ( colorIndex != B2_OVERFLOW_INDEX )
			{
				// might clear a bit for a static body, but this has no effect
				b2ClearBit( &color->bodySet, contact->edges[0].bodyId );
				b2ClearBit( &color->bodySet, contact->edges[1].bodyId );
			}

			int localIndex = contact->localIndex;
			b2ContactSim* awakeContactSim = b2Array_Get( color->contactSims, localIndex );

			int sleepContactIndex = sleepSet->contactSims.count;
			b2ContactSim* sleepContactSim = b2Array_Emplace( sleepSet->contactSims );
			memcpy( sleepContactSim, awakeContactSim, sizeof( b2ContactSim ) );

			sleepContactSim->encodedBodySimA = b2SleepBodySimIndex( sleepContactSim->encodedBodySimA );
			sleepContactSim->encodedBodySimB = b2SleepBodySimIndex( sleepContactSim->encodedBodySimB );

			int movedLocalIndex = b2Array_RemoveSwap( color->contactSims, localIndex );
			if ( movedLocalIndex != B2_NULL_INDEX )
			{
				// fix moved element
				b2ContactSim* movedContactSim = color->contactSims.data + localIndex;
				b2Contact* movedContact = b2Array_Get( world->contacts, movedContactSim->contactId );
				B2_ASSERT( movedContact->localIndex == movedLocalIndex );
				movedContact->localIndex = localIndex;
			}

			contact->setIndex = sleepSetId;
			contact->colorIndex = B2_NULL_INDEX;
			contact->localIndex = sleepContactIndex;
		}
	}

	// move joints
	// this shuffles joints in the awake set
	{
		for ( int i = 0; i < island->joints.count; ++i )
		{
			b2JointLink* link = island->joints.data + i;
			b2Joint* joint = b2Array_Get( world->joints, link->jointId );
			B2_ASSERT( joint->setIndex == b2_awakeSet );
			B2_ASSERT( joint->islandId == islandId );
			int colorIndex = joint->colorIndex;
			int localIndex = joint->localIndex;

			B2_ASSERT( 0 <= colorIndex && colorIndex < B2_GRAPH_COLOR_COUNT );

			b2GraphColor* color = world->constraintGraph.colors + colorIndex;

			b2JointSim* awakeJointSim = b2Array_Get( color->jointSims, localIndex );

			if ( colorIndex != B2_OVERFLOW_INDEX )
			{
				// might clear a bit for a static body, but this has no effect
				b2ClearBit( &color->bodySet, joint->edges[0].bodyId );
				b2ClearBit( &color->bodySet, joint->edges[1].bodyId );
			}

			int sleepJointIndex = sleepSet->jointSims.count;
			b2JointSim* sleepJointSim = b2Array_Emplace( sleepSet->jointSims );
			memcpy( sleepJointSim, awakeJointSim, sizeof( b2JointSim ) );

			int movedIndex = b2Array_RemoveSwap( color->jointSims, localIndex );
			if ( movedIndex != B2_NULL_INDEX )
			{
				// fix moved element
				b2JointSim* movedJointSim = color->jointSims.data + localIndex;
				int movedId = movedJointSim->jointId;
				b2Joint* movedJoint = b2Array_Get( world->joints, movedId );
				B2_ASSERT( movedJoint->localIndex == movedIndex );
				movedJoint->localIndex = localIndex;
			}

			joint->setIndex = sleepSetId;
			joint->colorIndex = B2_NULL_INDEX;
			joint->localIndex = sleepJointIndex;
		}
	}

	// move island struct
	{
		B2_ASSERT( island->setIndex == b2_awakeSet );

		int islandIndex = island->localIndex;
		b2IslandSim* sleepIsland = b2Array_Emplace( sleepSet->islandSims );
		sleepIsland->islandId = islandId;

		int movedIslandIndex = b2Array_RemoveSwap( awakeSet->islandSims, islandIndex );
		if ( movedIslandIndex != B2_NULL_INDEX )
		{
			// fix index on moved element
			b2IslandSim* movedIslandSim = awakeSet->islandSims.data + islandIndex;
			int movedIslandId = movedIslandSim->islandId;
			b2Island* movedIsland = b2Array_Get( world->islands, movedIslandId );
			B2_ASSERT( movedIsland->localIndex == movedIslandIndex );
			movedIsland->localIndex = islandIndex;
		}

		island->setIndex = sleepSetId;
		island->localIndex = 0;
	}

	if ( world->splitIslandId == islandId )
	{
		world->splitIslandId = B2_NULL_INDEX;
	}

	b2ValidateSolverSets( world );
}

// This is called when joints are created between sets. I want to allow the sets
// to continue sleeping if both are asleep. Otherwise one set is waked.
// Islands will get merge when the set is waked.
void b2MergeSolverSets( b2World* world, int setId1, int setId2 )
{
	B2_ASSERT( setId1 >= b2_firstSleepingSet );
	B2_ASSERT( setId2 >= b2_firstSleepingSet );
	b2SolverSet* set1 = b2Array_Get( world->solverSets, setId1 );
	b2SolverSet* set2 = b2Array_Get( world->solverSets, setId2 );

	// Move the fewest number of bodies
	if ( set1->bodySims.count < set2->bodySims.count )
	{
		b2SolverSet* tempSet = set1;
		set1 = set2;
		set2 = tempSet;

		int tempId = setId1;
		setId1 = setId2;
		setId2 = tempId;
	}

	// transfer bodies
	{
		b2Body* bodies = world->bodies.data;
		int bodyCount = set2->bodySims.count;
		for ( int i = 0; i < bodyCount; ++i )
		{
			b2BodySim* simSrc = set2->bodySims.data + i;

			b2Body* body = bodies + simSrc->bodyId;
			B2_ASSERT( body->setIndex == setId2 );
			body->setIndex = setId1;
			body->localIndex = set1->bodySims.count;

			b2BodySim* simDst = b2Array_Emplace( set1->bodySims );
			memcpy( simDst, simSrc, sizeof( b2BodySim ) );
		}
	}

	// transfer contacts
	{
		int contactCount = set2->contactSims.count;
		for ( int i = 0; i < contactCount; ++i )
		{
			b2ContactSim* contactSrc = set2->contactSims.data + i;

			b2Contact* contact = b2Array_Get( world->contacts, contactSrc->contactId );
			B2_ASSERT( contact->setIndex == setId2 );
			contact->setIndex = setId1;
			contact->localIndex = set1->contactSims.count;

			b2ContactSim* contactDst = b2Array_Emplace( set1->contactSims );
			memcpy( contactDst, contactSrc, sizeof( b2ContactSim ) );
		}
	}

	// transfer joints
	{
		int jointCount = set2->jointSims.count;
		for ( int i = 0; i < jointCount; ++i )
		{
			b2JointSim* jointSrc = set2->jointSims.data + i;

			b2Joint* joint = b2Array_Get( world->joints, jointSrc->jointId );
			B2_ASSERT( joint->setIndex == setId2 );
			joint->setIndex = setId1;
			joint->localIndex = set1->jointSims.count;

			b2JointSim* jointDst = b2Array_Emplace( set1->jointSims );
			memcpy( jointDst, jointSrc, sizeof( b2JointSim ) );
		}
	}

	// transfer islands
	{
		int islandCount = set2->islandSims.count;
		for ( int i = 0; i < islandCount; ++i )
		{
			b2IslandSim* islandSrc = set2->islandSims.data + i;
			int islandId = islandSrc->islandId;

			b2Island* island = b2Array_Get( world->islands, islandId );
			island->setIndex = setId1;
			island->localIndex = set1->islandSims.count;

			b2IslandSim* islandDst = b2Array_Emplace( set1->islandSims );
			memcpy( islandDst, islandSrc, sizeof( b2IslandSim ) );
		}
	}

	// destroy the merged set
	b2DestroySolverSet( world, setId2 );

	b2ValidateSolverSets( world );
}

// Remove a body from a solver set and return the body swapped into the slot.
b2Body* b2RemoveBodySim( b2World* world, b2SolverSet* set, int localIndex )
{
	b2Array( b2BodySim )* bodySims = &set->bodySims;
	B2_ASSERT( 0 <= localIndex && localIndex < bodySims->count );
	int lastIndex = bodySims->count - 1;
	bodySims->count -= 1;

	if ( localIndex == lastIndex )
	{
		return NULL;
	}

	bodySims->data[localIndex] = bodySims->data[lastIndex];
	b2Body* movedBody = b2Array_Get( world->bodies, bodySims->data[localIndex].bodyId );
	B2_ASSERT( movedBody->localIndex == lastIndex );
	movedBody->localIndex = localIndex;

	return movedBody;
}

void b2TransferBody( b2World* world, b2SolverSet* targetSet, b2SolverSet* sourceSet, b2Body* body )
{
	B2_ASSERT( body->headContactKey == B2_NULL_INDEX );

	if ( targetSet == sourceSet )
	{
		return;
	}

	// The use cases for transfer body (set body type, disable, etc) destroy all the contacts
	// first. Double check here because this function wouldn't work correctly otherwise.
	B2_ASSERT( body->headContactKey == B2_NULL_INDEX );

	int sourceIndex = body->localIndex;
	b2BodySim* sourceSim = b2Array_Get( sourceSet->bodySims, sourceIndex );

	int targetIndex = targetSet->bodySims.count;
	b2BodySim* targetSim = b2Array_Emplace( targetSet->bodySims );
	memcpy( targetSim, sourceSim, sizeof( b2BodySim ) );

	// Clear transient body flags
	body->flags &= ~b2_bodyTransientFlags;
	targetSim->flags &= ~( b2_isFast | b2_bodyTransientFlags );

	// Remove body sim from solver set that owns it
	b2Body* movedBody = b2RemoveBodySim( world, sourceSet, sourceIndex );
	if ( movedBody != NULL )
	{
		// Fixup the moved body's contact sims.
		b2RefreshBodyContactIndices( world, movedBody );
	}

	if ( sourceSet->setIndex == b2_awakeSet )
	{
		(void)b2Array_RemoveSwap( sourceSet->bodyStates, sourceIndex );
	}
	else if ( targetSet->setIndex == b2_awakeSet )
	{
		b2BodyState* state = b2Array_Emplace( targetSet->bodyStates );
		*state = b2_identityBodyState;
		state->flags = body->flags;
	}

	body->setIndex = targetSet->setIndex;
	body->localIndex = targetIndex;
}

void b2TransferJoint( b2World* world, b2SolverSet* targetSet, b2SolverSet* sourceSet, b2Joint* joint )
{
	if ( targetSet == sourceSet )
	{
		return;
	}

	int localIndex = joint->localIndex;
	int colorIndex = joint->colorIndex;

	// Retrieve source.
	b2JointSim* sourceSim;
	if ( sourceSet->setIndex == b2_awakeSet )
	{
		B2_ASSERT( 0 <= colorIndex && colorIndex < B2_GRAPH_COLOR_COUNT );
		b2GraphColor* color = world->constraintGraph.colors + colorIndex;

		sourceSim = b2Array_Get( color->jointSims, localIndex );
	}
	else
	{
		B2_ASSERT( colorIndex == B2_NULL_INDEX );
		sourceSim = b2Array_Get( sourceSet->jointSims, localIndex );
	}

	// Create target and copy. Fix joint.
	if ( targetSet->setIndex == b2_awakeSet )
	{
		b2AddJointToGraph( world, sourceSim, joint );
		joint->setIndex = b2_awakeSet;
	}
	else
	{
		joint->setIndex = targetSet->setIndex;
		joint->localIndex = targetSet->jointSims.count;
		joint->colorIndex = B2_NULL_INDEX;

		b2JointSim* targetSim = b2Array_Emplace( targetSet->jointSims );
		memcpy( targetSim, sourceSim, sizeof( b2JointSim ) );
	}

	// Destroy source.
	if ( sourceSet->setIndex == b2_awakeSet )
	{
		b2RemoveJointFromGraph( world, joint->edges[0].bodyId, joint->edges[1].bodyId, colorIndex, localIndex );
	}
	else
	{
		int movedIndex = b2Array_RemoveSwap( sourceSet->jointSims, localIndex );
		if ( movedIndex != B2_NULL_INDEX )
		{
			// fix swapped element
			b2JointSim* movedJointSim = sourceSet->jointSims.data + localIndex;
			int movedId = movedJointSim->jointId;
			b2Joint* movedJoint = b2Array_Get( world->joints, movedId );
			movedJoint->localIndex = localIndex;
		}
	}
}

// WeedJS E-322: the awake set in body id order, and the contacts in body order.
//
// A body falls asleep by swap removal and wakes at the end of the awake set, and a contact joins its graph color when
// it starts touching (in contact id order) and leaves it by swap removal. So after a while the awake set's order has
// nothing to do with the body ids, and the colors' contacts nothing to do with either. The finalize reads each awake
// body's b2Body, shapes, fat AABBs and island, all indexed by id, and the collide and the solver read body sims and
// states through the contacts, so all of them read memory at random places. This puts the awake body sims and states
// back in body id order, then sorts the awake set's non-touching contacts and every graph color's contacts (the
// overflow color excepted) by the lower awake index of their two bodies. Where bodies were created in spatial order,
// id order is spatial order too.
//
// A space-filling curve over the body centers (Morton, Hilbert) or the dynamic tree's leaf order was tried as the key
// (WeedJS crowd harness, 38 000 walkers): it made the collide faster still but the finalize slower, since the id
// indexed reads went random, and id order beat it with the awake set shuffled and without.
//
// It changes no result. No dynamic body appears twice in a graph color, so each contact of a color is solved from
// its own bodies alone (the wide solver's lanes are independent) and the order of a color's contacts does not matter;
// the overflow color, solved serially, keeps its order. Contacts are created from sorted shape pairs and their state
// changes are processed in contact id order, so contact ids, graph colors and islands do not depend on body order.
// Joints read their bodies' awake indices again in every step's prepare. What changes is the index bookkeeping
// (body and contact local indices, which b2HashWorldState mixes in) and the order of the body move events, which is
// the awake set's order. Both stay deterministic.

// Stable LSD radix sort of items by their upper 32 bits (the key, at most maxKey); the lower 32 bits carry a payload.
// Returns the buffer that holds the sorted items (items or scratch).
static uint64_t* b2RadixSortByKey( uint64_t* items, uint64_t* scratch, int count, uint32_t maxKey )
{
	int offsets[256];
	for ( int bit = 0; bit < 32 && ( maxKey >> bit ) != 0; bit += 8 )
	{
		int shift = 32 + bit;
		memset( offsets, 0, sizeof( offsets ) );
		for ( int i = 0; i < count; ++i )
		{
			offsets[( items[i] >> shift ) & 0xFF] += 1;
		}

		int sum = 0;
		for ( int b = 0; b < 256; ++b )
		{
			int n = offsets[b];
			offsets[b] = sum;
			sum += n;
		}

		for ( int i = 0; i < count; ++i )
		{
			uint64_t item = items[i];
			scratch[offsets[( item >> shift ) & 0xFF]++] = item;
		}

		uint64_t* swap = items;
		items = scratch;
		scratch = swap;
	}

	return items;
}

// WeedJS E-322 pool: the reorder's passes run on the world's workers (b2ParallelFor), as the collide's do, and the
// step spreads one reorder over a few steps (b2World_Step): the bodies in the step that starts it, then the contact
// arrays a slice per step. Every pass writes each element from one worker only, and the sorts are stable, so the
// arrays come out exactly as a serial reorder leaves them. The new body sims, body states and sorted contact arrays are
// gathered into the step's stack and copied back in a parallel pass (WeedJS N-313): the reorder runs before any other
// task of the step uses the stack, which the solver sized. Gathering into new buffers that replaced the old ones left
// the heap's break 20 to 70 MB higher (the freed buffers stayed in the heap). An array the stack has no room for still
// goes to a new buffer, as before, rather than growing the stack.
//
// The bodies (b2ReorderAwakeBodySims):
// 1. bodies, in blocks: each awake body's old index stored by its id, and per worker whether the ids already increase;
// 2. (serial) the ids that hold a body, in increasing order: a counting sort, since ids are unique;
// 3. bodies, in blocks: the sims and states gathered in id order into new buffers, each body's new local index, and
//    the table from old to new awake index;
// 4. contacts, in jobs of B2_REORDER_JOB_SIZE: the awake indices of every contact array remapped through that table.
// The contacts of some arrays (b2ReorderAwakeContactSims):
// 5. contacts, in jobs: each contact's key (its lower awake index), and per job whether the keys already increase;
// 6. arrays, one each: the radix sort of the keys of each array not in order;
// 7. contacts, in jobs: those arrays gathered in key order into new buffers, and each contact's new local index.

// Contacts per job of the contact passes: small enough that a color splits into jobs for the workers to share, large
// enough that a job's own bookkeeping does not show.
#define B2_REORDER_JOB_SIZE 1024

// Bodies per block, at least, in the body passes.
#define B2_REORDER_BODY_BLOCK 512

// The contact arrays that hold awake body indices: the awake set's non-touching contacts (segment 0), then each graph
// color (segment 1 + color), the overflow last. The overflow is solved serially, so it keeps its order: it is never
// sorted, only remapped.
#define B2_REORDER_SEGMENT_COUNT ( B2_GRAPH_COLOR_COUNT + 1 )
#define B2_REORDER_SORTED_SEGMENT_COUNT ( B2_REORDER_SEGMENT_COUNT - 1 )

// One contact array the reorder walks.
typedef struct b2ReorderSegment
{
	b2Array( b2ContactSim ) * array;
	b2ContactSim* sims;
	// The array's new buffer while it is sorted, else NULL.
	b2ContactSim* newSims;
	// N-313: newSims is in the step's stack (count items), copied back into sims; else it replaces the array's buffer.
	bool newInStack;
	// The sorted items (in items or itemScratch) while it is sorted.
	uint64_t* order;
	// This segment's first item in items and itemScratch.
	int base;
	int count;
	uint32_t maxKey;
} b2ReorderSegment;

// A range of one segment's contacts, and what the key pass found in it.
typedef struct b2ReorderJob
{
	int segment;
	int start;
	int end;
	uint32_t firstKey;
	uint32_t lastKey;
	uint32_t maxKey;
	bool sorted;
} b2ReorderJob;

typedef struct b2ReorderContext
{
	b2World* world;

	b2BodySim* sims;
	b2BodyState* states;
	b2BodySim* newSims;
	b2BodyState* newStates;
	// N-313: newSims and newStates are in the step's stack, copied back into sims and states.
	bool bodiesInStack;
	// By body id: the body's awake index + 1, 0 when it is not awake.
	int* slots;
	// The awake bodies in id order: the id in the upper 32 bits, the old awake index in the lower ones.
	const uint64_t* bodyOrder;
	int* newIndices;
	int bodyCount;

	// Pass 1, per worker: the largest body id seen, and whether the ids seen increase.
	uint32_t workerMaxId[B2_MAX_WORKERS];
	bool workerInOrder[B2_MAX_WORKERS];

	b2ReorderSegment segments[B2_REORDER_SEGMENT_COUNT];
	int sortSegments[B2_REORDER_SEGMENT_COUNT];
	int sortSegmentCount;

	b2ReorderJob* jobs;
	int jobCount;

	// One item per contact of the segments sorted: the key in the upper 32 bits, the old index in the lower ones.
	uint64_t* items;
	uint64_t* itemScratch;
} b2ReorderContext;

static b2Array( b2ContactSim ) * b2GetReorderSegmentArray( b2World* world, int segmentIndex )
{
	if ( segmentIndex == 0 )
	{
		b2SolverSet* awakeSet = b2Array_Get( world->solverSets, b2_awakeSet );
		return &awakeSet->contactSims;
	}

	return &world->constraintGraph.colors[segmentIndex - 1].contactSims;
}

// The segments [firstSegment, endSegment) as they are now, their items one after the other. Returns their contacts.
static int b2SetUpReorderSegments( b2ReorderContext* reorder, int firstSegment, int endSegment, int* jobCapacity )
{
	int contactCount = 0;
	*jobCapacity = 0;
	for ( int s = firstSegment; s < endSegment; ++s )
	{
		b2ReorderSegment* segment = reorder->segments + s;
		segment->array = b2GetReorderSegmentArray( reorder->world, s );
		segment->sims = segment->array->data;
		segment->base = contactCount;
		segment->count = segment->array->count;
		contactCount += segment->count;
		*jobCapacity += ( segment->count + B2_REORDER_JOB_SIZE - 1 ) / B2_REORDER_JOB_SIZE;
	}
	return contactCount;
}

// The jobs over the segments [firstSegment, endSegment), in segment order.
static void b2BuildReorderJobs( b2ReorderContext* reorder, int firstSegment, int endSegment )
{
	int jobCount = 0;
	for ( int s = firstSegment; s < endSegment; ++s )
	{
		b2ReorderSegment* segment = reorder->segments + s;
		for ( int start = 0; start < segment->count; start += B2_REORDER_JOB_SIZE )
		{
			b2ReorderJob* job = reorder->jobs + jobCount;
			job->segment = s;
			job->start = start;
			job->end = b2MinInt( start + B2_REORDER_JOB_SIZE, segment->count );
			job->sorted = true;
			jobCount += 1;
		}
	}
	reorder->jobCount = jobCount;
}

// Pass 1.
static void b2ReorderBodySlotsTask( int startIndex, int endIndex, int workerIndex, void* context )
{
	b2ReorderContext* reorder = context;
	const b2BodySim* sims = reorder->sims;
	int* slots = reorder->slots;

	uint32_t maxId = reorder->workerMaxId[workerIndex];
	bool inOrder = reorder->workerInOrder[workerIndex];
	uint32_t previousId = startIndex > 0 ? (uint32_t)sims[startIndex - 1].bodyId : 0;
	for ( int i = startIndex; i < endIndex; ++i )
	{
		uint32_t id = (uint32_t)sims[i].bodyId;
		inOrder = inOrder && ( i == 0 || id > previousId );
		previousId = id;
		maxId = id > maxId ? id : maxId;
		slots[id] = i + 1;
	}

	reorder->workerMaxId[workerIndex] = maxId;
	reorder->workerInOrder[workerIndex] = inOrder;
}

// Pass 3.
static void b2ReorderBodiesTask( int startIndex, int endIndex, int workerIndex, void* context )
{
	B2_UNUSED( workerIndex );
	b2ReorderContext* reorder = context;
	const uint64_t* order = reorder->bodyOrder;
	const b2BodySim* sims = reorder->sims;
	const b2BodyState* states = reorder->states;
	b2BodySim* newSims = reorder->newSims;
	b2BodyState* newStates = reorder->newStates;
	int* newIndices = reorder->newIndices;
	b2Body* bodies = reorder->world->bodies.data;

	for ( int i = startIndex; i < endIndex; ++i )
	{
		uint64_t item = order[i];
		int oldIndex = (int)(uint32_t)item;
		newSims[i] = sims[oldIndex];
		newStates[i] = states[oldIndex];
		newIndices[oldIndex] = i;
		bodies[item >> 32].localIndex = i;
	}
}

// Pass 3, N-313: the gathered sims and states copied back into the awake set's arrays.
static void b2ReorderBodiesCopyTask( int startIndex, int endIndex, int workerIndex, void* context )
{
	B2_UNUSED( workerIndex );
	b2ReorderContext* reorder = context;
	int count = endIndex - startIndex;
	memcpy( reorder->sims + startIndex, reorder->newSims + startIndex, count * sizeof( b2BodySim ) );
	memcpy( reorder->states + startIndex, reorder->newStates + startIndex, count * sizeof( b2BodyState ) );
}

// Pass 4.
static void b2ReorderRemapTask( int startIndex, int endIndex, int workerIndex, void* context )
{
	B2_UNUSED( workerIndex );
	b2ReorderContext* reorder = context;
	const int* newIndices = reorder->newIndices;

	for ( int j = startIndex; j < endIndex; ++j )
	{
		b2ReorderJob* job = reorder->jobs + j;
		b2ContactSim* contactSims = reorder->segments[job->segment].sims;
		for ( int i = job->start; i < job->end; ++i )
		{
			b2ContactSim* contactSim = contactSims + i;
			if ( contactSim->encodedBodySimA >= 0 )
			{
				contactSim->encodedBodySimA = newIndices[contactSim->encodedBodySimA];
			}
			if ( contactSim->encodedBodySimB >= 0 )
			{
				contactSim->encodedBodySimB = newIndices[contactSim->encodedBodySimB];
			}
		}
	}
}

// Pass 5.
static void b2ReorderContactKeysTask( int startIndex, int endIndex, int workerIndex, void* context )
{
	B2_UNUSED( workerIndex );
	b2ReorderContext* reorder = context;
	uint32_t awakeBodyCount = (uint32_t)reorder->bodyCount;

	for ( int j = startIndex; j < endIndex; ++j )
	{
		b2ReorderJob* job = reorder->jobs + j;
		b2ReorderSegment* segment = reorder->segments + job->segment;
		const b2ContactSim* contactSims = segment->sims;
		uint64_t* items = reorder->items + segment->base;

		uint32_t maxKey = 0;
		uint32_t previousKey = 0;
		bool sorted = true;
		for ( int i = job->start; i < job->end; ++i )
		{
			// A negative encoded index (static or not awake) reads as a large unsigned value, so the minimum is the
			// awake index when there is one. A contact without an awake body sorts last.
			uint32_t a = (uint32_t)contactSims[i].encodedBodySimA;
			uint32_t b = (uint32_t)contactSims[i].encodedBodySimB;
			uint32_t key = a < b ? a : b;
			key = key < awakeBodyCount ? key : awakeBodyCount;
			sorted = sorted && key >= previousKey;
			previousKey = key;
			maxKey = key > maxKey ? key : maxKey;
			items[i] = ( (uint64_t)key << 32 ) | (uint32_t)i;
		}

		job->firstKey = (uint32_t)( items[job->start] >> 32 );
		job->lastKey = previousKey;
		job->maxKey = maxKey;
		job->sorted = sorted;
	}
}

// Pass 6.
static void b2ReorderSortTask( int startIndex, int endIndex, int workerIndex, void* context )
{
	B2_UNUSED( workerIndex );
	b2ReorderContext* reorder = context;
	for ( int k = startIndex; k < endIndex; ++k )
	{
		b2ReorderSegment* segment = reorder->segments + reorder->sortSegments[k];
		segment->order = b2RadixSortByKey( reorder->items + segment->base, reorder->itemScratch + segment->base,
										   segment->count, segment->maxKey );
	}
}

// Pass 7, N-313: the gathered contacts copied back, job by job, into the arrays whose new buffer is in the stack.
static void b2ReorderContactsCopyTask( int startIndex, int endIndex, int workerIndex, void* context )
{
	B2_UNUSED( workerIndex );
	b2ReorderContext* reorder = context;
	for ( int j = startIndex; j < endIndex; ++j )
	{
		b2ReorderJob* job = reorder->jobs + j;
		b2ReorderSegment* segment = reorder->segments + job->segment;
		if ( segment->newInStack == false )
		{
			continue;
		}
		memcpy( segment->sims + job->start, segment->newSims + job->start, ( job->end - job->start ) * sizeof( b2ContactSim ) );
	}
}

// Pass 7.
static void b2ReorderContactsTask( int startIndex, int endIndex, int workerIndex, void* context )
{
	B2_UNUSED( workerIndex );
	b2ReorderContext* reorder = context;
	b2Contact* contacts = reorder->world->contacts.data;

	for ( int j = startIndex; j < endIndex; ++j )
	{
		b2ReorderJob* job = reorder->jobs + j;
		b2ReorderSegment* segment = reorder->segments + job->segment;
		b2ContactSim* newSims = segment->newSims;
		if ( newSims == NULL )
		{
			continue;
		}

		const b2ContactSim* sims = segment->sims;
		const uint64_t* order = segment->order;
		for ( int i = job->start; i < job->end; ++i )
		{
			int oldIndex = (int)(uint32_t)order[i];
			newSims[i] = sims[oldIndex];
			if ( oldIndex != i )
			{
				contacts[newSims[i].contactId].localIndex = i;
			}
		}
	}
}

void b2ReorderAwakeBodySims( b2World* world )
{
	b2SolverSet* awakeSet = b2Array_Get( world->solverSets, b2_awakeSet );
	int bodyCount = awakeSet->bodySims.count;
	if ( bodyCount < 2 )
	{
		return;
	}
	B2_ASSERT( awakeSet->bodyStates.count == bodyCount );

	b2ReorderContext context = { 0 };
	b2ReorderContext* reorder = &context;
	reorder->world = world;
	reorder->sims = awakeSet->bodySims.data;
	reorder->states = awakeSet->bodyStates.data;
	reorder->bodyCount = bodyCount;

	b2Stack* stack = &world->stack;
	int idCount = world->bodies.count;
	reorder->slots = b2StackAlloc( stack, idCount * (int)sizeof( int ), "reorder slots" );
	memset( reorder->slots, 0, idCount * sizeof( int ) );

	// Pass 1. Ids are unique, so the order is the identity exactly when they increase.
	for ( int w = 0; w < B2_MAX_WORKERS; ++w )
	{
		reorder->workerInOrder[w] = true;
	}
	b2ParallelFor( world, b2ReorderBodySlotsTask, bodyCount, B2_REORDER_BODY_BLOCK, reorder );

	uint32_t maxId = 0;
	bool inOrder = true;
	for ( int w = 0; w < B2_MAX_WORKERS; ++w )
	{
		maxId = reorder->workerMaxId[w] > maxId ? reorder->workerMaxId[w] : maxId;
		inOrder = inOrder && reorder->workerInOrder[w];
	}

	if ( inOrder )
	{
		b2StackFree( stack, reorder->slots );
		return;
	}

	// Pass 2. Every id up to the largest one is visited, and until then fewer than bodyCount items are written, so the
	// unconditional write stays in the array.
	uint64_t* order = b2StackAlloc( stack, bodyCount * (int)sizeof( uint64_t ), "reorder order" );
	const int* slots = reorder->slots;
	int orderCount = 0;
	for ( uint32_t id = 0; id <= maxId; ++id )
	{
		int slot = slots[id];
		order[orderCount] = ( (uint64_t)id << 32 ) | (uint32_t)( slot - 1 );
		orderCount += slot != 0 ? 1 : 0;
	}
	B2_ASSERT( orderCount == bodyCount );
	reorder->bodyOrder = order;

	// Pass 3.
	reorder->newIndices = b2StackAlloc( stack, bodyCount * (int)sizeof( int ), "reorder indices" );
	// N-313: into the stack when both fit (each allocation rounds up to B2_ALIGNMENT), then copied back.
	int simBytes = bodyCount * (int)sizeof( b2BodySim );
	int stateBytes = bodyCount * (int)sizeof( b2BodyState );
	reorder->bodiesInStack = b2GetStackRoom( stack ) >= simBytes + stateBytes + 2 * B2_ALIGNMENT;
	if ( reorder->bodiesInStack )
	{
		reorder->newSims = b2StackAlloc( stack, simBytes, "reorder body sims" );
		reorder->newStates = b2StackAlloc( stack, stateBytes, "reorder body states" );
	}
	else
	{
		reorder->newSims = b2Alloc( awakeSet->bodySims.capacity * sizeof( b2BodySim ) );
		reorder->newStates = b2Alloc( awakeSet->bodyStates.capacity * sizeof( b2BodyState ) );
	}
	b2ParallelFor( world, b2ReorderBodiesTask, bodyCount, B2_REORDER_BODY_BLOCK, reorder );

	if ( reorder->bodiesInStack )
	{
		b2ParallelFor( world, b2ReorderBodiesCopyTask, bodyCount, B2_REORDER_BODY_BLOCK, reorder );
		b2StackFree( stack, reorder->newStates );
		b2StackFree( stack, reorder->newSims );
	}
	else
	{
		b2Free( awakeSet->bodySims.data, awakeSet->bodySims.capacity * sizeof( b2BodySim ) );
		b2Free( awakeSet->bodyStates.data, awakeSet->bodyStates.capacity * sizeof( b2BodyState ) );
		awakeSet->bodySims.data = reorder->newSims;
		awakeSet->bodyStates.data = reorder->newStates;
	}
	reorder->newSims = NULL;
	reorder->newStates = NULL;

	// Pass 4: every contact array, the overflow included. Sleeping and disabled sets hold no awake index.
	int jobCapacity;
	b2SetUpReorderSegments( reorder, 0, B2_REORDER_SEGMENT_COUNT, &jobCapacity );
	reorder->jobs = b2StackAlloc( stack, b2MaxInt( 1, jobCapacity ) * (int)sizeof( b2ReorderJob ), "reorder jobs" );
	b2BuildReorderJobs( reorder, 0, B2_REORDER_SEGMENT_COUNT );
	b2ParallelFor( world, b2ReorderRemapTask, reorder->jobCount, 1, reorder );

	b2StackFree( stack, reorder->jobs );
	b2StackFree( stack, reorder->newIndices );
	b2StackFree( stack, order );
	b2StackFree( stack, reorder->slots );

	b2ValidateSolverSets( world );
	b2ValidateContacts( world );
}

int b2ReorderAwakeContactSims( b2World* world, int firstSegment, int contactBudget )
{
	B2_ASSERT( 0 <= firstSegment && firstSegment < B2_REORDER_SORTED_SEGMENT_COUNT );
	b2SolverSet* awakeSet = b2Array_Get( world->solverSets, b2_awakeSet );

	b2ReorderContext context = { 0 };
	b2ReorderContext* reorder = &context;
	reorder->world = world;
	reorder->bodyCount = awakeSet->bodySims.count;

	// The segments from firstSegment on that fit in contactBudget contacts together, at least one.
	int endSegment = firstSegment;
	int budgetUsed = 0;
	while ( endSegment < B2_REORDER_SORTED_SEGMENT_COUNT )
	{
		int count = b2GetReorderSegmentArray( world, endSegment )->count;
		if ( endSegment > firstSegment && count > contactBudget - budgetUsed )
		{
			break;
		}
		budgetUsed += count;
		endSegment += 1;
	}

	int jobCapacity;
	int contactCount = b2SetUpReorderSegments( reorder, firstSegment, endSegment, &jobCapacity );
	if ( contactCount > 0 )
	{
		b2Stack* stack = &world->stack;
		reorder->items = b2StackAlloc( stack, contactCount * (int)sizeof( uint64_t ), "reorder items" );
		reorder->itemScratch = b2StackAlloc( stack, contactCount * (int)sizeof( uint64_t ), "reorder item scratch" );
		reorder->jobs = b2StackAlloc( stack, jobCapacity * (int)sizeof( b2ReorderJob ), "reorder jobs" );

		// Pass 5.
		b2BuildReorderJobs( reorder, firstSegment, endSegment );
		b2ParallelFor( world, b2ReorderContactKeysTask, reorder->jobCount, 1, reorder );

		// The segments out of order: a job's keys, or two neighbouring jobs of the same segment.
		bool segmentSorted[B2_REORDER_SEGMENT_COUNT];
		for ( int s = firstSegment; s < endSegment; ++s )
		{
			segmentSorted[s] = true;
		}
		for ( int j = 0; j < reorder->jobCount; ++j )
		{
			b2ReorderJob* job = reorder->jobs + j;
			b2ReorderSegment* segment = reorder->segments + job->segment;
			bool afterNeighbour = j > 0 && reorder->jobs[j - 1].segment == job->segment;
			bool sorted = job->sorted && ( afterNeighbour == false || reorder->jobs[j - 1].lastKey <= job->firstKey );
			segmentSorted[job->segment] = segmentSorted[job->segment] && sorted;
			segment->maxKey = job->maxKey > segment->maxKey ? job->maxKey : segment->maxKey;
		}

		for ( int s = firstSegment; s < endSegment; ++s )
		{
			b2ReorderSegment* segment = reorder->segments + s;
			if ( segment->count >= 2 && segmentSorted[s] == false )
			{
				// N-313: into the stack when it fits, then copied back; else a new buffer that replaces the array's.
				int bytes = segment->count * (int)sizeof( b2ContactSim );
				segment->newInStack = b2GetStackRoom( stack ) >= bytes + B2_ALIGNMENT;
				segment->newSims = segment->newInStack ? b2StackAlloc( stack, bytes, "reorder contact sims" )
													   : b2Alloc( segment->array->capacity * sizeof( b2ContactSim ) );
				reorder->sortSegments[reorder->sortSegmentCount] = s;
				reorder->sortSegmentCount += 1;
			}
		}

		// Passes 6 and 7. The sort is stable, so contacts with the same key keep their order.
		if ( reorder->sortSegmentCount > 0 )
		{
			b2ParallelFor( world, b2ReorderSortTask, reorder->sortSegmentCount, 1, reorder );
			b2ParallelFor( world, b2ReorderContactsTask, reorder->jobCount, 1, reorder );

			bool anyInStack = false;
			for ( int k = 0; k < reorder->sortSegmentCount; ++k )
			{
				anyInStack = anyInStack || reorder->segments[reorder->sortSegments[k]].newInStack;
			}
			if ( anyInStack )
			{
				b2ParallelFor( world, b2ReorderContactsCopyTask, reorder->jobCount, 1, reorder );
			}

			// The stack's buffers are freed last first.
			for ( int k = reorder->sortSegmentCount - 1; k >= 0; --k )
			{
				b2ReorderSegment* segment = reorder->segments + reorder->sortSegments[k];
				if ( segment->newInStack )
				{
					b2StackFree( stack, segment->newSims );
				}
				else
				{
					b2Free( segment->array->data, segment->array->capacity * sizeof( b2ContactSim ) );
					segment->array->data = segment->newSims;
				}
				segment->newSims = NULL;
			}
		}

		b2StackFree( stack, reorder->jobs );
		b2StackFree( stack, reorder->itemScratch );
		b2StackFree( stack, reorder->items );
	}

	b2ValidateSolverSets( world );
	b2ValidateContacts( world );

	return endSegment < B2_REORDER_SORTED_SEGMENT_COUNT ? endSegment : -1;
}

void b2ReorderAwakeSet( b2World* world )
{
	b2SolverSet* awakeSet = b2Array_Get( world->solverSets, b2_awakeSet );
	if ( awakeSet->bodySims.count < 2 )
	{
		return;
	}

	b2ReorderAwakeBodySims( world );
	b2ReorderAwakeContactSims( world, 0, INT_MAX );
}
