// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

#include "determinism.h"
#include "test_macros.h"

#include "box2d/box2d.h"
#include "box2d/types.h"

#include <stdio.h>

#ifdef BOX2D_PROFILE
#include <tracy/TracyC.h>
#else
#define TracyCFrameMark
#endif

static int SingleMultithreadingTest( int workerCount )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.workerCount = workerCount;

	b2WorldId worldId = b2CreateWorld( &worldDef );

	FallingHingeData data = CreateFallingHinges( worldId );

	float timeStep = 1.0f / 60.0f;
	int stepLimit = 500;
	for ( int i = 0; i < stepLimit; ++i )
	{
		int subStepCount = 4;
		b2World_Step( worldId, timeStep, subStepCount );
		TracyCFrameMark;

		bool done = UpdateFallingHinges( worldId, &data );
		if ( done )
		{
			break;
		}
	}

	b2DestroyWorld( worldId );

	if ( data.sleepStep != EXPECTED_SLEEP_STEP || data.hash != EXPECTED_HASH )
	{
		printf( "  workers=%d sleepStep=%d hash=0x%08X\n", workerCount, data.sleepStep, data.hash );
	}

	ENSURE( data.sleepStep == EXPECTED_SLEEP_STEP );
	ENSURE( data.hash == EXPECTED_HASH );

	DestroyFallingHinges( &data );

	return 0;
}

// Test multithreaded determinism.
static int MultithreadingTest( void )
{
	for ( int run = 0; run < 3; ++run )
	{
		for ( int workerCount = 1; workerCount < 16; workerCount += 2 )
		{
			int result = SingleMultithreadingTest( workerCount );
			ENSURE( result == 0 );
		}

		for ( int workerCount = 32; workerCount >= 0; workerCount -= 5 )
		{
			int result = SingleMultithreadingTest( workerCount );
			ENSURE( result == 0 );
		}
	}

	return 0;
}

// Test determinism using the built-in scheduler (no external task system).
static int BuiltInSchedulerTest( void )
{
	for ( int workerCount = 2; workerCount <= 8; workerCount += 2 )
	{
		b2WorldDef worldDef = b2DefaultWorldDef();
		worldDef.workerCount = workerCount;

		b2WorldId worldId = b2CreateWorld( &worldDef );

		FallingHingeData data = CreateFallingHinges( worldId );

		float timeStep = 1.0f / 60.0f;
		int stepLimit = 1000;
		for ( int i = 0; i < stepLimit; ++i )
		{
			int subStepCount = 4;
			b2World_Step( worldId, timeStep, subStepCount );

			bool done = UpdateFallingHinges( worldId, &data );
			if ( done )
			{
				break;
			}
		}

		b2DestroyWorld( worldId );

		if ( data.sleepStep != EXPECTED_SLEEP_STEP || data.hash != EXPECTED_HASH )
		{
			printf( "  built-in scheduler workers=%d sleepStep=%d hash=0x%08X\n", workerCount, data.sleepStep, data.hash );
		}

		ENSURE( data.sleepStep == EXPECTED_SLEEP_STEP );
		ENSURE( data.hash == EXPECTED_HASH );

		DestroyFallingHinges( &data );
	}

	return 0;
}

// Test cross-platform determinism.
static int CrossPlatformTest( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );

	FallingHingeData data = CreateFallingHinges( worldId );

	float timeStep = 1.0f / 60.0f;

	bool done = false;
	while ( done == false )
	{
		int subStepCount = 4;
		b2World_Step( worldId, timeStep, subStepCount );
		TracyCFrameMark;

		done = UpdateFallingHinges( worldId, &data );
	}

	if ( data.sleepStep != EXPECTED_SLEEP_STEP || data.hash != EXPECTED_HASH )
	{
		printf( "  cross-platform sleepStep=%d hash=0x%08X\n", data.sleepStep, data.hash );
	}

	ENSURE( data.sleepStep == EXPECTED_SLEEP_STEP );
	ENSURE( data.hash == EXPECTED_HASH );

	DestroyFallingHinges( &data );

	b2DestroyWorld( worldId );

	return 0;
}

static int SingleFallingHingeTest( int workerCount, bool sse2Fallback )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.workerCount = workerCount;
	b2WorldId worldId = b2CreateWorld( &worldDef );
	b2World_EnableSSE2Fallback( worldId, sse2Fallback );

	FallingHingeData data = CreateFallingHinges( worldId );

	float timeStep = 1.0f / 60.0f;
	bool done = false;
	while ( done == false )
	{
		b2World_Step( worldId, timeStep, 4 );
		done = UpdateFallingHinges( worldId, &data );
	}

	b2DestroyWorld( worldId );

	if ( data.sleepStep != EXPECTED_SLEEP_STEP || data.hash != EXPECTED_HASH )
	{
		printf( "  sse2Fallback=%d workers=%d sleepStep=%d hash=0x%08X\n", sse2Fallback ? 1 : 0, workerCount, data.sleepStep,
				data.hash );
	}

	ENSURE( data.sleepStep == EXPECTED_SLEEP_STEP );
	ENSURE( data.hash == EXPECTED_HASH );

	DestroyFallingHinges( &data );

	return 0;
}

static b2WorldId CreateBouncePile( int workerCount, bool sse2Fallback )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.workerCount = workerCount;
	b2WorldId worldId = b2CreateWorld( &worldDef );
	b2World_EnableSSE2Fallback( worldId, sse2Fallback );

	b2BodyDef groundDef = b2DefaultBodyDef();
	b2BodyId groundId = b2CreateBody( worldId, &groundDef );
	b2ShapeDef groundShapeDef = b2DefaultShapeDef();
	groundShapeDef.material.tangentSpeed = 0.5f;
	b2Segment segment = { { -40.0f, 0.0f }, { 40.0f, 0.0f } };
	b2CreateSegmentShape( groundId, &groundShapeDef, &segment );

	b2Polygon box = b2MakeRoundedBox( 0.4f, 0.3f, 0.05f );
	b2Circle circle = { { 0.0f, 0.0f }, 0.35f };

	for ( int i = 0; i < 300; ++i )
	{
		int column = i % 30;
		int row = i / 30;

		b2BodyDef bodyDef = b2DefaultBodyDef();
		bodyDef.type = b2_dynamicBody;
		bodyDef.position = (b2Pos){ -15.0f + 1.0f * (float)column + 0.1f * (float)( row % 2 ), 1.0f + 0.9f * (float)row };
		bodyDef.rotation = b2MakeRot( 0.3f * (float)i );
		b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

		b2ShapeDef shapeDef = b2DefaultShapeDef();
		shapeDef.material.restitution = ( i % 3 ) == 0 ? 0.0f : 0.25f * (float)( i % 5 );
		shapeDef.material.friction = 0.2f + 0.1f * (float)( i % 7 );
		shapeDef.material.rollingResistance = ( i % 4 ) == 0 ? 0.1f : 0.0f;
		shapeDef.enableHitEvents = ( i % 2 ) == 0;

		if ( i % 3 == 1 )
		{
			b2CreateCircleShape( bodyId, &shapeDef, &circle );
		}
		else
		{
			b2CreatePolygonShape( bodyId, &shapeDef, &box );
		}
	}

	return worldId;
}

// Width 4 and the native width must produce bitwise identical simulations.
static int SIMDWidthTest( void )
{
	if ( b2IsAVX2Available() == false )
	{
		printf( "  subtest skipped: SIMDWidthTest, native SIMD width is 4\n" );
		return 0;
	}

	for ( int workerCount = 0; workerCount <= 4; workerCount += 4 )
	{
		ENSURE( SingleFallingHingeTest( workerCount, true ) == 0 );

		b2WorldId narrowId = CreateBouncePile( workerCount, true );
		b2WorldId wideId = CreateBouncePile( workerCount, false );

		float timeStep = 1.0f / 60.0f;
		for ( int i = 0; i < 300; ++i )
		{
			b2World_Step( narrowId, timeStep, 4 );
			b2World_Step( wideId, timeStep, 4 );
			ENSURE( b2World_GetStateHash( narrowId ) == b2World_GetStateHash( wideId ) );
		}

		b2DestroyWorld( narrowId );
		b2DestroyWorld( wideId );
	}

	return 0;
}

// WeedJS E-322: the falling hinges (joints, then sleep) with the awake bodies reordered every reorderInterval steps.
static int SingleReorderedFallingHingeTest( int workerCount, int reorderInterval, bool explicitCall )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.workerCount = workerCount;
	b2WorldId worldId = b2CreateWorld( &worldDef );
	if ( explicitCall == false )
	{
		b2World_SetAwakeReorderInterval( worldId, reorderInterval );
	}

	FallingHingeData data = CreateFallingHinges( worldId );

	float timeStep = 1.0f / 60.0f;
	bool done = false;
	int step = 0;
	while ( done == false )
	{
		if ( explicitCall && step % reorderInterval == 0 )
		{
			b2World_ReorderAwakeBodies( worldId );
		}
		b2World_Step( worldId, timeStep, 4 );
		done = UpdateFallingHinges( worldId, &data );
		step += 1;
	}

	b2DestroyWorld( worldId );

	if ( data.sleepStep != EXPECTED_SLEEP_STEP || data.hash != EXPECTED_HASH )
	{
		printf( "  reorder=%d explicit=%d workers=%d sleepStep=%d hash=0x%08X\n", reorderInterval, explicitCall ? 1 : 0,
				workerCount, data.sleepStep, data.hash );
	}

	ENSURE( data.sleepStep == EXPECTED_SLEEP_STEP );
	ENSURE( data.hash == EXPECTED_HASH );

	DestroyFallingHinges( &data );

	return 0;
}

#define REORDER_PILE_CAPACITY 512

// The poses and velocities of the bodies that moved, in body id order (the move events come in awake order).
static uint32_t HashMovedBodiesById( b2WorldId worldId, int* moveCount )
{
	b2BodyEvents events = b2World_GetBodyEvents( worldId );
	if ( events.moveCount > REORDER_PILE_CAPACITY )
	{
		*moveCount = -1;
		return 0;
	}

	int order[REORDER_PILE_CAPACITY];
	for ( int i = 0; i < events.moveCount; ++i )
	{
		int j = i;
		while ( j > 0 && events.moveEvents[order[j - 1]].bodyId.index1 > events.moveEvents[i].bodyId.index1 )
		{
			order[j] = order[j - 1];
			j -= 1;
		}
		order[j] = i;
	}

	uint32_t hash = B2_HASH_INIT;
	for ( int i = 0; i < events.moveCount; ++i )
	{
		const b2BodyMoveEvent* event = events.moveEvents + order[i];
		b2Vec2 v = b2Body_GetLinearVelocity( event->bodyId );
		float w = b2Body_GetAngularVelocity( event->bodyId );
		hash = b2Hash( hash, (const uint8_t*)&event->bodyId.index1, sizeof( int32_t ) );
		hash = b2Hash( hash, (const uint8_t*)&event->transform, sizeof( b2WorldTransform ) );
		hash = b2Hash( hash, (const uint8_t*)&v, sizeof( b2Vec2 ) );
		hash = b2Hash( hash, (const uint8_t*)&w, sizeof( float ) );
		hash = b2Hash( hash, (const uint8_t*)&event->fellAsleep, sizeof( bool ) );
	}

	*moveCount = events.moveCount;
	return hash;
}

// Thirty small heaps of boxes and circles that settle and fall asleep one by one.
static b2WorldId CreateSleepyHeaps( int workerCount, b2BodyId* bodyIds, int bodyCapacity )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.workerCount = workerCount;
	b2WorldId worldId = b2CreateWorld( &worldDef );

	b2BodyDef groundDef = b2DefaultBodyDef();
	b2BodyId groundId = b2CreateBody( worldId, &groundDef );
	b2ShapeDef groundShapeDef = b2DefaultShapeDef();
	b2Polygon ground = b2MakeOffsetBox( 100.0f, 1.0f, (b2Vec2){ 0.0f, -1.0f }, b2Rot_identity );
	b2CreatePolygonShape( groundId, &groundShapeDef, &ground );

	b2Polygon box = b2MakeBox( 0.4f, 0.4f );
	b2Circle circle = { { 0.0f, 0.0f }, 0.4f };
	int count = 0;
	for ( int heap = 0; heap < 30; ++heap )
	{
		for ( int i = 0; i < 10 && count < bodyCapacity; ++i )
		{
			b2BodyDef bodyDef = b2DefaultBodyDef();
			bodyDef.type = b2_dynamicBody;
			bodyDef.position = (b2Pos){ -90.0f + 6.0f * (float)heap + 0.2f * (float)( i % 3 ), 0.5f + 0.85f * (float)i };
			b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

			b2ShapeDef shapeDef = b2DefaultShapeDef();
			shapeDef.material.friction = 0.6f;
			shapeDef.material.rollingResistance = 0.2f;
			if ( ( heap + i ) % 4 == 0 )
			{
				b2CreateCircleShape( bodyId, &shapeDef, &circle );
			}
			else
			{
				b2CreatePolygonShape( bodyId, &shapeDef, &box );
			}

			bodyIds[count] = bodyId;
			count += 1;
		}
	}

	return worldId;
}

// One step of a world and of its reordered twin (reordered by b2World_ReorderAwakeBodies before every step that is a
// multiple of reorderEvery, when that is not 0): the same bodies must move the same way, with the same contact events
// in the same order.
static int StepTwins( b2WorldId plainId, b2WorldId reorderedId, int step, int reorderEvery, int* moveCount )
{
	if ( reorderEvery > 0 && step % reorderEvery == 0 )
	{
		b2World_ReorderAwakeBodies( reorderedId );
	}

	float timeStep = 1.0f / 60.0f;
	b2World_Step( plainId, timeStep, 4 );
	b2World_Step( reorderedId, timeStep, 4 );

	int plainMoves = 0, reorderedMoves = 0;
	ENSURE( HashMovedBodiesById( plainId, &plainMoves ) == HashMovedBodiesById( reorderedId, &reorderedMoves ) );
	ENSURE( plainMoves == reorderedMoves && plainMoves >= 0 );
	*moveCount = plainMoves;

	b2ContactEvents plainEvents = b2World_GetContactEvents( plainId );
	b2ContactEvents reorderedEvents = b2World_GetContactEvents( reorderedId );
	ENSURE( plainEvents.beginCount == reorderedEvents.beginCount );
	ENSURE( plainEvents.endCount == reorderedEvents.endCount );
	ENSURE( plainEvents.hitCount == reorderedEvents.hitCount );
	for ( int j = 0; j < plainEvents.beginCount; ++j )
	{
		ENSURE( plainEvents.beginEvents[j].contactId.index1 == reorderedEvents.beginEvents[j].contactId.index1 );
	}
	for ( int j = 0; j < plainEvents.endCount; ++j )
	{
		ENSURE( plainEvents.endEvents[j].contactId.index1 == reorderedEvents.endEvents[j].contactId.index1 );
	}
	for ( int j = 0; j < plainEvents.hitCount; ++j )
	{
		ENSURE( plainEvents.hitEvents[j].contactId.index1 == reorderedEvents.hitEvents[j].contactId.index1 );
		ENSURE( plainEvents.hitEvents[j].approachSpeed == reorderedEvents.hitEvents[j].approachSpeed );
	}

	return 0;
}

// Reordering the awake bodies changes no result: the falling hinges reach the expected hash and sleep step with any
// reorder interval; a pile of boxes and circles on a conveyor (restitution, rolling resistance, hit events), reordered
// by the world setting, and heaps that fall asleep and are woken again, reordered by explicit calls, move bit for bit
// like their twins without the reorder.
static int AwakeReorderTest( void )
{
	int intervals[] = { 1, 7, 60 };
	for ( int i = 0; i < 3; ++i )
	{
		ENSURE( SingleReorderedFallingHingeTest( 0, intervals[i], false ) == 0 );
		ENSURE( SingleReorderedFallingHingeTest( 4, intervals[i], false ) == 0 );
		ENSURE( SingleReorderedFallingHingeTest( 4, intervals[i], true ) == 0 );
	}

	for ( int workerCount = 0; workerCount <= 4; workerCount += 4 )
	{
		b2WorldId plainId = CreateBouncePile( workerCount, false );
		b2WorldId reorderedId = CreateBouncePile( workerCount, false );
		b2World_SetAwakeReorderInterval( reorderedId, 3 );

		int moveCount = 0;
		for ( int i = 0; i < 300; ++i )
		{
			ENSURE( StepTwins( plainId, reorderedId, i, 0, &moveCount ) == 0 );
		}

		b2DestroyWorld( plainId );
		b2DestroyWorld( reorderedId );
	}

	for ( int workerCount = 0; workerCount <= 4; workerCount += 4 )
	{
		b2BodyId plainBodies[300], reorderedBodies[300];
		b2WorldId plainId = CreateSleepyHeaps( workerCount, plainBodies, 300 );
		b2WorldId reorderedId = CreateSleepyHeaps( workerCount, reorderedBodies, 300 );

		// Let the heaps fall asleep, then wake every third heap and let them settle again.
		int moveCount = 0, fewestAwake = 300;
		for ( int i = 0; i < 900; ++i )
		{
			if ( i == 450 )
			{
				for ( int k = 0; k < 300; k += 30 )
				{
					b2Body_ApplyLinearImpulseToCenter( plainBodies[k], (b2Vec2){ 2.0f, 4.0f }, true );
					b2Body_ApplyLinearImpulseToCenter( reorderedBodies[k], (b2Vec2){ 2.0f, 4.0f }, true );
				}
			}

			ENSURE( StepTwins( plainId, reorderedId, i, 5, &moveCount ) == 0 );
			fewestAwake = i < 450 && moveCount < fewestAwake ? moveCount : fewestAwake;
		}

		ENSURE( fewestAwake < 300 );
		printf( "  reorder heaps workers=%d fewest awake before the wake=%d, awake at the end=%d\n", workerCount, fewestAwake,
				moveCount );

		b2DestroyWorld( plainId );
		b2DestroyWorld( reorderedId );
	}

	return 0;
}

int DeterminismTest( void )
{
	RUN_SUBTEST( MultithreadingTest );
	RUN_SUBTEST( BuiltInSchedulerTest );
	RUN_SUBTEST( CrossPlatformTest );
	RUN_SUBTEST( SIMDWidthTest );
	RUN_SUBTEST( AwakeReorderTest );

	return 0;
}
