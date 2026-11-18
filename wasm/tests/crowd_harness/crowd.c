// WeedJS physics harness: a Predator-like crowd stepped by Box2D's own scheduler, in Node.
//
// N circle walkers (dynamic, no gravity, radius 8 px) on a field sized for a few contacts each, among static
// boxes (buildings), stepped at 60 Hz with 4 substeps and the WeedJS defaults (lengthUnitsPerMeter 100,
// contactHertz 30, damping ratio 0.7, contactSpeed 1000, maximumLinearSpeed 50000, sleeping on). Before each
// step every walker gets a velocity like logic sends: a heading that turns a little each step, from a seeded
// xorshift, so a run is the same sequence of inputs every time. The world uses Box2D's internal scheduler
// (no task callbacks), the one the WeedJS build runs, E-298's spin included.
//
// Output, one JSON line: the step times of the measured steps (mean, median, p95, after the warm-up), the mean
// of each b2Profile stage over those steps (so an A/B shows which stage moved), the counters of the last step, and a hash of every walker's transform bits after the last step. Two builds of
// the same inputs must print the same hash for a change that claims bit-identical results. The Weed build
// defines B2_COARSE_PROFILE (WeedJS E-235): only step, collide, solve (the finalize included), sleepIslands and
// sensors are timed there, and the finer stages read 0; a build without it fills them all.
//
// WeedJS E-322: the walkers' creation order. order 0 creates them in spawn order, at uniform random places (Predator's
// order: ids, body sims and contacts spatially random); order 1 creates the same walkers, with the same places, headings
// and speeds, sorted by the Morton code of their place, so neighbours sit near each other in Box2D's arrays when the run
// starts (the ceiling of a periodic re-sort, as walkers drift apart again). Order 0 prints the hash the harness printed
// before the option. The output adds the mean step of each window of measured steps (window steps), and the id distance
// of the walker pairs in contact after the last step (the order's coherence: the share of pairs 64 ids apart or less
// and the median distance).
//
// Args (all optional): bodies steps warmup workers seed order window
#include "box2d/box2d.h"
#include "box2d/math_functions.h"

#include <emscripten.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t g_rng;

static uint32_t next_u32( void )
{
	g_rng ^= g_rng << 13;
	g_rng ^= g_rng >> 17;
	g_rng ^= g_rng << 5;
	return g_rng;
}

// [0, 1)
static float next_unit( void )
{
	return (float)( next_u32() >> 8 ) * ( 1.0f / 16777216.0f );
}

static int compare_double( const void* a, const void* b )
{
	double x = *(const double*)a, y = *(const double*)b;
	return ( x > y ) - ( x < y );
}

// E-322: Morton order of the spawn places.
static uint32_t* g_mortonKeys;

static uint32_t morton_spread( uint32_t v )
{
	v &= 0xffffu;
	v = ( v | ( v << 8 ) ) & 0x00ff00ffu;
	v = ( v | ( v << 4 ) ) & 0x0f0f0f0fu;
	v = ( v | ( v << 2 ) ) & 0x33333333u;
	v = ( v | ( v << 1 ) ) & 0x55555555u;
	return v;
}

static int compare_morton( const void* a, const void* b )
{
	uint32_t x = g_mortonKeys[*(const int*)a], y = g_mortonKeys[*(const int*)b];
	return ( x > y ) - ( x < y );
}

static int compare_int( const void* a, const void* b )
{
	int x = *(const int*)a, y = *(const int*)b;
	return ( x > y ) - ( x < y );
}

static uint64_t fnv1a( uint64_t h, const void* data, size_t n )
{
	const uint8_t* p = (const uint8_t*)data;
	for ( size_t i = 0; i < n; ++i )
	{
		h ^= p[i];
		h *= 1099511628211ull;
	}
	return h;
}

int main( int argc, char** argv )
{
	int bodyCount = argc > 1 ? atoi( argv[1] ) : 38000;
	int stepCount = argc > 2 ? atoi( argv[2] ) : 600;
	int warmup = argc > 3 ? atoi( argv[3] ) : 120;
	int workers = argc > 4 ? atoi( argv[4] ) : 4;
	g_rng = argc > 5 ? (uint32_t)strtoul( argv[5], NULL, 10 ) : 0x9e3779b9u;
	if ( g_rng == 0 )
		g_rng = 1;
	int order = argc > 6 ? atoi( argv[6] ) : 0;
	int window = argc > 7 ? atoi( argv[7] ) : 60;
	if ( warmup >= stepCount )
		warmup = stepCount / 2;
	if ( window < 1 )
		window = 1;

	const float radius = 8.0f;
	const float spacing = 40.0f; // field area per walker: (40 px)^2
	const float side = sqrtf( (float)bodyCount ) * spacing;
	const int buildingCount = bodyCount / 100;

	b2SetLengthUnitsPerMeter( 100.0f );
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = (b2Vec2){ 0.0f, 0.0f };
	worldDef.contactHertz = 30.0f;
	worldDef.contactDampingRatio = 0.7f;
	worldDef.contactSpeed = 1000.0f;
	worldDef.maximumLinearSpeed = 50000.0f;
	worldDef.workerCount = workers;
	b2WorldId world = b2CreateWorld( &worldDef );
	b2World_EnableSleeping( world, true );

	// Buildings: static boxes 40 to 160 px a side.
	for ( int i = 0; i < buildingCount; ++i )
	{
		b2BodyDef def = b2DefaultBodyDef();
		def.type = b2_staticBody;
		def.position = (b2Pos){ next_unit() * side, next_unit() * side };
		b2BodyId body = b2CreateBody( world, &def );
		b2ShapeDef shapeDef = b2DefaultShapeDef();
		b2Polygon box = b2MakeBox( 20.0f + 60.0f * next_unit(), 20.0f + 60.0f * next_unit() );
		b2CreatePolygonShape( body, &shapeDef, &box );
	}

	b2BodyId* walkers = (b2BodyId*)malloc( sizeof( b2BodyId ) * (size_t)bodyCount );
	float* heading = (float*)malloc( sizeof( float ) * (size_t)bodyCount );
	float* speed = (float*)malloc( sizeof( float ) * (size_t)bodyCount );
	float* spawnX = (float*)malloc( sizeof( float ) * (size_t)bodyCount );
	float* spawnY = (float*)malloc( sizeof( float ) * (size_t)bodyCount );
	int* createOrder = (int*)malloc( sizeof( int ) * (size_t)bodyCount );
	// The same draws in the same sequence as the harness made them while it created each walker.
	for ( int i = 0; i < bodyCount; ++i )
	{
		spawnX[i] = next_unit() * side;
		spawnY[i] = next_unit() * side;
		heading[i] = next_unit() * 6.2831853f;
		speed[i] = 30.0f + 30.0f * next_unit();
		createOrder[i] = i;
	}
	if ( order == 1 )
	{
		g_mortonKeys = (uint32_t*)malloc( sizeof( uint32_t ) * (size_t)bodyCount );
		for ( int i = 0; i < bodyCount; ++i )
		{
			uint32_t qx = (uint32_t)( spawnX[i] / side * 65535.0f );
			uint32_t qy = (uint32_t)( spawnY[i] / side * 65535.0f );
			g_mortonKeys[i] = morton_spread( qx ) | ( morton_spread( qy ) << 1 );
		}
		qsort( createOrder, (size_t)bodyCount, sizeof( int ), compare_morton );
		free( g_mortonKeys );
		g_mortonKeys = NULL;
	}
	for ( int k = 0; k < bodyCount; ++k )
	{
		int i = createOrder[k];
		b2BodyDef def = b2DefaultBodyDef();
		def.type = b2_dynamicBody;
		def.position = (b2Pos){ spawnX[i], spawnY[i] };
		def.motionLocks.angularZ = true; // walkers stay upright (fixedRotation in WeedJS)
		walkers[i] = b2CreateBody( world, &def );
		b2ShapeDef shapeDef = b2DefaultShapeDef();
		shapeDef.density = 1.0f;
		b2Circle circle = { { 0.0f, 0.0f }, radius };
		b2CreateCircleShape( walkers[i], &shapeDef, &circle );
	}

	// b2Profile stages averaged over the measured steps (ms).
#define B2_HARNESS_STAGES( X )                                                                                         \
	X( pairs ) X( collide ) X( solve ) X( solverSetup ) X( prepareConstraints ) X( integrateVelocities ) X( warmStart )    \
		X( solveImpulses ) X( integratePositions ) X( relaxImpulses ) X( restitution ) X( storeImpulses ) X( splitIslands ) \
			X( transforms ) X( refit ) X( bullets ) X( sleepIslands )
#define B2_HARNESS_DECLARE( name ) double stage_##name = 0.0;
	B2_HARNESS_STAGES( B2_HARNESS_DECLARE )

	const float dt = 1.0f / 60.0f;
	int measured = stepCount - warmup;
	double* times = (double*)malloc( sizeof( double ) * (size_t)measured );
	for ( int step = 0; step < stepCount; ++step )
	{
		for ( int i = 0; i < bodyCount; ++i )
		{
			heading[i] += ( next_unit() - 0.5f ) * 0.2f;
			float h = heading[i];
			b2Body_SetLinearVelocity( walkers[i], (b2Vec2){ speed[i] * cosf( h ), speed[i] * sinf( h ) } );
		}
		double t0 = emscripten_get_now();
		b2World_Step( world, dt, 4 );
		double t1 = emscripten_get_now();
		if ( step >= warmup )
		{
			times[step - warmup] = t1 - t0;
			b2Profile profile = b2World_GetProfile( world );
#define B2_HARNESS_ADD( name ) stage_##name += profile.name;
			B2_HARNESS_STAGES( B2_HARNESS_ADD )
		}
	}

	double sum = 0.0;
	for ( int i = 0; i < measured; ++i )
		sum += times[i];
	// E-322: the mean step of each window of measured steps, in step order (before the sort below).
	int windowCount = ( measured + window - 1 ) / window;
	double* windowMeans = (double*)malloc( sizeof( double ) * (size_t)windowCount );
	for ( int w = 0; w < windowCount; ++w )
	{
		int first = w * window;
		int last = first + window < measured ? first + window : measured;
		double windowSum = 0.0;
		for ( int i = first; i < last; ++i )
			windowSum += times[i];
		windowMeans[w] = windowSum / ( last - first );
	}
	qsort( times, (size_t)measured, sizeof( double ), compare_double );

	// E-322: the id distance of the walker pairs in contact (each pair once: from its lower id).
	int pairCount = 0, nearPairs = 0;
	int distanceCapacity = bodyCount * 4;
	int* distances = (int*)malloc( sizeof( int ) * (size_t)distanceCapacity );
	b2ContactData contactData[64];
	for ( int i = 0; i < bodyCount; ++i )
	{
		int self = walkers[i].index1;
		int n = b2Body_GetContactData( walkers[i], contactData, 64 );
		for ( int c = 0; c < n; ++c )
		{
			b2BodyId a = b2Shape_GetBody( contactData[c].shapeIdA );
			b2BodyId b = b2Shape_GetBody( contactData[c].shapeIdB );
			int other = a.index1 == self ? b.index1 : a.index1;
			if ( b2Body_GetType( a.index1 == self ? b : a ) != b2_dynamicBody || other < self )
				continue;
			int d = other - self;
			if ( pairCount < distanceCapacity )
				distances[pairCount] = d;
			pairCount += 1;
			nearPairs += d <= 64 ? 1 : 0;
		}
	}
	int storedPairs = pairCount < distanceCapacity ? pairCount : distanceCapacity;
	qsort( distances, (size_t)storedPairs, sizeof( int ), compare_int );
	int medianDistance = storedPairs > 0 ? distances[storedPairs / 2] : 0;
	free( distances );

	uint64_t hash = 1469598103934665603ull;
	for ( int i = 0; i < bodyCount; ++i )
	{
		b2WorldTransform t = b2Body_GetTransform( walkers[i] );
		b2Vec2 v = b2Body_GetLinearVelocity( walkers[i] );
		hash = fnv1a( hash, &t, sizeof( t ) );
		hash = fnv1a( hash, &v, sizeof( v ) );
	}

	printf( "{\"stages\":{" );
	{
		const char* separator = "";
#define B2_HARNESS_PRINT( name )                                                                                       \
	printf( "%s\"" #name "\":%.4f", separator, stage_##name / measured );                                               \
	separator = ",";
		B2_HARNESS_STAGES( B2_HARNESS_PRINT )
	}
	printf( "},\"windowMeans\":[" );
	for ( int w = 0; w < windowCount; ++w )
		printf( "%s%.4f", w > 0 ? "," : "", windowMeans[w] );
	printf( "],\"order\":%d,\"window\":%d,\"walkerPairs\":%d,\"nearPairShare\":%.4f,\"medianIdDistance\":%d,", order, window,
			pairCount, pairCount > 0 ? (double)nearPairs / pairCount : 0.0, medianDistance );

	b2Counters c = b2World_GetCounters( world );
	printf( "\"bodies\":%d,\"buildings\":%d,\"steps\":%d,\"warmup\":%d,\"workers\":%d,"
			"\"meanMs\":%.4f,\"medianMs\":%.4f,\"p95Ms\":%.4f,"
			"\"contacts\":%d,\"awakeContacts\":%d,\"recycledContacts\":%d,\"islands\":%d,"
			"\"poseHash\":\"%016llx\"}\n",
			bodyCount, buildingCount, stepCount, warmup, workers, sum / measured, times[measured / 2],
			times[( measured * 95 ) / 100], c.contactCount, c.awakeContactCount, c.recycledContactCount, c.islandCount,
			(unsigned long long)hash );

	b2DestroyWorld( world );
	free( walkers );
	free( heading );
	free( speed );
	free( times );
	free( windowMeans );
	free( spawnX );
	free( spawnY );
	free( createOrder );
	return 0;
}
