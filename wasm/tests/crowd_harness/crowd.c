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
// and the median distance). order 2 keeps spawn ids but shuffles the awake set as sleeping and waking do (Predator's
// state after a while): its walkers get order 0's inputs and print its hash.
//
// WeedJS E-322 reorder: b2World_ReorderAwakeBodies puts the awake bodies back in id order, and the contacts in body order,
// while the run goes on. reorder N > 0 calls it before every step whose index is a multiple of N and times each call apart
// from the step (reorderMeanMs, and meanWithReorderMs: the measured steps' mean with the reorders among them added); N < 0
// sets the world to do the same every -N steps at the start of the step (b2World_SetAwakeReorderInterval), whose time then
// lands in the step. The reorder changes no result: every reorder value must print the poseHash of reorder 0.
//
// The tail (WeedJS E-322 pool): a reorder costs its whole time in one step, so the output also gives the measured steps'
// p99 and longest step (p99Ms, maxMs), and the same with the reorder called from outside added to the step it preceded
// (p99WithReorderMs, maxWithReorderMs). The reorder's own time per occurrence is reorderMeanMs (every reorder of the run)
// and reorderMaxMs (the measured ones): with N < 0 it is read from b2Profile.reorder, inside the step, where the step's
// workers are already spinning, as in WeedJS. A world that spreads one reorder over a few steps reports each of those
// steps as a reorder there, so reorderPerCycleMs gives the whole reorder: the measured reorder time over the measured
// steps whose index is a multiple of N.
//
// perStep 1: every measured step prints a line to stderr as it runs (its time in each world, and the reorder's when one
// ran), so a long run can be watched.
//
// pairReorder M (not 0): a second crowd, the same in every input, in a second world of the same process, with reorder M
// instead of reorder N. The two worlds step in turn (the first one first on even steps, the second one first on odd
// steps), so whatever else the machine does lands on both; the output gains "pair" with the second crowd's numbers, and
// both must print the same poseHash.
//
// churn C: before every step, C walkers picked by their own random sequence fall asleep and wake at once (their island
// with them), which moves them to the end of the awake set as Predator's sleeping and waking civilians do, so the awake
// order keeps drifting from the id order through the run. It changes the run (a woken walker restarts from rest), the
// same way in both worlds of a pair.
//
// Weed mode (WeedJS E-325; run.mjs --weed 1 compiles this file with CROWD_WEED, the WeedJS glue wasm_wrapper.c included
// with WEED_STEP_TIMERS, and LiquidFun's lf_particle_system.c): the crowd is made and stepped through the glue, as the
// WeedJS physics worker does: create_world, bind_game_buffers, each body at an entity slot (buildings and walkers in 40
// runs of slots with gaps, a third of the table empty, as an entity pool holds them), velocities with
// body_set_linear_velocity, churn with body_set_awake, and step_world, whose sleep paint, moved-body export and other
// exports run around b2World_Step. The step time is then step_world's; the output adds b2World_Step's own time (b2Profile
// step), the glue's time around it (the difference), the paint's and the export's own times (paintMs, exportMs), the
// moved bodies a step, the bodies that fell asleep, and weedHash: every step's moved list in order with its fell-asleep
// flags, the sleeping flags and the eight state channels of every slot, chained. Two builds that claim the same exports
// must print the same weedHash. A single world only (the glue's tables are global): no pair.
// idle P (weed mode): P of every 100 walkers stand still in turns of 240 steps (their velocity set to zero once, then
// left alone), so islands fall asleep in the step and wake again (the fell-asleep path).
// fast K (weed mode): K walkers move at 3000 px/s (continuous collision) and spin, every second one a bullet, and every
// 60 steps they are put back at their spawn place with body_set_transform (a teleport through a command).
//
// Args (all optional): bodies steps warmup workers seed order window reorder pairReorder churn perStep idle fast
#include <stdbool.h>
#include "box2d/box2d.h"
#include "box2d/math_functions.h"

#include <emscripten.h>
#include <malloc.h>
#include <math.h>
#include <unistd.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined( CROWD_WEED )
#define WEED_STEP_TIMERS 1
#include "wasm_wrapper.c"
#endif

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

// b2Profile stages averaged over the measured steps (ms).
#define B2_HARNESS_STAGES( X )                                                                                         \
	X( pairs ) X( collide ) X( solve ) X( solverSetup ) X( prepareConstraints ) X( integrateVelocities ) X( warmStart )    \
		X( solveImpulses ) X( integratePositions ) X( relaxImpulses ) X( restitution ) X( storeImpulses ) X( splitIslands ) \
			X( transforms ) X( refit ) X( bullets ) X( sleepIslands )

// One crowd in its own world, and what its run measured.
typedef struct Crowd
{
	b2WorldId world;
	b2BodyId* walkers;
	int reorder;
	// The measured steps' own time (a reorder inside the step included), and the same plus the reorder called from
	// outside before it.
	double* times;
	double* costs;
	double reorderSum;
	double measuredReorderSum;
	double measuredReorderMax;
	// Every measured reorder's time (from outside or inside the step), and the measured steps that start a reorder.
	double measuredReorderAll;
	int measuredCycles;
	int reorderCount;
	// The last step's time and its reorder's (0 without one), for the per-step lines.
	double lastMs;
	double lastReorderMs;
#define B2_HARNESS_DECLARE( name ) double stage_##name;
	B2_HARNESS_STAGES( B2_HARNESS_DECLARE )
#if defined( CROWD_WEED )
	// Weed mode: the glue's world, each walker's slot, the measured steps' sums (b2World_Step's own time, the paint, the
	// export, the moved bodies), the bodies that fell asleep over the run, and the chained hash of every step's exports.
	uint32_t worldPacked;
	int* slots;
	double b2StepSum;
	double paintSum;
	double exportSum;
	double movedSum;
	int fellAsleep;
	uint64_t weedHash;
#endif
} Crowd;

typedef struct Spawn
{
	int bodyCount;
	int buildingCount;
	float side;
	float radius;
	int workers;
	int order;
	int churn;
	int idle;
	int fast;
	const float* x;
	const float* y;
	const int* createOrder;
	const int* wakeOrder;
} Spawn;

#if defined( CROWD_WEED )
// Weed mode: the k-th body made (buildings first, then the walkers in creation order) sits at this slot: 40 runs of
// slots with half a run of empty slots after each.
static int g_runLength = 1;

static int weed_slot( int k )
{
	return ( k / g_runLength ) * ( g_runLength + g_runLength / 2 ) + k % g_runLength;
}

// Every K-th walker is fast (K = bodyCount / fast), none without fast walkers.
static bool weed_is_fast( const Spawn* spawn, int i )
{
	return spawn->fast > 0 && i % ( spawn->bodyCount / spawn->fast > 0 ? spawn->bodyCount / spawn->fast : 1 ) == 0;
}

static uint64_t hash_words( uint64_t h, const void* data, int count )
{
	const uint32_t* w = (const uint32_t*)data;
	for ( int i = 0; i < count; ++i )
	{
		h ^= w[i];
		h *= 1099511628211ull;
	}
	return h;
}

static uint64_t hash_bytes( uint64_t h, const uint8_t* p, int count )
{
	for ( int i = 0; i < count; ++i )
	{
		h ^= p[i];
		h *= 1099511628211ull;
	}
	return h;
}

// After each step: the moved list in order with its fell-asleep flags, then every slot's sleeping flag and state
// channels, chained onto the run's hash.
static void weed_hash_step( Crowd* crowd )
{
	uint64_t h = crowd->weedHash;
	h = hash_words( h, g_body_moved, g_body_move_count );
	h = hash_bytes( h, g_body_fell_asleep, g_body_move_count );
	h = hash_bytes( h, g_sleeping_buffer, g_slot_high_water );
	for ( int channel = 0; channel < B2_STATE_EXPORT_CHANNELS; ++channel )
	{
		h = hash_words( h, g_state_buffer + (size_t)channel * (size_t)g_capacity, g_slot_high_water );
	}
	crowd->weedHash = h;
}

static void create_weed_crowd( Crowd* crowd, const Spawn* spawn )
{
	int total = spawn->buildingCount + spawn->bodyCount;
	g_runLength = ( total + 39 ) / 40;
	if ( g_runLength < 1 )
		g_runLength = 1;
	int capacity = weed_slot( total - 1 ) + 1 + g_runLength / 2;
	crowd->slots = (int*)malloc( sizeof( int ) * (size_t)spawn->bodyCount );
	crowd->worldPacked = create_world( 0.0f, 0.0f, 100.0f, 30.0f, 0.7f, 1000.0f, 50000.0f, spawn->workers );
	crowd->world = unpack_world_id( crowd->worldPacked );
	world_enable_sleeping( crowd->worldPacked, 1 );
	if ( crowd->reorder < 0 )
	{
		world_set_awake_reorder_interval( crowd->worldPacked, -crowd->reorder );
	}
	if ( bind_game_buffers( capacity, 0 ) == 0 )
	{
		fprintf( stderr, "bind_game_buffers(%d) failed\n", capacity );
		exit( 1 );
	}

	// Buildings: static boxes 40 to 160 px a side, the draws in the order the plain mode makes them.
	float side = spawn->side;
	int k = 0;
	for ( int i = 0; i < spawn->buildingCount; ++i, ++k )
	{
		float x = next_unit() * side;
		float y = next_unit() * side;
		float hx = 20.0f + 60.0f * next_unit();
		float hy = 20.0f + 60.0f * next_unit();
		create_body_box( crowd->worldPacked, b2_game_static, x, y, 0.0f, hx, hy, 0.0f, 0.0f, 1.0f, 0.6f, 0.0f, 0.0f,
						 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0, 0, 0u, 0xffffffffu, 0, 0, weed_slot( k ) );
	}

	for ( int c = 0; c < spawn->bodyCount; ++c, ++k )
	{
		int i = spawn->createOrder[c];
		bool fast = weed_is_fast( spawn, i );
		int slot = create_body_circle( crowd->worldPacked, b2_game_dynamic, spawn->x[i], spawn->y[i], 0.0f, spawn->radius,
									   0.0f, 0.0f, 1.0f, 0.6f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0, 0, 0u,
									   0xffffffffu, 0, fast ? 0 : 1, weed_slot( k ) );
		crowd->slots[i] = slot;
		crowd->walkers[i] = slot_body( slot );
		if ( fast && ( i / ( spawn->bodyCount / spawn->fast > 0 ? spawn->bodyCount / spawn->fast : 1 ) ) % 2 == 1 )
		{
			b2Body_SetBullet( crowd->walkers[i], true );
		}
	}

	if ( spawn->wakeOrder != NULL )
	{
		for ( int i = 0; i < spawn->bodyCount; ++i )
		{
			body_set_awake( crowd->slots[i], 0 );
		}
		for ( int c = 0; c < spawn->bodyCount; ++c )
		{
			body_set_awake( crowd->slots[spawn->wakeOrder[c]], 1 );
		}
	}
}
#endif

static void create_crowd( Crowd* crowd, const Spawn* spawn, int reorder, int measured )
{
	memset( crowd, 0, sizeof( Crowd ) );
	crowd->reorder = reorder;
	crowd->times = (double*)malloc( sizeof( double ) * (size_t)measured );
	crowd->costs = (double*)malloc( sizeof( double ) * (size_t)measured );
	crowd->walkers = (b2BodyId*)malloc( sizeof( b2BodyId ) * (size_t)spawn->bodyCount );
#if defined( CROWD_WEED )
	crowd->weedHash = 1469598103934665603ull;
	create_weed_crowd( crowd, spawn );
	return;
#endif

	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = (b2Vec2){ 0.0f, 0.0f };
	worldDef.contactHertz = 30.0f;
	worldDef.contactDampingRatio = 0.7f;
	worldDef.contactSpeed = 1000.0f;
	worldDef.maximumLinearSpeed = 50000.0f;
	worldDef.workerCount = spawn->workers;
	crowd->world = b2CreateWorld( &worldDef );
	b2World_EnableSleeping( crowd->world, true );
	if ( reorder < 0 )
	{
		b2World_SetAwakeReorderInterval( crowd->world, -reorder );
	}

	// Buildings: static boxes 40 to 160 px a side.
	float side = spawn->side;
	for ( int i = 0; i < spawn->buildingCount; ++i )
	{
		b2BodyDef def = b2DefaultBodyDef();
		def.type = b2_staticBody;
		def.position = (b2Pos){ next_unit() * side, next_unit() * side };
		b2BodyId body = b2CreateBody( crowd->world, &def );
		b2ShapeDef shapeDef = b2DefaultShapeDef();
		b2Polygon box = b2MakeBox( 20.0f + 60.0f * next_unit(), 20.0f + 60.0f * next_unit() );
		b2CreatePolygonShape( body, &shapeDef, &box );
	}

	for ( int k = 0; k < spawn->bodyCount; ++k )
	{
		int i = spawn->createOrder[k];
		b2BodyDef def = b2DefaultBodyDef();
		def.type = b2_dynamicBody;
		def.position = (b2Pos){ spawn->x[i], spawn->y[i] };
		def.motionLocks.angularZ = true; // walkers stay upright (fixedRotation in WeedJS)
		crowd->walkers[i] = b2CreateBody( crowd->world, &def );
		b2ShapeDef shapeDef = b2DefaultShapeDef();
		shapeDef.density = 1.0f;
		b2Circle circle = { { 0.0f, 0.0f }, spawn->radius };
		b2CreateCircleShape( crowd->walkers[i], &shapeDef, &circle );
	}

	// Order 2: every walker sleeps, then wakes in the shuffled order (a walker that wakes joins the end of the awake set).
	if ( spawn->wakeOrder != NULL )
	{
		for ( int i = 0; i < spawn->bodyCount; ++i )
		{
			b2Body_SetAwake( crowd->walkers[i], false );
		}
		for ( int k = 0; k < spawn->bodyCount; ++k )
		{
			b2Body_SetAwake( crowd->walkers[spawn->wakeOrder[k]], true );
		}
	}
}

static void step_crowd( Crowd* crowd, int step, int warmup, float dt )
{
	double outsideReorderMs = 0.0;
	if ( crowd->reorder > 0 && step % crowd->reorder == 0 )
	{
		double r0 = emscripten_get_now();
		b2World_ReorderAwakeBodies( crowd->world );
		double r1 = emscripten_get_now();
		outsideReorderMs = r1 - r0;
	}

#if defined( CROWD_WEED )
	double paint0 = g_weed_step_ms[0];
	double export0 = g_weed_step_ms[1];
	double t0 = emscripten_get_now();
	step_world( crowd->worldPacked, dt, 4 );
	double t1 = emscripten_get_now();
	b2Profile profile = b2World_GetProfile( crowd->world );
	int fellAsleep = 0;
	for ( int i = 0; i < g_body_move_count; ++i )
		fellAsleep += g_body_fell_asleep[i];
	crowd->fellAsleep += fellAsleep;
	if ( step >= warmup )
	{
		crowd->b2StepSum += profile.step;
		crowd->paintSum += g_weed_step_ms[0] - paint0;
		crowd->exportSum += g_weed_step_ms[1] - export0;
		crowd->movedSum += g_body_move_count;
	}
	weed_hash_step( crowd );
#else
	double t0 = emscripten_get_now();
	b2World_Step( crowd->world, dt, 4 );
	double t1 = emscripten_get_now();
	b2Profile profile = b2World_GetProfile( crowd->world );
#endif

	// The reorder's own time: timed here when called from outside, read from the profile when the step ran it.
	double reorderMs = crowd->reorder > 0 ? outsideReorderMs : profile.reorder;
	bool reordered = crowd->reorder > 0 ? step % crowd->reorder == 0 : profile.reorder > 0.0f;
	if ( reordered )
	{
		crowd->reorderSum += reorderMs;
		crowd->reorderCount += 1;
	}
	crowd->lastMs = t1 - t0;
	crowd->lastReorderMs = reordered ? reorderMs : 0.0;

	if ( step >= warmup )
	{
		crowd->times[step - warmup] = t1 - t0;
		crowd->costs[step - warmup] = t1 - t0 + outsideReorderMs;
		crowd->measuredReorderSum += outsideReorderMs;
		crowd->measuredReorderAll += reordered ? reorderMs : 0.0;
		crowd->measuredCycles += crowd->reorder != 0 && step % abs( crowd->reorder ) == 0 ? 1 : 0;
		if ( reordered && reorderMs > crowd->measuredReorderMax )
		{
			crowd->measuredReorderMax = reorderMs;
		}
#define B2_HARNESS_ADD( name ) crowd->stage_##name += profile.name;
		B2_HARNESS_STAGES( B2_HARNESS_ADD )
	}
}

// The crowd's numbers as JSON fields, without the braces.
static void print_crowd( Crowd* crowd, const Spawn* spawn, int stepCount, int warmup, int window )
{
	int bodyCount = spawn->bodyCount;
	int measured = stepCount - warmup;
	double* times = crowd->times;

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
	qsort( crowd->costs, (size_t)measured, sizeof( double ), compare_double );
	int p99Index = ( measured * 99 ) / 100;

	// E-322: the id distance of the walker pairs in contact (each pair once: from its lower id).
	int pairCount = 0, nearPairs = 0;
	int distanceCapacity = bodyCount * 4;
	int* distances = (int*)malloc( sizeof( int ) * (size_t)distanceCapacity );
	b2ContactData contactData[64];
	for ( int i = 0; i < bodyCount; ++i )
	{
		int self = crowd->walkers[i].index1;
		int n = b2Body_GetContactData( crowd->walkers[i], contactData, 64 );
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
		b2WorldTransform t = b2Body_GetTransform( crowd->walkers[i] );
		b2Vec2 v = b2Body_GetLinearVelocity( crowd->walkers[i] );
		hash = fnv1a( hash, &t, sizeof( t ) );
		hash = fnv1a( hash, &v, sizeof( v ) );
	}

	printf( "\"stages\":{" );
	{
		const char* separator = "";
#define B2_HARNESS_PRINT( name )                                                                                       \
	printf( "%s\"" #name "\":%.4f", separator, crowd->stage_##name / measured );                                        \
	separator = ",";
		B2_HARNESS_STAGES( B2_HARNESS_PRINT )
	}
	printf( "},\"windowMeans\":[" );
	for ( int w = 0; w < windowCount; ++w )
		printf( "%s%.4f", w > 0 ? "," : "", windowMeans[w] );
	printf( "],\"order\":%d,\"window\":%d,\"walkerPairs\":%d,\"nearPairShare\":%.4f,\"medianIdDistance\":%d,", spawn->order,
			window, pairCount, pairCount > 0 ? (double)nearPairs / pairCount : 0.0, medianDistance );
	printf( "\"churn\":%d,\"reorder\":%d,\"reorderCount\":%d,\"reorderMeanMs\":%.4f,\"reorderMaxMs\":%.4f,"
			"\"reorderPerCycleMs\":%.4f,\"meanWithReorderMs\":%.4f,\"p99WithReorderMs\":%.4f,\"maxWithReorderMs\":%.4f,",
			spawn->churn, crowd->reorder, crowd->reorderCount, crowd->reorderCount > 0 ? crowd->reorderSum / crowd->reorderCount : 0.0,
			crowd->measuredReorderMax, crowd->measuredCycles > 0 ? crowd->measuredReorderAll / crowd->measuredCycles : 0.0,
			( sum + crowd->measuredReorderSum ) / measured, crowd->costs[p99Index], crowd->costs[measured - 1] );

#if defined( CROWD_WEED )
	printf( "\"weed\":1,\"idle\":%d,\"fast\":%d,\"b2StepMs\":%.4f,\"wrapperMs\":%.4f,\"paintMs\":%.4f,\"exportMs\":%.4f,"
			"\"movedMean\":%.1f,\"fellAsleep\":%d,\"weedHash\":\"%016llx\",",
			spawn->idle, spawn->fast, crowd->b2StepSum / measured, ( sum - crowd->b2StepSum ) / measured,
			crowd->paintSum / measured, crowd->exportSum / measured, crowd->movedSum / measured, crowd->fellAsleep,
			(unsigned long long)crowd->weedHash );
#endif
	b2Counters c = b2World_GetCounters( crowd->world );
	printf( "\"bodies\":%d,\"buildings\":%d,\"steps\":%d,\"warmup\":%d,\"workers\":%d,"
			"\"meanMs\":%.4f,\"medianMs\":%.4f,\"p95Ms\":%.4f,\"p99Ms\":%.4f,\"maxMs\":%.4f,"
			"\"contacts\":%d,\"awakeContacts\":%d,\"recycledContacts\":%d,\"islands\":%d,"
			"\"poseHash\":\"%016llx\"",
			bodyCount, spawn->buildingCount, stepCount, warmup, spawn->workers, sum / measured, times[measured / 2],
			times[( measured * 95 ) / 100], times[p99Index], times[measured - 1], c.contactCount, c.awakeContactCount,
			c.recycledContactCount, c.islandCount, (unsigned long long)hash );

	free( windowMeans );
}

static void destroy_crowd( Crowd* crowd )
{
	b2DestroyWorld( crowd->world );
#if defined( CROWD_WEED )
	free( crowd->slots );
#endif
	free( crowd->walkers );
	free( crowd->times );
	free( crowd->costs );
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
	int reorder = argc > 8 ? atoi( argv[8] ) : 0;
	int pairReorder = argc > 9 ? atoi( argv[9] ) : 0;
	int churn = argc > 10 ? atoi( argv[10] ) : 0;
	int perStep = argc > 11 ? atoi( argv[11] ) : 0;
	int idle = argc > 12 ? atoi( argv[12] ) : 0;
	int fast = argc > 13 ? atoi( argv[13] ) : 0;
#if defined( CROWD_WEED )
	if ( pairReorder != 0 )
	{
		fprintf( stderr, "weed mode steps one world (the glue's tables are global): no pairReorder\n" );
		return 1;
	}
#else
	if ( idle != 0 || fast != 0 )
	{
		fprintf( stderr, "idle and fast are weed mode options\n" );
		return 1;
	}
#endif
	if ( warmup >= stepCount )
		warmup = stepCount / 2;
	if ( window < 1 )
		window = 1;

	const float spacing = 40.0f; // field area per walker: (40 px)^2
	Spawn spawn = { 0 };
	spawn.bodyCount = bodyCount;
	spawn.buildingCount = bodyCount / 100;
	spawn.side = sqrtf( (float)bodyCount ) * spacing;
	spawn.radius = 8.0f;
	spawn.workers = workers;
	spawn.order = order;
	spawn.churn = churn;
	spawn.idle = idle;
	spawn.fast = fast;

	b2SetLengthUnitsPerMeter( 100.0f );

	// The buildings take their draws first, in each world: the second world replays the same draws.
	uint32_t buildingRng = g_rng;
	for ( int i = 0; i < spawn.buildingCount * 4; ++i )
		(void)next_unit();

	float* heading = (float*)malloc( sizeof( float ) * (size_t)bodyCount );
	float* speed = (float*)malloc( sizeof( float ) * (size_t)bodyCount );
	float* spawnX = (float*)malloc( sizeof( float ) * (size_t)bodyCount );
	float* spawnY = (float*)malloc( sizeof( float ) * (size_t)bodyCount );
	int* createOrder = (int*)malloc( sizeof( int ) * (size_t)bodyCount );
	int* wakeOrder = NULL;
	// The same draws in the same sequence as the harness made them while it created each walker.
	for ( int i = 0; i < bodyCount; ++i )
	{
		spawnX[i] = next_unit() * spawn.side;
		spawnY[i] = next_unit() * spawn.side;
		heading[i] = next_unit() * 6.2831853f;
		speed[i] = 30.0f + 30.0f * next_unit();
		createOrder[i] = i;
	}
	if ( order == 1 )
	{
		g_mortonKeys = (uint32_t*)malloc( sizeof( uint32_t ) * (size_t)bodyCount );
		for ( int i = 0; i < bodyCount; ++i )
		{
			uint32_t qx = (uint32_t)( spawnX[i] / spawn.side * 65535.0f );
			uint32_t qy = (uint32_t)( spawnY[i] / spawn.side * 65535.0f );
			g_mortonKeys[i] = morton_spread( qx ) | ( morton_spread( qy ) << 1 );
		}
		qsort( createOrder, (size_t)bodyCount, sizeof( int ), compare_morton );
		free( g_mortonKeys );
		g_mortonKeys = NULL;
	}
	else if ( order == 2 )
	{
		// The shuffle has its own random sequence, so the walkers get the inputs of order 0.
		wakeOrder = (int*)malloc( sizeof( int ) * (size_t)bodyCount );
		uint32_t shuffleRng = 0x2545F491u;
		for ( int i = 0; i < bodyCount; ++i )
			wakeOrder[i] = i;
		for ( int i = bodyCount - 1; i > 0; --i )
		{
			shuffleRng ^= shuffleRng << 13;
			shuffleRng ^= shuffleRng >> 17;
			shuffleRng ^= shuffleRng << 5;
			int j = (int)( shuffleRng % (uint32_t)( i + 1 ) );
			int swap = wakeOrder[i];
			wakeOrder[i] = wakeOrder[j];
			wakeOrder[j] = swap;
		}
	}
	spawn.x = spawnX;
	spawn.y = spawnY;
	spawn.createOrder = createOrder;
	spawn.wakeOrder = wakeOrder;

	int measured = stepCount - warmup;
	uint32_t walkerRng = g_rng;
	Crowd crowds[2];
	int crowdCount = pairReorder != 0 ? 2 : 1;
	for ( int k = 0; k < crowdCount; ++k )
	{
		g_rng = buildingRng;
		create_crowd( crowds + k, &spawn, k == 0 ? reorder : pairReorder, measured );
	}
	g_rng = walkerRng;

	const float dt = 1.0f / 60.0f;
	uint32_t churnRng = 0x68E31DA4u;
	for ( int step = 0; step < stepCount; ++step )
	{
		for ( int c = 0; c < churn; ++c )
		{
			churnRng ^= churnRng << 13;
			churnRng ^= churnRng >> 17;
			churnRng ^= churnRng << 5;
			int i = (int)( churnRng % (uint32_t)bodyCount );
#if defined( CROWD_WEED )
			body_set_awake( crowds[0].slots[i], 0 );
			body_set_awake( crowds[0].slots[i], 1 );
#else
			for ( int k = 0; k < crowdCount; ++k )
			{
				b2Body_SetAwake( crowds[k].walkers[i], false );
				b2Body_SetAwake( crowds[k].walkers[i], true );
			}
#endif
		}

		for ( int i = 0; i < bodyCount; ++i )
		{
			heading[i] += ( next_unit() - 0.5f ) * 0.2f;
			float h = heading[i];
			b2Vec2 v = { speed[i] * cosf( h ), speed[i] * sinf( h ) };
#if defined( CROWD_WEED )
			// Weed mode: the glue's commands. Fast walkers at 3000 px/s, spinning, back at their spawn place every 60
			// steps; idle ones stand still in turns of 240 steps (stopped once, then left to fall asleep).
			int slot = crowds[0].slots[i];
			if ( weed_is_fast( &spawn, i ) )
			{
				if ( step % 60 == 0 )
				{
					float turn = 0.37f * (float)( i + step );
					body_set_transform( slot, spawnX[i], spawnY[i], cosf( turn ), sinf( turn ) );
					body_set_angular_velocity( slot, 4.0f );
				}
				body_set_linear_velocity( slot, 3000.0f * cosf( h ), 3000.0f * sinf( h ) );
				continue;
			}
			if ( i % 100 < idle )
			{
				int turnNow = ( ( step + i * 37 ) / 240 ) & 1;
				int turnBefore = step > 0 ? ( ( step - 1 + i * 37 ) / 240 ) & 1 : 0;
				if ( turnNow == 1 )
				{
					if ( turnBefore == 0 )
						body_set_linear_velocity( slot, 0.0f, 0.0f );
					continue;
				}
			}
			body_set_linear_velocity( slot, v.x, v.y );
#else
			for ( int k = 0; k < crowdCount; ++k )
				b2Body_SetLinearVelocity( crowds[k].walkers[i], v );
#endif
		}

		for ( int k = 0; k < crowdCount; ++k )
			step_crowd( crowds + ( ( step & 1 ) == 0 ? k : crowdCount - 1 - k ), step, warmup, dt );

		if ( perStep != 0 && step >= warmup )
		{
			fprintf( stderr, "step %4d", step );
			for ( int k = 0; k < crowdCount; ++k )
			{
				fprintf( stderr, "  %s %7.3f ms", k == 0 ? "A" : "B", crowds[k].lastMs );
				if ( crowds[k].lastReorderMs > 0.0 )
					fprintf( stderr, " (reorder %.3f)", crowds[k].lastReorderMs );
			}
			fprintf( stderr, "\n" );
		}
	}

	printf( "{" );
	print_crowd( crowds + 0, &spawn, stepCount, warmup, window );
	if ( crowdCount == 2 )
	{
		printf( ",\"pair\":{" );
		print_crowd( crowds + 1, &spawn, stepCount, warmup, window );
		printf( "}" );
	}
	// WeedJS N-313: the heap's break (what WeedJS reads as Box2D's memory), and malloc's bytes in use and its footprint, at
	// the end of the run.
	struct mallinfo mi = mallinfo();
	printf( ",\"heapTopBytes\":%lu,\"mallocInUseBytes\":%d,\"mallocFootprintBytes\":%d,\"mallocMaxFootprintBytes\":%d",
			(unsigned long)(uintptr_t)sbrk( 0 ), mi.uordblks, mi.arena, mi.usmblks );
	printf( "}\n" );

	for ( int k = 0; k < crowdCount; ++k )
		destroy_crowd( crowds + k );
	free( heading );
	free( speed );
	free( spawnX );
	free( spawnY );
	free( createOrder );
	free( wakeOrder );
	return 0;
}
