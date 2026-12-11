// box2d/src/wasm_wrapper.c — physics glue in physics_post.js (post-js)
#include "box2d/box2d.h"
#include "body.h"
#include "joint.h"
#include "pose_publish.h"
#include "shape.h"
#include "state_export.h"
#include "liquidfun/lf_particle_system.h"

#include <emscripten.h>
#include <malloc.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

// SIMD or no SIMD (NO_SIMD_BUILD.md): LF_WASM_SSE2 code has a plain loop after it that does the
// same work, which is all the no-SIMD build (BOX2D_DISABLE_SIMD, no -msse2) runs.
#if defined( __SSE2__ ) && !defined( BOX2D_DISABLE_SIMD )
#include <emmintrin.h>
#define LF_WASM_SSE2 1
#endif

/* WeedJS N-253: the most body slots bind_game_buffers takes, the engine's entity ceiling at 32-bit ids (2^20 - 1,
   WeedJS DX-ENT1M). A slot is an entity index (the pose, sleeping, meta and moved buffers are indexed by entity), and
   every per-slot table is malloc'd at bind_game_buffers for the scene's count, so a scene pays for its own entities. */
#define MAX_BODIES 1048575
#define MAX_PARTICLES 65535
/* WeedJS N-310: the most joint handles bind_game_buffers takes. The table is malloc'd there for the scene's
   physics.maxJoints (a handle per live joint), so joints past the old fixed 4 096 work. */
#define MAX_JOINTS 1048575
#define META_FLOATS 4
#define JOINT_FLOATS 8
#define MAX_QUERY_SLOTS 512
#define MAX_RAY_HITS 64
#define QUERY_HIT_FLOATS 8
/* WeedJS N-474: the contact, sensor and hit event buffers start with room for this many events of a kind and grow to a
   step's count (grow_event_buffers), so no event is dropped while Box2D's memory has room. They were fixed at these, and a
   step that began or ended more contacts or sensor overlaps of a kind dropped the rest (and hits past 128, uncounted). */
#define START_CONTACT_EVENTS 10000
#define START_SENSOR_EVENTS 10000
#define START_CONTACT_HIT_EVENTS 128
/* WeedJS N-476: the joint event buffer likewise starts with room for 256 events and grows to a step's count. It was
   fixed at 256, and a step in which more joints passed their force or torque threshold dropped the rest, uncounted:
   those joints did not break that step. */
#define START_JOINT_EVENTS 256
#define MAX_MOVER_PLANES 32
#define MOVER_PLANE_FLOATS 8
#define EVENT_HEADER_INTS 13
#define CONTACT_PAIR_INTS 2

enum b2GameBodyType
{
	b2_game_static = 0,
	b2_game_dynamic = 1,
	b2_game_kinematic = 2,
};

enum b2GameShapeType
{
	b2_game_shape_box = 0,
	b2_game_shape_circle = 1,
	b2_game_shape_polygon = 2,
	b2_game_shape_chain = 3,
	/* Sentinel for bodies created without a shape (RigidBody-only). Stored as uint8_t. */
	b2_game_shape_none = 255,
};

enum b2GameMetaFlags
{
	b2_game_meta_static = 1,
	b2_game_meta_disabled = 2,
};

enum b2GameJointFlags
{
	b2_game_joint_active = 1,
	b2_game_joint_disabled = 2,
};

typedef struct BodySlot
{
	b2BodyId id;
	b2ChainId chainId;
	uint8_t active;
	uint8_t shapeType;
	uint8_t bodyType;
	/* 1 while the slot is in g_free_stack (the struct's padding byte: BodySlot stays 20 bytes). */
	uint8_t freeListed;
} BodySlot;

typedef struct JointSlot
{
	b2JointId id;
	uint8_t active;
} JointSlot;

static uint32_t pack_world_id( b2WorldId id )
{
	uint32_t packed;
	memcpy( &packed, &id, sizeof( id ) );
	return packed;
}

static b2WorldId unpack_world_id( uint32_t packed )
{
	b2WorldId id;
	memcpy( &id, &packed, sizeof( id ) );
	return id;
}

static float* g_state_buffer = NULL;
static uint8_t* g_sleeping_buffer = NULL;
static float* g_meta_buffer = NULL;
static float* g_joint_buffer = NULL;
static int32_t* g_query_slots = NULL;
static float* g_query_hits = NULL;
static int32_t* g_event_header = NULL;
static int32_t* g_contact_begin = NULL;
static int32_t* g_contact_end = NULL;
static float* g_contact_hit = NULL;
static int32_t* g_sensor_begin = NULL;
static int32_t* g_sensor_end = NULL;
static int32_t* g_joint_events = NULL;
/* WeedJS N-474: how many events each buffer holds (contact begin and end share one; so do sensor begin and end), and the
   generation of the buffers' places, which the event header carries: WeedJS rebinds its views when it changes. */
static int g_contact_event_capacity = 0;
static int g_sensor_event_capacity = 0;
static int g_contact_hit_capacity = 0;
/* WeedJS N-476: how many events the joint event buffer holds; a growth bumps the same generation. */
static int g_joint_event_capacity = 0;
static int32_t g_event_buffer_generation = 0;
static float* g_mover_planes = NULL;
static int32_t* g_body_moved = NULL;
static uint8_t* g_body_fell_asleep = NULL;
static int g_body_move_count = 0;
/* WeedJS E-327: the rotation stamps (a word per block of 1 << B2_WEED_ROTATION_BLOCK_SHIFT slots), their epoch word on its
   own line after them, malloc'd at bind_game_buffers (state_export.h). */
static int32_t* g_rotation_stamps = NULL;
static int32_t* g_rotation_epoch = NULL;
static int g_rotation_stamp_count = 0;
static float g_profile[5];
static int32_t g_counters[7];
/* g_capacity of each, malloc'd at bind_game_buffers (N-253). */
static BodySlot* g_slots = NULL;
static int* g_free_stack = NULL;
static int g_free_top = 0;
static int g_capacity = 0;
static int g_slot_high_water = 0;
static int g_next_slot = 0;
static int g_joint_high_water = 0;
static int g_next_joint = 0;
/* g_joint_capacity of each, malloc'd at bind_game_buffers for the scene's maxJoints (N-310). */
static JointSlot* g_joints = NULL;
static int* g_joint_free_stack = NULL;
static int g_joint_capacity = 0;
static int g_joint_free_top = 0;
static int g_query_ray_count = 0;
static int g_mover_plane_count = 0;

static lfParticleSystem* g_particles = NULL;
static int32_t g_particle_count_value = 0;
static int g_particle_capacity = 0;
static int g_particle_sub_steps = 2;
static float g_liquidfun_step_ms = 0.0f;

enum EventHeaderIndex
{
	b2_event_overlap_count = 0,
	b2_event_ray_hit_count = 1,
	b2_event_contact_begin_count = 2,
	b2_event_contact_end_count = 3,
	b2_event_contact_hit_count = 4,
	b2_event_sensor_begin_count = 5,
	b2_event_sensor_end_count = 6,
	b2_event_mover_plane_count = 7,
	b2_event_contact_dropped_count = 8,
	b2_event_sensor_dropped_count = 9,
	b2_event_joint_event_count = 10,
	/* WeedJS N-474: g_event_buffer_generation, kept across steps (clear_event_counts writes it back). */
	b2_event_buffer_generation = 11,
	/* WeedJS N-476: the step's joint events the joint event buffer had no room for. */
	b2_event_joint_dropped_count = 12,
};

static uint64_t normalize_mask_bits( uint32_t maskBits )
{
	return maskBits == 0 ? B2_DEFAULT_MASK_BITS : (uint64_t)maskBits;
}

/* A body's mask as WeedJS gives it: 0 collides with nothing, as in Box2D (N-97: it used to read as the default
   mask, every layer). Collider.collisionMask starts at 0xFFFFFFFF, so a 0 is a game's choice. Queries keep
   normalize_mask_bits, where 0 asks for the default. */
static uint64_t body_mask_bits( uint32_t maskBits )
{
	return (uint64_t)maskBits;
}

static uint64_t normalize_category_bits( uint32_t categoryBits )
{
	return categoryBits == 0 ? (uint64_t)B2_DEFAULT_CATEGORY_BITS : (uint64_t)categoryBits;
}

static b2QueryFilter make_query_filter( uint32_t categoryBits, uint32_t maskBits )
{
	b2QueryFilter filter;
	filter.categoryBits = normalize_category_bits( categoryBits );
	filter.maskBits = normalize_mask_bits( maskBits );
	return filter;
}

static int slot_from_body( b2BodyId bodyId )
{
	if ( !b2Body_IsValid( bodyId ) )
	{
		return -1;
	}

	intptr_t slot = (intptr_t)b2Body_GetUserData( bodyId );
	if ( slot < 0 || slot >= g_capacity )
	{
		return -1;
	}

	return (int)slot;
}

static inline int slot_from_shape( b2ShapeId shapeId )
{
	if ( !b2Shape_IsValid( shapeId ) )
	{
		return -1;
	}

	b2BodyId bodyId = b2Shape_GetBody( shapeId );
	intptr_t slot = (intptr_t)b2Body_GetUserData( bodyId );
	if ( slot < 0 || slot >= g_capacity )
	{
		return -1;
	}

	return (int)slot;
}

static b2BodyId slot_body( int slot );

static void destroy_slot_chain( int slot )
{
	if ( slot < 0 || slot >= g_capacity )
	{
		return;
	}
	if ( B2_IS_NON_NULL( g_slots[slot].chainId ) && b2Chain_IsValid( g_slots[slot].chainId ) )
	{
		b2DestroyChain( g_slots[slot].chainId );
	}
	else if ( g_slots[slot].active )
	{
		b2BodyId bodyId = g_slots[slot].id;
		if ( b2Body_IsValid( bodyId ) )
		{
			b2World* world = b2GetWorld( bodyId.world0 );
			if ( world != NULL )
			{
				b2Body* body = b2GetBodyFullId( world, bodyId );
				while ( body->headChainId != B2_NULL_INDEX )
				{
					b2ChainShape* chain = b2Array_Get( world->chainShapes, body->headChainId );
					b2ChainId cid = { chain->id + 1, bodyId.world0, chain->generation };
					b2DestroyChain( cid );
				}
			}
		}
	}
	g_slots[slot].chainId = (b2ChainId){ 0 };
}

static void destroy_loose_shapes( int slot )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !b2Body_IsValid( bodyId ) )
	{
		return;
	}

	/* 32 ids per read. A second full buffer is not "nothing left": GetShapes
	 * returns the same 32 whenever 32 or more remain, so count==lastCount
	 * stopped after the first batch once the body had 64 or more shapes.
	 * Stop when the body's shape count does not fall (destroy no-op: locked
	 * world, or a chain segment). ponytail: 128 passes × 32 = 4096 shapes;
	 * a larger island needs a bigger stack buffer. */
	for ( int iter = 0; iter < 128; ++iter )
	{
		int before = b2Body_GetShapeCount( bodyId );
		if ( before <= 0 )
		{
			break;
		}

		b2ShapeId shapes[32];
		int count = b2Body_GetShapes( bodyId, shapes, 32 );
		if ( count <= 0 )
		{
			break;
		}

		for ( int i = 0; i < count; ++i )
		{
			b2DestroyShape( shapes[i], false );
		}

		if ( b2Body_GetShapeCount( bodyId ) >= before )
		{
			break;
		}
	}
}

static b2ShapeId first_shape( b2BodyId bodyId )
{
	b2ShapeId shapes[1];
	int count = b2Body_GetShapes( bodyId, shapes, 1 );
	if ( count <= 0 )
	{
		return b2_nullShapeId;
	}
	return shapes[0];
}

static void for_each_shape( b2BodyId bodyId, void ( *fn )( b2ShapeId, void* ), void* ctx )
{
	if ( !b2Body_IsValid( bodyId ) )
	{
		return;
	}

	b2World* world = b2GetWorld( bodyId.world0 );
	if ( world == NULL )
	{
		return;
	}

	b2Body* body = b2GetBodyFullId( world, bodyId );
	int shapeIndex = body->headShapeId;
	while ( shapeIndex != B2_NULL_INDEX )
	{
		b2ShapeId batch[32];
		int n = 0;
		while ( shapeIndex != B2_NULL_INDEX && n < 32 )
		{
			b2Shape* shape = b2Array_Get( world->shapes, shapeIndex );
			batch[n++] = (b2ShapeId){ shape->id + 1, bodyId.world0, shape->generation };
			shapeIndex = shape->nextShapeId;
		}
		for ( int i = 0; i < n; ++i )
		{
			fn( batch[i], ctx );
		}
	}
}

static void apply_filter_cb( b2ShapeId shapeId, void* ctx )
{
	b2Filter filter = b2Shape_GetFilter( shapeId );
	const b2Filter* src = (const b2Filter*)ctx;
	filter.categoryBits = src->categoryBits;
	filter.maskBits = src->maskBits;
	filter.groupIndex = src->groupIndex;
	b2Shape_SetFilter( shapeId, filter );
}

static void apply_friction_cb( b2ShapeId shapeId, void* ctx )
{
	b2Shape_SetFriction( shapeId, *(float*)ctx );
}

static void apply_restitution_cb( b2ShapeId shapeId, void* ctx )
{
	b2Shape_SetRestitution( shapeId, *(float*)ctx );
}

static void apply_density_cb( b2ShapeId shapeId, void* ctx )
{
	b2Shape_SetDensity( shapeId, *(float*)ctx, false );
}

static void enable_contact_events_cb( b2ShapeId shapeId, void* ctx )
{
	(void)ctx;
	b2Shape_EnableContactEvents( shapeId, true );
	b2Shape_EnableHitEvents( shapeId, true );
}

static void write_event_header_count( int index, int value )
{
	if ( g_event_header != NULL && index >= 0 && index < EVENT_HEADER_INTS )
	{
		g_event_header[index] = value;
	}
}

static void clear_event_counts( void )
{
	if ( g_event_header == NULL )
	{
		return;
	}

	memset( g_event_header, 0, EVENT_HEADER_INTS * sizeof( int32_t ) );
	g_event_header[b2_event_buffer_generation] = g_event_buffer_generation;
}

/* WeedJS N-474: the bytes malloc can still hand out: the memory past the heap's break (the memory never grows: WeedJS
   imports it with its initial size as its maximum) and the free chunks below it. mallinfo walks the heap: only for a
   growth, which a scene does a few times. */
static size_t heap_room_bytes( void )
{
	size_t limit = (size_t)__builtin_wasm_memory_size( 0 ) * 65536u;
	size_t top = (size_t)sbrk( 0 );
	struct mallinfo info = mallinfo();
	return ( limit > top ? limit - top : 0 ) + (size_t)info.fordblks;
}

/* WeedJS N-474: room for count events in a pair of event buffers (begin and end, entryBytes each), *capacity events
   each; the step's events are written whole after this, so nothing is copied over. Grows to half again the count, so
   a crowd that keeps growing reallocates a few times, not every step. It grows only while the heap keeps as much again
   free for Box2D (a failed malloc aborts this build, ABORTING_MALLOC); otherwise it keeps the old pair and returns
   false: the caller drops what does not fit, as before, and counts it. A moved pair bumps the generation in the event
   header, where WeedJS reads it. second may be NULL for a single buffer. */
static bool grow_event_buffers( void** first, void** second, int* capacity, int count, size_t entryBytes )
{
	if ( count <= *capacity )
	{
		return true;
	}

	int grownCapacity = count + count / 2;
	size_t grownBytes = (size_t)grownCapacity * entryBytes * ( second != NULL ? 2u : 1u );
	if ( heap_room_bytes() < 2u * grownBytes )
	{
		return false;
	}

	void* grownFirst = malloc( (size_t)grownCapacity * entryBytes );
	void* grownSecond = second != NULL ? malloc( (size_t)grownCapacity * entryBytes ) : NULL;
	if ( grownFirst == NULL || ( second != NULL && grownSecond == NULL ) )
	{
		free( grownFirst );
		free( grownSecond );
		return false;
	}

	free( *first );
	*first = grownFirst;
	if ( second != NULL )
	{
		free( *second );
		*second = grownSecond;
	}
	*capacity = grownCapacity;
	g_event_buffer_generation += 1;
	write_event_header_count( b2_event_buffer_generation, g_event_buffer_generation );
	return true;
}

typedef struct OverlapCollectCtx
{
	int32_t* out;
	int capacity;
	int count;
	uint32_t epoch;
} OverlapCollectCtx;

/* Per body slot: the overlap query that last listed it (Weed review N-22). A
 * compound body has one shape per fixture and the tree reports each, so a
 * three-shape body came back three times and filled the buffer with copies. */
static uint32_t* g_overlap_stamp = NULL;
static int g_overlap_stamp_cap = 0;
static uint32_t g_overlap_epoch = 0;

/* A fresh stamp for one query; 0 (no dedupe) if the stamp array cannot grow. */
static uint32_t overlap_begin( void )
{
	if ( g_overlap_stamp_cap < g_capacity )
	{
		uint32_t* grown = (uint32_t*)calloc( (size_t)g_capacity, sizeof( uint32_t ) );
		if ( grown == NULL )
		{
			return 0;
		}
		free( g_overlap_stamp );
		g_overlap_stamp = grown;
		g_overlap_stamp_cap = g_capacity;
		g_overlap_epoch = 0;
	}
	if ( ++g_overlap_epoch == 0 )
	{
		memset( g_overlap_stamp, 0, (size_t)g_overlap_stamp_cap * sizeof( uint32_t ) );
		g_overlap_epoch = 1;
	}
	return g_overlap_epoch;
}

static bool overlap_collect_callback( b2ShapeId shapeId, void* context )
{
	OverlapCollectCtx* ctx = (OverlapCollectCtx*)context;
	if ( ctx == NULL || ctx->out == NULL || ctx->count >= ctx->capacity )
	{
		return false;
	}

	int slot = slot_from_shape( shapeId );
	if ( slot < 0 )
	{
		return true;
	}
	if ( ctx->epoch != 0 && slot < g_overlap_stamp_cap )
	{
		if ( g_overlap_stamp[slot] == ctx->epoch )
		{
			return true;
		}
		g_overlap_stamp[slot] = ctx->epoch;
	}

	ctx->out[ctx->count++] = slot;
	/* Full: stop walking the tree. A count equal to capacity reads "that many or more". */
	return ctx->count < ctx->capacity;
}

static float ray_collect_callback( b2ShapeId shapeId, b2Pos point, b2Vec2 normal, float fraction, void* context )
{
	(void)context;
	if ( g_query_hits == NULL || g_query_ray_count >= MAX_RAY_HITS )
	{
		return 1.0f;
	}

	float* hit = g_query_hits + g_query_ray_count * QUERY_HIT_FLOATS;
	hit[0] = (float)slot_from_shape( shapeId );
	hit[1] = fraction;
	hit[2] = (float)point.x;
	hit[3] = (float)point.y;
	hit[4] = normal.x;
	hit[5] = normal.y;
	hit[6] = 0.0f;
	hit[7] = 0.0f;
	g_query_ray_count++;
	return 1.0f;
}

static bool mover_plane_callback( b2ShapeId shapeId, const b2PlaneResult* plane, void* context )
{
	(void)shapeId;
	(void)context;
	if ( g_mover_planes == NULL || g_mover_plane_count >= MAX_MOVER_PLANES || plane == NULL || !plane->hit )
	{
		return true;
	}

	float* row = g_mover_planes + g_mover_plane_count * MOVER_PLANE_FLOATS;
	row[0] = plane->plane.normal.x;
	row[1] = plane->plane.normal.y;
	row[2] = plane->plane.offset;
	row[3] = plane->point.x;
	row[4] = plane->point.y;
	row[5] = 1.0f;
	row[6] = 0.0f;
	row[7] = 0.0f;
	g_mover_plane_count++;
	return true;
}

static void export_contact_events( b2WorldId worldId )
{
	if ( g_contact_begin == NULL || g_contact_end == NULL || g_contact_hit == NULL )
	{
		return;
	}

	b2ContactEvents events = b2World_GetContactEvents( worldId );
	int beginCount = 0;
	int endCount = 0;
	int hitCount = 0;
	int droppedCount = 0;

	// WeedJS N-474: room for every event of the step (a failed growth keeps the room there is and counts the rest).
	int pairCount = events.beginCount > events.endCount ? events.beginCount : events.endCount;
	grow_event_buffers( (void**)&g_contact_begin, (void**)&g_contact_end, &g_contact_event_capacity, pairCount,
						CONTACT_PAIR_INTS * sizeof( int32_t ) );
	grow_event_buffers( (void**)&g_contact_hit, NULL, &g_contact_hit_capacity, events.hitCount,
						QUERY_HIT_FLOATS * sizeof( float ) );

	for ( int i = 0; i < events.beginCount; ++i )
	{
		int slotA = slot_from_shape( events.beginEvents[i].shapeIdA );
		int slotB = slot_from_shape( events.beginEvents[i].shapeIdB );
		if ( slotA < 0 || slotB < 0 )
		{
			continue;
		}
		if ( beginCount >= g_contact_event_capacity )
		{
			droppedCount++;
			continue;
		}
		g_contact_begin[beginCount * CONTACT_PAIR_INTS] = slotA;
		g_contact_begin[beginCount * CONTACT_PAIR_INTS + 1] = slotB;
		beginCount++;
	}

	for ( int i = 0; i < events.endCount; ++i )
	{
		int slotA = slot_from_shape( events.endEvents[i].shapeIdA );
		int slotB = slot_from_shape( events.endEvents[i].shapeIdB );
		if ( slotA < 0 || slotB < 0 )
		{
			continue;
		}
		if ( endCount >= g_contact_event_capacity )
		{
			droppedCount++;
			continue;
		}
		g_contact_end[endCount * CONTACT_PAIR_INTS] = slotA;
		g_contact_end[endCount * CONTACT_PAIR_INTS + 1] = slotB;
		endCount++;
	}

	for ( int i = 0; i < events.hitCount; ++i )
	{
		int slotA = slot_from_shape( events.hitEvents[i].shapeIdA );
		int slotB = slot_from_shape( events.hitEvents[i].shapeIdB );
		if ( slotA < 0 || slotB < 0 )
		{
			continue;
		}
		if ( hitCount >= g_contact_hit_capacity )
		{
			droppedCount++;
			continue;
		}
		float* row = g_contact_hit + hitCount * QUERY_HIT_FLOATS;
		row[0] = (float)slotA;
		row[1] = (float)slotB;
		row[2] = (float)events.hitEvents[i].point.x;
		row[3] = (float)events.hitEvents[i].point.y;
		row[4] = events.hitEvents[i].normal.x;
		row[5] = events.hitEvents[i].normal.y;
		row[6] = events.hitEvents[i].approachSpeed;
		row[7] = 0.0f;
		hitCount++;
	}

	write_event_header_count( b2_event_contact_begin_count, beginCount );
	write_event_header_count( b2_event_contact_end_count, endCount );
	write_event_header_count( b2_event_contact_hit_count, hitCount );
	write_event_header_count( b2_event_contact_dropped_count, droppedCount );
}

static void export_sensor_events( b2WorldId worldId )
{
	if ( g_sensor_begin == NULL || g_sensor_end == NULL )
	{
		return;
	}

	b2SensorEvents events = b2World_GetSensorEvents( worldId );
	int beginCount = 0;
	int endCount = 0;
	int droppedCount = 0;

	// WeedJS N-474: room for every event of the step (a failed growth keeps the room there is and counts the rest).
	int pairCount = events.beginCount > events.endCount ? events.beginCount : events.endCount;
	grow_event_buffers( (void**)&g_sensor_begin, (void**)&g_sensor_end, &g_sensor_event_capacity, pairCount,
						CONTACT_PAIR_INTS * sizeof( int32_t ) );

	for ( int i = 0; i < events.beginCount; ++i )
	{
		int sensorSlot = slot_from_shape( events.beginEvents[i].sensorShapeId );
		int visitorSlot = slot_from_shape( events.beginEvents[i].visitorShapeId );
		if ( sensorSlot < 0 || visitorSlot < 0 )
		{
			continue;
		}
		if ( beginCount >= g_sensor_event_capacity )
		{
			droppedCount++;
			continue;
		}
		g_sensor_begin[beginCount * CONTACT_PAIR_INTS] = sensorSlot;
		g_sensor_begin[beginCount * CONTACT_PAIR_INTS + 1] = visitorSlot;
		beginCount++;
	}

	for ( int i = 0; i < events.endCount; ++i )
	{
		int sensorSlot = slot_from_shape( events.endEvents[i].sensorShapeId );
		int visitorSlot = slot_from_shape( events.endEvents[i].visitorShapeId );
		if ( sensorSlot < 0 || visitorSlot < 0 )
		{
			continue;
		}
		if ( endCount >= g_sensor_event_capacity )
		{
			droppedCount++;
			continue;
		}
		g_sensor_end[endCount * CONTACT_PAIR_INTS] = sensorSlot;
		g_sensor_end[endCount * CONTACT_PAIR_INTS + 1] = visitorSlot;
		endCount++;
	}

	write_event_header_count( b2_event_sensor_begin_count, beginCount );
	write_event_header_count( b2_event_sensor_end_count, endCount );
	write_event_header_count( b2_event_sensor_dropped_count, droppedCount );
}

/* userData on joints is Weed joint index (set via joint_configure). */
static void export_joint_events( b2WorldId worldId )
{
	if ( g_joint_events == NULL )
	{
		return;
	}

	b2JointEvents events = b2World_GetJointEvents( worldId );
	int count = 0;
	int droppedCount = 0;

	// WeedJS N-476: room for every joint event of the step (a failed growth keeps the room there is and counts the rest).
	grow_event_buffers( (void**)&g_joint_events, NULL, &g_joint_event_capacity, events.count, sizeof( int32_t ) );

	for ( int i = 0; i < events.count; ++i )
	{
		intptr_t weedIdx = (intptr_t)events.jointEvents[i].userData;
		if ( weedIdx < 0 )
		{
			continue;
		}
		if ( count >= g_joint_event_capacity )
		{
			droppedCount++;
			continue;
		}
		g_joint_events[count++] = (int32_t)weedIdx;
	}
	write_event_header_count( b2_event_joint_event_count, count );
	write_event_header_count( b2_event_joint_dropped_count, droppedCount );
}

/* WeedJS E-325: the moved list WeedJS rewrites the spatial grid from, compacted in awake order from the entries the
   step's finalize (and bullet stage) wrote at each awake body's sim index: its slot when its export found the pose
   changed, -1 when it did not (E-181: Box2D finalizes every awake body, moved or not), the slot with
   B2_WEED_MOVED_FELL_ASLEEP when the step put it to sleep. The finalize exports after continuous collision, so every
   pose and velocity in the channels is the step's last one (E-182's re-export after a time of impact is gone, and E-305's
   velocities were already the ones it exported). This pass reads a 4-byte entry per awake body in order, where it read
   each move event, the still flag at a random slot and, per moved body, its four pose channels the finalize had just
   written on other cores. A body that fell asleep is exported whole with its velocities after the step (b2Body_Get*:
   zero asleep, or what LiquidFun's coupling gave it) and flagged sleeping, as before. With LiquidFun in the world every
   other awake body's velocities are read again too, since the coupling changes them after the finalize. */
static void export_body_move_events( b2WorldId worldId )
{
	g_body_move_count = 0;
	if ( g_body_moved == NULL || g_body_fell_asleep == NULL || g_capacity <= 0 )
	{
		return;
	}

	b2BodyEvents events = b2World_GetBodyEvents( worldId );
	int movedCapacity = 0;
	const int32_t* moved = b2WeedMovedBodies( &movedCapacity );
	int awakeCount = events.moveCount < movedCapacity ? events.moveCount : movedCapacity;
	int count = 0;
	for ( int i = 0; i < awakeCount; ++i )
	{
		int32_t entry = moved[i];
		if ( entry < 0 )
		{
			continue;
		}
		if ( count >= g_capacity )
		{
			break;
		}
		if ( ( entry & B2_WEED_MOVED_FELL_ASLEEP ) == 0 )
		{
			g_body_moved[count] = entry;
			g_body_fell_asleep[count] = 0;
			count++;
			continue;
		}

		int slot = entry & ~B2_WEED_MOVED_FELL_ASLEEP;
		g_body_moved[count] = slot;
		g_body_fell_asleep[count] = 1;
		count++;
		b2BodyId bodyId = events.moveEvents[i].bodyId;
		b2ExportBodyState( slot, events.moveEvents[i].transform, b2Body_GetLinearVelocity( bodyId ),
						   b2Body_GetAngularVelocity( bodyId ) );
		b2ExportBodySleeping( slot, 1 );
	}
	g_body_move_count = count;

	if ( g_particles == NULL )
	{
		return;
	}
	for ( int i = 0; i < events.moveCount; ++i )
	{
		intptr_t slot = (intptr_t)events.moveEvents[i].userData;
		if ( slot < 0 || slot >= g_capacity || events.moveEvents[i].fellAsleep )
		{
			continue;
		}
		b2BodyId bodyId = events.moveEvents[i].bodyId;
		b2ExportBodyVelocity( (int)slot, b2Body_GetLinearVelocity( bodyId ), b2Body_GetAngularVelocity( bodyId ) );
	}
}

static void export_profile_and_counters( b2WorldId worldId )
{
	b2Profile profile = b2World_GetProfile( worldId );
	g_profile[0] = profile.step;
	g_profile[1] = profile.collide;
	g_profile[2] = profile.solve;
	g_profile[3] = profile.sleepIslands;
	g_profile[4] = profile.sensors;

	b2Counters counters = b2World_GetCounters( worldId );
	g_counters[0] = counters.bodyCount;
	g_counters[1] = counters.shapeCount;
	g_counters[2] = counters.contactCount;
	g_counters[3] = counters.jointCount;
	g_counters[4] = counters.islandCount;
	g_counters[5] = counters.awakeContactCount;
	g_counters[6] = counters.treeHeight;
}

static b2BodyType to_b2_body_type( int type )
{
	switch ( type )
	{
		case b2_game_static:
			return b2_staticBody;
		case b2_game_kinematic:
			return b2_kinematicBody;
		default:
			return b2_dynamicBody;
	}
}

static void write_meta( int slot, int shapeType, float halfW, float halfH, int flags )
{
	if ( g_meta_buffer == NULL || slot < 0 || slot >= g_capacity )
	{
		return;
	}

	float* meta = g_meta_buffer + slot * META_FLOATS;
	meta[0] = (float)shapeType;
	meta[1] = halfW;
	meta[2] = halfH;
	meta[3] = (float)flags;
}

/* WeedJS N-253: a claimed slot stays in g_free_stack if it is there; alloc_slot skips it while it is active. The scan
   that took it out was O(free slots) per create: every destroyed body's slot until its entity got a body again, up to
   the whole table (a million slots at the engine's ceiling). */
static int claim_entity_slot( int entity )
{
	if ( entity < 0 || entity >= g_capacity || g_slots[entity].active )
	{
		return -1;
	}
	if ( entity >= g_next_slot )
	{
		g_next_slot = entity + 1;
	}
	return entity;
}

static int alloc_slot( void )
{
	while ( g_free_top > 0 )
	{
		int slot = g_free_stack[--g_free_top];
		g_slots[slot].freeListed = 0;
		if ( !g_slots[slot].active )
		{
			return slot;
		}
	}
	if ( g_next_slot >= g_capacity )
	{
		return -1;
	}
	return g_next_slot++;
}

/* A slot is in the stack at most once (freeListed), so the stack never holds more than g_capacity. */
static void free_slot( int slot )
{
	if ( slot < 0 || slot >= g_capacity || g_slots[slot].freeListed )
	{
		return;
	}
	g_slots[slot].freeListed = 1;
	g_free_stack[g_free_top++] = slot;
}

static void mark_active_dynamics_sleeping( void )
{
	if ( g_sleeping_buffer == NULL )
	{
		return;
	}
	for ( int slot = 0; slot < g_slot_high_water; ++slot )
	{
		if ( g_slots[slot].active && g_slots[slot].bodyType == b2_game_dynamic )
		{
			g_sleeping_buffer[slot] = 1;
		}
	}
}

static int alloc_joint_slot( void )
{
	if ( g_joint_free_top > 0 )
	{
		return g_joint_free_stack[--g_joint_free_top];
	}
	if ( g_next_joint >= g_joint_capacity )
	{
		return -1;
	}
	return g_next_joint++;
}

static void free_joint_slot( int handle )
{
	if ( handle < 0 || handle >= g_joint_capacity || g_joint_free_top >= g_joint_capacity )
	{
		return;
	}
	g_joint_free_stack[g_joint_free_top++] = handle;
}

static void reset_joint_table( void )
{
	if ( g_joints != NULL )
	{
		memset( g_joints, 0, (size_t)g_joint_capacity * sizeof( JointSlot ) );
	}
	g_joint_high_water = 0;
	g_next_joint = 0;
	g_joint_free_top = 0;
}

static void write_joint_meta( int handle, int jointType, int flags, float ax, float ay, float bx, float by, float rotC,
							  float rotS )
{
	if ( g_joint_buffer == NULL || handle < 0 || handle >= g_joint_capacity )
	{
		return;
	}

	float* joint = g_joint_buffer + handle * JOINT_FLOATS;
	joint[0] = (float)jointType;
	joint[1] = (float)flags;
	joint[2] = ax;
	joint[3] = ay;
	joint[4] = bx;
	joint[5] = by;
	joint[6] = rotC;
	joint[7] = rotS;
}

static void drop_wrapper_joint( int handle )
{
	if ( handle < 0 || handle >= g_joint_capacity || !g_joints[handle].active )
	{
		return;
	}
	g_joints[handle].active = 0;
	g_joints[handle].id = b2_nullJointId;
	write_joint_meta( handle, 0, b2_game_joint_disabled, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f );
	free_joint_slot( handle );
}

/* b2DestroyBody frees attached Box2D joints; wrapper handles must die first or
 * step_world → export_all_joints walks stale ids (b2Array_Get OOB). */
static void abandon_wrapper_joints_for_body( b2BodyId bodyId )
{
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}
	for ( int handle = 0; handle < g_joint_high_water; ++handle )
	{
		if ( !g_joints[handle].active )
		{
			continue;
		}
		b2JointId jid = g_joints[handle].id;
		if ( !b2Joint_IsValid( jid ) )
		{
			drop_wrapper_joint( handle );
			continue;
		}
		b2BodyId a = b2Joint_GetBodyA( jid );
		b2BodyId b = b2Joint_GetBodyB( jid );
		if ( B2_ID_EQUALS( a, bodyId ) || B2_ID_EQUALS( b, bodyId ) )
		{
			drop_wrapper_joint( handle );
		}
	}
}

static void export_joint_state( int handle )
{
	if ( handle < 0 || handle >= g_joint_capacity || !g_joints[handle].active )
	{
		write_joint_meta( handle, 0, b2_game_joint_disabled, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f );
		return;
	}

	b2JointId jointId = g_joints[handle].id;
	if ( !b2Joint_IsValid( jointId ) )
	{
		drop_wrapper_joint( handle );
		return;
	}
	b2BodyId bodyA = b2Joint_GetBodyA( jointId );
	b2BodyId bodyB = b2Joint_GetBodyB( jointId );
	b2WorldTransform xfA = b2Body_GetTransform( bodyA );
	b2WorldTransform xfB = b2Body_GetTransform( bodyB );
	b2WorldTransform frameA = b2MulWorldTransforms( xfA, b2Joint_GetLocalFrameA( jointId ) );
	b2WorldTransform frameB = b2MulWorldTransforms( xfB, b2Joint_GetLocalFrameB( jointId ) );

	write_joint_meta( handle, (int)b2Joint_GetType( jointId ), b2_game_joint_active, (float)frameA.p.x, (float)frameA.p.y,
					  (float)frameB.p.x, (float)frameB.p.y, frameA.q.c, frameA.q.s );
}

static void export_all_joints( void )
{
	for ( int handle = 0; handle < g_joint_high_water; ++handle )
	{
		if ( !g_joints[handle].active )
		{
			continue;
		}
		export_joint_state( handle );
	}
}

static void set_joint_anchors( b2JointDef* jointDef, b2BodyId bodyA, b2BodyId bodyB, float anchorX, float anchorY )
{
	b2Pos pivot = { anchorX, anchorY };
	jointDef->bodyIdA = bodyA;
	jointDef->bodyIdB = bodyB;
	jointDef->localFrameA.p = b2Body_GetLocalPoint( bodyA, pivot );
	jointDef->localFrameB.p = b2Body_GetLocalPoint( bodyB, pivot );
	jointDef->localFrameA.q = b2Rot_identity;
	jointDef->localFrameB.q = b2Rot_identity;
}

static void set_joint_local_anchors( b2JointDef* jointDef, b2BodyId bodyA, b2BodyId bodyB, float lax, float lay,
									 float lbx, float lby )
{
	jointDef->bodyIdA = bodyA;
	jointDef->bodyIdB = bodyB;
	jointDef->localFrameA.p = (b2Vec2){ lax, lay };
	jointDef->localFrameB.p = (b2Vec2){ lbx, lby };
	jointDef->localFrameA.q = b2Rot_identity;
	jointDef->localFrameB.q = b2Rot_identity;
}

static void capture_weld_relative_rotation( b2JointDef* jointDef, b2BodyId bodyA, b2BodyId bodyB )
{
	b2Rot qA = b2Body_GetRotation( bodyA );
	b2Rot qB = b2Body_GetRotation( bodyB );
	jointDef->localFrameA.q = b2Rot_identity;
	jointDef->localFrameB.q = b2InvMulRot( qB, qA );
}

static int store_joint_handle( b2JointId jointId )
{
	if ( !B2_IS_NON_NULL( jointId ) )
	{
		return -1;
	}

	int handle = alloc_joint_slot();
	if ( handle < 0 )
	{
		/* Box2D joint already lives in world — destroy so retries don't leak. */
		b2DestroyJoint( jointId );
		return -2;
	}

	g_joints[handle].id = jointId;
	g_joints[handle].active = 1;
	if ( handle >= g_joint_high_water )
	{
		g_joint_high_water = handle + 1;
	}
	return handle;
}

static b2BodyId slot_body( int slot )
{
	if ( slot < 0 || slot >= g_capacity || !g_slots[slot].active )
	{
		return b2_nullBodyId;
	}
	return g_slots[slot].id;
}

static void export_slot_state( int slot )
{
	if ( slot < 0 || slot >= g_capacity || !g_slots[slot].active )
	{
		return;
	}

	b2BodyId bodyId = g_slots[slot].id;
	b2ExportBodyState( slot, b2Body_GetTransform( bodyId ), b2Body_GetLinearVelocity( bodyId ),
					   b2Body_GetAngularVelocity( bodyId ) );
	if ( g_slots[slot].bodyType != b2_game_dynamic )
	{
		b2ExportBodySleeping( slot, 0 );
	}
	else if ( !b2Body_IsAwake( bodyId ) )
	{
		/* WeedJS N-315: a dynamic body the command left asleep (a teleport does not wake it) stays flagged asleep:
		   b2ExportBodyState cleared the flag, and bodies_apply_accelerations wakes only a body flagged asleep, so an
		   acceleration given the same frame was lost. */
		b2ExportBodySleeping( slot, 1 );
	}
}

static int create_body_internal( uint32_t worldPacked, int type, float x, float y, float angle, int shapeType, float halfW,
								 float halfH, float offsetX, float offsetY, float density, float friction, float restitution,
								 float linearDamp, float angularDamp, float gravityScale, float vx, float vy,
								 float angularVel, int isSensor, int enableHitEvents, uint32_t categoryBits,
								 uint32_t maskBits, int groupIndex, int fixedRotation, int entityIndex )
{
	if ( g_capacity <= 0 )
	{
		return -1;
	}

	int slot = entityIndex >= 0 ? claim_entity_slot( entityIndex ) : alloc_slot();
	if ( slot < 0 )
	{
		return -1;
	}

	b2WorldId worldId = unpack_world_id( worldPacked );
	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = to_b2_body_type( type );
	bodyDef.position = (b2Vec2){ x, y };
	bodyDef.rotation = b2MakeRot( angle );
	bodyDef.linearVelocity = (b2Vec2){ vx, vy };
	bodyDef.angularVelocity = angularVel;
	bodyDef.linearDamping = linearDamp;
	bodyDef.angularDamping = angularDamp;
	bodyDef.gravityScale = gravityScale;
	bodyDef.motionLocks.angularZ = fixedRotation != 0;

	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );
	b2Body_SetUserData( bodyId, (void*)(intptr_t)slot );

	b2ShapeDef shapeDef = b2DefaultShapeDef();
	shapeDef.density = density;
	shapeDef.material.friction = friction;
	shapeDef.material.restitution = restitution;
	shapeDef.filter.categoryBits = normalize_category_bits( categoryBits );
	shapeDef.filter.maskBits = body_mask_bits( maskBits );
	shapeDef.filter.groupIndex = groupIndex;
  shapeDef.isSensor = isSensor != 0;
  /* Visitors need sensor events too or Box2D omits sensor begin/end. */
  shapeDef.enableSensorEvents = true;
  /* Must set on shapeDef — b2Body_EnableContactEvents before Create*Shape is a no-op. */
  shapeDef.enableContactEvents = ( type != b2_game_static );
	shapeDef.enableHitEvents = enableHitEvents != 0;

	if ( shapeType == b2_game_shape_circle )
	{
		b2Circle circle = { { offsetX, offsetY }, halfW };
		b2CreateCircleShape( bodyId, &shapeDef, &circle );
	}
	else
	{
		b2Polygon box = b2MakeOffsetBox( halfW, halfH, (b2Vec2){ offsetX, offsetY }, b2Rot_identity );
		b2CreatePolygonShape( bodyId, &shapeDef, &box );
	}

	g_slots[slot].id = bodyId;
	g_slots[slot].active = 1;
	set_pose_slot( slot, 1 );
	g_slots[slot].shapeType = (uint8_t)shapeType;
	g_slots[slot].bodyType = (uint8_t)type;

	if ( slot >= g_slot_high_water )
	{
		g_slot_high_water = slot + 1;
	}

	int flags = 0;
	if ( type == b2_game_static )
	{
		flags |= b2_game_meta_static;
	}
	write_meta( slot, shapeType, halfW, halfH, flags );
	export_slot_state( slot );
	return slot;
}

EMSCRIPTEN_KEEPALIVE
uint32_t create_world(
	float gx,
	float gy,
	float lengthUnits,
	float contactHertz,
	float contactDampingRatio,
	float contactSpeed,
	float maximumLinearSpeed,
	int workerCount )
{
	float units = lengthUnits > 0.0f ? lengthUnits : 1.0f;
	b2SetLengthUnitsPerMeter( units );
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = (b2Vec2){ gx, gy };
	worldDef.contactHertz = contactHertz;
	worldDef.contactDampingRatio = contactDampingRatio;
	worldDef.contactSpeed = contactSpeed;
	worldDef.maximumLinearSpeed = maximumLinearSpeed;
	if ( workerCount < 1 )
	{
		workerCount = 1;
	}
	/* b2CreateWorld clamps to B2_MAX_WORKERS. */
	worldDef.workerCount = workerCount;
	b2WorldId worldId = b2CreateWorld( &worldDef );
	lfBindBox2dWorld( worldId );
	return pack_world_id( worldId );
}

EMSCRIPTEN_KEEPALIVE
void world_enable_sleeping( uint32_t worldPacked, int enable )
{
	b2World_EnableSleeping( unpack_world_id( worldPacked ), enable != 0 );
}

/* WeedJS E-298: the step spin on or off (the host decides from the logical CPUs and its threads). */
EMSCRIPTEN_KEEPALIVE
void world_set_step_spin( uint32_t worldPacked, int enable )
{
	b2World_SetStepSpin( unpack_world_id( worldPacked ), enable != 0 );
}

/* WeedJS E-322: the awake bodies back in id order at the start of every `steps` world steps (0, the default, never), and
   the contacts in body order a slice per step in the steps after it. Results are bit for bit the same; the moved list
   comes in id order after each body reorder. */
EMSCRIPTEN_KEEPALIVE
void world_set_awake_reorder_interval( uint32_t worldPacked, int steps )
{
	b2World_SetAwakeReorderInterval( unpack_world_id( worldPacked ), steps );
}

/* WeedJS E-353: each export of a body's velocities writes its speed channel too, sqrt(vx * vx + vy * vy) (RigidBody.speed:
   the finalize's length of the velocity, which its sleep test computes anyway; 0 for a body that fell asleep). Off by
   default, and kept across bind_game_buffers; turn it on before the bodies are made, or the ones made before it keep a
   speed of 0 until an export writes them. */
EMSCRIPTEN_KEEPALIVE
void set_body_speed_export( int enabled )
{
	b2WeedEnableSpeedExport( enabled );
}

/* maxBodies body slots (one per entity) and maxJoints joint handles (physics.maxJoints; 0: no joint can be made). */
EMSCRIPTEN_KEEPALIVE
int bind_game_buffers( int maxBodies, int maxJoints )
{
	if ( maxBodies <= 0 || maxBodies > MAX_BODIES || maxJoints < 0 || maxJoints > MAX_JOINTS )
	{
		return 0;
	}

	if ( g_state_buffer != NULL )
	{
		free( g_state_buffer );
	}
	if ( g_sleeping_buffer != NULL )
	{
		free( g_sleeping_buffer );
	}
	if ( g_meta_buffer != NULL )
	{
		free( g_meta_buffer );
	}
	if ( g_joint_buffer != NULL )
	{
		free( g_joint_buffer );
	}
	if ( g_query_slots != NULL )
	{
		free( g_query_slots );
	}
	if ( g_query_hits != NULL )
	{
		free( g_query_hits );
	}
	if ( g_event_header != NULL )
	{
		free( g_event_header );
	}
	if ( g_contact_begin != NULL )
	{
		free( g_contact_begin );
	}
	if ( g_contact_end != NULL )
	{
		free( g_contact_end );
	}
	if ( g_contact_hit != NULL )
	{
		free( g_contact_hit );
	}
	if ( g_sensor_begin != NULL )
	{
		free( g_sensor_begin );
	}
	if ( g_sensor_end != NULL )
	{
		free( g_sensor_end );
	}
	if ( g_joint_events != NULL )
	{
		free( g_joint_events );
	}
	if ( g_mover_planes != NULL )
	{
		free( g_mover_planes );
	}
	if ( g_body_moved != NULL )
	{
		free( g_body_moved );
	}
	if ( g_body_fell_asleep != NULL )
	{
		free( g_body_fell_asleep );
	}
	free( g_slots );
	free( g_free_stack );
	free( g_joints );
	free( g_joint_free_stack );

	size_t stateFloatCount = (size_t)maxBodies * B2_STATE_EXPORT_CHANNELS;
	/* At least one entry each, so a scene without joints gets real pointers (malloc(0) may give NULL). */
	size_t jointSlotCount = maxJoints > 0 ? (size_t)maxJoints : 1;
	size_t jointFloatCount = jointSlotCount * JOINT_FLOATS;
	g_state_buffer = (float*)malloc( stateFloatCount * sizeof( float ) );
	g_sleeping_buffer = (uint8_t*)malloc( (size_t)maxBodies * sizeof( uint8_t ) );
	g_meta_buffer = (float*)malloc( (size_t)maxBodies * META_FLOATS * sizeof( float ) );
	g_joint_buffer = (float*)malloc( jointFloatCount * sizeof( float ) );
	g_query_slots = (int32_t*)malloc( MAX_QUERY_SLOTS * sizeof( int32_t ) );
	g_query_hits = (float*)malloc( MAX_RAY_HITS * QUERY_HIT_FLOATS * sizeof( float ) );
	g_event_header = (int32_t*)malloc( EVENT_HEADER_INTS * sizeof( int32_t ) );
	g_contact_begin = (int32_t*)malloc( START_CONTACT_EVENTS * CONTACT_PAIR_INTS * sizeof( int32_t ) );
	g_contact_end = (int32_t*)malloc( START_CONTACT_EVENTS * CONTACT_PAIR_INTS * sizeof( int32_t ) );
	g_contact_hit = (float*)malloc( START_CONTACT_HIT_EVENTS * QUERY_HIT_FLOATS * sizeof( float ) );
	g_sensor_begin = (int32_t*)malloc( START_SENSOR_EVENTS * CONTACT_PAIR_INTS * sizeof( int32_t ) );
	g_sensor_end = (int32_t*)malloc( START_SENSOR_EVENTS * CONTACT_PAIR_INTS * sizeof( int32_t ) );
	g_joint_events = (int32_t*)malloc( START_JOINT_EVENTS * sizeof( int32_t ) );
	g_mover_planes = (float*)malloc( MAX_MOVER_PLANES * MOVER_PLANE_FLOATS * sizeof( float ) );
	g_body_moved = (int32_t*)malloc( (size_t)maxBodies * sizeof( int32_t ) );
	g_body_fell_asleep = (uint8_t*)malloc( (size_t)maxBodies * sizeof( uint8_t ) );
	g_slots = (BodySlot*)malloc( (size_t)maxBodies * sizeof( BodySlot ) );
	g_free_stack = (int*)malloc( (size_t)maxBodies * sizeof( int ) );
	g_joints = (JointSlot*)malloc( jointSlotCount * sizeof( JointSlot ) );
	g_joint_free_stack = (int*)malloc( jointSlotCount * sizeof( int ) );
	if ( g_state_buffer == NULL || g_sleeping_buffer == NULL || g_meta_buffer == NULL || g_joint_buffer == NULL ||
		 g_query_slots == NULL || g_query_hits == NULL || g_event_header == NULL || g_contact_begin == NULL ||
		 g_contact_end == NULL || g_contact_hit == NULL || g_sensor_begin == NULL || g_sensor_end == NULL ||
		 g_joint_events == NULL || g_mover_planes == NULL || g_body_moved == NULL || g_body_fell_asleep == NULL ||
		 g_slots == NULL || g_free_stack == NULL || g_joints == NULL || g_joint_free_stack == NULL )
	{
		free( g_state_buffer );
		free( g_sleeping_buffer );
		free( g_meta_buffer );
		free( g_joint_buffer );
		free( g_query_slots );
		free( g_query_hits );
		free( g_event_header );
		free( g_contact_begin );
		free( g_contact_end );
		free( g_contact_hit );
		free( g_sensor_begin );
		free( g_sensor_end );
		free( g_joint_events );
		free( g_mover_planes );
		free( g_body_moved );
		free( g_body_fell_asleep );
		free( g_slots );
		free( g_free_stack );
		free( g_joints );
		free( g_joint_free_stack );
		g_state_buffer = NULL;
		g_sleeping_buffer = NULL;
		g_meta_buffer = NULL;
		g_joint_buffer = NULL;
		g_query_slots = NULL;
		g_query_hits = NULL;
		g_event_header = NULL;
		g_contact_begin = NULL;
		g_contact_end = NULL;
		g_contact_hit = NULL;
		g_sensor_begin = NULL;
		g_sensor_end = NULL;
		g_joint_events = NULL;
		g_mover_planes = NULL;
		g_body_moved = NULL;
		g_body_fell_asleep = NULL;
		g_slots = NULL;
		g_free_stack = NULL;
		g_joints = NULL;
		g_joint_free_stack = NULL;
		/* No slot or joint handle is usable until a bind succeeds (every check compares with the capacities). */
		g_capacity = 0;
		g_joint_capacity = 0;
		g_contact_event_capacity = 0;
		g_sensor_event_capacity = 0;
		g_contact_hit_capacity = 0;
		g_joint_event_capacity = 0;
		return 0;
	}
	g_contact_event_capacity = START_CONTACT_EVENTS;
	g_sensor_event_capacity = START_SENSOR_EVENTS;
	g_contact_hit_capacity = START_CONTACT_HIT_EVENTS;
	g_joint_event_capacity = START_JOINT_EVENTS;
	g_event_buffer_generation += 1;

	memset( g_state_buffer, 0, stateFloatCount * sizeof( float ) );
	/* Identity rotation: cos=1, sin=0 until first export */
	{
		float* rotC = g_state_buffer + 6 * maxBodies;
		for ( int i = 0; i < maxBodies; ++i )
		{
			rotC[i] = 1.0f;
		}
	}
	memset( g_sleeping_buffer, 0, (size_t)maxBodies * sizeof( uint8_t ) );
	memset( g_meta_buffer, 0, (size_t)maxBodies * META_FLOATS * sizeof( float ) );
	memset( g_joint_buffer, 0, jointFloatCount * sizeof( float ) );
	memset( g_query_slots, 0, MAX_QUERY_SLOTS * sizeof( int32_t ) );
	memset( g_query_hits, 0, MAX_RAY_HITS * QUERY_HIT_FLOATS * sizeof( float ) );
	memset( g_event_header, 0, EVENT_HEADER_INTS * sizeof( int32_t ) );
	g_event_header[b2_event_buffer_generation] = g_event_buffer_generation;
	memset( g_contact_begin, 0, START_CONTACT_EVENTS * CONTACT_PAIR_INTS * sizeof( int32_t ) );
	memset( g_contact_end, 0, START_CONTACT_EVENTS * CONTACT_PAIR_INTS * sizeof( int32_t ) );
	memset( g_contact_hit, 0, START_CONTACT_HIT_EVENTS * QUERY_HIT_FLOATS * sizeof( float ) );
	memset( g_sensor_begin, 0, START_SENSOR_EVENTS * CONTACT_PAIR_INTS * sizeof( int32_t ) );
	memset( g_sensor_end, 0, START_SENSOR_EVENTS * CONTACT_PAIR_INTS * sizeof( int32_t ) );
	memset( g_joint_events, 0, START_JOINT_EVENTS * sizeof( int32_t ) );
	memset( g_mover_planes, 0, MAX_MOVER_PLANES * MOVER_PLANE_FLOATS * sizeof( float ) );
	memset( g_body_moved, 0, (size_t)maxBodies * sizeof( int32_t ) );
	memset( g_body_fell_asleep, 0, (size_t)maxBodies * sizeof( uint8_t ) );
	memset( g_slots, 0, (size_t)maxBodies * sizeof( BodySlot ) );

	g_capacity = maxBodies;
	g_joint_capacity = maxJoints;
	g_slot_high_water = 0;
	g_next_slot = 0;
	g_free_top = 0;
	g_query_ray_count = 0;
	g_mover_plane_count = 0;
	g_body_move_count = 0;
	reset_joint_table();
	b2BindWeedExport( g_state_buffer + 0 * maxBodies, g_state_buffer + 1 * maxBodies, g_state_buffer + 2 * maxBodies,
					  g_state_buffer + 3 * maxBodies, g_state_buffer + 4 * maxBodies, g_state_buffer + 5 * maxBodies,
					  g_state_buffer + 6 * maxBodies, g_state_buffer + 7 * maxBodies, g_state_buffer + 8 * maxBodies,
					  g_sleeping_buffer, maxBodies );

	/* WeedJS E-327: no block stamped yet (0) and the epoch at 1, so WeedJS's first publish into each pose buffer copies
	   every rotation. Without them WeedJS copies every rotation each publish, as before. */
	free( g_rotation_stamps );
	g_rotation_stamp_count = ( maxBodies + ( 1 << B2_WEED_ROTATION_BLOCK_SHIFT ) - 1 ) >> B2_WEED_ROTATION_BLOCK_SHIFT;
	int epochIndex = ( g_rotation_stamp_count + 15 ) & ~15;
	g_rotation_stamps = (int32_t*)calloc( (size_t)epochIndex + 16, sizeof( int32_t ) );
	if ( g_rotation_stamps == NULL )
	{
		g_rotation_epoch = NULL;
		g_rotation_stamp_count = 0;
	}
	else
	{
		g_rotation_epoch = g_rotation_stamps + epochIndex;
		*g_rotation_epoch = 1;
	}
	b2BindWeedRotationStamps( g_rotation_stamps, g_rotation_epoch, g_rotation_stamp_count );
	bind_pose_slots( g_state_buffer, maxBodies, g_rotation_stamps );
	return 1;
}

EMSCRIPTEN_KEEPALIVE
int create_body_box( uint32_t worldPacked, int type, float x, float y, float angle, float hx, float hy, float offsetX,
					 float offsetY, float density, float friction, float restitution, float linearDamp, float angularDamp,
					 float gravityScale, float vx, float vy, float angularVel, int isSensor, int enableHitEvents,
					 uint32_t categoryBits, uint32_t maskBits, int groupIndex, int fixedRotation, int entityIndex )
{
	return create_body_internal( worldPacked, type, x, y, angle, b2_game_shape_box, hx, hy, offsetX, offsetY, density,
								 friction, restitution, linearDamp, angularDamp, gravityScale, vx, vy, angularVel,
								 isSensor, enableHitEvents, categoryBits, maskBits, groupIndex, fixedRotation, entityIndex );
}

EMSCRIPTEN_KEEPALIVE
int create_body_circle( uint32_t worldPacked, int type, float x, float y, float angle, float radius, float offsetX,
						float offsetY, float density, float friction, float restitution, float linearDamp,
						float angularDamp, float gravityScale, float vx, float vy, float angularVel, int isSensor,
						int enableHitEvents, uint32_t categoryBits, uint32_t maskBits, int groupIndex, int fixedRotation,
						int entityIndex )
{
	return create_body_internal( worldPacked, type, x, y, angle, b2_game_shape_circle, radius, radius, offsetX, offsetY,
								 density, friction, restitution, linearDamp, angularDamp, gravityScale, vx, vy,
								 angularVel, isSensor, enableHitEvents, categoryBits, maskBits, groupIndex, fixedRotation,
								 entityIndex );
}

/* Body without shapes — integrates velocity/joints, zero contacts until body_add_shape_*. */
EMSCRIPTEN_KEEPALIVE
int create_body( uint32_t worldPacked, int type, float x, float y, float angle, float linearDamp, float angularDamp,
				 float gravityScale, float vx, float vy, float angularVel, int fixedRotation, int entityIndex )
{
	if ( g_capacity <= 0 )
	{
		return -1;
	}

	int slot = entityIndex >= 0 ? claim_entity_slot( entityIndex ) : alloc_slot();
	if ( slot < 0 )
	{
		return -1;
	}

	b2WorldId worldId = unpack_world_id( worldPacked );
	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = to_b2_body_type( type );
	bodyDef.position = (b2Vec2){ x, y };
	bodyDef.rotation = b2MakeRot( angle );
	bodyDef.linearVelocity = (b2Vec2){ vx, vy };
	bodyDef.angularVelocity = angularVel;
	bodyDef.linearDamping = linearDamp;
	bodyDef.angularDamping = angularDamp;
	bodyDef.gravityScale = gravityScale;
	bodyDef.motionLocks.angularZ = fixedRotation != 0;

	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );
	b2Body_SetUserData( bodyId, (void*)(intptr_t)slot );

	/* Dynamic with no shapes has mass 0 in Box2D — force unit mass so impulses/velocity work. */
	if ( type == b2_game_dynamic )
	{
		b2MassData massData = { 1.0f, { 0.0f, 0.0f }, 1.0f };
		b2Body_SetMassData( bodyId, massData );
	}

	g_slots[slot].id = bodyId;
	g_slots[slot].active = 1;
	set_pose_slot( slot, 1 );
	g_slots[slot].shapeType = (uint8_t)b2_game_shape_none;
	g_slots[slot].bodyType = (uint8_t)type;

	if ( slot >= g_slot_high_water )
	{
		g_slot_high_water = slot + 1;
	}

	int flags = 0;
	if ( type == b2_game_static )
	{
		flags |= b2_game_meta_static;
	}
	write_meta( slot, b2_game_shape_none, 0.0f, 0.0f, flags );
	export_slot_state( slot );
	return slot;
}

EMSCRIPTEN_KEEPALIVE
int create_body_polygon( uint32_t worldPacked, int type, float x, float y, float angle, float* vertsXY, int vertCount,
						 float offsetX, float offsetY, float density, float friction, float restitution, float linearDamp,
						 float angularDamp, float gravityScale, float vx, float vy, float angularVel, int isSensor,
						 int enableHitEvents, uint32_t categoryBits, uint32_t maskBits, int groupIndex, int fixedRotation,
						 int entityIndex, float radius )
{
	if ( g_capacity <= 0 || vertsXY == NULL || vertCount < 3 || vertCount > B2_MAX_POLYGON_VERTICES )
	{
		return -1;
	}

	int slot = entityIndex >= 0 ? claim_entity_slot( entityIndex ) : alloc_slot();
	if ( slot < 0 )
	{
		return -1;
	}

	b2WorldId worldId = unpack_world_id( worldPacked );
	b2BodyDef bodyDef = b2DefaultBodyDef();
	bodyDef.type = to_b2_body_type( type );
	bodyDef.position = (b2Vec2){ x, y };
	bodyDef.rotation = b2MakeRot( angle );
	bodyDef.linearVelocity = (b2Vec2){ vx, vy };
	bodyDef.angularVelocity = angularVel;
	bodyDef.linearDamping = linearDamp;
	bodyDef.angularDamping = angularDamp;
	bodyDef.gravityScale = gravityScale;
	bodyDef.motionLocks.angularZ = fixedRotation != 0;

	b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );
	b2Body_SetUserData( bodyId, (void*)(intptr_t)slot );

	b2Vec2 points[B2_MAX_POLYGON_VERTICES];
	for ( int i = 0; i < vertCount; ++i )
	{
		points[i].x = vertsXY[i * 2] + offsetX;
		points[i].y = vertsXY[i * 2 + 1] + offsetY;
	}

	b2Hull hull = b2ComputeHull( points, vertCount );
	if ( hull.count < 3 )
	{
		b2DestroyBody( bodyId );
		return -1;
	}

	b2Polygon polygon = b2MakePolygon( &hull, radius > 0.0f ? radius : 0.0f );
	b2ShapeDef shapeDef = b2DefaultShapeDef();
	shapeDef.density = density;
	shapeDef.material.friction = friction;
	shapeDef.material.restitution = restitution;
	shapeDef.filter.categoryBits = normalize_category_bits( categoryBits );
	shapeDef.filter.maskBits = body_mask_bits( maskBits );
	shapeDef.filter.groupIndex = groupIndex;
  shapeDef.isSensor = isSensor != 0;
  shapeDef.enableSensorEvents = true;
  shapeDef.enableContactEvents = ( type != b2_game_static );
	shapeDef.enableHitEvents = enableHitEvents != 0;
	b2CreatePolygonShape( bodyId, &shapeDef, &polygon );

	g_slots[slot].id = bodyId;
	g_slots[slot].active = 1;
	set_pose_slot( slot, 1 );
	g_slots[slot].shapeType = (uint8_t)b2_game_shape_polygon;
	g_slots[slot].bodyType = (uint8_t)type;

	if ( slot >= g_slot_high_water )
	{
		g_slot_high_water = slot + 1;
	}

	int flags = 0;
	if ( type == b2_game_static )
	{
		flags |= b2_game_meta_static;
	}
	write_meta( slot, b2_game_shape_polygon, 0.0f, 0.0f, flags );
	export_slot_state( slot );
	return slot;
}

EMSCRIPTEN_KEEPALIVE
void destroy_body( int slot )
{
	if ( slot < 0 || slot >= g_capacity || !g_slots[slot].active )
	{
		return;
	}

	abandon_wrapper_joints_for_body( g_slots[slot].id );
	b2DestroyBody( g_slots[slot].id );
	g_slots[slot].active = 0;
	set_pose_slot( slot, 0 );
	g_slots[slot].id = b2_nullBodyId;
	g_slots[slot].chainId = (b2ChainId){ 0 };
	write_meta( slot, g_slots[slot].shapeType, 0.0f, 0.0f, b2_game_meta_disabled );
	b2ExportBodySleeping( slot, 0 );
	free_slot( slot );
}

EMSCRIPTEN_KEEPALIVE
void body_set_transform( int slot, float x, float y, float c, float s )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	b2Rot q = { c, s };
	b2Body_SetTransform( bodyId, (b2Vec2){ x, y }, b2NormalizeRot( q ) );
	export_slot_state( slot );
}

EMSCRIPTEN_KEEPALIVE
void body_set_linear_velocity( int slot, float vx, float vy )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	b2Body_SetLinearVelocity( bodyId, (b2Vec2){ vx, vy } );
	export_slot_state( slot );
}

EMSCRIPTEN_KEEPALIVE
void body_set_angular_velocity( int slot, float angularVel )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	b2Body_SetAngularVelocity( bodyId, angularVel );
	export_slot_state( slot );
}

EMSCRIPTEN_KEEPALIVE
void body_set_fixed_rotation( int slot, int locked )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	if ( locked != 0 )
	{
		/* Zero spin before lock — SetAngularVelocity no-ops once angularZ is set. */
		b2Body_SetAngularVelocity( bodyId, 0.0f );
	}

	b2MotionLocks locks = b2Body_GetMotionLocks( bodyId );
	locks.angularZ = locked != 0;
	b2Body_SetMotionLocks( bodyId, locks );
	export_slot_state( slot );
}

EMSCRIPTEN_KEEPALIVE
void body_set_type( int slot, int type )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	b2Body_SetType( bodyId, to_b2_body_type( type ) );
	g_slots[slot].bodyType = (uint8_t)type;
	if ( g_meta_buffer != NULL )
	{
		float* meta = g_meta_buffer + slot * META_FLOATS;
		meta[3] = type == b2_game_static ? (float)b2_game_meta_static : 0.0f;
	}
	export_slot_state( slot );
}

EMSCRIPTEN_KEEPALIVE
void body_apply_force( int slot, float fx, float fy, float px, float py, int wake )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	b2Body_ApplyForce( bodyId, (b2Vec2){ fx, fy }, (b2Vec2){ px, py }, wake != 0 );
}

EMSCRIPTEN_KEEPALIVE
void body_apply_force_center( int slot, float fx, float fy, int wake )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	b2Body_ApplyForceToCenter( bodyId, (b2Vec2){ fx, fy }, wake != 0 );
}

EMSCRIPTEN_KEEPALIVE
void body_set_linear_damping( int slot, float damping )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	b2Body_SetLinearDamping( bodyId, damping );
}

EMSCRIPTEN_KEEPALIVE
void body_set_angular_damping( int slot, float damping )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	b2Body_SetAngularDamping( bodyId, damping );
}

EMSCRIPTEN_KEEPALIVE
void body_set_gravity_scale( int slot, float scale )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	b2Body_SetGravityScale( bodyId, scale );
}

EMSCRIPTEN_KEEPALIVE
void body_apply_linear_impulse( int slot, float ix, float iy, float px, float py, int wake )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	b2Body_ApplyLinearImpulse( bodyId, (b2Vec2){ ix, iy }, (b2Vec2){ px, py }, wake != 0 );
}

EMSCRIPTEN_KEEPALIVE
void body_apply_linear_impulse_center( int slot, float ix, float iy, int wake )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	b2Body_ApplyLinearImpulseToCenter( bodyId, (b2Vec2){ ix, iy }, wake != 0 );
}

EMSCRIPTEN_KEEPALIVE
void body_apply_angular_impulse( int slot, float impulse, int wake )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	b2Body_ApplyAngularImpulse( bodyId, impulse, wake != 0 );
}

EMSCRIPTEN_KEEPALIVE
void body_apply_torque( int slot, float torque, int wake )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	b2Body_ApplyTorque( bodyId, torque, wake != 0 );
}

/* WeedJS (W28): applyForcesAndTorque's loop in one call. For each slot of the list, the RigidBody columns in this
   memory: a static body's accelerations are cleared; any other gets ax, ay times its mass (1 when not positive) as a
   force at its centre, and angularAccel times its inertia (its mass when not positive) as a torque unless its rotation
   is fixed, both waking it, as body_apply_force_center and body_apply_torque would from JS (the products in float,
   which JS rounds to float at the call). inertia and fixedRotation may be 0 (absent).
   E-288: the forces and torques are no longer applied here, one public call per body on the physics thread: the
   columns are bound for the next step, whose first substep adds them to the awake bodies in its velocity integration
   (b2WeedApplyAccelerations, in parallel). Here a sleeping body (the sleeping paint, kept by the step's export and
   body_set_awake) that has something to apply is woken first, as those calls would have woken it. */
/* One slot of the list (the body of both loops below, inlined into each). */
static inline __attribute__( ( always_inline ) ) void prepare_slot_acceleration( int i, float* ax, float* ay,
																				 float* angularAccel, const uint8_t* isStatic,
																				 const uint8_t* fixedRotation )
{
	if ( isStatic[i] )
	{
		ax[i] = 0.0f;
		ay[i] = 0.0f;
		angularAccel[i] = 0.0f;
		return;
	}
	if ( g_slots[i].bodyType != b2_game_dynamic || g_sleeping_buffer == NULL || g_sleeping_buffer[i] == 0 )
	{
		return;
	}
	int torque = angularAccel[i] != 0.0f && !( fixedRotation != NULL && fixedRotation[i] );
	if ( ax[i] != 0.0f || ay[i] != 0.0f || torque )
	{
		b2BodyId bodyId = slot_body( i );
		if ( B2_IS_NON_NULL( bodyId ) )
		{
			b2Body_SetAwake( bodyId, true );
		}
	}
}

/* The list as 16-bit entity indices: every scene of at most 65 535 entities (a 16-bit id width). */
EMSCRIPTEN_KEEPALIVE
void bodies_apply_accelerations( const uint16_t* list, int count, float* ax, float* ay, float* angularAccel,
								 const float* mass, const float* inertia, const uint8_t* isStatic,
								 const uint8_t* fixedRotation )
{
	b2WeedAccelColumns columns = { ax, ay, angularAccel, mass, inertia, fixedRotation, g_capacity };
	b2BindWeedAccelerations( &columns );
	for ( int n = 0; n < count; ++n )
	{
		prepare_slot_acceleration( list[n], ax, ay, angularAccel, isStatic, fixedRotation );
	}
}

/* WeedJS N-253: the same with 32-bit entity indices, for a scene of more than 65 535 entities (its own loop, so the
   16-bit one keeps its 2-byte list and its code). */
EMSCRIPTEN_KEEPALIVE
void bodies_apply_accelerations_u32( const uint32_t* list, int count, float* ax, float* ay, float* angularAccel,
									 const float* mass, const float* inertia, const uint8_t* isStatic,
									 const uint8_t* fixedRotation )
{
	b2WeedAccelColumns columns = { ax, ay, angularAccel, mass, inertia, fixedRotation, g_capacity };
	b2BindWeedAccelerations( &columns );
	for ( int n = 0; n < count; ++n )
	{
		prepare_slot_acceleration( (int)list[n], ax, ay, angularAccel, isStatic, fixedRotation );
	}
}

EMSCRIPTEN_KEEPALIVE
void body_set_awake( int slot, int awake )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	b2Body_SetAwake( bodyId, awake != 0 );
	// E-288: the sleeping paint follows a body put to sleep here, so bodies_apply_accelerations wakes it again.
	if ( awake == 0 && !b2Body_IsAwake( bodyId ) )
	{
		b2ExportBodySleeping( slot, 1 );
	}
}

EMSCRIPTEN_KEEPALIVE
void body_set_filter( int slot, uint32_t categoryBits, uint32_t maskBits, int groupIndex )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	b2Filter filter = { 0 };
	filter.categoryBits = normalize_category_bits( categoryBits );
	filter.maskBits = body_mask_bits( maskBits );
	filter.groupIndex = groupIndex;
	for_each_shape( bodyId, apply_filter_cb, &filter );
}

EMSCRIPTEN_KEEPALIVE
void body_set_friction( int slot, float friction )
{
	b2BodyId bodyId = slot_body( slot );
	if ( B2_IS_NON_NULL( bodyId ) )
	{
		float value = friction;
		for_each_shape( bodyId, apply_friction_cb, &value );
	}
}

EMSCRIPTEN_KEEPALIVE
void body_set_restitution( int slot, float restitution )
{
	b2BodyId bodyId = slot_body( slot );
	if ( B2_IS_NON_NULL( bodyId ) )
	{
		float value = restitution;
		for_each_shape( bodyId, apply_restitution_cb, &value );
	}
}

EMSCRIPTEN_KEEPALIVE
void body_set_sleep_threshold( int slot, float sleepThreshold )
{
	b2BodyId bodyId = slot_body( slot );
	if ( B2_IS_NON_NULL( bodyId ) )
	{
		b2Body_SetSleepThreshold( bodyId, sleepThreshold );
	}
}

EMSCRIPTEN_KEEPALIVE
void world_set_hit_event_threshold( uint32_t worldPacked, float value )
{
	b2World_SetHitEventThreshold( unpack_world_id( worldPacked ), value );
}

EMSCRIPTEN_KEEPALIVE
void world_explode( uint32_t worldPacked, float x, float y, float radius, float falloff, float impulsePerLength,
					uint32_t maskBitsLo, uint32_t maskBitsHi )
{
	b2ExplosionDef def = b2DefaultExplosionDef();
	def.position = (b2Pos){ x, y };
	def.radius = radius;
	def.falloff = falloff;
	def.impulsePerLength = impulsePerLength;
	uint64_t mask = ( (uint64_t)maskBitsHi << 32 ) | (uint64_t)maskBitsLo;
	if ( mask == 0 )
	{
		mask = B2_DEFAULT_MASK_BITS;
	}
	def.maskBits = mask;
	b2World_Explode( unpack_world_id( worldPacked ), &def );
}

EMSCRIPTEN_KEEPALIVE
void joint_configure( int handle, int userDataInt, float forceThreshold, float torqueThreshold )
{
	if ( handle < 0 || handle >= g_joint_capacity || !g_joints[handle].active )
	{
		return;
	}
	b2JointId jointId = g_joints[handle].id;
	b2Joint_SetUserData( jointId, (void*)(intptr_t)userDataInt );
	if ( forceThreshold > 0.0f && forceThreshold == forceThreshold )
	{
		b2Joint_SetForceThreshold( jointId, forceThreshold );
	}
	if ( torqueThreshold > 0.0f && torqueThreshold == torqueThreshold )
	{
		b2Joint_SetTorqueThreshold( jointId, torqueThreshold );
	}
}

EMSCRIPTEN_KEEPALIVE
void body_set_density( int slot, float density )
{
	b2BodyId bodyId = slot_body( slot );
	if ( B2_IS_NON_NULL( bodyId ) )
	{
		float value = density;
		for_each_shape( bodyId, apply_density_cb, &value );
		b2Body_UpdateMassFromShapes( bodyId );
	}
}

EMSCRIPTEN_KEEPALIVE
void body_add_shape_box( int slot, float hx, float hy, float offsetX, float offsetY )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) || !( hx > 0.0f ) || !( hy > 0.0f ) )
	{
		return;
	}
	destroy_slot_chain( slot );

	b2Polygon box = b2MakeOffsetBox( hx, hy, (b2Vec2){ offsetX, offsetY }, b2Rot_identity );
	b2ShapeDef shapeDef = b2DefaultShapeDef();
	shapeDef.density = 1.0f;
	shapeDef.enableSensorEvents = true;
	shapeDef.enableContactEvents = true;
	b2CreatePolygonShape( bodyId, &shapeDef, &box );

	b2Body_UpdateMassFromShapes( bodyId );
	g_slots[slot].shapeType = (uint8_t)b2_game_shape_box;
	int flags = g_slots[slot].bodyType == b2_game_static ? b2_game_meta_static : 0;
	write_meta( slot, b2_game_shape_box, hx, hy, flags );
}

EMSCRIPTEN_KEEPALIVE
void body_set_shape_box( int slot, float hx, float hy, float offsetX, float offsetY )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) || !( hx > 0.0f ) || !( hy > 0.0f ) )
	{
		return;
	}
	destroy_slot_chain( slot );

	b2Polygon box = b2MakeOffsetBox( hx, hy, (b2Vec2){ offsetX, offsetY }, b2Rot_identity );
	b2ShapeId shapeId = first_shape( bodyId );
	if ( B2_IS_NON_NULL( shapeId ) )
	{
		b2Shape_SetPolygon( shapeId, &box );
	}
	else
	{
		body_add_shape_box( slot, hx, hy, offsetX, offsetY );
		return;
	}

	b2Body_UpdateMassFromShapes( bodyId );
	g_slots[slot].shapeType = (uint8_t)b2_game_shape_box;
	int flags = g_slots[slot].bodyType == b2_game_static ? b2_game_meta_static : 0;
	write_meta( slot, b2_game_shape_box, hx, hy, flags );
}

EMSCRIPTEN_KEEPALIVE
void body_add_shape_circle( int slot, float radius, float offsetX, float offsetY )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) || !( radius > 0.0f ) )
	{
		return;
	}
	destroy_slot_chain( slot );

	b2Circle circle = { { offsetX, offsetY }, radius };
	b2ShapeDef shapeDef = b2DefaultShapeDef();
	shapeDef.density = 1.0f;
	shapeDef.enableSensorEvents = true;
	shapeDef.enableContactEvents = true;
	b2CreateCircleShape( bodyId, &shapeDef, &circle );

	b2Body_UpdateMassFromShapes( bodyId );
	g_slots[slot].shapeType = (uint8_t)b2_game_shape_circle;
	int flags = g_slots[slot].bodyType == b2_game_static ? b2_game_meta_static : 0;
	write_meta( slot, b2_game_shape_circle, radius, radius, flags );
}

EMSCRIPTEN_KEEPALIVE
void body_set_shape_circle( int slot, float radius, float offsetX, float offsetY )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) || !( radius > 0.0f ) )
	{
		return;
	}
	destroy_slot_chain( slot );

	b2Circle circle = { { offsetX, offsetY }, radius };
	b2ShapeId shapeId = first_shape( bodyId );
	if ( B2_IS_NON_NULL( shapeId ) )
	{
		b2Shape_SetCircle( shapeId, &circle );
	}
	else
	{
		body_add_shape_circle( slot, radius, offsetX, offsetY );
		return;
	}

	b2Body_UpdateMassFromShapes( bodyId );
	g_slots[slot].shapeType = (uint8_t)b2_game_shape_circle;
	int flags = g_slots[slot].bodyType == b2_game_static ? b2_game_meta_static : 0;
	write_meta( slot, b2_game_shape_circle, radius, radius, flags );
}

EMSCRIPTEN_KEEPALIVE
void body_add_shape_polygon( int slot, float* vertsXY, int vertCount, float offsetX, float offsetY, float radius )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) || vertsXY == NULL || vertCount < 3 ||
		 vertCount > B2_MAX_POLYGON_VERTICES )
	{
		return;
	}
	destroy_slot_chain( slot );

	b2Vec2 points[B2_MAX_POLYGON_VERTICES];
	for ( int i = 0; i < vertCount; ++i )
	{
		points[i].x = vertsXY[i * 2] + offsetX;
		points[i].y = vertsXY[i * 2 + 1] + offsetY;
	}
	b2Hull hull = b2ComputeHull( points, vertCount );
	if ( hull.count < 3 )
	{
		return;
	}

	b2Polygon polygon = b2MakePolygon( &hull, radius > 0.0f ? radius : 0.0f );
	b2ShapeDef shapeDef = b2DefaultShapeDef();
	shapeDef.density = 1.0f;
	shapeDef.enableSensorEvents = true;
	shapeDef.enableContactEvents = true;
	b2CreatePolygonShape( bodyId, &shapeDef, &polygon );

	b2Body_UpdateMassFromShapes( bodyId );
	g_slots[slot].shapeType = (uint8_t)b2_game_shape_polygon;
	int flags = g_slots[slot].bodyType == b2_game_static ? b2_game_meta_static : 0;
	write_meta( slot, b2_game_shape_polygon, 0.0f, 0.0f, flags );
}

EMSCRIPTEN_KEEPALIVE
void body_set_shape_polygon( int slot, float* vertsXY, int vertCount, float offsetX, float offsetY, float radius )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) || vertsXY == NULL || vertCount < 3 ||
		 vertCount > B2_MAX_POLYGON_VERTICES )
	{
		return;
	}
	destroy_slot_chain( slot );

	b2Vec2 points[B2_MAX_POLYGON_VERTICES];
	for ( int i = 0; i < vertCount; ++i )
	{
		points[i].x = vertsXY[i * 2] + offsetX;
		points[i].y = vertsXY[i * 2 + 1] + offsetY;
	}
	b2Hull hull = b2ComputeHull( points, vertCount );
	if ( hull.count < 3 )
	{
		return;
	}

	b2Polygon polygon = b2MakePolygon( &hull, radius > 0.0f ? radius : 0.0f );
	b2ShapeId shapeId = first_shape( bodyId );
	if ( B2_IS_NON_NULL( shapeId ) )
	{
		b2Shape_SetPolygon( shapeId, &polygon );
	}
	else
	{
		body_add_shape_polygon( slot, vertsXY, vertCount, offsetX, offsetY, radius );
		return;
	}

	b2Body_UpdateMassFromShapes( bodyId );
	g_slots[slot].shapeType = (uint8_t)b2_game_shape_polygon;
	int flags = g_slots[slot].bodyType == b2_game_static ? b2_game_meta_static : 0;
	write_meta( slot, b2_game_shape_polygon, 0.0f, 0.0f, flags );
}

EMSCRIPTEN_KEEPALIVE
void body_set_chain( int slot, float* xy, int count, int isLoop, float friction, float restitution,
					 uint32_t categoryBits, uint32_t maskBits, int groupIndex )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) || xy == NULL )
	{
		return;
	}

	if ( isLoop ? count < 3 : count < 4 )
	{
		return;
	}

	destroy_slot_chain( slot );
	destroy_loose_shapes( slot );

	b2Vec2* verts = (b2Vec2*)xy;
	b2Vec2 ghost1 = { 0 };
	b2Vec2 ghost2 = { 0 };
	const b2Vec2* points = verts;
	int pointCount = count;
	if ( !isLoop )
	{
		ghost1 = verts[0];
		ghost2 = verts[count - 1];
		points = verts + 1;
		pointCount = count - 2;
	}

	b2SurfaceMaterial material = b2DefaultSurfaceMaterial();
	material.friction = friction >= 0.0f ? friction : 0.0f;
	material.restitution = restitution;

	b2ChainDef def = b2DefaultChainDef();
	def.points = points;
	def.pointCount = pointCount;
	def.materials = &material;
	def.materialCount = 1;
	def.isLoop = isLoop != 0;
	def.ghost1 = ghost1;
	def.ghost2 = ghost2;
	def.filter.categoryBits = normalize_category_bits( categoryBits );
	def.filter.maskBits = body_mask_bits( maskBits );
	def.filter.groupIndex = groupIndex;
	def.enableSensorEvents = true;

	b2ChainId chainId = b2CreateChain( bodyId, &def );
	if ( !B2_IS_NON_NULL( chainId ) )
	{
		g_slots[slot].chainId = (b2ChainId){ 0 };
		g_slots[slot].shapeType = (uint8_t)b2_game_shape_none;
		int flags = g_slots[slot].bodyType == b2_game_static ? b2_game_meta_static : 0;
		write_meta( slot, b2_game_shape_none, 0.0f, 0.0f, flags );
		return;
	}

	for_each_shape( bodyId, enable_contact_events_cb, NULL );

	g_slots[slot].chainId = chainId;
	g_slots[slot].shapeType = (uint8_t)b2_game_shape_chain;
	int flags = g_slots[slot].bodyType == b2_game_static ? b2_game_meta_static : 0;
	write_meta( slot, b2_game_shape_chain, 0.0f, 0.0f, flags );
}

EMSCRIPTEN_KEEPALIVE
void body_clear_shapes( int slot )
{
	b2BodyId bodyId = slot_body( slot );
	if ( !B2_IS_NON_NULL( bodyId ) )
	{
		return;
	}

	destroy_slot_chain( slot );
	destroy_loose_shapes( slot );

	if ( g_slots[slot].bodyType == b2_game_dynamic )
	{
		b2MassData massData = { 1.0f, { 0.0f, 0.0f }, 1.0f };
		b2Body_SetMassData( bodyId, massData );
	}
	else
	{
		b2Body_UpdateMassFromShapes( bodyId );
	}

	g_slots[slot].shapeType = (uint8_t)b2_game_shape_none;
	int flags = g_slots[slot].bodyType == b2_game_static ? b2_game_meta_static : 0;
	write_meta( slot, b2_game_shape_none, 0.0f, 0.0f, flags );
}

EMSCRIPTEN_KEEPALIVE
int overlap_aabb_into( uint32_t worldPacked, float x0, float y0, float x1, float y1, uint32_t categoryBits,
					   uint32_t maskBits, int outByteOffset, int outCapacity )
{
	if ( outCapacity <= 0 || outByteOffset == 0 )
	{
		return 0;
	}

	b2WorldId worldId = unpack_world_id( worldPacked );
	int32_t* out = (int32_t*)(intptr_t)outByteOffset;
	OverlapCollectCtx ctx = { out, outCapacity, 0, overlap_begin() };

	b2AABB aabb = { { x0, y0 }, { x1, y1 } };
	b2QueryFilter filter = make_query_filter( categoryBits, maskBits );
	b2World_OverlapAABB( worldId, b2Pos_zero, aabb, filter, overlap_collect_callback, &ctx );
	write_event_header_count( b2_event_overlap_count, ctx.count );
	return ctx.count;
}

EMSCRIPTEN_KEEPALIVE
int overlap_aabb( uint32_t worldPacked, float x0, float y0, float x1, float y1, uint32_t categoryBits,
				  uint32_t maskBits )
{
	if ( g_query_slots == NULL )
	{
		return 0;
	}

	return overlap_aabb_into( worldPacked, x0, y0, x1, y1, categoryBits, maskBits,
							  (int)(uintptr_t)g_query_slots, MAX_QUERY_SLOTS );
}

EMSCRIPTEN_KEEPALIVE
int overlap_circle( uint32_t worldPacked, float cx, float cy, float radius, uint32_t categoryBits, uint32_t maskBits )
{
	b2WorldId worldId = unpack_world_id( worldPacked );
	if ( g_query_slots == NULL )
	{
		return 0;
	}

	OverlapCollectCtx ctx = { g_query_slots, MAX_QUERY_SLOTS, 0, overlap_begin() };
	b2Vec2 center = { cx, cy };
	b2ShapeProxy proxy = b2MakeProxy( &center, 1, radius );
	b2QueryFilter filter = make_query_filter( categoryBits, maskBits );
	b2World_OverlapShape( worldId, b2Pos_zero, &proxy, filter, overlap_collect_callback, &ctx );
	write_event_header_count( b2_event_overlap_count, ctx.count );
	return ctx.count;
}

EMSCRIPTEN_KEEPALIVE
int overlap_box( uint32_t worldPacked, float cx, float cy, float hx, float hy, float angle, uint32_t categoryBits,
				 uint32_t maskBits )
{
	b2WorldId worldId = unpack_world_id( worldPacked );
	if ( g_query_slots == NULL )
	{
		return 0;
	}

	OverlapCollectCtx ctx = { g_query_slots, MAX_QUERY_SLOTS, 0, overlap_begin() };
	b2Vec2 corners[4];
	b2Polygon box = b2MakeBox( hx, hy );
	b2Rot rot = b2MakeRot( angle );
	for ( int i = 0; i < 4; ++i )
	{
		corners[i] = b2RotateVector( rot, box.vertices[i] );
		corners[i].x += cx;
		corners[i].y += cy;
	}
	b2ShapeProxy proxy = b2MakeProxy( corners, 4, 0.0f );
	b2QueryFilter filter = make_query_filter( categoryBits, maskBits );
	b2World_OverlapShape( worldId, b2Pos_zero, &proxy, filter, overlap_collect_callback, &ctx );
	write_event_header_count( b2_event_overlap_count, ctx.count );
	return ctx.count;
}

EMSCRIPTEN_KEEPALIVE
int cast_ray_closest( uint32_t worldPacked, float ox, float oy, float dx, float dy, uint32_t categoryBits,
					  uint32_t maskBits )
{
	b2WorldId worldId = unpack_world_id( worldPacked );
	g_query_ray_count = 0;
	if ( g_query_hits == NULL )
	{
		write_event_header_count( b2_event_ray_hit_count, 0 );
		return 0;
	}

	b2QueryFilter filter = make_query_filter( categoryBits, maskBits );
	b2RayResult result = b2World_CastRayClosest( worldId, (b2Pos){ ox, oy }, (b2Vec2){ dx, dy }, filter );
	if ( !result.hit )
	{
		write_event_header_count( b2_event_ray_hit_count, 0 );
		return 0;
	}

	float* hit = g_query_hits;
	hit[0] = (float)slot_from_shape( result.shapeId );
	hit[1] = result.fraction;
	hit[2] = (float)result.point.x;
	hit[3] = (float)result.point.y;
	hit[4] = result.normal.x;
	hit[5] = result.normal.y;
	hit[6] = 0.0f;
	hit[7] = 0.0f;
	g_query_ray_count = 1;
	write_event_header_count( b2_event_ray_hit_count, 1 );
	return 1;
}

EMSCRIPTEN_KEEPALIVE
int cast_ray_all( uint32_t worldPacked, float ox, float oy, float dx, float dy, uint32_t categoryBits,
				  uint32_t maskBits )
{
	b2WorldId worldId = unpack_world_id( worldPacked );
	g_query_ray_count = 0;
	if ( g_query_hits == NULL )
	{
		write_event_header_count( b2_event_ray_hit_count, 0 );
		return 0;
	}

	b2QueryFilter filter = make_query_filter( categoryBits, maskBits );
	b2World_CastRay( worldId, (b2Pos){ ox, oy }, (b2Vec2){ dx, dy }, filter, ray_collect_callback, NULL );
	write_event_header_count( b2_event_ray_hit_count, g_query_ray_count );
	return g_query_ray_count;
}

EMSCRIPTEN_KEEPALIVE
float cast_mover( uint32_t worldPacked, float cx, float cy, float halfHeight, float radius, float dx, float dy,
				  uint32_t categoryBits, uint32_t maskBits )
{
	b2WorldId worldId = unpack_world_id( worldPacked );
	b2Capsule mover = { { cx, cy - halfHeight }, { cx, cy + halfHeight }, radius };
	b2QueryFilter filter = make_query_filter( categoryBits, maskBits );
	return b2World_CastMover( worldId, b2Pos_zero, &mover, (b2Vec2){ dx, dy }, filter );
}

EMSCRIPTEN_KEEPALIVE
int collide_mover( uint32_t worldPacked, float cx, float cy, float halfHeight, float radius, uint32_t categoryBits,
				   uint32_t maskBits )
{
	b2WorldId worldId = unpack_world_id( worldPacked );
	g_mover_plane_count = 0;
	if ( g_mover_planes == NULL )
	{
		write_event_header_count( b2_event_mover_plane_count, 0 );
		return 0;
	}

	b2Capsule mover = { { cx, cy - halfHeight }, { cx, cy + halfHeight }, radius };
	b2QueryFilter filter = make_query_filter( categoryBits, maskBits );
	b2World_CollideMover( worldId, b2Pos_zero, &mover, filter, mover_plane_callback, NULL );
	write_event_header_count( b2_event_mover_plane_count, g_mover_plane_count );
	return g_mover_plane_count;
}

EMSCRIPTEN_KEEPALIVE
int create_revolute_joint( uint32_t worldPacked, int slotA, int slotB, float anchorX, float anchorY, int enableLimit,
						   float lowerAngle, float upperAngle, int enableMotor, float motorSpeed, float maxMotorTorque )
{
	b2BodyId bodyA = slot_body( slotA );
	b2BodyId bodyB = slot_body( slotB );
	if ( !B2_IS_NON_NULL( bodyA ) || !B2_IS_NON_NULL( bodyB ) )
	{
		return -1;
	}

	b2RevoluteJointDef def = b2DefaultRevoluteJointDef();
	set_joint_anchors( &def.base, bodyA, bodyB, anchorX, anchorY );
	def.enableLimit = enableLimit != 0;
	def.lowerAngle = lowerAngle;
	def.upperAngle = upperAngle;
	def.enableMotor = enableMotor != 0;
	def.motorSpeed = motorSpeed;
	def.maxMotorTorque = maxMotorTorque;

	return store_joint_handle( b2CreateRevoluteJoint( unpack_world_id( worldPacked ), &def ) );
}

EMSCRIPTEN_KEEPALIVE
int create_distance_joint( uint32_t worldPacked, int slotA, int slotB, float anchorX, float anchorY, float length,
						   int enableSpring, float hertz, float dampingRatio )
{
	b2BodyId bodyA = slot_body( slotA );
	b2BodyId bodyB = slot_body( slotB );
	if ( !B2_IS_NON_NULL( bodyA ) || !B2_IS_NON_NULL( bodyB ) )
	{
		return -1;
	}

	b2DistanceJointDef def = b2DefaultDistanceJointDef();
	set_joint_anchors( &def.base, bodyA, bodyB, anchorX, anchorY );
	def.length = length;
	def.enableSpring = enableSpring != 0;
	def.hertz = hertz;
	def.dampingRatio = dampingRatio;

	return store_joint_handle( b2CreateDistanceJoint( unpack_world_id( worldPacked ), &def ) );
}

// WeedJS N-557. axisAngle is body A's. B's frame holds that axis in B's own space, so the two keep the turn they have
// between them now, as the weld does.
EMSCRIPTEN_KEEPALIVE
int create_prismatic_joint_local( uint32_t worldPacked, int slotA, int slotB, float lax, float lay, float lbx, float lby,
								  float axisAngle, int enableLimit, float lowerTranslation, float upperTranslation,
								  int enableMotor, float motorSpeed, float maxMotorForce )
{
	b2BodyId bodyA = slot_body( slotA );
	b2BodyId bodyB = slot_body( slotB );
	if ( !B2_IS_NON_NULL( bodyA ) || !B2_IS_NON_NULL( bodyB ) )
	{
		return -1;
	}

	b2PrismaticJointDef def = b2DefaultPrismaticJointDef();
	set_joint_local_anchors( &def.base, bodyA, bodyB, lax, lay, lbx, lby );
	capture_weld_relative_rotation( &def.base, bodyA, bodyB );
	def.base.localFrameA.q = b2MakeRot( axisAngle );
	def.base.localFrameB.q = b2MulRot( def.base.localFrameB.q, def.base.localFrameA.q );
	def.enableLimit = enableLimit != 0;
	def.lowerTranslation = lowerTranslation;
	def.upperTranslation = upperTranslation;
	def.enableMotor = enableMotor != 0;
	def.motorSpeed = motorSpeed;
	def.maxMotorForce = maxMotorForce;

	return store_joint_handle( b2CreatePrismaticJoint( unpack_world_id( worldPacked ), &def ) );
}

EMSCRIPTEN_KEEPALIVE
int create_weld_joint( uint32_t worldPacked, int slotA, int slotB, float anchorX, float anchorY, float linearHertz,
						 float angularHertz, float linearDampingRatio, float angularDampingRatio )
{
	b2BodyId bodyA = slot_body( slotA );
	b2BodyId bodyB = slot_body( slotB );
	if ( !B2_IS_NON_NULL( bodyA ) || !B2_IS_NON_NULL( bodyB ) )
	{
		return -1;
	}
	if ( B2_ID_EQUALS( bodyA, bodyB ) )
	{
		return -1;
	}

	b2WeldJointDef def = b2DefaultWeldJointDef();
	set_joint_anchors( &def.base, bodyA, bodyB, anchorX, anchorY );
	capture_weld_relative_rotation( &def.base, bodyA, bodyB );
	def.linearHertz = linearHertz;
	def.angularHertz = angularHertz;
	def.linearDampingRatio = linearDampingRatio;
	def.angularDampingRatio = angularDampingRatio;

	return store_joint_handle( b2CreateWeldJoint( unpack_world_id( worldPacked ), &def ) );
}

EMSCRIPTEN_KEEPALIVE
int create_distance_joint_local( uint32_t worldPacked, int slotA, int slotB, float lax, float lay, float lbx,
								 float lby, float length, int enableSpring, float hertz, float dampingRatio )
{
	b2BodyId bodyA = slot_body( slotA );
	b2BodyId bodyB = slot_body( slotB );
	if ( !B2_IS_NON_NULL( bodyA ) || !B2_IS_NON_NULL( bodyB ) )
	{
		return -1;
	}
	if ( B2_ID_EQUALS( bodyA, bodyB ) )
	{
		return -1;
	}
	if ( !( length > 0.0f ) || length != length )
	{
		length = 1.0f;
	}

	b2DistanceJointDef def = b2DefaultDistanceJointDef();
	set_joint_local_anchors( &def.base, bodyA, bodyB, lax, lay, lbx, lby );
	def.length = length;
	def.enableSpring = enableSpring != 0;
	def.hertz = hertz;
	def.dampingRatio = dampingRatio;

	return store_joint_handle( b2CreateDistanceJoint( unpack_world_id( worldPacked ), &def ) );
}

EMSCRIPTEN_KEEPALIVE
int create_revolute_joint_local( uint32_t worldPacked, int slotA, int slotB, float lax, float lay, float lbx,
								 float lby, int enableLimit, float lowerAngle, float upperAngle, int enableMotor,
								 float motorSpeed, float maxMotorTorque )
{
	b2BodyId bodyA = slot_body( slotA );
	b2BodyId bodyB = slot_body( slotB );
	if ( !B2_IS_NON_NULL( bodyA ) || !B2_IS_NON_NULL( bodyB ) )
	{
		return -1;
	}

	b2RevoluteJointDef def = b2DefaultRevoluteJointDef();
	set_joint_local_anchors( &def.base, bodyA, bodyB, lax, lay, lbx, lby );
	def.enableLimit = enableLimit != 0;
	def.lowerAngle = lowerAngle;
	def.upperAngle = upperAngle;
	def.enableMotor = enableMotor != 0;
	def.motorSpeed = motorSpeed;
	def.maxMotorTorque = maxMotorTorque;

	return store_joint_handle( b2CreateRevoluteJoint( unpack_world_id( worldPacked ), &def ) );
}

EMSCRIPTEN_KEEPALIVE
int create_weld_joint_local( uint32_t worldPacked, int slotA, int slotB, float lax, float lay, float lbx, float lby,
							 float linearHertz, float angularHertz, float linearDampingRatio,
							 float angularDampingRatio )
{
	b2BodyId bodyA = slot_body( slotA );
	b2BodyId bodyB = slot_body( slotB );
	if ( !B2_IS_NON_NULL( bodyA ) || !B2_IS_NON_NULL( bodyB ) )
	{
		return -1;
	}
	if ( B2_ID_EQUALS( bodyA, bodyB ) )
	{
		return -1;
	}

	b2WeldJointDef def = b2DefaultWeldJointDef();
	set_joint_local_anchors( &def.base, bodyA, bodyB, lax, lay, lbx, lby );
	capture_weld_relative_rotation( &def.base, bodyA, bodyB );
	def.linearHertz = linearHertz;
	def.angularHertz = angularHertz;
	def.linearDampingRatio = linearDampingRatio;
	def.angularDampingRatio = angularDampingRatio;

	return store_joint_handle( b2CreateWeldJoint( unpack_world_id( worldPacked ), &def ) );
}

/* WeedJS N-558: Joint.update on the live joint, which keeps its impulses. JS calls these when a value changed, so the
   bodies wake. The fields are written here and not through b2RevoluteJoint_SetLimits and its like: each of those brings
   Box2D's replay recorder into the module (15 KB for the twelve). */
static b2JointSim* wake_joint( int handle )
{
	if ( handle < 0 || handle >= g_joint_capacity || !g_joints[handle].active || !b2Joint_IsValid( g_joints[handle].id ) )
	{
		return NULL;
	}
	b2JointId jointId = g_joints[handle].id;
	b2World* world = b2GetWorld( jointId.world0 );
	b2Joint* joint = b2GetJointFullId( world, jointId );
	b2WakeBody( world, b2Array_Get( world->bodies, joint->edges[0].bodyId ) );
	b2WakeBody( world, b2Array_Get( world->bodies, joint->edges[1].bodyId ) );
	// Waking moves the joint's sim to the awake set: looked up after.
	return b2GetJointSim( world, joint );
}

/* The limits and the motor of a hinge or a slider. */
EMSCRIPTEN_KEEPALIVE
void update_motor_joint( int handle, int enableLimit, float lower, float upper, int enableMotor, float motorSpeed,
						 float maxMotor )
{
	b2JointSim* sim = wake_joint( handle );
	if ( sim == NULL )
	{
		return;
	}
	if ( sim->type == b2_prismaticJoint )
	{
		b2PrismaticJoint* joint = &sim->prismaticJoint;
		if ( joint->enableLimit != ( enableLimit != 0 ) )
		{
			joint->enableLimit = enableLimit != 0;
			joint->lowerImpulse = 0.0f;
			joint->upperImpulse = 0.0f;
		}
		if ( joint->enableMotor != ( enableMotor != 0 ) )
		{
			joint->enableMotor = enableMotor != 0;
			joint->motorImpulse = 0.0f;
		}
		joint->lowerTranslation = b2MinFloat( lower, upper );
		joint->upperTranslation = b2MaxFloat( lower, upper );
		joint->motorSpeed = motorSpeed;
		joint->maxMotorForce = maxMotor;
	}
	else if ( sim->type == b2_revoluteJoint )
	{
		b2RevoluteJoint* joint = &sim->revoluteJoint;
		if ( joint->enableLimit != ( enableLimit != 0 ) )
		{
			joint->enableLimit = enableLimit != 0;
			joint->lowerImpulse = 0.0f;
			joint->upperImpulse = 0.0f;
		}
		if ( joint->enableMotor != ( enableMotor != 0 ) )
		{
			joint->enableMotor = enableMotor != 0;
			joint->motorImpulse = 0.0f;
		}
		joint->lowerAngle = b2ClampFloat( b2MinFloat( lower, upper ), -0.99f * B2_PI, 0.99f * B2_PI );
		joint->upperAngle = b2ClampFloat( b2MaxFloat( lower, upper ), -0.99f * B2_PI, 0.99f * B2_PI );
		joint->motorSpeed = motorSpeed;
		joint->maxMotorTorque = maxMotor;
	}
}

EMSCRIPTEN_KEEPALIVE
void update_distance_joint( int handle, float length, int enableSpring, float hertz, float dampingRatio )
{
	b2JointSim* sim = wake_joint( handle );
	if ( sim == NULL || sim->type != b2_distanceJoint )
	{
		return;
	}
	b2DistanceJoint* joint = &sim->distanceJoint;
	joint->length = b2ClampFloat( length, B2_LINEAR_SLOP, B2_HUGE );
	joint->enableSpring = enableSpring != 0;
	joint->hertz = hertz;
	joint->dampingRatio = dampingRatio;
	joint->impulse = 0.0f;
	joint->lowerImpulse = 0.0f;
	joint->upperImpulse = 0.0f;
}

EMSCRIPTEN_KEEPALIVE
void update_weld_joint( int handle, float linearHertz, float angularHertz, float linearDampingRatio,
						float angularDampingRatio )
{
	b2JointSim* sim = wake_joint( handle );
	if ( sim == NULL || sim->type != b2_weldJoint )
	{
		return;
	}
	sim->weldJoint.linearHertz = linearHertz;
	sim->weldJoint.angularHertz = angularHertz;
	sim->weldJoint.linearDampingRatio = linearDampingRatio;
	sim->weldJoint.angularDampingRatio = angularDampingRatio;
}

EMSCRIPTEN_KEEPALIVE
void destroy_joint( int handle )
{
	if ( handle < 0 || handle >= g_joint_capacity || !g_joints[handle].active )
	{
		return;
	}

	b2JointId jointId = g_joints[handle].id;
	if ( b2Joint_IsValid( jointId ) )
	{
		b2DestroyJoint( jointId );
	}
	drop_wrapper_joint( handle );
}

EMSCRIPTEN_KEEPALIVE
int get_joint_count( void )
{
	return g_joint_high_water;
}

/* WeedJS E-325: the crowd harness (wasm/tests/crowd_harness, weed mode) defines WEED_STEP_TIMERS and includes this
   file, to time step_world's serial passes around b2World_Step apart: [0] the sleep paint, [1] the moved-body export
   (milliseconds, summed over the steps). A build without it reads no clock for them. */
#if defined( WEED_STEP_TIMERS )
static double g_weed_step_ms[2];
#define WEED_STEP_TIMED( k, call )                                                                                     \
	do                                                                                                                 \
	{                                                                                                                  \
		double weedT0 = emscripten_get_now();                                                                          \
		call;                                                                                                          \
		g_weed_step_ms[k] += emscripten_get_now() - weedT0;                                                            \
	}                                                                                                                  \
	while ( 0 )
#else
#define WEED_STEP_TIMED( k, call ) call
#endif

EMSCRIPTEN_KEEPALIVE
void step_world( uint32_t worldPacked, float timeStep, int subStepCount )
{
	b2WorldId worldId = unpack_world_id( worldPacked );
	clear_event_counts();
	// Weed SoA sleep paint: assume asleep, clear on export. Skip when Box2D sleep is off
	// so RigidBody.sleeping matches b2World_EnableSleeping(false).
	if ( b2World_IsSleepingEnabled( worldId ) )
	{
		WEED_STEP_TIMED( 0, mark_active_dynamics_sleeping() );
	}
	b2World_Step( worldId, timeStep, subStepCount );
	// E-288: a step whose solver did not run (nothing awake) leaves no binding for the next one.
	b2TakeWeedAccelerations();
	g_liquidfun_step_ms = 0.0f;
	if ( g_particles != NULL )
	{
		double t0 = emscripten_get_now();
		lfParticleSystem_Step( g_particles, timeStep, g_particle_sub_steps );
		g_particle_count_value = lfParticleSystem_GetParticleCount( g_particles );
		g_liquidfun_step_ms = (float)( emscripten_get_now() - t0 );
	}
	export_contact_events( worldId );
	export_sensor_events( worldId );
	export_joint_events( worldId );
	WEED_STEP_TIMED( 1, export_body_move_events( worldId ) );
	export_profile_and_counters( worldId );
	export_all_joints();
}

/* WeedJS prime (SST-15): the pair update, the narrow phase and the sensors of a step, with no solver and no time
   (b2World_Step with dt 0 skips b2Solve), so the bodies made before the start have their contacts and first manifolds
   before the first step: in that step every contact was new (Predator by night's first step 46 ms warm, 87 ms cold;
   later ones 10-15). The contact and sensor events go out, so the begin-touch events of bodies spawned touching reach
   the game once; the step after reports only what changes from here.
   Left to the next step_world: the sleep paint (no move event would clear it here), the bound accelerations (only the
   solver takes them), LiquidFun, the moved bodies, the joints, the profile. A dt-0 step advances no step index, no
   sleep timer and no awake reorder. The contacts it makes recycle in the next step (their poses have not moved), so
   that step's manifold separations differ from fresh ones by rounding. */
EMSCRIPTEN_KEEPALIVE
void collide_world( uint32_t worldPacked )
{
	b2WorldId worldId = unpack_world_id( worldPacked );
	clear_event_counts();
	b2World_Step( worldId, 0.0f, 1 );
	export_contact_events( worldId );
	export_sensor_events( worldId );
}

EMSCRIPTEN_KEEPALIVE
int get_state_byte_offset( void )
{
	return g_state_buffer == NULL ? 0 : (int)( (uintptr_t)g_state_buffer );
}

EMSCRIPTEN_KEEPALIVE
int get_sleeping_byte_offset( void )
{
	return g_sleeping_buffer == NULL ? 0 : (int)( (uintptr_t)g_sleeping_buffer );
}

/* WeedJS E-327: the rotation stamps (get_rotation_stamp_count words, one per 1 << get_rotation_block_shift slots) and the
   epoch word they take; 0 when not bound. */
EMSCRIPTEN_KEEPALIVE
int get_rotation_stamps_byte_offset( void )
{
	return g_rotation_stamps == NULL ? 0 : (int)( (uintptr_t)g_rotation_stamps );
}

EMSCRIPTEN_KEEPALIVE
int get_rotation_stamp_count( void )
{
	return g_rotation_stamps == NULL ? 0 : g_rotation_stamp_count;
}

EMSCRIPTEN_KEEPALIVE
int get_rotation_epoch_byte_offset( void )
{
	return g_rotation_epoch == NULL ? 0 : (int)( (uintptr_t)g_rotation_epoch );
}

EMSCRIPTEN_KEEPALIVE
int get_rotation_block_shift( void )
{
	return B2_WEED_ROTATION_BLOCK_SHIFT;
}

EMSCRIPTEN_KEEPALIVE
int get_meta_byte_offset( void )
{
	return g_meta_buffer == NULL ? 0 : (int)( (uintptr_t)g_meta_buffer );
}

EMSCRIPTEN_KEEPALIVE
int get_body_capacity( void )
{
	return g_capacity;
}

EMSCRIPTEN_KEEPALIVE
int get_max_body_slots( void )
{
	return MAX_BODIES;
}

EMSCRIPTEN_KEEPALIVE
int get_slot_count( void )
{
	return g_slot_high_water;
}

EMSCRIPTEN_KEEPALIVE
int get_state_channel_offset( int channel )
{
	if ( g_state_buffer == NULL || channel < 0 || channel >= B2_STATE_EXPORT_CHANNELS )
	{
		return 0;
	}

	return channel * g_capacity;
}

EMSCRIPTEN_KEEPALIVE
int get_meta_float_stride( void )
{
	return META_FLOATS;
}

EMSCRIPTEN_KEEPALIVE
int get_state_region_bytes( void )
{
	return g_capacity * B2_STATE_EXPORT_CHANNELS * (int)sizeof( float );
}

EMSCRIPTEN_KEEPALIVE
int get_meta_region_bytes( void )
{
	return g_capacity * META_FLOATS * (int)sizeof( float );
}

EMSCRIPTEN_KEEPALIVE
int get_joint_byte_offset( void )
{
	return g_joint_buffer == NULL ? 0 : (int)( (uintptr_t)g_joint_buffer );
}

EMSCRIPTEN_KEEPALIVE
int get_joint_float_stride( void )
{
	return JOINT_FLOATS;
}

EMSCRIPTEN_KEEPALIVE
int get_joint_region_bytes( void )
{
	return g_joint_capacity * JOINT_FLOATS * (int)sizeof( float );
}

EMSCRIPTEN_KEEPALIVE
int get_joint_capacity( void )
{
	return g_joint_capacity;
}

EMSCRIPTEN_KEEPALIVE
int get_query_slots_byte_offset( void )
{
	return g_query_slots == NULL ? 0 : (int)( (uintptr_t)g_query_slots );
}

EMSCRIPTEN_KEEPALIVE
int get_query_hits_byte_offset( void )
{
	return g_query_hits == NULL ? 0 : (int)( (uintptr_t)g_query_hits );
}

EMSCRIPTEN_KEEPALIVE
int get_event_header_byte_offset( void )
{
	return g_event_header == NULL ? 0 : (int)( (uintptr_t)g_event_header );
}

EMSCRIPTEN_KEEPALIVE
int get_contact_begin_byte_offset( void )
{
	return g_contact_begin == NULL ? 0 : (int)( (uintptr_t)g_contact_begin );
}

EMSCRIPTEN_KEEPALIVE
int get_contact_end_byte_offset( void )
{
	return g_contact_end == NULL ? 0 : (int)( (uintptr_t)g_contact_end );
}

EMSCRIPTEN_KEEPALIVE
int get_contact_hit_byte_offset( void )
{
	return g_contact_hit == NULL ? 0 : (int)( (uintptr_t)g_contact_hit );
}

EMSCRIPTEN_KEEPALIVE
int get_sensor_begin_byte_offset( void )
{
	return g_sensor_begin == NULL ? 0 : (int)( (uintptr_t)g_sensor_begin );
}

EMSCRIPTEN_KEEPALIVE
int get_sensor_end_byte_offset( void )
{
	return g_sensor_end == NULL ? 0 : (int)( (uintptr_t)g_sensor_end );
}

EMSCRIPTEN_KEEPALIVE
int get_joint_events_byte_offset( void )
{
	return g_joint_events == NULL ? 0 : (int)( (uintptr_t)g_joint_events );
}

/* WeedJS N-476: the joint event buffer's room now; like the contact buffers it grows with the steps' events and moves
   with the event header's buffer generation (word 11). 0 before bind_game_buffers. */
EMSCRIPTEN_KEEPALIVE
int get_joint_event_capacity( void )
{
	return g_joint_event_capacity;
}

EMSCRIPTEN_KEEPALIVE
int get_mover_planes_byte_offset( void )
{
	return g_mover_planes == NULL ? 0 : (int)( (uintptr_t)g_mover_planes );
}

EMSCRIPTEN_KEEPALIVE
int get_query_capacity( void )
{
	return MAX_QUERY_SLOTS;
}

EMSCRIPTEN_KEEPALIVE
int get_ray_hit_capacity( void )
{
	return MAX_RAY_HITS;
}

EMSCRIPTEN_KEEPALIVE
int get_query_hit_float_stride( void )
{
	return QUERY_HIT_FLOATS;
}

/* WeedJS N-474: the event buffers' room now; it grows with the steps' events, and the event header's buffer generation
   (word 11) changes whenever a buffer moves. 0 before bind_game_buffers. */
EMSCRIPTEN_KEEPALIVE
int get_contact_event_capacity( void )
{
	return g_contact_event_capacity;
}

EMSCRIPTEN_KEEPALIVE
int get_sensor_event_capacity( void )
{
	return g_sensor_event_capacity;
}

EMSCRIPTEN_KEEPALIVE
int get_contact_hit_capacity( void )
{
	return g_contact_hit_capacity;
}

EMSCRIPTEN_KEEPALIVE
int get_mover_plane_capacity( void )
{
	return MAX_MOVER_PLANES;
}

EMSCRIPTEN_KEEPALIVE
int get_mover_plane_float_stride( void )
{
	return MOVER_PLANE_FLOATS;
}

EMSCRIPTEN_KEEPALIVE
int get_event_header_int_count( void )
{
	return EVENT_HEADER_INTS;
}

EMSCRIPTEN_KEEPALIVE
int get_contact_pair_int_stride( void )
{
	return CONTACT_PAIR_INTS;
}

EMSCRIPTEN_KEEPALIVE
int get_body_move_count( void )
{
	return g_body_move_count;
}

EMSCRIPTEN_KEEPALIVE
int get_body_move_byte_offset( void )
{
	return g_body_moved == NULL ? 0 : (int)( (uintptr_t)g_body_moved );
}

EMSCRIPTEN_KEEPALIVE
int get_body_fell_asleep_byte_offset( void )
{
	return g_body_fell_asleep == NULL ? 0 : (int)( (uintptr_t)g_body_fell_asleep );
}

EMSCRIPTEN_KEEPALIVE
int get_body_move_capacity( void )
{
	return g_capacity;
}

EMSCRIPTEN_KEEPALIVE
int get_awake_body_count( uint32_t worldPacked )
{
	return b2World_GetAwakeBodyCount( unpack_world_id( worldPacked ) );
}

EMSCRIPTEN_KEEPALIVE
int get_profile_byte_offset( void )
{
	return (int)( (uintptr_t)g_profile );
}

EMSCRIPTEN_KEEPALIVE
int get_profile_float_count( void )
{
	return 5;
}

EMSCRIPTEN_KEEPALIVE
int get_counters_byte_offset( void )
{
	return (int)( (uintptr_t)g_counters );
}

EMSCRIPTEN_KEEPALIVE
int get_counters_int_count( void )
{
	return 7;
}

EMSCRIPTEN_KEEPALIVE
int create_particle_system( uint32_t worldPacked, float radius, float density, int maxParticles, int strictContactCheck )
{
	if ( g_particles != NULL )
	{
		lfParticleSystem_Destroy( g_particles );
		g_particles = NULL;
		g_particle_capacity = 0;
		g_particle_count_value = 0;
	}
	if ( maxParticles <= 0 || maxParticles > MAX_PARTICLES )
	{
		return 0;
	}
	lfParticleSystemDef def = lfDefaultParticleSystemDef();
	def.radius = radius;
	def.density = density;
	def.maxParticles = maxParticles;
	def.growable = false;
	def.strictContactCheck = strictContactCheck != 0;
	g_particles = lfParticleSystem_Create( unpack_world_id( worldPacked ), &def );
	if ( g_particles == NULL )
	{
		return 0;
	}
	g_particle_capacity = lfParticleSystem_GetCapacity( g_particles );
	g_particle_count_value = lfParticleSystem_GetParticleCount( g_particles );
	return 1;
}

EMSCRIPTEN_KEEPALIVE
void destroy_particle_system( void )
{
	if ( g_particles != NULL )
	{
		lfParticleSystem_Destroy( g_particles );
		g_particles = NULL;
	}
	g_particle_capacity = 0;
	g_particle_count_value = 0;
	g_liquidfun_step_ms = 0.0f;
}

EMSCRIPTEN_KEEPALIVE
int create_particle_box( float x0, float y0, float x1, float y1, float spacing, uint32_t flags )
{
	if ( g_particles == NULL )
	{
		return 0;
	}
	b2AABB box = { { x0, y0 }, { x1, y1 } };
	int n = lfParticleSystem_CreateParticleBox( g_particles, box, spacing, flags, ( b2Vec2 ){ 0.0f, 0.0f } );
	g_particle_count_value = lfParticleSystem_GetParticleCount( g_particles );
	return n;
}

EMSCRIPTEN_KEEPALIVE
int create_particle_group_box( float x0, float y0, float x1, float y1, float spacing, uint32_t flags, float strength,
								float lifetimeMinSec, float lifetimeMaxSec, int fadeToAlpha0, float viscousScale,
								int trackGroup, uint32_t groupFlags, float vx, float vy, float omega,
								uint32_t userData, uint32_t color )
{
	if ( g_particles == NULL )
	{
		return LF_NULL_PARTICLE_GROUP;
	}
	lfParticleGroupDef def = lfDefaultParticleGroupDef();
	def.flags = flags;
	def.groupFlags = groupFlags;
	def.box = ( b2AABB ){ { x0, y0 }, { x1, y1 } };
	def.spacing = spacing;
	def.strength = strength;
	def.lifetimeMin = lifetimeMinSec;
	def.lifetimeMax = lifetimeMaxSec;
	def.fadeToAlpha0 = fadeToAlpha0;
	def.viscousScale = viscousScale > 0.0f ? viscousScale : 1.0f;
	def.trackGroup = trackGroup;
	// Trailing f32: omitted JS args are NaN. lfSanitizeFinite in CreateParticle/InitGroup.
	def.linearVelocity = ( b2Vec2 ){ vx, vy };
	def.angularVelocity = omega;
	def.userData = userData;
	def.color = color;
	lfParticleGroupId id = lfParticleSystem_CreateParticleGroupBox( g_particles, &def );
	g_particle_count_value = lfParticleSystem_GetParticleCount( g_particles );
	return (int)id;
}

EMSCRIPTEN_KEEPALIVE
int create_particle_group_circle( float cx, float cy, float radius, float spacing, uint32_t flags, float strength,
								   float lifetimeMinSec, float lifetimeMaxSec, int fadeToAlpha0, float viscousScale,
								   int trackGroup, uint32_t groupFlags, float vx, float vy, float omega,
								   uint32_t userData, uint32_t color )
{
	if ( g_particles == NULL )
	{
		return LF_NULL_PARTICLE_GROUP;
	}
	lfParticleGroupDef def = lfDefaultParticleGroupDef();
	def.flags = flags;
	def.groupFlags = groupFlags;
	def.position = ( b2Vec2 ){ cx, cy };
	def.radius = radius;
	def.spacing = spacing;
	def.strength = strength;
	def.lifetimeMin = lifetimeMinSec;
	def.lifetimeMax = lifetimeMaxSec;
	def.fadeToAlpha0 = fadeToAlpha0;
	def.viscousScale = viscousScale > 0.0f ? viscousScale : 1.0f;
	def.trackGroup = trackGroup;
	def.linearVelocity = ( b2Vec2 ){ vx, vy };
	def.angularVelocity = omega;
	def.userData = userData;
	def.color = color;
	lfParticleGroupId id = lfParticleSystem_CreateParticleGroupCircle( g_particles, &def );
	g_particle_count_value = lfParticleSystem_GetParticleCount( g_particles );
	return (int)id;
}

EMSCRIPTEN_KEEPALIVE
void destroy_particle_group( int groupId )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_DestroyParticleGroup( g_particles, (lfParticleGroupId)groupId );
}

EMSCRIPTEN_KEEPALIVE
void set_particle_sub_steps( int n )
{
	g_particle_sub_steps = n < 1 ? 1 : n;
}

EMSCRIPTEN_KEEPALIVE
void set_particle_tuning( float dampingStrength, float pressureStrength, float viscousStrength, float tensileStrength,
						  float powderStrength, float springStrength, float staticPressureStrength,
						  float staticPressureRelaxation, int staticPressureIterations )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_SetTuning( g_particles, dampingStrength, pressureStrength, viscousStrength, tensileStrength,
								powderStrength, springStrength, staticPressureStrength, staticPressureRelaxation,
								staticPressureIterations );
}

EMSCRIPTEN_KEEPALIVE
void set_group_viscous_scale( int groupId, float scale )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_SetGroupViscousScale( g_particles, (lfParticleGroupId)groupId, scale );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_group_slot_count( void )
{
	return g_particles == NULL ? 0 : lfParticleSystem_GetGroupSlotCount( g_particles );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_group_alive( int groupId )
{
	return g_particles == NULL ? 0 : lfParticleSystem_IsGroupAlive( g_particles, (lfParticleGroupId)groupId );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_group_particle_count( int groupId )
{
	return g_particles == NULL ? 0 : lfParticleSystem_GetGroupParticleCount( g_particles, (lfParticleGroupId)groupId );
}

EMSCRIPTEN_KEEPALIVE
float get_particle_group_center_x( int groupId )
{
	if ( g_particles == NULL )
	{
		return 0.0f;
	}
	return lfParticleSystem_GetGroupCenter( g_particles, (lfParticleGroupId)groupId ).x;
}

EMSCRIPTEN_KEEPALIVE
float get_particle_group_center_y( int groupId )
{
	if ( g_particles == NULL )
	{
		return 0.0f;
	}
	return lfParticleSystem_GetGroupCenter( g_particles, (lfParticleGroupId)groupId ).y;
}

EMSCRIPTEN_KEEPALIVE
float get_particle_group_vx( int groupId )
{
	if ( g_particles == NULL )
	{
		return 0.0f;
	}
	return lfParticleSystem_GetGroupLinearVelocity( g_particles, (lfParticleGroupId)groupId ).x;
}

EMSCRIPTEN_KEEPALIVE
float get_particle_group_vy( int groupId )
{
	if ( g_particles == NULL )
	{
		return 0.0f;
	}
	return lfParticleSystem_GetGroupLinearVelocity( g_particles, (lfParticleGroupId)groupId ).y;
}

EMSCRIPTEN_KEEPALIVE
float get_particle_group_angular_velocity( int groupId )
{
	return g_particles == NULL
			   ? 0.0f
			   : lfParticleSystem_GetGroupAngularVelocity( g_particles, (lfParticleGroupId)groupId );
}

EMSCRIPTEN_KEEPALIVE
float get_particle_group_angle( int groupId )
{
	return g_particles == NULL ? 0.0f : lfParticleSystem_GetGroupAngle( g_particles, (lfParticleGroupId)groupId );
}

EMSCRIPTEN_KEEPALIVE
float get_particle_group_viscous_scale( int groupId )
{
	return g_particles == NULL ? 1.0f
							  : lfParticleSystem_GetGroupViscousScale( g_particles, (lfParticleGroupId)groupId );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_group_first_index( int groupId )
{
	return g_particles == NULL ? 0 : lfParticleSystem_GetGroupFirstIndex( g_particles, (lfParticleGroupId)groupId );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_group_last_index( int groupId )
{
	return g_particles == NULL ? 0 : lfParticleSystem_GetGroupLastIndex( g_particles, (lfParticleGroupId)groupId );
}

EMSCRIPTEN_KEEPALIVE
uint32_t get_particle_group_flags( int groupId )
{
	return g_particles == NULL ? 0u : lfParticleSystem_GetGroupFlags( g_particles, (lfParticleGroupId)groupId );
}

EMSCRIPTEN_KEEPALIVE
void join_particle_groups( int groupA, int groupB )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_JoinParticleGroups( g_particles, (lfParticleGroupId)groupA, (lfParticleGroupId)groupB );
	g_particle_count_value = lfParticleSystem_GetParticleCount( g_particles );
}

EMSCRIPTEN_KEEPALIVE
void split_particle_group( int groupId )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_SplitParticleGroup( g_particles, (lfParticleGroupId)groupId );
	g_particle_count_value = lfParticleSystem_GetParticleCount( g_particles );
}

EMSCRIPTEN_KEEPALIVE
void particle_apply_force( int index, float fx, float fy )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_ParticleApplyForce( g_particles, index, ( b2Vec2 ){ fx, fy } );
}

EMSCRIPTEN_KEEPALIVE
void particle_apply_linear_impulse( int index, float ix, float iy )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_ParticleApplyLinearImpulse( g_particles, index, ( b2Vec2 ){ ix, iy } );
}

EMSCRIPTEN_KEEPALIVE
void particle_group_apply_force( int groupId, float fx, float fy )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_GroupApplyForce( g_particles, (lfParticleGroupId)groupId, ( b2Vec2 ){ fx, fy } );
}

EMSCRIPTEN_KEEPALIVE
void particle_group_apply_linear_impulse( int groupId, float ix, float iy )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_GroupApplyLinearImpulse( g_particles, (lfParticleGroupId)groupId, ( b2Vec2 ){ ix, iy } );
}

#define MAX_PARTICLE_QUERY_HITS 4096
static int g_particle_query_hits[MAX_PARTICLE_QUERY_HITS];
static int g_particle_query_hit_count = 0;

EMSCRIPTEN_KEEPALIVE
int particle_query_aabb( float x0, float y0, float x1, float y1 )
{
	if ( g_particles == NULL )
	{
		g_particle_query_hit_count = 0;
		return 0;
	}
	b2AABB aabb = { { x0, y0 }, { x1, y1 } };
	g_particle_query_hit_count =
		lfParticleSystem_QueryAABB( g_particles, aabb, g_particle_query_hits, MAX_PARTICLE_QUERY_HITS );
	return g_particle_query_hit_count;
}

EMSCRIPTEN_KEEPALIVE
int particle_ray_cast( float x1, float y1, float x2, float y2 )
{
	if ( g_particles == NULL )
	{
		g_particle_query_hit_count = 0;
		return 0;
	}
	g_particle_query_hit_count = lfParticleSystem_RayCast( g_particles, ( b2Vec2 ){ x1, y1 }, ( b2Vec2 ){ x2, y2 },
														   g_particle_query_hits, MAX_PARTICLE_QUERY_HITS );
	return g_particle_query_hit_count;
}

EMSCRIPTEN_KEEPALIVE
int get_particle_query_hit( int i )
{
	if ( i < 0 || i >= g_particle_query_hit_count )
	{
		return -1;
	}
	return g_particle_query_hits[i];
}

EMSCRIPTEN_KEEPALIVE
int get_particle_query_hits_byte_offset( void )
{
	return (int)( (uintptr_t)g_particle_query_hits );
}

#define LF_SYNC_MAX_GROUPS 256

typedef struct LfSyncGroupsSoa
{
	int32_t id[LF_SYNC_MAX_GROUPS];
	int32_t particleCount[LF_SYNC_MAX_GROUPS];
	int32_t firstIndex[LF_SYNC_MAX_GROUPS];
	int32_t lastIndex[LF_SYNC_MAX_GROUPS];
	float viscousScale[LF_SYNC_MAX_GROUPS];
	float x[LF_SYNC_MAX_GROUPS];
	float y[LF_SYNC_MAX_GROUPS];
	float vx[LF_SYNC_MAX_GROUPS];
	float vy[LF_SYNC_MAX_GROUPS];
	float angularVelocity[LF_SYNC_MAX_GROUPS];
		float angle[LF_SYNC_MAX_GROUPS];
	uint32_t groupFlags[LF_SYNC_MAX_GROUPS];
} LfSyncGroupsSoa;

static LfSyncGroupsSoa g_lf_sync_groups;

EMSCRIPTEN_KEEPALIVE
int get_sync_particle_groups_max( void )
{
	return LF_SYNC_MAX_GROUPS;
}

EMSCRIPTEN_KEEPALIVE
int get_sync_particle_groups_byte_offset( void )
{
	return (int)( (uintptr_t)&g_lf_sync_groups );
}

EMSCRIPTEN_KEEPALIVE
int sync_active_particle_groups( int maxGroups )
{
	int cap = maxGroups;
	if ( cap > LF_SYNC_MAX_GROUPS )
	{
		cap = LF_SYNC_MAX_GROUPS;
	}
	if ( cap <= 0 || g_particles == NULL )
	{
		return 0;
	}
	return lfParticleSystem_SyncActiveGroups(
		g_particles, g_lf_sync_groups.id, g_lf_sync_groups.particleCount, g_lf_sync_groups.firstIndex,
		g_lf_sync_groups.lastIndex, g_lf_sync_groups.viscousScale, g_lf_sync_groups.x, g_lf_sync_groups.y,
		g_lf_sync_groups.vx, g_lf_sync_groups.vy, g_lf_sync_groups.angularVelocity, g_lf_sync_groups.angle,
		g_lf_sync_groups.groupFlags, cap );
}

EMSCRIPTEN_KEEPALIVE
void cull_particles_outside_bounds( float xMin, float yMin, float xMax, float yMax )
{
	if ( g_particles == NULL )
	{
		return;
	}
	int count = g_particle_count_value;
	if ( count <= 0 )
	{
		return;
	}
	const float* x = lfParticleSystem_GetPositionXBuffer( g_particles );
	const float* y = lfParticleSystem_GetPositionYBuffer( g_particles );
	uint32_t* flags = (uint32_t*)lfParticleSystem_GetFlagsBuffer( g_particles );
	if ( x == NULL || y == NULL || flags == NULL )
	{
		return;
	}
	int i = 0;
#if defined( LF_WASM_SSE2 )
	{
		const __m128 vminx = _mm_set1_ps( xMin );
		const __m128 vminy = _mm_set1_ps( yMin );
		const __m128 vmaxx = _mm_set1_ps( xMax );
		const __m128 vmaxy = _mm_set1_ps( yMax );
		const __m128i vzombie = _mm_set1_epi32( (int)lf_zombieParticle );
		for ( ; i + 4 <= count; i += 4 )
		{
			__m128 px = _mm_loadu_ps( x + i );
			__m128 py = _mm_loadu_ps( y + i );
			__m128 oob = _mm_or_ps( _mm_or_ps( _mm_cmplt_ps( px, vminx ), _mm_cmpgt_ps( px, vmaxx ) ),
									 _mm_or_ps( _mm_cmplt_ps( py, vminy ), _mm_cmpgt_ps( py, vmaxy ) ) );
			__m128i bits = _mm_and_si128( _mm_castps_si128( oob ), vzombie );
			__m128i f = _mm_loadu_si128( (const __m128i*)( flags + i ) );
			_mm_storeu_si128( (__m128i*)( flags + i ), _mm_or_si128( f, bits ) );
		}
	}
#endif
	for ( ; i < count; i++ )
	{
		if ( x[i] < xMin || y[i] < yMin || x[i] > xMax || y[i] > yMax )
		{
			flags[i] |= lf_zombieParticle;
		}
	}
}

EMSCRIPTEN_KEEPALIVE
int get_particle_weight_byte_offset( void )
{
	if ( g_particles == NULL )
	{
		return 0;
	}
	const float* w = lfParticleSystem_GetWeightBuffer( g_particles );
	return w == NULL ? 0 : (int)( (uintptr_t)w );
}

/* WeedJS: remainingLife and totalLife are the lifespans as get_particle_remaining_life_byte_offset and
   get_particle_total_life_byte_offset give them; NULL: no particle has one. */
EMSCRIPTEN_KEEPALIVE
int restore_particles( int count, const float* x, const float* y, const float* vx, const float* vy,
					   const uint32_t* flags, const uint32_t* userData, const uint32_t* color,
					   const float* remainingLife, const float* totalLife )
{
	if ( g_particles == NULL )
	{
		return -1;
	}
	if ( count < 0 || count > g_particle_capacity )
	{
		return -2;
	}
	lfParticleSystem_ClearParticles( g_particles );
	for ( int i = 0; i < count; i++ )
	{
		lfParticleDef def = lfDefaultParticleDef();
		def.position = ( b2Vec2 ){ x[i], y[i] };
		def.velocity = ( b2Vec2 ){ vx[i], vy[i] };
		def.flags = flags[i];
		if ( userData )
		{
			def.userData = userData[i];
		}
		if ( color )
		{
			def.color = color[i];
		}
		if ( lfParticleSystem_CreateParticle( g_particles, &def ) < 0 )
		{
			g_particle_count_value = lfParticleSystem_GetParticleCount( g_particles );
			return -3;
		}
		if ( remainingLife && totalLife )
		{
			lfParticleSystem_SetParticleLifespan( g_particles, i, remainingLife[i], totalLife[i] );
		}
	}
	g_particle_count_value = lfParticleSystem_GetParticleCount( g_particles );
	return g_particle_count_value;
}

EMSCRIPTEN_KEEPALIVE
int get_particle_group_index_byte_offset( void )
{
	if ( g_particles == NULL )
	{
		return 0;
	}
	const int* buf = lfParticleSystem_GetGroupIndexBuffer( g_particles );
	return buf == NULL ? 0 : (int)( (uintptr_t)buf );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_rest_offset_byte_offset( void )
{
	if ( g_particles == NULL )
	{
		return 0;
	}
	const b2Vec2* buf = lfParticleSystem_GetRestOffsetBuffer( g_particles );
	return buf == NULL ? 0 : (int)( (uintptr_t)buf );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_pair_count( void )
{
	return g_particles == NULL ? 0 : lfParticleSystem_GetPairCount( g_particles );
}

EMSCRIPTEN_KEEPALIVE
int copy_particle_group_slots( uint8_t* aliveOut, uint32_t* flagsOut, uint32_t* groupFlagsOut, float* strengthOut,
							   float* viscousScaleOut, int* firstIndexOut, int* lastIndexOut, int maxSlots )
{
	if ( g_particles == NULL )
	{
		return 0;
	}
	return lfParticleSystem_CopyGroupSlots( g_particles, aliveOut, flagsOut, groupFlagsOut, strengthOut,
											viscousScaleOut, firstIndexOut, lastIndexOut, maxSlots );
}

EMSCRIPTEN_KEEPALIVE
int copy_particle_pairs( uint16_t* aOut, uint16_t* bOut, uint32_t* flagsOut, float* distanceOut, float* strengthOut,
						 int maxPairs )
{
	if ( g_particles == NULL )
	{
		return 0;
	}
	return lfParticleSystem_CopyPairs( g_particles, aOut, bOut, flagsOut, distanceOut, strengthOut, maxPairs );
}

EMSCRIPTEN_KEEPALIVE
int restore_particle_groups_and_pairs( const int* groupIndex, const float* restOffsetXY, int groupSlotCount,
									   const uint8_t* alive, const uint32_t* flags, const uint32_t* groupFlags,
									   const float* strength, const float* viscousScale, const int* firstIndex,
									   const int* lastIndex, int pairCount, const uint16_t* pairA,
									   const uint16_t* pairB, const uint32_t* pairFlags, const float* pairDistance,
									   const float* pairStrength )
{
	if ( g_particles == NULL )
	{
		return -1;
	}
	return lfParticleSystem_RestoreGroupsAndPairs( g_particles, groupIndex, restOffsetXY, groupSlotCount, alive,
												   flags, groupFlags, strength, viscousScale, firstIndex, lastIndex,
												   pairCount, pairA, pairB, pairFlags, pairDistance, pairStrength );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_count( void )
{
	return g_particle_count_value;
}

EMSCRIPTEN_KEEPALIVE
float get_liquidfun_step_ms( void )
{
	return g_liquidfun_step_ms;
}

EMSCRIPTEN_KEEPALIVE
int get_lf_worker_count( void )
{
	return lfGetWorkerCount();
}

EMSCRIPTEN_KEEPALIVE
int get_lf_body_contact_count( void )
{
	return g_particles == NULL ? 0 : lfParticleSystem_GetBodyContactCount( g_particles );
}

EMSCRIPTEN_KEEPALIVE
int get_lf_query_shape_count( void )
{
	return g_particles == NULL ? 0 : lfParticleSystem_GetQueryShapeCount( g_particles );
}

EMSCRIPTEN_KEEPALIVE
int get_lf_overlap_aabb_calls( void )
{
	return g_particles == NULL ? 0 : lfParticleSystem_GetOverlapAabbCalls( g_particles );
}

EMSCRIPTEN_KEEPALIVE
int get_lf_apply_impulse_calls( void )
{
	return g_particles == NULL ? 0 : lfParticleSystem_GetApplyImpulseCalls( g_particles );
}

EMSCRIPTEN_KEEPALIVE
int get_lf_world_point_velocity_calls( void )
{
	return g_particles == NULL ? 0 : lfParticleSystem_GetWorldPointVelocityCalls( g_particles );
}

EMSCRIPTEN_KEEPALIVE
int get_lf_body_prop_calls( void )
{
	return g_particles == NULL ? 0 : lfParticleSystem_GetBodyPropCalls( g_particles );
}

EMSCRIPTEN_KEEPALIVE
void set_lf_skip_body_impulse( int skip )
{
	if ( g_particles != NULL )
	{
		lfParticleSystem_SetSkipBodyImpulse( g_particles, skip );
	}
}

EMSCRIPTEN_KEEPALIVE
void set_lf_skip_body_velocity( int skip )
{
	if ( g_particles != NULL )
	{
		lfParticleSystem_SetSkipBodyVelocity( g_particles, skip );
	}
}

EMSCRIPTEN_KEEPALIVE
void set_lf_reuse_query_across_substeps( int reuse )
{
	if ( g_particles != NULL )
	{
		lfParticleSystem_SetReuseQueryAcrossSubsteps( g_particles, reuse );
	}
}

EMSCRIPTEN_KEEPALIVE
float get_lf_pass_ms( int id )
{
	return g_particles == NULL ? 0.0f : lfParticleSystem_GetPassMs( g_particles, id );
}

EMSCRIPTEN_KEEPALIVE
int get_lf_particle_contact_count( void )
{
	return g_particles == NULL ? 0 : lfParticleSystem_GetParticleContactCount( g_particles );
}

EMSCRIPTEN_KEEPALIVE
void set_lf_skip_pass( int id, int skip )
{
	if ( g_particles != NULL )
	{
		lfParticleSystem_SetSkipPass( g_particles, id, skip );
	}
}

EMSCRIPTEN_KEEPALIVE
void set_lf_reuse_particle_contacts( int reuse )
{
	if ( g_particles != NULL )
	{
		lfParticleSystem_SetReuseParticleContacts( g_particles, reuse );
	}
}

EMSCRIPTEN_KEEPALIVE
void set_lf_pass_profile( int enabled )
{
	if ( g_particles != NULL )
	{
		lfParticleSystem_SetPassProfile( g_particles, enabled );
	}
}

EMSCRIPTEN_KEEPALIVE
int get_particle_capacity( void )
{
	return g_particle_capacity;
}

EMSCRIPTEN_KEEPALIVE
float get_particle_radius( void )
{
	return g_particles == NULL ? 0.0f : lfParticleSystem_GetRadius( g_particles );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_count_byte_offset( void )
{
	return (int)( (uintptr_t)&g_particle_count_value );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_pos_byte_offset( void )
{
	/* Interleaved b2Vec2 layout is gone. Use get_particle_x/y_byte_offset. */
	return 0;
}

EMSCRIPTEN_KEEPALIVE
int get_particle_vel_byte_offset( void )
{
	return 0;
}

EMSCRIPTEN_KEEPALIVE
int get_particle_flags_byte_offset( void )
{
	if ( g_particles == NULL )
	{
		return 0;
	}
	const uint32_t* flags = lfParticleSystem_GetFlagsBuffer( g_particles );
	return flags == NULL ? 0 : (int)( (uintptr_t)flags );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_x_byte_offset( void )
{
	if ( g_particles == NULL )
	{
		return 0;
	}
	const float* x = lfParticleSystem_GetPositionXBuffer( g_particles );
	return x == NULL ? 0 : (int)( (uintptr_t)x );
}

/* WeedJS N-142: the particles' origin indices (where each was at the last reset_particle_origins), whether a reorder
   moved any since, and the reset. The engine moves its render statics with the particles from these. */
EMSCRIPTEN_KEEPALIVE
int get_particle_origin_byte_offset( void )
{
	if ( g_particles == NULL )
	{
		return 0;
	}
	const int* o = lfParticleSystem_GetOriginIndexBuffer( g_particles );
	return o == NULL ? 0 : (int)( (uintptr_t)o );
}

EMSCRIPTEN_KEEPALIVE
int particle_reordered( void )
{
	return g_particles == NULL ? 0 : lfParticleSystem_GetReordered( g_particles );
}

EMSCRIPTEN_KEEPALIVE
void reset_particle_origins( void )
{
	if ( g_particles != NULL )
	{
		lfParticleSystem_ResetOrigins( g_particles );
	}
}

EMSCRIPTEN_KEEPALIVE
int get_particle_alpha_byte_offset( void )
{
	if ( g_particles == NULL )
	{
		return 0;
	}
	const float* a = lfParticleSystem_GetAlphaBuffer( g_particles );
	return a == NULL ? 0 : (int)( (uintptr_t)a );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_remaining_life_byte_offset( void )
{
	const float* life = lfParticleSystem_GetRemainingLifeBuffer( g_particles );
	return life == NULL ? 0 : (int)( (uintptr_t)life );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_total_life_byte_offset( void )
{
	const float* life = lfParticleSystem_GetTotalLifeBuffer( g_particles );
	return life == NULL ? 0 : (int)( (uintptr_t)life );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_y_byte_offset( void )
{
	if ( g_particles == NULL )
	{
		return 0;
	}
	const float* y = lfParticleSystem_GetPositionYBuffer( g_particles );
	return y == NULL ? 0 : (int)( (uintptr_t)y );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_vx_byte_offset( void )
{
	if ( g_particles == NULL )
	{
		return 0;
	}
	const float* vx = lfParticleSystem_GetVelocityXBuffer( g_particles );
	return vx == NULL ? 0 : (int)( (uintptr_t)vx );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_vy_byte_offset( void )
{
	if ( g_particles == NULL )
	{
		return 0;
	}
	const float* vy = lfParticleSystem_GetVelocityYBuffer( g_particles );
	return vy == NULL ? 0 : (int)( (uintptr_t)vy );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_user_data_byte_offset( void )
{
	if ( g_particles == NULL )
	{
		return 0;
	}
	const uint32_t* buf = lfParticleSystem_GetUserDataBuffer( g_particles );
	return buf == NULL ? 0 : (int)( (uintptr_t)buf );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_color_byte_offset( void )
{
	if ( g_particles == NULL )
	{
		return 0;
	}
	const uint32_t* buf = lfParticleSystem_GetColorBuffer( g_particles );
	return buf == NULL ? 0 : (int)( (uintptr_t)buf );
}

EMSCRIPTEN_KEEPALIVE
int get_particle_viscous_scale_byte_offset( void )
{
	if ( g_particles == NULL )
	{
		return 0;
	}
	const float* buf = lfParticleSystem_GetViscousScaleBuffer( g_particles );
	return buf == NULL ? 0 : (int)( (uintptr_t)buf );
}

EMSCRIPTEN_KEEPALIVE
void set_particle_user_data( int index, uint32_t userData )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_SetParticleUserData( g_particles, index, userData );
}

EMSCRIPTEN_KEEPALIVE
void set_particle_user_data_range( int firstIndex, int lastIndex, uint32_t userData )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_SetParticleUserDataRange( g_particles, firstIndex, lastIndex, userData );
}

EMSCRIPTEN_KEEPALIVE
void set_particle_color( int index, uint32_t color )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_SetParticleColor( g_particles, index, color );
}

EMSCRIPTEN_KEEPALIVE
void set_particle_color_range( int firstIndex, int lastIndex, uint32_t color )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_SetParticleColorRange( g_particles, firstIndex, lastIndex, color );
}

EMSCRIPTEN_KEEPALIVE
void set_particle_flags( int index, uint32_t flags )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_SetParticleFlags( g_particles, index, flags );
}

EMSCRIPTEN_KEEPALIVE
void set_particle_viscous_scale( int index, float scale )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_SetParticleViscousScale( g_particles, index, scale );
}

EMSCRIPTEN_KEEPALIVE
void set_particle_viscous_scale_range( int firstIndex, int lastIndex, float scale )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_SetParticleViscousScaleRange( g_particles, firstIndex, lastIndex, scale );
}

EMSCRIPTEN_KEEPALIVE
void set_particle_group_flags( int groupId, uint32_t groupFlags )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_SetGroupFlags( g_particles, (lfParticleGroupId)groupId, groupFlags );
}

EMSCRIPTEN_KEEPALIVE
void destroy_particle( int index )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_DestroyParticle( g_particles, index );
}

EMSCRIPTEN_KEEPALIVE
int create_particle( float x, float y, float vx, float vy, uint32_t flags, uint32_t userData, uint32_t color )
{
	if ( g_particles == NULL )
	{
		return -1;
	}
	lfParticleDef def = lfDefaultParticleDef();
	def.position = ( b2Vec2 ){ x, y };
	def.velocity = ( b2Vec2 ){ vx, vy };
	def.flags = flags;
	def.userData = userData;
	def.color = color;
	int i = lfParticleSystem_CreateParticle( g_particles, &def );
	g_particle_count_value = lfParticleSystem_GetParticleCount( g_particles );
	return i;
}

EMSCRIPTEN_KEEPALIVE
void particle_apply_force_range( int firstIndex, int lastIndex, float fx, float fy )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_ApplyForce( g_particles, firstIndex, lastIndex, ( b2Vec2 ){ fx, fy } );
}

EMSCRIPTEN_KEEPALIVE
void particle_apply_linear_impulse_range( int firstIndex, int lastIndex, float ix, float iy )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_ApplyLinearImpulse( g_particles, firstIndex, lastIndex, ( b2Vec2 ){ ix, iy } );
}

EMSCRIPTEN_KEEPALIVE
void set_particle_extra_tuning( float ejectionStrength, float colorMixingStrength, float repulsiveStrength )
{
	if ( g_particles == NULL )
	{
		return;
	}
	lfParticleSystem_SetExtraTuning( g_particles, ejectionStrength, colorMixingStrength, repulsiveStrength );
}

#define MAX_EXTRACT_INDICES 4096
static int g_extract_indices[MAX_EXTRACT_INDICES];

EMSCRIPTEN_KEEPALIVE
int get_extract_indices_byte_offset( void )
{
	return (int)( (uintptr_t)g_extract_indices );
}

EMSCRIPTEN_KEEPALIVE
int get_extract_indices_max( void )
{
	return MAX_EXTRACT_INDICES;
}

EMSCRIPTEN_KEEPALIVE
int extract_particles( int groupId, int count, uint32_t groupFlags, int trackGroup )
{
	if ( g_particles == NULL || count <= 0 )
	{
		return LF_NULL_PARTICLE_GROUP;
	}
	if ( count > MAX_EXTRACT_INDICES )
	{
		count = MAX_EXTRACT_INDICES;
	}
	lfParticleGroupId id = lfParticleSystem_ExtractParticles(
		g_particles, (lfParticleGroupId)groupId, g_extract_indices, count, groupFlags, trackGroup );
	g_particle_count_value = lfParticleSystem_GetParticleCount( g_particles );
	return (int)id;
}


/* dlmalloc occupancy — for Weed MemoryPanel (used vs INITIAL_MEMORY reserved). */
#include <malloc.h>
#include <unistd.h>

EMSCRIPTEN_KEEPALIVE
size_t weedjs_heap_bytes_used( void )
{
	struct mallinfo info = mallinfo();
	return (size_t)info.uordblks;
}

/* Static data, stacks and the highest heap address reached. Emscripten's dlmalloc never
   trims (MORECORE_CANNOT_TRIM), so the break only rises: this is the peak footprint.
   O(1) and lock-free, so it is safe inside an abort handler (mallinfo is not). */
EMSCRIPTEN_KEEPALIVE
size_t weedjs_memory_peak_bytes( void )
{
	return (size_t)sbrk( 0 );
}
