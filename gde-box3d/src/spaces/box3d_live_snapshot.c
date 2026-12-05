#include "box3d_live_snapshot.h"

#include "box3d/box3d.h"
#include "body.h"
#include "joint.h"
#include "physics_world.h"
#include "shape.h"
#include "world_snapshot.h"

struct b3LiveSnapshot
{
	uint32_t worldId;
	b3RecBuffer image;
	b3GeometryRegistry geometry;
	// Slot identity and mode must match before reusing the live handles.
	b3RecBuffer topology;
};

static void b3WriteLiveTopology( b3RecBuffer* buf, const b3World* world )
{
#define WRITE_SLOTS( array, index, modeFlags ) \
	b3RecW_I32( buf, world->array.count ); \
	for ( int i = 0; i < world->array.count; ++i ) \
	{ \
		bool live = world->array.data[i].index == i; \
		b3RecW_BOOL( buf, live ); \
		b3RecW_U16( buf, world->array.data[i].generation ); \
		b3RecW_I32( buf, live ? (int)world->array.data[i].type : -1 ); \
		b3RecW_U32( buf, live ? ( modeFlags ) : 0 ); \
	}
	WRITE_SLOTS( bodies, id, world->bodies.data[i].flags & b3_fixedRotation );
	WRITE_SLOTS( shapes, id, 0 );
	WRITE_SLOTS( joints, jointId, 0 );
#undef WRITE_SLOTS
}

b3LiveSnapshot* b3CaptureLiveSnapshot( b3WorldId id )
{
	if ( !b3World_IsValid( id ) )
	{
		return NULL;
	}
	b3World* world = b3GetWorldFromId( id );
	if ( world->locked || world->recording != NULL )
	{
		return NULL;
	}

	b3LiveSnapshot* snapshot = (b3LiveSnapshot*)b3Alloc( sizeof( b3LiveSnapshot ) );
	*snapshot = (b3LiveSnapshot){ .worldId = b3StoreWorldId( id ) };
	b3Recording recording = { 0 };
	b3SerializeWorld( world, &snapshot->image, &recording );
	snapshot->geometry = recording.registry;
	b3WriteLiveTopology( &snapshot->topology, world );
	return snapshot;
}

bool b3RestoreLiveSnapshot( b3WorldId id, const b3LiveSnapshot* snapshot )
{
	if ( snapshot == NULL || snapshot->worldId != b3StoreWorldId( id ) || !b3World_IsValid( id ) )
	{
		return false;
	}
	b3World* world = b3GetWorldFromId( id );
	if ( world->locked || world->recording != NULL )
	{
		return false;
	}
	b3RecBuffer topology = { 0 };
	b3WriteLiveTopology( &topology, world );
	bool matches = topology.size == snapshot->topology.size &&
				   memcmp( topology.data, snapshot->topology.data, topology.size ) == 0;
	b3RecBufFree( &topology );
	if ( !matches )
	{
		return false;
	}

	// The checkpoint is opaque and is produced by this build. Borrow its geometry registry while
	// decoding, then point reference-owned shapes back at the caller-owned geometry.
	b3RecReader reader = { .slotCount = snapshot->geometry.entries.count };
	size_t slotBytes = (size_t)reader.slotCount * sizeof( b3RegistrySlot );
	reader.slots = slotBytes > 0 ? (b3RegistrySlot*)b3Alloc( slotBytes ) : NULL;
	for ( int i = 0; i < reader.slotCount; ++i )
	{
		const b3GeometryEntry* entry = snapshot->geometry.entries.data + i;
		reader.slots[i] = (b3RegistrySlot){ entry->kind, entry->byteCount, entry->bytes };
	}

	size_t bodyBytes = (size_t)world->bodies.count * sizeof( b3Body );
	size_t shapeBytes = (size_t)world->shapes.count * sizeof( b3Shape );
	size_t jointBytes = (size_t)world->joints.count * sizeof( b3Joint );
	b3Body* bodies = bodyBytes > 0 ? (b3Body*)b3Alloc( bodyBytes ) : NULL;
	b3Shape* shapes = shapeBytes > 0 ? (b3Shape*)b3Alloc( shapeBytes ) : NULL;
	b3Joint* joints = jointBytes > 0 ? (b3Joint*)b3Alloc( jointBytes ) : NULL;
	if ( bodies != NULL )
	{
		memcpy( bodies, world->bodies.data, bodyBytes );
	}
	if ( shapes != NULL )
	{
		memcpy( shapes, world->shapes.data, shapeBytes );
	}
	if ( joints != NULL )
	{
		memcpy( joints, world->joints.data, jointBytes );
	}

	bool restored = b3DeserializeIntoShell( snapshot->image.data, snapshot->image.size, world, &reader );
	B3_ASSERT( restored );
	if ( restored )
	{
		for ( int i = 0; i < world->bodies.count; ++i )
		{
			world->bodies.data[i].userData = bodies[i].userData;
		}
		for ( int i = 0; i < world->joints.count; ++i )
		{
			world->joints.data[i].userData = joints[i].userData;
		}
		for ( int i = 0; i < world->shapes.count; ++i )
		{
			b3Shape* shape = world->shapes.data + i;
			if ( shape->id != i )
			{
				continue;
			}
			shape->userData = shapes[i].userData;
			switch ( shape->type )
			{
				case b3_meshShape: shape->mesh.data = shapes[i].mesh.data; break;
				case b3_heightShape: shape->heightField = shapes[i].heightField; break;
				case b3_compoundShape: shape->compound = shapes[i].compound; break;
				default: break;
			}
		}
		// Event buffers describe the discarded timeline. The next step produces fresh events.
		b3Array_Clear( world->sensorBeginEvents );
		b3Array_Clear( world->sensorEndEvents[0] );
		b3Array_Clear( world->sensorEndEvents[1] );
		b3Array_Clear( world->contactBeginEvents );
		b3Array_Clear( world->contactEndEvents[0] );
		b3Array_Clear( world->contactEndEvents[1] );
		b3Array_Clear( world->contactHitEvents );
		b3Array_Clear( world->jointEvents );
	}
	if ( bodies != NULL )
	{
		b3Free( bodies, bodyBytes );
	}
	if ( shapes != NULL )
	{
		b3Free( shapes, shapeBytes );
	}
	if ( joints != NULL )
	{
		b3Free( joints, jointBytes );
	}
	if ( reader.slots != NULL )
	{
		b3Free( reader.slots, slotBytes );
	}
	return restored;
}

void b3DestroyLiveSnapshot( b3LiveSnapshot* snapshot )
{
	if ( snapshot != NULL )
	{
		b3RecBufFree( &snapshot->image );
		b3RecBufFree( &snapshot->topology );
		b3FreeRegistry( &snapshot->geometry );
		b3Free( snapshot, sizeof( b3LiveSnapshot ) );
	}
}
