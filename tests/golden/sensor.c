// Golden data for src/sensor.lisp.
//
// Line formats:
//   (qsort ((SHAPE GEN) ...) => ((SHAPE GEN) ...))
//      box2d's qsort.h on visitors by shape id (ties keep qsort.h's order)
//   (scene NAME)
//   (step I (CONTACT-ID SHAPE-A SHAPE-B) ...)             live contacts after step I
//   (sensor-events I (begin (S-INDEX1 S-GEN V-INDEX1 V-GEN) ...) (end (...) ...))
//
// The scenes are built with the public API (the Lisp test mirrors them with
// the contract names) and are skipped by the Lisp test until the world exists.
#include "golden.h"

#include "box2d/box2d.h"
#include "contact.h"
#include "physics_world.h"
#include "qsort.h"
#include "sensor.h"

#include <stdlib.h>

static void sortVisitors( b2Visitor* visitors, int count )
{
#define LESS( i, j ) ( visitors[(int)( i )].shapeId < visitors[(int)( j )].shapeId )
#define SWAP( i, j )                                                                                                   \
	do                                                                                                                 \
	{                                                                                                                  \
		b2Visitor swapTemp = visitors[(int)( i )];                                                                     \
		visitors[(int)( i )] = visitors[(int)( j )];                                                                   \
		visitors[(int)( j )] = swapTemp;                                                                               \
	}                                                                                                                  \
	while ( 0 )
	QSORT( count, LESS, SWAP );
#undef LESS
#undef SWAP
}

static void qsortCase( int count, int range )
{
	b2Visitor v[600];
	for ( int i = 0; i < count; ++i )
	{
		v[i].shapeId = (int)( grand() % (uint32_t)range );
		v[i].generation = (uint16_t)( grand() % 5u );
	}
	printf( "(qsort (" );
	for ( int i = 0; i < count; ++i ) { printf( " (" ); gi( v[i].shapeId ); gi( v[i].generation ); printf( ")" ); }
	sortVisitors( v, count );
	printf( ") => (" );
	for ( int i = 0; i < count; ++i ) { printf( " (" ); gi( v[i].shapeId ); gi( v[i].generation ); printf( ")" ); }
	printf( "))\n" );
}

static void dumpStep( b2WorldId worldId, int step )
{
	b2World* world = b2GetWorld( worldId.index1 - 1 );
	printf( "(step" ); gi( step );
	for ( int i = 0; i < world->contacts.count; ++i )
	{
		b2Contact* c = world->contacts.data + i;
		if ( c->contactId == B2_NULL_INDEX ) continue;
		printf( " (" ); gi( c->contactId ); gi( c->shapeIdA ); gi( c->shapeIdB ); printf( ")" );
	}
	printf( ")\n" );

	b2SensorEvents events = b2World_GetSensorEvents( worldId );
	printf( "(sensor-events" ); gi( step ); printf( " (begin" );
	for ( int i = 0; i < events.beginCount; ++i )
	{
		b2SensorBeginTouchEvent* e = events.beginEvents + i;
		printf( " (" ); gi( e->sensorShapeId.index1 ); gi( e->sensorShapeId.generation );
		gi( e->visitorShapeId.index1 ); gi( e->visitorShapeId.generation ); printf( ")" );
	}
	printf( ") (end" );
	for ( int i = 0; i < events.endCount; ++i )
	{
		b2SensorEndTouchEvent* e = events.endEvents + i;
		printf( " (" ); gi( e->sensorShapeId.index1 ); gi( e->sensorShapeId.generation );
		gi( e->visitorShapeId.index1 ); gi( e->visitorShapeId.generation ); printf( ")" );
	}
	printf( "))\n" );
}

static b2BodyId makeBody( b2WorldId worldId, b2BodyType type, double x, double y, float vx, float vy, bool bullet )
{
	b2BodyDef bd = b2DefaultBodyDef();
	bd.type = type;
	bd.position = (b2Pos){ x, y };
	bd.linearVelocity = (b2Vec2){ vx, vy };
	bd.isBullet = bullet;
	return b2CreateBody( worldId, &bd );
}

static b2ShapeId addBox( b2BodyId bodyId, float hw, float hh, bool sensor, bool sensorEvents )
{
	b2ShapeDef sd = b2DefaultShapeDef();
	sd.isSensor = sensor;
	sd.enableSensorEvents = sensorEvents;
	b2Polygon box = b2MakeBox( hw, hh );
	return b2CreatePolygonShape( bodyId, &sd, &box );
}

static b2ShapeId addCircle( b2BodyId bodyId, float radius, bool sensor, bool sensorEvents )
{
	b2ShapeDef sd = b2DefaultShapeDef();
	sd.isSensor = sensor;
	sd.enableSensorEvents = sensorEvents;
	b2Circle circle = { { 0.0f, 0.0f }, radius };
	return b2CreateCircleShape( bodyId, &sd, &circle );
}

// The scene. The Lisp test (tests/sensor.lisp, SENSOR-SCENE) builds the same.
static void sensorScene( void )
{
	printf( "(scene sensors)\n" );
	b2WorldDef wd = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &wd );

	b2BodyId ground = makeBody( worldId, b2_staticBody, 0, -1, 0, 0, false );
	addBox( ground, 40, 1, false, true );

	// static sensor region
	b2BodyId staticSensor = makeBody( worldId, b2_staticBody, -4, 3, 0, 0, false );
	addBox( staticSensor, 3, 3, true, true );

	// kinematic sensor sweeping right
	b2BodyId kinematicSensor = makeBody( worldId, b2_kinematicBody, -12, 1, 6, 0, false );
	addBox( kinematicSensor, 1, 1, true, true );

	// a dynamic body carrying a sensor circle and a solid box
	b2BodyId carrier = makeBody( worldId, b2_dynamicBody, 4, 6, 0, 0, false );
	addCircle( carrier, 2, true, true );
	addBox( carrier, 0.5f, 0.5f, false, true );

	// a sensor with events disabled on itself
	b2BodyId mute = makeBody( worldId, b2_staticBody, 8, 2, 0, 0, false );
	addBox( mute, 2, 2, true, false );

	// thin static sensor wall, crossed by a bullet
	b2BodyId wall = makeBody( worldId, b2_staticBody, 20, 6, 0, 0, false );
	addBox( wall, 0.05f, 4, true, true );

	// visitors
	b2ShapeId visitors[12];
	for ( int i = 0; i < 12; ++i )
	{
		b2BodyId b = makeBody( worldId, b2_dynamicBody, -8.0 + 1.5 * i, 4.0 + 0.7 * ( i % 3 ), 0, 0, false );
		if ( i % 2 == 0 )
			visitors[i] = addBox( b, 0.4f, 0.4f, false, i != 4 );
		else
			visitors[i] = addCircle( b, 0.4f, false, true );
	}

	b2BodyId bullet = makeBody( worldId, b2_dynamicBody, 14, 6, 300, 0, true );
	addCircle( bullet, 0.1f, false, true );

	for ( int step = 0; step < 90; ++step )
	{
		if ( step == 30 )
		{
			b2DestroyShape( visitors[2], true );
		}
		if ( step == 45 )
		{
			b2Body_Disable( carrier );
		}
		if ( step == 60 )
		{
			b2Body_Enable( carrier );
		}
		b2World_Step( worldId, 1.0f / 60.0f, 4 );
		dumpStep( worldId, step );
	}
	b2DestroyWorld( worldId );
}

int main( void )
{
	qsortCase( 0, 10 );
	qsortCase( 1, 10 );
	qsortCase( 5, 3 );
	qsortCase( 15, 20 );
	qsortCase( 16, 20 );
	qsortCase( 17, 4 );
	qsortCase( 40, 10 );
	qsortCase( 100, 1000 );
	qsortCase( 300, 30 );
	qsortCase( 500, 2 );

	sensorScene();
	return 0;
}
