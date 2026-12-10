// Golden data for src/contact.lisp, integration part: a small scene built
// through the public API and stepped; after every step the whole contact array
// (live and free slots), each body's contact list head and count, and the
// contact begin / end touch events are dumped. A body is destroyed at step
// DESTROY_BODY_STEP and a shape at DESTROY_SHAPE_STEP, so b2DestroyContact runs
// on touching contacts (end events, wake-ups, island and graph removal).
//
// Records:
//   (:step K CONTACTS BODIES BEGIN END)
//     CONTACTS = ((contact-id generation set-index color-index local-index island-id
//                  island-index shape-id-a shape-id-b flags
//                  e0.body e0.prev e0.next e1.body e1.prev e1.next
//                  point-count sim-flags) ...)  for every slot of world->contacts;
//                point-count and sim-flags are -1 for a free slot
//     BODIES   = ((head-contact-key contact-count) ...) for every slot of world->bodies
//     BEGIN    = ((shape-a.index1 shape-b.index1 contact.index1 contact.generation point-count) ...)
//     END      = ((shape-a.index1 shape-b.index1 contact.index1 contact.generation) ...)
#include "golden.h"

#include "box2d/box2d.h"

#include "body.h"
#include "contact.h"
#include "physics_world.h"

#define STEP_COUNT 100
#define DESTROY_BODY_STEP 50
#define DESTROY_SHAPE_STEP 70

int main( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );
	b2World* world = b2GetWorldFromId( worldId );

	b2BodyDef groundDef = b2DefaultBodyDef();
	groundDef.position = (b2Pos){ 0.0, -1.0 };
	b2BodyId groundId = b2CreateBody( worldId, &groundDef );
	b2ShapeDef shapeDef = b2DefaultShapeDef();
	shapeDef.enableContactEvents = true;
	b2Polygon groundBox = b2MakeBox( 20.0f, 1.0f );
	b2CreatePolygonShape( groundId, &shapeDef, &groundBox );

	b2BodyId bodies[10];
	b2ShapeId shapes[10];
	for ( int i = 0; i < 10; ++i )
	{
		b2BodyDef bodyDef = b2DefaultBodyDef();
		bodyDef.type = b2_dynamicBody;
		if ( i < 6 )
		{
			bodyDef.position = (b2Pos){ 0.1 * i, 1.0 + 1.2 * i };
		}
		else
		{
			bodyDef.position = (b2Pos){ 3.0 + 0.05 * i, 0.6 + 1.1 * ( i - 6 ) };
		}
		bodies[i] = b2CreateBody( worldId, &bodyDef );
		shapeDef.enableContactEvents = ( i % 4 ) != 3;
		switch ( i % 3 )
		{
			case 0:
			{
				b2Polygon box = b2MakeBox( 0.5f, 0.5f );
				shapes[i] = b2CreatePolygonShape( bodies[i], &shapeDef, &box );
				break;
			}
			case 1:
			{
				b2Circle circle = { { 0.0f, 0.0f }, 0.5f };
				shapes[i] = b2CreateCircleShape( bodies[i], &shapeDef, &circle );
				break;
			}
			default:
			{
				b2Capsule capsule = { { -0.3f, 0.0f }, { 0.3f, 0.0f }, 0.25f };
				shapes[i] = b2CreateCapsuleShape( bodies[i], &shapeDef, &capsule );
				break;
			}
		}
	}

	for ( int k = 0; k < STEP_COUNT; ++k )
	{
		if ( k == DESTROY_BODY_STEP ) b2DestroyBody( bodies[2] );
		if ( k == DESTROY_SHAPE_STEP ) b2DestroyShape( shapes[7], true );

		b2World_Step( worldId, 1.0f / 60.0f, 4 );

		printf( "(:step" );
		gi( k );
		printf( " (" );
		for ( int i = 0; i < world->contacts.count; ++i )
		{
			b2Contact* c = world->contacts.data + i;
			printf( " (" );
			gi( c->contactId ); gi( c->generation ); gi( c->setIndex ); gi( c->colorIndex ); gi( c->localIndex );
			gi( c->islandId ); gi( c->islandIndex ); gi( c->shapeIdA ); gi( c->shapeIdB ); gi( c->flags );
			for ( int e = 0; e < 2; ++e )
			{
				gi( c->edges[e].bodyId ); gi( c->edges[e].prevKey ); gi( c->edges[e].nextKey );
			}
			if ( c->contactId != B2_NULL_INDEX )
			{
				b2ContactSim* sim = b2GetContactSim( world, c );
				gi( sim->manifold.pointCount ); gi( sim->simFlags );
			}
			else
			{
				gi( -1 ); gi( -1 );
			}
			printf( ")" );
		}
		printf( ") (" );
		for ( int i = 0; i < world->bodies.count; ++i )
		{
			b2Body* b = world->bodies.data + i;
			printf( " (" );
			gi( b->headContactKey ); gi( b->contactCount );
			printf( ")" );
		}
		printf( ") (" );
		b2ContactEvents events = b2World_GetContactEvents( worldId );
		for ( int i = 0; i < events.beginCount; ++i )
		{
			b2ContactBeginTouchEvent* e = events.beginEvents + i;
			printf( " (" );
			gi( e->shapeIdA.index1 ); gi( e->shapeIdB.index1 ); gi( e->contactId.index1 ); gi( e->contactId.generation );
			gi( b2Contact_IsValid( e->contactId ) ? b2Contact_GetData( e->contactId ).manifold.pointCount : -1 );
			printf( ")" );
		}
		printf( ") (" );
		for ( int i = 0; i < events.endCount; ++i )
		{
			b2ContactEndTouchEvent* e = events.endEvents + i;
			printf( " (" );
			gi( e->shapeIdA.index1 ); gi( e->shapeIdB.index1 ); gi( e->contactId.index1 ); gi( e->contactId.generation );
			printf( ")" );
		}
		printf( "))\n" );
	}

	b2DestroyWorld( worldId );
	return 0;
}
