// Golden data for the solver sets, constraint graph and islands in whole
// simulations through the public API (the Lisp test is skipped until the
// world, body, shape, contact, joint and solver files are merged). Three
// scenes, each stepped at 60 Hz with 4 substeps:
//
//   :pyramid  a 4-row box pyramid on the ground; falls asleep; a box is woken
//             with b2Body_SetAwake; a bottom box is destroyed (collapse:
//             contacts removed, islands split, sleep again)
//   :chain    a chain of 6 boxes on revolute joints under a static anchor; a
//             middle link is destroyed (joints removed, island split)
//   :drops    three boxes fall asleep separately; a new box is dropped on one
//             (contact wakes its set); a joint is made between two sleeping
//             boxes (b2MergeSolverSets)
//
// Records: (:scene name), then per dumped step (:step i) followed by a
// (:state ...) record in the format of solver-set.c (see dumpState there).
// Events: (:awake body-index) (:destroy body-index) (:create body-index)
// (:joint a b), body indices being creation order within the scene.
#include "golden.h"

#include "body.h"
#include "constraint_graph.h"
#include "contact.h"
#include "island.h"
#include "joint.h"
#include "physics_world.h"
#include "solver_set.h"

#include "box2d/box2d.h"

#include <string.h>

static b2World* w;

static void dumpContactSims( b2ContactSim* sims, int count )
{
	printf( " (" );
	for ( int i = 0; i < count; ++i )
	{
		printf( "(" );
		gi( sims[i].contactId );
		gi( sims[i].encodedBodySimA );
		gi( sims[i].encodedBodySimB );
		gf( sims[i].invMassA );
		gf( sims[i].invMassB );
		printf( ")" );
	}
	printf( ")" );
}

static void dumpJointSims( b2JointSim* sims, int count )
{
	printf( " (" );
	for ( int i = 0; i < count; ++i ) gi( sims[i].jointId );
	printf( ")" );
}

// Same as solver-set.c
static void dumpState( void )
{
	printf( "(:state\n (:sets" );
	for ( int s = 0; s < w->solverSets.count; ++s )
	{
		b2SolverSet* set = w->solverSets.data + s;
		printf( " (" );
		gi( set->setIndex );
		printf( " (" );
		for ( int i = 0; i < set->bodySims.count; ++i )
		{
			gi( set->bodySims.data[i].bodyId );
			gi( set->bodySims.data[i].flags );
		}
		printf( ") (" );
		for ( int i = 0; i < set->bodyStates.count; ++i ) gi( set->bodyStates.data[i].flags );
		printf( ")" );
		dumpContactSims( set->contactSims.data, set->contactSims.count );
		dumpJointSims( set->jointSims.data, set->jointSims.count );
		printf( " (" );
		for ( int i = 0; i < set->islandSims.count; ++i ) gi( set->islandSims.data[i].islandId );
		printf( "))" );
	}
	printf( ")\n (:colors" );
	for ( int k = 0; k < B2_GRAPH_COLOR_COUNT; ++k )
	{
		b2GraphColor* color = w->constraintGraph.colors + k;
		printf( " (" );
		dumpContactSims( color->contactSims.data, color->contactSims.count );
		dumpJointSims( color->jointSims.data, color->jointSims.count );
		printf( " (" );
		for ( uint32_t i = 0; i < color->bodySet.blockCount; ++i ) gi( (long long)color->bodySet.bits[i] );
		printf( "))" );
	}
	printf( ")\n (:islands" );
	for ( int i = 0; i < w->islands.count; ++i )
	{
		b2Island* island = w->islands.data + i;
		printf( " (" );
		gi( island->islandId );
		gi( island->setIndex );
		gi( island->localIndex );
		gi( island->constraintRemoveCount );
		printf( " (" );
		for ( int k = 0; k < island->bodies.count; ++k ) gi( island->bodies.data[k] );
		printf( ") (" );
		for ( int k = 0; k < island->contacts.count; ++k )
		{
			gi( island->contacts.data[k].contactId );
			gi( island->contacts.data[k].bodyIdA );
			gi( island->contacts.data[k].bodyIdB );
		}
		printf( ") (" );
		for ( int k = 0; k < island->joints.count; ++k )
		{
			gi( island->joints.data[k].jointId );
			gi( island->joints.data[k].bodyIdA );
			gi( island->joints.data[k].bodyIdB );
		}
		printf( "))" );
	}
	printf( ")\n (:bodies" );
	for ( int i = 0; i < w->bodies.count; ++i )
	{
		b2Body* b = w->bodies.data + i;
		printf( " (" );
		gi( b->setIndex );
		gi( b->localIndex );
		gi( b->islandId );
		gi( b->islandIndex );
		gi( b->flags );
		gi( b->bodyMoveIndex );
		gf( b->sleepTime );
		printf( ")" );
	}
	printf( ")\n (:contacts" );
	for ( int i = 0; i < w->contacts.count; ++i )
	{
		b2Contact* c = w->contacts.data + i;
		printf( " (" );
		gi( c->setIndex );
		gi( c->colorIndex );
		gi( c->localIndex );
		gi( c->islandId );
		gi( c->islandIndex );
		gi( c->flags );
		printf( ")" );
	}
	printf( ")\n (:joints" );
	for ( int i = 0; i < w->joints.count; ++i )
	{
		b2Joint* j = w->joints.data + i;
		printf( " (" );
		gi( j->setIndex );
		gi( j->colorIndex );
		gi( j->localIndex );
		gi( j->islandId );
		gi( j->islandIndex );
		printf( ")" );
	}
	printf( ")\n (:events" );
	for ( int i = 0; i < w->bodyMoveEvents.count; ++i ) gb( w->bodyMoveEvents.data[i].fellAsleep );
	printf( ")\n (:misc" );
	gi( w->splitIslandId );
	gi( b2GetIdCount( &w->solverSetIdPool ) );
	gi( b2GetIdCount( &w->islandIdPool ) );
	printf( "))\n" );
}

#define MAX_BODIES 32
static b2BodyId bodies[MAX_BODIES];
static int bodyCount;

static b2BodyId addBox( b2WorldId worldId, int type, double x, double y, float hx, float hy )
{
	b2BodyDef bd = b2DefaultBodyDef();
	bd.type = type;
	bd.position = (b2Pos){ x, y };
	b2BodyId id = b2CreateBody( worldId, &bd );
	b2ShapeDef sd = b2DefaultShapeDef();
	b2Polygon box = b2MakeBox( hx, hy );
	b2CreatePolygonShape( id, &sd, &box );
	bodies[bodyCount++] = id;
	return id;
}

static b2WorldId beginScene( const char* name )
{
	printf( "(:scene :%s)\n", name );
	b2WorldDef def = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &def );
	w = b2GetWorldFromId( worldId );
	bodyCount = 0;
	// ground
	addBox( worldId, b2_staticBody, 0.0, -1.0, 20.0f, 1.0f );
	return worldId;
}

static void step( b2WorldId worldId, int i, int dump )
{
	b2World_Step( worldId, 1.0f / 60.0f, 4 );
	if ( dump || i % 5 == 0 )
	{
		printf( "(:step" );
		gi( i );
		printf( ")\n" );
		dumpState();
	}
}

static b2JointId addHinge( b2WorldId worldId, b2BodyId a, b2BodyId b, float xa, float xb )
{
	b2RevoluteJointDef jd = b2DefaultRevoluteJointDef();
	jd.base.bodyIdA = a;
	jd.base.bodyIdB = b;
	jd.base.localFrameA.p = (b2Vec2){ xa, 0.0f };
	jd.base.localFrameB.p = (b2Vec2){ xb, 0.0f };
	return b2CreateRevoluteJoint( worldId, &jd );
}

static void pyramid( void )
{
	b2WorldId worldId = beginScene( "pyramid" );
	int rows = 4;
	for ( int row = 0; row < rows; ++row )
	{
		for ( int k = 0; k < rows - row; ++k )
		{
			double x = -0.5 * ( rows - row - 1 ) + (double)k * 1.0 + 0.01 * row;
			double y = 0.5 + 1.0 * row;
			addBox( worldId, b2_dynamicBody, x, y, 0.5f, 0.5f );
		}
	}

	for ( int i = 0; i < 420; ++i )
	{
		int dump = 0;
		if ( i == 150 )
		{
			// wake the top box (body index 10)
			printf( "(:awake 10)\n" );
			b2Body_SetAwake( bodies[10], true );
			dump = 1;
		}
		if ( i == 200 )
		{
			// destroy the second bottom box (body index 2)
			printf( "(:destroy 2)\n" );
			b2DestroyBody( bodies[2] );
			dump = 1;
		}
		step( worldId, i, dump || ( i > 150 && i < 154 ) || ( i > 200 && i < 204 ) );
	}
	b2DestroyWorld( worldId );
}

static void chain( void )
{
	b2WorldId worldId = beginScene( "chain" );
	b2BodyId anchor = addBox( worldId, b2_staticBody, 0.0, 10.0, 0.25f, 0.25f );
	b2BodyId prev = anchor;
	for ( int k = 0; k < 6; ++k )
	{
		b2BodyId link = addBox( worldId, b2_dynamicBody, 0.25 + 0.5 * k, 10.0, 0.25f, 0.125f );
		addHinge( worldId, prev, link, k == 0 ? 0.0f : 0.25f, -0.25f );
		printf( "(:joint %d %d)\n", bodyCount - 2, bodyCount - 1 );
		prev = link;
	}
	// a loose box beside the chain
	addBox( worldId, b2_dynamicBody, 5.0, 0.5, 0.5f, 0.5f );

	for ( int i = 0; i < 300; ++i )
	{
		int dump = 0;
		if ( i == 100 )
		{
			// destroy link 3 (body index 5)
			printf( "(:destroy 5)\n" );
			b2DestroyBody( bodies[5] );
			dump = 1;
		}
		step( worldId, i, dump || ( i > 100 && i < 104 ) );
	}
	b2DestroyWorld( worldId );
}

static void drops( void )
{
	b2WorldId worldId = beginScene( "drops" );
	addBox( worldId, b2_dynamicBody, -4.0, 0.5, 0.5f, 0.5f );
	addBox( worldId, b2_dynamicBody, 0.0, 0.5, 0.5f, 0.5f );
	addBox( worldId, b2_dynamicBody, 1.5, 0.5, 0.5f, 0.5f );

	for ( int i = 0; i < 320; ++i )
	{
		int dump = 0;
		if ( i == 100 )
		{
			printf( "(:create 4)\n" );
			addBox( worldId, b2_dynamicBody, -4.0, 2.0, 0.5f, 0.5f );
			dump = 1;
		}
		if ( i == 220 )
		{
			// both asleep by now: the joint merges their sleeping sets
			printf( "(:joint 2 3)\n" );
			addHinge( worldId, bodies[2], bodies[3], 0.75f, -0.75f );
			dump = 1;
		}
		step( worldId, i, dump || ( i > 100 && i < 104 ) || ( i > 220 && i < 224 ) );
	}
	b2DestroyWorld( worldId );
}

int main( void )
{
	pyramid();
	chain();
	drops();
	return 0;
}
