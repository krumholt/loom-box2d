// Golden data for src/constraint-graph.lisp, on a hand-built miniature world
// (no public API): bodies of all three types in the static and awake sets,
// then a random sequence of b2AddContactToGraph / b2CreateJointInGraph /
// b2RemoveContactFromGraph / b2RemoveJointFromGraph. Every operation and its
// inputs are printed, so the Lisp side replays them without a generator.
//
// Records:
//   (:capacity (static-bodies dynamic-bodies contacts)
//              (contact-sim-capacity per color) (bit-set block capacity per color)
//              (bit-set block count per color))
//   (:hex (b2GetGraphColor 0..23))
//   (:bodies (type ...))                      body i has type (0 static 1 kinematic 2 dynamic)
//   (:add-contact id a b color local)
//   (:add-joint id a b color local)
//   (:remove-contact id)
//   (:remove-joint id)
//   (:graph ((color (contact (id encA encB invMassA invIA invMassB invIB) ...)
//                   (joint-ids ...) block-count (bit words ...)) ...))
//   (:locals ((contact-id color local) ...) ((joint-id color local) ...))
#include "golden.h"

#include "body.h"
#include "constraint_graph.h"
#include "contact.h"
#include "joint.h"
#include "physics_world.h"
#include "solver_set.h"

#include <string.h>

#define BODY_COUNT 48
#define OP_COUNT 900

static b2World w;

static int bodyType( int i )
{
	if ( i % 7 == 0 ) return b2_staticBody;
	if ( i % 11 == 0 ) return b2_kinematicBody;
	return b2_dynamicBody;
}

static void printCapacity( int staticBodies, int dynamicBodies, int contacts )
{
	b2Capacity cap = { 0 };
	cap.staticBodyCount = staticBodies;
	cap.dynamicBodyCount = dynamicBodies;
	cap.contactCount = contacts;
	b2ConstraintGraph graph;
	b2CreateGraph( &graph, &cap );
	printf( "(:capacity (" );
	gi( staticBodies );
	gi( dynamicBodies );
	gi( contacts );
	printf( ") (" );
	for ( int i = 0; i < B2_GRAPH_COLOR_COUNT; ++i ) gi( graph.colors[i].contactSims.capacity );
	printf( ") (" );
	for ( int i = 0; i < B2_GRAPH_COLOR_COUNT; ++i ) gi( graph.colors[i].bodySet.blockCapacity );
	printf( ") (" );
	for ( int i = 0; i < B2_GRAPH_COLOR_COUNT; ++i ) gi( graph.colors[i].bodySet.blockCount );
	printf( "))\n" );
	b2DestroyGraph( &graph );
}

static void dumpGraph( void )
{
	printf( "(:graph (" );
	for ( int k = 0; k < B2_GRAPH_COLOR_COUNT; ++k )
	{
		b2GraphColor* color = w.constraintGraph.colors + k;
		printf( "(" );
		gi( k );
		printf( " (" );
		for ( int i = 0; i < color->contactSims.count; ++i )
		{
			b2ContactSim* s = color->contactSims.data + i;
			printf( "(" );
			gi( s->contactId );
			gi( s->encodedBodySimA );
			gi( s->encodedBodySimB );
			gf( s->invMassA );
			gf( s->invIA );
			gf( s->invMassB );
			gf( s->invIB );
			printf( ")" );
		}
		printf( ") (" );
		for ( int i = 0; i < color->jointSims.count; ++i ) gi( color->jointSims.data[i].jointId );
		printf( ")" );
		gi( color->bodySet.blockCount );
		printf( " (" );
		for ( uint32_t i = 0; i < color->bodySet.blockCount; ++i ) gi( (long long)color->bodySet.bits[i] );
		printf( "))" );
	}
	printf( "))\n" );

	printf( "(:locals (" );
	for ( int i = 0; i < w.contacts.count; ++i )
	{
		b2Contact* c = w.contacts.data + i;
		if ( c->contactId == B2_NULL_INDEX ) continue;
		printf( "(" );
		gi( i );
		gi( c->colorIndex );
		gi( c->localIndex );
		printf( ")" );
	}
	printf( ") (" );
	for ( int i = 0; i < w.joints.count; ++i )
	{
		b2Joint* j = w.joints.data + i;
		if ( j->jointId == B2_NULL_INDEX ) continue;
		printf( "(" );
		gi( i );
		gi( j->colorIndex );
		gi( j->localIndex );
		printf( ")" );
	}
	printf( "))\n" );
}

static void randomPair( int* a, int* b )
{
	for ( ;; )
	{
		*a = (int)( grand() % BODY_COUNT );
		*b = (int)( grand() % BODY_COUNT );
		if ( *a != *b && ( bodyType( *a ) == b2_dynamicBody || bodyType( *b ) == b2_dynamicBody ) ) return;
	}
}

int main( void )
{
	printCapacity( 0, 0, 0 );
	printCapacity( 4, 20, 1000 );
	printCapacity( 100, 1000, 12345 );
	printCapacity( 7, 3, 77 );

	printf( "(:hex (" );
	for ( int i = 0; i < B2_GRAPH_COLOR_COUNT; ++i ) gi( b2GetGraphColor( i ) );
	printf( "))\n" );

	memset( &w, 0, sizeof w );
	b2Capacity cap = { 0 };
	cap.staticBodyCount = 4;
	cap.dynamicBodyCount = 20;
	cap.contactCount = 64;
	b2CreateGraph( &w.constraintGraph, &cap );
	w.contactIdPool = b2CreateIdPool();
	w.jointIdPool = b2CreateIdPool();

	for ( int i = 0; i < 3; ++i )
	{
		b2SolverSet set = { 0 };
		set.setIndex = i;
		b2Array_Push( w.solverSets, set );
	}

	printf( "(:bodies (" );
	for ( int i = 0; i < BODY_COUNT; ++i )
	{
		b2Body body = { 0 };
		body.type = bodyType( i );
		body.id = i;
		body.setIndex = body.type == b2_staticBody ? b2_staticSet : b2_awakeSet;
		b2SolverSet* set = w.solverSets.data + body.setIndex;
		body.localIndex = set->bodySims.count;
		b2Array_Push( w.bodies, body );

		b2BodySim sim = { 0 };
		sim.bodyId = i;
		if ( body.type != b2_staticBody )
		{
			sim.invMass = body.type == b2_dynamicBody ? 1.0f / (float)( i + 1 ) : 0.0f;
			sim.invInertia = body.type == b2_dynamicBody ? 0.5f / (float)( i + 1 ) : 0.0f;
		}
		b2Array_Push( set->bodySims, sim );
		gi( body.type );
	}
	printf( "))\n" );

	int liveContacts[1024], liveContactCount = 0;
	int liveJoints[1024], liveJointCount = 0;

	for ( int op = 0; op < OP_COUNT; ++op )
	{
		int r = (int)( grand() % 100 );
		// grow early, then churn
		if ( op < 120 && r >= 70 ) r = r % 70;

		if ( r < 45 || ( r >= 70 && r < 85 && liveContactCount == 0 ) )
		{
			int a, b;
			randomPair( &a, &b );
			int id = b2AllocId( &w.contactIdPool );
			if ( id == w.contacts.count )
			{
				b2Contact zero = { 0 };
				b2Array_Push( w.contacts, zero );
			}
			b2Contact* c = w.contacts.data + id;
			memset( c, 0, sizeof *c );
			c->edges[0].bodyId = a;
			c->edges[1].bodyId = b;
			c->contactId = id;
			c->flags = b2_contactTouchingFlag;
			c->setIndex = b2_awakeSet;
			c->islandId = B2_NULL_INDEX;
			c->islandIndex = B2_NULL_INDEX;

			b2ContactSim sim = { 0 };
			sim.contactId = id;
			sim.manifold.pointCount = 1;
			sim.simFlags = b2_simTouchingFlag;
			sim.friction = (float)id;
			sim.encodedBodySimA = 12345;
			sim.encodedBodySimB = 12345;
			sim.invMassA = 9.0f;
			sim.invIA = 9.0f;
			sim.invMassB = 9.0f;
			sim.invIB = 9.0f;
			b2AddContactToGraph( &w, &sim, c );
			liveContacts[liveContactCount++] = id;

			printf( "(:add-contact" );
			gi( id );
			gi( a );
			gi( b );
			gi( c->colorIndex );
			gi( c->localIndex );
			printf( ")\n" );
		}
		else if ( r < 70 || liveJointCount == 0 )
		{
			int a, b;
			randomPair( &a, &b );
			int id = b2AllocId( &w.jointIdPool );
			if ( id == w.joints.count )
			{
				b2Joint zero = { 0 };
				b2Array_Push( w.joints, zero );
			}
			b2Joint* j = w.joints.data + id;
			memset( j, 0, sizeof *j );
			j->edges[0].bodyId = a;
			j->edges[1].bodyId = b;
			j->jointId = id;
			j->type = b2_revoluteJoint;
			j->setIndex = b2_awakeSet;
			j->islandId = B2_NULL_INDEX;
			j->islandIndex = B2_NULL_INDEX;

			b2JointSim* js = b2CreateJointInGraph( &w, j );
			js->jointId = id;
			js->type = b2_revoluteJoint;
			js->bodyIdA = a;
			js->bodyIdB = b;
			liveJoints[liveJointCount++] = id;

			printf( "(:add-joint" );
			gi( id );
			gi( a );
			gi( b );
			gi( j->colorIndex );
			gi( j->localIndex );
			printf( ")\n" );
		}
		else if ( r < 85 )
		{
			int k = (int)( grand() % (uint32_t)liveContactCount );
			int id = liveContacts[k];
			liveContacts[k] = liveContacts[--liveContactCount];
			b2Contact* c = w.contacts.data + id;
			b2RemoveContactFromGraph( &w, c->edges[0].bodyId, c->edges[1].bodyId, c->colorIndex, c->localIndex );
			c->contactId = B2_NULL_INDEX;
			c->colorIndex = B2_NULL_INDEX;
			c->localIndex = B2_NULL_INDEX;
			b2FreeId( &w.contactIdPool, id );
			printf( "(:remove-contact" );
			gi( id );
			printf( ")\n" );
		}
		else
		{
			int k = (int)( grand() % (uint32_t)liveJointCount );
			int id = liveJoints[k];
			liveJoints[k] = liveJoints[--liveJointCount];
			b2Joint* j = w.joints.data + id;
			b2RemoveJointFromGraph( &w, j->edges[0].bodyId, j->edges[1].bodyId, j->colorIndex, j->localIndex );
			j->jointId = B2_NULL_INDEX;
			j->colorIndex = B2_NULL_INDEX;
			j->localIndex = B2_NULL_INDEX;
			b2FreeId( &w.jointIdPool, id );
			printf( "(:remove-joint" );
			gi( id );
			printf( ")\n" );
		}

		if ( op % 50 == 49 )
		{
			dumpGraph();
		}
	}

	return 0;
}
