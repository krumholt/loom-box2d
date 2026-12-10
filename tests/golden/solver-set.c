// Golden data for src/solver-set.lisp (and, built from island.c with
// NO_SLEEP, for src/island.lisp), on a hand-built miniature world: no shapes,
// no broad phase, no solver. A random sequence of operations, each printed
// with its inputs so the Lisp side replays it without a generator:
//
//   (:body id type)        create a body (static set, or awake with its own island)
//   (:contact id a b)      create a non-touching contact (as b2CreateContact)
//   (:begin id)            the contact starts touching (as b2UpdateContact in
//                          physics_world.c: b2LinkContact, b2AddContactToGraph,
//                          remove the non-touching sim)
//   (:end id)              the contact stops touching (b2UnlinkContact, add the
//                          non-touching sim, b2RemoveContactFromGraph)
//   (:joint id a b)        create a joint (the set logic of b2CreateJointInternal,
//                          then b2LinkJoint)
//   (:split island-id)     b2SplitIslandTask with world->splitIslandId = island-id
//   (:sleep island-id)     b2TrySleepIsland
//   (:wake set-index)      b2WakeSolverSet
//   (:merge set1 set2)     b2MergeSolverSets
//
// After each operation a (:state ...) record (see dumpState) holds every
// solver set, graph color, island, body, contact and joint field the port
// must reproduce. Without NO_SLEEP the Lisp test needs body.lisp's
// refresh-body-contact-indices and contact.lisp's get-contact-sim.
#include "golden.h"

#include "arena_allocator.h"
#include "body.h"
#include "constraint_graph.h"
#include "contact.h"
#include "island.h"
#include "joint.h"
#include "physics_world.h"
#include "solver_set.h"

#include <string.h>

#define BODY_COUNT 24
#define MAX_CONTACTS 160
#define MAX_JOINTS 40
#ifdef NO_SLEEP
#define OP_COUNT 400
#else
#define OP_COUNT 500
#endif

static b2World w;

static int bodyType( int i )
{
	if ( i % 6 == 0 ) return b2_staticBody;
	if ( i % 9 == 4 ) return b2_kinematicBody;
	return b2_dynamicBody;
}

static void createBody( int i )
{
	int type = bodyType( i );
	int setId = type == b2_staticBody ? b2_staticSet : b2_awakeSet;
	int bodyId = b2AllocId( &w.bodyIdPool );
	b2SolverSet* set = w.solverSets.data + setId;

	uint32_t flags = type == b2_dynamicBody ? b2_dynamicFlag : 0;
	flags |= b2_enableSleep;
	if ( i % 3 == 0 ) flags |= b2_isSpeedCapped;
	if ( i % 5 == 0 ) flags |= b2_hadTimeOfImpact;

	b2BodySim* sim = b2Array_Emplace( set->bodySims );
	*sim = (b2BodySim){ 0 };
	sim->bodyId = bodyId;
	sim->invMass = type == b2_dynamicBody ? 1.0f / (float)( i + 1 ) : 0.0f;
	sim->invInertia = type == b2_dynamicBody ? 0.25f / (float)( i + 1 ) : 0.0f;
	sim->flags = flags | ( i % 4 == 0 ? b2_isFast : 0 );

	if ( setId == b2_awakeSet )
	{
		b2BodyState* state = b2Array_Emplace( set->bodyStates );
		*state = b2_identityBodyState;
		state->flags = flags;
	}

	if ( bodyId == w.bodies.count )
	{
		b2Body zero = { 0 };
		b2Array_Push( w.bodies, zero );
	}
	b2Body* body = w.bodies.data + bodyId;
	body->setIndex = setId;
	body->localIndex = set->bodySims.count - 1;
	body->generation += 1;
	body->headContactKey = B2_NULL_INDEX;
	body->headJointKey = B2_NULL_INDEX;
	body->headShapeId = B2_NULL_INDEX;
	body->headChainId = B2_NULL_INDEX;
	body->islandId = B2_NULL_INDEX;
	body->islandIndex = B2_NULL_INDEX;
	// odd bodies have a pending move event (see main)
	body->bodyMoveIndex = ( i % 2 == 1 ) ? i : B2_NULL_INDEX;
	body->id = bodyId;
	body->type = type;
	body->flags = flags;
	body->sleepTime = 1.0f;

	if ( setId >= b2_awakeSet )
	{
		b2Island* island = b2CreateIsland( &w, setId );
		b2Array_Push( island->bodies, bodyId );
		body->islandId = island->islandId;
		body->islandIndex = 0;
	}

	printf( "(:body" );
	gi( bodyId );
	gi( type );
	printf( ")\n" );
}

static void createContact( int a, int b )
{
	b2Body* bodyA = w.bodies.data + a;
	b2Body* bodyB = w.bodies.data + b;
	int setIndex = ( bodyA->setIndex == b2_awakeSet || bodyB->setIndex == b2_awakeSet ) ? b2_awakeSet : b2_disabledSet;
	b2SolverSet* set = w.solverSets.data + setIndex;

	int contactId = b2AllocId( &w.contactIdPool );
	if ( contactId == w.contacts.count )
	{
		b2Contact zero = { 0 };
		b2Array_Push( w.contacts, zero );
	}
	b2Contact* contact = w.contacts.data + contactId;
	contact->contactId = contactId;
	contact->generation += 1;
	contact->setIndex = setIndex;
	contact->colorIndex = B2_NULL_INDEX;
	contact->localIndex = set->contactSims.count;
	contact->islandId = B2_NULL_INDEX;
	contact->islandIndex = B2_NULL_INDEX;
	contact->flags = 0;

	contact->edges[0].bodyId = a;
	contact->edges[0].prevKey = B2_NULL_INDEX;
	contact->edges[0].nextKey = bodyA->headContactKey;
	int keyA = ( contactId << 1 ) | 0;
	if ( bodyA->headContactKey != B2_NULL_INDEX )
	{
		b2Contact* head = w.contacts.data + ( bodyA->headContactKey >> 1 );
		head->edges[bodyA->headContactKey & 1].prevKey = keyA;
	}
	bodyA->headContactKey = keyA;
	bodyA->contactCount += 1;

	contact->edges[1].bodyId = b;
	contact->edges[1].prevKey = B2_NULL_INDEX;
	contact->edges[1].nextKey = bodyB->headContactKey;
	int keyB = ( contactId << 1 ) | 1;
	if ( bodyB->headContactKey != B2_NULL_INDEX )
	{
		b2Contact* head = w.contacts.data + ( bodyB->headContactKey >> 1 );
		head->edges[bodyB->headContactKey & 1].prevKey = keyB;
	}
	bodyB->headContactKey = keyB;
	bodyB->contactCount += 1;

	b2ContactSim* sim = b2Array_Emplace( set->contactSims );
	memset( sim, 0, sizeof *sim );
	sim->contactId = contactId;
	sim->encodedBodySimA = b2EncodeBodySimIndex( bodyA );
	sim->encodedBodySimB = b2EncodeBodySimIndex( bodyB );
	sim->friction = (float)contactId;

	printf( "(:contact" );
	gi( contactId );
	gi( a );
	gi( b );
	printf( ")\n" );
}

static void removeNonTouchingContact( int setIndex, int localIndex )
{
	b2SolverSet* set = w.solverSets.data + setIndex;
	int movedIndex = b2Array_RemoveSwap( set->contactSims, localIndex );
	if ( movedIndex != B2_NULL_INDEX )
	{
		b2ContactSim* movedContactSim = set->contactSims.data + localIndex;
		b2Contact* movedContact = w.contacts.data + movedContactSim->contactId;
		movedContact->localIndex = localIndex;
	}
}

static void beginTouch( int id )
{
	printf( "(:begin" );
	gi( id );
	printf( ")\n" );
	b2Contact* contact = w.contacts.data + id;
	int localIndex = contact->localIndex;
	b2SolverSet* awakeSet = w.solverSets.data + b2_awakeSet;
	b2ContactSim* sim = awakeSet->contactSims.data + localIndex;
	sim->manifold.pointCount = 1;
	sim->simFlags |= b2_simTouchingFlag;

	contact->flags |= b2_contactTouchingFlag;
	b2LinkContact( &w, contact );
	awakeSet = w.solverSets.data + b2_awakeSet;
	sim = awakeSet->contactSims.data + localIndex;
	b2AddContactToGraph( &w, sim, contact );
	removeNonTouchingContact( b2_awakeSet, localIndex );
}

static void endTouch( int id )
{
	printf( "(:end" );
	gi( id );
	printf( ")\n" );
	b2Contact* contact = w.contacts.data + id;
	int colorIndex = contact->colorIndex;
	int localIndex = contact->localIndex;
	b2ContactSim* sim = w.constraintGraph.colors[colorIndex].contactSims.data + localIndex;
	sim->manifold.pointCount = 0;
	sim->simFlags &= ~b2_simTouchingFlag;
	contact->flags &= ~b2_contactTouchingFlag;

	b2UnlinkContact( &w, contact );
	int bodyIdA = contact->edges[0].bodyId;
	int bodyIdB = contact->edges[1].bodyId;

	// b2AddNonTouchingContact
	b2SolverSet* set = w.solverSets.data + b2_awakeSet;
	contact->colorIndex = B2_NULL_INDEX;
	contact->localIndex = set->contactSims.count;
	b2ContactSim* newSim = b2Array_Emplace( set->contactSims );
	memcpy( newSim, sim, sizeof *sim );

	b2RemoveContactFromGraph( &w, bodyIdA, bodyIdB, colorIndex, localIndex );
}

static void createJoint( int a, int b )
{
	b2Body* bodyA = w.bodies.data + a;
	b2Body* bodyB = w.bodies.data + b;
	int maxSetIndex = b2MaxInt( bodyA->setIndex, bodyB->setIndex );

	int jointId = b2AllocId( &w.jointIdPool );
	if ( jointId == w.joints.count )
	{
		b2Joint zero = { 0 };
		b2Array_Push( w.joints, zero );
	}
	printf( "(:joint" );
	gi( jointId );
	gi( a );
	gi( b );
	printf( ")\n" );

	b2Joint* joint = w.joints.data + jointId;
	joint->jointId = jointId;
	joint->type = b2_revoluteJoint;
	joint->generation += 1;
	joint->setIndex = B2_NULL_INDEX;
	joint->colorIndex = B2_NULL_INDEX;
	joint->localIndex = B2_NULL_INDEX;
	joint->islandId = B2_NULL_INDEX;
	joint->islandIndex = B2_NULL_INDEX;
	joint->edges[0].bodyId = a;
	joint->edges[0].prevKey = B2_NULL_INDEX;
	joint->edges[0].nextKey = B2_NULL_INDEX;
	joint->edges[1].bodyId = b;
	joint->edges[1].prevKey = B2_NULL_INDEX;
	joint->edges[1].nextKey = B2_NULL_INDEX;

	b2JointSim* jointSim;
	if ( bodyA->type != b2_dynamicBody && bodyB->type != b2_dynamicBody )
	{
		b2SolverSet* set = w.solverSets.data + b2_staticSet;
		joint->setIndex = b2_staticSet;
		joint->localIndex = set->jointSims.count;
		jointSim = b2Array_Emplace( set->jointSims );
		memset( jointSim, 0, sizeof *jointSim );
	}
	else if ( bodyA->setIndex == b2_awakeSet || bodyB->setIndex == b2_awakeSet )
	{
		if ( maxSetIndex >= b2_firstSleepingSet )
		{
			b2WakeSolverSet( &w, maxSetIndex );
		}
		joint->setIndex = b2_awakeSet;
		jointSim = b2CreateJointInGraph( &w, joint );
	}
	else
	{
		int setIndex = maxSetIndex;
		b2SolverSet* set = w.solverSets.data + setIndex;
		joint->setIndex = setIndex;
		joint->localIndex = set->jointSims.count;
		jointSim = b2Array_Emplace( set->jointSims );
		memset( jointSim, 0, sizeof *jointSim );
		jointSim->jointId = jointId;
		jointSim->bodyIdA = a;
		jointSim->bodyIdB = b;
		jointSim->type = b2_revoluteJoint;

		if ( bodyA->setIndex != bodyB->setIndex && bodyA->setIndex >= b2_firstSleepingSet &&
			 bodyB->setIndex >= b2_firstSleepingSet )
		{
			b2MergeSolverSets( &w, bodyA->setIndex, bodyB->setIndex );
			setIndex = bodyA->setIndex;
			jointSim = w.solverSets.data[setIndex].jointSims.data + joint->localIndex;
		}
	}

	jointSim->jointId = jointId;
	jointSim->bodyIdA = a;
	jointSim->bodyIdB = b;
	jointSim->type = b2_revoluteJoint;
	jointSim->constraintHertz = (float)jointId;

	if ( joint->setIndex > b2_disabledSet )
	{
		b2LinkJoint( &w, joint );
	}
}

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

static void dumpState( void )
{
	printf( "(:state\n (:sets" );
	for ( int s = 0; s < w.solverSets.count; ++s )
	{
		b2SolverSet* set = w.solverSets.data + s;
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
		b2GraphColor* color = w.constraintGraph.colors + k;
		printf( " (" );
		dumpContactSims( color->contactSims.data, color->contactSims.count );
		dumpJointSims( color->jointSims.data, color->jointSims.count );
		printf( " (" );
		for ( uint32_t i = 0; i < color->bodySet.blockCount; ++i ) gi( (long long)color->bodySet.bits[i] );
		printf( "))" );
	}
	printf( ")\n (:islands" );
	for ( int i = 0; i < w.islands.count; ++i )
	{
		b2Island* island = w.islands.data + i;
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
	for ( int i = 0; i < w.bodies.count; ++i )
	{
		b2Body* b = w.bodies.data + i;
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
	for ( int i = 0; i < w.contacts.count; ++i )
	{
		b2Contact* c = w.contacts.data + i;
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
	for ( int i = 0; i < w.joints.count; ++i )
	{
		b2Joint* j = w.joints.data + i;
		printf( " (" );
		gi( j->setIndex );
		gi( j->colorIndex );
		gi( j->localIndex );
		gi( j->islandId );
		gi( j->islandIndex );
		printf( ")" );
	}
	printf( ")\n (:events" );
	for ( int i = 0; i < w.bodyMoveEvents.count; ++i ) gb( w.bodyMoveEvents.data[i].fellAsleep );
	printf( ")\n (:misc" );
	gi( w.splitIslandId );
	gi( b2GetIdCount( &w.solverSetIdPool ) );
	gi( b2GetIdCount( &w.islandIdPool ) );
	printf( "))\n" );
}

static int randomPair( int* a, int* b )
{
	for ( int tries = 0; tries < 100; ++tries )
	{
		*a = (int)( grand() % BODY_COUNT );
		*b = (int)( grand() % BODY_COUNT );
		if ( *a != *b && ( bodyType( *a ) == b2_dynamicBody || bodyType( *b ) == b2_dynamicBody ) ) return 1;
	}
	return 0;
}

int main( void )
{
	memset( &w, 0, sizeof w );
	b2Capacity cap = { 0 };
	b2CreateGraph( &w.constraintGraph, &cap );
	w.bodyIdPool = b2CreateIdPool();
	w.solverSetIdPool = b2CreateIdPool();
	w.contactIdPool = b2CreateIdPool();
	w.jointIdPool = b2CreateIdPool();
	w.islandIdPool = b2CreateIdPool();
	w.stack = b2CreateStack( 2048 );
	w.splitIslandId = B2_NULL_INDEX;

	for ( int i = 0; i < 3; ++i )
	{
		b2SolverSet set = { 0 };
		set.setIndex = b2AllocId( &w.solverSetIdPool );
		b2Array_Push( w.solverSets, set );
	}

	for ( int i = 0; i < BODY_COUNT; ++i )
	{
		createBody( i );
	}

	// Move event i names body i; the odd bodies point at theirs. Event 5 is
	// stale (wrong generation) and so must not be marked.
	for ( int i = 0; i < BODY_COUNT; ++i )
	{
		b2BodyMoveEvent event = { 0 };
		event.bodyId = (b2BodyId){ i + 1, 0, (uint16_t)( i == 5 ? 7 : 1 ) };
		b2Array_Push( w.bodyMoveEvents, event );
	}

	dumpState();

	for ( int op = 0; op < OP_COUNT; ++op )
	{
		int r = (int)( grand() % 100 );
#ifdef NO_SLEEP
		if ( r >= 80 ) r = r % 80;
#endif
		if ( r < 25 )
		{
			int a, b;
			if ( w.contacts.count >= MAX_CONTACTS || randomPair( &a, &b ) == 0 ) continue;
			createContact( a, b );
		}
		else if ( r < 50 )
		{
			// a non-touching awake contact
			int candidates[MAX_CONTACTS], n = 0;
			for ( int i = 0; i < w.contacts.count; ++i )
			{
				b2Contact* c = w.contacts.data + i;
				if ( c->setIndex == b2_awakeSet && c->colorIndex == B2_NULL_INDEX ) candidates[n++] = i;
			}
			if ( n == 0 ) continue;
			beginTouch( candidates[grand() % (uint32_t)n] );
		}
		else if ( r < 64 )
		{
			int candidates[MAX_CONTACTS], n = 0;
			for ( int i = 0; i < w.contacts.count; ++i )
			{
				b2Contact* c = w.contacts.data + i;
				if ( c->setIndex == b2_awakeSet && c->colorIndex != B2_NULL_INDEX ) candidates[n++] = i;
			}
			if ( n == 0 ) continue;
			endTouch( candidates[grand() % (uint32_t)n] );
		}
		else if ( r < 72 )
		{
			int a, b;
			if ( w.joints.count >= MAX_JOINTS || randomPair( &a, &b ) == 0 ) continue;
			createJoint( a, b );
		}
		else if ( r < 80 )
		{
			b2SolverSet* awakeSet = w.solverSets.data + b2_awakeSet;
			int islandId = B2_NULL_INDEX;
			for ( int i = 0; i < awakeSet->islandSims.count; ++i )
			{
				b2Island* island = w.islands.data + awakeSet->islandSims.data[i].islandId;
				if ( island->constraintRemoveCount > 0 )
				{
					islandId = island->islandId;
					break;
				}
			}
			if ( islandId == B2_NULL_INDEX ) continue;
			printf( "(:split" );
			gi( islandId );
			printf( ")\n" );
			w.splitIslandId = islandId;
			b2SplitIslandTask( &w );
		}
		else if ( r < 90 )
		{
			b2SolverSet* awakeSet = w.solverSets.data + b2_awakeSet;
			if ( awakeSet->islandSims.count == 0 ) continue;
			int islandId = awakeSet->islandSims.data[grand() % (uint32_t)awakeSet->islandSims.count].islandId;
			printf( "(:sleep" );
			gi( islandId );
			printf( ")\n" );
			b2TrySleepIsland( &w, islandId );
		}
		else
		{
			int sets[64], n = 0;
			for ( int i = b2_firstSleepingSet; i < w.solverSets.count; ++i )
			{
				if ( w.solverSets.data[i].setIndex != B2_NULL_INDEX ) sets[n++] = i;
			}
			if ( n == 0 ) continue;
			if ( r < 96 || n < 2 )
			{
				int s = sets[grand() % (uint32_t)n];
				printf( "(:wake" );
				gi( s );
				printf( ")\n" );
				b2WakeSolverSet( &w, s );
			}
			else
			{
				int s1 = sets[grand() % (uint32_t)n];
				int s2 = sets[grand() % (uint32_t)n];
				if ( s1 == s2 ) continue;
				printf( "(:merge" );
				gi( s1 );
				gi( s2 );
				printf( ")\n" );
				b2MergeSolverSets( &w, s1, s2 );
			}
		}

		dumpState();
	}

	return 0;
}
