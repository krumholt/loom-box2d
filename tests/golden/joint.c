// Golden data for src/joint.lisp: joint creation, the generic joint API and
// destruction on a real world, without stepping.
//
// A script of operations on one world. Each record is
//   (OP ARGS...)  followed by  (dump JOINTS JPOOL BODIES SETS COLORS ISLANDS CONTACTS SHAPES GETTERS)
// The Lisp test replays each OP with the Lisp API (bodies and joints are named
// by their index in a handle table, in creation order) and compares its own
// dump with the golden one.
//
//   JOINTS   (:joints (jointId generation setIndex colorIndex localIndex
//            e0.bodyId e0.prevKey e0.nextKey e1.bodyId e1.prevKey e1.nextKey
//            islandId islandIndex drawScale type collideConnected) ...)  every slot
//   JPOOL    (:jpool nextIndex (free ids...))
//   BODIES   (:bodies (id setIndex localIndex headJointKey jointCount islandId
//            islandIndex headContactKey contactCount) ...)
//   SETS     (:sets (setIndex (bodyIds...) (islandIds...) contactSimCount (JOINTSIM...)) ...)
//   COLORS   (:colors (colorIndex (bodySet bits...) (JOINTSIM...)) ...)  all 24
//   ISLANDS  (:islands (islandId setIndex localIndex constraintRemoveCount
//            (bodies...) contactCount ((jointId bodyA bodyB)...)) ...)
//   CONTACTS (:contacts nextIndex (free...) (contactId setIndex colorIndex localIndex
//            edges(6) islandId islandIndex shapeIdA shapeIdB flags) ...)
//   SHAPES   (:shapes (shapeId proxyKey leafMoved) ...)
//   GETTERS  (:getters (handle type bodyA bodyB world lfA(4) lfB(4) collide linearSeparation
//            angularSeparation hertz dampingRatio forceThreshold torqueThreshold) ...)
//
//   JOINTSIM (jointId bodyIdA bodyIdB type localFrameA(4) localFrameB(4) invMassA invMassB
//            invIA invIB constraintHertz constraintDampingRatio constraintSoftness(3)
//            forceThreshold torqueThreshold MEMBER...)  MEMBER: every field of the
//            union member of the type, in struct order (b2Transform p.x p.y q.c q.s,
//            b2Mat22 cx.x cx.y cy.x cy.y, b2Softness biasRate massScale impulseScale)
//
// Joint ops print (:joint TYPE ha hb lfA(4) lfB(4) forceThreshold torqueThreshold
// constraintHertz constraintDampingRatio drawScale collideConnected FIELDS...) with
// FIELDS the type's def fields in struct order (internalValue excluded).

#include "body.h"
#include "constraint_graph.h"
#include "contact.h"
#include "dynamic_tree.h"
#include "island.h"
#include "joint.h"
#include "physics_world.h"
#include "shape.h"
#include "solver_set.h"

#include "box2d/box2d.h"
#include "box2d/collision.h"
#include "box2d/math_functions.h"

#include "golden.h"
#include "joint-dump.h"

#define MAX_HANDLES 64

static b2WorldId g_worldId;
static b2BodyId g_bodies[MAX_HANDLES];
static int g_bodyCount;
static b2JointId g_joints[MAX_HANDLES];
static bool g_jointAlive[MAX_HANDLES];
static int g_jointCount;

static b2World* W( void )
{
	return b2GetWorldFromId( g_worldId );
}

static void dumpJoints( b2World* w )
{
	printf( " (:joints" );
	for ( int i = 0; i < w->joints.count; ++i )
	{
		b2Joint* j = w->joints.data + i;
		printf( " (" );
		gi( j->jointId );
		gi( j->generation );
		gi( j->setIndex );
		gi( j->colorIndex );
		gi( j->localIndex );
		for ( int k = 0; k < 2; ++k )
		{
			gi( j->edges[k].bodyId );
			gi( j->edges[k].prevKey );
			gi( j->edges[k].nextKey );
		}
		gi( j->islandId );
		gi( j->islandIndex );
		gf( j->drawScale );
		gi( j->type );
		gb( j->collideConnected );
		printf( ")" );
	}
	printf( ")" );
	printf( " (:jpool" );
	gi( w->jointIdPool.nextIndex );
	printf( " (" );
	for ( int i = 0; i < w->jointIdPool.freeArray.count; ++i )
		gi( w->jointIdPool.freeArray.data[i] );
	printf( "))" );
}

static void dumpBodies( b2World* w )
{
	printf( " (:bodies" );
	for ( int i = 0; i < w->bodies.count; ++i )
	{
		b2Body* b = w->bodies.data + i;
		printf( " (" );
		gi( b->id );
		gi( b->setIndex );
		gi( b->localIndex );
		gi( b->headJointKey );
		gi( b->jointCount );
		gi( b->islandId );
		gi( b->islandIndex );
		gi( b->headContactKey );
		gi( b->contactCount );
		printf( ")" );
	}
	printf( ")" );
}

static void dumpSets( b2World* w )
{
	printf( " (:sets" );
	for ( int i = 0; i < w->solverSets.count; ++i )
	{
		b2SolverSet* set = w->solverSets.data + i;
		printf( " (" );
		gi( set->setIndex );
		printf( " (" );
		for ( int k = 0; k < set->bodySims.count; ++k )
			gi( set->bodySims.data[k].bodyId );
		printf( ") (" );
		for ( int k = 0; k < set->islandSims.count; ++k )
			gi( set->islandSims.data[k].islandId );
		printf( ")" );
		gi( set->contactSims.count );
		printf( " (" );
		for ( int k = 0; k < set->jointSims.count; ++k )
			dumpJointSim( set->jointSims.data + k );
		printf( "))" );
	}
	printf( ")" );
}

static void dumpColors( b2World* w )
{
	printf( " (:colors" );
	for ( int i = 0; i < B2_GRAPH_COLOR_COUNT; ++i )
	{
		b2GraphColor* color = w->constraintGraph.colors + i;
		printf( " (" );
		gi( i );
		printf( " (" );
		for ( uint32_t k = 0; k < color->bodySet.blockCount * 64; ++k )
		{
			if ( b2GetBit( &color->bodySet, k ) )
				gi( k );
		}
		printf( ") (" );
		for ( int k = 0; k < color->jointSims.count; ++k )
			dumpJointSim( color->jointSims.data + k );
		printf( "))" );
	}
	printf( ")" );
}

static void dumpIslands( b2World* w )
{
	printf( " (:islands" );
	for ( int i = 0; i < w->islands.count; ++i )
	{
		b2Island* island = w->islands.data + i;
		printf( " (" );
		gi( island->islandId );
		gi( island->setIndex );
		gi( island->localIndex );
		gi( island->constraintRemoveCount );
		printf( " (" );
		for ( int k = 0; k < island->bodies.count; ++k )
			gi( island->bodies.data[k] );
		printf( ")" );
		gi( island->contacts.count );
		printf( " (" );
		for ( int k = 0; k < island->joints.count; ++k )
		{
			b2JointLink* link = island->joints.data + k;
			printf( "(" );
			gi( link->jointId );
			gi( link->bodyIdA );
			gi( link->bodyIdB );
			printf( ")" );
		}
		printf( "))" );
	}
	printf( ")" );
}

static void dumpContacts( b2World* w )
{
	printf( " (:contacts" );
	gi( w->contactIdPool.nextIndex );
	printf( " (" );
	for ( int i = 0; i < w->contactIdPool.freeArray.count; ++i )
		gi( w->contactIdPool.freeArray.data[i] );
	printf( ")" );
	for ( int i = 0; i < w->contacts.count; ++i )
	{
		b2Contact* c = w->contacts.data + i;
		printf( " (" );
		gi( c->contactId );
		gi( c->setIndex );
		gi( c->colorIndex );
		gi( c->localIndex );
		for ( int k = 0; k < 2; ++k )
		{
			gi( c->edges[k].bodyId );
			gi( c->edges[k].prevKey );
			gi( c->edges[k].nextKey );
		}
		gi( c->islandId );
		gi( c->islandIndex );
		gi( c->shapeIdA );
		gi( c->shapeIdB );
		gi( c->flags );
		printf( ")" );
	}
	printf( ")" );
}

static bool leafMoved( b2World* w, int proxyKey )
{
	if ( proxyKey == B2_NULL_INDEX )
		return false;
	b2DynamicTree* tree = w->broadPhase.trees + B2_PROXY_TYPE( proxyKey );
	int node = tree->proxies[B2_PROXY_ID( proxyKey )].node;
	return ( tree->nodes[node].flagIndex & B2_MOVED_NODE ) != 0;
}

static void dumpShapes( b2World* w )
{
	printf( " (:shapes" );
	for ( int i = 0; i < w->shapes.count; ++i )
	{
		b2Shape* s = w->shapes.data + i;
		printf( " (" );
		gi( s->id );
		gi( s->proxyKey );
		gb( s->id != B2_NULL_INDEX && leafMoved( w, s->proxyKey ) );
		printf( ")" );
	}
	printf( ")" );
}

static void dumpGetters( int handle )
{
	b2JointId id = g_joints[handle];
	printf( " (" );
	gi( handle );
	gi( b2Joint_GetType( id ) );
	gi( (long long)b2StoreBodyId( b2Joint_GetBodyA( id ) ) );
	gi( (long long)b2StoreBodyId( b2Joint_GetBodyB( id ) ) );
	gi( (long long)b2StoreWorldId( b2Joint_GetWorld( id ) ) );
	pxf( b2Joint_GetLocalFrameA( id ) );
	pxf( b2Joint_GetLocalFrameB( id ) );
	gb( b2Joint_GetCollideConnected( id ) );
	gf( b2Joint_GetLinearSeparation( id ) );
	gf( b2Joint_GetAngularSeparation( id ) );
	float hertz, damping;
	b2Joint_GetConstraintTuning( id, &hertz, &damping );
	gf( hertz );
	gf( damping );
	gf( b2Joint_GetForceThreshold( id ) );
	gf( b2Joint_GetTorqueThreshold( id ) );
	printf( ")" );
}

static void dump( void )
{
	b2World* w = W();
	printf( "(dump" );
	dumpJoints( w );
	dumpBodies( w );
	dumpSets( w );
	dumpColors( w );
	dumpIslands( w );
	dumpContacts( w );
	dumpShapes( w );
	printf( " (:getters" );
	for ( int i = 0; i < g_jointCount; ++i )
	{
		if ( g_jointAlive[i] )
			dumpGetters( i );
	}
	printf( "))\n" );
}

// ---------------------------------------------------------------- operations

static int opBody( b2BodyType type, b2Pos p, float angle, bool awake, bool enabled )
{
	b2BodyDef def = b2DefaultBodyDef();
	def.type = type;
	def.position = p;
	def.rotation = b2MakeRot( angle );
	def.isAwake = awake;
	def.isEnabled = enabled;
	int handle = g_bodyCount++;
	printf( "(:body" );
	gi( type );
	gd( p.x );
	gd( p.y );
	gf( def.rotation.c );
	gf( def.rotation.s );
	gb( awake );
	gb( enabled );
	printf( ")\n" );
	g_bodies[handle] = b2CreateBody( g_worldId, &def );
	dump();
	return handle;
}

static void opBox( int handle, float hx, float hy )
{
	b2ShapeDef sd = b2DefaultShapeDef();
	b2Polygon box = b2MakeBox( hx, hy );
	printf( "(:box" );
	gi( handle );
	gf( hx );
	gf( hy );
	printf( ")\n" );
	b2CreatePolygonShape( g_bodies[handle], &sd, &box );
	dump();
}

static void opCircle( int handle, float r )
{
	b2ShapeDef sd = b2DefaultShapeDef();
	b2Circle circle = { { 0.0f, 0.0f }, r };
	printf( "(:circle" );
	gi( handle );
	gf( r );
	printf( ")\n" );
	b2CreateCircleShape( g_bodies[handle], &sd, &circle );
	dump();
}

static void opContact( int shapeIdA, int shapeIdB )
{
	printf( "(:contact" );
	gi( shapeIdA );
	gi( shapeIdB );
	printf( ")\n" );
	b2World* w = W();
	b2CreateContact( w, w->shapes.data + shapeIdA, w->shapes.data + shapeIdB );
	dump();
}

static void opClearMoved( void )
{
	printf( "(:clear-moved)\n" );
	b2World* w = W();
	for ( int i = 0; i < w->shapes.count; ++i )
	{
		b2Shape* s = w->shapes.data + i;
		if ( s->id == B2_NULL_INDEX || s->proxyKey == B2_NULL_INDEX )
			continue;
		b2DynamicTree* tree = w->broadPhase.trees + B2_PROXY_TYPE( s->proxyKey );
		int node = tree->proxies[B2_PROXY_ID( s->proxyKey )].node;
		tree->nodes[node].flagIndex &= ~B2_MOVED_NODE;
	}
	dump();
}

static void printBase( int type, int a, int b, const b2JointDef* d )
{
	printf( "(:joint" );
	gi( type );
	gi( a );
	gi( b );
	pxf( d->localFrameA );
	pxf( d->localFrameB );
	gf( d->forceThreshold );
	gf( d->torqueThreshold );
	gf( d->constraintHertz );
	gf( d->constraintDampingRatio );
	gf( d->drawScale );
	gb( d->collideConnected );
}

static void setBase( b2JointDef* d, int a, int b, b2Transform lfA, b2Transform lfB, bool collide )
{
	d->bodyIdA = g_bodies[a];
	d->bodyIdB = g_bodies[b];
	d->localFrameA = lfA;
	d->localFrameB = lfB;
	d->collideConnected = collide;
}

static int finishJoint( b2JointId id )
{
	printf( ")\n" );
	int handle = g_jointCount++;
	g_joints[handle] = id;
	g_jointAlive[handle] = true;
	dump();
	return handle;
}

static int opDistance( b2DistanceJointDef d, int a, int b )
{
	printBase( b2_distanceJoint, a, b, &d.base );
	gf( d.length );
	gb( d.enableSpring );
	gf( d.lowerSpringForce );
	gf( d.upperSpringForce );
	gf( d.hertz );
	gf( d.dampingRatio );
	gb( d.enableLimit );
	gf( d.minLength );
	gf( d.maxLength );
	gb( d.enableMotor );
	gf( d.maxMotorForce );
	gf( d.motorSpeed );
	return finishJoint( b2CreateDistanceJoint( g_worldId, &d ) );
}

static int opFilter( b2FilterJointDef d, int a, int b )
{
	printBase( b2_filterJoint, a, b, &d.base );
	return finishJoint( b2CreateFilterJoint( g_worldId, &d ) );
}

static int opMotor( b2MotorJointDef d, int a, int b )
{
	printBase( b2_motorJoint, a, b, &d.base );
	pv( d.linearVelocity );
	gf( d.maxVelocityForce );
	gf( d.angularVelocity );
	gf( d.maxVelocityTorque );
	gf( d.linearHertz );
	gf( d.linearDampingRatio );
	gf( d.maxSpringForce );
	gf( d.angularHertz );
	gf( d.angularDampingRatio );
	gf( d.maxSpringTorque );
	return finishJoint( b2CreateMotorJoint( g_worldId, &d ) );
}

static int opMover( b2MoverJointDef d, int a, int b )
{
	printBase( b2_moverJoint, a, b, &d.base );
	pv( d.linearVelocity );
	pv( d.maxVelocityForce );
	return finishJoint( b2CreateMoverJoint( g_worldId, &d ) );
}

static int opPogo( b2PogoJointDef d, int a, int b )
{
	printBase( b2_pogoJoint, a, b, &d.base );
	pv( d.normal );
	gf( d.hertz );
	gf( d.dampingRatio );
	gf( d.restLength );
	gf( d.maxTensionForce );
	gf( d.maxCompressionForce );
	gf( d.impulse );
	gf( d.velocity );
	return finishJoint( b2CreatePogoJoint( g_worldId, &d ) );
}

static int opPrismatic( b2PrismaticJointDef d, int a, int b )
{
	printBase( b2_prismaticJoint, a, b, &d.base );
	gb( d.enableSpring );
	gf( d.hertz );
	gf( d.dampingRatio );
	gf( d.targetTranslation );
	gb( d.enableLimit );
	gf( d.lowerTranslation );
	gf( d.upperTranslation );
	gb( d.enableMotor );
	gf( d.maxMotorForce );
	gf( d.motorSpeed );
	return finishJoint( b2CreatePrismaticJoint( g_worldId, &d ) );
}

static int opRevolute( b2RevoluteJointDef d, int a, int b )
{
	printBase( b2_revoluteJoint, a, b, &d.base );
	gf( d.targetAngle );
	gb( d.enableSpring );
	gf( d.hertz );
	gf( d.dampingRatio );
	gf( d.maxSpringTorque );
	gb( d.enableLimit );
	gf( d.lowerAngle );
	gf( d.upperAngle );
	gb( d.enableMotor );
	gf( d.maxMotorTorque );
	gf( d.motorSpeed );
	return finishJoint( b2CreateRevoluteJoint( g_worldId, &d ) );
}

static int opWeld( b2WeldJointDef d, int a, int b )
{
	printBase( b2_weldJoint, a, b, &d.base );
	gf( d.linearHertz );
	gf( d.angularHertz );
	gf( d.linearDampingRatio );
	gf( d.angularDampingRatio );
	return finishJoint( b2CreateWeldJoint( g_worldId, &d ) );
}

static int opWheel( b2WheelJointDef d, int a, int b )
{
	printBase( b2_wheelJoint, a, b, &d.base );
	gb( d.enableSpring );
	gf( d.hertz );
	gf( d.dampingRatio );
	gb( d.enableLimit );
	gf( d.lowerTranslation );
	gf( d.upperTranslation );
	gb( d.enableMotor );
	gf( d.maxMotorTorque );
	gf( d.motorSpeed );
	return finishJoint( b2CreateWheelJoint( g_worldId, &d ) );
}

static int opMotionLock( b2MotionLockJointDef d, int a, int b )
{
	printBase( b2_motionLockJoint, a, b, &d.base );
	gb( d.lockLinearX );
	gb( d.lockLinearY );
	return finishJoint( b2CreateMotionLockJoint( g_worldId, &d ) );
}

static void opFrames( int handle, b2Transform a, b2Transform b )
{
	printf( "(:frames" );
	gi( handle );
	pxf( a );
	pxf( b );
	printf( ")\n" );
	b2Joint_SetLocalFrameA( g_joints[handle], a );
	b2Joint_SetLocalFrameB( g_joints[handle], b );
	dump();
}

static void opTuning( int handle, float hertz, float damping, float force, float torque )
{
	printf( "(:tuning" );
	gi( handle );
	gf( hertz );
	gf( damping );
	gf( force );
	gf( torque );
	printf( ")\n" );
	b2Joint_SetConstraintTuning( g_joints[handle], hertz, damping );
	b2Joint_SetForceThreshold( g_joints[handle], force );
	b2Joint_SetTorqueThreshold( g_joints[handle], torque );
	dump();
}

static void opCollide( int handle, bool flag )
{
	printf( "(:collide" );
	gi( handle );
	gb( flag );
	printf( ")\n" );
	b2Joint_SetCollideConnected( g_joints[handle], flag );
	dump();
}

static void opWake( int handle )
{
	printf( "(:wake" );
	gi( handle );
	printf( ")\n" );
	b2Joint_WakeBodies( g_joints[handle] );
	dump();
}

static void opDestroyJoint( int handle )
{
	printf( "(:destroy-joint" );
	gi( handle );
	printf( ")\n" );
	b2DestroyJoint( g_joints[handle] );
	g_jointAlive[handle] = false;
	dump();
}

static void opDestroyBody( int handle )
{
	printf( "(:destroy-body" );
	gi( handle );
	printf( ")\n" );
	// the joints attached to the body die with it
	b2World* w = W();
	b2Body* body = w->bodies.data + ( g_bodies[handle].index1 - 1 );
	for ( int i = 0; i < g_jointCount; ++i )
	{
		if ( g_jointAlive[i] == false )
			continue;
		b2Joint* j = w->joints.data + ( g_joints[i].index1 - 1 );
		if ( j->edges[0].bodyId == body->id || j->edges[1].bodyId == body->id )
			g_jointAlive[i] = false;
	}
	b2DestroyBody( g_bodies[handle] );
	dump();
}

static b2Transform T( float x, float y, float angle )
{
	return (b2Transform){ { x, y }, b2MakeRot( angle ) };
}

int main( void )
{
	b2WorldDef wd = b2DefaultWorldDef();
	wd.gravity = (b2Vec2){ 0.0f, -10.0f };
	g_worldId = b2CreateWorld( &wd );
	printf( "(:world 0.0 -10.0)\n" );
	dump();

	b2Pos far = { 1.0e6 + 0.25, 5.0e5 - 0.5 };

	int ground = opBody( b2_staticBody, (b2Pos){ 0.0, 0.0 }, 0.0f, true, true );
	opBox( ground, 20.0f, 1.0f );
	int A = opBody( b2_dynamicBody, (b2Pos){ 0.0, 2.0 }, 0.0f, true, true );
	opBox( A, 0.5f, 0.5f );
	int B = opBody( b2_dynamicBody, (b2Pos){ 1.0, 2.0 }, 0.2f, true, true );
	opBox( B, 0.5f, 0.5f );
	int K = opBody( b2_kinematicBody, (b2Pos){ 3.0, 0.0 }, 0.0f, true, true );
	opCircle( K, 0.5f );
	int S1 = opBody( b2_dynamicBody, (b2Pos){ -3.0, 2.0 }, 0.0f, false, true );
	opBox( S1, 0.5f, 0.5f );
	int S2 = opBody( b2_dynamicBody, (b2Pos){ -5.0, 2.0 }, 0.1f, false, true );
	opBox( S2, 0.5f, 0.5f );
	int D = opBody( b2_dynamicBody, (b2Pos){ 5.0, 5.0 }, 0.0f, true, false );
	opCircle( D, 0.25f );
	int F = opBody( b2_dynamicBody, far, 0.3f, true, true );
	opBox( F, 0.5f, 0.25f );
	int H = opBody( b2_staticBody, (b2Pos){ far.x - 3.0, far.y + 1.0 }, 0.0f, true, true );
	int S3 = opBody( b2_dynamicBody, (b2Pos){ -7.0, 2.0 }, 0.0f, false, true );
	opBox( S3, 0.5f, 0.5f );
	int E = opBody( b2_dynamicBody, (b2Pos){ 2.0, 3.0 }, 0.4f, true, true );
	opBox( E, 0.25f, 0.25f );
	opCircle( E, 0.3f );
	int S4 = opBody( b2_dynamicBody, (b2Pos){ -9.0, 2.0 }, 0.0f, false, true );
	opBox( S4, 0.5f, 0.5f );

	// shape ids: ground 0, A 1, B 2, K 3, S1 4, S2 5, D 6, F 7, S3 8, E 9 10, S4 11
	opContact( 1, 2 );
	opContact( 2, 9 );

	// joint 0: revolute A-ground, out-of-range angles are clamped
	{
		b2RevoluteJointDef d = b2DefaultRevoluteJointDef();
		setBase( &d.base, A, ground, T( 0.0f, -1.0f, 0.0f ), T( 0.0f, 1.0f, 0.25f ), false );
		d.targetAngle = 5.0f;
		d.enableSpring = true;
		d.hertz = 2.0f;
		d.dampingRatio = 0.5f;
		d.maxSpringTorque = -3.0f;
		d.enableLimit = true;
		d.lowerAngle = -4.0f;
		d.upperAngle = 3.5f;
		d.enableMotor = true;
		d.maxMotorTorque = 10.0f;
		d.motorSpeed = 1.5f;
		opRevolute( d, A, ground );
	}
	// joint 1: distance A-B, destroys the A-B contact; lengths clamped
	{
		b2DistanceJointDef d = b2DefaultDistanceJointDef();
		setBase( &d.base, A, B, T( 0.25f, 0.0f, 0.0f ), T( -0.25f, 0.1f, 0.0f ), false );
		d.length = 0.001f;
		d.enableSpring = true;
		d.lowerSpringForce = -5.0f;
		d.upperSpringForce = 7.0f;
		d.hertz = 3.0f;
		d.dampingRatio = 0.25f;
		d.enableLimit = true;
		d.minLength = 2.0f;
		d.maxLength = 1.0f;
		d.base.constraintHertz = 30.0f;
		d.base.drawScale = 0.5f;
		opDistance( d, A, B );
	}
	// joint 2: prismatic kinematic-static goes to the static set; limits swapped
	{
		b2PrismaticJointDef d = b2DefaultPrismaticJointDef();
		setBase( &d.base, K, ground, T( 0.0f, 0.0f, 0.5f ), T( 3.0f, 0.0f, 0.5f ), true );
		d.enableSpring = true;
		d.hertz = 1.0f;
		d.dampingRatio = 0.7f;
		d.targetTranslation = 0.5f;
		d.enableLimit = true;
		d.lowerTranslation = 2.0f;
		d.upperTranslation = -1.0f;
		d.enableMotor = true;
		d.maxMotorForce = 100.0f;
		d.motorSpeed = -0.5f;
		opPrismatic( d, K, ground );
	}
	// joint 3: weld sleeping-static goes to the sleeping set
	{
		b2WeldJointDef d = b2DefaultWeldJointDef();
		setBase( &d.base, S1, ground, T( 0.5f, 0.0f, 0.0f ), T( -2.5f, 2.0f, 0.0f ), false );
		d.linearHertz = 0.0f;
		d.angularHertz = 5.0f;
		d.linearDampingRatio = 1.0f;
		d.angularDampingRatio = 0.5f;
		opWeld( d, S1, ground );
	}
	// joint 4: wheel between two sleeping sets merges them
	{
		b2WheelJointDef d = b2DefaultWheelJointDef();
		setBase( &d.base, S1, S2, T( -0.5f, 0.0f, 0.3f ), T( 0.5f, 0.0f, 0.0f ), false );
		d.enableLimit = true;
		d.lowerTranslation = 0.5f;
		d.upperTranslation = -0.5f;
		d.enableMotor = true;
		d.maxMotorTorque = 3.0f;
		d.motorSpeed = 2.0f;
		opWheel( d, S1, S2 );
	}
	// joint 5: motor awake-sleeping wakes the sleeping set
	{
		b2MotorJointDef d = b2DefaultMotorJointDef();
		setBase( &d.base, A, S3, T( 0.0f, 0.0f, 0.0f ), T( 0.0f, 0.0f, 0.0f ), true );
		d.linearVelocity = (b2Vec2){ 1.0f, -2.0f };
		d.maxVelocityForce = 10.0f;
		d.angularVelocity = 0.5f;
		d.maxVelocityTorque = 4.0f;
		d.linearHertz = 2.0f;
		d.linearDampingRatio = 0.9f;
		d.maxSpringForce = 50.0f;
		d.angularHertz = 1.0f;
		d.angularDampingRatio = 0.3f;
		d.maxSpringTorque = 20.0f;
		d.base.forceThreshold = 100.0f;
		d.base.torqueThreshold = 0.0f;
		opMotor( d, A, S3 );
	}
	// joint 6: filter with a disabled body goes to the disabled set
	{
		b2FilterJointDef d = b2DefaultFilterJointDef();
		setBase( &d.base, D, A, T( 0.0f, 0.0f, 0.0f ), T( 0.0f, 0.0f, 0.0f ), false );
		opFilter( d, D, A );
	}
	// joint 7: mover kinematic-dynamic
	{
		b2MoverJointDef d = b2DefaultMoverJointDef();
		setBase( &d.base, K, B, T( 0.0f, 0.5f, 0.0f ), T( 0.0f, -0.5f, 0.0f ), true );
		d.linearVelocity = (b2Vec2){ 0.5f, 0.25f };
		d.maxVelocityForce = (b2Vec2){ 30.0f, 40.0f };
		opMover( d, K, B );
	}
	// joint 8: pogo far from the origin
	{
		b2PogoJointDef d = b2DefaultPogoJointDef();
		setBase( &d.base, F, H, T( 0.0f, -0.25f, 0.0f ), T( 3.0f, -1.5f, 0.0f ), false );
		d.normal = (b2Vec2){ 0.0f, 1.0f };
		d.hertz = 4.0f;
		d.dampingRatio = 0.8f;
		d.restLength = 1.5f;
		d.maxTensionForce = 7.0f;
		d.maxCompressionForce = 9.0f;
		d.impulse = 0.125f;
		d.velocity = -0.5f;
		opPogo( d, F, H );
	}
	// joint 9: motion lock B-E
	{
		b2MotionLockJointDef d = b2DefaultMotionLockJointDef();
		setBase( &d.base, B, E, T( 0.5f, 0.5f, 0.7f ), T( -0.25f, 0.0f, -0.2f ), false );
		d.lockLinearX = true;
		d.lockLinearY = false;
		opMotionLock( d, B, E );
	}
	// joints 10, 11: more revolutes A-B take further colors
	{
		b2RevoluteJointDef d = b2DefaultRevoluteJointDef();
		setBase( &d.base, A, B, T( 0.5f, 0.0f, 0.0f ), T( -0.5f, 0.0f, 0.0f ), true );
		opRevolute( d, A, B );
		d.enableLimit = true;
		d.lowerAngle = -0.5f;
		d.upperAngle = 0.25f;
		opRevolute( d, A, B );
	}
	// joint 12: weld sleeping-static, then wake its bodies
	int j12;
	{
		b2WeldJointDef d = b2DefaultWeldJointDef();
		setBase( &d.base, S4, ground, T( 0.0f, 0.0f, 0.0f ), T( -9.0f, 2.0f, 0.0f ), false );
		d.linearHertz = 2.0f;
		j12 = opWeld( d, S4, ground );
	}
	opWake( j12 );
	// joint 13: wheel and joint 14: prismatic on awake dynamic pairs
	{
		b2WheelJointDef d = b2DefaultWheelJointDef();
		setBase( &d.base, E, ground, T( 0.0f, 0.0f, 0.0f ), T( 2.0f, 3.0f, 1.0f ), false );
		opWheel( d, E, ground );
	}
	{
		b2PrismaticJointDef d = b2DefaultPrismaticJointDef();
		setBase( &d.base, B, E, T( 0.0f, 0.0f, 0.0f ), T( 0.0f, 0.0f, 0.0f ), false );
		d.enableLimit = true;
		d.lowerTranslation = -0.25f;
		d.upperTranslation = 0.125f;
		opPrismatic( d, B, E );
	}

	// generic setters
	opFrames( 9, T( 0.125f, -0.25f, 1.2f ), T( 0.0f, 0.375f, -0.6f ) );
	opTuning( 1, 15.0f, 1.0f, 5.0f, 0.0f );
	opTuning( 4, 0.0f, 0.0f, 0.0f, 1.0e6f );

	// collide connected: marking proxies and destroying contacts
	opContact( 1, 2 );
	opClearMoved();
	opCollide( 10, true );
	opClearMoved();
	opCollide( 7, false );
	opCollide( 7, true );
	opClearMoved();
	opCollide( 0, true );
	opCollide( 0, true );
	opCollide( 2, false );
	opCollide( 2, true );
	opCollide( 10, false );
	opContact( 2, 10 );
	opCollide( 9, true );
	opCollide( 9, false );

	// destruction in various orders; ids are reused
	opDestroyJoint( 10 );
	opDestroyJoint( 3 );
	opDestroyJoint( 6 );
	{
		b2RevoluteJointDef d = b2DefaultRevoluteJointDef();
		setBase( &d.base, A, B, T( 0.0f, 0.5f, 0.0f ), T( 0.0f, -0.5f, 0.0f ), false );
		opRevolute( d, A, B );
	}
	{
		b2DistanceJointDef d = b2DefaultDistanceJointDef();
		setBase( &d.base, S2, ground, T( 0.0f, 0.0f, 0.0f ), T( -5.0f, 1.0f, 0.0f ), false );
		d.length = 1.0f;
		d.maxLength = 3.0f;
		opDistance( d, S2, ground );
	}
	opDestroyJoint( 2 );
	opDestroyJoint( 4 );
	opDestroyBody( B );
	opDestroyJoint( 0 );
	{
		b2WeldJointDef d = b2DefaultWeldJointDef();
		setBase( &d.base, E, A, T( 0.0f, 0.0f, 0.0f ), T( 0.0f, 0.0f, 0.0f ), false );
		opWeld( d, E, A );
	}
	opDestroyBody( ground );
	for ( int i = 0; i < g_jointCount; ++i )
	{
		if ( g_jointAlive[i] )
			opDestroyJoint( i );
	}

	b2DestroyWorld( g_worldId );
	return 0;
}
