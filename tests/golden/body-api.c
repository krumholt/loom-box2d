// Golden data for src/body.lisp through the public API (needs the whole world,
// so the Lisp test skips itself until world.lisp, shape.lisp, the joints and
// the solver are merged).
//
// A script of operations on one world. Each record is
//   (OP ARGS...)  followed by  (dump BODIES POOL SETS ISLANDS GETTERS)
// The Lisp test reads the records in order, replays each OP with the Lisp API
// (bodies and joints are named by their index in a handle table, in creation
// order) and compares its own dump with the golden one.
//
//   BODIES   (:bodies (id gen setIndex localIndex headContactKey contactCount
//            headShapeId shapeCount headChainId headJointKey jointCount islandId
//            islandIndex bodyMoveIndex flags type mass inertia sleepThreshold
//            sleepTime safetyFactor name) ...)   every slot of world->bodies
//   POOL     (:pool nextIndex (free ids...))      world->bodyIdPool
//   SETS     (:sets (setIndex (SIM...) (STATE...) (islandIds...) contactSimCount
//            jointSimCount) ...)                  every slot of world->solverSets
//            SIM (bodyId p.x p.y q.c q.s center.x center.y rotation0.c rotation0.s
//                 center0.x center0.y localCenter.x localCenter.y force.x force.y
//                 torque invMass invInertia minExtent maxExtent linearDamping
//                 angularDamping gravityScale flags)
//            STATE (v.x v.y w flags dp.x dp.y dq.c dq.s)
//   ISLANDS  (:islands (islandId setIndex localIndex constraintRemoveCount (bodies...)
//            contactCount jointCount) ...)        every slot of world->islands
//   GETTERS  (:getters (handle GETTER-VALUES...) ...)  every live body handle, see dumpGetters

#include "body.h"
#include "island.h"
#include "physics_world.h"
#include "shape.h"
#include "solver_set.h"

#include "box2d/box2d.h"
#include "box2d/collision.h"
#include "box2d/math_functions.h"

#include "golden.h"

#include <string.h>

#define MAX_HANDLES 32

static b2WorldId g_worldId;
static b2BodyId g_bodies[MAX_HANDLES];
static bool g_alive[MAX_HANDLES];
static int g_bodyCount;
static b2JointId g_joints[MAX_HANDLES];
static int g_jointCount;

static b2World* W( void )
{
	return b2GetWorldFromId( g_worldId );
}

static void pv( b2Vec2 v )
{
	gf( v.x );
	gf( v.y );
}

static void pp( b2Pos p )
{
	gd( p.x );
	gd( p.y );
}

static void ps( const char* s )
{
	printf( " \"%s\"", s );
}

static void dumpBodies( b2World* w )
{
	printf( " (:bodies" );
	for ( int i = 0; i < w->bodies.count; ++i )
	{
		b2Body* b = w->bodies.data + i;
		printf( " (" );
		gi( b->id );
		gi( b->generation );
		gi( b->setIndex );
		gi( b->localIndex );
		gi( b->headContactKey );
		gi( b->contactCount );
		gi( b->headShapeId );
		gi( b->shapeCount );
		gi( b->headChainId );
		gi( b->headJointKey );
		gi( b->jointCount );
		gi( b->islandId );
		gi( b->islandIndex );
		gi( b->bodyMoveIndex );
		gi( b->flags );
		gi( b->type );
		gf( b->mass );
		gf( b->inertia );
		gf( b->sleepThreshold );
		gf( b->sleepTime );
		gf( b->safetyFactor );
		ps( b->name );
		printf( ")" );
	}
	printf( ")" );
}

static void dumpPool( b2World* w )
{
	printf( " (:pool" );
	gi( w->bodyIdPool.nextIndex );
	printf( " (" );
	for ( int i = 0; i < w->bodyIdPool.freeArray.count; ++i )
		gi( w->bodyIdPool.freeArray.data[i] );
	printf( "))" );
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
		{
			b2BodySim* s = set->bodySims.data + k;
			printf( "(" );
			gi( s->bodyId );
			pp( s->transform.p );
			gf( s->transform.q.c );
			gf( s->transform.q.s );
			pp( s->center );
			gf( s->rotation0.c );
			gf( s->rotation0.s );
			pp( s->center0 );
			pv( s->localCenter );
			pv( s->force );
			gf( s->torque );
			gf( s->invMass );
			gf( s->invInertia );
			gf( s->minExtent );
			gf( s->maxExtent );
			gf( s->linearDamping );
			gf( s->angularDamping );
			gf( s->gravityScale );
			gi( s->flags );
			printf( ")" );
		}
		printf( ") (" );
		for ( int k = 0; k < set->bodyStates.count; ++k )
		{
			b2BodyState* s = set->bodyStates.data + k;
			printf( "(" );
			pv( s->linearVelocity );
			gf( s->angularVelocity );
			gi( s->flags );
			pv( s->deltaPosition );
			gf( s->deltaRotation.c );
			gf( s->deltaRotation.s );
			printf( ")" );
		}
		printf( ") (" );
		for ( int k = 0; k < set->islandSims.count; ++k )
			gi( set->islandSims.data[k].islandId );
		printf( ")" );
		gi( set->contactSims.count );
		gi( set->jointSims.count );
		printf( ")" );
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
		gi( island->joints.count );
		printf( ")" );
	}
	printf( ")" );
}

// Every public getter of body.c, on one body.
static void dumpGetters( int handle )
{
	b2BodyId id = g_bodies[handle];
	printf( " (" );
	gi( handle );
	pp( b2Body_GetPosition( id ) );
	b2Rot q = b2Body_GetRotation( id );
	gf( q.c );
	gf( q.s );
	b2WorldTransform xf = b2Body_GetTransform( id );
	pp( xf.p );
	gf( xf.q.c );
	gf( xf.q.s );
	b2Pos probe = { xf.p.x + 1.5, xf.p.y - 2.25 };
	pv( b2Body_GetLocalPoint( id, probe ) );
	pp( b2Body_GetWorldPoint( id, (b2Vec2){ 0.3f, -0.7f } ) );
	pv( b2Body_GetLocalVector( id, (b2Vec2){ 0.6f, 0.8f } ) );
	pv( b2Body_GetWorldVector( id, (b2Vec2){ 0.6f, 0.8f } ) );
	pv( b2Body_GetLinearVelocity( id ) );
	gf( b2Body_GetAngularVelocity( id ) );
	pv( b2Body_GetLocalPointVelocity( id, (b2Vec2){ 0.3f, -0.7f } ) );
	pv( b2Body_GetWorldPointVelocity( id, probe ) );
	gi( b2Body_GetType( id ) );
	ps( b2Body_GetName( id ) );
	gf( b2Body_GetMass( id ) );
	gf( b2Body_GetRotationalInertia( id ) );
	pv( b2Body_GetLocalCenter( id ) );
	pp( b2Body_GetWorldCenter( id ) );
	b2MassData md = b2Body_GetMassData( id );
	gf( md.mass );
	pv( md.center );
	gf( md.rotationalInertia );
	gf( b2Body_GetLinearDamping( id ) );
	gf( b2Body_GetAngularDamping( id ) );
	gf( b2Body_GetGravityScale( id ) );
	gb( b2Body_IsAwake( id ) );
	gb( b2Body_IsEnabled( id ) );
	gb( b2Body_IsSleepingEnabled( id ) );
	gf( b2Body_GetSleepThreshold( id ) );
	gf( b2Body_GetSafetyFactor( id ) );
	gb( b2Body_IsFixedRotation( id ) );
	gb( b2Body_IsBullet( id ) );
	gb( b2Body_IsContactRecyclingEnabled( id ) );
	gi( b2Body_GetShapeCount( id ) );
	gi( b2Body_GetJointCount( id ) );
	gi( b2Body_GetContactCapacity( id ) );
	b2AABB box = b2Body_ComputeBounds( id );
	pv( box.lowerBound );
	pv( box.upperBound );
	gf( b2Body_GetMinExtent( id ) );
	gf( b2Body_GetMaxExtent( id ) );
	gf( b2Body_GetMaxExtentFromOrigin( id ) );

	// enumerations: shape ids, joint ids, contact data (ids and manifold summary)
	b2ShapeId shapes[16];
	int n = b2Body_GetShapes( id, shapes, 16 );
	printf( " (" );
	for ( int i = 0; i < n; ++i )
		gi( (long long)b2StoreShapeId( shapes[i] ) );
	printf( ")" );
	b2JointId joints[16];
	n = b2Body_GetJoints( id, joints, 16 );
	printf( " (" );
	for ( int i = 0; i < n; ++i )
		gi( (long long)b2StoreJointId( joints[i] ) );
	printf( ")" );
	b2ContactData data[16];
	n = b2Body_GetContactData( id, data, 16 );
	printf( " (" );
	for ( int i = 0; i < n; ++i )
	{
		printf( "(" );
		gi( data[i].contactId.index1 );
		gi( data[i].contactId.generation );
		gi( (long long)b2StoreShapeId( data[i].shapeIdA ) );
		gi( (long long)b2StoreShapeId( data[i].shapeIdB ) );
		gi( data[i].manifold.pointCount );
		pv( data[i].manifold.normal );
		printf( ")" );
	}
	printf( ")" );
	printf( ")" );
}

static void dump( void )
{
	b2World* w = W();
	printf( "(dump" );
	dumpBodies( w );
	dumpPool( w );
	dumpSets( w );
	dumpIslands( w );
	printf( " (:getters" );
	for ( int i = 0; i < g_bodyCount; ++i )
	{
		if ( g_alive[i] )
			dumpGetters( i );
	}
	printf( "))\n" );
}

// ---------------------------------------------------------------- operations

static int opBody( b2BodyType type, b2Pos p, float angle, bool awake, bool enabled, bool bullet, bool fixedRotation,
				   bool enableSleep, const char* name, b2Vec2 v, float w )
{
	b2BodyDef def = b2DefaultBodyDef();
	def.type = type;
	def.position = p;
	def.rotation = b2MakeRot( angle );
	def.isAwake = awake;
	def.isEnabled = enabled;
	def.isBullet = bullet;
	def.fixedRotation = fixedRotation;
	def.enableSleep = enableSleep;
	def.name = name;
	def.linearVelocity = v;
	def.angularVelocity = w;
	int handle = g_bodyCount++;
	printf( "(:body" );
	gi( type );
	pp( p );
	gf( def.rotation.c );
	gf( def.rotation.s );
	gb( awake );
	gb( enabled );
	gb( bullet );
	gb( fixedRotation );
	gb( enableSleep );
	if ( name )
		ps( name );
	else
		printf( " nil" );
	pv( v );
	gf( w );
	printf( ")\n" );
	g_bodies[handle] = b2CreateBody( g_worldId, &def );
	g_alive[handle] = true;
	dump();
	return handle;
}

static void opBox( int handle, float hx, float hy, b2Vec2 c, float angle, float density )
{
	b2ShapeDef sd = b2DefaultShapeDef();
	sd.density = density;
	b2Rot q = b2MakeRot( angle );
	b2Polygon box = b2MakeOffsetBox( hx, hy, c, q );
	printf( "(:box" );
	gi( handle );
	gf( hx );
	gf( hy );
	pv( c );
	gf( q.c );
	gf( q.s );
	gf( density );
	printf( ")\n" );
	b2CreatePolygonShape( g_bodies[handle], &sd, &box );
	dump();
}

static void opCircle( int handle, b2Vec2 c, float r, float density )
{
	b2ShapeDef sd = b2DefaultShapeDef();
	sd.density = density;
	b2Circle circle = { c, r };
	printf( "(:circle" );
	gi( handle );
	pv( c );
	gf( r );
	gf( density );
	printf( ")\n" );
	b2CreateCircleShape( g_bodies[handle], &sd, &circle );
	dump();
}

static void opJoint( int a, int b, bool collide )
{
	b2RevoluteJointDef def = b2DefaultRevoluteJointDef();
	def.base.bodyIdA = g_bodies[a];
	def.base.bodyIdB = g_bodies[b];
	def.base.collideConnected = collide;
	printf( "(:joint" );
	gi( a );
	gi( b );
	gb( collide );
	printf( ")\n" );
	g_joints[g_jointCount++] = b2CreateRevoluteJoint( g_worldId, &def );
	dump();
}

static void opStep( int count )
{
	printf( "(:step" );
	gi( count );
	printf( ")\n" );
	for ( int i = 0; i < count; ++i )
		b2World_Step( g_worldId, 1.0f / 60.0f, 4 );
	dump();
}

#define OP1( tag, call, handle )                                                                                                 \
	do                                                                                                                           \
	{                                                                                                                            \
		printf( "(" tag );                                                                                                       \
		gi( handle );                                                                                                            \
		printf( ")\n" );                                                                                                         \
		call( g_bodies[handle] );                                                                                                \
		dump();                                                                                                                  \
	}                                                                                                                            \
	while ( 0 )

#define OPB( tag, call, handle, flag )                                                                                           \
	do                                                                                                                           \
	{                                                                                                                            \
		printf( "(" tag );                                                                                                       \
		gi( handle );                                                                                                            \
		gb( flag );                                                                                                              \
		printf( ")\n" );                                                                                                         \
		call( g_bodies[handle], flag );                                                                                          \
		dump();                                                                                                                  \
	}                                                                                                                            \
	while ( 0 )

static void opSetType( int handle, b2BodyType type )
{
	printf( "(:set-type" );
	gi( handle );
	gi( type );
	printf( ")\n" );
	b2Body_SetType( g_bodies[handle], type );
	dump();
}

static void opDestroy( int handle )
{
	printf( "(:destroy" );
	gi( handle );
	printf( ")\n" );
	b2DestroyBody( g_bodies[handle] );
	g_alive[handle] = false;
	dump();
}

static void opSetTransform( int handle, b2Pos p, float angle )
{
	b2Rot q = b2MakeRot( angle );
	printf( "(:set-transform" );
	gi( handle );
	pp( p );
	gf( q.c );
	gf( q.s );
	printf( ")\n" );
	b2Body_SetTransform( g_bodies[handle], p, q );
	dump();
}

static void opVelocity( int handle, b2Vec2 v, float w )
{
	printf( "(:velocity" );
	gi( handle );
	pv( v );
	gf( w );
	printf( ")\n" );
	b2Body_SetLinearVelocity( g_bodies[handle], v );
	b2Body_SetAngularVelocity( g_bodies[handle], w );
	dump();
}

static void opTarget( int handle, b2Pos p, float angle, float dt, bool wake )
{
	b2WorldTransform target = { p, b2MakeRot( angle ) };
	printf( "(:target" );
	gi( handle );
	pp( p );
	gf( target.q.c );
	gf( target.q.s );
	gf( dt );
	gb( wake );
	printf( ")\n" );
	b2Body_SetTargetTransform( g_bodies[handle], target, dt, wake );
	dump();
}

static void opImpulse( int handle, b2Vec2 impulse, b2Pos point, bool wake )
{
	printf( "(:impulse" );
	gi( handle );
	pv( impulse );
	pp( point );
	gb( wake );
	printf( ")\n" );
	b2Body_ApplyLinearImpulse( g_bodies[handle], impulse, point, wake );
	dump();
}

static void opForce( int handle, b2Vec2 force, b2Pos point, float torque, bool wake )
{
	printf( "(:force" );
	gi( handle );
	pv( force );
	pp( point );
	gf( torque );
	gb( wake );
	printf( ")\n" );
	b2Body_ApplyForce( g_bodies[handle], force, point, wake );
	b2Body_ApplyForceToCenter( g_bodies[handle], force, wake );
	b2Body_ApplyTorque( g_bodies[handle], torque, wake );
	b2Body_ApplyLinearImpulseToCenter( g_bodies[handle], force, wake );
	b2Body_ApplyAngularImpulse( g_bodies[handle], torque, wake );
	dump();
}

static void opMassData( int handle, b2MassData md )
{
	printf( "(:mass-data" );
	gi( handle );
	gf( md.mass );
	pv( md.center );
	gf( md.rotationalInertia );
	printf( ")\n" );
	b2Body_SetMassData( g_bodies[handle], md );
	dump();
}

static void opName( int handle, const char* name )
{
	printf( "(:name" );
	gi( handle );
	if ( name )
		ps( name );
	else
		printf( " nil" );
	printf( ")\n" );
	b2Body_SetName( g_bodies[handle], name );
	dump();
}

static void opProperties( int handle, float linearDamping, float angularDamping, float gravityScale, float sleepThreshold,
						  float safetyFactor )
{
	printf( "(:properties" );
	gi( handle );
	gf( linearDamping );
	gf( angularDamping );
	gf( gravityScale );
	gf( sleepThreshold );
	gf( safetyFactor );
	printf( ")\n" );
	b2BodyId id = g_bodies[handle];
	b2Body_SetLinearDamping( id, linearDamping );
	b2Body_SetAngularDamping( id, angularDamping );
	b2Body_SetGravityScale( id, gravityScale );
	b2Body_SetSleepThreshold( id, sleepThreshold );
	b2Body_SetSafetyFactor( id, safetyFactor );
	dump();
}

int main( void )
{
	b2WorldDef wd = b2DefaultWorldDef();
	wd.gravity = (b2Vec2){ 0.0f, -10.0f };
	g_worldId = b2CreateWorld( &wd );
	printf( "(:world 0.0 -10.0)\n" );
	dump();

	b2Pos far = { 1.0e6 + 0.25, 5.0e5 - 0.5 };
	b2Pos zero = { 0.0, 0.0 };

	int ground = opBody( b2_staticBody, zero, 0.0f, true, true, false, false, true, "ground", b2Vec2_zero, 0.0f );
	opBox( ground, 20.0f, 1.0f, b2Vec2_zero, 0.0f, 0.0f );
	int a = opBody( b2_dynamicBody, far, 0.3f, true, true, false, false, true, "alpha", (b2Vec2){ 0.5f, -0.25f }, 0.75f );
	opBox( a, 0.5f, 0.25f, (b2Vec2){ 0.1f, 0.0f }, 0.2f, 1.5f );
	opCircle( a, (b2Vec2){ -0.4f, 0.3f }, 0.3f, 2.0f );
	int b = opBody( b2_dynamicBody, (b2Pos){ 0.5, 1.6 }, 0.0f, true, true, true, false, true, "a-very-long-name", b2Vec2_zero,
					0.0f );
	opBox( b, 0.5f, 0.5f, b2Vec2_zero, 0.0f, 1.0f );
	int c = opBody( b2_kinematicBody, (b2Pos){ 2.0, 4.0 }, 0.5f, true, true, false, false, true, NULL, (b2Vec2){ 1.0f, 0.0f },
					0.5f );
	opCircle( c, b2Vec2_zero, 0.5f, 1.0f );
	int d = opBody( b2_dynamicBody, (b2Pos){ -3.0, 1.55 }, 0.0f, false, true, false, false, true, "sleeper", b2Vec2_zero, 0.0f );
	opBox( d, 0.5f, 0.5f, b2Vec2_zero, 0.0f, 1.0f );
	int e = opBody( b2_dynamicBody, (b2Pos){ 5.0, 5.0 }, 0.0f, true, false, false, false, true, "disabled", b2Vec2_zero, 0.0f );
	opCircle( e, b2Vec2_zero, 0.25f, 1.0f );
	int f = opBody( b2_dynamicBody, (b2Pos){ -6.0, 1.6 }, 0.1f, true, true, false, true, false, "fixed", b2Vec2_zero, 2.0f );
	opBox( f, 0.5f, 0.5f, b2Vec2_zero, 0.0f, 1.0f );
	int h = opBody( b2_staticBody, (b2Pos){ far.x - 3.0, far.y + 1.0 }, 0.0f, true, true, false, false, true, "anchor", b2Vec2_zero,
					0.0f );

	opJoint( a, h, false );
	opJoint( b, ground, false );
	opJoint( d, f, false );
	opJoint( b, c, true );
	opJoint( e, f, false );

	opStep( 3 );

	// type changes with joints and contacts attached
	opSetType( b, b2_staticBody );
	opSetType( b, b2_kinematicBody );
	opSetType( b, b2_dynamicBody );
	opStep( 1 );
	opSetType( ground, b2_dynamicBody );
	opSetType( ground, b2_staticBody );
	opSetType( c, b2_dynamicBody );
	opStep( 1 );

	// enable / disable
	OP1( ":disable", b2Body_Disable, a );
	opSetType( a, b2_kinematicBody );
	OP1( ":enable", b2Body_Enable, a );
	OP1( ":disable", b2Body_Disable, ground );
	OP1( ":enable", b2Body_Enable, ground );
	OP1( ":enable", b2Body_Enable, e );
	opStep( 2 );

	// sleep and wake
	OPB( ":awake", b2Body_SetAwake, d, false );
	OPB( ":awake", b2Body_SetAwake, d, true );
	OPB( ":enable-sleep", b2Body_EnableSleeping, f, true );
	OPB( ":enable-sleep", b2Body_EnableSleeping, f, false );
	OPB( ":fixed-rotation", b2Body_SetFixedRotation, f, false );
	OPB( ":fixed-rotation", b2Body_SetFixedRotation, b, true );
	OPB( ":bullet", b2Body_SetBullet, b, false );
	OPB( ":recycling", b2Body_EnableContactRecycling, b, false );
	OPB( ":contact-events", b2Body_EnableContactEvents, b, false );
	OPB( ":hit-events", b2Body_EnableHitEvents, b, true );
	OP1( ":wake-touching", b2Body_WakeTouching, ground );

	// motion
	opSetTransform( a, (b2Pos){ far.x + 10.125, far.y + 3.0625 }, 1.1f );
	opVelocity( d, (b2Vec2){ 0.5f, 0.25f }, -0.5f );
	opTarget( c, (b2Pos){ 2.5, 4.25 }, 0.75f, 1.0f / 60.0f, true );
	opImpulse( d, (b2Vec2){ 3.0f, 1.0f }, (b2Pos){ -2.75, 1.75 }, true );
	opForce( f, (b2Vec2){ 4.0f, -2.0f }, (b2Pos){ -5.5, 1.25 }, 0.75f, true );
	OP1( ":clear-forces", b2Body_ClearForces, f );
	opMassData( f, (b2MassData){ 2.0f, { 0.1f, -0.05f }, 0.4f } );
	OP1( ":update-mass", b2Body_UpdateMassFromShapes, f );
	opName( d, "renamed-sleeper" );
	opName( d, NULL );
	opProperties( a, 0.5f, 0.25f, -1.0f, 0.1f, 0.2f );
	opStep( 2 );

	// destruction in various orders; slots and ids are reused
	opDestroy( b );
	opDestroy( d );
	int g = opBody( b2_dynamicBody, (b2Pos){ 1.0, 5.0 }, 0.0f, false, true, false, false, true, "reuse", b2Vec2_zero, 0.0f );
	opBox( g, 0.25f, 0.25f, b2Vec2_zero, 0.0f, 1.0f );
	opStep( 1 );
	opDestroy( ground );
	opStep( 1 );
	opDestroy( f );
	opDestroy( g );
	opDestroy( a );
	opDestroy( c );
	opDestroy( e );
	opDestroy( h );

	b2DestroyWorld( g_worldId );
	return 0;
}
