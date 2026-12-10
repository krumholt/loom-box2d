// Golden data for src/joint.lisp with the solver: a scene with every joint
// type connecting bodies, stepped 60 times (needs the joint types, the
// contact solver and solver.c, so the Lisp test skips itself until they are
// merged).
//
// The scene is built from records the Lisp test replays:
//   (:body TYPE px py c s)  (:box H hx hy)  (:circle H r)
//   (:joint ...)   as in joint.c (FIELDS in def struct order)
//   (:collide JOINT FLAG)  between steps, b2Joint_SetCollideConnected
// then 60 times
//   (step N (:bodies (px py c s vx vy w awake) ...)
//           (:joints (handle JOINTSIM fx fy torque linearSeparation angularSeparation) ...)
//           (:events (jointHandle...))
//           (:contacts count touching))
// where JOINTSIM is joint.c's (b2GetJointSim of the joint).

#include "body.h"
#include "contact.h"
#include "joint.h"
#include "physics_world.h"
#include "solver_set.h"

#include "box2d/box2d.h"
#include "box2d/collision.h"
#include "box2d/math_functions.h"

#include "golden.h"
#include "joint-dump.h"

#define MAX_HANDLES 32

static b2WorldId g_worldId;
static b2BodyId g_bodies[MAX_HANDLES];
static int g_bodyCount;
static b2JointId g_joints[MAX_HANDLES];
static int g_jointCount;

static b2Transform T( float x, float y, float angle )
{
	return (b2Transform){ { x, y }, b2MakeRot( angle ) };
}

static int body( b2BodyType type, b2Pos p, float angle )
{
	b2BodyDef def = b2DefaultBodyDef();
	def.type = type;
	def.position = p;
	def.rotation = b2MakeRot( angle );
	printf( "(:body" );
	gi( type );
	gd( p.x );
	gd( p.y );
	gf( def.rotation.c );
	gf( def.rotation.s );
	printf( ")\n" );
	g_bodies[g_bodyCount] = b2CreateBody( g_worldId, &def );
	return g_bodyCount++;
}

static void box( int h, float hx, float hy )
{
	b2ShapeDef sd = b2DefaultShapeDef();
	b2Polygon p = b2MakeBox( hx, hy );
	printf( "(:box" );
	gi( h );
	gf( hx );
	gf( hy );
	printf( ")\n" );
	b2CreatePolygonShape( g_bodies[h], &sd, &p );
}

static void circle( int h, float r )
{
	b2ShapeDef sd = b2DefaultShapeDef();
	b2Circle c = { { 0.0f, 0.0f }, r };
	printf( "(:circle" );
	gi( h );
	gf( r );
	printf( ")\n" );
	b2CreateCircleShape( g_bodies[h], &sd, &c );
}

static void printBase( int type, int a, int b, b2JointDef* d, b2Transform lfA, b2Transform lfB, bool collide )
{
	d->bodyIdA = g_bodies[a];
	d->bodyIdB = g_bodies[b];
	d->localFrameA = lfA;
	d->localFrameB = lfB;
	d->collideConnected = collide;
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

static void finish( b2JointId id )
{
	printf( ")\n" );
	g_joints[g_jointCount++] = id;
}

static void collide( int handle, bool flag )
{
	printf( "(:collide" );
	gi( handle );
	gb( flag );
	printf( ")\n" );
	b2Joint_SetCollideConnected( g_joints[handle], flag );
}

static void step( int n )
{
	b2World_Step( g_worldId, 1.0f / 60.0f, 4 );
	b2World* w = b2GetWorldFromId( g_worldId );

	printf( "(step" );
	gi( n );
	printf( " (:bodies" );
	for ( int i = 0; i < g_bodyCount; ++i )
	{
		b2BodyId id = g_bodies[i];
		printf( " (" );
		b2WorldTransform xf = b2Body_GetTransform( id );
		gd( xf.p.x );
		gd( xf.p.y );
		gf( xf.q.c );
		gf( xf.q.s );
		pv( b2Body_GetLinearVelocity( id ) );
		gf( b2Body_GetAngularVelocity( id ) );
		gb( b2Body_IsAwake( id ) );
		printf( ")" );
	}
	printf( ") (:joints" );
	for ( int i = 0; i < g_jointCount; ++i )
	{
		b2JointId id = g_joints[i];
		b2Joint* joint = b2GetJointFullId( w, id );
		printf( " (" );
		gi( i );
		dumpJointSim( b2GetJointSim( w, joint ) );
		pv( b2Joint_GetConstraintForce( id ) );
		// b2GetJointConstraintTorque has no case for the mover and pogo joints
		int type = b2Joint_GetType( id );
		gf( type == b2_moverJoint || type == b2_pogoJoint ? 0.0f : b2Joint_GetConstraintTorque( id ) );
		gf( type == b2_moverJoint || type == b2_pogoJoint ? 0.0f : b2Joint_GetLinearSeparation( id ) );
		gf( type == b2_moverJoint || type == b2_pogoJoint ? 0.0f : b2Joint_GetAngularSeparation( id ) );
		printf( ")" );
	}
	printf( ") (:events" );
	b2JointEvents events = b2World_GetJointEvents( g_worldId );
	for ( int i = 0; i < events.count; ++i )
	{
		for ( int k = 0; k < g_jointCount; ++k )
		{
			if ( B2_ID_EQUALS( events.jointEvents[i].jointId, g_joints[k] ) )
				gi( k );
		}
	}
	printf( ") (:contacts" );
	int touching = 0;
	for ( int i = 0; i < w->contacts.count; ++i )
	{
		b2Contact* c = w->contacts.data + i;
		if ( c->contactId != B2_NULL_INDEX && ( c->flags & b2_contactTouchingFlag ) )
			touching += 1;
	}
	gi( b2World_GetCounters( g_worldId ).contactCount );
	gi( touching );
	printf( "))\n" );
}

int main( void )
{
	b2WorldDef wd = b2DefaultWorldDef();
	wd.gravity = (b2Vec2){ 0.0f, -10.0f };
	g_worldId = b2CreateWorld( &wd );

	int ground = body( b2_staticBody, (b2Pos){ 0.0, 0.0 }, 0.0f );
	box( ground, 20.0f, 0.5f );
	// a pendulum: revolute to the ground, then a distance-jointed bob
	int arm = body( b2_dynamicBody, (b2Pos){ -4.0, 4.0 }, 0.3f );
	box( arm, 1.0f, 0.125f );
	int bob = body( b2_dynamicBody, (b2Pos){ -2.5, 3.0 }, 0.0f );
	circle( bob, 0.25f );
	// a slider with a wheel
	int slider = body( b2_dynamicBody, (b2Pos){ 3.0, 1.5 }, 0.0f );
	box( slider, 0.5f, 0.25f );
	int wheel = body( b2_dynamicBody, (b2Pos){ 3.5, 1.0 }, 0.0f );
	circle( wheel, 0.3f );
	// welded to the bob
	int welded = body( b2_dynamicBody, (b2Pos){ -2.5, 2.5 }, 0.1f );
	box( welded, 0.2f, 0.2f );
	// driven by a motor joint
	int driven = body( b2_dynamicBody, (b2Pos){ 0.0, 3.0 }, 0.0f );
	box( driven, 0.3f, 0.3f );
	// locked to move along x
	int locked = body( b2_dynamicBody, (b2Pos){ 6.0, 2.0 }, 0.0f );
	box( locked, 0.25f, 0.25f );
	// a character-like body on a pogo and a mover joint
	int hopper = body( b2_dynamicBody, (b2Pos){ -7.0, 1.5 }, 0.0f );
	circle( hopper, 0.4f );
	// boxes resting on the ground, one filter-jointed to the slider
	int crate = body( b2_dynamicBody, (b2Pos){ 1.5, 0.75 }, 0.0f );
	box( crate, 0.25f, 0.25f );
	int crate2 = body( b2_dynamicBody, (b2Pos){ 2.0, 1.25 }, 0.0f );
	box( crate2, 0.25f, 0.25f );

	{
		b2RevoluteJointDef d = b2DefaultRevoluteJointDef();
		d.base.forceThreshold = 20.0f;
		printBase( b2_revoluteJoint, ground, arm, &d.base, T( -5.0f, 4.0f, 0.0f ), T( -1.0f, 0.0f, 0.0f ), false );
		d.enableLimit = true;
		d.lowerAngle = -1.0f;
		d.upperAngle = 0.5f;
		d.enableMotor = true;
		d.maxMotorTorque = 5.0f;
		d.motorSpeed = 1.0f;
		d.enableSpring = true;
		d.hertz = 1.0f;
		d.dampingRatio = 0.3f;
		d.targetAngle = 0.25f;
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
		finish( b2CreateRevoluteJoint( g_worldId, &d ) );
	}
	{
		b2DistanceJointDef d = b2DefaultDistanceJointDef();
		printBase( b2_distanceJoint, arm, bob, &d.base, T( 1.0f, 0.0f, 0.0f ), T( 0.0f, 0.0f, 0.0f ), false );
		d.length = 1.25f;
		d.enableSpring = true;
		d.hertz = 4.0f;
		d.dampingRatio = 0.5f;
		d.enableLimit = true;
		d.minLength = 1.0f;
		d.maxLength = 1.5f;
		d.enableMotor = true;
		d.maxMotorForce = 2.0f;
		d.motorSpeed = 0.5f;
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
		finish( b2CreateDistanceJoint( g_worldId, &d ) );
	}
	{
		b2PrismaticJointDef d = b2DefaultPrismaticJointDef();
		d.base.torqueThreshold = 1.0f;
		printBase( b2_prismaticJoint, ground, slider, &d.base, T( 3.0f, 1.5f, 0.2f ), T( 0.0f, 0.0f, 0.2f ), false );
		d.enableSpring = true;
		d.hertz = 2.0f;
		d.dampingRatio = 0.5f;
		d.targetTranslation = 0.5f;
		d.enableLimit = true;
		d.lowerTranslation = -1.0f;
		d.upperTranslation = 1.0f;
		d.enableMotor = true;
		d.maxMotorForce = 10.0f;
		d.motorSpeed = 0.75f;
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
		finish( b2CreatePrismaticJoint( g_worldId, &d ) );
	}
	{
		b2WheelJointDef d = b2DefaultWheelJointDef();
		printBase( b2_wheelJoint, slider, wheel, &d.base, T( 0.5f, -0.5f, 1.5707963f ), T( 0.0f, 0.0f, 0.0f ), false );
		d.enableLimit = true;
		d.lowerTranslation = -0.25f;
		d.upperTranslation = 0.25f;
		d.enableMotor = true;
		d.maxMotorTorque = 2.0f;
		d.motorSpeed = -3.0f;
		gb( d.enableSpring );
		gf( d.hertz );
		gf( d.dampingRatio );
		gb( d.enableLimit );
		gf( d.lowerTranslation );
		gf( d.upperTranslation );
		gb( d.enableMotor );
		gf( d.maxMotorTorque );
		gf( d.motorSpeed );
		finish( b2CreateWheelJoint( g_worldId, &d ) );
	}
	{
		b2WeldJointDef d = b2DefaultWeldJointDef();
		printBase( b2_weldJoint, bob, welded, &d.base, T( 0.0f, -0.5f, 0.0f ), T( 0.0f, 0.0f, -0.1f ), false );
		d.linearHertz = 5.0f;
		d.angularHertz = 0.0f;
		d.linearDampingRatio = 0.7f;
		d.angularDampingRatio = 0.0f;
		gf( d.linearHertz );
		gf( d.angularHertz );
		gf( d.linearDampingRatio );
		gf( d.angularDampingRatio );
		finish( b2CreateWeldJoint( g_worldId, &d ) );
	}
	{
		b2MotorJointDef d = b2DefaultMotorJointDef();
		d.base.forceThreshold = 0.0f;
		printBase( b2_motorJoint, ground, driven, &d.base, T( 0.0f, 3.5f, 0.0f ), T( 0.0f, 0.0f, 0.0f ), false );
		d.linearVelocity = (b2Vec2){ 0.5f, 0.0f };
		d.maxVelocityForce = 50.0f;
		d.angularVelocity = 1.0f;
		d.maxVelocityTorque = 10.0f;
		d.linearHertz = 3.0f;
		d.linearDampingRatio = 1.0f;
		d.maxSpringForce = 100.0f;
		d.angularHertz = 2.0f;
		d.angularDampingRatio = 0.5f;
		d.maxSpringTorque = 20.0f;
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
		finish( b2CreateMotorJoint( g_worldId, &d ) );
	}
	{
		b2MotionLockJointDef d = b2DefaultMotionLockJointDef();
		printBase( b2_motionLockJoint, ground, locked, &d.base, T( 6.0f, 2.0f, 0.3f ), T( 0.0f, 0.0f, 0.0f ), false );
		d.lockLinearX = false;
		d.lockLinearY = true;
		gb( d.lockLinearX );
		gb( d.lockLinearY );
		finish( b2CreateMotionLockJoint( g_worldId, &d ) );
	}
	{
		b2PogoJointDef d = b2DefaultPogoJointDef();
		printBase( b2_pogoJoint, ground, hopper, &d.base, T( -7.0f, 0.5f, 0.0f ), T( 0.0f, 0.0f, 0.0f ), false );
		d.normal = (b2Vec2){ 0.0f, 1.0f };
		d.hertz = 5.0f;
		d.dampingRatio = 0.5f;
		d.restLength = 1.25f;
		d.maxTensionForce = 5.0f;
		d.maxCompressionForce = 50.0f;
		pv( d.normal );
		gf( d.hertz );
		gf( d.dampingRatio );
		gf( d.restLength );
		gf( d.maxTensionForce );
		gf( d.maxCompressionForce );
		gf( d.impulse );
		gf( d.velocity );
		finish( b2CreatePogoJoint( g_worldId, &d ) );
	}
	{
		b2MoverJointDef d = b2DefaultMoverJointDef();
		printBase( b2_moverJoint, ground, hopper, &d.base, T( 0.0f, 0.0f, 0.0f ), T( 0.0f, 0.0f, 0.0f ), false );
		d.linearVelocity = (b2Vec2){ 1.0f, 0.0f };
		d.maxVelocityForce = (b2Vec2){ 20.0f, 0.0f };
		pv( d.linearVelocity );
		pv( d.maxVelocityForce );
		finish( b2CreateMoverJoint( g_worldId, &d ) );
	}
	{
		b2FilterJointDef d = b2DefaultFilterJointDef();
		printBase( b2_filterJoint, crate, crate2, &d.base, T( 0.0f, 0.0f, 0.0f ), T( 0.0f, 0.0f, 0.0f ), false );
		finish( b2CreateFilterJoint( g_worldId, &d ) );
	}
	{
		// collideConnected between the slider and the crates' neighbour
		b2RevoluteJointDef d = b2DefaultRevoluteJointDef();
		d.base.torqueThreshold = 0.0f;
		printBase( b2_revoluteJoint, crate2, slider, &d.base, T( 0.25f, 0.0f, 0.0f ), T( -0.75f, -0.25f, 0.0f ), true );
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
		finish( b2CreateRevoluteJoint( g_worldId, &d ) );
	}

	for ( int i = 1; i <= 60; ++i )
	{
		if ( i == 20 )
		{
			collide( 9, true );
			collide( 10, false );
		}
		if ( i == 40 )
		{
			collide( 9, false );
			collide( 10, true );
		}
		step( i );
	}

	b2DestroyWorld( g_worldId );
	return 0;
}
