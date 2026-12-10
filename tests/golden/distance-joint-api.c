// Golden data for the typed public API of the distance, motion-lock, motor,
// mover, pogo and weld joints (b2DistanceJoint_* ... b2WeldJoint_*), on a real
// world: a ground box and two dynamic boxes made with the public API, one joint
// of the type made with b2Create<Type>Joint, then a script of API calls, some
// separated by world steps.
//
// One form per joint type:
//   (api TYPE OP...)
//   OP  ("lisp-function-name" (ARGS...) (RESULTS...))  -- called with the joint id first
//     | (:step)                                         -- b2World_Step( world, 1/60, 4 )
// Vector arguments and results are flattened (x y). The setup below is repeated
// by the Lisp test (%JB-API-SETUP in tests/distance-joint.lisp).

#include "box2d/box2d.h"
#include "box2d/math_functions.h"

#include "golden.h"

#include <stdbool.h>

static b2WorldId g_world;
static b2JointId g_joint;
static b2BodyId g_bodyA;
static b2BodyId g_bodyB;

static void setup( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	g_world = b2CreateWorld( &worldDef );

	b2BodyDef bodyDef = b2DefaultBodyDef();
	b2BodyId ground = b2CreateBody( g_world, &bodyDef );
	b2ShapeDef shapeDef = b2DefaultShapeDef();
	b2Polygon box = b2MakeBox( 10.0f, 1.0f );
	b2CreatePolygonShape( ground, &shapeDef, &box );

	bodyDef.type = b2_dynamicBody;
	bodyDef.position = (b2Pos){ -1.0, 3.0 };
	g_bodyA = b2CreateBody( g_world, &bodyDef );
	box = b2MakeBox( 0.5f, 0.5f );
	b2CreatePolygonShape( g_bodyA, &shapeDef, &box );

	bodyDef.position = (b2Pos){ 1.0, 4.0 };
	bodyDef.rotation = b2MakeRot( 0.3f );
	g_bodyB = b2CreateBody( g_world, &bodyDef );
	box = b2MakeBox( 0.25f, 0.75f );
	b2CreatePolygonShape( g_bodyB, &shapeDef, &box );
}

static void setBase( b2JointDef* base )
{
	base->bodyIdA = g_bodyA;
	base->bodyIdB = g_bodyB;
	base->localFrameA.p = (b2Vec2){ 0.2f, 0.1f };
	base->localFrameA.q = b2MakeRot( 0.4f );
	base->localFrameB.p = (b2Vec2){ -0.1f, 0.3f };
	base->localFrameB.q = b2MakeRot( -0.2f );
}

static void begin( const char* type )
{
	printf( "(api %s", type );
}

static void end( void )
{
	printf( ")\n" );
	b2DestroyWorld( g_world );
}

static void step( void )
{
	b2World_Step( g_world, 1.0f / 60.0f, 4 );
	printf( "\n (:step)" );
}

// op printing: name, then args, then results
static void op( const char* name )
{
	printf( "\n (\"%s\" (", name );
}
static void res( void )
{
	printf( ") (" );
}
static void done( void )
{
	printf( "))" );
}
static void pv( b2Vec2 v )
{
	gf( v.x );
	gf( v.y );
}

#define GET_F( name, call )                                                                                                  \
	do                                                                                                                       \
	{                                                                                                                        \
		op( name );                                                                                                          \
		res();                                                                                                               \
		gf( call );                                                                                                          \
		done();                                                                                                              \
	}                                                                                                                        \
	while ( 0 )
#define GET_B( name, call )                                                                                                  \
	do                                                                                                                       \
	{                                                                                                                        \
		op( name );                                                                                                          \
		res();                                                                                                               \
		gb( call );                                                                                                          \
		done();                                                                                                              \
	}                                                                                                                        \
	while ( 0 )
#define GET_V( name, call )                                                                                                  \
	do                                                                                                                       \
	{                                                                                                                        \
		op( name );                                                                                                          \
		res();                                                                                                               \
		pv( call );                                                                                                          \
		done();                                                                                                              \
	}                                                                                                                        \
	while ( 0 )
#define SET_F( name, fcn, x )                                                                                                \
	do                                                                                                                       \
	{                                                                                                                        \
		op( name );                                                                                                          \
		gf( x );                                                                                                             \
		res();                                                                                                               \
		fcn( g_joint, x );                                                                                                   \
		done();                                                                                                              \
	}                                                                                                                        \
	while ( 0 )
#define SET_B( name, fcn, x )                                                                                                \
	do                                                                                                                       \
	{                                                                                                                        \
		op( name );                                                                                                          \
		gb( x );                                                                                                             \
		res();                                                                                                               \
		fcn( g_joint, x );                                                                                                   \
		done();                                                                                                              \
	}                                                                                                                        \
	while ( 0 )
#define SET_V( name, fcn, x, y )                                                                                             \
	do                                                                                                                       \
	{                                                                                                                        \
		op( name );                                                                                                          \
		gf( x );                                                                                                             \
		gf( y );                                                                                                             \
		res();                                                                                                               \
		fcn( g_joint, (b2Vec2){ x, y } );                                                                                    \
		done();                                                                                                              \
	}                                                                                                                        \
	while ( 0 )

static void distanceJoint( void )
{
	setup();
	b2DistanceJointDef def = b2DefaultDistanceJointDef();
	setBase( &def.base );
	def.length = 2.0f;
	def.maxLength = 3.0f;
	g_joint = b2CreateDistanceJoint( g_world, &def );
	begin( ":distance" );
	GET_F( "distance-joint-get-rest-length", b2DistanceJoint_GetRestLength( g_joint ) );
	SET_F( "distance-joint-set-rest-length", b2DistanceJoint_SetRestLength, 0.001f );
	GET_F( "distance-joint-get-rest-length", b2DistanceJoint_GetRestLength( g_joint ) );
	SET_F( "distance-joint-set-rest-length", b2DistanceJoint_SetRestLength, 2.5f );
	GET_F( "distance-joint-get-rest-length", b2DistanceJoint_GetRestLength( g_joint ) );
	GET_B( "distance-joint-is-limit-enabled", b2DistanceJoint_IsLimitEnabled( g_joint ) );
	SET_B( "distance-joint-set-limit-enabled", b2DistanceJoint_EnableLimit, true );
	GET_B( "distance-joint-is-limit-enabled", b2DistanceJoint_IsLimitEnabled( g_joint ) );
	op( "distance-joint-set-limits" );
	gf( 3.0f );
	gf( 1.0f );
	res();
	b2DistanceJoint_SetLimits( g_joint, 3.0f, 1.0f );
	done();
	GET_F( "distance-joint-get-lower-limit", b2DistanceJoint_GetLowerLimit( g_joint ) );
	GET_F( "distance-joint-get-upper-limit", b2DistanceJoint_GetUpperLimit( g_joint ) );
	op( "distance-joint-set-limits" );
	gf( 0.0f );
	gf( 1e12f );
	res();
	b2DistanceJoint_SetLimits( g_joint, 0.0f, 1e12f );
	done();
	GET_F( "distance-joint-get-lower-limit", b2DistanceJoint_GetLowerLimit( g_joint ) );
	GET_F( "distance-joint-get-upper-limit", b2DistanceJoint_GetUpperLimit( g_joint ) );
	op( "distance-joint-set-limits" );
	gf( 1.5f );
	gf( 3.0f );
	res();
	b2DistanceJoint_SetLimits( g_joint, 1.5f, 3.0f );
	done();
	GET_B( "distance-joint-is-spring-enabled", b2DistanceJoint_IsSpringEnabled( g_joint ) );
	SET_B( "distance-joint-set-spring-enabled", b2DistanceJoint_EnableSpring, true );
	GET_B( "distance-joint-is-spring-enabled", b2DistanceJoint_IsSpringEnabled( g_joint ) );
	SET_F( "distance-joint-set-spring-hertz", b2DistanceJoint_SetSpringHertz, 4.0f );
	SET_F( "distance-joint-set-spring-damping-ratio", b2DistanceJoint_SetSpringDampingRatio, 0.5f );
	GET_F( "distance-joint-get-spring-hertz", b2DistanceJoint_GetSpringHertz( g_joint ) );
	GET_F( "distance-joint-get-spring-damping-ratio", b2DistanceJoint_GetSpringDampingRatio( g_joint ) );
	op( "distance-joint-set-spring-force-range" );
	gf( -5.0f );
	gf( 7.0f );
	res();
	b2DistanceJoint_SetSpringForceRange( g_joint, -5.0f, 7.0f );
	done();
	{
		float lower, upper;
		b2DistanceJoint_GetSpringForceRange( g_joint, &lower, &upper );
		op( "distance-joint-get-spring-force-range" );
		res();
		gf( lower );
		gf( upper );
		done();
	}
	GET_B( "distance-joint-is-motor-enabled", b2DistanceJoint_IsMotorEnabled( g_joint ) );
	SET_B( "distance-joint-set-motor-enabled", b2DistanceJoint_EnableMotor, true );
	GET_B( "distance-joint-is-motor-enabled", b2DistanceJoint_IsMotorEnabled( g_joint ) );
	SET_F( "distance-joint-set-target-motor-speed", b2DistanceJoint_SetTargetMotorSpeed, 1.5f );
	GET_F( "distance-joint-get-target-motor-speed", b2DistanceJoint_GetTargetMotorSpeed( g_joint ) );
	SET_F( "distance-joint-set-max-motor-force", b2DistanceJoint_SetMaxMotorForce, 20.0f );
	GET_F( "distance-joint-get-max-motor-force", b2DistanceJoint_GetMaxMotorForce( g_joint ) );
	GET_F( "distance-joint-get-current-length", b2DistanceJoint_GetCurrentLength( g_joint ) );
	for ( int i = 0; i < 3; ++i )
	{
		step();
		GET_F( "distance-joint-get-current-length", b2DistanceJoint_GetCurrentLength( g_joint ) );
		GET_F( "distance-joint-get-spring-force", b2DistanceJoint_GetSpringForce( g_joint ) );
		GET_F( "distance-joint-get-current-motor-force", b2DistanceJoint_GetCurrentMotorForce( g_joint ) );
	}
	SET_B( "distance-joint-set-motor-enabled", b2DistanceJoint_EnableMotor, true );
	GET_F( "distance-joint-get-current-motor-force", b2DistanceJoint_GetCurrentMotorForce( g_joint ) );
	SET_B( "distance-joint-set-motor-enabled", b2DistanceJoint_EnableMotor, false );
	GET_F( "distance-joint-get-current-motor-force", b2DistanceJoint_GetCurrentMotorForce( g_joint ) );
	SET_B( "distance-joint-set-spring-enabled", b2DistanceJoint_EnableSpring, false );
	GET_F( "distance-joint-get-spring-force", b2DistanceJoint_GetSpringForce( g_joint ) );
	step();
	GET_F( "distance-joint-get-current-length", b2DistanceJoint_GetCurrentLength( g_joint ) );
	SET_F( "distance-joint-set-rest-length", b2DistanceJoint_SetRestLength, 1e12f );
	GET_F( "distance-joint-get-rest-length", b2DistanceJoint_GetRestLength( g_joint ) );
	end();
}

static void weldJoint( void )
{
	setup();
	b2WeldJointDef def = b2DefaultWeldJointDef();
	setBase( &def.base );
	def.linearHertz = 2.0f;
	g_joint = b2CreateWeldJoint( g_world, &def );
	begin( ":weld" );
	GET_F( "weld-joint-get-linear-hertz", b2WeldJoint_GetLinearHertz( g_joint ) );
	GET_F( "weld-joint-get-linear-damping-ratio", b2WeldJoint_GetLinearDampingRatio( g_joint ) );
	GET_F( "weld-joint-get-angular-hertz", b2WeldJoint_GetAngularHertz( g_joint ) );
	GET_F( "weld-joint-get-angular-damping-ratio", b2WeldJoint_GetAngularDampingRatio( g_joint ) );
	SET_F( "weld-joint-set-linear-hertz", b2WeldJoint_SetLinearHertz, 5.0f );
	SET_F( "weld-joint-set-linear-damping-ratio", b2WeldJoint_SetLinearDampingRatio, 0.25f );
	SET_F( "weld-joint-set-angular-hertz", b2WeldJoint_SetAngularHertz, 3.0f );
	SET_F( "weld-joint-set-angular-damping-ratio", b2WeldJoint_SetAngularDampingRatio, 1.5f );
	GET_F( "weld-joint-get-linear-hertz", b2WeldJoint_GetLinearHertz( g_joint ) );
	GET_F( "weld-joint-get-linear-damping-ratio", b2WeldJoint_GetLinearDampingRatio( g_joint ) );
	GET_F( "weld-joint-get-angular-hertz", b2WeldJoint_GetAngularHertz( g_joint ) );
	GET_F( "weld-joint-get-angular-damping-ratio", b2WeldJoint_GetAngularDampingRatio( g_joint ) );
	step();
	GET_F( "weld-joint-get-linear-hertz", b2WeldJoint_GetLinearHertz( g_joint ) );
	end();
}

static void motorJoint( void )
{
	setup();
	b2MotorJointDef def = b2DefaultMotorJointDef();
	setBase( &def.base );
	def.maxVelocityForce = 100.0f;
	g_joint = b2CreateMotorJoint( g_world, &def );
	begin( ":motor" );
	GET_V( "motor-joint-get-linear-velocity", b2MotorJoint_GetLinearVelocity( g_joint ) );
	SET_V( "%motor-joint-set-linear-velocity", b2MotorJoint_SetLinearVelocity, 1.25f, -0.5f );
	GET_V( "motor-joint-get-linear-velocity", b2MotorJoint_GetLinearVelocity( g_joint ) );
	SET_F( "motor-joint-set-angular-velocity", b2MotorJoint_SetAngularVelocity, 0.75f );
	GET_F( "motor-joint-get-angular-velocity", b2MotorJoint_GetAngularVelocity( g_joint ) );
	SET_F( "motor-joint-set-max-velocity-torque", b2MotorJoint_SetMaxVelocityTorque, 30.0f );
	GET_F( "motor-joint-get-max-velocity-torque", b2MotorJoint_GetMaxVelocityTorque( g_joint ) );
	SET_F( "motor-joint-set-max-velocity-force", b2MotorJoint_SetMaxVelocityForce, 60.0f );
	GET_F( "motor-joint-get-max-velocity-force", b2MotorJoint_GetMaxVelocityForce( g_joint ) );
	SET_F( "motor-joint-set-linear-hertz", b2MotorJoint_SetLinearHertz, 2.0f );
	GET_F( "motor-joint-get-linear-hertz", b2MotorJoint_GetLinearHertz( g_joint ) );
	SET_F( "motor-joint-set-linear-damping-ratio", b2MotorJoint_SetLinearDampingRatio, 0.8f );
	GET_F( "motor-joint-get-linear-damping-ratio", b2MotorJoint_GetLinearDampingRatio( g_joint ) );
	SET_F( "motor-joint-set-angular-hertz", b2MotorJoint_SetAngularHertz, 1.5f );
	GET_F( "motor-joint-get-angular-hertz", b2MotorJoint_GetAngularHertz( g_joint ) );
	SET_F( "motor-joint-set-angular-damping-ratio", b2MotorJoint_SetAngularDampingRatio, 0.3f );
	GET_F( "motor-joint-get-angular-damping-ratio", b2MotorJoint_GetAngularDampingRatio( g_joint ) );
	SET_F( "motor-joint-set-max-spring-force", b2MotorJoint_SetMaxSpringForce, -3.0f );
	GET_F( "motor-joint-get-max-spring-force", b2MotorJoint_GetMaxSpringForce( g_joint ) );
	SET_F( "motor-joint-set-max-spring-force", b2MotorJoint_SetMaxSpringForce, 40.0f );
	GET_F( "motor-joint-get-max-spring-force", b2MotorJoint_GetMaxSpringForce( g_joint ) );
	SET_F( "motor-joint-set-max-spring-torque", b2MotorJoint_SetMaxSpringTorque, -1.0f );
	GET_F( "motor-joint-get-max-spring-torque", b2MotorJoint_GetMaxSpringTorque( g_joint ) );
	SET_F( "motor-joint-set-max-spring-torque", b2MotorJoint_SetMaxSpringTorque, 12.0f );
	GET_F( "motor-joint-get-max-spring-torque", b2MotorJoint_GetMaxSpringTorque( g_joint ) );
	step();
	step();
	GET_V( "motor-joint-get-linear-velocity", b2MotorJoint_GetLinearVelocity( g_joint ) );
	end();
}

static void moverJoint( void )
{
	setup();
	b2MoverJointDef def = b2DefaultMoverJointDef();
	setBase( &def.base );
	g_joint = b2CreateMoverJoint( g_world, &def );
	begin( ":mover" );
	GET_V( "mover-joint-get-linear-velocity", b2MoverJoint_GetLinearVelocity( g_joint ) );
	GET_V( "mover-joint-get-max-velocity-force", b2MoverJoint_GetMaxVelocityForce( g_joint ) );
	SET_V( "%mover-joint-set-linear-velocity", b2MoverJoint_SetLinearVelocity, 2.0f, 0.5f );
	SET_V( "%mover-joint-set-max-velocity-force", b2MoverJoint_SetMaxVelocityForce, 50.0f, 0.0f );
	GET_V( "mover-joint-get-linear-velocity", b2MoverJoint_GetLinearVelocity( g_joint ) );
	GET_V( "mover-joint-get-max-velocity-force", b2MoverJoint_GetMaxVelocityForce( g_joint ) );
	step();
	step();
	GET_V( "mover-joint-get-linear-velocity", b2MoverJoint_GetLinearVelocity( g_joint ) );
	end();
}

static void pogoJoint( void )
{
	setup();
	b2PogoJointDef def = b2DefaultPogoJointDef();
	setBase( &def.base );
	def.normal = (b2Vec2){ 0.0f, 1.0f };
	def.hertz = 5.0f;
	def.dampingRatio = 0.7f;
	def.restLength = 0.5f;
	def.maxTensionForce = 100.0f;
	def.maxCompressionForce = 200.0f;
	def.velocity = 0.25f;
	g_joint = b2CreatePogoJoint( g_world, &def );
	begin( ":pogo" );
	GET_F( "pogo-joint-get-rest-length", b2PogoJoint_GetRestLength( g_joint ) );
	GET_F( "pogo-joint-get-spring-hertz", b2PogoJoint_GetSpringHertz( g_joint ) );
	GET_F( "pogo-joint-get-spring-damping-ratio", b2PogoJoint_GetSpringDampingRatio( g_joint ) );
	GET_F( "pogo-joint-get-current-length", b2PogoJoint_GetCurrentLength( g_joint ) );
	GET_F( "pogo-joint-get-impulse", b2PogoJoint_GetImpulse( g_joint ) );
	GET_F( "pogo-joint-get-current-speed", b2PogoJoint_GetCurrentSpeed( g_joint ) );
	SET_F( "pogo-joint-set-rest-length", b2PogoJoint_SetRestLength, 1.5f );
	SET_F( "pogo-joint-set-spring-hertz", b2PogoJoint_SetSpringHertz, 3.0f );
	SET_F( "pogo-joint-set-spring-damping-ratio", b2PogoJoint_SetSpringDampingRatio, 0.2f );
	GET_F( "pogo-joint-get-rest-length", b2PogoJoint_GetRestLength( g_joint ) );
	GET_F( "pogo-joint-get-spring-hertz", b2PogoJoint_GetSpringHertz( g_joint ) );
	GET_F( "pogo-joint-get-spring-damping-ratio", b2PogoJoint_GetSpringDampingRatio( g_joint ) );
	for ( int i = 0; i < 3; ++i )
	{
		step();
		GET_F( "pogo-joint-get-current-length", b2PogoJoint_GetCurrentLength( g_joint ) );
		GET_F( "pogo-joint-get-impulse", b2PogoJoint_GetImpulse( g_joint ) );
		GET_F( "pogo-joint-get-current-speed", b2PogoJoint_GetCurrentSpeed( g_joint ) );
	}
	end();
}

static void motionLockJoint( void )
{
	setup();
	b2MotionLockJointDef def = b2DefaultMotionLockJointDef();
	setBase( &def.base );
	def.lockLinearY = true;
	g_joint = b2CreateMotionLockJoint( g_world, &def );
	begin( ":motion-lock" );
	for ( int axis = 0; axis < 2; ++axis )
	{
		op( "motion-lock-joint-is-linear-lock-enabled" );
		gi( axis );
		res();
		gb( b2MotionLockJoint_IsLinearLockEnabled( g_joint, axis ) );
		done();
	}
	step();
	int script[][2] = { { 0, 1 }, { 1, 1 }, { 1, 0 }, { 0, 0 }, { 1, 1 } };
	for ( int k = 0; k < 5; ++k )
	{
		op( "motion-lock-joint-enable-linear-lock" );
		gi( script[k][0] );
		gb( script[k][1] );
		res();
		b2MotionLockJoint_EnableLinearLock( g_joint, script[k][0], script[k][1] );
		done();
		for ( int axis = 0; axis < 2; ++axis )
		{
			op( "motion-lock-joint-is-linear-lock-enabled" );
			gi( axis );
			res();
			gb( b2MotionLockJoint_IsLinearLockEnabled( g_joint, axis ) );
			done();
		}
		step();
	}
	end();
}

int main( void )
{
	distanceJoint();
	motionLockJoint();
	motorJoint();
	moverJoint();
	pogoJoint();
	weldJoint();
	return 0;
}
