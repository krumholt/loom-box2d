// Golden data for the public API of src/revolute-joint.lisp in a real world:
// the typed setters / getters (b2RevoluteJoint_*) and the current angle, speed
// and motor torque while the world steps.
//
// The world (default def) has a static ground body and two dynamic boxes far
// from the origin; joint 0 links ground and box 1, joint 1 box 1 and box 2.
// Output, one form per line, replayed in order by the Lisp test:
//   (body TYPE PX PY ANGLE)                     b2CreateBody + a 0.5 x 0.25 box, density 1
//   (joint A B LFA(px py angle) LFB(px py angle) DEF...)   b2CreateRevoluteJoint, DEF below
//   (call J LISP-NAME (ARGS...) RESULT)         RESULT: (values...) or void
//   (step ((J LISP-NAME RESULT) ...) BODIES)    b2World_Step(1/60, 4), then the getters;
//                                               BODIES: per body (px py c s vx vy w)
// DEF: targetAngle enableSpring hertz dampingRatio maxSpringTorque enableLimit
//      lowerAngle upperAngle enableMotor maxMotorTorque motorSpeed

#include "box2d/box2d.h"
#include "box2d/math_functions.h"

#include "golden.h"

static b2BodyId g_bodies[3];
static b2JointId g_joints[2];

static b2BodyId makeBody( b2WorldId worldId, int index, b2BodyType type, double px, double py, float angle )
{
	printf( "(body" );
	gi( type );
	gd( px );
	gd( py );
	gf( angle );
	printf( ")\n" );
	b2BodyDef def = b2DefaultBodyDef();
	def.type = type;
	def.position = (b2Pos){ px, py };
	def.rotation = b2MakeRot( angle );
	b2BodyId id = b2CreateBody( worldId, &def );
	b2ShapeDef sd = b2DefaultShapeDef();
	b2Polygon box = b2MakeBox( 0.5f, 0.25f );
	b2CreatePolygonShape( id, &sd, &box );
	g_bodies[index] = id;
	return id;
}

static void makeJoint( b2WorldId worldId, int index, int a, int b, float lfa[3], float lfb[3], b2RevoluteJointDef def )
{
	def.base.bodyIdA = g_bodies[a];
	def.base.bodyIdB = g_bodies[b];
	def.base.localFrameA = (b2Transform){ { lfa[0], lfa[1] }, b2MakeRot( lfa[2] ) };
	def.base.localFrameB = (b2Transform){ { lfb[0], lfb[1] }, b2MakeRot( lfb[2] ) };
	printf( "(joint" );
	gi( a );
	gi( b );
	printf( " (" );
	gf( lfa[0] );
	gf( lfa[1] );
	gf( lfa[2] );
	printf( ") (" );
	gf( lfb[0] );
	gf( lfb[1] );
	gf( lfb[2] );
	printf( ")" );
	gf( def.targetAngle );
	gb( def.enableSpring );
	gf( def.hertz );
	gf( def.dampingRatio );
	gf( def.maxSpringTorque );
	gb( def.enableLimit );
	gf( def.lowerAngle );
	gf( def.upperAngle );
	gb( def.enableMotor );
	gf( def.maxMotorTorque );
	gf( def.motorSpeed );
	printf( ")\n" );
	g_joints[index] = b2CreateRevoluteJoint( worldId, &def );
}

#define CALL_VOID_F( j, name, fn, x )                                                                                            \
	do                                                                                                                           \
	{                                                                                                                            \
		fn( g_joints[j], x );                                                                                                    \
		printf( "(call %d %s (", j, name );                                                                                    \
		gf( x );                                                                                                                 \
		printf( ") void)\n" );                                                                                                   \
	}                                                                                                                            \
	while ( 0 )
#define CALL_VOID_FF( j, name, fn, x, y )                                                                                        \
	do                                                                                                                           \
	{                                                                                                                            \
		fn( g_joints[j], x, y );                                                                                                 \
		printf( "(call %d %s (", j, name );                                                                                    \
		gf( x );                                                                                                                 \
		gf( y );                                                                                                                 \
		printf( ") void)\n" );                                                                                                   \
	}                                                                                                                            \
	while ( 0 )
#define CALL_VOID_B( j, name, fn, x )                                                                                            \
	do                                                                                                                           \
	{                                                                                                                            \
		fn( g_joints[j], x );                                                                                                    \
		printf( "(call %d %s (", j, name );                                                                                    \
		gb( x );                                                                                                                 \
		printf( ") void)\n" );                                                                                                   \
	}                                                                                                                            \
	while ( 0 )
#define CALL_F( j, name, fn )                                                                                                    \
	do                                                                                                                           \
	{                                                                                                                            \
		printf( "(call %d %s () (", j, name );                                                                                 \
		gf( fn( g_joints[j] ) );                                                                                                 \
		printf( "))\n" );                                                                                                        \
	}                                                                                                                            \
	while ( 0 )
#define CALL_B( j, name, fn )                                                                                                    \
	do                                                                                                                           \
	{                                                                                                                            \
		printf( "(call %d %s () (", j, name );                                                                                 \
		gb( fn( g_joints[j] ) );                                                                                                 \
		printf( "))\n" );                                                                                                        \
	}                                                                                                                            \
	while ( 0 )

static void getterF( int j, const char* name, float ( *fn )( b2JointId ) )
{
	printf( " (%d %s", j, name );
	gf( fn( g_joints[j] ) );
	printf( ")" );
}

static void step( b2WorldId worldId )
{
	b2World_Step( worldId, 1.0f / 60.0f, 4 );
	printf( "(step (" );
	for ( int j = 0; j < 2; ++j )
	{
		getterF( j, "revolute-joint-get-current-angle", b2RevoluteJoint_GetCurrentAngle );
		getterF( j, "revolute-joint-get-current-speed", b2RevoluteJoint_GetCurrentSpeed );
		getterF( j, "revolute-joint-get-current-motor-torque", b2RevoluteJoint_GetCurrentMotorTorque );
	}
	printf( ") (" );
	for ( int i = 0; i < 3; ++i )
	{
		b2Pos p = b2Body_GetPosition( g_bodies[i] );
		b2Rot q = b2Body_GetRotation( g_bodies[i] );
		b2Vec2 v = b2Body_GetLinearVelocity( g_bodies[i] );
		printf( "(" );
		gd( p.x );
		gd( p.y );
		gf( q.c );
		gf( q.s );
		gf( v.x );
		gf( v.y );
		gf( b2Body_GetAngularVelocity( g_bodies[i] ) );
		printf( ")" );
	}
	printf( "))\n" );
}

int main( void )
{
	b2WorldDef wd = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &wd );

	double x0 = 123456.25, y0 = -65432.5;
	makeBody( worldId, 0, b2_staticBody, x0, y0, 0.0f );
	makeBody( worldId, 1, b2_dynamicBody, x0 + 1.0, y0 - 0.5, 0.3f );
	makeBody( worldId, 2, b2_dynamicBody, x0 + 2.0, y0 - 1.0, -0.2f );

	b2RevoluteJointDef def = b2DefaultRevoluteJointDef();
	def.enableLimit = true;
	def.lowerAngle = -0.5f;
	def.upperAngle = 0.75f;
	float lfa0[3] = { 1.0f, -0.5f, 0.1f }, lfb0[3] = { 0.0f, 0.0f, 0.4f };
	makeJoint( worldId, 0, 0, 1, lfa0, lfb0, def );

	def = b2DefaultRevoluteJointDef();
	def.enableSpring = true;
	def.hertz = 2.0f;
	def.dampingRatio = 0.5f;
	def.targetAngle = 0.25f;
	def.maxSpringTorque = 50.0f;
	def.enableMotor = true;
	def.maxMotorTorque = 5.0f;
	def.motorSpeed = 1.5f;
	float lfa1[3] = { 0.5f, -0.25f, 0.0f }, lfb1[3] = { -0.5f, 0.25f, -0.3f };
	makeJoint( worldId, 1, 1, 2, lfa1, lfb1, def );

	for ( int j = 0; j < 2; ++j )
	{
		CALL_B( j, "revolute-joint-is-spring-enabled", b2RevoluteJoint_IsSpringEnabled );
		CALL_F( j, "revolute-joint-get-spring-hertz", b2RevoluteJoint_GetSpringHertz );
		CALL_F( j, "revolute-joint-get-spring-damping-ratio", b2RevoluteJoint_GetSpringDampingRatio );
		CALL_F( j, "revolute-joint-get-target-angle", b2RevoluteJoint_GetTargetAngle );
		CALL_B( j, "revolute-joint-is-limit-enabled", b2RevoluteJoint_IsLimitEnabled );
		CALL_F( j, "revolute-joint-get-lower-limit", b2RevoluteJoint_GetLowerLimit );
		CALL_F( j, "revolute-joint-get-upper-limit", b2RevoluteJoint_GetUpperLimit );
		CALL_B( j, "revolute-joint-is-motor-enabled", b2RevoluteJoint_IsMotorEnabled );
		CALL_F( j, "revolute-joint-get-target-motor-speed", b2RevoluteJoint_GetTargetMotorSpeed );
		CALL_F( j, "revolute-joint-get-max-motor-torque", b2RevoluteJoint_GetMaxMotorTorque );
		CALL_F( j, "revolute-joint-get-max-spring-torque", b2RevoluteJoint_GetMaxSpringTorque );
		CALL_F( j, "revolute-joint-get-current-angle", b2RevoluteJoint_GetCurrentAngle );
		CALL_F( j, "revolute-joint-get-current-speed", b2RevoluteJoint_GetCurrentSpeed );
	}

	for ( int i = 0; i < 20; ++i )
	{
		step( worldId );
	}

	CALL_VOID_B( 0, "revolute-joint-set-spring-enabled", b2RevoluteJoint_EnableSpring, true );
	CALL_VOID_F( 0, "revolute-joint-set-spring-hertz", b2RevoluteJoint_SetSpringHertz, 4.0f );
	CALL_VOID_F( 0, "revolute-joint-set-spring-damping-ratio", b2RevoluteJoint_SetSpringDampingRatio, 0.3f );
	CALL_VOID_F( 0, "revolute-joint-set-target-angle", b2RevoluteJoint_SetTargetAngle, -0.2f );
	CALL_VOID_F( 0, "revolute-joint-set-max-spring-torque", b2RevoluteJoint_SetMaxSpringTorque, -3.0f );
	CALL_F( 0, "revolute-joint-get-max-spring-torque", b2RevoluteJoint_GetMaxSpringTorque );
	CALL_VOID_F( 0, "revolute-joint-set-max-spring-torque", b2RevoluteJoint_SetMaxSpringTorque, 30.0f );
	CALL_VOID_FF( 0, "revolute-joint-set-limits", b2RevoluteJoint_SetLimits, -5.0f, 5.0f );
	CALL_F( 0, "revolute-joint-get-lower-limit", b2RevoluteJoint_GetLowerLimit );
	CALL_F( 0, "revolute-joint-get-upper-limit", b2RevoluteJoint_GetUpperLimit );
	CALL_VOID_FF( 0, "revolute-joint-set-limits", b2RevoluteJoint_SetLimits, -0.3f, 0.4f );
	CALL_VOID_B( 0, "revolute-joint-set-motor-enabled", b2RevoluteJoint_EnableMotor, true );
	CALL_VOID_F( 0, "revolute-joint-set-target-motor-speed", b2RevoluteJoint_SetTargetMotorSpeed, -2.0f );
	CALL_VOID_F( 0, "revolute-joint-set-max-motor-torque", b2RevoluteJoint_SetMaxMotorTorque, 20.0f );
	CALL_VOID_B( 1, "revolute-joint-set-limit-enabled", b2RevoluteJoint_EnableLimit, true );
	CALL_VOID_FF( 1, "revolute-joint-set-limits", b2RevoluteJoint_SetLimits, -0.1f, 0.2f );
	CALL_F( 1, "revolute-joint-get-lower-limit", b2RevoluteJoint_GetLowerLimit );
	CALL_F( 1, "revolute-joint-get-upper-limit", b2RevoluteJoint_GetUpperLimit );

	for ( int i = 0; i < 20; ++i )
	{
		step( worldId );
	}

	CALL_VOID_B( 0, "revolute-joint-set-spring-enabled", b2RevoluteJoint_EnableSpring, false );
	CALL_VOID_B( 0, "revolute-joint-set-limit-enabled", b2RevoluteJoint_EnableLimit, false );
	CALL_VOID_B( 1, "revolute-joint-set-motor-enabled", b2RevoluteJoint_EnableMotor, false );
	CALL_VOID_B( 1, "revolute-joint-set-motor-enabled", b2RevoluteJoint_EnableMotor, false );
	CALL_B( 1, "revolute-joint-is-motor-enabled", b2RevoluteJoint_IsMotorEnabled );

	for ( int i = 0; i < 20; ++i )
	{
		step( worldId );
	}

	b2DestroyWorld( worldId );
	return 0;
}
