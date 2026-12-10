// Golden data for the float math of src/body.lisp that can be checked on a
// hand-built world: impulses (and b2LimitVelocity), forces, point velocities,
// b2Body_SetTargetTransform, b2Body_SetMassData, b2UpdateBodyMassData.
//
// The bodies are made with the real API in one world; each case prints
//   (case NAME (OP ARGS...) MAX-LINEAR-SPEED BEFORE SHAPES AFTER RESULT)
// where BEFORE / AFTER are the body as below, SHAPES its shape list in list
// order, RESULT the values returned (a list). The Lisp test rebuilds the body
// (alone, at index 0, in a world with the same solver set index) from BEFORE and
// SHAPES, runs OP and compares with AFTER and RESULT.
//
// body: (type flags setIndex sleepThreshold mass inertia
//        p.x p.y q.c q.s center.x center.y rotation0.c rotation0.s center0.x center0.y
//        localCenter.x localCenter.y force.x force.y torque invMass invInertia
//        minExtent maxExtent linearDamping angularDamping gravityScale simFlags
//        STATE)    STATE: (v.x v.y w flags) or nil
// shape: (type density GEOMETRY): circle cx cy r; capsule c1x c1y c2x c2y r;
//        segment p1x p1y p2x p2y; polygon count radius centroid vertices[16] normals[16]

#include "body.h"
#include "physics_world.h"
#include "shape.h"
#include "solver_set.h"

#include "box2d/box2d.h"
#include "box2d/collision.h"
#include "box2d/math_functions.h"

#include "golden.h"

static b2WorldId g_worldId;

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

static void dumpBody( b2BodyId id )
{
	b2World* w = W();
	b2Body* b = b2GetBodyFullId( w, id );
	b2BodySim* s = b2GetBodySim( w, b );
	printf( " (" );
	gi( b->type );
	gi( b->flags );
	gi( b->setIndex );
	gf( b->sleepThreshold );
	gf( b->mass );
	gf( b->inertia );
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
	b2BodyState* st = b2GetBodyState( w, b );
	if ( st != NULL )
	{
		printf( " (" );
		pv( st->linearVelocity );
		gf( st->angularVelocity );
		gi( st->flags );
		printf( ")" );
	}
	else
	{
		printf( " nil" );
	}
	printf( ")" );
}

static void dumpShapes( b2BodyId id )
{
	b2World* w = W();
	b2Body* b = b2GetBodyFullId( w, id );
	printf( " (" );
	int shapeId = b->headShapeId;
	while ( shapeId != B2_NULL_INDEX )
	{
		b2Shape* s = b2Array_Get( w->shapes, shapeId );
		printf( "(" );
		gi( s->type );
		gf( s->density );
		switch ( s->type )
		{
			case b2_circleShape:
				pv( s->circle.center );
				gf( s->circle.radius );
				break;
			case b2_capsuleShape:
				pv( s->capsule.center1 );
				pv( s->capsule.center2 );
				gf( s->capsule.radius );
				break;
			case b2_segmentShape:
				pv( s->segment.point1 );
				pv( s->segment.point2 );
				break;
			case b2_polygonShape:
				gi( s->polygon.count );
				gf( s->polygon.radius );
				pv( s->polygon.centroid );
				for ( int i = 0; i < B2_MAX_POLYGON_VERTICES; ++i )
					pv( s->polygon.vertices[i] );
				for ( int i = 0; i < B2_MAX_POLYGON_VERTICES; ++i )
					pv( s->polygon.normals[i] );
				break;
			default:
				break;
		}
		printf( ")" );
		shapeId = s->nextShapeId;
	}
	printf( ")" );
}

static void begin( const char* name, b2BodyId id )
{
	printf( "(case \"%s\"", name );
	(void)id;
}

// after the op arguments: speed, before, shapes
static void before( b2BodyId id )
{
	gf( W()->maxLinearSpeed );
	dumpBody( id );
	dumpShapes( id );
}

static void after( b2BodyId id )
{
	dumpBody( id );
}

static void caseImpulse( const char* name, b2BodyId id, b2Vec2 impulse, b2Pos point, bool wake )
{
	begin( name, id );
	printf( " (:impulse" );
	pv( impulse );
	pp( point );
	gb( wake );
	printf( ")" );
	before( id );
	b2Body_ApplyLinearImpulse( id, impulse, point, wake );
	after( id );
	printf( " ())\n" );
}

static void caseImpulseCenter( const char* name, b2BodyId id, b2Vec2 impulse, bool wake )
{
	begin( name, id );
	printf( " (:impulse-center" );
	pv( impulse );
	gb( wake );
	printf( ")" );
	before( id );
	b2Body_ApplyLinearImpulseToCenter( id, impulse, wake );
	after( id );
	printf( " ())\n" );
}

static void caseAngularImpulse( const char* name, b2BodyId id, float impulse, bool wake )
{
	begin( name, id );
	printf( " (:angular-impulse" );
	gf( impulse );
	gb( wake );
	printf( ")" );
	before( id );
	b2Body_ApplyAngularImpulse( id, impulse, wake );
	after( id );
	printf( " ())\n" );
}

static void caseForce( const char* name, b2BodyId id, b2Vec2 force, b2Pos point, bool wake )
{
	begin( name, id );
	printf( " (:force" );
	pv( force );
	pp( point );
	gb( wake );
	printf( ")" );
	before( id );
	b2Body_ApplyForce( id, force, point, wake );
	after( id );
	printf( " ())\n" );
}

static void caseLocalPointVelocity( const char* name, b2BodyId id, b2Vec2 p )
{
	begin( name, id );
	printf( " (:local-point-velocity" );
	pv( p );
	printf( ")" );
	before( id );
	b2Vec2 v = b2Body_GetLocalPointVelocity( id, p );
	after( id );
	printf( " (" );
	pv( v );
	printf( "))\n" );
}

static void caseWorldPointVelocity( const char* name, b2BodyId id, b2Pos p )
{
	begin( name, id );
	printf( " (:world-point-velocity" );
	pp( p );
	printf( ")" );
	before( id );
	b2Vec2 v = b2Body_GetWorldPointVelocity( id, p );
	after( id );
	printf( " (" );
	pv( v );
	printf( "))\n" );
}

static void caseTarget( const char* name, b2BodyId id, b2WorldTransform target, float dt, bool wake )
{
	begin( name, id );
	printf( " (:target" );
	pp( target.p );
	gf( target.q.c );
	gf( target.q.s );
	gf( dt );
	gb( wake );
	printf( ")" );
	before( id );
	b2Body_SetTargetTransform( id, target, dt, wake );
	after( id );
	printf( " ())\n" );
}

static void caseSetMassData( const char* name, b2BodyId id, b2MassData md )
{
	begin( name, id );
	printf( " (:set-mass-data" );
	gf( md.mass );
	pv( md.center );
	gf( md.rotationalInertia );
	printf( ")" );
	before( id );
	b2Body_SetMassData( id, md );
	after( id );
	printf( " ())\n" );
}

static void caseUpdateMass( const char* name, b2BodyId id )
{
	begin( name, id );
	printf( " (:update-mass)" );
	before( id );
	b2Body_UpdateMassFromShapes( id );
	after( id );
	printf( " ())\n" );
}

static b2BodyId makeBody( b2BodyType type, b2Pos p, float angle, bool awake, bool enabled, bool fixedRotation )
{
	b2BodyDef def = b2DefaultBodyDef();
	def.type = type;
	def.position = p;
	def.rotation = b2MakeRot( angle );
	def.isAwake = awake;
	def.isEnabled = enabled;
	def.fixedRotation = fixedRotation;
	def.linearDamping = 0.25f;
	def.angularDamping = 0.125f;
	def.gravityScale = 0.75f;
	def.sleepThreshold = 0.07f;
	return b2CreateBody( g_worldId, &def );
}

static void addShapes( b2BodyId id, bool updateMass )
{
	b2ShapeDef sd = b2DefaultShapeDef();
	sd.updateBodyMass = updateMass;
	sd.density = 2.5f;
	b2Polygon box = b2MakeOffsetBox( 0.7f, 0.3f, (b2Vec2){ 0.4f, -0.2f }, b2MakeRot( 0.3f ) );
	b2CreatePolygonShape( id, &sd, &box );
	sd.density = 1.25f;
	b2Circle circle = { { -0.6f, 0.35f }, 0.45f };
	b2CreateCircleShape( id, &sd, &circle );
	sd.density = 0.0f;
	b2Polygon light = b2MakeBox( 0.2f, 0.2f );
	b2CreatePolygonShape( id, &sd, &light );
	sd.density = 3.0f;
	b2Capsule capsule = { { 0.1f, 0.9f }, { 1.3f, 1.1f }, 0.15f };
	b2CreateCapsuleShape( id, &sd, &capsule );
	sd.density = 1.0f;
	b2Segment segment = { { -1.0f, -1.0f }, { -0.2f, -1.7f } };
	b2CreateSegmentShape( id, &sd, &segment );
	sd.density = 0.5f;
	b2Polygon rounded = b2MakeOffsetRoundedBox( 0.25f, 0.5f, (b2Vec2){ -1.1f, 0.2f }, b2MakeRot( -1.1f ), 0.05f );
	b2CreatePolygonShape( id, &sd, &rounded );
}

int main( void )
{
	b2WorldDef wd = b2DefaultWorldDef();
	wd.maximumLinearSpeed = 7.5f;
	g_worldId = b2CreateWorld( &wd );

	b2Pos far = { 1.0e6 + 0.37, -3.2e5 - 0.11 };
	b2Pos near = { 0.25, -1.5 };

	// a dynamic body far away with shapes (mass from shapes)
	b2BodyId a = makeBody( b2_dynamicBody, far, 0.7f, true, true, false );
	addShapes( a, true );
	b2Body_SetLinearVelocity( a, (b2Vec2){ 1.5f, -0.75f } );
	b2Body_SetAngularVelocity( a, 0.9f );

	// a dynamic body near the origin, no shapes, explicit mass
	b2BodyId b = makeBody( b2_dynamicBody, near, -2.1f, true, true, false );
	b2Body_SetMassData( b, (b2MassData){ 3.0f, { 0.2f, -0.1f }, 0.6f } );
	b2Body_SetLinearVelocity( b, (b2Vec2){ -0.5f, 2.0f } );
	b2Body_SetAngularVelocity( b, -1.7f );

	// fixed rotation dynamic body
	b2BodyId c = makeBody( b2_dynamicBody, far, 1.3f, true, true, true );
	addShapes( c, true );
	b2Body_SetLinearVelocity( c, (b2Vec2){ 0.5f, 0.5f } );

	// kinematic awake, kinematic sleeping, static, disabled dynamic
	b2BodyId k = makeBody( b2_kinematicBody, far, 0.2f, true, true, false );
	b2Body_SetAngularVelocity( k, 0.4f );
	b2BodyId ks = makeBody( b2_kinematicBody, far, -0.4f, false, true, false );
	b2BodyId s = makeBody( b2_staticBody, far, 0.1f, true, true, false );
	b2BodyId d = makeBody( b2_dynamicBody, near, 0.5f, true, false, false );

	// impulses and b2LimitVelocity
	b2Pos pfar = { far.x + 0.8, far.y - 1.3 };
	caseImpulse( "impulse-far", a, (b2Vec2){ 0.6f, -0.35f }, pfar, true );
	caseImpulse( "impulse-limit", a, (b2Vec2){ 900.0f, 250.0f }, pfar, false );
	caseImpulse( "impulse-near", b, (b2Vec2){ -0.3f, 0.45f }, (b2Pos){ 1.1, -0.4 }, true );
	caseImpulse( "impulse-fixed-rotation", c, (b2Vec2){ 2.0f, -1.0f }, pfar, true );
	caseImpulse( "impulse-kinematic", k, (b2Vec2){ 2.0f, -1.0f }, pfar, true );
	caseImpulse( "impulse-disabled", d, (b2Vec2){ 2.0f, -1.0f }, near, true );
	caseImpulseCenter( "impulse-center", b, (b2Vec2){ 1.25f, 0.5f }, true );
	caseImpulseCenter( "impulse-center-limit", b, (b2Vec2){ 30.0f, -40.0f }, true );
	caseAngularImpulse( "angular-impulse", a, 0.33f, true );
	caseAngularImpulse( "angular-impulse-fixed", c, 0.33f, true );
	caseForce( "force-far", a, (b2Vec2){ 12.0f, -7.5f }, pfar, true );
	caseForce( "force-far-again", a, (b2Vec2){ -3.0f, 4.25f }, (b2Pos){ far.x - 2.2, far.y + 0.6 }, false );
	caseForce( "force-static", s, (b2Vec2){ 12.0f, -7.5f }, pfar, true );

	// point velocities
	caseLocalPointVelocity( "local-point-velocity", a, (b2Vec2){ 0.75f, -1.25f } );
	caseLocalPointVelocity( "local-point-velocity-kinematic", k, (b2Vec2){ -2.0f, 0.5f } );
	caseLocalPointVelocity( "local-point-velocity-static", s, (b2Vec2){ -2.0f, 0.5f } );
	caseWorldPointVelocity( "world-point-velocity", a, pfar );
	caseWorldPointVelocity( "world-point-velocity-near", b, (b2Pos){ -3.5, 2.25 } );
	caseWorldPointVelocity( "world-point-velocity-disabled", d, (b2Pos){ -3.5, 2.25 } );

	// target transforms
	b2WorldTransform target = { { far.x + 0.125, far.y - 0.0625 }, b2MakeRot( 0.95f ) };
	caseTarget( "target", a, target, 1.0f / 60.0f, true );
	caseTarget( "target-fixed-rotation", c, target, 1.0f / 60.0f, false );
	caseTarget( "target-kinematic", k, target, 0.02f, true );
	caseTarget( "target-static", s, target, 0.02f, true );
	caseTarget( "target-zero-step", k, target, 0.0f, true );
	caseTarget( "target-disabled", d, target, 0.02f, true );
	caseTarget( "target-sleeping-no-wake", ks, target, 0.02f, false );
	b2WorldTransform here = b2Body_GetTransform( ks );
	caseTarget( "target-sleeping-sleepy", ks, here, 0.02f, true );

	// mass data
	caseSetMassData( "set-mass-data", b, (b2MassData){ 2.0f, { -0.35f, 0.15f }, 0.8f } );
	caseSetMassData( "set-mass-data-zero", b, (b2MassData){ 0.0f, { 0.0f, 0.0f }, 0.0f } );
	caseSetMassData( "set-mass-data-shapes", a, (b2MassData){ 5.0f, { 0.1f, 0.2f }, 1.5f } );
	caseSetMassData( "set-mass-data-fixed", c, (b2MassData){ 5.0f, { 0.1f, 0.2f }, 1.5f } );
	caseUpdateMass( "update-mass", a );
	caseUpdateMass( "update-mass-fixed", c );
	b2BodyId e = makeBody( b2_dynamicBody, far, 2.9f, true, true, false );
	addShapes( e, false );
	b2Body_SetAngularVelocity( e, -0.6f );
	caseUpdateMass( "update-mass-deferred", e );
	b2BodyId ke = makeBody( b2_kinematicBody, far, 2.9f, true, true, false );
	addShapes( ke, false );
	caseUpdateMass( "update-mass-kinematic", ke );
	b2BodyId se = makeBody( b2_staticBody, far, 2.9f, true, true, false );
	addShapes( se, false );
	caseUpdateMass( "update-mass-static", se );
	b2BodyId z = makeBody( b2_dynamicBody, near, 0.0f, true, true, false );
	caseUpdateMass( "update-mass-no-shapes", z );

	b2DestroyWorld( g_worldId );
	return 0;
}
