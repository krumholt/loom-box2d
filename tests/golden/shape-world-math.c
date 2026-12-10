// Golden data for the float cores of the world-level shape functions:
// b2Shape_ApplyWind, b2Shape_ApplyBuoyancy, b2Shape_GetClosestPoint,
// b2Shape_CastRay and b2Shape_TestPoint, run on a real box2d world. Each line
// carries the shape and the body data the function reads, so the Lisp side can
// test its world-free helpers (shape-wind-force, shape-submerged-mass +
// buoyancy-force, shape-closest-point, shape-cast-ray-at, shape-test-point-at)
// without a world.
//
// A shape prints as in shape-math.c: (type density lc.x lc.y geometry...).

#include "body.h"
#include "physics_world.h"
#include "shape.h"
#include "solver_set.h"

#include "box2d/box2d.h"

#include "golden.h"

static void pv( b2Vec2 v )
{
	gf( v.x );
	gf( v.y );
}

static void ppos( b2Pos p )
{
	gd( p.x );
	gd( p.y );
}

static void pshape( const b2Shape* s )
{
	printf( " (" );
	gi( s->type );
	gf( s->density );
	pv( s->localCentroid );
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
		case b2_polygonShape:
			gi( s->polygon.count );
			gf( s->polygon.radius );
			pv( s->polygon.centroid );
			for ( int i = 0; i < B2_MAX_POLYGON_VERTICES; ++i )
				pv( s->polygon.vertices[i] );
			for ( int i = 0; i < B2_MAX_POLYGON_VERTICES; ++i )
				pv( s->polygon.normals[i] );
			break;
		case b2_segmentShape:
			pv( s->segment.point1 );
			pv( s->segment.point2 );
			break;
		default:
			break;
	}
	printf( ")" );
}

static b2Vec2 rv( float lo, float hi )
{
	b2Vec2 v;
	v.x = gfrand( lo, hi );
	v.y = gfrand( lo, hi );
	return v;
}

static void pxf( b2WorldTransform xf )
{
	ppos( xf.p );
	gf( xf.q.c );
	gf( xf.q.s );
}

int main( void )
{
	static const double offsets[] = { 0.0, 1.0e3, -2.5e5, 1.0e7, -3.3e7 };

	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = (b2Vec2){ 0.5f, -9.8f };
	b2WorldId worldId = b2CreateWorld( &worldDef );
	b2World* world = b2GetWorldFromId( worldId );

	for ( int k = 0; k < 40; ++k )
	{
		int type = k % 4; // circle, capsule, segment (skipped by wind/buoyancy), polygon
		b2BodyDef bodyDef = b2DefaultBodyDef();
		bodyDef.type = b2_dynamicBody;
		double base = offsets[k % 5];
		bodyDef.position.x = base + (double)gfrand( -10.0f, 10.0f );
		bodyDef.position.y = -0.5 * base + (double)gfrand( -10.0f, 10.0f );
		bodyDef.rotation = b2MakeRot( gfrand( -3.0f, 3.0f ) );
		bodyDef.linearVelocity = rv( -5.0f, 5.0f );
		bodyDef.angularVelocity = gfrand( -4.0f, 4.0f );
		b2BodyId bodyId = b2CreateBody( worldId, &bodyDef );

		b2ShapeDef shapeDef = b2DefaultShapeDef();
		shapeDef.density = gfrand( 0.2f, 3.0f );
		b2ShapeId shapeId;
		if ( type == 0 )
		{
			b2Circle c = { rv( -1.0f, 1.0f ), gfrand( 0.1f, 1.5f ) };
			shapeId = b2CreateCircleShape( bodyId, &shapeDef, &c );
		}
		else if ( type == 1 )
		{
			b2Capsule c = { rv( -1.0f, 1.0f ), rv( -1.0f, 1.0f ), gfrand( 0.1f, 1.0f ) };
			shapeId = b2CreateCapsuleShape( bodyId, &shapeDef, &c );
		}
		else if ( type == 2 )
		{
			b2Segment s = { rv( -2.0f, 2.0f ), rv( -2.0f, 2.0f ) };
			shapeId = b2CreateSegmentShape( bodyId, &shapeDef, &s );
		}
		else
		{
			float radius = k % 3 == 0 ? gfrand( 0.05f, 0.4f ) : 0.0f;
			b2Polygon p = b2MakeOffsetRoundedBox( gfrand( 0.2f, 2.0f ), gfrand( 0.2f, 2.0f ), rv( -1.0f, 1.0f ),
												  b2MakeRot( gfrand( -3.0f, 3.0f ) ), radius );
			shapeId = b2CreatePolygonShape( bodyId, &shapeDef, &p );
		}

		b2Body* body = b2GetBodyFullId( world, bodyId );
		b2Shape* shape = b2Array_Get( world->shapes, shapeId.index1 - 1 );
		b2BodySim* sim = b2GetBodySim( world, body );
		b2BodyState* state = b2GetBodyState( world, body );
		b2WorldTransform xf = b2GetBodyTransformQuick( world, body );

		world->inv_dt = ( k % 7 == 6 ) ? 0.0f : 60.0f;

		// wind
		for ( int j = 0; j < 3; ++j )
		{
			b2Vec2 wind = rv( -20.0f, 20.0f );
			float drag = j == 0 ? 0.0f : gfrand( 0.1f, 2.0f );
			float lift = j == 2 ? 0.0f : gfrand( 0.0f, 1.0f );
			sim->force = b2Vec2_zero;
			sim->torque = 0.0f;
			b2Shape_ApplyWind( shapeId, wind, drag, lift, true );
			printf( "(:wind" );
			pshape( shape );
			gf( sim->transform.q.c );
			gf( sim->transform.q.s );
			pv( sim->localCenter );
			pv( state->linearVelocity );
			gf( state->angularVelocity );
			gf( sim->invMass );
			gf( sim->invInertia );
			gf( world->inv_dt );
			pv( wind );
			gf( drag );
			gf( lift );
			pv( sim->force );
			gf( sim->torque );
			printf( ")\n" );
		}

		// buoyancy: planes above, below and through the shape
		for ( int j = 0; j < 4; ++j )
		{
			b2Vec2 normal = b2Normalize( rv( -1.0f, 1.0f ) );
			if ( b2IsNormalized( normal ) == false )
				normal = (b2Vec2){ 0.0f, 1.0f };
			float spread[] = { -10.0f, 10.0f, 0.3f, -0.3f };
			b2Pos waterPosition = b2OffsetPos( xf.p, b2MulSV( spread[j] + gfrand( -0.3f, 0.3f ), normal ) );
			float density = gfrand( 0.5f, 2.0f );
			b2Vec2 waterVelocity = rv( -2.0f, 2.0f );
			float linearDrag = j == 1 ? 0.0f : gfrand( 0.0f, 3.0f );
			float angularDrag = gfrand( 0.0f, 3.0f );
			sim->force = b2Vec2_zero;
			sim->torque = 0.0f;
			b2Shape_ApplyBuoyancy( shapeId, normal, waterPosition, density, waterVelocity, linearDrag, angularDrag,
								   true );
			printf( "(:buoyancy" );
			pshape( shape );
			pxf( xf );
			pv( sim->localCenter );
			pv( state->linearVelocity );
			gf( state->angularVelocity );
			gf( sim->invMass );
			gf( sim->invInertia );
			gf( world->inv_dt );
			pv( world->gravity );
			pv( normal );
			ppos( waterPosition );
			gf( density );
			pv( waterVelocity );
			gf( linearDrag );
			gf( angularDrag );
			pv( sim->force );
			gf( sim->torque );
			printf( ")\n" );
		}

		// closest point, ray cast, point test
		for ( int j = 0; j < 3; ++j )
		{
			b2Pos target = b2OffsetPos( xf.p, rv( j == 0 ? -0.5f : -5.0f, j == 0 ? 0.5f : 5.0f ) );
			printf( "(:closest" );
			pshape( shape );
			pxf( xf );
			ppos( target );
			ppos( b2Shape_GetClosestPoint( shapeId, target ) );
			printf( ")\n" );

			b2Pos origin = b2OffsetPos( xf.p, rv( -6.0f, 6.0f ) );
			b2Vec2 translation = b2MulSV( gfrand( 0.5f, 2.0f ), b2SubPos( xf.p, origin ) );
			translation = b2Add( translation, rv( -0.5f, 0.5f ) );
			b2WorldCastOutput out = b2Shape_CastRay( shapeId, origin, translation );
			printf( "(:cast-ray" );
			pshape( shape );
			pxf( xf );
			ppos( origin );
			pv( translation );
			pv( out.normal );
			ppos( out.point );
			gf( out.fraction );
			gi( out.iterations );
			gb( out.hit );
			printf( ")\n" );

			b2Pos point = b2OffsetPos( xf.p, rv( -1.5f, 1.5f ) );
			printf( "(:test-point" );
			pshape( shape );
			pxf( xf );
			ppos( point );
			gb( b2Shape_TestPoint( shapeId, point ) );
			printf( ")\n" );
		}
	}

	b2DestroyWorld( worldId );
	return 0;
}
