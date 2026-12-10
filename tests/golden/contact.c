// Golden data for src/contact.lisp: b2UpdateContact (the narrow phase of one
// contact) driven directly, without a world step. A zeroed b2World carries the
// only fields b2UpdateContact reads (worldId, the friction / restitution
// callbacks, the pre-solve callback). Each scenario is one primary shape pair
// with materials and flags, updated STEP-COUNT times while shape B moves in
// small steps from deep overlap to far apart and back, so contacts begin,
// end, begin again and manifold points are matched by id. Before every update
// the stored impulses are overwritten with known values (seeds), so the
// carry-over of matched impulses is visible.
//
// Records:
//   (:scenario VARIANT WORLD-ID CALLBACKS SIM-FLAGS SHAPE-A SHAPE-B)
//     CALLBACKS = (friction restitution pre-solve) as t / nil
//     SHAPE = (type id generation enable-hit enable-pre-solve
//              (friction restitution rolling-resistance tangent-speed user-material-id)
//              GEOMETRY)
//     GEOMETRY as in manifold.c / manifold-chain.c (circle, capsule, segment,
//     polygon, chain)
//   (:step XF-A XF-B OFFSET-A OFFSET-B SEED RESULT)
//     XF = (px py c s), px py doubles
//     SEED = (rolling-impulse n0 t0 tn0 nv0 bs0 n1 t1 tn1 nv1 bs1): written into
//            the stored manifold (both points) before the update
//     RESULT = (touching sim-flags friction restitution rolling-resistance
//               tangent-speed CACHE MANIFOLD pre-solve-count
//               (a.index1 a.world0 a.generation b.index1 b.world0 b.generation))
//     MANIFOLD = (nx ny rolling-impulse point-count P0 P1)
//     P = (ax ay bx by separation normal-impulse tangent-impulse
//          total-normal-impulse normal-velocity base-separation id persisted)
//     CACHE = (count a0 a1 a2 b0 b1 b2)
#include "golden.h"

#include "box2d/collision.h"
#include "box2d/math_functions.h"

#include "contact.h"
#include "physics_world.h"
#include "shape.h"

#include <float.h>
#include <string.h>

#define STEP_COUNT 16
#define VARIANT_COUNT 6

static void mf( float x )
{
	if ( isnan( x ) ) printf( signbit( x ) ? " -nan" : " nan" );
	else gf( x );
}

static void pv( b2Vec2 v ) { mf( v.x ); mf( v.y ); }

static void pwxf( b2WorldTransform t )
{
	printf( " (" );
	gd( t.p.x ); gd( t.p.y ); mf( t.q.c ); mf( t.q.s );
	printf( ")" );
}

static void pgeometry( const b2Shape* s )
{
	printf( " (" );
	switch ( s->type )
	{
		case b2_circleShape:
			pv( s->circle.center ); mf( s->circle.radius );
			break;
		case b2_capsuleShape:
			pv( s->capsule.center1 ); pv( s->capsule.center2 ); mf( s->capsule.radius );
			break;
		case b2_segmentShape:
			pv( s->segment.point1 ); pv( s->segment.point2 );
			break;
		case b2_polygonShape:
		{
			const b2Polygon* p = &s->polygon;
			gi( p->count ); mf( p->radius ); pv( p->centroid );
			printf( " (" );
			for ( int i = 0; i < p->count; ++i ) pv( p->vertices[i] );
			printf( ") (" );
			for ( int i = 0; i < p->count; ++i ) pv( p->normals[i] );
			printf( ")" );
			break;
		}
		case b2_chainSegmentShape:
			pv( s->chainSegment.ghost1 ); pv( s->chainSegment.segment.point1 );
			pv( s->chainSegment.segment.point2 ); pv( s->chainSegment.ghost2 );
			break;
		default:
			break;
	}
	printf( ")" );
}

static void pshape( const b2Shape* s )
{
	printf( " (" );
	gi( s->type ); gi( s->id ); gi( s->generation ); gb( s->enableHitEvents ); gb( s->enablePreSolveEvents );
	printf( " (" );
	mf( s->material.friction ); mf( s->material.restitution ); mf( s->material.rollingResistance );
	mf( s->material.tangentSpeed ); gi( (long long)s->material.userMaterialId );
	printf( ")" );
	pgeometry( s );
	printf( ")" );
}

static void pcache( const b2SimplexCache* c )
{
	printf( " (" );
	gi( c->count );
	for ( int i = 0; i < 3; ++i ) gi( c->indexA[i] );
	for ( int i = 0; i < 3; ++i ) gi( c->indexB[i] );
	printf( ")" );
}

static void ppoint( const b2ManifoldPoint* p )
{
	printf( " (" );
	pv( p->anchorA ); pv( p->anchorB ); mf( p->separation ); mf( p->normalImpulse ); mf( p->tangentImpulse );
	mf( p->totalNormalImpulse ); mf( p->normalVelocity ); mf( p->baseSeparation ); gi( p->id ); gb( p->persisted );
	printf( ")" );
}

static void pmanifold( const b2Manifold* m )
{
	printf( " (" );
	pv( m->normal ); mf( m->rollingImpulse ); gi( m->pointCount );
	ppoint( m->points + 0 );
	ppoint( m->points + 1 );
	printf( ")" );
}

// ---------------------------------------------------------------- callbacks

static float frictionCallback( float frictionA, uint64_t userMaterialIdA, float frictionB, uint64_t userMaterialIdB )
{
	(void)userMaterialIdB;
	return frictionA * 0.5f + frictionB * 0.25f + (float)( userMaterialIdA % 7 ) * 0.125f;
}

static float restitutionCallback( float restitutionA, uint64_t userMaterialIdA, float restitutionB,
								  uint64_t userMaterialIdB )
{
	(void)userMaterialIdA;
	return restitutionA * restitutionB + (float)( userMaterialIdB & 3 );
}

static int g_preSolveCount;
static b2ShapeId g_lastA, g_lastB;

// Every third call disables the contact; the call after it drops a second point.
static void preSolve( b2ShapeId shapeIdA, b2ShapeId shapeIdB, b2Manifold* manifold, void* context )
{
	(void)context;
	g_preSolveCount += 1;
	g_lastA = shapeIdA;
	g_lastB = shapeIdB;
	if ( g_preSolveCount % 3 == 0 )
	{
		manifold->pointCount = 0;
	}
	else if ( g_preSolveCount % 3 == 1 && manifold->pointCount == 2 )
	{
		manifold->pointCount = 1;
	}
}

// ---------------------------------------------------------------- shapes

static float extent( const b2Shape* s )
{
	switch ( s->type )
	{
		case b2_circleShape:
			return b2Length( s->circle.center ) + s->circle.radius;
		case b2_capsuleShape:
			return b2MaxFloat( b2Length( s->capsule.center1 ), b2Length( s->capsule.center2 ) ) + s->capsule.radius;
		case b2_segmentShape:
			return b2MaxFloat( b2Length( s->segment.point1 ), b2Length( s->segment.point2 ) );
		case b2_polygonShape:
		{
			float e = 0.0f;
			for ( int i = 0; i < s->polygon.count; ++i ) e = b2MaxFloat( e, b2Length( s->polygon.vertices[i] ) );
			return e + s->polygon.radius;
		}
		case b2_chainSegmentShape:
			return 0.3f;
		default:
			return 1.0f;
	}
}

static void makeGeometry( b2Shape* s, b2ShapeType type, int variant )
{
	s->type = type;
	switch ( type )
	{
		case b2_circleShape:
			s->circle = (b2Circle){ { gfrand( -0.2f, 0.2f ), gfrand( -0.2f, 0.2f ) }, gfrand( 0.2f, 1.0f ) };
			break;
		case b2_capsuleShape:
		{
			float h = gfrand( 0.2f, 0.8f );
			b2Vec2 c = { gfrand( -0.1f, 0.1f ), gfrand( -0.1f, 0.1f ) };
			b2Rot q = b2MakeRot( gfrand( -3.0f, 3.0f ) );
			b2Vec2 d = b2RotateVector( q, (b2Vec2){ h, 0.0f } );
			s->capsule = (b2Capsule){ b2Sub( c, d ), b2Add( c, d ), gfrand( 0.1f, 0.5f ) };
			break;
		}
		case b2_segmentShape:
		{
			b2Vec2 p1 = { gfrand( -1.0f, -0.3f ), gfrand( -0.3f, 0.3f ) };
			b2Vec2 p2 = { gfrand( 0.3f, 1.0f ), gfrand( -0.3f, 0.3f ) };
			s->segment = (b2Segment){ p1, p2 };
			break;
		}
		case b2_polygonShape:
		{
			int kind = ( variant + (int)( grand() >> 30 ) ) % 3;
			if ( kind == 0 )
			{
				s->polygon = b2MakeOffsetBox( gfrand( 0.2f, 0.9f ), gfrand( 0.2f, 0.9f ),
											  (b2Vec2){ gfrand( -0.1f, 0.1f ), gfrand( -0.1f, 0.1f ) },
											  b2MakeRot( gfrand( -3.0f, 3.0f ) ) );
			}
			else if ( kind == 1 )
			{
				s->polygon = b2MakeOffsetRoundedBox( gfrand( 0.2f, 0.7f ), gfrand( 0.2f, 0.7f ),
													 (b2Vec2){ gfrand( -0.1f, 0.1f ), gfrand( -0.1f, 0.1f ) },
													 b2MakeRot( gfrand( -3.0f, 3.0f ) ), gfrand( 0.05f, 0.2f ) );
			}
			else
			{
				b2Vec2 points[6];
				for ( int i = 0; i < 6; ++i )
				{
					b2Rot q = b2MakeRot( 1.047f * i + gfrand( -0.3f, 0.3f ) );
					points[i] = b2RotateVector( q, (b2Vec2){ gfrand( 0.4f, 0.9f ), 0.0f } );
				}
				b2Hull hull = b2ComputeHull( points, 6 );
				s->polygon = b2MakePolygon( &hull, ( grand() & 1 ) ? 0.0f : gfrand( 0.02f, 0.1f ) );
			}
			break;
		}
		case b2_chainSegmentShape:
		{
			float l = gfrand( 0.8f, 2.0f );
			b2ChainSegment c;
			c.ghost1 = (b2Vec2){ -2.0f * l, gfrand( -0.5f, 0.5f ) };
			c.segment.point1 = (b2Vec2){ -l, gfrand( -0.05f, 0.05f ) };
			c.segment.point2 = (b2Vec2){ l, gfrand( -0.05f, 0.05f ) };
			c.ghost2 = (b2Vec2){ 2.0f * l, gfrand( -0.5f, 0.5f ) };
			c.chainId = 0;
			s->chainSegment = c;
			break;
		}
		default:
			break;
	}
}

static void makeShape( b2Shape* s, b2ShapeType type, int variant, bool rolling )
{
	memset( s, 0, sizeof( *s ) );
	s->id = (int)( grand() % 1000 );
	s->generation = (uint16_t)( grand() & 0xffff );
	s->sensorIndex = B2_NULL_INDEX;
	s->material.friction = gfrand( 0.0f, 1.0f );
	s->material.restitution = gfrand( 0.0f, 1.0f );
	s->material.rollingResistance = rolling ? gfrand( 0.0f, 0.5f ) : 0.0f;
	s->material.tangentSpeed = ( variant % 2 ) ? gfrand( -2.0f, 2.0f ) : 0.0f;
	s->material.userMaterialId = grand();
	makeGeometry( s, type, variant );
}

// ---------------------------------------------------------------- driver

static b2World g_world;

static const float g_fractions[STEP_COUNT] = { 0.45f, 0.46f, 0.48f, 0.5f, 0.55f, 0.62f, 0.7f, 0.8f,
											   1.0f, 1.5f,  1.0f,  0.75f, 0.6f, 0.5f,  0.49f, 0.48f };

static void scenario( b2ShapeType typeA, b2ShapeType typeB, int variant )
{
	static b2Shape shapeA, shapeB;
	bool rolling = variant == 1 || variant == 5;
	makeShape( &shapeA, typeA, variant, rolling );
	makeShape( &shapeB, typeB, variant, rolling );
	// only one side rolls in variant 5
	if ( variant == 5 ) shapeB.material.rollingResistance = 0.0f;

	shapeA.enableHitEvents = variant == 3;
	shapeB.enableHitEvents = variant == 4 || variant == 5;
	shapeA.enablePreSolveEvents = variant == 3 || variant == 5;
	shapeB.enablePreSolveEvents = variant == 4;

	memset( &g_world, 0, sizeof( g_world ) );
	g_world.worldId = (uint16_t)( grand() % 128 );
	g_world.frictionCallback = variant == 2 ? frictionCallback : NULL;
	g_world.restitutionCallback = variant == 2 ? restitutionCallback : NULL;
	g_world.preSolveFcn = ( variant == 3 || variant == 5 ) ? preSolve : NULL;
	g_preSolveCount = 0;
	g_lastA = b2_nullShapeId;
	g_lastB = b2_nullShapeId;

	static b2ContactSim sim;
	memset( &sim, 0, sizeof( sim ) );
	sim.cache = b2_emptySimplexCache;
	// as b2CreateContact sets them, plus stale bits b2UpdateContact must keep or clear
	sim.simFlags = b2_contactRecycleFlag | b2_simRelativeTransformValid;
	if ( shapeA.enablePreSolveEvents || shapeB.enablePreSolveEvents ) sim.simFlags |= b2_simEnablePreSolveEvents;
	if ( typeA == b2_chainSegmentShape || typeB == b2_chainSegmentShape ) sim.simFlags |= b2_simChainSegment;
	if ( variant == 4 ) sim.simFlags |= b2_simEnableHitEvent | b2_simTouchingFlag;

	printf( "(:scenario" );
	gi( variant ); gi( g_world.worldId );
	printf( " (" );
	gb( g_world.frictionCallback != NULL ); gb( g_world.restitutionCallback != NULL ); gb( g_world.preSolveFcn != NULL );
	printf( ")" );
	gi( sim.simFlags );
	pshape( &shapeA );
	pshape( &shapeB );
	printf( ")\n" );

	bool far = variant == 1 || variant == 5;
	b2Pos base = far ? (b2Pos){ 123456.789 + gfrand( -1.0f, 1.0f ), -98765.4321 + gfrand( -1.0f, 1.0f ) }
					 : (b2Pos){ gfrand( -2.0f, 2.0f ), gfrand( -2.0f, 2.0f ) };
	float angleA = gfrand( -3.0f, 3.0f );
	float angleB = gfrand( -3.0f, 3.0f );
	float direction;
	if ( typeA == b2_chainSegmentShape )
	{
		// mostly from the solid side, sometimes from behind
		direction = ( variant == 4 ? -1.5708f : 1.5708f ) + gfrand( -0.6f, 0.6f );
		angleA = gfrand( -0.3f, 0.3f );
	}
	else
	{
		direction = gfrand( -3.14f, 3.14f );
	}
	float reach = extent( &shapeA ) + extent( &shapeB );
	b2Vec2 offsetA = { gfrand( -0.2f, 0.2f ), gfrand( -0.2f, 0.2f ) };
	b2Vec2 offsetB = { gfrand( -0.2f, 0.2f ), gfrand( -0.2f, 0.2f ) };

	for ( int k = 0; k < STEP_COUNT; ++k )
	{
		b2WorldTransform xfA, xfB;
		xfA.q = b2MakeRot( angleA + 0.01f * k );
		xfA.p = (b2Pos){ base.x + 0.001 * k, base.y - 0.002 * k };
		b2Vec2 d = b2RotateVector( b2MakeRot( direction + 0.02f * k ), (b2Vec2){ reach * g_fractions[k], 0.0f } );
		xfB.q = b2MakeRot( angleB + 0.03f * k );
		xfB.p = (b2Pos){ xfA.p.x + d.x, xfA.p.y + d.y };

		b2Vec2 centerOffsetA = b2RotateVector( xfA.q, offsetA );
		b2Vec2 centerOffsetB = b2RotateVector( xfB.q, offsetB );

		// seed the stored impulses
		float seed[11];
		for ( int i = 0; i < 11; ++i ) seed[i] = gfrand( -5.0f, 5.0f );
		sim.manifold.rollingImpulse = seed[0];
		for ( int i = 0; i < 2; ++i )
		{
			b2ManifoldPoint* mp = sim.manifold.points + i;
			mp->normalImpulse = seed[1 + 5 * i];
			mp->tangentImpulse = seed[2 + 5 * i];
			mp->totalNormalImpulse = seed[3 + 5 * i];
			mp->normalVelocity = seed[4 + 5 * i];
			mp->baseSeparation = seed[5 + 5 * i];
		}

		bool touching = b2UpdateContact( &g_world, &sim, &shapeA, xfA, centerOffsetA, &shapeB, xfB, centerOffsetB );

		printf( "(:step" );
		pwxf( xfA ); pwxf( xfB );
		printf( " (" ); pv( centerOffsetA ); printf( ")" );
		printf( " (" ); pv( centerOffsetB ); printf( ")" );
		printf( " (" );
		for ( int i = 0; i < 11; ++i ) mf( seed[i] );
		printf( ")" );
		printf( " (" );
		gb( touching ); gi( sim.simFlags ); mf( sim.friction ); mf( sim.restitution ); mf( sim.rollingResistance );
		mf( sim.tangentSpeed );
		pcache( &sim.cache );
		pmanifold( &sim.manifold );
		gi( g_preSolveCount );
		printf( " (" );
		gi( g_lastA.index1 ); gi( g_lastA.world0 ); gi( g_lastA.generation );
		gi( g_lastB.index1 ); gi( g_lastB.world0 ); gi( g_lastB.generation );
		printf( ")))\n" );
	}
}

int main( void )
{
	static const b2ShapeType pairs[][2] = {
		{ b2_circleShape, b2_circleShape },			  { b2_capsuleShape, b2_circleShape },
		{ b2_capsuleShape, b2_capsuleShape },		  { b2_segmentShape, b2_circleShape },
		{ b2_segmentShape, b2_capsuleShape },		  { b2_segmentShape, b2_polygonShape },
		{ b2_polygonShape, b2_circleShape },		  { b2_polygonShape, b2_capsuleShape },
		{ b2_polygonShape, b2_polygonShape },		  { b2_chainSegmentShape, b2_circleShape },
		{ b2_chainSegmentShape, b2_capsuleShape },	  { b2_chainSegmentShape, b2_polygonShape },
	};

	// b2CanCollide over the whole registry
	printf( "(:can-collide" );
	for ( int a = 0; a < b2_shapeTypeCount; ++a )
		for ( int b = 0; b < b2_shapeTypeCount; ++b )
			gb( b2CanCollide( a, b ) );
	printf( ")\n" );

	for ( int p = 0; p < (int)( sizeof( pairs ) / sizeof( pairs[0] ) ); ++p )
	{
		for ( int variant = 0; variant < VARIANT_COUNT; ++variant )
		{
			scenario( pairs[p][0], pairs[p][1], variant );
		}
	}
	return 0;
}
