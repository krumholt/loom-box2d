// Golden data for src/manifold.lisp: the chain segment functions of manifold.c,
// b2CollideChainSegmentAndCircle, b2CollideChainSegmentAndCapsule and
// b2CollideChainSegmentAndPolygon. Every input is printed.
//
// Records:
//   (:chain-circle CHAIN CIRCLE XF MANIFOLD)
//   (:chain-capsule CHAIN CAPSULE XF CACHE-IN MANIFOLD CACHE-OUT)
//   (:chain-polygon CHAIN POLYGON XF CACHE-IN MANIFOLD CACHE-OUT)
// with
//   CHAIN    = (ghost1.x ghost1.y p1.x p1.y p2.x p2.y ghost2.x ghost2.y)
//   CACHE    = (count a0 a1 a2 b0 b1 b2)
// and CIRCLE, CAPSULE, POLYGON, XF, MANIFOLD as in manifold.c. A pose is
// collided three times, the later calls slightly moved and warm-started with
// the cache of the previous one.
#include "golden.h"

#include "box2d/collision.h"
#include "box2d/constants.h"
#include "box2d/math_functions.h"

#include <float.h>
#include <string.h>

static void mf( float x )
{
	if ( isnan( x ) ) printf( signbit( x ) ? " -nan" : " nan" );
	else gf( x );
}

static void pv( b2Vec2 v ) { mf( v.x ); mf( v.y ); }

static void pxf( b2Transform t )
{
	printf( " (" );
	mf( t.p.x ); mf( t.p.y ); mf( t.q.c ); mf( t.q.s );
	printf( ")" );
}

static void pcircle( const b2Circle* c )
{
	printf( " (" );
	pv( c->center ); mf( c->radius );
	printf( ")" );
}

static void pcapsule( const b2Capsule* c )
{
	printf( " (" );
	pv( c->center1 ); pv( c->center2 ); mf( c->radius );
	printf( ")" );
}

static void pchain( const b2ChainSegment* s )
{
	printf( " (" );
	pv( s->ghost1 ); pv( s->segment.point1 ); pv( s->segment.point2 ); pv( s->ghost2 );
	printf( ")" );
}

static void ppolygon( const b2Polygon* p )
{
	printf( " (" );
	gi( p->count ); mf( p->radius ); pv( p->centroid );
	printf( " (" );
	for ( int i = 0; i < p->count; ++i ) pv( p->vertices[i] );
	printf( ") (" );
	for ( int i = 0; i < p->count; ++i ) pv( p->normals[i] );
	printf( "))" );
}

static void pcache( const b2SimplexCache* c )
{
	printf( " (" );
	gi( c->count );
	for ( int i = 0; i < 3; ++i ) gi( c->indexA[i] );
	for ( int i = 0; i < 3; ++i ) gi( c->indexB[i] );
	printf( ")" );
}

static void pmanifold( const b2LocalManifold* m )
{
	printf( " (" );
	pv( m->normal );
	gi( m->pointCount );
	for ( int i = 0; i < 2; ++i )
	{
		printf( " (" );
		pv( m->points[i].point ); mf( m->points[i].separation ); gi( m->points[i].id );
		printf( ")" );
	}
	printf( ")" );
}

// ------------------------------------------------------------------ inputs

static const float pi = 3.14159265359f;

static float rradius( float s ) { return ( grand() % 3 == 0 ) ? 0.0f : gfrand( 0.0f, s ); }

static b2Rot rrot( void )
{
	if ( grand() % 4 == 0 )
	{
		static const b2Rot axes[4] = { { 1.0f, 0.0f }, { 0.0f, 1.0f }, { -1.0f, 0.0f }, { 0.0f, -1.0f } };
		return axes[grand() % 4];
	}
	return b2MakeRot( gfrand( -pi, pi ) );
}

static b2Vec2 rvec( float s ) { return (b2Vec2){ gfrand( -s, s ), gfrand( -s, s ) }; }

// b2FixGhostVertices of shape.c: a ghost on its endpoint becomes a convex corner.
static void fixGhosts( b2ChainSegment* c )
{
	b2Vec2 p1 = c->segment.point1;
	b2Vec2 p2 = c->segment.point2;
	float tolSqr = B2_LINEAR_SLOP * B2_LINEAR_SLOP;
	if ( b2DistanceSquared( c->ghost1, p1 ) <= tolSqr )
	{
		b2Vec2 normal = b2RightPerp( b2Normalize( b2Sub( p2, p1 ) ) );
		c->ghost1 = b2Sub( p1, normal );
	}
	if ( b2DistanceSquared( c->ghost2, p2 ) <= tolSqr )
	{
		b2Vec2 normal = b2RightPerp( b2Normalize( b2Sub( p2, p1 ) ) );
		c->ghost2 = b2Sub( p2, normal );
	}
}

// The bend at a ghost vertex: convex (negative), flat, concave (positive), or
// close to the 0.01 tolerances.
static float rbend( void )
{
	switch ( grand() % 8 )
	{
		case 0: return 0.0f;
		case 1: return ( grand() & 1 ) ? 0.005f : -0.005f;
		case 2: return ( grand() & 1 ) ? 0.02f : -0.02f;
		case 3: return -gfrand( 0.1f, 1.5f );
		case 4: return gfrand( 0.1f, 1.5f );
		default: return gfrand( -1.5f, 1.5f );
	}
}

static b2ChainSegment rchain( void )
{
	b2ChainSegment c;
	b2Vec2 p1 = rvec( 0.5f );
	b2Rot d = rrot();
	b2Vec2 dir = { d.c, d.s };
	float length = gfrand( 0.2f, 2.0f );
	b2Vec2 p2 = b2MulAdd( p1, length, dir );
	c.segment.point1 = p1;
	c.segment.point2 = p2;
	c.ghost1 = b2MulSub( p1, gfrand( 0.2f, 1.5f ), b2RotateVector( b2MakeRot( rbend() ), dir ) );
	c.ghost2 = b2MulAdd( p2, gfrand( 0.2f, 1.5f ), b2RotateVector( b2MakeRot( rbend() ), dir ) );
	if ( grand() % 16 == 0 ) c.ghost1 = p1;
	if ( grand() % 16 == 0 ) c.ghost2 = p2;
	fixGhosts( &c );
	c.chainId = 0;
	return c;
}

static b2Capsule rcapsule( float s )
{
	b2Capsule c;
	c.center1 = rvec( s );
	b2Rot d = rrot();
	float length = gfrand( 0.05f, 2.0f * s );
	c.center2 = b2MulAdd( c.center1, length, (b2Vec2){ d.c, d.s } );
	c.radius = rradius( 0.4f * s );
	return c;
}

static b2Polygon rpolygon( float s )
{
	switch ( grand() % 6 )
	{
		case 0:
			return b2MakeBox( gfrand( 0.05f, s ), gfrand( 0.05f, s ) );
		case 1:
			return b2MakeRoundedBox( gfrand( 0.05f, s ), gfrand( 0.05f, s ), gfrand( 0.0f, 0.3f * s ) );
		case 2:
			return b2MakeOffsetBox( gfrand( 0.05f, s ), gfrand( 0.05f, s ), rvec( 0.5f * s ), rrot() );
		case 3:
		case 4:
		{
			int n = 3 + grand() % 6;
			float r = gfrand( 0.1f, s );
			float phase = gfrand( -pi, pi );
			b2Vec2 pts[B2_MAX_POLYGON_VERTICES];
			for ( int i = 0; i < n; ++i )
			{
				b2Rot q = b2MakeRot( phase + 2.0f * pi * i / n );
				pts[i] = (b2Vec2){ r * q.c, r * q.s };
			}
			b2Hull hull = b2ComputeHull( pts, n );
			if ( hull.count >= 3 ) return b2MakePolygon( &hull, rradius( 0.3f * s ) );
			return b2MakeSquare( s );
		}
		default:
		{
			for ( ;; )
			{
				int n = 3 + grand() % 6;
				b2Vec2 pts[B2_MAX_POLYGON_VERTICES];
				for ( int i = 0; i < n; ++i ) pts[i] = rvec( s );
				b2Hull hull = b2ComputeHull( pts, n );
				if ( hull.count >= 3 ) return b2MakeOffsetRoundedPolygon( &hull, rvec( 0.3f * s ), rrot(), rradius( 0.3f * s ) );
			}
		}
	}
}

// A transform putting the local point CENTER of B near the segment: at
// fraction t along it, d along its normal (the collision side is positive).
static b2Transform rplace( const b2ChainSegment* c, b2Vec2 center, float reach )
{
	b2Vec2 p1 = c->segment.point1, p2 = c->segment.point2;
	b2Vec2 normal = b2RightPerp( b2Normalize( b2Sub( p2, p1 ) ) );
	float t = gfrand( -0.6f, 1.6f );
	float d = gfrand( -0.3f, reach );
	b2Vec2 target = b2MulAdd( b2Lerp( p1, p2, t ), d, normal );
	b2Transform xf;
	xf.q = rrot();
	xf.p = b2Sub( target, b2RotateVector( xf.q, center ) );
	return xf;
}

// A transform putting the local point VERTEX of B (radius RADIUS) just above or below
// the segment line: at fraction t along it, GAP beyond its rounded surface.
static b2Transform rtouch( const b2ChainSegment* c, b2Vec2 vertex, float radius )
{
	b2Vec2 p1 = c->segment.point1, p2 = c->segment.point2;
	b2Vec2 normal = b2RightPerp( b2Normalize( b2Sub( p2, p1 ) ) );
	float t = ( grand() % 3 == 0 ) ? ( ( grand() & 1 ) ? gfrand( -0.1f, 0.05f ) : gfrand( 0.95f, 1.1f ) )
								   : gfrand( -0.2f, 1.2f );
	float gap = radius + gfrand( -0.05f, 0.03f );
	b2Vec2 target = b2MulAdd( b2Lerp( p1, p2, t ), gap, normal );
	b2Transform xf;
	xf.q = rrot();
	xf.p = b2Sub( target, b2RotateVector( xf.q, vertex ) );
	return xf;
}

// The pose a little later.
static b2Transform nudge( b2Transform xf )
{
	xf.p = b2Add( xf.p, rvec( 0.03f ) );
	xf.q = b2MulRot( xf.q, b2MakeRot( gfrand( -0.05f, 0.05f ) ) );
	return xf;
}

// ------------------------------------------------------------------ records

static void chainCircle( b2ChainSegment a, b2Circle b, b2Transform xf )
{
	b2LocalManifold m = b2CollideChainSegmentAndCircle( &a, &b, xf );
	printf( "(:chain-circle" ); pchain( &a ); pcircle( &b ); pxf( xf ); pmanifold( &m ); printf( ")\n" );
}

static void chainCapsule( b2ChainSegment a, b2Capsule b, b2Transform xf, b2SimplexCache* cache )
{
	printf( "(:chain-capsule" ); pchain( &a ); pcapsule( &b ); pxf( xf ); pcache( cache );
	b2LocalManifold m = b2CollideChainSegmentAndCapsule( &a, &b, xf, cache );
	pmanifold( &m ); pcache( cache ); printf( ")\n" );
}

static void chainPolygon( b2ChainSegment a, b2Polygon b, b2Transform xf, b2SimplexCache* cache )
{
	printf( "(:chain-polygon" ); pchain( &a ); ppolygon( &b ); pxf( xf ); pcache( cache );
	b2LocalManifold m = b2CollideChainSegmentAndPolygon( &a, &b, xf, cache );
	pmanifold( &m ); pcache( cache ); printf( ")\n" );
}

static b2Transform mkxf( float x, float y, float c, float s ) { return (b2Transform){ { x, y }, { c, s } }; }

static b2ChainSegment mkchain( b2Vec2 g1, b2Vec2 p1, b2Vec2 p2, b2Vec2 g2 )
{
	b2ChainSegment c = { g1, { p1, p2 }, g2, 0 };
	return c;
}

int main( void )
{
	// Flat ground from right to left, so the collision side faces up (normal (0, 1)).
	b2ChainSegment flat = mkchain( (b2Vec2){ 2.0f, 0.0f }, (b2Vec2){ 1.0f, 0.0f }, (b2Vec2){ -1.0f, 0.0f },
								   (b2Vec2){ -2.0f, 0.0f } );
	// Convex corners at both ends, concave corners at both ends.
	b2ChainSegment convex = mkchain( (b2Vec2){ 2.0f, -1.0f }, (b2Vec2){ 1.0f, 0.0f }, (b2Vec2){ -1.0f, 0.0f },
									 (b2Vec2){ -2.0f, -1.0f } );
	b2ChainSegment concave = mkchain( (b2Vec2){ 2.0f, 1.0f }, (b2Vec2){ 1.0f, 0.0f }, (b2Vec2){ -1.0f, 0.0f },
									  (b2Vec2){ -2.0f, 1.0f } );
	// box2d's test_chain.c DegenerateGhostTest: ghosts on the endpoints, fixed as b2CreateChainSegmentShape does
	b2ChainSegment degenerate = mkchain( (b2Vec2){ 4.0f, 0.0f }, (b2Vec2){ 4.0f, 0.0f }, (b2Vec2){ 0.0f, 0.0f },
										 (b2Vec2){ 0.0f, 0.0f } );
	fixGhosts( &degenerate );
	b2ChainSegment fixed[4] = { flat, convex, concave, degenerate };

	// ---------------------------------------------------------- chain/circle
	{
		b2Circle c = { { 0.0f, 0.0f }, 0.25f };
		for ( int k = 0; k < 4; ++k )
		{
			b2ChainSegment s = fixed[k];
			chainCircle( s, c, mkxf( 0.0f, 0.25f, 1.0f, 0.0f ) );	   // resting
			chainCircle( s, c, mkxf( 0.0f, 0.1f, 1.0f, 0.0f ) );	   // overlapping
			chainCircle( s, c, mkxf( 0.0f, -0.1f, 1.0f, 0.0f ) );	   // behind: one-sided
			chainCircle( s, c, mkxf( 1.2f, 0.1f, 1.0f, 0.0f ) );	   // past point1
			chainCircle( s, c, mkxf( 1.2f, 0.0f, 1.0f, 0.0f ) );
			chainCircle( s, c, mkxf( -1.2f, 0.1f, 1.0f, 0.0f ) );	   // past point2
			chainCircle( s, c, mkxf( -1.2f, 0.0f, 1.0f, 0.0f ) );
			chainCircle( s, c, mkxf( 1.0f, 0.2f, 1.0f, 0.0f ) );	   // above point1
			chainCircle( s, c, mkxf( -1.0f, 0.2f, 1.0f, 0.0f ) );	   // above point2
			chainCircle( s, c, mkxf( 0.0f, 0.3f, 1.0f, 0.0f ) );	   // separated
		}
		// test_chain.c CollideEnds
		b2Circle e = { { 0.0f, 0.0f }, 0.5f };
		chainCircle( degenerate, e, mkxf( 4.3f, 0.2f, 1.0f, 0.0f ) );
		chainCircle( degenerate, e, mkxf( -0.3f, 0.2f, 1.0f, 0.0f ) );
	}
	for ( int i = 0; i < 700; ++i )
	{
		b2ChainSegment s = rchain();
		b2Circle c = { rvec( 0.3f ), rradius( 0.4f ) };
		chainCircle( s, c, rplace( &s, c.center, 0.6f ) );
	}

	// --------------------------------------------------------- chain/polygon
	{
		b2Polygon box = b2MakeBox( 0.25f, 0.25f );
		b2Polygon square = b2MakeSquare( 0.25f );
		b2Polygon rbox = b2MakeRoundedBox( 0.2f, 0.2f, 0.05f );
		b2Rot q45 = b2MakeRot( 0.25f * pi );
		for ( int k = 0; k < 4; ++k )
		{
			b2ChainSegment s = fixed[k];
			b2Polygon polys[3] = { box, square, rbox };
			for ( int j = 0; j < 3; ++j )
			{
				b2Polygon p = polys[j];
				b2SimplexCache cache = { 0 };
				chainPolygon( s, p, mkxf( 0.0f, 0.25f, 1.0f, 0.0f ), &cache ); // resting
				chainPolygon( s, p, mkxf( 0.0f, 0.252f, 1.0f, 0.0f ), &cache );
				cache = (b2SimplexCache){ 0 };
				chainPolygon( s, p, mkxf( 0.0f, 0.2f, 1.0f, 0.0f ), &cache );	// overlapping
				cache = (b2SimplexCache){ 0 };
				chainPolygon( s, p, mkxf( 0.0f, 0.26f, 1.0f, 0.0f ), &cache );	// just above
				cache = (b2SimplexCache){ 0 };
				chainPolygon( s, p, mkxf( 0.0f, -0.3f, 1.0f, 0.0f ), &cache );	// behind
				cache = (b2SimplexCache){ 0 };
				chainPolygon( s, p, mkxf( 1.2f, 0.26f, 1.0f, 0.0f ), &cache );	// over point1
				cache = (b2SimplexCache){ 0 };
				chainPolygon( s, p, mkxf( 1.26f, 0.26f, 1.0f, 0.0f ), &cache ); // corner past point1
				cache = (b2SimplexCache){ 0 };
				chainPolygon( s, p, mkxf( -1.26f, 0.26f, 1.0f, 0.0f ), &cache ); // corner past point2
				cache = (b2SimplexCache){ 0 };
				chainPolygon( s, p, mkxf( 1.2f, 0.1f, 1.0f, 0.0f ), &cache );	 // straddling point1
				cache = (b2SimplexCache){ 0 };
				chainPolygon( s, p, mkxf( 0.0f, 0.36f, q45.c, q45.s ), &cache ); // diamond on its tip
				chainPolygon( s, p, mkxf( 0.0f, 0.355f, q45.c, q45.s ), &cache );
				cache = (b2SimplexCache){ 0 };
				chainPolygon( s, p, mkxf( 1.0f, 0.37f, q45.c, q45.s ), &cache ); // tip over point1
				cache = (b2SimplexCache){ 0 };
				chainPolygon( s, p, mkxf( 0.5f, 0.3f, 0.0f, 1.0f ), &cache );	 // separated
			}
		}
		// test_chain.c CollideEnds
		b2SimplexCache cache = { 0 };
		chainPolygon( degenerate, square, mkxf( 4.26f, 0.26f, 1.0f, 0.0f ), &cache );
		cache = (b2SimplexCache){ 0 };
		chainPolygon( degenerate, square, mkxf( -0.26f, 0.26f, 1.0f, 0.0f ), &cache );
	}
	// Mostly the sequences with a contact are kept.
	for ( int i = 0, kept = 0; kept < 700; ++i )
	{
		b2ChainSegment s = rchain();
		b2Polygon p = rpolygon( 0.4f );
		b2Transform xf0 = ( i & 1 ) ? rplace( &s, p.centroid, 0.7f ) : rtouch( &s, p.vertices[grand() % p.count], p.radius );
		b2Transform xfs[3];
		for ( int k = 0; k < 3; ++k )
		{
			xfs[k] = xf0;
			xf0 = nudge( xf0 );
		}
		b2SimplexCache cache = { 0 };
		int points = 0;
		for ( int k = 0; k < 3; ++k ) points += b2CollideChainSegmentAndPolygon( &s, &p, xfs[k], &cache ).pointCount;
		if ( points == 0 && i % 8 != 0 ) continue;
		kept += 1;
		cache = (b2SimplexCache){ 0 };
		for ( int k = 0; k < 3; ++k ) chainPolygon( s, p, xfs[k], &cache );
	}

	// --------------------------------------------------------- chain/capsule
	{
		b2Capsule c = { { -0.5f, 0.0f }, { 0.5f, 0.0f }, 0.1f };
		for ( int k = 0; k < 4; ++k )
		{
			b2ChainSegment s = fixed[k];
			b2SimplexCache cache = { 0 };
			chainCapsule( s, c, mkxf( 0.0f, 0.1f, 1.0f, 0.0f ), &cache );
			chainCapsule( s, c, mkxf( 0.0f, 0.105f, 1.0f, 0.0f ), &cache );
			cache = (b2SimplexCache){ 0 };
			chainCapsule( s, c, mkxf( 1.3f, 0.12f, 1.0f, 0.0f ), &cache );
			cache = (b2SimplexCache){ 0 };
			chainCapsule( s, c, mkxf( 0.0f, 0.6f, 0.0f, 1.0f ), &cache );
			cache = (b2SimplexCache){ 0 };
			chainCapsule( s, c, mkxf( 1.0f, 0.3f, 0.8f, 0.6f ), &cache );
			cache = (b2SimplexCache){ 0 };
			chainCapsule( s, c, mkxf( 0.0f, -0.2f, 1.0f, 0.0f ), &cache );
		}
	}
	for ( int i = 0, kept = 0; kept < 400; ++i )
	{
		b2ChainSegment s = rchain();
		b2Capsule c = rcapsule( 0.4f );
		b2Transform xf0 = ( i & 1 ) ? rplace( &s, b2Lerp( c.center1, c.center2, 0.5f ), 0.7f )
									: rtouch( &s, ( grand() & 1 ) ? c.center1 : c.center2, c.radius );
		b2Transform xfs[3];
		for ( int k = 0; k < 3; ++k )
		{
			xfs[k] = xf0;
			xf0 = nudge( xf0 );
		}
		b2SimplexCache cache = { 0 };
		int points = 0;
		for ( int k = 0; k < 3; ++k ) points += b2CollideChainSegmentAndCapsule( &s, &c, xfs[k], &cache ).pointCount;
		if ( points == 0 && i % 8 != 0 ) continue;
		kept += 1;
		cache = (b2SimplexCache){ 0 };
		for ( int k = 0; k < 3; ++k ) chainCapsule( s, c, xfs[k], &cache );
	}

	return 0;
}
