// Golden data for src/manifold.lisp: every b2Collide* function of manifold.c
// except the chain segment ones (see manifold-chain.c). Every input is
// printed, so the Lisp side needs no generator.
//
// Records (KIND SHAPE-A SHAPE-B XF MANIFOLD):
//   :circles :capsule-circle :segment-circle :polygon-circle :capsules
//   :segment-capsule :polygon-capsule :polygons :segment-polygon
// with
//   CIRCLE   = (cx cy radius)
//   CAPSULE  = (c1x c1y c2x c2y radius)
//   SEGMENT  = (p1x p1y p2x p2y)
//   POLYGON  = (count radius cx cy (vertices...) (normals...))
//   XF       = (px py c s)
//   MANIFOLD = (nx ny point-count (x y separation id) (x y separation id))
// Both manifold points are printed whatever the point count: the port fills
// the whole b2LocalManifold. Floats print as in golden.h except that a NaN
// prints as nan or -nan after its sign bit.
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

static void psegment( const b2Segment* s )
{
	printf( " (" );
	pv( s->point1 ); pv( s->point2 );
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

// Random rotation; one in four is an exact axis rotation (parallel edges).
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

// A transform placing B within reach R of A's origin.
static b2Transform rxf( float reach )
{
	b2Transform xf;
	float r = gfrand( 0.0f, reach );
	b2Rot d = b2MakeRot( gfrand( -pi, pi ) );
	xf.p = (b2Vec2){ r * d.c, r * d.s };
	xf.q = rrot();
	return xf;
}

static b2Capsule rcapsule( float s )
{
	b2Capsule c;
	c.center1 = rvec( s );
	b2Rot d = rrot();
	float length = ( grand() % 8 == 0 ) ? gfrand( 0.001f, 0.01f ) : gfrand( 0.05f, 2.0f * s );
	c.center2 = b2MulAdd( c.center1, length, (b2Vec2){ d.c, d.s } );
	c.radius = rradius( 0.4f * s );
	return c;
}

static b2Polygon rpolygon( float s )
{
	int kind = grand() % 7;
	switch ( kind )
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
			// regular polygon, 3..8 vertices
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
		case 5:
		{
			// random hull
			for ( ;; )
			{
				int n = 3 + grand() % 6;
				b2Vec2 pts[B2_MAX_POLYGON_VERTICES];
				for ( int i = 0; i < n; ++i ) pts[i] = rvec( s );
				b2Hull hull = b2ComputeHull( pts, n );
				if ( hull.count >= 3 )
				{
					if ( grand() & 1 ) return b2MakePolygon( &hull, rradius( 0.3f * s ) );
					return b2MakeOffsetRoundedPolygon( &hull, rvec( 0.3f * s ), rrot(), rradius( 0.3f * s ) );
				}
			}
		}
		default:
			return b2MakeOffsetRoundedBox( gfrand( 0.05f, s ), gfrand( 0.05f, s ), rvec( 0.5f * s ), rrot(),
										   gfrand( 0.0f, 0.2f * s ) );
	}
}

// ------------------------------------------------------------------ records

static void circles( b2Circle a, b2Circle b, b2Transform xf )
{
	b2LocalManifold m = b2CollideCircles( &a, &b, xf );
	printf( "(:circles" ); pcircle( &a ); pcircle( &b ); pxf( xf ); pmanifold( &m ); printf( ")\n" );
}

static void capsuleCircle( b2Capsule a, b2Circle b, b2Transform xf )
{
	b2LocalManifold m = b2CollideCapsuleAndCircle( &a, &b, xf );
	printf( "(:capsule-circle" ); pcapsule( &a ); pcircle( &b ); pxf( xf ); pmanifold( &m ); printf( ")\n" );
}

static void segmentCircle( b2Segment a, b2Circle b, b2Transform xf )
{
	b2LocalManifold m = b2CollideSegmentAndCircle( &a, &b, xf );
	printf( "(:segment-circle" ); psegment( &a ); pcircle( &b ); pxf( xf ); pmanifold( &m ); printf( ")\n" );
}

static void polygonCircle( b2Polygon a, b2Circle b, b2Transform xf )
{
	b2LocalManifold m = b2CollidePolygonAndCircle( &a, &b, xf );
	printf( "(:polygon-circle" ); ppolygon( &a ); pcircle( &b ); pxf( xf ); pmanifold( &m ); printf( ")\n" );
}

static void capsules( b2Capsule a, b2Capsule b, b2Transform xf )
{
	b2LocalManifold m = b2CollideCapsules( &a, &b, xf );
	printf( "(:capsules" ); pcapsule( &a ); pcapsule( &b ); pxf( xf ); pmanifold( &m ); printf( ")\n" );
}

static void segmentCapsule( b2Segment a, b2Capsule b, b2Transform xf )
{
	b2LocalManifold m = b2CollideSegmentAndCapsule( &a, &b, xf );
	printf( "(:segment-capsule" ); psegment( &a ); pcapsule( &b ); pxf( xf ); pmanifold( &m ); printf( ")\n" );
}

static void polygonCapsule( b2Polygon a, b2Capsule b, b2Transform xf )
{
	b2LocalManifold m = b2CollidePolygonAndCapsule( &a, &b, xf );
	printf( "(:polygon-capsule" ); ppolygon( &a ); pcapsule( &b ); pxf( xf ); pmanifold( &m ); printf( ")\n" );
}

static void polygons( b2Polygon a, b2Polygon b, b2Transform xf )
{
	b2LocalManifold m = b2CollidePolygons( &a, &b, xf );
	printf( "(:polygons" ); ppolygon( &a ); ppolygon( &b ); pxf( xf ); pmanifold( &m ); printf( ")\n" );
}

static void segmentPolygon( b2Segment a, b2Polygon b, b2Transform xf )
{
	b2LocalManifold m = b2CollideSegmentAndPolygon( &a, &b, xf );
	printf( "(:segment-polygon" ); psegment( &a ); ppolygon( &b ); pxf( xf ); pmanifold( &m ); printf( ")\n" );
}

static b2Transform mkxf( float x, float y, float c, float s ) { return (b2Transform){ { x, y }, { c, s } }; }

int main( void )
{
	const float spec = B2_SPECULATIVE_DISTANCE;
	const b2Transform id = b2Transform_identity;

	// ---------------------------------------------------------------- circles
	{
		b2Circle a = { { 0.0f, 0.0f }, 0.5f }, b = { { 0.0f, 0.0f }, 0.5f };
		circles( a, b, mkxf( 1.0f, 0.0f, 1.0f, 0.0f ) );			 // exactly touching
		circles( a, b, mkxf( 1.0f + spec, 0.0f, 1.0f, 0.0f ) );	 // at the speculative distance
		circles( a, b, mkxf( 1.0f + 2.0f * spec, 0.0f, 1.0f, 0.0f ) ); // beyond
		circles( a, b, id );										 // coincident centers
		circles( a, b, mkxf( 0.0f, -0.3f, 0.0f, 1.0f ) );			 // deep
		b2Circle p = { { 0.25f, -0.5f }, 0.0f };
		circles( p, p, mkxf( 0.01f, 0.0f, 1.0f, 0.0f ) ); // radius 0
		circles( p, p, mkxf( 0.0f, 0.0f, 1.0f, 0.0f ) );
	}
	for ( int i = 0; i < 300; ++i )
	{
		b2Circle a = { rvec( 0.5f ), rradius( 0.5f ) }, b = { rvec( 0.5f ), rradius( 0.5f ) };
		circles( a, b, rxf( 2.0f ) );
	}

	// --------------------------------------------------------- capsule/circle
	{
		b2Capsule c = { { -1.0f, 0.0f }, { 1.0f, 0.0f }, 0.25f };
		b2Circle b = { { 0.0f, 0.0f }, 0.25f };
		capsuleCircle( c, b, mkxf( -1.5f, 0.0f, 1.0f, 0.0f ) ); // touching p1 cap
		capsuleCircle( c, b, mkxf( 1.5f, 0.0f, 1.0f, 0.0f ) );	 // touching p2 cap
		capsuleCircle( c, b, mkxf( 0.3f, 0.5f, 1.0f, 0.0f ) );	 // touching side
		capsuleCircle( c, b, mkxf( 0.3f, 0.0f, 1.0f, 0.0f ) );	 // center on the axis
		capsuleCircle( c, b, mkxf( 0.3f, 0.6f, 1.0f, 0.0f ) );	 // separated
		capsuleCircle( c, b, mkxf( -1.0f, 0.0f, 1.0f, 0.0f ) ); // center on p1
		b2Capsule z = { { 0.5f, 0.5f }, { 0.5f, 0.5f }, 0.25f };
		capsuleCircle( z, b, mkxf( 0.7f, 0.6f, 1.0f, 0.0f ) ); // zero length: NaN point
	}
	for ( int i = 0; i < 300; ++i )
	{
		b2Capsule a = rcapsule( 0.5f );
		b2Circle b = { rvec( 0.5f ), rradius( 0.5f ) };
		capsuleCircle( a, b, rxf( 2.0f ) );
	}

	// --------------------------------------------------------- segment/circle
	{
		b2Segment s = { { -1.0f, 0.0f }, { 1.0f, 0.0f } };
		b2Circle b = { { 0.0f, 0.0f }, 0.25f };
		segmentCircle( s, b, mkxf( 0.0f, 0.25f, 1.0f, 0.0f ) );
		segmentCircle( s, b, mkxf( 0.0f, -0.25f + spec, 1.0f, 0.0f ) );
		segmentCircle( s, b, mkxf( 1.25f, 0.0f, 1.0f, 0.0f ) );
		segmentCircle( s, b, mkxf( 0.5f, 0.0f, 1.0f, 0.0f ) );
	}
	for ( int i = 0; i < 150; ++i )
	{
		b2Capsule c = rcapsule( 0.5f );
		b2Segment a = { c.center1, c.center2 };
		b2Circle b = { rvec( 0.5f ), rradius( 0.5f ) };
		segmentCircle( a, b, rxf( 1.5f ) );
	}

	// --------------------------------------------------------- polygon/circle
	{
		b2Polygon box = b2MakeBox( 0.5f, 0.5f );
		b2Polygon rbox = b2MakeRoundedBox( 0.4f, 0.4f, 0.1f );
		b2Circle b = { { 0.0f, 0.0f }, 0.1f };
		b2Circle pt = { { 0.0f, 0.0f }, 0.0f };
		polygonCircle( box, b, mkxf( 0.6f, 0.0f, 1.0f, 0.0f ) );	   // touching face
		polygonCircle( box, b, mkxf( 0.6f, 0.6f, 1.0f, 0.0f ) );	   // corner region, beyond after normalize
		polygonCircle( box, b, mkxf( 0.55f, 0.55f, 1.0f, 0.0f ) );   // corner region, touching
		polygonCircle( box, b, mkxf( 0.55f, -0.55f, 1.0f, 0.0f ) );  // the other corner of the face
		polygonCircle( box, b, mkxf( 0.5f, 0.5f, 1.0f, 0.0f ) );	   // center on the vertex
		polygonCircle( box, b, mkxf( 0.5f, 0.7f, 1.0f, 0.0f ) );	   // on the face line past the vertex
		polygonCircle( box, b, mkxf( 0.0f, 0.0f, 1.0f, 0.0f ) );	   // center inside
		polygonCircle( box, b, mkxf( 0.2f, 0.3f, 1.0f, 0.0f ) );	   // inside
		polygonCircle( box, b, mkxf( 0.7f, 0.0f, 1.0f, 0.0f ) );	   // separated
		polygonCircle( box, pt, mkxf( 0.5f, 0.0f, 1.0f, 0.0f ) );	   // point on the face
		polygonCircle( rbox, b, mkxf( 0.6f, 0.0f, 1.0f, 0.0f ) );	   // rounded
		polygonCircle( rbox, b, mkxf( 0.55f, 0.55f, 1.0f, 0.0f ) );
		// A vertex at the origin, so that tiny offsets are representable: the circle center is
		// past v1 (or v2) of the reference edge but within FLT_EPSILON of its line.
		b2Polygon unit = b2MakeOffsetBox( 0.5f, 0.5f, (b2Vec2){ 0.5f, 0.5f }, b2Rot_identity );
		polygonCircle( unit, b, mkxf( -1.0e-8f, -2.0e-8f, 1.0f, 0.0f ) );
		polygonCircle( unit, b, mkxf( 1.0f + 1.0e-7f, -2.0e-8f, 1.0f, 0.0f ) );
		polygonCircle( unit, pt, mkxf( -1.0e-8f, -2.0e-8f, 1.0f, 0.0f ) );
		b2Polygon left = b2MakeOffsetBox( 0.5f, 0.5f, (b2Vec2){ -0.5f, 0.5f }, b2Rot_identity );
		polygonCircle( left, b, mkxf( 1.0e-8f, -2.0e-8f, 1.0f, 0.0f ) );
	}
	for ( int i = 0; i < 600; ++i )
	{
		b2Polygon a = rpolygon( 0.5f );
		b2Circle b = { rvec( 0.3f ), rradius( 0.4f ) };
		polygonCircle( a, b, rxf( 1.5f ) );
	}

	// --------------------------------------------------------------- capsules
	{
		b2Capsule a = { { -1.0f, 0.0f }, { 1.0f, 0.0f }, 0.1f };
		b2Capsule b = { { -1.0f, 0.0f }, { 1.0f, 0.0f }, 0.1f };
		capsules( a, b, mkxf( 0.3f, 0.2f, 1.0f, 0.0f ) );	   // parallel, overlapping projections
		capsules( a, b, mkxf( 0.3f, 0.2f, -1.0f, 0.0f ) );	   // anti-parallel
		capsules( a, b, mkxf( 0.0f, 0.2f, 1.0f, 0.0f ) );	   // parallel, aligned
		capsules( a, b, mkxf( 2.5f, 0.0f, 1.0f, 0.0f ) );	   // collinear, beyond
		capsules( a, b, mkxf( 2.2f, 0.0f, 1.0f, 0.0f ) );	   // collinear, touching caps
		capsules( a, b, mkxf( 1.0f, 0.0f, 1.0f, 0.0f ) );	   // collinear, overlapping
		capsules( a, b, mkxf( 0.0f, 0.0f, 0.0f, 1.0f ) );	   // crossing
		capsules( a, b, mkxf( 0.0f, 1.0f, 0.0f, 1.0f ) );	   // T: B's end on A's middle
		capsules( a, b, mkxf( 2.0f, 1.1f, 0.0f, 1.0f ) );	   // L: end to end
		capsules( a, b, mkxf( 0.3f, 0.2f + spec, 1.0f, 0.0f ) ); // parallel at the speculative distance
		capsules( a, b, mkxf( 0.3f, 0.5f, 1.0f, 0.0f ) );	   // parallel, separated
		capsules( a, b, mkxf( 1.5f, 0.15f, 1.0f, 0.0f ) );	   // parallel, half overlapping
		capsules( a, b, mkxf( -1.5f, 0.15f, 1.0f, 0.0f ) );
		capsules( a, b, mkxf( 1.5f, -0.15f, -1.0f, 0.0f ) );
		capsules( a, b, mkxf( 0.0f, 0.5f, 0.995f, 0.0998f ) ); // slightly tilted
		capsules( a, b, mkxf( 0.0f, 0.5f, 0.8f, 0.6f ) );	   // tilted, falls back to one point
		b2Capsule s = { { 0.0f, 0.0f }, { 0.002f, 0.0f }, 0.1f }; // very short
		capsules( a, s, mkxf( 0.0f, 0.15f, 1.0f, 0.0f ) );
		capsules( s, a, mkxf( 0.0f, 0.15f, 0.0f, 1.0f ) );
		capsules( s, s, mkxf( 0.001f, 0.1f, 1.0f, 0.0f ) );
	}
	for ( int i = 0; i < 800; ++i )
	{
		b2Capsule a = rcapsule( 0.5f ), b = rcapsule( 0.5f );
		capsules( a, b, rxf( 1.5f ) );
	}

	// -------------------------------------------------------- segment/capsule
	{
		b2Segment s = { { -1.0f, 0.0f }, { 1.0f, 0.0f } };
		b2Capsule b = { { -0.5f, 0.0f }, { 0.5f, 0.0f }, 0.2f };
		segmentCapsule( s, b, mkxf( 0.0f, 0.2f, 1.0f, 0.0f ) );
		segmentCapsule( s, b, mkxf( 0.0f, -0.2f, -1.0f, 0.0f ) );
		segmentCapsule( s, b, mkxf( 0.0f, 0.3f, 0.0f, 1.0f ) );
	}
	for ( int i = 0; i < 300; ++i )
	{
		b2Capsule c = rcapsule( 0.5f );
		b2Segment a = { c.center1, c.center2 };
		b2Capsule b = rcapsule( 0.5f );
		segmentCapsule( a, b, rxf( 1.5f ) );
	}

	// -------------------------------------------------------- polygon/capsule
	{
		b2Polygon box = b2MakeBox( 0.5f, 0.5f );
		b2Capsule c = { { -0.5f, 0.0f }, { 0.5f, 0.0f }, 0.1f };
		polygonCapsule( box, c, mkxf( 0.0f, 0.6f, 1.0f, 0.0f ) );	 // resting on the face
		polygonCapsule( box, c, mkxf( 0.0f, 0.55f, 1.0f, 0.0f ) );	 // overlapping the face
		polygonCapsule( box, c, mkxf( 1.0f, 0.6f, 1.0f, 0.0f ) );	 // half on the face
		polygonCapsule( box, c, mkxf( 1.2f, 0.7f, 1.0f, 0.0f ) );	 // cap to corner
		polygonCapsule( box, c, mkxf( 0.0f, 1.0f, 0.0f, 1.0f ) );	 // standing up
		polygonCapsule( box, c, mkxf( 0.0f, 0.0f, 0.0f, 1.0f ) );	 // deep
		polygonCapsule( box, c, mkxf( 0.0f, 0.7f, 1.0f, 0.0f ) );	 // separated
	}
	for ( int i = 0; i < 500; ++i )
	{
		b2Polygon a = rpolygon( 0.5f );
		b2Capsule b = rcapsule( 0.4f );
		polygonCapsule( a, b, rxf( 1.5f ) );
	}

	// --------------------------------------------------------------- polygons
	{
		b2Polygon box = b2MakeBox( 0.5f, 0.5f );
		b2Polygon rbox = b2MakeRoundedBox( 0.4f, 0.4f, 0.1f );
		b2Polygon small = b2MakeBox( 0.25f, 0.25f );
		float slop = B2_LINEAR_SLOP;
		// faces
		polygons( box, box, mkxf( 1.0f, 0.0f, 1.0f, 0.0f ) );				  // exactly touching
		polygons( box, box, mkxf( 1.0f, 0.3f, 1.0f, 0.0f ) );				  // touching, offset
		polygons( box, box, mkxf( 1.0f + 0.05f * slop, 0.0f, 1.0f, 0.0f ) );  // within 0.1 slop
		polygons( box, box, mkxf( 1.0f + 0.5f * slop, 0.0f, 1.0f, 0.0f ) );   // disjoint, parallel
		polygons( box, box, mkxf( 1.0f + spec, 0.0f, 1.0f, 0.0f ) );		  // at the speculative distance
		polygons( box, box, mkxf( 1.0f + 2.0f * spec, 0.0f, 1.0f, 0.0f ) );   // beyond
		polygons( box, box, mkxf( 0.2f, 0.1f, 1.0f, 0.0f ) );				  // deep
		polygons( box, box, id );											  // coincident
		polygons( box, small, mkxf( 0.0f, 0.75f, 1.0f, 0.0f ) );			  // small on big
		polygons( small, box, mkxf( 0.0f, 0.75f, 1.0f, 0.0f ) );			  // big on small: flip
		polygons( small, box, mkxf( 0.74f, 0.0f, 0.0f, 1.0f ) );
		polygons( rbox, rbox, mkxf( 1.0f, 0.0f, 1.0f, 0.0f ) );			  // rounded
		polygons( rbox, box, mkxf( 0.95f, 0.2f, -1.0f, 0.0f ) );
		// vertex-vertex, every fraction combination
		for ( int k = 0; k < 4; ++k )
		{
			float sx = ( k & 1 ) ? -1.0f : 1.0f, sy = ( k & 2 ) ? -1.0f : 1.0f;
			polygons( box, box, mkxf( sx * 1.01f, sy * 1.01f, 1.0f, 0.0f ) );
			polygons( box, box, mkxf( sx * 1.003f, sy * 1.004f, 0.0f, 1.0f ) );
			polygons( box, small, mkxf( sx * 0.76f, sy * 0.755f, 1.0f, 0.0f ) );
			polygons( small, box, mkxf( sx * 0.755f, sy * 0.76f, -1.0f, 0.0f ) );
			polygons( rbox, box, mkxf( sx * 1.0f, sy * 1.0f, 1.0f, 0.0f ) );
			polygons( box, box, mkxf( sx * 1.02f, sy * 1.02f, 1.0f, 0.0f ) ); // vertex-vertex beyond
		}
		// diamond on box
		b2Rot q45 = b2MakeRot( 0.25f * pi );
		polygons( box, box, mkxf( 0.0f, 0.5f + 0.70710678f + 0.001f, q45.c, q45.s ) );
		polygons( box, box, mkxf( 0.0f, 0.5f + 0.70710678f - 0.01f, q45.c, q45.s ) );
		polygons( box, box, mkxf( 0.5f + 0.70710678f + 0.001f, 0.5f + 0.001f, q45.c, q45.s ) );
		// 3..8 vertex regular polygons against each other
		for ( int n = 3; n <= 8; ++n )
		{
			b2Vec2 pts[8];
			for ( int i = 0; i < n; ++i )
			{
				b2Rot q = b2MakeRot( 2.0f * pi * i / n );
				pts[i] = (b2Vec2){ 0.5f * q.c, 0.5f * q.s };
			}
			b2Hull hull = b2ComputeHull( pts, n );
			b2Polygon p = b2MakePolygon( &hull, 0.0f );
			polygons( p, box, mkxf( 0.95f, 0.0f, 1.0f, 0.0f ) );
			polygons( box, p, mkxf( 0.0f, 0.97f, 0.0f, 1.0f ) );
			polygons( p, p, mkxf( 0.9f, 0.1f, -1.0f, 0.0f ) );
		}
	}
	for ( int i = 0; i < 600; ++i )
	{
		b2Polygon a = rpolygon( 0.5f ), b = rpolygon( 0.5f );
		polygons( a, b, rxf( 1.5f ) );
	}

	// Corner to corner: a vertex of B placed just outside a vertex of A, which reaches
	// every vertex-vertex case of b2CollidePolygons. Mostly the one-point results are kept.
	for ( int i = 0, kept = 0; kept < 400; ++i )
	{
		b2Polygon a = rpolygon( 0.5f ), b = rpolygon( 0.5f );
		int ia = grand() % a.count, ib = grand() % b.count;
		b2Vec2 na = b2Normalize( b2Add( a.normals[ia], a.normals[ia > 0 ? ia - 1 : a.count - 1] ) );
		b2Vec2 dir = b2RotateVector( b2MakeRot( gfrand( -0.7f, 0.7f ) ), na );
		float gap = a.radius + b.radius + gfrand( 0.0f, 0.025f );
		b2Transform xf;
		xf.q = rrot();
		xf.p = b2Sub( b2MulAdd( a.vertices[ia], gap, dir ), b2RotateVector( xf.q, b.vertices[ib] ) );
		b2LocalManifold m = b2CollidePolygons( &a, &b, xf );
		if ( m.pointCount == 1 || i % 4 == 0 )
		{
			polygons( a, b, xf );
			kept += 1;
		}
	}

	// -------------------------------------------------------- segment/polygon
	{
		b2Segment s = { { -1.0f, 0.0f }, { 1.0f, 0.0f } };
		b2Polygon box = b2MakeBox( 0.5f, 0.5f );
		segmentPolygon( s, box, mkxf( 0.0f, 0.5f, 1.0f, 0.0f ) );
		segmentPolygon( s, box, mkxf( 0.0f, -0.49f, 1.0f, 0.0f ) );
		segmentPolygon( s, box, mkxf( 1.5f, 0.5f, 1.0f, 0.0f ) );
		segmentPolygon( s, box, mkxf( 1.501f, 0.501f, 1.0f, 0.0f ) );
		segmentPolygon( s, box, mkxf( 0.0f, 0.0f, 1.0f, 0.0f ) );
	}
	for ( int i = 0; i < 400; ++i )
	{
		b2Capsule c = rcapsule( 0.5f );
		b2Segment a = { c.center1, c.center2 };
		b2Polygon b = rpolygon( 0.5f );
		segmentPolygon( a, b, rxf( 1.5f ) );
	}

	return 0;
}
