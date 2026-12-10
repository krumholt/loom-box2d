// Golden data for the parts of src/geometry.lisp that call into distance.c:
// b2PointInPolygon, b2CastRayPolygon on rounded polygons, b2CastShape* and
// b2CollideMoverAnd*. Formats as in geometry.c; a shape cast input prints as
// (count radius points[16] translation.x translation.y maxFraction canEncroach),
// a plane result as (normal.x normal.y offset point.x point.y hit).

#include "shape.h"

#include "box2d/collision.h"
#include "box2d/math_functions.h"

#include "golden.h"

static void pv( b2Vec2 v )
{
	gf( v.x );
	gf( v.y );
}

static void ppoly( const b2Polygon* p )
{
	printf( " (" );
	gi( p->count );
	gf( p->radius );
	pv( p->centroid );
	for ( int i = 0; i < B2_MAX_POLYGON_VERTICES; ++i )
		pv( p->vertices[i] );
	for ( int i = 0; i < B2_MAX_POLYGON_VERTICES; ++i )
		pv( p->normals[i] );
	printf( ")" );
}

static void pray( b2RayCastInput r )
{
	printf( " (" );
	pv( r.origin );
	pv( r.translation );
	gf( r.maxFraction );
	printf( ")" );
}

static void pout( b2CastOutput o )
{
	printf( " (" );
	gb( o.hit );
	gf( o.fraction );
	pv( o.normal );
	pv( o.point );
	gi( o.iterations );
	printf( ")" );
}

static void pinput( const b2ShapeCastInput* in )
{
	printf( " (" );
	gi( in->proxy.count );
	gf( in->proxy.radius );
	for ( int i = 0; i < B2_MAX_POLYGON_VERTICES; ++i )
		pv( in->proxy.points[i] );
	pv( in->translation );
	gf( in->maxFraction );
	gb( in->canEncroach );
	printf( ")" );
}

static void pcapsule( b2Capsule c )
{
	printf( " (" );
	pv( c.center1 );
	pv( c.center2 );
	gf( c.radius );
	printf( ")" );
}

static void pplane( b2PlaneResult r )
{
	printf( " (" );
	pv( r.plane.normal );
	gf( r.plane.offset );
	pv( r.point );
	gb( r.hit );
	printf( ")" );
}

static b2Vec2 rv( float r )
{
	return (b2Vec2){ gfrand( -r, r ), gfrand( -r, r ) };
}

static b2Polygon rpolygon( float radius )
{
	for ( ;; )
	{
		b2Vec2 ps[8];
		int n = 3 + (int)( grand() % 6 );
		for ( int i = 0; i < n; ++i )
			ps[i] = rv( 2.0f );
		b2Hull h = b2ComputeHull( ps, n );
		if ( h.count >= 3 )
			return b2MakePolygon( &h, radius );
	}
}

static b2ShapeCastInput rinput( b2Vec2 target )
{
	b2ShapeCastInput in = { 0 };
	b2Vec2 ps[8];
	int n = 1 + (int)( grand() % 8 );
	b2Vec2 base = b2Add( target, rv( 5.0f ) );
	for ( int i = 0; i < n; ++i )
		ps[i] = b2Add( base, rv( 0.5f ) );
	in.proxy = b2MakeProxy( ps, n, grand() % 3 == 0 ? 0.0f : gfrand( 0.0f, 0.5f ) );
	in.translation = ( grand() % 4 == 0 ) ? rv( 6.0f ) : b2MulSV( gfrand( 0.5f, 2.0f ), b2Sub( target, base ) );
	in.maxFraction = ( grand() % 3 == 0 ) ? 1.0f : gfrand( 0.0f, 1.5f );
	in.canEncroach = grand() % 2;
	return in;
}

int main( void )
{
	for ( int k = 0; k < 60; ++k )
	{
		b2Polygon p = rpolygon( k % 3 == 0 ? 0.0f : gfrand( 0.0f, 0.5f ) );
		b2Vec2 q = ( k % 10 == 0 ) ? p.vertices[0] : b2Add( p.centroid, rv( 2.5f ) );
		printf( "(:point-in-polygon" );
		ppoly( &p );
		pv( q );
		gb( b2PointInPolygon( &p, q ) );
		printf( ")\n" );
	}

	for ( int k = 0; k < 80; ++k )
	{
		b2Polygon p = rpolygon( gfrand( 0.01f, 0.5f ) );
		b2RayCastInput r;
		r.origin = ( k % 9 == 0 ) ? p.centroid : b2Add( p.centroid, rv( 5.0f ) );
		r.translation = ( k % 5 == 0 ) ? rv( 8.0f ) : b2MulSV( gfrand( 0.5f, 2.0f ), b2Sub( b2Add( p.centroid, rv( 1.0f ) ), r.origin ) );
		r.maxFraction = ( k % 4 == 0 ) ? 1.0f : gfrand( 0.0f, 1.5f );
		printf( "(:cast-ray-polygon" );
		ppoly( &p );
		pray( r );
		pout( b2CastRayPolygon( &p, &r ) );
		printf( ")\n" );
	}

	for ( int k = 0; k < 60; ++k )
	{
		b2Circle c = { rv( 2.0f ), k % 5 == 0 ? 0.0f : gfrand( 0.0f, 1.0f ) };
		b2ShapeCastInput in = rinput( c.center );
		printf( "(:cast-shape-circle (" );
		pv( c.center );
		gf( c.radius );
		printf( ")" );
		pinput( &in );
		pout( b2CastShapeCircle( &c, &in ) );
		printf( ")\n" );

		b2Vec2 c1 = rv( 2.0f );
		b2Capsule cap = { c1, k % 7 == 0 ? c1 : b2Add( c1, rv( 2.0f ) ), k % 5 == 1 ? 0.0f : gfrand( 0.0f, 1.0f ) };
		in = rinput( b2Lerp( cap.center1, cap.center2, 0.5f ) );
		printf( "(:cast-shape-capsule" );
		pcapsule( cap );
		pinput( &in );
		pout( b2CastShapeCapsule( &cap, &in ) );
		printf( ")\n" );

		b2Segment s = { rv( 2.0f ), rv( 2.0f ) };
		in = rinput( b2Lerp( s.point1, s.point2, 0.5f ) );
		printf( "(:cast-shape-segment (" );
		pv( s.point1 );
		pv( s.point2 );
		printf( ")" );
		pinput( &in );
		pout( b2CastShapeSegment( &s, &in ) );
		printf( ")\n" );

		b2Polygon p = rpolygon( k % 2 ? 0.0f : gfrand( 0.0f, 0.5f ) );
		in = rinput( p.centroid );
		printf( "(:cast-shape-polygon" );
		ppoly( &p );
		pinput( &in );
		pout( b2CastShapePolygon( &p, &in ) );
		printf( ")\n" );
	}

	for ( int k = 0; k < 60; ++k )
	{
		b2Vec2 m1 = rv( 1.0f );
		b2Capsule mover = { m1, b2Add( m1, (b2Vec2){ gfrand( -0.2f, 0.2f ), gfrand( 0.5f, 1.5f ) } ), gfrand( 0.1f, 0.5f ) };
		b2Vec2 at = b2Add( m1, rv( 1.5f ) );

		b2Circle c = { at, gfrand( 0.0f, 1.0f ) };
		printf( "(:collide-mover-and-circle" );
		pcapsule( mover );
		printf( " (" );
		pv( c.center );
		gf( c.radius );
		printf( ")" );
		pplane( b2CollideMoverAndCircle( &mover, &c ) );
		printf( ")\n" );

		b2Capsule cap = { at, b2Add( at, rv( 1.0f ) ), gfrand( 0.0f, 0.5f ) };
		printf( "(:collide-mover-and-capsule" );
		pcapsule( mover );
		pcapsule( cap );
		pplane( b2CollideMoverAndCapsule( &mover, &cap ) );
		printf( ")\n" );

		b2Polygon p = rpolygon( k % 2 ? 0.0f : gfrand( 0.0f, 0.3f ) );
		printf( "(:collide-mover-and-polygon" );
		pcapsule( mover );
		ppoly( &p );
		pplane( b2CollideMoverAndPolygon( &mover, &p ) );
		printf( ")\n" );

		b2Segment s = { at, b2Add( at, rv( 2.0f ) ) };
		printf( "(:collide-mover-and-segment" );
		pcapsule( mover );
		printf( " (" );
		pv( s.point1 );
		pv( s.point2 );
		printf( ")" );
		pplane( b2CollideMoverAndSegment( &mover, &s ) );
		printf( ")\n" );
	}

	return 0;
}
