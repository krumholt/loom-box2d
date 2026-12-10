// Golden data for src/geometry.lisp: everything of geometry.c and aabb.c that
// does not need distance.c (see geometry-distance.c for the rest).
//
// A polygon prints as 36 numbers: count radius centroid.x centroid.y, then all
// 8 vertices and all 8 normals. A cast output prints as
// (hit fraction normal.x normal.y point.x point.y iterations); a ray input as
// (origin.x origin.y translation.x translation.y maxFraction).

#include "shape.h"
#include "aabb.h"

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

static void phull( const b2Hull* h )
{
	printf( " (" );
	gi( h->count );
	for ( int i = 0; i < B2_MAX_POLYGON_VERTICES; ++i )
		pv( h->points[i] );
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

static void pmass( b2MassData m )
{
	printf( " (" );
	gf( m.mass );
	pv( m.center );
	gf( m.rotationalInertia );
	printf( ")" );
}

static void paabb( b2AABB a )
{
	printf( " (" );
	pv( a.lowerBound );
	pv( a.upperBound );
	printf( ")" );
}

static void pwxf( b2WorldTransform t )
{
	printf( " (" );
	gd( t.p.x );
	gd( t.p.y );
	gf( t.q.c );
	gf( t.q.s );
	printf( ")" );
}

static b2Vec2 rv( float r )
{
	return (b2Vec2){ gfrand( -r, r ), gfrand( -r, r ) };
}

static b2Rot rrot( void )
{
	return b2MakeRot( gfrand( -4.0f, 4.0f ) );
}

static b2Hull rhull( float scale )
{
	for ( ;; )
	{
		b2Vec2 ps[8];
		int n = 3 + (int)( grand() % 6 );
		for ( int i = 0; i < n; ++i )
			ps[i] = rv( scale );
		b2Hull h = b2ComputeHull( ps, n );
		if ( h.count >= 3 )
			return h;
	}
}

static float rmaxf( void )
{
	switch ( grand() % 5 )
	{
		case 0:
			return 1.0f;
		case 1:
			return 0.0f;
		case 2:
			return 2.5f;
		default:
			return gfrand( 0.0f, 1.0f );
	}
}

// a ray from somewhere around CENTER, aimed near TARGET or random or of zero length
static b2RayCastInput rray( b2Vec2 center, b2Vec2 target, float spread )
{
	b2RayCastInput r;
	r.origin = b2Add( center, rv( spread ) );
	switch ( grand() % 6 )
	{
		case 0:
			r.translation = rv( 2.0f * spread );
			break;
		case 1:
			r.translation = (b2Vec2){ 0.0f, 0.0f };
			break;
		case 2:
			r.origin = target;
			r.translation = rv( spread );
			break;
		default:
			r.translation = b2MulSV( gfrand( 0.3f, 2.5f ), b2Sub( b2Add( target, rv( 0.2f ) ), r.origin ) );
			break;
	}
	r.maxFraction = rmaxf();
	return r;
}

static void polygonCases( void )
{
	for ( int k = 0; k < 60; ++k )
	{
		b2Hull h = rhull( k < 30 ? 3.0f : 0.05f );
		float radius = ( k % 3 == 0 ) ? 0.0f : gfrand( 0.0f, 0.5f );
		b2Polygon p = b2MakePolygon( &h, radius );
		printf( "(:make-polygon" );
		phull( &h );
		gf( radius );
		ppoly( &p );
		printf( ")\n" );

		b2Vec2 pos = rv( 10.0f );
		b2Rot q = rrot();
		p = b2MakeOffsetPolygon( &h, pos, q );
		printf( "(:make-offset-polygon" );
		phull( &h );
		pv( pos );
		gf( q.c );
		gf( q.s );
		ppoly( &p );
		printf( ")\n" );

		p = b2MakeOffsetRoundedPolygon( &h, pos, q, radius );
		printf( "(:make-offset-rounded-polygon" );
		phull( &h );
		pv( pos );
		gf( q.c );
		gf( q.s );
		gf( radius );
		ppoly( &p );
		printf( ")\n" );
	}

	// bad hulls give a square
	for ( int n = 0; n < 3; ++n )
	{
		b2Hull h = { 0 };
		h.count = n;
		b2Polygon p = b2MakePolygon( &h, 0.25f );
		printf( "(:make-polygon" );
		phull( &h );
		gf( 0.25f );
		ppoly( &p );
		printf( ")\n" );
		p = b2MakeOffsetRoundedPolygon( &h, (b2Vec2){ 1.0f, 2.0f }, b2MakeRot( 0.5f ), 0.25f );
		printf( "(:make-offset-rounded-polygon" );
		phull( &h );
		pv( (b2Vec2){ 1.0f, 2.0f } );
		gf( b2MakeRot( 0.5f ).c );
		gf( b2MakeRot( 0.5f ).s );
		gf( 0.25f );
		ppoly( &p );
		printf( ")\n" );
	}

	for ( int k = 0; k < 30; ++k )
	{
		float hw = gfrand( 0.01f, 5.0f ), hh = gfrand( 0.01f, 5.0f ), r = gfrand( 0.0f, 1.0f );
		b2Vec2 c = rv( 20.0f );
		b2Rot q = ( k % 5 == 0 ) ? b2Rot_identity : rrot();
		b2Polygon p = b2MakeBox( hw, hh );
		printf( "(:make-box" );
		gf( hw );
		gf( hh );
		ppoly( &p );
		printf( ")\n" );
		p = b2MakeSquare( hw );
		printf( "(:make-square" );
		gf( hw );
		ppoly( &p );
		printf( ")\n" );
		p = b2MakeRoundedBox( hw, hh, r );
		printf( "(:make-rounded-box" );
		gf( hw );
		gf( hh );
		gf( r );
		ppoly( &p );
		printf( ")\n" );
		p = b2MakeOffsetBox( hw, hh, c, q );
		printf( "(:make-offset-box" );
		gf( hw );
		gf( hh );
		pv( c );
		gf( q.c );
		gf( q.s );
		ppoly( &p );
		printf( ")\n" );
		p = b2MakeOffsetRoundedBox( hw, hh, c, q, r );
		printf( "(:make-offset-rounded-box" );
		gf( hw );
		gf( hh );
		pv( c );
		gf( q.c );
		gf( q.s );
		gf( r );
		ppoly( &p );
		printf( ")\n" );
	}

	for ( int k = 0; k < 40; ++k )
	{
		b2Hull h = rhull( 2.0f );
		b2Polygon p = b2MakePolygon( &h, k % 2 ? 0.0f : 0.1f );
		b2Transform t = { rv( 50.0f ), rrot() };
		b2Polygon tp = b2TransformPolygon( t, &p );
		printf( "(:transform-polygon" );
		ppoly( &p );
		pv( t.p );
		gf( t.q.c );
		gf( t.q.s );
		ppoly( &tp );
		printf( ")\n" );
	}
}

static void massCases( void )
{
	for ( int k = 0; k < 40; ++k )
	{
		b2Circle c = { rv( 10.0f ), k % 8 == 0 ? 0.0f : gfrand( 0.0f, 3.0f ) };
		float density = gfrand( 0.0f, 5.0f );
		printf( "(:circle-mass" );
		pv( c.center );
		gf( c.radius );
		gf( density );
		pmass( b2ComputeCircleMass( &c, density ) );
		printf( ")\n" );
	}
	for ( int k = 0; k < 40; ++k )
	{
		b2Vec2 c1 = rv( 10.0f );
		b2Vec2 c2 = ( k % 8 == 0 ) ? c1 : b2Add( c1, rv( 3.0f ) );
		b2Capsule c = { c1, c2, k % 7 == 0 ? 0.0f : gfrand( 0.0f, 2.0f ) };
		float density = gfrand( 0.0f, 5.0f );
		printf( "(:capsule-mass" );
		pv( c.center1 );
		pv( c.center2 );
		gf( c.radius );
		gf( density );
		pmass( b2ComputeCapsuleMass( &c, density ) );
		printf( ")\n" );
	}
	for ( int k = 0; k < 80; ++k )
	{
		b2Polygon p;
		if ( k < 10 )
		{
			// count 1 and 2 go to the circle and capsule formulas
			p = (b2Polygon){ 0 };
			p.count = 1 + k % 2;
			p.vertices[0] = rv( 5.0f );
			p.vertices[1] = rv( 5.0f );
			p.radius = k < 6 ? gfrand( 0.0f, 1.0f ) : 0.0f;
		}
		else if ( k < 20 )
		{
			p = b2MakeOffsetRoundedBox( gfrand( 0.1f, 3.0f ), gfrand( 0.1f, 3.0f ), rv( 5.0f ), rrot(),
										k % 2 ? 0.0f : gfrand( 0.0f, 1.0f ) );
		}
		else
		{
			b2Hull h = rhull( k < 50 ? 4.0f : 0.1f );
			p = b2MakePolygon( &h, k % 3 == 0 ? 0.0f : gfrand( 0.0f, 0.6f ) );
		}
		float density = gfrand( 0.1f, 5.0f );
		printf( "(:polygon-mass" );
		ppoly( &p );
		gf( density );
		pmass( b2ComputePolygonMass( &p, density ) );
		printf( ")\n" );
	}
}

static b2WorldTransform rwxf( int k )
{
	b2WorldTransform t;
	double far = ( k % 4 == 0 ) ? 1.0e7 : ( k % 4 == 1 ? 1.0e3 : 1.0 );
	t.p.x = far * (double)gfrand( -1.0f, 1.0f ) + (double)gfrand( -1.0f, 1.0f ) * 0.1;
	t.p.y = far * (double)gfrand( -1.0f, 1.0f ) + (double)gfrand( -1.0f, 1.0f ) * 0.1;
	t.q = ( k % 5 == 0 ) ? b2Rot_identity : rrot();
	return t;
}

static void boundsCases( void )
{
	for ( int k = 0; k < 60; ++k )
	{
		b2WorldTransform t = rwxf( k );
		float extra = ( k % 3 == 0 ) ? 0.0f : gfrand( 0.0f, 0.2f );
		b2Shape shape = { 0 };

		b2Circle circle = { rv( 3.0f ), k % 6 == 0 ? 0.0f : gfrand( 0.0f, 2.0f ) };
		shape.type = b2_circleShape;
		shape.circle = circle;
		printf( "(:circle-bounds" );
		pv( circle.center );
		gf( circle.radius );
		pwxf( t );
		gf( extra );
		paabb( b2ComputeCircleBounds( &circle, t ) );
		paabb( b2ComputeFatShapeAABB( &shape, t, extra ) );
		printf( ")\n" );

		b2Capsule capsule = { rv( 3.0f ), rv( 3.0f ), k % 6 == 0 ? 0.0f : gfrand( 0.0f, 2.0f ) };
		shape.type = b2_capsuleShape;
		shape.capsule = capsule;
		printf( "(:capsule-bounds" );
		pv( capsule.center1 );
		pv( capsule.center2 );
		gf( capsule.radius );
		pwxf( t );
		gf( extra );
		paabb( b2ComputeCapsuleBounds( &capsule, t ) );
		paabb( b2ComputeFatShapeAABB( &shape, t, extra ) );
		printf( ")\n" );

		b2Segment segment = { rv( 3.0f ), rv( 3.0f ) };
		shape.type = b2_segmentShape;
		shape.segment = segment;
		printf( "(:segment-bounds" );
		pv( segment.point1 );
		pv( segment.point2 );
		pwxf( t );
		gf( extra );
		paabb( b2ComputeSegmentBounds( &segment, t ) );
		paabb( b2ComputeFatShapeAABB( &shape, t, extra ) );
		printf( ")\n" );

		b2Polygon polygon;
		if ( k % 10 == 0 )
		{
			polygon = (b2Polygon){ 0 };
			polygon.count = 1 + k % 20 / 10;
			polygon.vertices[0] = rv( 3.0f );
			polygon.vertices[1] = rv( 3.0f );
			polygon.radius = gfrand( 0.0f, 1.0f );
		}
		else
		{
			b2Hull h = rhull( 3.0f );
			polygon = b2MakePolygon( &h, k % 2 ? 0.0f : gfrand( 0.0f, 1.0f ) );
		}
		shape.type = b2_polygonShape;
		shape.polygon = polygon;
		printf( "(:polygon-bounds" );
		ppoly( &polygon );
		pwxf( t );
		gf( extra );
		paabb( b2ComputePolygonBounds( &polygon, t ) );
		paabb( b2ComputeFatShapeAABB( &shape, t, extra ) );
		printf( ")\n" );
	}
}

static void pointCases( void )
{
	for ( int k = 0; k < 60; ++k )
	{
		b2Circle c = { rv( 2.0f ), k % 10 == 0 ? 0.0f : gfrand( 0.0f, 2.0f ) };
		b2Vec2 p = ( k % 10 == 0 ) ? c.center : b2Add( c.center, rv( 2.5f ) );
		if ( k % 7 == 0 )
		{
			c = (b2Circle){ { 0.0f, 0.0f }, 1.0f };
			p = (b2Vec2){ 1.0f, 0.0f };
		}
		printf( "(:point-in-circle" );
		pv( c.center );
		gf( c.radius );
		pv( p );
		gb( b2PointInCircle( &c, p ) );
		printf( ")\n" );
	}
	for ( int k = 0; k < 80; ++k )
	{
		b2Vec2 c1 = rv( 2.0f );
		b2Capsule c = { c1, k % 8 == 0 ? c1 : b2Add( c1, rv( 2.0f ) ), k % 9 == 0 ? 0.0f : gfrand( 0.0f, 1.5f ) };
		b2Vec2 p = b2Add( b2Lerp( c.center1, c.center2, gfrand( -0.5f, 1.5f ) ), rv( 2.0f ) );
		if ( k % 11 == 0 )
		{
			c = (b2Capsule){ { 0.0f, 0.0f }, { 2.0f, 0.0f }, 1.0f };
			p = (b2Vec2){ 1.0f, 1.0f };
		}
		printf( "(:point-in-capsule" );
		pv( c.center1 );
		pv( c.center2 );
		gf( c.radius );
		pv( p );
		gb( b2PointInCapsule( &c, p ) );
		printf( ")\n" );
	}
}

static void rayCases( void )
{
	for ( int k = 0; k < 200; ++k )
	{
		b2Circle c = { rv( 3.0f ), k % 10 == 0 ? 0.0f : gfrand( 0.05f, 2.0f ) };
		b2RayCastInput r = rray( c.center, b2Add( c.center, rv( c.radius ) ), 5.0f );
		if ( k % 13 == 0 )
		{
			// start inside
			r.origin = b2Add( c.center, b2MulSV( 0.5f, rv( c.radius ) ) );
		}
		printf( "(:cast-ray-circle" );
		pv( c.center );
		gf( c.radius );
		pray( r );
		pout( b2CastRayCircle( &c, &r ) );
		printf( ")\n" );
	}

	for ( int k = 0; k < 300; ++k )
	{
		b2Vec2 c1 = rv( 3.0f );
		b2Vec2 c2;
		switch ( k % 10 )
		{
			case 0:
				c2 = c1;
				break;
			case 1:
				c2 = b2Add( c1, (b2Vec2){ 1.0e-8f, 0.0f } );
				break;
			default:
				c2 = b2Add( c1, rv( 3.0f ) );
		}
		b2Capsule c = { c1, c2, k % 9 == 0 ? 0.0f : gfrand( 0.05f, 1.5f ) };
		b2Vec2 axis = b2Sub( c2, c1 );
		b2RayCastInput r = rray( b2Lerp( c1, c2, 0.5f ), b2Lerp( c1, c2, gfrand( -0.3f, 1.3f ) ), 5.0f );
		switch ( k % 7 )
		{
			case 0:
				// parallel to the axis, from beside, behind or ahead of the segment
				r.origin = b2Add( b2Lerp( c1, c2, gfrand( -2.0f, 3.0f ) ), b2MulSV( gfrand( 0.0f, 2.0f ) * c.radius, b2Normalize( b2LeftPerp( axis ) ) ) );
				r.translation = b2MulSV( gfrand( -3.0f, 3.0f ), axis );
				break;
			case 1:
				// starting inside the infinite capsule
				r.origin = b2Add( b2Lerp( c1, c2, gfrand( -1.0f, 2.0f ) ), b2MulSV( gfrand( -0.9f, 0.9f ) * c.radius, b2Normalize( b2LeftPerp( axis ) ) ) );
				break;
			default:
				break;
		}
		printf( "(:cast-ray-capsule" );
		pv( c.center1 );
		pv( c.center2 );
		gf( c.radius );
		pray( r );
		pout( b2CastRayCapsule( &c, &r ) );
		printf( ")\n" );
	}

	for ( int k = 0; k < 200; ++k )
	{
		b2Vec2 p1 = rv( 3.0f );
		b2Segment s = { p1, k % 10 == 0 ? p1 : b2Add( p1, rv( 3.0f ) ) };
		b2RayCastInput r = rray( b2Lerp( s.point1, s.point2, 0.5f ), b2Lerp( s.point1, s.point2, gfrand( -0.3f, 1.3f ) ), 5.0f );
		if ( k % 9 == 0 )
		{
			// parallel
			r.translation = b2MulSV( gfrand( -2.0f, 2.0f ), b2Sub( s.point2, s.point1 ) );
		}
		if ( k % 17 == 0 )
		{
			// axis aligned segment and ray
			s = (b2Segment){ { 0.0f, 1.0f }, { 0.0f, -1.0f } };
			r = (b2RayCastInput){ { -4.0f, gfrand( -2.0f, 2.0f ) }, { 8.0f, 0.0f }, rmaxf() };
		}
		bool oneSided = k % 2;
		printf( "(:cast-ray-segment" );
		pv( s.point1 );
		pv( s.point2 );
		gb( oneSided );
		pray( r );
		pout( b2CastRaySegment( &s, &r, oneSided ) );
		printf( ")\n" );
	}

	for ( int k = 0; k < 250; ++k )
	{
		b2Polygon p;
		if ( k % 5 == 0 )
		{
			p = b2MakeBox( gfrand( 0.1f, 2.0f ), gfrand( 0.1f, 2.0f ) );
		}
		else if ( k % 5 == 1 )
		{
			p = b2MakeOffsetBox( gfrand( 0.1f, 2.0f ), gfrand( 0.1f, 2.0f ), rv( 50.0f ), rrot() );
		}
		else
		{
			b2Hull h = rhull( 3.0f );
			p = b2MakePolygon( &h, 0.0f );
		}
		b2RayCastInput r = rray( p.centroid, b2Add( p.centroid, rv( 1.0f ) ), 5.0f );
		if ( k % 5 == 0 && k % 2 == 0 )
		{
			// axis aligned rays against an axis aligned box: zero denominators
			if ( k % 4 == 0 )
				r.translation = (b2Vec2){ gfrand( -8.0f, 8.0f ), 0.0f };
			else
				r.translation = (b2Vec2){ 0.0f, gfrand( -8.0f, 8.0f ) };
		}
		if ( k % 11 == 0 )
		{
			r.origin = p.centroid;
		}
		printf( "(:cast-ray-polygon" );
		ppoly( &p );
		pray( r );
		pout( b2CastRayPolygon( &p, &r ) );
		printf( ")\n" );
	}

	for ( int k = 0; k < 250; ++k )
	{
		b2Vec2 lo = rv( 3.0f );
		b2AABB a = { lo, b2Add( lo, (b2Vec2){ gfrand( 0.0f, 3.0f ), gfrand( 0.0f, 3.0f ) } ) };
		b2Vec2 c = b2AABB_Center( a );
		b2Vec2 p1 = b2Add( c, rv( 5.0f ) );
		b2Vec2 p2 = b2Add( c, rv( 5.0f ) );
		switch ( k % 8 )
		{
			case 0:
				p2.y = p1.y;
				break;
			case 1:
				p2.x = p1.x;
				break;
			case 2:
				p2 = p1;
				break;
			case 3:
				p1 = c;
				break;
			case 4:
				p2 = b2Add( p1, b2MulSV( gfrand( 0.5f, 3.0f ), b2Sub( c, p1 ) ) );
				break;
			case 5:
				p2.y = p1.y + 1.0e-8f;
				break;
			default:
				break;
		}
		printf( "(:aabb-ray-cast" );
		paabb( a );
		pv( p1 );
		pv( p2 );
		pout( b2AABB_RayCast( a, p1, p2 ) );
		printf( ")\n" );
	}
	{
		// the cases of test_collision.c
		b2AABB a = { { -1.0f, -1.0f }, { 1.0f, 1.0f } };
		b2Vec2 segs[][2] = { { { -3, 0 }, { 3, 0 } }, { { 3, 0 }, { -3, 0 } }, { { 0, -3 }, { 0, 3 } }, { { 0, 3 }, { 0, -3 } },
							 { { -3, 2 }, { 3, 2 } },  { { 2, -3 }, { 2, 3 } },  { { 0, 0 }, { 2, 0 } },	{ { -2, -2 }, { 2, 2 } },
							 { { -2, 1.5f }, { 2, 1.5f } }, { { -2, 1 }, { 2, 1 } }, { { -3, 0 }, { -2.5f, 0 } }, { { 0, 0 }, { 0, 0 } },
							 { { -2, 0 }, { -1, 0 } },
							 // x enters after y; y misses after x hits
							 { { -3, -0.5f }, { 3, 0.5f } }, { { -3, 2 }, { 3, 2.5f } }, { { -3, 0.9f }, { 3, -2 } } };
		for ( int i = 0; i < (int)( sizeof segs / sizeof segs[0] ); ++i )
		{
			printf( "(:aabb-ray-cast" );
			paabb( a );
			pv( segs[i][0] );
			pv( segs[i][1] );
			pout( b2AABB_RayCast( a, segs[i][0], segs[i][1] ) );
			printf( ")\n" );
		}
	}
}

static void validRayCases( void )
{
	float specials[] = { 0.0f, -0.0f, 1.0f, -1.0f, NAN, INFINITY, -INFINITY, 1.0e8f, 9.9e7f, 3.0e38f };
	int n = sizeof specials / sizeof specials[0];
	for ( int k = 0; k < 80; ++k )
	{
		b2RayCastInput r = { rv( 5.0f ), rv( 5.0f ), gfrand( 0.0f, 2.0f ) };
		int which = (int)( grand() % 6 );
		float v = specials[grand() % n];
		switch ( which )
		{
			case 0:
				r.origin.x = v;
				break;
			case 1:
				r.origin.y = v;
				break;
			case 2:
				r.translation.x = v;
				break;
			case 3:
				r.translation.y = v;
				break;
			case 4:
				r.maxFraction = v;
				break;
			default:
				break;
		}
		printf( "(:valid-ray" );
		pray( r );
		gb( b2IsValidRay( &r ) );
		printf( ")\n" );
	}
}

int main( void )
{
	polygonCases();
	massCases();
	boundsCases();
	pointCases();
	rayCases();
	validRayCases();
	return 0;
}
