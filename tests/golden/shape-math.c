// Golden data for the float math of src/shape.lisp that needs no world:
// b2ComputeShapeMargin, b2GetShapeCentroid, b2GetShapePerimeter,
// b2GetShapeProjectedPerimeter, b2ComputeShapeMass, b2ComputeShapeExtent,
// b2ComputeShapeAABB, b2ComputeFatShapeAABB, b2MakeShapeDistanceProxy,
// b2RayCastShape, b2ShapeCastShape, b2CollideMover, b2FixGhostVertices and the
// buoyancy helpers b2ComputeSubmerged{Circle,Capsule,RoundedPolygon}.
//
// The reference shape.c is included (not copied) so that its static functions
// can be called; its definitions then take the place of the archive's shape.o.
//
// A shape prints as (type density localCentroid.x localCentroid.y geometry...):
//   circle   cx cy radius
//   capsule  c1x c1y c2x c2y radius
//   polygon  count radius centroid.x centroid.y vertices[16] normals[16]
//   segment  p1x p1y p2x p2y
//   chain    g1x g1y p1x p1y p2x p2y g2x g2y chainId
// A cast output prints as (hit fraction normal.x normal.y point.x point.y iterations).

#include "shape.c"

#include "golden.h"

static void pv( b2Vec2 v )
{
	gf( v.x );
	gf( v.y );
}

static void ppoly( const b2Polygon* p )
{
	gi( p->count );
	gf( p->radius );
	pv( p->centroid );
	for ( int i = 0; i < B2_MAX_POLYGON_VERTICES; ++i )
		pv( p->vertices[i] );
	for ( int i = 0; i < B2_MAX_POLYGON_VERTICES; ++i )
		pv( p->normals[i] );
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
			ppoly( &s->polygon );
			break;
		case b2_segmentShape:
			pv( s->segment.point1 );
			pv( s->segment.point2 );
			break;
		case b2_chainSegmentShape:
			pv( s->chainSegment.ghost1 );
			pv( s->chainSegment.segment.point1 );
			pv( s->chainSegment.segment.point2 );
			pv( s->chainSegment.ghost2 );
			gi( s->chainSegment.chainId );
			break;
		default:
			break;
	}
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

static void paabb( b2AABB a )
{
	pv( a.lowerBound );
	pv( a.upperBound );
}

static void pmass( b2MassData m )
{
	gf( m.mass );
	pv( m.center );
	gf( m.rotationalInertia );
}

static b2Vec2 rv( float lo, float hi )
{
	b2Vec2 v;
	v.x = gfrand( lo, hi );
	v.y = gfrand( lo, hi );
	return v;
}

static b2Rot rrot( void )
{
	return b2MakeRot( gfrand( -3.14159f, 3.14159f ) );
}

static b2WorldTransform rwxf( int k )
{
	// near the origin, then far away (large world)
	static const double offsets[] = { 0.0, 1.0e3, -2.5e5, 1.0e7, -3.3e7 };
	double base = offsets[k % 5];
	b2WorldTransform xf;
	xf.p.x = base + (double)gfrand( -10.0f, 10.0f );
	xf.p.y = -base * 0.5 + (double)gfrand( -10.0f, 10.0f );
	xf.q = rrot();
	return xf;
}

static b2Transform rxf( void )
{
	b2Transform xf;
	xf.p = rv( -5.0f, 5.0f );
	xf.q = rrot();
	return xf;
}

static b2Shape make_shape( b2ShapeType type, int k )
{
	b2Shape s = { 0 };
	s.type = type;
	s.density = ( k % 7 == 3 ) ? 0.0f : gfrand( 0.1f, 5.0f );
	switch ( type )
	{
		case b2_circleShape:
			s.circle.center = rv( -3.0f, 3.0f );
			s.circle.radius = ( k % 5 == 0 ) ? 0.0f : gfrand( 0.05f, 2.0f );
			break;
		case b2_capsuleShape:
			s.capsule.center1 = rv( -3.0f, 3.0f );
			s.capsule.center2 = ( k % 6 == 0 ) ? s.capsule.center1 : rv( -3.0f, 3.0f );
			s.capsule.radius = ( k % 5 == 0 ) ? 0.0f : gfrand( 0.05f, 2.0f );
			break;
		case b2_polygonShape:
		{
			float radius = ( k % 3 == 0 ) ? gfrand( 0.05f, 0.5f ) : 0.0f;
			if ( k % 4 == 1 )
			{
				b2Vec2 c = rv( -2.0f, 2.0f );
				s.polygon = b2MakeOffsetRoundedBox( gfrand( 0.1f, 2.0f ), gfrand( 0.1f, 2.0f ), c, rrot(), radius );
			}
			else
			{
				for ( ;; )
				{
					b2Vec2 pts[B2_MAX_POLYGON_VERTICES];
					int n = 3 + (int)( grand() % 6 );
					b2Vec2 c = rv( -2.0f, 2.0f );
					for ( int i = 0; i < n; ++i )
						pts[i] = b2Add( c, rv( -2.0f, 2.0f ) );
					b2Hull hull = b2ComputeHull( pts, n );
					if ( hull.count >= 3 )
					{
						s.polygon = b2MakePolygon( &hull, radius );
						break;
					}
				}
			}
		}
		break;
		case b2_segmentShape:
			s.segment.point1 = rv( -3.0f, 3.0f );
			s.segment.point2 = ( k % 6 == 0 ) ? s.segment.point1 : rv( -3.0f, 3.0f );
			break;
		case b2_chainSegmentShape:
			s.chainSegment.segment.point1 = rv( -3.0f, 3.0f );
			s.chainSegment.segment.point2 = rv( -3.0f, 3.0f );
			s.chainSegment.ghost1 = ( k % 4 == 1 ) ? s.chainSegment.segment.point1 : rv( -4.0f, 4.0f );
			s.chainSegment.ghost2 = ( k % 4 == 2 ) ? s.chainSegment.segment.point2 : rv( -4.0f, 4.0f );
			s.chainSegment.chainId = ( k % 2 == 0 ) ? B2_NULL_INDEX : k;
			break;
		default:
			break;
	}
	s.localCentroid = b2GetShapeCentroid( &s );
	return s;
}

static b2Plane rplane( const b2Shape* s, int j )
{
	b2Plane plane;
	plane.normal = b2Normalize( rv( -1.0f, 1.0f ) );
	if ( b2LengthSquared( plane.normal ) == 0.0f )
		plane.normal = (b2Vec2){ 0.0f, 1.0f };
	b2Vec2 c = b2GetShapeCentroid( s );
	// offsets around the shape: far above, far below, and through it
	float spread[] = { -20.0f, 20.0f, 0.0f, 0.5f, -0.5f, 1.5f, -1.5f };
	plane.offset = b2Dot( plane.normal, c ) + spread[j % 7] + gfrand( -0.3f, 0.3f );
	return plane;
}

static void shape_cases( b2ShapeType type, int count )
{
	for ( int k = 0; k < count; ++k )
	{
		b2Shape s = make_shape( type, k );

		// properties
		printf( "(:props" );
		pshape( &s );
		pv( b2GetShapeCentroid( &s ) );
		gf( b2ComputeShapeMargin( &s ) );
		gf( b2GetShapePerimeter( &s ) );
		pmass( b2ComputeShapeMass( &s ) );
		printf( ")\n" );

		for ( int j = 0; j < 2; ++j )
		{
			b2Vec2 lc = j == 0 ? b2Vec2_zero : rv( -2.0f, 2.0f );
			b2ShapeExtent e = b2ComputeShapeExtent( &s, lc );
			printf( "(:extent" );
			pshape( &s );
			pv( lc );
			gf( e.minExtent );
			gf( e.maxExtent );
			printf( ")\n" );

			b2Vec2 line = b2Normalize( rv( -1.0f, 1.0f ) );
			printf( "(:projected" );
			pshape( &s );
			pv( line );
			gf( b2GetShapeProjectedPerimeter( &s, line ) );
			printf( ")\n" );
		}

		for ( int j = 0; j < 5; ++j )
		{
			b2WorldTransform xf = rwxf( j );
			float extra = ( j % 2 == 0 ) ? 0.02f : gfrand( 0.0f, 0.5f );
			printf( "(:aabb" );
			pshape( &s );
			gd( xf.p.x );
			gd( xf.p.y );
			gf( xf.q.c );
			gf( xf.q.s );
			gf( extra );
			paabb( b2ComputeShapeAABB( &s, xf ) );
			paabb( b2ComputeFatShapeAABB( &s, xf, extra ) );
			printf( ")\n" );
		}

		{
			b2ShapeProxy proxy = b2MakeShapeDistanceProxy( &s );
			printf( "(:proxy" );
			pshape( &s );
			gi( proxy.count );
			gf( proxy.radius );
			for ( int i = 0; i < proxy.count; ++i )
				pv( proxy.points[i] );
			printf( ")\n" );
		}

		for ( int j = 0; j < 4; ++j )
		{
			b2Transform xf = rxf();
			b2RayCastInput input;
			if ( j == 0 )
			{
				// from the shape's centroid outward: starts inside
				input.origin = b2TransformPoint( xf, b2GetShapeCentroid( &s ) );
				input.translation = rv( -4.0f, 4.0f );
			}
			else
			{
				input.origin = b2Add( xf.p, rv( -8.0f, 8.0f ) );
				// aim near the shape
				b2Vec2 target = b2Add( b2TransformPoint( xf, b2GetShapeCentroid( &s ) ), rv( -1.0f, 1.0f ) );
				input.translation = b2MulSV( gfrand( 0.5f, 2.0f ), b2Sub( target, input.origin ) );
			}
			input.maxFraction = j == 3 ? 0.5f : 1.0f;
			if ( b2LengthSquared( input.translation ) == 0.0f )
				input.translation = (b2Vec2){ 1.0f, 0.0f };
			b2CastOutput out = b2RayCastShape( &input, &s, xf );
			printf( "(:ray" );
			pshape( &s );
			pv( input.origin );
			pv( input.translation );
			gf( input.maxFraction );
			pv( xf.p );
			gf( xf.q.c );
			gf( xf.q.s );
			pout( out );
			printf( ")\n" );
		}

		for ( int j = 0; j < 4; ++j )
		{
			b2Transform xf = rxf();
			b2ShapeCastInput input = { 0 };
			input.proxy.count = j % 4;
			input.proxy.radius = j == 1 ? gfrand( 0.0f, 0.5f ) : 0.0f;
			b2Vec2 start = b2Add( xf.p, rv( -6.0f, 6.0f ) );
			for ( int i = 0; i < input.proxy.count; ++i )
				input.proxy.points[i] = b2Add( start, rv( -0.5f, 0.5f ) );
			b2Vec2 target = b2TransformPoint( xf, b2GetShapeCentroid( &s ) );
			input.translation = b2MulSV( gfrand( 0.5f, 2.0f ), b2Sub( target, start ) );
			input.maxFraction = 1.0f;
			input.canEncroach = j == 2;
			b2CastOutput out = b2ShapeCastShape( &input, &s, xf );
			printf( "(:shape-cast" );
			pshape( &s );
			gi( input.proxy.count );
			gf( input.proxy.radius );
			for ( int i = 0; i < B2_MAX_POLYGON_VERTICES; ++i )
				pv( input.proxy.points[i] );
			pv( input.translation );
			gf( input.maxFraction );
			gb( input.canEncroach );
			pv( xf.p );
			gf( xf.q.c );
			gf( xf.q.s );
			pout( out );
			printf( ")\n" );
		}

		for ( int j = 0; j < 4; ++j )
		{
			b2Transform xf = rxf();
			b2Capsule mover;
			b2Vec2 c = b2TransformPoint( xf, b2Add( b2GetShapeCentroid( &s ), rv( -2.5f, 2.5f ) ) );
			mover.center1 = b2Add( c, rv( -0.5f, 0.5f ) );
			mover.center2 = b2Add( c, rv( -0.5f, 0.5f ) );
			mover.radius = gfrand( 0.1f, 1.0f );
			b2PlaneResult r = b2CollideMover( &mover, &s, xf );
			printf( "(:mover" );
			pshape( &s );
			pv( mover.center1 );
			pv( mover.center2 );
			gf( mover.radius );
			pv( xf.p );
			gf( xf.q.c );
			gf( xf.q.s );
			pv( r.plane.normal );
			gf( r.plane.offset );
			pv( r.point );
			gb( r.hit );
			printf( ")\n" );
		}

		if ( type == b2_circleShape || type == b2_capsuleShape || type == b2_polygonShape )
		{
			for ( int j = 0; j < 7; ++j )
			{
				b2Plane plane = rplane( &s, j );
				b2MassData m;
				if ( type == b2_circleShape )
					m = b2ComputeSubmergedCircle( &s.circle, plane );
				else if ( type == b2_capsuleShape )
					m = b2ComputeSubmergedCapsule( &s.capsule, plane );
				else
					m = b2ComputeSubmergedRoundedPolygon( &s.polygon, plane );
				printf( "(:submerged" );
				pshape( &s );
				pv( plane.normal );
				gf( plane.offset );
				pmass( m );
				printf( ")\n" );
			}
		}

		if ( type == b2_chainSegmentShape )
		{
			b2ChainSegment cs = s.chainSegment;
			b2FixGhostVertices( &cs );
			printf( "(:fix-ghost" );
			pshape( &s );
			pv( cs.ghost1 );
			pv( cs.ghost2 );
			printf( ")\n" );
		}
	}
}

int main( void )
{
	shape_cases( b2_circleShape, 20 );
	shape_cases( b2_capsuleShape, 20 );
	shape_cases( b2_polygonShape, 30 );
	shape_cases( b2_segmentShape, 20 );
	shape_cases( b2_chainSegmentShape, 24 );

	// Near-degenerate ghosts: within the linear slop of the end points
	for ( int k = 0; k < 6; ++k )
	{
		b2ChainSegment cs = { 0 };
		cs.segment.point1 = rv( -3.0f, 3.0f );
		cs.segment.point2 = rv( -3.0f, 3.0f );
		cs.ghost1 = b2Add( cs.segment.point1, rv( -0.004f, 0.004f ) );
		cs.ghost2 = b2Add( cs.segment.point2, rv( -0.004f, 0.004f ) );
		cs.chainId = B2_NULL_INDEX;
		b2ChainSegment fixed = cs;
		b2FixGhostVertices( &fixed );
		printf( "(:fix-ghost (4 0.0 0.0 0.0" );
		pv( cs.ghost1 );
		pv( cs.segment.point1 );
		pv( cs.segment.point2 );
		pv( cs.ghost2 );
		gi( cs.chainId );
		printf( ")" );
		pv( fixed.ghost1 );
		pv( fixed.ghost2 );
		printf( ")\n" );
	}
	return 0;
}
