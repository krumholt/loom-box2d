// Golden data for src/hull.lisp: b2ComputeHull and b2ValidateHull.
//
//   (:compute-hull count (x0 y0 ...) (hull-count hx0 hy0 ... hx7 hy7) valid)
//   (:validate-hull (count x0 y0 ... x7 y7) valid)

#include "box2d/collision.h"
#include "box2d/math_functions.h"

#include "golden.h"

static void pvecs( const b2Vec2* p, int n )
{
	printf( " (" );
	for ( int i = 0; i < n; ++i )
	{
		gf( p[i].x );
		gf( p[i].y );
	}
	printf( ")" );
}

static void phull( const b2Hull* h )
{
	printf( " (" );
	gi( h->count );
	for ( int i = 0; i < B2_MAX_POLYGON_VERTICES; ++i )
	{
		gf( h->points[i].x );
		gf( h->points[i].y );
	}
	printf( ")" );
}

static void hullCase( const b2Vec2* points, int count )
{
	b2Hull hull = b2ComputeHull( points, count );
	printf( "(:compute-hull" );
	gi( count );
	pvecs( points, count );
	phull( &hull );
	gb( b2ValidateHull( &hull ) );
	printf( ")\n" );
}

static void validateCase( const b2Hull* hull )
{
	printf( "(:validate-hull" );
	phull( hull );
	gb( b2ValidateHull( hull ) );
	printf( ")\n" );
}

int main( void )
{
	b2Vec2 ps[12];

	// random clouds at several scales, every count including the rejected ones
	float scales[] = { 5.0f, 0.5f, 0.02f, 0.004f };
	for ( int s = 0; s < 4; ++s )
	{
		for ( int count = 0; count <= 9; ++count )
		{
			for ( int k = 0; k < 25; ++k )
			{
				for ( int i = 0; i < count; ++i )
				{
					ps[i] = (b2Vec2){ gfrand( -scales[s], scales[s] ), gfrand( -scales[s], scales[s] ) };
				}
				hullCase( ps, count );
			}
		}
	}

	// points on a small integer grid: exact duplicates and exact collinear points
	for ( int k = 0; k < 120; ++k )
	{
		int count = 3 + (int)( grand() % 6 );
		for ( int i = 0; i < count; ++i )
		{
			ps[i] = (b2Vec2){ (float)( grand() % 3 ), (float)( grand() % 3 ) };
		}
		hullCase( ps, count );
	}

	// collinear points with noise below, near and above the slop
	float noise[] = { 0.0f, 0.001f, 0.004f, 0.006f, 0.009f, 0.011f, 0.05f };
	for ( int m = 0; m < 7; ++m )
	{
		for ( int k = 0; k < 10; ++k )
		{
			int count = 3 + (int)( grand() % 6 );
			b2Vec2 a = { gfrand( -2.0f, 2.0f ), gfrand( -2.0f, 2.0f ) };
			b2Vec2 d = { gfrand( -1.0f, 1.0f ), gfrand( -1.0f, 1.0f ) };
			for ( int i = 0; i < count; ++i )
			{
				float t = gfrand( -2.0f, 2.0f );
				ps[i] = (b2Vec2){ a.x + t * d.x + gfrand( -noise[m], noise[m] ), a.y + t * d.y + gfrand( -noise[m], noise[m] ) };
			}
			hullCase( ps, count );
		}
	}

	// near-duplicates around the welding tolerance (0.0025)
	for ( int k = 0; k < 40; ++k )
	{
		int count = 3 + (int)( grand() % 6 );
		for ( int i = 0; i < count; ++i )
		{
			if ( i > 0 && grand() % 2 == 0 )
			{
				b2Vec2 q = ps[grand() % i];
				ps[i] = (b2Vec2){ q.x + gfrand( -0.003f, 0.003f ), q.y + gfrand( -0.003f, 0.003f ) };
			}
			else
			{
				ps[i] = (b2Vec2){ gfrand( -1.0f, 1.0f ), gfrand( -1.0f, 1.0f ) };
			}
		}
		hullCase( ps, count );
	}

	// regular polygons, boxes with edge midpoints, all orientations
	for ( int n = 3; n <= 8; ++n )
	{
		for ( int k = 0; k < 4; ++k )
		{
			float r = gfrand( 0.1f, 3.0f );
			float a0 = gfrand( -3.0f, 3.0f );
			for ( int i = 0; i < n; ++i )
			{
				b2CosSin cs = b2ComputeCosSin( a0 + 2.0f * B2_PI * i / n );
				ps[i] = (b2Vec2){ r * cs.cosine, r * cs.sine };
			}
			hullCase( ps, n );
		}
	}
	{
		b2Vec2 box[8] = { { -1, -1 }, { 0, -1 }, { 1, -1 }, { 1, 0 }, { 1, 1 }, { 0, 1 }, { -1, 1 }, { -1, 0 } };
		hullCase( box, 8 );
		b2Vec2 box2[8] = { { 0, 0 }, { 1, 1 }, { 1, -1 }, { -1, 1 }, { -1, -1 }, { 0.5f, 0 }, { 0, 0.5f }, { 1, 0.003f } };
		hullCase( box2, 8 );
		b2Vec2 tri[3] = { { 0, 0 }, { 1, 0 }, { 0, 1 } };
		hullCase( tri, 3 );
		b2Vec2 cw[3] = { { 0, 0 }, { 0, 1 }, { 1, 0 } };
		hullCase( cw, 3 );
		b2Vec2 thin[4] = { { 0, 0 }, { 1, 0 }, { 0.5f, 0.0099f }, { 0.5f, 0.0101f } };
		hullCase( thin, 4 );
		b2Vec2 same[5] = { { 2, 3 }, { 2, 3 }, { 2, 3 }, { 2, 3 }, { 2, 3 } };
		hullCase( same, 5 );
	}

	// validation of hand-made hulls: CCW (valid), CW, collinear, non-convex, bad counts
	for ( int k = 0; k < 60; ++k )
	{
		b2Hull h = { 0 };
		int n = 3 + (int)( grand() % 6 );
		float r = gfrand( 0.01f, 2.0f );
		float a0 = gfrand( -3.0f, 3.0f );
		for ( int i = 0; i < n; ++i )
		{
			b2CosSin cs = b2ComputeCosSin( a0 + 2.0f * B2_PI * i / n );
			h.points[i] = (b2Vec2){ r * cs.cosine + gfrand( -0.01f, 0.01f ), r * cs.sine + gfrand( -0.01f, 0.01f ) };
		}
		h.count = n;
		int mode = k % 6;
		if ( mode == 1 )
		{
			// reverse to clockwise
			for ( int i = 0; i < n / 2; ++i )
			{
				b2Vec2 t = h.points[i];
				h.points[i] = h.points[n - 1 - i];
				h.points[n - 1 - i] = t;
			}
		}
		else if ( mode == 2 && n < 8 )
		{
			// insert a point near an edge midpoint
			b2Vec2 m = b2Lerp( h.points[0], h.points[1], 0.5f );
			for ( int i = n; i > 1; --i )
			{
				h.points[i] = h.points[i - 1];
			}
			h.points[1] = (b2Vec2){ m.x + gfrand( -0.006f, 0.006f ), m.y + gfrand( -0.006f, 0.006f ) };
			h.count = n + 1;
		}
		else if ( mode == 3 )
		{
			// pull a point inwards: non-convex
			h.points[0] = b2MulSV( 0.1f, h.points[0] );
		}
		else if ( mode == 4 )
		{
			h.count = (int)( grand() % 3 );
		}
		validateCase( &h );
	}

	return 0;
}
