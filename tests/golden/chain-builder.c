// Golden data for src/chain-builder.lisp: b2ComputeChains.
//
//   (:chains NAME TOLERANCE (((x y) ...) ...) STATUS (((x y) ...) ...))
//
// The polygons (vertices only: that is all b2ComputeChains reads), then the
// status (0 success, 1 corner touch, 2 overlap) and the chains in result order.
#include "golden.h"

#include "box2d/collision.h"
#include "box2d/constants.h"
#include "box2d/math_functions.h"

#include <float.h>
#include <string.h>

#define MAX_POLYS 256

static b2Polygon g_polys[MAX_POLYS];
static int g_count;

static void add( b2Polygon p )
{
	if ( g_count < MAX_POLYS )
	{
		g_polys[g_count++] = p;
	}
}

static void run( const char* name, float tolerance )
{
	printf( "(:chains \"%s\"", name );
	gf( tolerance );
	printf( " (" );
	for ( int i = 0; i < g_count; ++i )
	{
		printf( "(" );
		for ( int j = 0; j < g_polys[i].count; ++j )
		{
			printf( "(" );
			gf( g_polys[i].vertices[j].x );
			gf( g_polys[i].vertices[j].y );
			printf( ")" );
		}
		printf( ")" );
	}
	printf( ")" );
	b2ChainResult result = b2ComputeChains( g_count > 0 ? g_polys : NULL, g_count, tolerance );
	gi( result.status );
	printf( " (" );
	for ( int i = 0; i < result.chainCount; ++i )
	{
		printf( "(" );
		for ( int j = 0; j < result.chains[i].count; ++j )
		{
			printf( "(" );
			gf( result.chains[i].points[j].x );
			gf( result.chains[i].points[j].y );
			printf( ")" );
		}
		printf( ")" );
	}
	printf( "))\n" );
	b2FreeChains( &result );
	g_count = 0;
}

static b2Polygon box( float hx, float hy, float x, float y )
{
	return b2MakeOffsetBox( hx, hy, (b2Vec2){ x, y }, b2Rot_identity );
}

static b2Polygon triangle( b2Vec2 a, b2Vec2 b, b2Vec2 c )
{
	b2Vec2 pts[3] = { a, b, c };
	b2Hull hull = b2ComputeHull( pts, 3 );
	return b2MakePolygon( &hull, 0.0f );
}

int main( void )
{
	float slop = B2_LINEAR_SLOP;

	// --- box2d test_chain.c ComputeChainsTest
	for ( int i = 0; i < 3; ++i )
	{
		float noise = 0.0001f * (float)( i - 1 );
		add( b2MakeOffsetBox( 0.5f, 0.5f, (b2Vec2){ 1.0f * i + noise, noise }, b2Rot_identity ) );
	}
	run( "row-noise", slop );

	add( box( 1.0f, 0.5f, 1.0f, 0.5f ) );
	add( box( 0.5f, 0.5f, 0.5f, 1.5f ) );
	add( box( 0.5f, 0.5f, 1.5f, 1.5f ) );
	run( "t-junction", slop );

	add( box( 0.5f, 0.5f, 0.5f, 0.5f ) );
	add( box( 0.5f, 0.5f, 1.5f, 1.5f ) );
	run( "corner-touch", slop );

	for ( int i = 0; i < 3; ++i )
		for ( int j = 0; j < 3; ++j )
			if ( i != 1 || j != 1 )
				add( box( 0.5f, 0.5f, 1.0f * i, 1.0f * j ) );
	run( "ring", slop );

	add( box( 0.5f, 0.5f, 0.0f, 0.0f ) );
	add( box( 0.5f, 0.5f, 1.05f, 0.0f ) );
	run( "gap-small-tolerance", slop );
	add( box( 0.5f, 0.5f, 0.0f, 0.0f ) );
	add( box( 0.5f, 0.5f, 1.05f, 0.0f ) );
	run( "gap-large-tolerance", 0.1f );

	add( b2MakeBox( 0.5f, 0.5f ) );
	add( b2MakeBox( 0.5f, 0.5f ) );
	run( "duplicate", slop );

	run( "empty", slop );

	// --- single shapes
	add( box( 1.0f, 2.0f, -3.0f, 4.0f ) );
	run( "single-box", slop );
	add( b2MakeOffsetBox( 0.7f, 0.3f, (b2Vec2){ 2.0f, -1.0f }, b2MakeRot( 0.7f ) ) );
	run( "single-rotated", slop );
	{
		b2Vec2 pts[8];
		for ( int i = 0; i < 8; ++i )
		{
			pts[i] = (b2Vec2){ 2.0f * cosf( i * 0.785398f ), 2.0f * sinf( i * 0.785398f ) };
		}
		b2Hull hull = b2ComputeHull( pts, 8 );
		add( b2MakePolygon( &hull, 0.0f ) );
		run( "octagon", slop );
	}

	// --- nested: a ring with an island in its hole, and a ring around that
	for ( int i = 0; i < 5; ++i )
		for ( int j = 0; j < 5; ++j )
			if ( i == 0 || j == 0 || i == 4 || j == 4 || ( i == 2 && j == 2 ) )
				add( box( 0.5f, 0.5f, 1.0f * i, 1.0f * j ) );
	run( "nested", slop );

	// --- weld tolerance edge cases: gaps around the tolerance
	{
		float tols[] = { 0.0f, 0.001f, slop, 0.01f, 0.05f, 0.25f, -1.0f };
		float gaps[] = { 0.0f, 0.004f, 0.0049f, 0.005f, 0.0051f, 0.0099f, 0.01f, 0.0101f, 0.02f, 0.06f, 0.2f };
		for ( int t = 0; t < (int)( sizeof tols / sizeof tols[0] ); ++t )
		{
			for ( int g = 0; g < (int)( sizeof gaps / sizeof gaps[0] ); ++g )
			{
				add( box( 0.5f, 0.5f, 0.0f, 0.0f ) );
				add( box( 0.5f, 0.5f, 1.0f + gaps[g], 0.0f ) );
				add( box( 0.5f, 0.5f, 0.0f, 1.0f + 0.5f * gaps[g] ) );
				run( "weld-gap", tols[t] );
			}
		}
	}

	// --- T-junctions of different sizes, splits sorted along an edge
	add( box( 3.0f, 0.5f, 0.0f, 0.0f ) );
	add( box( 0.25f, 0.5f, -2.75f, 1.0f ) );
	add( box( 1.0f, 0.5f, -1.5f, 1.0f ) );
	add( box( 0.5f, 0.25f, 0.0f, 0.75f ) );
	add( box( 1.25f, 0.5f, 1.75f, 1.0f ) );
	add( box( 3.0f, 0.5f, 0.0f, -1.0f ) );
	add( box( 0.5f, 0.5f, 0.5f, -2.0f ) );
	run( "t-junctions", slop );

	// --- negative and far coordinates (negative cell keys)
	for ( int i = 0; i < 4; ++i )
		add( box( 0.5f, 0.5f, -1000.0f + i, -500.0f ) );
	add( box( 0.5f, 0.5f, -1000.0f, -499.0f ) );
	run( "far-negative", slop );
	for ( int i = 0; i < 4; ++i )
		add( box( 0.5f, 0.5f, 12345.0f + i, 678.0f + ( i & 1 ) ) );
	run( "far-staircase", 0.01f );

	// --- triangulated grids with random diagonals and random holes
	for ( int k = 0; k < 40; ++k )
	{
		int n = 2 + (int)( grand() % 5 );
		int m = 2 + (int)( grand() % 5 );
		float s = gfrand( 0.2f, 2.0f );
		b2Vec2 base = { gfrand( -50.0f, 50.0f ), gfrand( -50.0f, 50.0f ) };
		float noise = ( k & 1 ) ? 0.3f * slop : 0.0f;
		for ( int i = 0; i < n; ++i )
		{
			for ( int j = 0; j < m; ++j )
			{
				if ( ( grand() % 5 ) == 0 )
				{
					continue;
				}
				b2Vec2 p00 = { base.x + s * i + gfrand( -noise, noise ), base.y + s * j + gfrand( -noise, noise ) };
				b2Vec2 p10 = { base.x + s * ( i + 1 ), base.y + s * j };
				b2Vec2 p01 = { base.x + s * i, base.y + s * ( j + 1 ) };
				b2Vec2 p11 = { base.x + s * ( i + 1 ), base.y + s * ( j + 1 ) };
				if ( ( grand() % 3 ) == 0 )
				{
					add( b2MakeOffsetBox( 0.5f * s, 0.5f * s, (b2Vec2){ base.x + s * ( i + 0.5f ), base.y + s * ( j + 0.5f ) },
										  b2Rot_identity ) );
				}
				else if ( grand() & 1 )
				{
					add( triangle( p00, p10, p11 ) );
					add( triangle( p00, p11, p01 ) );
				}
				else
				{
					add( triangle( p00, p10, p01 ) );
					add( triangle( p10, p11, p01 ) );
				}
			}
		}
		run( "random-grid", ( k % 3 ) == 0 ? 0.02f : slop );
	}

	// --- random overlapping convex polygons
	for ( int k = 0; k < 40; ++k )
	{
		int count = 1 + (int)( grand() % 6 );
		for ( int i = 0; i < count; ++i )
		{
			b2Vec2 pts[8];
			int pc = 3 + (int)( grand() % 6 );
			b2Vec2 c = { gfrand( -3.0f, 3.0f ), gfrand( -3.0f, 3.0f ) };
			for ( int j = 0; j < pc; ++j )
			{
				pts[j] = (b2Vec2){ c.x + gfrand( -1.5f, 1.5f ), c.y + gfrand( -1.5f, 1.5f ) };
			}
			b2Hull hull = b2ComputeHull( pts, pc );
			if ( hull.count >= 3 )
			{
				add( b2MakePolygon( &hull, 0.0f ) );
			}
		}
		run( "random-overlap", gfrand( 0.0f, 0.1f ) );
	}

	// --- hexagon tiling
	for ( int k = 0; k < 4; ++k )
	{
		float r = 0.5f + k * 0.3f;
		b2Rot q = b2MakeRot( 0.3f * k );
		for ( int i = 0; i < 4; ++i )
		{
			for ( int j = 0; j < 3; ++j )
			{
				if ( k > 1 && ( grand() % 4 ) == 0 )
				{
					continue;
				}
				b2Vec2 pts[6];
				float cx = 1.5f * r * i;
				float cy = sqrtf( 3.0f ) * r * ( j + 0.5f * ( i & 1 ) );
				for ( int v = 0; v < 6; ++v )
				{
					b2Vec2 p = { cx + r * cosf( v * 1.04719755f ), cy + r * sinf( v * 1.04719755f ) };
					pts[v] = b2RotateVector( q, p );
				}
				b2Hull hull = b2ComputeHull( pts, 6 );
				add( b2MakePolygon( &hull, 0.0f ) );
			}
		}
		run( "hexagons", k == 3 ? 0.001f : 0.01f );
	}

	return 0;
}
