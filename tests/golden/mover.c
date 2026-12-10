// Golden data for src/mover.lisp: b2SolvePlanes and b2ClipVector.
//
//   (:solve (tx ty) (PLANE ...) (dx dy iterations) (push ...))
//   (:clip (vx vy) (PLANE ...) (x y))
//
// PLANE is (nx ny offset push-limit push clip-velocity). For :solve the push
// printed in PLANE is the input (overwritten by the solver); the result pushes
// follow. Each :solve is followed by a :clip of a random vector against the
// solved planes.
#include "golden.h"

#include "box2d/collision.h"
#include "box2d/math_functions.h"

#include <float.h>

#define MAX_PLANES 8

static void print_planes( const b2CollisionPlane* planes, int count )
{
	printf( " (" );
	for ( int i = 0; i < count; ++i )
	{
		const b2CollisionPlane* p = planes + i;
		printf( "(" );
		gf( p->plane.normal.x );
		gf( p->plane.normal.y );
		gf( p->plane.offset );
		gf( p->pushLimit );
		gf( p->push );
		gb( p->clipVelocity );
		printf( ")" );
	}
	printf( ")" );
}

static void run( b2Vec2 target, b2CollisionPlane* planes, int count )
{
	printf( "(:solve (" );
	gf( target.x );
	gf( target.y );
	printf( ")" );
	print_planes( planes, count );
	b2PlaneSolverResult r = b2SolvePlanes( target, planes, count );
	printf( " (" );
	gf( r.delta.x );
	gf( r.delta.y );
	gi( r.iterationCount );
	printf( ") (" );
	for ( int i = 0; i < count; ++i )
	{
		gf( planes[i].push );
	}
	printf( "))\n" );

	b2Vec2 v = { gfrand( -3.0f, 3.0f ), gfrand( -3.0f, 3.0f ) };
	if ( count > 0 && ( grand() & 3 ) == 0 )
	{
		planes[grand() % count].clipVelocity = false;
	}
	printf( "(:clip (" );
	gf( v.x );
	gf( v.y );
	printf( ")" );
	print_planes( planes, count );
	b2Vec2 c = b2ClipVector( v, planes, count );
	printf( " (" );
	gf( c.x );
	gf( c.y );
	printf( "))\n" );
}

static b2CollisionPlane plane( float nx, float ny, float offset, float limit )
{
	return (b2CollisionPlane){ { { nx, ny }, offset }, limit, 0.0f, true };
}

int main( void )
{
	b2CollisionPlane p[MAX_PLANES];

	// box2d's test_mover.c cases
	run( (b2Vec2){ 0.5f, -0.25f }, p, 0 );
	p[0] = plane( 0.0f, 1.0f, 0.0f, FLT_MAX );
	run( (b2Vec2){ 0.0f, -1.0f }, p, 1 );
	p[0] = plane( 0.0f, 1.0f, 0.0f, 0.1f );
	run( (b2Vec2){ 0.0f, -1.0f }, p, 1 );
	p[0] = plane( 0.0f, 1.0f, 0.0f, FLT_MAX );
	p[1] = plane( 1.0f, 0.0f, 0.0f, FLT_MAX );
	run( (b2Vec2){ -1.0f, -1.0f }, p, 2 );
	p[0] = plane( 0.0f, 1.0f, 0.0f, FLT_MAX );
	p[1] = plane( 0.8f, 0.6f, 0.0f, FLT_MAX );
	run( (b2Vec2){ -1.0f, -1.0f }, p, 2 );

	// parallel planes (same normal, different offsets)
	p[0] = plane( 0.0f, 1.0f, 0.0f, FLT_MAX );
	p[1] = plane( 0.0f, 1.0f, 0.5f, FLT_MAX );
	p[2] = plane( 0.0f, 1.0f, -0.25f, 2.0f );
	run( (b2Vec2){ 0.3f, -2.0f }, p, 3 );

	// opposing planes: a squeeze that cannot be satisfied (hits the iteration cap)
	p[0] = plane( 0.0f, 1.0f, 0.5f, FLT_MAX );
	p[1] = plane( 0.0f, -1.0f, 0.5f, FLT_MAX );
	run( (b2Vec2){ 0.0f, 0.0f }, p, 2 );
	p[0] = plane( 1.0f, 0.0f, 0.1f, 1.0f );
	p[1] = plane( -1.0f, 0.0f, 0.1f, 1.0f );
	run( (b2Vec2){ 0.25f, 0.0f }, p, 2 );
	// opposing but compatible
	p[0] = plane( 0.0f, 1.0f, -0.5f, FLT_MAX );
	p[1] = plane( 0.0f, -1.0f, -0.5f, FLT_MAX );
	run( (b2Vec2){ 0.1f, 0.2f }, p, 2 );

	// zero planes: zero normal, zero push limit
	p[0] = plane( 0.0f, 0.0f, 0.0f, FLT_MAX );
	run( (b2Vec2){ 1.0f, 1.0f }, p, 1 );
	p[0] = plane( 0.0f, 0.0f, 1.0f, FLT_MAX );
	run( (b2Vec2){ 1.0f, 1.0f }, p, 1 );
	p[0] = plane( 0.0f, 1.0f, 0.0f, 0.0f );
	p[1] = plane( 0.0f, 0.0f, 0.0f, 0.0f );
	run( (b2Vec2){ 0.0f, -1.0f }, p, 2 );
	// already separated
	p[0] = plane( 0.0f, 1.0f, -1.0f, FLT_MAX );
	run( (b2Vec2){ 0.5f, 0.5f }, p, 1 );

	// random
	for ( int k = 0; k < 300; ++k )
	{
		int count = (int)( grand() % ( MAX_PLANES + 1 ) );
		for ( int i = 0; i < count; ++i )
		{
			b2Vec2 n = b2Normalize( (b2Vec2){ gfrand( -1.0f, 1.0f ), gfrand( -1.0f, 1.0f ) } );
			float limit = ( grand() & 1 ) ? FLT_MAX : gfrand( 0.0f, 1.0f );
			p[i] = plane( n.x, n.y, gfrand( -0.5f, 0.5f ), limit );
			p[i].push = gfrand( -1.0f, 1.0f );
			p[i].clipVelocity = ( grand() & 7 ) != 0;
		}
		b2Vec2 target = { gfrand( -2.0f, 2.0f ), gfrand( -2.0f, 2.0f ) };
		run( target, p, count );
	}

	return 0;
}
