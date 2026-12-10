// Golden data for src/distance.lisp: b2GetSweepTransform, b2ComputeSegmentDistance,
// b2MakeOffsetProxy, b2ComputeShapeDistance, b2CastShape, b2ComputeTimeOfImpact.
// Every input is printed, so the Lisp side needs no generator.
//
// Records:
//   (:segment (p1x p1y q1x q1y p2x p2y q2x q2y) (c1x c1y c2x c2y f1 f2 dsq))
//   (:sweep SWEEP time (px py c s))
//   (:offset-proxy PROXY (px py c s) PROXY)
//   (:distance PROXY-A PROXY-B XF use-radii CACHE-IN
//              (pax pay pbx pby nx ny distance iterations simplex-count) CACHE-OUT)
//   (:cast PROXY-A PROXY-B XF (tx ty) max-fraction can-encroach
//          (nx ny px py fraction iterations hit))
//   (:toi PROXY-A PROXY-B SWEEP-A SWEEP-B max-fraction (state px py nx ny fraction))
// with PROXY = (count radius (x0 y0 ...)), XF = (px py c s),
// SWEEP = (lcx lcy c1x c1y c2x c2y q1c q1s q2c q2s), CACHE = (count a0 a1 a2 b0 b1 b2).
#include "golden.h"

#include "box2d/collision.h"
#include "box2d/constants.h"
#include "box2d/math_functions.h"

#include <string.h>

static void pv( b2Vec2 v ) { gf( v.x ); gf( v.y ); }

static void pproxy( const b2ShapeProxy* p )
{
	printf( " (" );
	gi( p->count );
	gf( p->radius );
	printf( " (" );
	for ( int i = 0; i < p->count; ++i ) pv( p->points[i] );
	printf( "))" );
}

static void pxf( b2Transform t )
{
	printf( " (" );
	gf( t.p.x ); gf( t.p.y ); gf( t.q.c ); gf( t.q.s );
	printf( ")" );
}

static void psweep( const b2Sweep* s )
{
	printf( " (" );
	pv( s->localCenter ); pv( s->c1 ); pv( s->c2 );
	gf( s->q1.c ); gf( s->q1.s ); gf( s->q2.c ); gf( s->q2.s );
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

static float radius( void ) { return ( grand() & 1 ) ? 0.0f : gfrand( 0.0f, 0.5f ); }

static b2Rot rrot( void ) { return b2MakeRot( gfrand( -3.14159f, 3.14159f ) ); }

// A proxy of one of several kinds, scaled by s.
static b2ShapeProxy rproxy( float s )
{
	b2Vec2 pts[B2_MAX_POLYGON_VERTICES];
	int kind = grand() % 8;
	int count;
	switch ( kind )
	{
		case 0: // point
			count = 1;
			pts[0] = (b2Vec2){ gfrand( -s, s ) * 0.2f, gfrand( -s, s ) * 0.2f };
			break;
		case 1: // segment
			count = 2;
			pts[0] = (b2Vec2){ gfrand( -s, s ), gfrand( -s, s ) };
			pts[1] = (b2Vec2){ gfrand( -s, s ), gfrand( -s, s ) };
			break;
		case 2: // box
		{
			float hx = gfrand( 0.05f, s ), hy = gfrand( 0.05f, s );
			count = 4;
			pts[0] = (b2Vec2){ -hx, -hy };
			pts[1] = (b2Vec2){ hx, -hy };
			pts[2] = (b2Vec2){ hx, hy };
			pts[3] = (b2Vec2){ -hx, hy };
			break;
		}
		case 3: // regular polygon
		case 4:
		{
			count = 3 + grand() % 6;
			float r = gfrand( 0.1f, s );
			for ( int i = 0; i < count; ++i )
			{
				b2Rot q = b2MakeRot( 2.0f * 3.14159265f * i / count );
				pts[i] = (b2Vec2){ r * q.c, r * q.s };
			}
			break;
		}
		case 5: // degenerate: repeated points / zero-length segment
		{
			count = 1 + grand() % 4;
			b2Vec2 p = { gfrand( -s, s ) * 0.3f, gfrand( -s, s ) * 0.3f };
			for ( int i = 0; i < count; ++i ) pts[i] = p;
			if ( count > 2 && ( grand() & 1 ) ) pts[count - 1] = (b2Vec2){ p.x + s, p.y };
			break;
		}
		case 6: // collinear
		{
			count = 2 + grand() % 4;
			b2Vec2 d = { gfrand( -1.0f, 1.0f ), gfrand( -1.0f, 1.0f ) };
			for ( int i = 0; i < count; ++i )
			{
				float t = gfrand( -s, s );
				pts[i] = (b2Vec2){ t * d.x, t * d.y };
			}
			break;
		}
		default: // random cloud
			count = 1 + grand() % 8;
			for ( int i = 0; i < count; ++i ) pts[i] = (b2Vec2){ gfrand( -s, s ), gfrand( -s, s ) };
			break;
	}
	return b2MakeProxy( pts, count, radius() );
}

static void segment( b2Vec2 p1, b2Vec2 q1, b2Vec2 p2, b2Vec2 q2 )
{
	b2SegmentDistanceResult r = b2ComputeSegmentDistance( p1, q1, p2, q2 );
	printf( "(:segment (" );
	pv( p1 ); pv( q1 ); pv( p2 ); pv( q2 );
	printf( ") (" );
	pv( r.closest1 ); pv( r.closest2 ); gf( r.fraction1 ); gf( r.fraction2 ); gf( r.distanceSquared );
	printf( "))\n" );
}

static b2Vec2 rv( float s ) { return (b2Vec2){ gfrand( -s, s ), gfrand( -s, s ) }; }

static void distance( const b2ShapeProxy* a, const b2ShapeProxy* b, b2Transform xf, bool useRadii, b2SimplexCache* cache )
{
	b2DistanceInput input = { 0 };
	input.proxyA = *a;
	input.proxyB = *b;
	input.transform = xf;
	input.useRadii = useRadii;
	printf( "(:distance" );
	pproxy( a ); pproxy( b ); pxf( xf ); gb( useRadii ); pcache( cache );
	b2DistanceOutput o = b2ComputeShapeDistance( &input, cache, NULL, 0 );
	printf( " (" );
	pv( o.pointA ); pv( o.pointB ); pv( o.normal ); gf( o.distance ); gi( o.iterations ); gi( o.simplexCount );
	printf( ")" );
	pcache( cache );
	printf( ")\n" );
}

static void cast( const b2ShapeProxy* a, const b2ShapeProxy* b, b2Transform xf, b2Vec2 translation, float maxFraction,
				  bool canEncroach )
{
	b2ShapeCastPairInput input = { 0 };
	input.proxyA = *a;
	input.proxyB = *b;
	input.transform = xf;
	input.translationB = translation;
	input.maxFraction = maxFraction;
	input.canEncroach = canEncroach;
	b2CastOutput o = b2CastShape( &input );
	printf( "(:cast" );
	pproxy( a ); pproxy( b ); pxf( xf );
	printf( " (" ); pv( translation ); printf( ")" );
	gf( maxFraction ); gb( canEncroach );
	printf( " (" );
	pv( o.normal ); pv( o.point ); gf( o.fraction ); gi( o.iterations ); gb( o.hit );
	printf( "))\n" );
}

static int toiStates[5];

static void toi( const b2ShapeProxy* a, const b2ShapeProxy* b, b2Sweep sa, b2Sweep sb, float maxFraction )
{
	b2TOIInput input;
	memset( &input, 0, sizeof input );
	input.proxyA = *a;
	input.proxyB = *b;
	input.sweepA = sa;
	input.sweepB = sb;
	input.maxFraction = maxFraction;
	b2TOIOutput o = b2ComputeTimeOfImpact( &input );
	toiStates[o.state] += 1;
	printf( "(:toi" );
	pproxy( a ); pproxy( b ); psweep( &sa ); psweep( &sb ); gf( maxFraction );
	printf( " (" );
	gi( o.state ); pv( o.point ); pv( o.normal ); gf( o.fraction );
	printf( "))\n" );
}

static b2ShapeProxy box( float hx, float hy, float r )
{
	b2Vec2 pts[4] = { { -hx, -hy }, { hx, -hy }, { hx, hy }, { -hx, hy } };
	return b2MakeProxy( pts, 4, r );
}

// Two thin boxes, A at the origin with fixed rotation QA, B moving along SB.
static void toiBoxes( float ha, float hha, float hb, float hhb, b2Rot qa, b2Sweep sb )
{
	b2ShapeProxy a = box( ha, hha, 0.0f );
	b2ShapeProxy b = box( hb, hhb, 0.0f );
	b2Sweep sa = { b2Vec2_zero, b2Vec2_zero, b2Vec2_zero, qa, qa };
	toi( &a, &b, sa, sb, 1.0f );
}

int main( void )
{
	// ------------------------------------------------------------ sweep transform
	for ( int i = 0; i < 100; ++i )
	{
		b2Sweep s = { rv( 1.0f ), rv( 10.0f ), rv( 10.0f ), rrot(), rrot() };
		float t = ( i % 10 == 0 ) ? (float)( i % 3 ) * 0.5f : gfrand( -0.2f, 1.2f );
		if ( i == 1 ) s.q2 = (b2Rot){ -s.q1.c, -s.q1.s }; // opposite rotations: zero magnitude at t = 0.5
		if ( i == 1 ) t = 0.5f;
		b2Transform xf = b2GetSweepTransform( &s, t );
		printf( "(:sweep" );
		psweep( &s );
		gf( t );
		pxf( xf );
		printf( ")\n" );
	}

	// ----------------------------------------------------------- segment distance
	segment( (b2Vec2){ -1.0f, -1.0f }, (b2Vec2){ -1.0f, 1.0f }, (b2Vec2){ 2.0f, 0.0f }, (b2Vec2){ 1.0f, 0.0f } );
	// parallel, overlapping and disjoint
	segment( (b2Vec2){ 0.0f, 0.0f }, (b2Vec2){ 2.0f, 0.0f }, (b2Vec2){ 1.0f, 1.0f }, (b2Vec2){ 3.0f, 1.0f } );
	segment( (b2Vec2){ 0.0f, 0.0f }, (b2Vec2){ 2.0f, 0.0f }, (b2Vec2){ 3.0f, 1.0f }, (b2Vec2){ 5.0f, 1.0f } );
	segment( (b2Vec2){ 0.0f, 0.0f }, (b2Vec2){ 2.0f, 0.0f }, (b2Vec2){ -3.0f, 1.0f }, (b2Vec2){ -1.0f, 1.0f } );
	segment( (b2Vec2){ 0.0f, 0.0f }, (b2Vec2){ 2.0f, 0.0f }, (b2Vec2){ 5.0f, 1.0f }, (b2Vec2){ 3.0f, 1.0f } );
	// collinear
	segment( (b2Vec2){ 0.0f, 0.0f }, (b2Vec2){ 2.0f, 0.0f }, (b2Vec2){ 3.0f, 0.0f }, (b2Vec2){ 4.0f, 0.0f } );
	// crossing
	segment( (b2Vec2){ -1.0f, 0.0f }, (b2Vec2){ 1.0f, 0.0f }, (b2Vec2){ 0.0f, -1.0f }, (b2Vec2){ 0.0f, 1.0f } );
	// zero length: one, the other, both
	segment( (b2Vec2){ 0.5f, 0.5f }, (b2Vec2){ 0.5f, 0.5f }, (b2Vec2){ 0.0f, 0.0f }, (b2Vec2){ 2.0f, 0.0f } );
	segment( (b2Vec2){ 0.0f, 0.0f }, (b2Vec2){ 2.0f, 0.0f }, (b2Vec2){ 3.0f, 0.5f }, (b2Vec2){ 3.0f, 0.5f } );
	segment( (b2Vec2){ -1.0f, 0.5f }, (b2Vec2){ -1.0f, 0.5f }, (b2Vec2){ 0.0f, 0.0f }, (b2Vec2){ 2.0f, 0.0f } );
	segment( (b2Vec2){ 1.0f, 2.0f }, (b2Vec2){ 1.0f, 2.0f }, (b2Vec2){ 3.0f, 4.0f }, (b2Vec2){ 3.0f, 4.0f } );
	segment( (b2Vec2){ 1.0f, 2.0f }, (b2Vec2){ 1.0f + 1e-8f, 2.0f }, (b2Vec2){ 3.0f, 4.0f }, (b2Vec2){ 3.0f, 4.0f + 1e-8f } );
	for ( int i = 0; i < 300; ++i )
	{
		b2Vec2 p1 = rv( 3.0f ), q1 = rv( 3.0f ), p2 = rv( 3.0f ), q2 = rv( 3.0f );
		int k = i % 6;
		if ( k == 1 )
		{
			// parallel
			b2Vec2 d = b2Sub( q1, p1 );
			float s = gfrand( -2.0f, 2.0f );
			q2 = b2MulAdd( p2, s, d );
		}
		else if ( k == 2 )
			q2 = p2;
		else if ( k == 3 )
			q1 = p1;
		else if ( k == 4 )
		{
			// nearly parallel
			q2 = b2Add( b2Add( p2, b2Sub( q1, p1 ) ), (b2Vec2){ 1e-6f, 0.0f } );
		}
		segment( p1, q1, p2, q2 );
	}

	// ----------------------------------------------------------- offset proxy
	for ( int i = 0; i < 20; ++i )
	{
		b2ShapeProxy p = rproxy( 1.0f );
		b2Transform xf = { rv( 5.0f ), rrot() };
		b2ShapeProxy q = b2MakeOffsetProxy( p.points, p.count, p.radius, xf.p, xf.q );
		printf( "(:offset-proxy" );
		pproxy( &p ); pxf( xf ); pproxy( &q );
		printf( ")\n" );
	}

	// ----------------------------------------------------------- shape distance
	{
		// box2d's ShapeDistanceTest
		b2Vec2 vbs[] = { { 2.0f, -1.0f }, { 2.0f, 1.0f } };
		b2ShapeProxy a = box( 1.0f, 1.0f, 0.0f );
		b2ShapeProxy b = b2MakeProxy( vbs, 2, 0.0f );
		b2SimplexCache cache = { 0 };
		distance( &a, &b, b2Transform_identity, false, &cache );
		distance( &a, &b, b2Transform_identity, false, &cache );
		// touching boxes, deep overlap, identical
		b2ShapeProxy c = box( 1.0f, 1.0f, 0.1f );
		b2SimplexCache c0 = { 0 };
		distance( &c, &c, (b2Transform){ { 2.0f, 0.0f }, b2Rot_identity }, true, &c0 );
		c0 = (b2SimplexCache){ 0 };
		distance( &c, &c, (b2Transform){ { 2.0f, 2.0f }, b2Rot_identity }, true, &c0 );
		c0 = (b2SimplexCache){ 0 };
		distance( &c, &c, (b2Transform){ { 0.1f, 0.2f }, b2Rot_identity }, true, &c0 );
		c0 = (b2SimplexCache){ 0 };
		distance( &c, &c, b2Transform_identity, true, &c0 );
		// box2d's ShapeDistanceShortEdgeTest
		float h = 0.0016f;
		b2ShapeProxy plank = box( 0.5f, h, 0.0f );
		b2Vec2 point = { 0.5f + B2_LINEAR_SLOP, 0.0f };
		b2ShapeProxy pt = b2MakeProxy( &point, 1, 0.0f );
		c0 = (b2SimplexCache){ 0 };
		distance( &plank, &pt, b2Transform_identity, false, &c0 );
	}
	for ( int i = 0; i < 400; ++i )
	{
		b2ShapeProxy a = rproxy( 1.0f );
		b2ShapeProxy b = rproxy( 1.0f );
		float range = ( i % 3 == 0 ) ? 1.0f : 3.0f;
		b2Transform xf = { rv( range ), rrot() };
		bool useRadii = grand() & 1;
		b2SimplexCache cache = { 0 };
		distance( &a, &b, xf, useRadii, &cache );
		// warm start with a nearby transform, twice
		for ( int k = 0; k < 2; ++k )
		{
			xf.p = b2Add( xf.p, rv( 0.05f ) );
			xf.q = b2IntegrateRotation( xf.q, gfrand( -0.05f, 0.05f ) );
			distance( &a, &b, xf, useRadii, &cache );
		}
		// a cache from an unrelated pose: the cached simplex lands in any region
		b2Transform far = { rv( range ), rrot() };
		distance( &a, &b, far, useRadii, &cache );
	}

	// ----------------------------------------------------------- shape cast
	{
		// box2d's ShapeCastTest
		b2Vec2 vbs[] = { { 2.0f, -1.0f }, { 2.0f, 1.0f } };
		b2ShapeProxy a = box( 1.0f, 1.0f, 0.0f );
		b2ShapeProxy b = b2MakeProxy( vbs, 2, 0.0f );
		cast( &a, &b, b2Transform_identity, (b2Vec2){ -2.0f, 0.0f }, 1.0f, false );
		// moving away, overlapped, encroaching
		cast( &a, &b, b2Transform_identity, (b2Vec2){ 2.0f, 0.0f }, 1.0f, false );
		cast( &a, &b, (b2Transform){ { -1.5f, 0.0f }, b2Rot_identity }, (b2Vec2){ -2.0f, 0.0f }, 1.0f, false );
		b2ShapeProxy r1 = box( 1.0f, 1.0f, 0.2f );
		b2ShapeProxy r2 = box( 0.5f, 0.5f, 0.2f );
		cast( &r1, &r2, (b2Transform){ { 1.5f + 0.4f - 0.01f, 0.0f }, b2Rot_identity }, (b2Vec2){ -1.0f, 0.0f }, 1.0f, true );
		cast( &r1, &r2, (b2Transform){ { 1.5f + 0.4f - 0.01f, 0.0f }, b2Rot_identity }, (b2Vec2){ -1.0f, 0.0f }, 1.0f, false );
		cast( &r1, &r2, (b2Transform){ { 1.5f + 0.4f - 0.2f, 0.0f }, b2Rot_identity }, (b2Vec2){ -1.0f, 0.0f }, 1.0f, true );
		// too short
		cast( &a, &b, (b2Transform){ { 3.0f, 0.0f }, b2Rot_identity }, (b2Vec2){ -2.0f, 0.0f }, 0.5f, false );
	}
	for ( int i = 0; i < 400; ++i )
	{
		b2ShapeProxy a = rproxy( 1.0f );
		b2ShapeProxy b = rproxy( 1.0f );
		b2Transform xf = { rv( 4.0f ), rrot() };
		b2Vec2 translation;
		if ( i % 4 == 0 )
			translation = rv( 5.0f );
		else
			translation = b2Add( b2MulSV( -gfrand( 0.5f, 2.0f ), xf.p ), rv( 1.0f ) );
		float maxFraction = ( i % 5 == 0 ) ? gfrand( 0.1f, 1.0f ) : 1.0f;
		cast( &a, &b, xf, translation, maxFraction, grand() & 1 );
	}

	// ----------------------------------------------------------- time of impact
	{
		// box2d's TimeOfImpactTest
		b2Vec2 vbs[] = { { 2.0f, -1.0f }, { 2.0f, 1.0f } };
		b2ShapeProxy a = box( 1.0f, 1.0f, 0.0f );
		b2ShapeProxy b = b2MakeProxy( vbs, 2, 0.0f );
		b2Sweep sa = { b2Vec2_zero, b2Vec2_zero, b2Vec2_zero, b2Rot_identity, b2Rot_identity };
		b2Sweep sb = { b2Vec2_zero, b2Vec2_zero, { -2.0f, 0.0f }, b2Rot_identity, b2Rot_identity };
		toi( &a, &b, sa, sb, 1.0f );
		// moving away, overlapped, already touching
		sb.c2 = (b2Vec2){ 2.0f, 0.0f };
		toi( &a, &b, sa, sb, 1.0f );
		sb.c1 = (b2Vec2){ -1.5f, 0.0f };
		toi( &a, &b, sa, sb, 1.0f );
		sb.c1 = (b2Vec2){ -1.0f + 0.001f, 0.0f };
		sb.c2 = (b2Vec2){ -1.0f + 0.001f, 0.0f };
		toi( &a, &b, sa, sb, 1.0f );

		// Rare paths, found by searching the generator below: the root finder
		// runs out of iterations and the push back loop exhausts (first two),
		// and the witness points start touching (last two).
		toiBoxes( 0x1.17cceap+4, 0x1.7b45c8p-9, 0x1.096fb4p+4, 0x1.f2000cp-7, (b2Rot){ 0x1.d7d19ap-1, -0x1.8da60ap-2 }, (b2Sweep){ { -0x1.51a8a8p-3, -0x1.93f8dp-4 }, { -0x1.5d9d7p+1, -0x1.a3feep+3 }, { -0x1.861554p+2, -0x1.23f4p+0 }, { -0x1.dfafbap-1, 0x1.6605b2p-2 }, { 0x1.dfa19ap-1, -0x1.66515p-2 } } );
		toiBoxes( 0x1.ed6864p+3, 0x1.345dccp-6, 0x1.3af92cp+4, 0x1.f82198p-9, (b2Rot){ 0x1.fff1dep-1, -0x1.e12e66p-7 }, (b2Sweep){ { -0x1.9c4ffp-3, -0x1.301e88p-3 }, { 0x1.c1174cp+3, -0x1.0421c8p+2 }, { -0x1.3a4114p+3, -0x1.a8d14ap+3 }, { 0x1.8a719ap-1, 0x1.466ebp-1 }, { -0x1.8ad36ep-1, -0x1.45f85ap-1 } } );
		toiBoxes( 0x1.39389ep+4, 0x1.17d312p-7, 0x1.2670cap+4, 0x1.46f04ap-6, (b2Rot){ -0x1.826ddcp-3, -0x1.f6cd9ep-1 }, (b2Sweep){ { 0x1.e48f8p-4, 0x1.2d61ep-4 }, { 0x1.2522cap+4, 0x1.f3878p-1 }, { -0x1.030fbep+4, -0x1.d07888p+1 }, { 0x1.7b1b9cp-2, 0x1.db9e6ep-1 }, { -0x1.d2264ep-1, 0x1.a78cb4p-2 } } );
		toiBoxes( 0x1.aa9d3p+3, 0x1.b668d6p-8, 0x1.7d0382p+3, 0x1.42b69p-9, (b2Rot){ 0x1.399cfp-1, -0x1.94b5fap-1 }, (b2Sweep){ { 0x1.e9f968p-2, -0x1.5fb6ep-2 }, { 0x1.7d402p+1, -0x1.89fe4ap+3 }, { 0x1.0bc23p+1, -0x1.19cb1p+2 }, { -0x1.efdb1ep-1, 0x1.fe3ad2p-3 }, { 0x1.00c012p-1, -0x1.baf892p-1 } } );
	}
	for ( int i = 0; i < 1000; ++i )
	{
		bool thin = ( i % 3 == 0 );
		b2ShapeProxy a = thin ? box( gfrand( 0.5f, 4.0f ), gfrand( 0.005f, 0.05f ), 0.0f ) : rproxy( 1.0f );
		b2ShapeProxy b = thin ? box( gfrand( 0.5f, 4.0f ), gfrand( 0.005f, 0.05f ), 0.0f ) : rproxy( 1.0f );
		float spin = ( i % 2 == 0 ) ? 12.0f : 0.5f;
		b2Rot qa = rrot(), qb = rrot();
		b2Sweep sa = { rv( 0.3f ), rv( 1.0f ), b2Vec2_zero, qa, b2IntegrateRotation( qa, gfrand( -spin, spin ) * 0.1f ) };
		sa.c2 = b2Add( sa.c1, rv( 1.0f ) );
		// several small integrations make large rotations still normalized
		b2Rot qb2 = qb;
		float w = gfrand( -spin, spin );
		for ( int k = 0; k < 10; ++k ) qb2 = b2IntegrateRotation( qb2, 0.1f * w );
		b2Vec2 start = rv( 4.0f );
		b2Sweep sb = { rv( 0.3f ), start, b2Add( b2MulSV( -gfrand( 0.5f, 2.0f ), start ), rv( 1.0f ) ), qb, qb2 };
		if ( i % 7 == 0 ) sb.c2 = b2Add( sb.c1, rv( 2.0f ) );
		float maxFraction = ( i % 5 == 0 ) ? gfrand( 0.2f, 1.0f ) : 1.0f;
		toi( &a, &b, sa, sb, maxFraction );
	}
	// Long thin boxes spinning fast: the distance loop sometimes runs out of
	// iterations (b2_toiStateFailed). Search for those and print them all, plus a sample.
	// (Define GOLDEN_NO_SEARCH to skip this search when measuring coverage of the printed cases.)
#ifndef GOLDEN_NO_SEARCH
	for ( int i = 0; i < 1000000; ++i )
	{
		float L = gfrand( 1.0f, 20.0f );
		b2ShapeProxy a = box( L, gfrand( 0.001f, 0.02f ), 0.0f );
		b2ShapeProxy b = box( gfrand( 1.0f, 20.0f ), gfrand( 0.001f, 0.02f ), 0.0f );
		b2Rot qa = b2MakeRot( gfrand( -3.0f, 3.0f ) );
		b2Sweep sa = { b2Vec2_zero, b2Vec2_zero, b2Vec2_zero, qa, qa };
		b2Rot qb = b2MakeRot( gfrand( -3.0f, 3.0f ) );
		b2Rot qb2 = b2MakeRot( gfrand( -3.0f, 3.0f ) );
		b2Sweep sb = { rv( 0.5f ), rv( L ), rv( L ), qb, qb2 };
		b2TOIInput input = { a, b, sa, sb, 1.0f };
		b2TOIOutput o = b2ComputeTimeOfImpact( &input );
		if ( o.state == b2_toiStateFailed || i % 5000 == 0 ) toi( &a, &b, sa, sb, 1.0f );
	}
#endif
	printf( "; toi states: unknown %d failed %d overlapped %d hit %d separated %d\n", toiStates[0], toiStates[1], toiStates[2],
			toiStates[3], toiStates[4] );
	return 0;
}
