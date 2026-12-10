// Golden data for src/contact-solver-wide.lisp: box2d's wide contact solver
// (contact_solver_wide.inl as built into contact_solver_w4.c (SSE2) and
// contact_solver_w8.c (AVX2)) on a hand-built step: awake body states, static
// bodies, and several graph colors holding contact sims, with no shapes, no
// broad phase and no rest of the solver.
//
// Inputs are printed (floats as uint32 bit patterns) so the Lisp side rebuilds
// the same world without a generator:
//
//   (:params scenario warm propagate contact-speed restitution-threshold
//            hit-event-threshold inv-h cs-bias cs-mass cs-impulse ss-bias ss-mass ss-impulse)
//   (:states n  vx vy w flags dpx dpy qc qs ...)          8 x n, all bits
//   (:color graph-color-index count  contact ...)          one per active color
//       contact = contact-id encoded-a encoded-b sim-flags inv-mass-a inv-i-a
//                 inv-mass-b inv-i-b friction restitution rolling-resistance
//                 tangent-speed normal-x normal-y rolling-impulse point-count
//                 point1 point2
//       point = anchor-a-x anchor-a-y anchor-b-x anchor-b-y separation
//               normal-impulse tangent-impulse total-normal-impulse
//               normal-velocity base-separation id persisted
//
// Then, for each width (4, 8) and each scenario, the stage sequence of a step
// (prepare, warm start, solve (push, useBias), relax, solve, relax,
// restitution, store impulses) run block by block as the solver stages do,
// and after each stage
//
//   (:dump width scenario stage any-restitution has-hit-events (hit bits)
//          (wide lanes) (states) (manifolds))
//
// wide lanes: every lane of every wide constraint, in order: index-a index-b
// and the 35 float fields (bits). states: 8 x n bits. manifolds: per contact
// in color order: rolling-impulse, and per point normal-impulse tangent-impulse
// total-normal-impulse normal-velocity (bits).
#include "golden.h"

#include "bitset.h"
#include "body.h"
#include "constraint_graph.h"
#include "contact.h"
#include "contact_solver.h"
#include "physics_world.h"
#include "platform.h"
#include "solver.h"

#include <stdlib.h>
#include <string.h>

#define AWAKE_COUNT 24
#define STATIC_COUNT 5
#define COLOR_COUNT 6
#define MAX_CONTACTS 64
#define FIELD_COUNT 35

static const int colorIndices[COLOR_COUNT] = { 0, 2, 3, 5, 9, 11 };
static const int colorCounts[COLOR_COUNT] = { 13, 4, 0, 9, 1, 17 };

static b2BodyState inputStates[AWAKE_COUNT];
static b2ContactSim inputSims[COLOR_COUNT][MAX_CONTACTS];
static float invMass[AWAKE_COUNT], invI[AWAKE_COUNT];
static int isDynamic[AWAKE_COUNT];

static b2World* w;
static b2StepContext* ctx;
static b2BodyState* states;
static void* wide;
static int wideCount;
static int simdWidth;
static int scenario;

static unsigned bits( float x )
{
	unsigned u;
	memcpy( &u, &x, 4 );
	return u;
}

static void pf( float x )
{
	gi( bits( x ) );
}

static void makeInputs( void )
{
	for ( int i = 0; i < AWAKE_COUNT; ++i )
	{
		isDynamic[i] = ( i % 7 ) != 3;
		invMass[i] = isDynamic[i] ? gfrand( 0.2f, 2.0f ) : 0.0f;
		invI[i] = isDynamic[i] && ( i % 5 ) != 0 ? gfrand( 0.5f, 4.0f ) : 0.0f;
		b2BodyState* s = inputStates + i;
		s->linearVelocity = (b2Vec2){ gfrand( -2.0f, 2.0f ), gfrand( -2.0f, 2.0f ) };
		s->angularVelocity = gfrand( -3.0f, 3.0f );
		s->flags = isDynamic[i] ? b2_dynamicFlag : 0;
		if ( i % 4 == 1 ) s->flags |= b2_isBullet;
		if ( i % 6 == 2 ) s->flags |= b2_enableSleep;
		s->deltaPosition = (b2Vec2){ gfrand( -0.02f, 0.02f ), gfrand( -0.02f, 0.02f ) };
		float a = gfrand( -0.1f, 0.1f );
		s->deltaRotation = (b2Rot){ cosf( a ), sinf( a ) };
		// bodies at rest, with signed zero velocities: a zero impulse of either
		// sign changes them only through the sign of zero
		if ( i % 8 == 0 )
		{
			s->linearVelocity = (b2Vec2){ -0.0f, -0.0f };
			s->angularVelocity = -0.0f;
		}
		else if ( i % 8 == 4 )
		{
			s->linearVelocity = (b2Vec2){ 0.0f, 0.0f };
			s->angularVelocity = 0.0f;
		}
	}

	int restingBody = 0;
	for ( int c = 0; c < COLOR_COUNT; ++c )
	{
		int used[AWAKE_COUNT] = { 0 };
		for ( int i = 0; i < colorCounts[c]; ++i )
		{
			int ids[2];
			for ( int k = 0; k < 2; ++k )
			{
				for ( ;; )
				{
					int id = grand() % ( AWAKE_COUNT + STATIC_COUNT );
					if ( id < AWAKE_COUNT && isDynamic[id] && used[id] ) continue;
					if ( id < AWAKE_COUNT && id % 8 == 0 ) continue;
					if ( k == 1 && id == ids[0] ) continue;
					if ( id < AWAKE_COUNT && isDynamic[id] ) used[id] = 1;
					ids[k] = id;
					break;
				}
			}

			// The first contacts with normal (0, -1) below take the bodies at
			// rest with -0 velocities (0, 8, 16) as body A, each in one contact
			// only: a second zero impulse would turn -0 into +0 either way.
			if ( i % 5 == 4 && restingBody < AWAKE_COUNT )
			{
				ids[0] = restingBody;
				restingBody += 8;
			}

			b2ContactSim* cs = &inputSims[c][i];
			memset( cs, 0, sizeof *cs );
			cs->contactId = 50 * colorIndices[c] + i;
			int encoded[2];
			float im[2], ii[2];
			for ( int k = 0; k < 2; ++k )
			{
				int id = ids[k];
				encoded[k] = id < AWAKE_COUNT ? id : -( id - AWAKE_COUNT + 2 );
				im[k] = id < AWAKE_COUNT ? invMass[id] : 0.0f;
				ii[k] = id < AWAKE_COUNT ? invI[id] : 0.0f;
			}
			cs->encodedBodySimA = encoded[0];
			cs->encodedBodySimB = encoded[1];
			cs->invMassA = im[0];
			cs->invIA = ii[0];
			cs->invMassB = im[1];
			cs->invIB = ii[1];
			cs->simFlags = b2_simTouchingFlag;
			if ( grand() % 3 == 0 ) cs->simFlags |= b2_simEnableHitEvent;
			if ( grand() % 4 == 0 ) cs->simFlags |= b2_simHadTimeOfImpact;
			cs->friction = gfrand( 0.0f, 1.0f );
			cs->restitution = ( colorIndices[c] != 0 && colorIndices[c] != 9 && grand() % 2 ) ? gfrand( 0.0f, 1.0f ) : 0.0f;
			cs->rollingResistance = ( colorIndices[c] != 2 && grand() % 2 ) ? gfrand( 0.0f, 0.3f ) : 0.0f;
			cs->tangentSpeed = grand() % 3 == 0 ? gfrand( -1.0f, 1.0f ) : 0.0f;

			b2Manifold* m = &cs->manifold;
			float a = gfrand( -3.14f, 3.14f );
			m->normal = (b2Vec2){ cosf( a ), sinf( a ) };
			// exact axis normals with signed zeros (0 - x versus -x, min/max ties)
			if ( i % 5 == 2 ) m->normal = (b2Vec2){ 0.0f, 1.0f };
			if ( i % 5 == 3 ) m->normal = (b2Vec2){ -1.0f, -0.0f };
			// with zero impulses (scenario 1 scales them by 0) the warm start
			// impulse is (+0, -0 + 0 * tangentY): -0 if tangentY were -nx = -0
			if ( i % 5 == 4 ) m->normal = (b2Vec2){ 0.0f, -1.0f };
			m->rollingImpulse = gfrand( -0.5f, 0.5f );
			// box2d only accumulates a rolling impulse with rolling resistance. A
			// stored one without would be clamped to zero by the rolling branch,
			// which a wide block runs when any of its lanes has resistance: the
			// result would depend on the SIMD width (in box2d too).
			if ( cs->rollingResistance == 0.0f ) m->rollingImpulse = 0.0f;
			m->pointCount = 1 + grand() % 2;
			for ( int k = 0; k < 2; ++k )
			{
				b2ManifoldPoint* mp = m->points + k;
				mp->anchorA = (b2Vec2){ gfrand( -1.0f, 1.0f ), gfrand( -1.0f, 1.0f ) };
				mp->anchorB = (b2Vec2){ gfrand( -1.0f, 1.0f ), gfrand( -1.0f, 1.0f ) };
				mp->separation = gfrand( -0.03f, 0.02f );
				mp->normalImpulse = gfrand( 0.0f, 2.0f );
				mp->tangentImpulse = gfrand( -1.0f, 1.0f );
				mp->totalNormalImpulse = gfrand( 0.0f, 3.0f );
				mp->normalVelocity = gfrand( -3.0f, 3.0f );
				mp->baseSeparation = gfrand( -0.03f, 0.02f );
				mp->id = (uint16_t)( grand() & 0xFFFF );
				mp->persisted = grand() & 1;
			}
		}
	}
}

static void printInputs( void )
{
	printf( "(:states %d", AWAKE_COUNT );
	for ( int i = 0; i < AWAKE_COUNT; ++i )
	{
		b2BodyState* s = inputStates + i;
		pf( s->linearVelocity.x ), pf( s->linearVelocity.y ), pf( s->angularVelocity ), gi( s->flags );
		pf( s->deltaPosition.x ), pf( s->deltaPosition.y ), pf( s->deltaRotation.c ), pf( s->deltaRotation.s );
	}
	printf( ")\n" );

	for ( int c = 0; c < COLOR_COUNT; ++c )
	{
		printf( "(:color %d %d", colorIndices[c], colorCounts[c] );
		for ( int i = 0; i < colorCounts[c]; ++i )
		{
			b2ContactSim* cs = &inputSims[c][i];
			printf( "\n " );
			gi( cs->contactId ), gi( cs->encodedBodySimA ), gi( cs->encodedBodySimB ), gi( cs->simFlags );
			pf( cs->invMassA ), pf( cs->invIA ), pf( cs->invMassB ), pf( cs->invIB );
			pf( cs->friction ), pf( cs->restitution ), pf( cs->rollingResistance ), pf( cs->tangentSpeed );
			pf( cs->manifold.normal.x ), pf( cs->manifold.normal.y ), pf( cs->manifold.rollingImpulse );
			gi( cs->manifold.pointCount );
			for ( int k = 0; k < 2; ++k )
			{
				b2ManifoldPoint* mp = cs->manifold.points + k;
				pf( mp->anchorA.x ), pf( mp->anchorA.y ), pf( mp->anchorB.x ), pf( mp->anchorB.y );
				pf( mp->separation ), pf( mp->normalImpulse ), pf( mp->tangentImpulse ), pf( mp->totalNormalImpulse );
				pf( mp->normalVelocity ), pf( mp->baseSeparation ), gi( mp->id ), gi( mp->persisted );
			}
		}
		printf( ")\n" );
	}
}

// What b2BeginSolve does for the contact part: spans, per-color slices, tail memset.
static void setupStep( void )
{
	int shift = simdWidth == 8 ? 3 : 2;
	int bytes = b2GetWideContactConstraintByteCount( simdWidth );
	if ( bytes != ( 8 + 4 * FIELD_COUNT ) * simdWidth )
	{
		printf( "bad wide constraint size %d\n", bytes );
		exit( 1 );
	}

	int total = 0;
	for ( int c = 0; c < COLOR_COUNT; ++c )
	{
		total += colorCounts[c] > 0 ? ( ( colorCounts[c] - 1 ) >> shift ) + 1 : 0;
	}
	wideCount = total;
	free( wide );
	wide = aligned_alloc( 64, (size_t)total * bytes + 64 );
	// garbage, so that anything prepare does not write shows up
	memset( wide, 0xA5, (size_t)total * bytes );

	int base = 0;
	for ( int c = 0; c < COLOR_COUNT; ++c )
	{
		b2GraphColor* color = w->constraintGraph.colors + colorIndices[c];
		int n = colorCounts[c];
		ctx->contactPrepareSpans[c].start = base;
		ctx->contactPrepareSpans[c].count = n;
		ctx->contactPrepareSpans[c].contacts = color->contactSims.data;
		if ( n == 0 )
		{
			color->wideConstraints = NULL;
			color->wideConstraintCount = 0;
		}
		else
		{
			color->wideConstraints = (uint8_t*)wide + base * bytes;
			int nw = ( ( n - 1 ) >> shift ) + 1;
			color->wideConstraintCount = nw;
			if ( ( n & ( simdWidth - 1 ) ) != 0 )
			{
				memset( (uint8_t*)color->wideConstraints + ( nw - 1 ) * bytes, 0, bytes );
			}
			base += nw;
		}
	}
	ctx->contactPrepareSpans[COLOR_COUNT].start = total;
	ctx->contactPrepareSpans[COLOR_COUNT].count = 0;
	ctx->contactPrepareSpans[COLOR_COUNT].contacts = NULL;
	ctx->wideContactConstraints = wide;
	ctx->wideContactCount = total;
}

static void resetInputs( void )
{
	memcpy( states, inputStates, sizeof inputStates );
	for ( int c = 0; c < COLOR_COUNT; ++c )
	{
		b2GraphColor* color = w->constraintGraph.colors + colorIndices[c];
		memcpy( color->contactSims.data, inputSims[c], sizeof( b2ContactSim ) * colorCounts[c] );
		color->contactSims.count = colorCounts[c];
	}
	b2SetBitCountAndClear( &w->taskContexts.data[0].hitEventBitSet, 1024 );
	w->taskContexts.data[0].hasHitEvents = false;
	b2AtomicStoreInt( &ctx->anyRestitution, 0 );
}

static void dump( const char* stage )
{
	b2TaskContext* tc = w->taskContexts.data;
	printf( "(:dump %d %d :%s %d", simdWidth, scenario, stage, b2AtomicLoadInt( &ctx->anyRestitution ) );
	gb( tc->hasHitEvents );
	printf( " (" );
	for ( int i = 0; i < 1024; ++i )
	{
		if ( b2GetBit( &tc->hitEventBitSet, i ) ) gi( i );
	}
	printf( ")\n (" );
	int bytes = b2GetWideContactConstraintByteCount( simdWidth );
	for ( int b = 0; b < wideCount; ++b )
	{
		int* ia = (int*)( (uint8_t*)wide + b * bytes );
		int* ib = ia + simdWidth;
		float* f = (float*)( ib + simdWidth );
		for ( int lane = 0; lane < simdWidth; ++lane )
		{
			gi( ia[lane] ), gi( ib[lane] );
			for ( int k = 0; k < FIELD_COUNT; ++k ) pf( f[k * simdWidth + lane] );
		}
		printf( "\n " );
	}
	printf( ")\n (" );
	for ( int i = 0; i < AWAKE_COUNT; ++i )
	{
		b2BodyState* s = states + i;
		pf( s->linearVelocity.x ), pf( s->linearVelocity.y ), pf( s->angularVelocity ), gi( s->flags );
		pf( s->deltaPosition.x ), pf( s->deltaPosition.y ), pf( s->deltaRotation.c ), pf( s->deltaRotation.s );
	}
	printf( ")\n (" );
	for ( int c = 0; c < COLOR_COUNT; ++c )
	{
		b2GraphColor* color = w->constraintGraph.colors + colorIndices[c];
		for ( int i = 0; i < colorCounts[c]; ++i )
		{
			b2Manifold* m = &color->contactSims.data[i].manifold;
			pf( m->rollingImpulse );
			for ( int k = 0; k < 2; ++k )
			{
				pf( m->points[k].normalImpulse ), pf( m->points[k].tangentImpulse );
				pf( m->points[k].totalNormalImpulse ), pf( m->points[k].normalVelocity );
			}
		}
	}
	printf( "))\n" );
}

typedef void ColorFn( b2SolverBlock, b2StepContext* );

// The flat prepare / store stages: blocks of 1, 2, 3, 1, 2, 3 ... wide constraints.
static void runFlat( int store )
{
	int start = 0, k = 0;
	while ( start < wideCount )
	{
		int n = 1 + k % 3;
		if ( start + n > wideCount ) n = wideCount - start;
		b2SolverBlock block = { start, (uint16_t)n, b2_graphContactBlock, 0 };
		if ( store )
		{
			if ( simdWidth == 8 ) b2StoreImpulses_WideW8( block, ctx, 0 );
			else b2StoreImpulses_WideW4( block, ctx, 0 );
		}
		else
		{
			if ( simdWidth == 8 ) b2PrepareContacts_WideW8( block, ctx );
			else b2PrepareContacts_WideW4( block, ctx );
		}
		start += n;
		k += 1;
	}
}

// A color stage: per active color with contacts, blocks of 2, 1, 2, 1 ... wide constraints.
static void runColors( ColorFn* fn )
{
	for ( int c = 0; c < COLOR_COUNT; ++c )
	{
		b2GraphColor* color = w->constraintGraph.colors + colorIndices[c];
		int count = color->wideConstraintCount;
		int start = 0, k = 0;
		while ( start < count )
		{
			int n = 2 - k % 2;
			if ( start + n > count ) n = count - start;
			b2SolverBlock block = { start, (uint16_t)n, b2_graphContactBlock, (uint8_t)colorIndices[c] };
			fn( block, ctx );
			start += n;
			k += 1;
		}
	}
}

static void runScenario( void )
{
	ColorFn* warm = simdWidth == 8 ? b2WarmStartContacts_WideW8 : b2WarmStartContacts_WideW4;
	ColorFn* push = simdWidth == 8 ? b2PushContacts_WideW8 : b2PushContacts_WideW4;
	ColorFn* solve = simdWidth == 8 ? b2SolveContacts_WideW8 : b2SolveContacts_WideW4;
	ColorFn* restitution = simdWidth == 8 ? b2ApplyRestitution_WideW8 : b2ApplyRestitution_WideW4;

	resetInputs();
	setupStep();
	runFlat( 0 );
	dump( "prepare" );
	runColors( warm );
	dump( "warm-start" );
	runColors( push );
	dump( "solve" );
	runColors( solve );
	dump( "relax" );
	runColors( push );
	dump( "solve" );
	runColors( solve );
	dump( "relax" );
	runColors( restitution );
	dump( "restitution" );
	runFlat( 1 );
	dump( "store" );
}

static void setScenario( int s )
{
	scenario = s;
	w->enableWarmStarting = s == 0;
	w->enableRestitutionPropagation = s == 1;
	w->contactSpeed = s == 0 ? 3.0f : 0.5f;
	w->restitutionThreshold = s == 0 ? 1.0f : 0.25f;
	w->hitEventThreshold = s == 0 ? 1.0f : 0.2f;
	float h = 1.0f / 240.0f;
	ctx->inv_h = 1.0f / h;
	ctx->contactSoftness = b2MakeSoft( s == 0 ? 30.0f : 60.0f, 10.0f, h );
	ctx->staticSoftness = b2MakeSoft( s == 0 ? 60.0f : 120.0f, s == 0 ? 10.0f : 2.0f, h );
}

static void printParams( void )
{
	printf( "(:params %d", scenario );
	gb( w->enableWarmStarting ), gb( w->enableRestitutionPropagation );
	pf( w->contactSpeed ), pf( w->restitutionThreshold ), pf( w->hitEventThreshold ), pf( ctx->inv_h );
	pf( ctx->contactSoftness.biasRate ), pf( ctx->contactSoftness.massScale ), pf( ctx->contactSoftness.impulseScale );
	pf( ctx->staticSoftness.biasRate ), pf( ctx->staticSoftness.massScale ), pf( ctx->staticSoftness.impulseScale );
	printf( ")\n" );
}

int main( void )
{
	w = calloc( 1, sizeof( b2World ) );
	ctx = calloc( 1, sizeof( b2StepContext ) );
	states = aligned_alloc( 64, sizeof inputStates );
	ctx->world = w;
	ctx->graph = &w->constraintGraph;
	ctx->states = states;

	b2Array_Create( w->taskContexts );
	b2Array_Push( w->taskContexts, ( b2TaskContext ){ 0 } );
	w->taskContexts.data[0].hitEventBitSet = b2CreateBitSet( 1024 );

	for ( int c = 0; c < COLOR_COUNT; ++c )
	{
		b2GraphColor* color = w->constraintGraph.colors + colorIndices[c];
		b2Array_Create( color->contactSims );
		b2Array_Reserve( color->contactSims, MAX_CONTACTS );
	}

	makeInputs();
	for ( int s = 0; s < 2; ++s )
	{
		setScenario( s );
		printParams();
	}
	printInputs();

	for ( int width = 4; width <= 8; width += 4 )
	{
		simdWidth = width;
		for ( int s = 0; s < 2; ++s )
		{
			setScenario( s );
			runScenario();
		}
	}
	return 0;
}
