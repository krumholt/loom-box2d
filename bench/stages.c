// Benchmark of box2d's wide contact solver stages on ~10,000 contacts.
// Build and run: see README.md. Prints ns per contact per call for each stage
// and width; with PMC=1 in the environment, perf counters per contact instead.
#include "bitset.h"
#include "body.h"
#include "constraint_graph.h"
#include "contact.h"
#include "contact_solver.h"
#include "physics_world.h"
#include "platform.h"
#include "solver.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define COLORS 10
#define PER_COLOR 1000
#define BODIES 2048

static uint32_t seed = 12345u;
static uint32_t rnd( void ) { seed = seed * 1664525u + 1013904223u; return seed; }
static float frand( float lo, float hi ) { return lo + ( hi - lo ) * (float)( rnd() >> 8 ) / 16777216.0f; }

static b2World* w;
static b2StepContext* ctx;
static b2BodyState* states;
static void* wide;
static int wideCount;
static int simdWidth;

static double now( void )
{
	struct timespec t;
	clock_gettime( CLOCK_MONOTONIC, &t );
	return t.tv_sec + 1e-9 * t.tv_nsec;
}

static void setup( void )
{
	int shift = simdWidth == 8 ? 3 : 2;
	int bytes = b2GetWideContactConstraintByteCount( simdWidth );
	int total = 0;
	for ( int c = 0; c < COLORS; ++c ) total += ( ( PER_COLOR - 1 ) >> shift ) + 1;
	wideCount = total;
	free( wide );
	wide = aligned_alloc( 64, (size_t)total * bytes + 64 );
	memset( wide, 0, (size_t)total * bytes );
	int base = 0;
	for ( int c = 0; c < COLORS; ++c )
	{
		b2GraphColor* color = w->constraintGraph.colors + c;
		ctx->contactPrepareSpans[c].start = base;
		ctx->contactPrepareSpans[c].count = PER_COLOR;
		ctx->contactPrepareSpans[c].contacts = color->contactSims.data;
		color->wideConstraints = (uint8_t*)wide + base * bytes;
		int nw = ( ( PER_COLOR - 1 ) >> shift ) + 1;
		color->wideConstraintCount = nw;
		base += nw;
	}
	ctx->contactPrepareSpans[COLORS].start = total;
	ctx->contactPrepareSpans[COLORS].count = 0;
	ctx->wideContactConstraints = wide;
}

typedef void ColorFn( b2SolverBlock, b2StepContext* );

static void runColors( ColorFn* fn )
{
	for ( int c = 0; c < COLORS; ++c )
	{
		b2SolverBlock block = { 0, (uint16_t)w->constraintGraph.colors[c].wideConstraintCount, b2_graphContactBlock, (uint8_t)c };
		fn( block, ctx );
	}
}

#include <linux/perf_event.h>
#include <sys/syscall.h>
#include <sys/ioctl.h>
#include <unistd.h>
static int pmcOpen( unsigned type, unsigned long long config )
{
	struct perf_event_attr a;
	memset( &a, 0, sizeof a );
	a.type = type; a.size = sizeof a; a.config = config;
	a.disabled = 1; a.exclude_kernel = 1; a.exclude_hv = 1;
	return (int)syscall( 298, &a, 0, -1, -1, 0 );
}
static void pmc( const char* name, ColorFn* fn )
{
	static const struct { const char* n; unsigned t; unsigned long long c; } ev[] = {
		{ "cycles", 0, 0 }, { "instr", 0, 1 }, { "uops", 4, 0xC1 }, { "misal-ld", 4, 0x0347 }, { "stlf", 4, 0x35 } };
	int fd[5];
	runColors( fn );
	for ( int i = 0; i < 5; ++i ) { fd[i] = pmcOpen( ev[i].t, ev[i].c ); ioctl( fd[i], PERF_EVENT_IOC_RESET, 0 ); ioctl( fd[i], PERF_EVENT_IOC_ENABLE, 0 ); }
	double t0 = now();
	for ( int r = 0; r < 200; ++r ) runColors( fn );
	double t1 = now();
	printf( "PMC %s/%d ns %.2f ", name, w->simdWidth, 1e9 * ( t1 - t0 ) / ( 200.0 * COLORS * PER_COLOR ) );
	for ( int i = 0; i < 5; ++i ) { long long v = 0; ioctl( fd[i], PERF_EVENT_IOC_DISABLE, 0 ); read( fd[i], &v, 8 ); close( fd[i] );
		printf( " %s %.2f ", ev[i].n, v / ( 200.0 * COLORS * PER_COLOR ) ); }
	printf( "\n" );
}

static void bench( const char* name, ColorFn* fn )
{
	if ( getenv( "PMC" ) ) { pmc( name, fn ); return; }
	int reps = 1;
	double t;
	for ( ;; )
	{
		double t0 = now();
		for ( int r = 0; r < reps; ++r ) runColors( fn );
		t = now() - t0;
		if ( t >= 0.0375 ) break;
		reps *= 4;
	}
	double best = 1e30;
	for ( int trial = 0; trial < 7; ++trial )
	{
		double t0 = now();
		for ( int r = 0; r < reps; ++r ) runColors( fn );
		t = now() - t0;
		if ( t < best ) best = t;
	}
	printf( "RESULT\tc-%s\tw%d\t%.3f\n", name, simdWidth, 1e9 * best / ( (double)reps * COLORS * PER_COLOR ) );
}

int main( void )
{
	w = calloc( 1, sizeof( b2World ) );
	ctx = calloc( 1, sizeof( b2StepContext ) );
	states = aligned_alloc( 64, sizeof( b2BodyState ) * BODIES );
	ctx->world = w;
	ctx->graph = &w->constraintGraph;
	ctx->states = states;
	ctx->inv_h = 240.0f;
	ctx->contactSoftness = b2MakeSoft( 60.0f, 10.0f, 1.0f / 240.0f );
	ctx->staticSoftness = b2MakeSoft( 120.0f, 10.0f, 1.0f / 240.0f );
	w->enableWarmStarting = true;
	w->contactSpeed = 3.0f;
	w->restitutionThreshold = 1.0f;
	b2Array_Create( w->taskContexts );
	b2Array_Push( w->taskContexts, ( b2TaskContext ){ 0 } );
	w->taskContexts.data[0].hitEventBitSet = b2CreateBitSet( 1 << 14 );
	b2SetBitCountAndClear( &w->taskContexts.data[0].hitEventBitSet, 1 << 14 );

	for ( int i = 0; i < BODIES; ++i )
	{
		b2BodyState* s = states + i;
		*s = b2_identityBodyState;
		s->linearVelocity = (b2Vec2){ frand( -1, 1 ), frand( -1, 1 ) };
		s->angularVelocity = frand( -1, 1 );
		s->flags = b2_dynamicFlag;
		s->deltaPosition = (b2Vec2){ frand( -0.01f, 0.01f ), frand( -0.01f, 0.01f ) };
	}

	int perm[BODIES];
	for ( int c = 0; c < COLORS; ++c )
	{
		b2GraphColor* color = w->constraintGraph.colors + c;
		b2Array_Create( color->contactSims );
		b2Array_Reserve( color->contactSims, PER_COLOR );
		color->contactSims.count = PER_COLOR;
		for ( int i = 0; i < BODIES; ++i ) perm[i] = i;
		for ( int i = BODIES - 1; i > 0; --i )
		{
			int j = rnd() % ( i + 1 );
			int t = perm[i];
			perm[i] = perm[j];
			perm[j] = t;
		}
		for ( int i = 0; i < PER_COLOR; ++i )
		{
			b2ContactSim* cs = color->contactSims.data + i;
			memset( cs, 0, sizeof *cs );
			cs->contactId = c * PER_COLOR + i;
			cs->encodedBodySimA = perm[2 * i];
			// one contact in 8 against the ground
			cs->encodedBodySimB = i % 8 == 0 ? -2 : perm[2 * i + 1];
			cs->invMassA = 1.0f;
			cs->invIA = 2.0f;
			cs->invMassB = i % 8 == 0 ? 0.0f : 1.0f;
			cs->invIB = i % 8 == 0 ? 0.0f : 2.0f;
			cs->friction = 0.6f;
			cs->restitution = i % 4 == 0 ? 0.2f : 0.0f;
			cs->rollingResistance = i % 16 == 0 ? 0.1f : 0.0f;
			float a = frand( -3.14f, 3.14f );
			cs->manifold.normal = (b2Vec2){ cosf( a ), sinf( a ) };
			cs->manifold.pointCount = 1 + ( rnd() & 1 );
			for ( int k = 0; k < 2; ++k )
			{
				b2ManifoldPoint* mp = cs->manifold.points + k;
				mp->anchorA = (b2Vec2){ frand( -0.5f, 0.5f ), frand( -0.5f, 0.5f ) };
				mp->anchorB = (b2Vec2){ frand( -0.5f, 0.5f ), frand( -0.5f, 0.5f ) };
				mp->separation = frand( -0.01f, 0.005f );
				mp->normalImpulse = frand( 0, 1 );
				mp->tangentImpulse = frand( -0.2f, 0.2f );
			}
		}
	}

	for ( simdWidth = 4; simdWidth <= 8; simdWidth += 4 )
	{
		w->simdWidth = simdWidth;
		setup();
		b2SolverBlock all = { 0, (uint16_t)wideCount, b2_graphContactBlock, 0 };
		if ( simdWidth == 8 ) b2PrepareContacts_WideW8( all, ctx );
		else b2PrepareContacts_WideW4( all, ctx );
		{
			int reps = 1; double t;
			for ( ;; ) { double t0 = now(); for ( int r = 0; r < reps; ++r ) { if ( simdWidth == 8 ) b2PrepareContacts_WideW8( all, ctx ); else b2PrepareContacts_WideW4( all, ctx ); } t = now() - t0; if ( t >= 0.0375 ) break; reps *= 4; }
			double best = 1e30;
			for ( int trial = 0; trial < 7; ++trial ) { double t0 = now(); for ( int r = 0; r < reps; ++r ) { if ( simdWidth == 8 ) b2PrepareContacts_WideW8( all, ctx ); else b2PrepareContacts_WideW4( all, ctx ); } t = now() - t0; if ( t < best ) best = t; }
			printf( "RESULT\tc-prepare\tw%d\t%.3f\n", simdWidth, 1e9 * best / ( (double)reps * COLORS * PER_COLOR ) );
		}
		if ( getenv( "PMC" ) ) {
			static const struct { const char* n; unsigned t; unsigned long long c; } ev[] = {
				{ "cycles", 0, 0 }, { "instr", 0, 1 }, { "uops", 4, 0xC1 }, { "misal-ld", 4, 0x0347 }, { "stlf", 4, 0x35 } };
			int fd[5];
			for ( int i = 0; i < 5; ++i ) { fd[i] = pmcOpen( ev[i].t, ev[i].c ); ioctl( fd[i], PERF_EVENT_IOC_RESET, 0 ); ioctl( fd[i], PERF_EVENT_IOC_ENABLE, 0 ); }
			for ( int r = 0; r < 100; ++r ) { if ( simdWidth == 8 ) b2PrepareContacts_WideW8( all, ctx ); else b2PrepareContacts_WideW4( all, ctx ); }
			printf( "PMC prepare/%d", simdWidth );
			for ( int i = 0; i < 5; ++i ) { long long v = 0; ioctl( fd[i], PERF_EVENT_IOC_DISABLE, 0 ); read( fd[i], &v, 8 ); close( fd[i] ); printf( " %s %.2f ", ev[i].n, v / ( 100.0 * COLORS * PER_COLOR ) ); }
			printf( "\n" );
		}
		bench( "warm-start", simdWidth == 8 ? b2WarmStartContacts_WideW8 : b2WarmStartContacts_WideW4 );
		bench( "push", simdWidth == 8 ? b2PushContacts_WideW8 : b2PushContacts_WideW4 );
		bench( "solve", simdWidth == 8 ? b2SolveContacts_WideW8 : b2SolveContacts_WideW4 );
		bench( "restitution", simdWidth == 8 ? b2ApplyRestitution_WideW8 : b2ApplyRestitution_WideW4 );
	}
	return 0;
}
