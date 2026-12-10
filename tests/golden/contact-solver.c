// Golden data for src/contact-solver.lisp: the overflow (scalar) contact
// solver on hand-built miniature worlds (no public API). Each scene has a few
// awake body states (one kinematic, one fixed-rotation dynamic), two static
// bodies (no state, encoded -(local + 2)) and contact sims placed in the
// overflow color: static-dynamic in both orders, dynamic-dynamic,
// kinematic-dynamic; 1 and 2 points; with and without rolling resistance,
// tangent speed, restitution, hit events, the TOI flag; speculative, shallow,
// deep and near-zero separations. Scenes vary warm starting, restitution
// propagation, thresholds, softness, contact speed, and one scene uses large
// anchors and deltas (bodies far from the origin keep their positions out of the
// solver: only anchors and delta positions enter it).
//
// The sequence per scene is the one of b2SolverStage for the overflow color:
//   prepare, 4 x (warm start, push, [integrate positions], relax), 2 x restitution, store
// where [integrate positions] is a hand-written dp += h v, dq = b2IntegrateRotation(dq, h w)
// on dynamic states (not dumped), done identically on the Lisp side.
//
// Records:
//   (:scene id (warm propagate restitutionThreshold hitEventThreshold contactSpeed h inv_h
//               (contactSoftness 3) (staticSoftness 3) hitBitCount)
//      ((vx vy w flags dpx dpy qc qs) ...)                         awake body states
//      ((contactId encA encB mA iA mB iB friction restitution rollingResistance tangentSpeed
//        simFlags nx ny rollingImpulse
//        ((ax ay bx by separation normalImpulse tangentImpulse totalNormalImpulse normalVelocity) ...)) ...))
//   (:dump stage anyRestitution hasHitEvents (hit bit words)
//      ((indexA indexB nx ny mA mB iA iB friction restitution tangentSpeed rollingResistance
//        rollingMass rollingImpulse biasRate massScale impulseScale pointCount
//        ((ax ay bx by baseSeparation relativeVelocity normalImpulse tangentImpulse
//          totalNormalImpulse restitutionImpulse normalMass tangentMass) ...)) ...)
//      (state ...)
//      ((rollingImpulse (normalImpulse tangentImpulse totalNormalImpulse normalVelocity) ...) ...))
#include "golden.h"

// Include the solver itself so every function of the file is reached.
#include "contact_solver.c"

#include <stdlib.h>
#include <string.h>

#define AWAKE_COUNT 7
#define KINEMATIC_INDEX 6
#define FIXED_ROTATION_INDEX 5
#define STATIC_COUNT 2
#define CONTACT_COUNT 16
#define HIT_BIT_COUNT 64

static b2World w;
static b2StepContext ctx;
static float invMass[AWAKE_COUNT], invI[AWAKE_COUNT];

static void printSoftness( b2Softness s )
{
	printf( " (" );
	gf( s.biasRate );
	gf( s.massScale );
	gf( s.impulseScale );
	printf( ")" );
}

static void printState( const b2BodyState* s )
{
	printf( "(" );
	gf( s->linearVelocity.x );
	gf( s->linearVelocity.y );
	gf( s->angularVelocity );
	gi( s->flags );
	gf( s->deltaPosition.x );
	gf( s->deltaPosition.y );
	gf( s->deltaRotation.c );
	gf( s->deltaRotation.s );
	printf( ")" );
}

static void dump( const char* stage )
{
	b2GraphColor* color = w.constraintGraph.colors + B2_OVERFLOW_INDEX;
	b2TaskContext* tc = w.taskContexts.data;
	printf( "(:dump :%s", stage );
	gi( ctx.anyRestitution.value );
	gb( tc->hasHitEvents );
	printf( " (" );
	for ( uint32_t k = 0; k < tc->hitEventBitSet.blockCount; ++k ) printf( " %llu", (unsigned long long)tc->hitEventBitSet.bits[k] );
	printf( ")\n (" );
	for ( int i = 0; i < color->contactSims.count; ++i )
	{
		b2ContactConstraint* c = color->overflowConstraints + i;
		printf( "(" );
		gi( c->indexA );
		gi( c->indexB );
		gf( c->normal.x );
		gf( c->normal.y );
		gf( c->invMassA );
		gf( c->invMassB );
		gf( c->invIA );
		gf( c->invIB );
		gf( c->friction );
		gf( c->restitution );
		gf( c->tangentSpeed );
		gf( c->rollingResistance );
		gf( c->rollingMass );
		gf( c->rollingImpulse );
		gf( c->softness.biasRate );
		gf( c->softness.massScale );
		gf( c->softness.impulseScale );
		gi( c->pointCount );
		printf( " (" );
		for ( int j = 0; j < c->pointCount; ++j )
		{
			b2ContactConstraintPoint* cp = c->points + j;
			printf( "(" );
			gf( cp->anchorA.x );
			gf( cp->anchorA.y );
			gf( cp->anchorB.x );
			gf( cp->anchorB.y );
			gf( cp->baseSeparation );
			gf( cp->relativeVelocity );
			gf( cp->normalImpulse );
			gf( cp->tangentImpulse );
			gf( cp->totalNormalImpulse );
			gf( cp->restitutionImpulse );
			gf( cp->normalMass );
			gf( cp->tangentMass );
			printf( ")" );
		}
		printf( "))\n  " );
	}
	printf( ")\n (" );
	b2SolverSet* awake = w.solverSets.data + b2_awakeSet;
	for ( int i = 0; i < awake->bodyStates.count; ++i ) printState( awake->bodyStates.data + i );
	printf( ")\n (" );
	for ( int i = 0; i < color->contactSims.count; ++i )
	{
		b2Manifold* m = &color->contactSims.data[i].manifold;
		printf( "(" );
		gf( m->rollingImpulse );
		for ( int j = 0; j < m->pointCount; ++j )
		{
			b2ManifoldPoint* mp = m->points + j;
			printf( " (" );
			gf( mp->normalImpulse );
			gf( mp->tangentImpulse );
			gf( mp->totalNormalImpulse );
			gf( mp->normalVelocity );
			printf( ")" );
		}
		printf( ")" );
	}
	printf( "))\n" );
}

static void integratePositions( float h )
{
	b2SolverSet* awake = w.solverSets.data + b2_awakeSet;
	for ( int i = 0; i < awake->bodyStates.count; ++i )
	{
		b2BodyState* s = awake->bodyStates.data + i;
		if ( s->flags & b2_dynamicFlag )
		{
			s->deltaPosition = b2MulAdd( s->deltaPosition, h, s->linearVelocity );
			s->deltaRotation = b2IntegrateRotation( s->deltaRotation, h * s->angularVelocity );
		}
	}
}

typedef struct Scene
{
	bool warm, propagate;
	float restitutionThreshold, hitEventThreshold, contactSpeed, h;
	float contactHertz, contactZeta, staticHertz;
	float anchorScale, deltaScale, velocityScale;
} Scene;

static void runScene( int id, Scene sc )
{
	memset( &w, 0, sizeof w );
	memset( &ctx, 0, sizeof ctx );

	w.enableWarmStarting = sc.warm;
	w.enableRestitutionPropagation = sc.propagate;
	w.restitutionThreshold = sc.restitutionThreshold;
	w.hitEventThreshold = sc.hitEventThreshold;
	w.contactSpeed = sc.contactSpeed;

	for ( int k = 0; k < 3; ++k )
	{
		b2SolverSet set = { 0 };
		set.setIndex = k;
		b2Array_Push( w.solverSets, set );
	}
	b2SolverSet* awake = w.solverSets.data + b2_awakeSet;

	b2TaskContext tc = { 0 };
	tc.hitEventBitSet = b2CreateBitSet( 1024 );
	b2SetBitCountAndClear( &tc.hitEventBitSet, HIT_BIT_COUNT );
	b2Array_Push( w.taskContexts, tc );

	ctx.world = &w;
	ctx.graph = &w.constraintGraph;
	ctx.h = sc.h;
	ctx.inv_h = 1.0f / sc.h;
	ctx.contactSoftness = b2MakeSoft( sc.contactHertz, sc.contactZeta, sc.h );
	ctx.staticSoftness = b2MakeSoft( sc.staticHertz, sc.contactZeta, sc.h );

	printf( "(:scene %d (", id );
	gb( sc.warm );
	gb( sc.propagate );
	gf( sc.restitutionThreshold );
	gf( sc.hitEventThreshold );
	gf( sc.contactSpeed );
	gf( ctx.h );
	gf( ctx.inv_h );
	printSoftness( ctx.contactSoftness );
	printSoftness( ctx.staticSoftness );
	gi( HIT_BIT_COUNT );
	printf( ")\n (" );

	for ( int i = 0; i < AWAKE_COUNT; ++i )
	{
		b2BodyState s = b2_identityBodyState;
		float vs = sc.velocityScale;
		s.linearVelocity = (b2Vec2){ gfrand( -4.0f, 4.0f ) * vs, gfrand( -4.0f, 4.0f ) * vs };
		s.angularVelocity = gfrand( -3.0f, 3.0f ) * vs;
		s.flags = i == KINEMATIC_INDEX ? b2_isBullet : ( b2_dynamicFlag | ( i == 2 ? b2_isBullet : 0 ) );
		s.deltaPosition = (b2Vec2){ gfrand( -0.1f, 0.1f ) * sc.deltaScale, gfrand( -0.1f, 0.1f ) * sc.deltaScale };
		float angle = gfrand( -0.3f, 0.3f );
		s.deltaRotation = (b2Rot){ cosf( angle ), sinf( angle ) };
		b2Array_Push( awake->bodyStates, s );
		printState( &s );
		invMass[i] = i == KINEMATIC_INDEX ? 0.0f : gfrand( 0.2f, 2.0f );
		invI[i] = ( i == KINEMATIC_INDEX || i == FIXED_ROTATION_INDEX ) ? 0.0f : gfrand( 0.1f, 3.0f );
	}
	ctx.states = awake->bodyStates.data;
	printf( ")\n (" );

	b2GraphColor* color = w.constraintGraph.colors + B2_OVERFLOW_INDEX;
	for ( int c = 0; c < CONTACT_COUNT; ++c )
	{
		b2ContactSim sim = { 0 };
		sim.contactId = 3 * c + 1;
		int dynA = (int)( grand() >> 8 ) % 6;
		int dynB = ( dynA + 1 + (int)( grand() >> 8 ) % 5 ) % 6;
		int staticLocal = c % STATIC_COUNT;
		int a, b; // awake index or -1
		switch ( c % 5 )
		{
			case 0:
				a = -1, b = dynB;
				sim.encodedBodySimA = -( staticLocal + 2 );
				sim.encodedBodySimB = b;
				break;
			case 1:
				a = dynA, b = -1;
				sim.encodedBodySimA = a;
				sim.encodedBodySimB = -( staticLocal + 2 );
				break;
			case 3:
				a = KINEMATIC_INDEX, b = dynB;
				sim.encodedBodySimA = a;
				sim.encodedBodySimB = b;
				break;
			default:
				a = dynA, b = dynB;
				sim.encodedBodySimA = a;
				sim.encodedBodySimB = b;
				break;
		}
		sim.invMassA = a < 0 ? 0.0f : invMass[a];
		sim.invIA = a < 0 ? 0.0f : invI[a];
		sim.invMassB = b < 0 ? 0.0f : invMass[b];
		sim.invIB = b < 0 ? 0.0f : invI[b];
		sim.friction = gfrand( 0.0f, 1.0f );
		static const float restitutions[4] = { 0.0f, 0.6f, 0.0f, 0.9f };
		sim.restitution = restitutions[c % 4];
		sim.rollingResistance = c % 3 == 0 ? 0.3f : 0.0f;
		sim.tangentSpeed = c % 4 == 1 ? gfrand( -2.0f, 2.0f ) : 0.0f;
		sim.simFlags = 0;
		if ( c % 5 == 2 || c % 7 == 0 ) sim.simFlags |= b2_simEnableHitEvent;
		if ( c % 6 == 3 || c % 6 == 4 ) sim.simFlags |= b2_simHadTimeOfImpact;
		sim.simFlags |= b2_simTouchingFlag;

		b2Manifold* m = &sim.manifold;
		float angle = gfrand( -3.14159f, 3.14159f );
		m->normal = b2Normalize( (b2Vec2){ cosf( angle ), sinf( angle ) } );
		m->rollingImpulse = gfrand( -0.1f, 0.1f );
		m->pointCount = 1 + ( c / 5 ) % 2;
		for ( int j = 0; j < m->pointCount; ++j )
		{
			b2ManifoldPoint* mp = m->points + j;
			float as = sc.anchorScale;
			mp->anchorA = (b2Vec2){ gfrand( -1.0f, 1.0f ) * as, gfrand( -1.0f, 1.0f ) * as };
			mp->anchorB = (b2Vec2){ gfrand( -1.0f, 1.0f ) * as, gfrand( -1.0f, 1.0f ) * as };
			switch ( ( c + j ) % 4 )
			{
				case 0:
					mp->separation = gfrand( 0.001f, 0.02f ); // speculative
					break;
				case 1:
					mp->separation = gfrand( -0.004f, 0.0f ); // shallow: above the TOI limit
					break;
				case 2:
					mp->separation = gfrand( -0.2f, -0.01f ); // deep
					break;
				default:
					mp->separation = gfrand( -0.0001f, 0.0001f );
					break;
			}
			mp->normalImpulse = gfrand( 0.0f, 0.5f );
			mp->tangentImpulse = gfrand( -0.2f, 0.2f );
			mp->totalNormalImpulse = gfrand( 0.0f, 1.0f );
			mp->normalVelocity = gfrand( -1.0f, 1.0f );
			mp->id = (uint16_t)j;
		}
		b2Array_Push( color->contactSims, sim );

		printf( "(" );
		gi( sim.contactId );
		gi( sim.encodedBodySimA );
		gi( sim.encodedBodySimB );
		gf( sim.invMassA );
		gf( sim.invIA );
		gf( sim.invMassB );
		gf( sim.invIB );
		gf( sim.friction );
		gf( sim.restitution );
		gf( sim.rollingResistance );
		gf( sim.tangentSpeed );
		gi( sim.simFlags );
		gf( m->normal.x );
		gf( m->normal.y );
		gf( m->rollingImpulse );
		printf( " (" );
		for ( int j = 0; j < m->pointCount; ++j )
		{
			b2ManifoldPoint* mp = m->points + j;
			printf( "(" );
			gf( mp->anchorA.x );
			gf( mp->anchorA.y );
			gf( mp->anchorB.x );
			gf( mp->anchorB.y );
			gf( mp->separation );
			gf( mp->normalImpulse );
			gf( mp->tangentImpulse );
			gf( mp->totalNormalImpulse );
			gf( mp->normalVelocity );
			printf( ")" );
		}
		printf( "))\n  " );
	}
	printf( "))\n" );

	color->overflowConstraints = calloc( CONTACT_COUNT, sizeof( b2ContactConstraint ) );

	b2PrepareContacts_Overflow( &ctx );
	dump( "prepare" );
	for ( int sub = 0; sub < 4; ++sub )
	{
		b2WarmStartContacts_Overflow( &ctx );
		dump( "warm-start" );
		b2PushContacts_Overflow( &ctx );
		dump( "push" );
		integratePositions( ctx.h );
		b2SolveContacts_Overflow( &ctx );
		dump( "relax" );
	}
	b2ApplyRestitution_Overflow( &ctx );
	dump( "restitution" );
	b2ApplyRestitution_Overflow( &ctx );
	dump( "restitution" );
	b2StoreImpulses_Overflow( &ctx );
	dump( "store" );

	free( color->overflowConstraints );
}

int main( void )
{
	// warm  propagate  restitutionThreshold  hitEventThreshold  contactSpeed  h
	// contactHertz  zeta  staticHertz  anchorScale  deltaScale  velocityScale
	runScene( 0, (Scene){ true, false, 1.0f, 1.0f, 3.0f, 1.0f / 240.0f, 30.0f, 10.0f, 60.0f, 1.0f, 1.0f, 1.0f } );
	runScene( 1, (Scene){ false, true, 0.5f, 0.25f, 0.5f, 1.0f / 120.0f, 15.0f, 2.0f, 30.0f, 0.5f, 1.0f, 1.0f } );
	// far from the origin: large anchors and deltas
	runScene( 2, (Scene){ true, true, 1.0f, 1.0f, 3.0f, 1.0f / 240.0f, 30.0f, 10.0f, 60.0f, 300.0f, 50.0f, 2.0f } );
	// zero softness (hertz 0): mass scale and impulse scale 0 for overlap
	runScene( 3, (Scene){ true, false, 2.0f, 0.5f, 100.0f, 1.0f / 60.0f, 0.0f, 1.0f, 0.0f, 1.0f, 1.0f, 3.0f } );
	return 0;
}
