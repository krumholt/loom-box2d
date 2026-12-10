// Golden data for src/distance-joint.lisp: b2PrepareDistanceJoint,
// b2WarmStartDistanceJoint, b2SolveDistanceJoint and b2GetDistanceJointForce on
// hand-built worlds. Format: see distance-joint-harness.h. MEMBER is
//   length hertz dampingRatio lowerSpringForce upperSpringForce minLength
//   maxLength maxMotorForce motorSpeed impulse lowerImpulse upperImpulse
//   motorImpulse indexA indexB anchorA anchorB deltaCenter distanceSoftness(3)
//   axialMass enableSpring enableLimit enableMotor

#include "distance-joint-harness.h"

#include <float.h>

static void dumpMember( b2JointSim* js )
{
	b2DistanceJoint* j = &js->distanceJoint;
	gf( j->length );
	gf( j->hertz );
	gf( j->dampingRatio );
	gf( j->lowerSpringForce );
	gf( j->upperSpringForce );
	gf( j->minLength );
	gf( j->maxLength );
	gf( j->maxMotorForce );
	gf( j->motorSpeed );
	gf( j->impulse );
	gf( j->lowerImpulse );
	gf( j->upperImpulse );
	gf( j->motorImpulse );
	gi( j->indexA );
	gi( j->indexB );
	pv( j->anchorA );
	pv( j->anchorB );
	pv( j->deltaCenter );
	psoft( j->distanceSoftness );
	gf( j->axialMass );
	gb( j->enableSpring );
	gb( j->enableLimit );
	gb( j->enableMotor );
}

static const jbJointFcns fcns = {
	b2PrepareDistanceJoint, b2WarmStartDistanceJoint, b2SolveDistanceJoint, b2GetDistanceJointForce, NULL, dumpMember,
};

enum
{
	LIMIT_INSIDE,
	LIMIT_BELOW, // current length below min (lower limit violated)
	LIMIT_ABOVE, // current length above max (upper limit violated)
	LIMIT_EQUAL, // min = max
	LIMIT_AT,	 // min = current length
	LIMIT_MODES
};

// One case. FEATURES bits: 1 spring, 2 limit, 4 motor, 8 hertz > 0.
static void runCase( const char* name, int layout, int features, int limitMode, bool warm, bool zeroLength,
					 bool tightSpringRange )
{
	jbBegin( 1.0f / 240.0f, warm );
	int idA, idB;
	if ( zeroLength )
	{
		jbAddBody( K_DYNAMIC, (b2Pos){ 0.0, 0.0 } );
		idA = jbAddBody( layout == PAIR_STATIC_DYN ? K_STATIC : K_DYNAMIC, (b2Pos){ 0.0, 0.0 } );
		idB = jbAddClone( layout == PAIR_DYN_STATIC ? K_STATIC : K_DYNAMIC, idA );
	}
	else
	{
		jbMakePair( layout, &idA, &idB );
	}

	b2JointSim js;
	jbInitBase( &js, b2_distanceJoint, idA, idB );
	if ( zeroLength )
	{
		js.localFrameB = js.localFrameA;
	}

	b2Pos pA = jbWorldPoint( idA, js.localFrameA.p );
	b2Pos pB = jbWorldPoint( idB, js.localFrameB.p );
	float current = (float)sqrt( ( pB.x - pA.x ) * ( pB.x - pA.x ) + ( pB.y - pA.y ) * ( pB.y - pA.y ) );

	b2DistanceJoint* j = &js.distanceJoint;
	j->length = b2MaxFloat( current + gfrand( -0.3f, 0.3f ), 0.005f );
	j->hertz = ( features & 8 ) ? gfrand( 0.5f, 10.0f ) : 0.0f;
	j->dampingRatio = gfrand( 0.0f, 2.0f );
	if ( tightSpringRange )
	{
		j->lowerSpringForce = -gfrand( 0.5f, 20.0f );
		j->upperSpringForce = gfrand( 0.5f, 20.0f );
	}
	else
	{
		j->lowerSpringForce = -FLT_MAX;
		j->upperSpringForce = FLT_MAX;
	}
	switch ( limitMode )
	{
		case LIMIT_INSIDE:
			j->minLength = b2MaxFloat( current - 0.5f, 0.005f );
			j->maxLength = current + 0.5f;
			break;
		case LIMIT_BELOW:
			j->minLength = current + 0.2f;
			j->maxLength = current + 1.0f;
			break;
		case LIMIT_ABOVE:
			j->minLength = b2MaxFloat( current - 1.0f, 0.005f );
			j->maxLength = b2MaxFloat( current - 0.2f, 0.006f );
			break;
		case LIMIT_EQUAL:
			j->minLength = current + gfrand( -0.1f, 0.1f );
			j->maxLength = j->minLength;
			break;
		default:
			j->minLength = current;
			j->maxLength = current + 1.0f;
			break;
	}
	j->maxMotorForce = gfrand( 0.0f, 50.0f );
	j->motorSpeed = gfrand( -2.0f, 2.0f );
	// impulses left from a previous step
	j->impulse = gfrand( -0.5f, 0.5f );
	j->lowerImpulse = gfrand( 0.0f, 0.5f );
	j->upperImpulse = gfrand( 0.0f, 0.5f );
	j->motorImpulse = gfrand( -0.5f, 0.5f );
	j->enableSpring = ( features & 1 ) != 0;
	j->enableLimit = ( features & 2 ) != 0;
	j->enableMotor = ( features & 4 ) != 0;

	jbRun( name, ":distance", &js, &fcns );
	jbEnd();
}

int main( void )
{
	char name[64];
	int n = 0;
	// every feature combination, warm starting on and off, cycling layouts and limit modes
	for ( int warm = 0; warm < 2; ++warm )
	{
		for ( int features = 0; features < 16; ++features )
		{
			int layout = ( features + warm * 3 ) % PAIR_COUNT;
			int limitMode = ( features + warm ) % LIMIT_MODES;
			snprintf( name, sizeof name, "f%d-w%d-l%d-m%d", features, warm, layout, limitMode );
			runCase( name, layout, features, limitMode, warm, false, ( features & 1 ) && warm );
			n += 1;
		}
	}
	// every limit mode with spring + limit (+ motor), on every layout
	for ( int layout = 0; layout < PAIR_COUNT; ++layout )
	{
		for ( int limitMode = 0; limitMode < LIMIT_MODES; ++limitMode )
		{
			int features = 1 | 2 | 8 | ( ( layout + limitMode ) % 2 ) * 4;
			snprintf( name, sizeof name, "limit-l%d-m%d", layout, limitMode );
			runCase( name, layout, features, limitMode, true, false, layout % 2 == 0 );
		}
	}
	// rigid with limits disabled and enabled at min = max, on every layout
	for ( int layout = 0; layout < PAIR_COUNT; ++layout )
	{
		snprintf( name, sizeof name, "rigid-l%d", layout );
		runCase( name, layout, 2, LIMIT_EQUAL, true, false, false );
	}
	// zero length: coincident anchors
	runCase( "zero-dyn-dyn-rigid", PAIR_DYN_DYN, 0, LIMIT_INSIDE, true, true, false );
	runCase( "zero-dyn-dyn-soft", PAIR_DYN_DYN, 1 | 2 | 4 | 8, LIMIT_INSIDE, true, true, true );
	runCase( "zero-dyn-static", PAIR_DYN_STATIC, 1 | 8, LIMIT_INSIDE, false, true, false );
	runCase( "zero-static-dyn", PAIR_STATIC_DYN, 0, LIMIT_INSIDE, true, true, false );
	(void)n;
	return 0;
}
