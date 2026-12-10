// Golden data for src/mover-joint.lisp: b2PrepareMoverJoint,
// b2WarmStartMoverJoint, b2SolveMoverJoint and b2GetMoverJointForce on
// hand-built worlds. Format: see distance-joint-harness.h. MEMBER is
//   linearVelocity(2) maxVelocityForce(2) linearVelocityImpulse(2) indexA indexB
//   frameA(4) frameB(4) linearMass

#include "distance-joint-harness.h"

static void dumpMember( b2JointSim* js )
{
	b2MoverJoint* j = &js->moverJoint;
	pv( j->linearVelocity );
	pv( j->maxVelocityForce );
	pv( j->linearVelocityImpulse );
	gi( j->indexA );
	gi( j->indexB );
	pxf( j->frameA );
	pxf( j->frameB );
	gf( j->linearMass );
}

static void solve( b2JointSim* js, b2StepContext* context, bool useBias )
{
	(void)useBias;
	b2SolveMoverJoint( js, context );
}

static const jbJointFcns fcns = {
	b2PrepareMoverJoint, b2WarmStartMoverJoint, solve, b2GetMoverJointForce, NULL, dumpMember,
};

// FEATURES bits: 1 max force x > 0, 2 max force y > 0, 4 small maxima (clamping)
static void runCase( const char* name, int layout, int features, bool warm )
{
	jbBegin( 1.0f / 240.0f, warm );
	int idA, idB;
	jbMakePair( layout, &idA, &idB );
	b2JointSim js;
	jbInitBase( &js, b2_moverJoint, idA, idB );
	b2MoverJoint* j = &js.moverJoint;
	float scale = ( features & 4 ) ? 2.0f : 2000.0f;
	j->linearVelocity = randomVec( 3.0f );
	j->maxVelocityForce.x = ( features & 1 ) ? gfrand( 0.1f, 1.0f ) * scale : 0.0f;
	j->maxVelocityForce.y = ( features & 2 ) ? gfrand( 0.1f, 1.0f ) * scale : 0.0f;
	j->linearVelocityImpulse = randomVec( 0.05f );
	jbRun( name, ":mover", &js, &fcns );
	jbEnd();
}

int main( void )
{
	char name[64];
	for ( int layout = 0; layout < PAIR_COUNT; ++layout )
	{
		for ( int features = 0; features < 8; ++features )
		{
			int warm = ( layout + features ) % 2;
			snprintf( name, sizeof name, "l%d-f%d-w%d", layout, features, warm );
			runCase( name, layout, features, warm );
		}
	}
	return 0;
}
