// Golden data for src/motion-lock-joint.lisp: b2PrepareMotionLockJoint,
// b2WarmStartMotionLockJoint, b2SolveMotionLockJoint and
// b2GetMotionLockJointForce on hand-built worlds. Format: see
// distance-joint-harness.h. MEMBER is
//   linearImpulse(2) indexA indexB frameA(4) frameB(4) separation(2)
//   lockLinear[0] lockLinear[1] diagonal

#include "distance-joint-harness.h"

static void dumpMember( b2JointSim* js )
{
	b2MotionLockJoint* j = &js->motionLockJoint;
	pv( j->linearImpulse );
	gi( j->indexA );
	gi( j->indexB );
	pxf( j->frameA );
	pxf( j->frameB );
	pv( j->separation );
	gb( j->lockLinear[0] );
	gb( j->lockLinear[1] );
	gb( j->diagonal );
}

static const jbJointFcns fcns = {
	b2PrepareMotionLockJoint, b2WarmStartMotionLockJoint, b2SolveMotionLockJoint, b2GetMotionLockJointForce, NULL,
	dumpMember,
};

// LOCKS bits: 1 lock x, 2 lock y. ANCHOR_AT_CENTER_B: frame B at B's center of mass.
static void runCase( const char* name, int layout, int locks, bool warm, bool anchorAtCenterB )
{
	jbBegin( 1.0f / 240.0f, warm );
	int idA, idB;
	jbMakePair( layout, &idA, &idB );
	b2JointSim js;
	jbInitBase( &js, b2_motionLockJoint, idA, idB );
	if ( anchorAtCenterB )
	{
		b2Body* bodyB = b2Array_Get( g_w->bodies, idB );
		js.localFrameB.p = b2GetBodySim( g_w, bodyB )->localCenter;
	}
	b2MotionLockJoint* j = &js.motionLockJoint;
	j->linearImpulse = randomVec( 0.3f );
	j->lockLinear[0] = ( locks & 1 ) != 0;
	j->lockLinear[1] = ( locks & 2 ) != 0;
	jbRun( name, ":motion-lock", &js, &fcns );
	jbEnd();
}

int main( void )
{
	char name[64];
	for ( int layout = 0; layout < PAIR_COUNT; ++layout )
	{
		for ( int locks = 0; locks < 4; ++locks )
		{
			for ( int variant = 0; variant < 3; ++variant )
			{
				bool warm = variant != 1;
				bool atCenter = variant == 2;
				snprintf( name, sizeof name, "l%d-k%d-v%d", layout, locks, variant );
				runCase( name, layout, locks, warm, atCenter );
			}
		}
	}
	return 0;
}
