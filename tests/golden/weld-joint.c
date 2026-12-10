// Golden data for src/weld-joint.lisp: b2PrepareWeldJoint, b2WarmStartWeldJoint,
// b2SolveWeldJoint, b2GetWeldJointForce and b2GetWeldJointTorque on hand-built
// worlds. Format: see distance-joint-harness.h. MEMBER is
//   linearHertz linearDampingRatio angularHertz angularDampingRatio
//   linearSpring(3) angularSpring(3) linearImpulse(2) angularImpulse
//   indexA indexB frameA(4) frameB(4) deltaCenter(2) axialMass

#include "distance-joint-harness.h"

static void dumpMember( b2JointSim* js )
{
	b2WeldJoint* j = &js->weldJoint;
	gf( j->linearHertz );
	gf( j->linearDampingRatio );
	gf( j->angularHertz );
	gf( j->angularDampingRatio );
	psoft( j->linearSpring );
	psoft( j->angularSpring );
	pv( j->linearImpulse );
	gf( j->angularImpulse );
	gi( j->indexA );
	gi( j->indexB );
	pxf( j->frameA );
	pxf( j->frameB );
	pv( j->deltaCenter );
	gf( j->axialMass );
}

static const jbJointFcns fcns = {
	b2PrepareWeldJoint, b2WarmStartWeldJoint, b2SolveWeldJoint, b2GetWeldJointForce, b2GetWeldJointTorque, dumpMember,
};

// FEATURES bits: 1 linear hertz > 0, 2 angular hertz > 0
static void runCase( const char* name, int layout, int features, bool warm )
{
	jbBegin( 1.0f / 240.0f, warm );
	int idA, idB;
	jbMakePair( layout, &idA, &idB );
	b2JointSim js;
	jbInitBase( &js, b2_weldJoint, idA, idB );
	b2WeldJoint* j = &js.weldJoint;
	j->linearHertz = ( features & 1 ) ? gfrand( 0.5f, 20.0f ) : 0.0f;
	j->linearDampingRatio = gfrand( 0.0f, 2.0f );
	j->angularHertz = ( features & 2 ) ? gfrand( 0.5f, 20.0f ) : 0.0f;
	j->angularDampingRatio = gfrand( 0.0f, 2.0f );
	j->linearImpulse = randomVec( 0.5f );
	j->angularImpulse = gfrand( -0.5f, 0.5f );
	jbRun( name, ":weld", &js, &fcns );
	jbEnd();
}

int main( void )
{
	char name[64];
	for ( int layout = 0; layout < PAIR_COUNT; ++layout )
	{
		for ( int features = 0; features < 4; ++features )
		{
			for ( int warm = 0; warm < 2; ++warm )
			{
				snprintf( name, sizeof name, "l%d-f%d-w%d", layout, features, warm );
				runCase( name, layout, features, warm );
			}
		}
	}
	return 0;
}
