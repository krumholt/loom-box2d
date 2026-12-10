// Golden data for src/pogo-joint.lisp: b2PreparePogoJoint, b2WarmStartPogoJoint,
// b2SolvePogoJoint and b2GetPogoJointForce on hand-built worlds. Format: see
// distance-joint-harness.h. MEMBER is
//   normal(2) restLength hertz dampingRatio maxTensionForce maxCompressionForce
//   impulse indexA indexB frameA(4) frameB(4) deltaCenter(2) linearMass velocity

#include "distance-joint-harness.h"

static void dumpMember( b2JointSim* js )
{
	b2PogoJoint* j = &js->pogoJoint;
	pv( j->normal );
	gf( j->restLength );
	gf( j->hertz );
	gf( j->dampingRatio );
	gf( j->maxTensionForce );
	gf( j->maxCompressionForce );
	gf( j->impulse );
	gi( j->indexA );
	gi( j->indexB );
	pxf( j->frameA );
	pxf( j->frameB );
	pv( j->deltaCenter );
	gf( j->linearMass );
	gf( j->velocity );
}

static const jbJointFcns fcns = {
	b2PreparePogoJoint, b2WarmStartPogoJoint, b2SolvePogoJoint, b2GetPogoJointForce, NULL, dumpMember,
};

// FEATURES bits: 1 hertz > 0, 2 small force limits (clamping)
static void runCase( const char* name, int layout, int features, bool warm )
{
	jbBegin( 1.0f / 240.0f, warm );
	int idA, idB;
	jbMakePair( layout, &idA, &idB );
	b2JointSim js;
	jbInitBase( &js, b2_pogoJoint, idA, idB );
	b2PogoJoint* j = &js.pogoJoint;
	j->normal = b2Rot_GetXAxis( randomRot( 3.0f ) );
	j->restLength = gfrand( 0.0f, 2.0f );
	j->hertz = ( features & 1 ) ? gfrand( 0.5f, 10.0f ) : 0.0f;
	j->dampingRatio = gfrand( 0.0f, 2.0f );
	float scale = ( features & 2 ) ? 1.0f : 10000.0f;
	j->maxTensionForce = gfrand( 0.0f, 1.0f ) * scale;
	j->maxCompressionForce = gfrand( 0.0f, 1.0f ) * scale;
	j->impulse = gfrand( -0.2f, 0.2f );
	j->velocity = gfrand( -1.0f, 1.0f );
	jbRun( name, ":pogo", &js, &fcns );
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
