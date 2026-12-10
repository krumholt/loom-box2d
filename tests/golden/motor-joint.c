// Golden data for src/motor-joint.lisp: b2PrepareMotorJoint,
// b2WarmStartMotorJoint, b2SolveMotorJoint, b2GetMotorJointForce and
// b2GetMotorJointTorque on hand-built worlds. Format: see
// distance-joint-harness.h. MEMBER is
//   linearVelocity(2) maxVelocityForce angularVelocity maxVelocityTorque
//   linearHertz linearDampingRatio maxSpringForce angularHertz
//   angularDampingRatio maxSpringTorque linearVelocityImpulse(2)
//   angularVelocityImpulse linearSpringImpulse(2) angularSpringImpulse
//   linearSpring(3) angularSpring(3) indexA indexB frameA(4) frameB(4)
//   deltaCenter(2) linearMass(cx.x cx.y cy.x cy.y) angularMass

#include "distance-joint-harness.h"

static void dumpMember( b2JointSim* js )
{
	b2MotorJoint* j = &js->motorJoint;
	pv( j->linearVelocity );
	gf( j->maxVelocityForce );
	gf( j->angularVelocity );
	gf( j->maxVelocityTorque );
	gf( j->linearHertz );
	gf( j->linearDampingRatio );
	gf( j->maxSpringForce );
	gf( j->angularHertz );
	gf( j->angularDampingRatio );
	gf( j->maxSpringTorque );
	pv( j->linearVelocityImpulse );
	gf( j->angularVelocityImpulse );
	pv( j->linearSpringImpulse );
	gf( j->angularSpringImpulse );
	psoft( j->linearSpring );
	psoft( j->angularSpring );
	gi( j->indexA );
	gi( j->indexB );
	pxf( j->frameA );
	pxf( j->frameB );
	pv( j->deltaCenter );
	pv( j->linearMass.cx );
	pv( j->linearMass.cy );
	gf( j->angularMass );
}

static void solve( b2JointSim* js, b2StepContext* context, bool useBias )
{
	(void)useBias;
	b2SolveMotorJoint( js, context );
}

static const jbJointFcns fcns = {
	b2PrepareMotorJoint, b2WarmStartMotorJoint, solve, b2GetMotorJointForce, b2GetMotorJointTorque, dumpMember,
};

// FEATURES bits: 1 maxSpringForce > 0, 2 linearHertz > 0, 4 maxVelocityForce > 0,
// 8 maxSpringTorque > 0, 16 angularHertz > 0, 32 maxVelocityTorque > 0, 64 small maxima (clamping)
static void runCase( const char* name, int layout, int features, bool warm )
{
	jbBegin( 1.0f / 240.0f, warm );
	int idA, idB;
	jbMakePair( layout, &idA, &idB );
	b2JointSim js;
	jbInitBase( &js, b2_motorJoint, idA, idB );
	b2MotorJoint* j = &js.motorJoint;
	float scale = ( features & 64 ) ? 1.0f : 5000.0f;
	j->linearVelocity = randomVec( 2.0f );
	j->maxVelocityForce = ( features & 4 ) ? gfrand( 0.1f, 1.0f ) * scale : 0.0f;
	j->angularVelocity = gfrand( -2.0f, 2.0f );
	j->maxVelocityTorque = ( features & 32 ) ? gfrand( 0.1f, 1.0f ) * scale : 0.0f;
	j->linearHertz = ( features & 2 ) ? gfrand( 0.5f, 10.0f ) : 0.0f;
	j->linearDampingRatio = gfrand( 0.0f, 2.0f );
	j->maxSpringForce = ( features & 1 ) ? gfrand( 0.1f, 1.0f ) * scale : 0.0f;
	j->angularHertz = ( features & 16 ) ? gfrand( 0.5f, 10.0f ) : 0.0f;
	j->angularDampingRatio = gfrand( 0.0f, 2.0f );
	j->maxSpringTorque = ( features & 8 ) ? gfrand( 0.1f, 1.0f ) * scale : 0.0f;
	j->linearVelocityImpulse = randomVec( 0.05f );
	j->angularVelocityImpulse = gfrand( -0.05f, 0.05f );
	j->linearSpringImpulse = randomVec( 0.05f );
	j->angularSpringImpulse = gfrand( -0.05f, 0.05f );
	jbRun( name, ":motor", &js, &fcns );
	jbEnd();
}

int main( void )
{
	char name[64];
	for ( int features = 0; features < 128; ++features )
	{
		int layout = features % PAIR_COUNT;
		int warm = ( features / 7 ) % 2;
		snprintf( name, sizeof name, "f%d-l%d-w%d", features, layout, warm );
		runCase( name, layout, features, warm );
	}
	return 0;
}
