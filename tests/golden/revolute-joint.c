// Golden data for the solver functions of src/revolute-joint.lisp:
// b2PrepareRevoluteJoint, b2WarmStartRevoluteJoint, b2SolveRevoluteJoint,
// b2GetRevoluteJointForce / Torque, on hand-built worlds of two bodies.
//
// Every case makes a fresh world with two bodies (body ids 0 and 1, created in
// that order), overwrites their sims and states with random values, builds a
// joint sim by hand and runs prepare, warm start, solve(useBias = true) x3,
// solve(useBias = false) x2 on a hand-made step context. It prints
//   (case INDEX CONFIG (H INV-H WARM) BODY-A BODY-B BASE MEMBER
//     ((OP STATE-A STATE-B MEMBER) ...) (FX FY TORQUE) BASE-AFTER)
// OP: prepare | warm | solve-t | solve-nil
// BODY: (setIndex localIndex type px py qc qs cx cy lcx lcy invMass invInertia STATE)
// STATE: (vx vy w flags dpx dpy qc qs) of the body's awake state, or nil
// BASE: (lfa.px lfa.py lfa.c lfa.s lfb.px lfb.py lfb.c lfb.s invMassA invMassB invIA invIB
//        softness.biasRate softness.massScale softness.impulseScale)
// MEMBER: b2RevoluteJoint in declaration order (see dumpMember).

#include "body.h"
#include "joint.h"
#include "physics_world.h"
#include "solver.h"
#include "solver_set.h"

#include "box2d/box2d.h"
#include "box2d/math_functions.h"

#include "golden.h"

#include <string.h>

static void pv( b2Vec2 v )
{
	gf( v.x );
	gf( v.y );
}

static void pxf( b2Transform t )
{
	pv( t.p );
	gf( t.q.c );
	gf( t.q.s );
}

static void psoft( b2Softness s )
{
	gf( s.biasRate );
	gf( s.massScale );
	gf( s.impulseScale );
}

static void dumpState( b2World* w, int bodyId )
{
	b2Body* b = b2Array_Get( w->bodies, bodyId );
	if ( b->setIndex != b2_awakeSet )
	{
		printf( " nil" );
		return;
	}
	b2SolverSet* set = b2Array_Get( w->solverSets, b2_awakeSet );
	b2BodyState* s = set->bodyStates.data + b->localIndex;
	printf( " (" );
	pv( s->linearVelocity );
	gf( s->angularVelocity );
	gi( s->flags );
	pv( s->deltaPosition );
	gf( s->deltaRotation.c );
	gf( s->deltaRotation.s );
	printf( ")" );
}

static void dumpBody( b2World* w, int bodyId )
{
	b2Body* b = b2Array_Get( w->bodies, bodyId );
	b2BodySim* s = b2GetBodySim( w, b );
	printf( " (" );
	gi( b->setIndex );
	gi( b->localIndex );
	gi( b->type );
	gd( s->transform.p.x );
	gd( s->transform.p.y );
	gf( s->transform.q.c );
	gf( s->transform.q.s );
	gd( s->center.x );
	gd( s->center.y );
	pv( s->localCenter );
	gf( s->invMass );
	gf( s->invInertia );
	dumpState( w, bodyId );
	printf( ")" );
}

static void dumpBase( b2JointSim* js )
{
	printf( " (" );
	pxf( js->localFrameA );
	pxf( js->localFrameB );
	gf( js->invMassA );
	gf( js->invMassB );
	gf( js->invIA );
	gf( js->invIB );
	psoft( js->constraintSoftness );
	printf( ")" );
}

static void dumpMember( b2JointSim* js )
{
	b2RevoluteJoint* j = &js->revoluteJoint;
	printf( " (" );
	pv( j->linearImpulse );
	gf( j->springImpulse );
	gf( j->motorImpulse );
	gf( j->lowerImpulse );
	gf( j->upperImpulse );
	gf( j->hertz );
	gf( j->dampingRatio );
	gf( j->maxSpringTorque );
	gf( j->targetAngle );
	gf( j->maxMotorTorque );
	gf( j->motorSpeed );
	gf( j->lowerAngle );
	gf( j->upperAngle );
	gi( j->indexA );
	gi( j->indexB );
	pxf( j->frameA );
	pxf( j->frameB );
	pv( j->deltaCenter );
	gf( j->axialMass );
	psoft( j->springSoftness );
	gb( j->enableSpring );
	gb( j->enableMotor );
	gb( j->enableLimit );
	printf( ")" );
}

enum
{
	DYN,
	DYNFIX, // dynamic with zero inverse inertia
	STATIC,
	KIN
};

static const int g_configs[][2] = {
	{ DYN, DYN }, { DYN, STATIC }, { STATIC, DYN }, { DYNFIX, STATIC }, { DYNFIX, DYNFIX }, { KIN, DYN }, { DYN, DYNFIX },
};
#define CONFIG_COUNT ( (int)( sizeof g_configs / sizeof g_configs[0] ) )

static float bigOrSmall( void )
{
	return ( ( grand() >> 16 ) & 1 ) ? 1.0e8f : gfrand( 0.0f, 3.0f );
}

static b2BodyId makeBody( b2WorldId worldId, int kind, double baseX, double baseY )
{
	b2BodyDef def = b2DefaultBodyDef();
	def.type = kind == STATIC ? b2_staticBody : ( kind == KIN ? b2_kinematicBody : b2_dynamicBody );
	def.position = (b2Pos){ baseX, baseY };
	b2BodyId id = b2CreateBody( worldId, &def );

	b2World* w = b2GetWorldFromId( worldId );
	b2Body* b = b2GetBodyFullId( w, id );
	b2BodySim* s = b2GetBodySim( w, b );
	s->transform.p = (b2Pos){ baseX + gfrand( -3.0f, 3.0f ), baseY + gfrand( -3.0f, 3.0f ) };
	s->transform.q = b2MakeRot( gfrand( -3.1f, 3.1f ) );
	s->localCenter = (b2Vec2){ gfrand( -0.5f, 0.5f ), gfrand( -0.5f, 0.5f ) };
	b2Vec2 rc = b2RotateVector( s->transform.q, s->localCenter );
	s->center = (b2Pos){ s->transform.p.x + rc.x, s->transform.p.y + rc.y };
	if ( kind == DYN || kind == DYNFIX )
	{
		s->invMass = gfrand( 0.1f, 2.0f );
		s->invInertia = kind == DYNFIX ? 0.0f : gfrand( 0.1f, 3.0f );
	}
	else
	{
		s->invMass = 0.0f;
		s->invInertia = 0.0f;
	}

	b2BodyState* st = b2GetBodyState( w, b );
	if ( st != NULL )
	{
		st->linearVelocity = (b2Vec2){ gfrand( -2.0f, 2.0f ), gfrand( -2.0f, 2.0f ) };
		st->angularVelocity = gfrand( -3.0f, 3.0f );
		st->deltaPosition = (b2Vec2){ gfrand( -0.1f, 0.1f ), gfrand( -0.1f, 0.1f ) };
		st->deltaRotation = b2MakeRot( gfrand( -0.3f, 0.3f ) );
	}
	return id;
}

static void dumpStep( b2World* w, const char* op, b2JointSim* js )
{
	printf( "\n  (%s", op );
	dumpState( w, 0 );
	dumpState( w, 1 );
	dumpMember( js );
	printf( ")" );
}

static b2StepContext g_context;
static b2JointSim g_joint;

static b2Rot stateRot( b2World* w, int bodyId )
{
	b2Body* b = b2Array_Get( w->bodies, bodyId );
	if ( b->setIndex != b2_awakeSet )
	{
		return b2Rot_identity;
	}
	b2SolverSet* set = b2Array_Get( w->solverSets, b2_awakeSet );
	return set->bodyStates.data[b->localIndex].deltaRotation;
}

int main( void )
{
	const int caseCount = 168;
	for ( int index = 0; index < caseCount; ++index )
	{
		int config = index % CONFIG_COUNT;
		int springMode = ( grand() >> 16 ) % 3; // off, on, on with hertz 0
		int limitMode = ( grand() >> 16 ) % 7;  // off, inside, near, below, above, at lower, wide
		int motor = ( grand() >> 16 ) & 1;
		int warm = ( grand() >> 16 ) & 1;
		int far = ( grand() >> 16 ) & 1;

		b2WorldDef wd = b2DefaultWorldDef();
		b2WorldId worldId = b2CreateWorld( &wd );
		b2World* w = b2GetWorldFromId( worldId );

		double baseX = far ? 1.0e6 + gfrand( -100.0f, 100.0f ) : gfrand( -5.0f, 5.0f );
		double baseY = far ? -3.0e5 + gfrand( -100.0f, 100.0f ) : gfrand( -5.0f, 5.0f );
		b2BodyId idA = makeBody( worldId, g_configs[config][0], baseX, baseY );
		b2BodyId idB = makeBody( worldId, g_configs[config][1], baseX, baseY );

		float h = gfrand( 1.0f / 600.0f, 1.0f / 60.0f );
		memset( &g_context, 0, sizeof g_context );
		g_context.world = w;
		g_context.h = h;
		g_context.inv_h = 1.0f / h;
		g_context.enableWarmStarting = warm;
		g_context.states = b2Array_Get( w->solverSets, b2_awakeSet )->bodyStates.data;
		w->inv_h = g_context.inv_h;

		b2JointSim* js = &g_joint;
		memset( js, 0, sizeof *js );
		js->type = b2_revoluteJoint;
		js->bodyIdA = idA.index1 - 1;
		js->bodyIdB = idB.index1 - 1;
		js->localFrameA = (b2Transform){ { gfrand( -1.0f, 1.0f ), gfrand( -1.0f, 1.0f ) }, b2MakeRot( gfrand( -3.0f, 3.0f ) ) };
		js->localFrameB = (b2Transform){ { gfrand( -1.0f, 1.0f ), gfrand( -1.0f, 1.0f ) }, b2MakeRot( gfrand( -3.0f, 3.0f ) ) };
		js->constraintSoftness = b2MakeSoft( gfrand( 10.0f, 120.0f ), gfrand( 0.0f, 5.0f ), h );

		b2RevoluteJoint* j = &js->revoluteJoint;
		j->linearImpulse = (b2Vec2){ gfrand( -1.0f, 1.0f ), gfrand( -1.0f, 1.0f ) };
		j->springImpulse = gfrand( -1.0f, 1.0f );
		j->motorImpulse = gfrand( -1.0f, 1.0f );
		j->lowerImpulse = gfrand( 0.0f, 1.0f );
		j->upperImpulse = gfrand( 0.0f, 1.0f );
		j->enableSpring = springMode != 0;
		j->hertz = springMode == 2 ? 0.0f : gfrand( 0.5f, 15.0f );
		j->dampingRatio = gfrand( 0.0f, 2.0f );
		j->maxSpringTorque = bigOrSmall();
		j->targetAngle = gfrand( -3.5f, 3.5f );
		j->enableMotor = motor;
		j->motorSpeed = gfrand( -4.0f, 4.0f );
		j->maxMotorTorque = bigOrSmall();
		j->enableLimit = limitMode != 0;
		j->indexA = 7; // garbage, overwritten by prepare
		j->indexB = 9;

		// The joint angle the solver will see (deltas do not change during these calls)
		b2Body* bodyA = b2Array_Get( w->bodies, js->bodyIdA );
		b2Body* bodyB = b2Array_Get( w->bodies, js->bodyIdB );
		b2Rot fqA = b2MulRot( b2GetBodySim( w, bodyA )->transform.q, js->localFrameA.q );
		b2Rot fqB = b2MulRot( b2GetBodySim( w, bodyB )->transform.q, js->localFrameB.q );
		b2Rot qA = b2MulRot( stateRot( w, js->bodyIdA ), fqA );
		b2Rot qB = b2MulRot( stateRot( w, js->bodyIdB ), fqB );
		float a = b2Rot_GetAngle( b2InvMulRot( qA, qB ) );
		switch ( limitMode )
		{
			case 0:
				j->lowerAngle = a - 1.0f;
				j->upperAngle = a + 1.0f;
				break;
			case 1:
				j->lowerAngle = a - 0.5f;
				j->upperAngle = a + 0.5f;
				break;
			case 2:
				j->lowerAngle = a - 0.05f;
				j->upperAngle = a + 1.0f;
				break;
			case 3:
				j->lowerAngle = a + 0.1f;
				j->upperAngle = a + 0.6f;
				break;
			case 4:
				j->lowerAngle = a - 0.6f;
				j->upperAngle = a - 0.1f;
				break;
			case 5:
				j->lowerAngle = a;
				j->upperAngle = a + 0.3f;
				break;
			default:
				j->lowerAngle = a - 1.5f;
				j->upperAngle = a + 2.0f;
				break;
		}

		printf( "(case %d %d (", index, config );
		gf( g_context.h );
		gf( g_context.inv_h );
		gb( warm );
		printf( ")" );
		dumpBody( w, 0 );
		dumpBody( w, 1 );
		dumpBase( js );
		dumpMember( js );
		printf( "\n (" );

		b2PrepareRevoluteJoint( js, &g_context );
		dumpStep( w, "prepare", js );
		b2WarmStartRevoluteJoint( js, &g_context );
		dumpStep( w, "warm", js );
		for ( int i = 0; i < 3; ++i )
		{
			b2SolveRevoluteJoint( js, &g_context, true );
			dumpStep( w, "solve-t", js );
		}
		for ( int i = 0; i < 2; ++i )
		{
			b2SolveRevoluteJoint( js, &g_context, false );
			dumpStep( w, "solve-nil", js );
		}
		printf( ")\n (" );
		b2Vec2 force = b2GetRevoluteJointForce( w, js );
		pv( force );
		gf( b2GetRevoluteJointTorque( w, js ) );
		printf( ")" );
		dumpBase( js );
		printf( ")\n" );

		b2DestroyWorld( worldId );
	}
	return 0;
}
