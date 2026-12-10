// Shared harness for the golden programs of the distance, weld, motor,
// motion-lock, pogo and mover joints (distance-joint.c, weld-joint.c, ...).
//
// Each case builds a fresh world with a few bodies made by b2CreateBody, then
// overwrites their body sims (transform, center, local center, inverse mass and
// inertia) and awake body states with generated values, hand-builds a
// b2JointSim (not created through b2CreateJoint) and runs the joint's solver
// functions with a hand-made b2StepContext, dumping after every call.
//
// Output, one form per case:
//   (case NAME TYPE (H INV-H WARM) (BODY...) (BASE...) (MEMBER...) (STEP...))
//   BODY   (setIndex localIndex px py c s cx cy lcx lcy invMass invInertia STATE)
//          STATE: (vx vy w flags dpx dpy dqc dqs) for awake bodies, else nil
//   BASE   (bodyIdA bodyIdB lfA.px lfA.py lfA.c lfA.s lfB.px lfB.py lfB.c lfB.s
//           softness.biasRate softness.massScale softness.impulseScale)
//   MEMBER the union member's fields in struct order (see each program's dumpMember)
//   STEP   (:prepare BASE4 MEMBER STATES) | (:warm ...) | (:solve USEBIAS ...)
//          | (:set-states STATES)   -- overwrite all awake states, then go on
//          | (:force fx fy) | (:torque t)
//   BASE4  (invMassA invMassB invIA invIB); STATES all awake states, flat
//
// The Lisp tests (tests/distance-joint.lisp, %JB-RUN-JOINT-GOLDEN) rebuild the
// same bodies with the data-model API and compare every dump bit for bit.
#pragma once

#include "body.h"
#include "core.h"
#include "joint.h"
#include "physics_world.h"
#include "solver.h"
#include "solver_set.h"

#include "box2d/box2d.h"
#include "box2d/math_functions.h"

#include "golden.h"

#include <stdbool.h>
#include <string.h>

enum
{
	K_STATIC,
	K_DYNAMIC,
	K_KINEMATIC,
	K_FIXED_ROTATION, // dynamic, inverse inertia 0
};

typedef void ( *jbDumpMemberFcn )( b2JointSim* js );

static b2WorldId g_world;
static b2World* g_w;
static b2BodyId g_bodies[8];
static int g_bodyCount;
static b2StepContext g_ctx;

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

static b2Rot randomRot( float range )
{
	return b2MakeRot( gfrand( -range, range ) );
}

static b2Vec2 randomVec( float range )
{
	b2Vec2 v = { gfrand( -range, range ), gfrand( -range, range ) };
	return v;
}

static void jbBegin( float h, bool warm )
{
	b2WorldDef def = b2DefaultWorldDef();
	g_world = b2CreateWorld( &def );
	g_w = b2GetWorldFromId( g_world );
	g_bodyCount = 0;
	memset( &g_ctx, 0, sizeof g_ctx );
	g_ctx.world = g_w;
	g_ctx.h = h;
	g_ctx.inv_h = h > 0.0f ? 1.0f / h : 0.0f;
	g_ctx.dt = h;
	g_ctx.inv_dt = g_ctx.inv_h;
	g_ctx.enableWarmStarting = warm;
	g_w->inv_h = g_ctx.inv_h;
}

static void jbEnd( void )
{
	b2DestroyWorld( g_world );
}

static b2BodyState* jbStates( void )
{
	b2SolverSet* awake = b2Array_Get( g_w->solverSets, b2_awakeSet );
	return awake->bodyStates.data;
}

static int jbAwakeCount( void )
{
	b2SolverSet* awake = b2Array_Get( g_w->solverSets, b2_awakeSet );
	return awake->bodyStates.count;
}

static void jbRandomState( b2BodyState* s )
{
	s->linearVelocity = randomVec( 4.0f );
	s->angularVelocity = gfrand( -3.0f, 3.0f );
	s->deltaPosition = randomVec( 0.05f );
	s->deltaRotation = randomRot( 0.08f );
}

// Add a body of KIND at OFFSET (plus a random position) with random mass data
// and, if awake, a random state. Returns the internal body id.
static int jbAddBody( int kind, b2Pos offset )
{
	b2BodyDef def = b2DefaultBodyDef();
	def.type = kind == K_STATIC ? b2_staticBody : ( kind == K_KINEMATIC ? b2_kinematicBody : b2_dynamicBody );
	b2BodyId id = b2CreateBody( g_world, &def );
	g_bodies[g_bodyCount++] = id;
	b2Body* body = b2GetBodyFullId( g_w, id );
	b2BodySim* sim = b2GetBodySim( g_w, body );
	b2Vec2 p = randomVec( 3.0f );
	sim->transform.p.x = offset.x + p.x;
	sim->transform.p.y = offset.y + p.y;
	sim->transform.q = randomRot( 3.0f );
	sim->localCenter = randomVec( 0.5f );
	sim->center = b2TransformWorldPoint( sim->transform, sim->localCenter );
	if ( kind == K_DYNAMIC || kind == K_FIXED_ROTATION )
	{
		sim->invMass = gfrand( 0.2f, 3.0f );
		sim->invInertia = kind == K_FIXED_ROTATION ? 0.0f : gfrand( 0.1f, 5.0f );
	}
	else
	{
		sim->invMass = 0.0f;
		sim->invInertia = 0.0f;
	}
	b2BodyState* state = b2GetBodyState( g_w, body );
	if ( state != NULL )
	{
		jbRandomState( state );
	}
	return body->id;
}

// Add a body that is an exact copy of body SRC's sim and state (for zero length cases).
static int jbAddClone( int kind, int src )
{
	int id = jbAddBody( kind, (b2Pos){ 0.0, 0.0 } );
	b2Body* body = b2Array_Get( g_w->bodies, id );
	b2Body* srcBody = b2Array_Get( g_w->bodies, src );
	b2BodySim* sim = b2GetBodySim( g_w, body );
	b2BodySim* srcSim = b2GetBodySim( g_w, srcBody );
	sim->transform = srcSim->transform;
	sim->center = srcSim->center;
	sim->localCenter = srcSim->localCenter;
	b2BodyState* state = b2GetBodyState( g_w, body );
	b2BodyState* srcState = b2GetBodyState( g_w, srcBody );
	if ( state != NULL && srcState != NULL )
	{
		state->deltaPosition = srcState->deltaPosition;
		state->deltaRotation = srcState->deltaRotation;
	}
	return id;
}

// The world anchor of local point P of body ID (approximately; for choosing lengths)
static b2Pos jbWorldPoint( int id, b2Vec2 p )
{
	b2Body* body = b2Array_Get( g_w->bodies, id );
	b2BodySim* sim = b2GetBodySim( g_w, body );
	return b2TransformWorldPoint( sim->transform, p );
}

static void jbDumpBodies( void )
{
	printf( " (" );
	for ( int i = 0; i < g_bodyCount; ++i )
	{
		b2Body* body = b2GetBodyFullId( g_w, g_bodies[i] );
		b2BodySim* sim = b2GetBodySim( g_w, body );
		printf( "(" );
		gi( body->setIndex );
		gi( body->localIndex );
		gd( sim->transform.p.x );
		gd( sim->transform.p.y );
		gf( sim->transform.q.c );
		gf( sim->transform.q.s );
		gd( sim->center.x );
		gd( sim->center.y );
		pv( sim->localCenter );
		gf( sim->invMass );
		gf( sim->invInertia );
		b2BodyState* s = b2GetBodyState( g_w, body );
		if ( s != NULL )
		{
			printf( " (" );
			pv( s->linearVelocity );
			gf( s->angularVelocity );
			gi( s->flags );
			pv( s->deltaPosition );
			gf( s->deltaRotation.c );
			gf( s->deltaRotation.s );
			printf( ")" );
		}
		else
		{
			printf( " nil" );
		}
		printf( ")" );
	}
	printf( ")" );
}

static void jbDumpStates( void )
{
	b2BodyState* states = jbStates();
	int n = jbAwakeCount();
	printf( " (" );
	for ( int i = 0; i < n; ++i )
	{
		b2BodyState* s = states + i;
		pv( s->linearVelocity );
		gf( s->angularVelocity );
		gi( s->flags );
		pv( s->deltaPosition );
		gf( s->deltaRotation.c );
		gf( s->deltaRotation.s );
	}
	printf( ")" );
}

static void jbDumpBase4( b2JointSim* js )
{
	printf( " (" );
	gf( js->invMassA );
	gf( js->invMassB );
	gf( js->invIA );
	gf( js->invIB );
	printf( ")" );
}

// Initialise the base of JS: type, bodies, random local frames, a constraint softness.
static void jbInitBase( b2JointSim* js, b2JointType type, int idA, int idB )
{
	memset( js, 0, sizeof *js );
	js->type = type;
	js->bodyIdA = idA;
	js->bodyIdB = idB;
	js->localFrameA.p = randomVec( 1.0f );
	js->localFrameA.q = randomRot( 3.0f );
	js->localFrameB.p = randomVec( 1.0f );
	js->localFrameB.q = randomRot( 3.0f );
	js->constraintHertz = 60.0f;
	js->constraintDampingRatio = gfrand( 0.0f, 5.0f );
	float hertz = b2MinFloat( js->constraintHertz, 0.25f * g_ctx.inv_h );
	js->constraintSoftness = b2MakeSoft( hertz, js->constraintDampingRatio, g_ctx.h );
}

static void jbDumpBase( b2JointSim* js )
{
	printf( " (" );
	gi( js->bodyIdA );
	gi( js->bodyIdB );
	pxf( js->localFrameA );
	pxf( js->localFrameB );
	psoft( js->constraintSoftness );
	printf( ")" );
}

static void jbStep( const char* op, b2JointSim* js, jbDumpMemberFcn dumpMember )
{
	printf( " (%s", op );
	jbDumpBase4( js );
	printf( " (" );
	dumpMember( js );
	printf( ")" );
	jbDumpStates();
	printf( ")" );
}

static void jbSetStates( void )
{
	b2BodyState* states = jbStates();
	int n = jbAwakeCount();
	for ( int i = 0; i < n; ++i )
	{
		jbRandomState( states + i );
	}
	printf( " (:set-states" );
	jbDumpStates();
	printf( ")" );
}

typedef struct
{
	void ( *prepare )( b2JointSim*, b2StepContext* );
	void ( *warmStart )( b2JointSim*, b2StepContext* );
	void ( *solve )( b2JointSim*, b2StepContext*, bool );
	b2Vec2 ( *force )( b2World*, b2JointSim* );
	float ( *torque )( b2World*, b2JointSim* );
	jbDumpMemberFcn dumpMember;
} jbJointFcns;

// Print the case header (everything but the steps), then run and dump the
// standard sequence: prepare, warm start, solve(true) x2, new states,
// solve(true), solve(false) x2, force, torque.
static void jbRun( const char* name, const char* type, b2JointSim* js, const jbJointFcns* f )
{
	g_ctx.states = jbStates();
	printf( "(case \"%s\" %s (", name, type );
	gf( g_ctx.h );
	gf( g_ctx.inv_h );
	gb( g_ctx.enableWarmStarting );
	printf( ")" );
	jbDumpBodies();
	jbDumpBase( js );
	printf( " (" );
	f->dumpMember( js );
	printf( ")" );

	printf( " (" );
	f->prepare( js, &g_ctx );
	jbStep( ":prepare", js, f->dumpMember );
	f->warmStart( js, &g_ctx );
	jbStep( ":warm", js, f->dumpMember );
	for ( int i = 0; i < 2; ++i )
	{
		f->solve( js, &g_ctx, true );
		jbStep( ":solve t", js, f->dumpMember );
	}
	jbSetStates();
	f->solve( js, &g_ctx, true );
	jbStep( ":solve t", js, f->dumpMember );
	for ( int i = 0; i < 2; ++i )
	{
		f->solve( js, &g_ctx, false );
		jbStep( ":solve nil", js, f->dumpMember );
	}
	if ( f->force != NULL )
	{
		b2Vec2 force = f->force( g_w, js );
		printf( " (:force" );
		pv( force );
		printf( ")" );
	}
	if ( f->torque != NULL )
	{
		printf( " (:torque" );
		gf( f->torque( g_w, js ) );
		printf( ")" );
	}
	printf( "))\n" );
}

// Body pair layouts shared by all joint programs. Creates the bodies and
// returns the ids of A and B through the pointers.
enum
{
	PAIR_DYN_DYN,
	PAIR_DYN_STATIC,
	PAIR_STATIC_DYN,
	PAIR_FIXED_DYN,
	PAIR_DYN_FIXED,
	PAIR_KIN_DYN,
	PAIR_FAR,
	PAIR_COUNT
};

static void jbMakePair( int layout, int* idA, int* idB )
{
	b2Pos origin = { 0.0, 0.0 };
	b2Pos far = { 1234567.25, -7654321.5 };
	// an extra awake body first, so the awake local indices are not 0 and 1
	jbAddBody( K_DYNAMIC, origin );
	switch ( layout )
	{
		case PAIR_DYN_DYN:
			*idA = jbAddBody( K_DYNAMIC, origin );
			*idB = jbAddBody( K_DYNAMIC, origin );
			break;
		case PAIR_DYN_STATIC:
			*idA = jbAddBody( K_DYNAMIC, origin );
			*idB = jbAddBody( K_STATIC, origin );
			break;
		case PAIR_STATIC_DYN:
			*idA = jbAddBody( K_STATIC, origin );
			*idB = jbAddBody( K_DYNAMIC, origin );
			break;
		case PAIR_FIXED_DYN:
			*idA = jbAddBody( K_FIXED_ROTATION, origin );
			*idB = jbAddBody( K_DYNAMIC, origin );
			break;
		case PAIR_DYN_FIXED:
			*idA = jbAddBody( K_DYNAMIC, origin );
			*idB = jbAddBody( K_FIXED_ROTATION, origin );
			break;
		case PAIR_KIN_DYN:
			*idA = jbAddBody( K_KINEMATIC, origin );
			*idB = jbAddBody( K_DYNAMIC, origin );
			break;
		default:
			*idA = jbAddBody( K_DYNAMIC, far );
			*idB = jbAddBody( K_DYNAMIC, far );
			break;
	}
}
