// Golden values for world.lisp: world creation state (default and non-default
// defs), settings getters after setters (with clamping and rejected input),
// b2PrepareStepContext for several (dt, sub-step) inputs, the world registry
// and id validity checks.
//
// physics_world.c is included to reach its static functions; the archive's
// physics_world.o is then never linked (this file defines all its symbols).
#include "golden.h"

#include "physics_world.c"

#include <float.h>
#include <string.h>

static void pi( const char* k, long long x ) { printf( " :%s", k ); gi( x ); }
static void pf( const char* k, float x ) { printf( " :%s", k ); gf( x ); }
static void pb( const char* k, int x ) { printf( " :%s", k ); gb( x ); }

static void print_world_id( b2WorldId id ) { printf( " (%d %d)", id.index1, id.generation ); }

static void print_state( const char* label, b2WorldId id )
{
	b2World* w = b2GetWorldFromId( id );
	printf( "(:create \"%s\" :id", label );
	print_world_id( id );
	pi( "world-id", w->worldId );
	pi( "generation", w->generation );
	pb( "in-use", w->inUse );
	printf( "\n :capacities (" );
	gi( w->bodies.capacity ); gi( w->solverSets.capacity ); gi( w->shapes.capacity ); gi( w->fatAABBs.capacity );
	gi( w->chainShapes.capacity ); gi( w->contacts.capacity ); gi( w->joints.capacity ); gi( w->islands.capacity );
	gi( w->sensors.capacity ); gi( w->bodyMoveEvents.capacity ); gi( w->sensorBeginEvents.capacity );
	gi( w->sensorEndEvents[0].capacity ); gi( w->sensorEndEvents[1].capacity ); gi( w->contactBeginEvents.capacity );
	gi( w->contactEndEvents[0].capacity ); gi( w->contactEndEvents[1].capacity ); gi( w->contactHitEvents.capacity );
	gi( w->jointEvents.capacity );
	printf( ")\n :counts (" );
	gi( w->bodies.count ); gi( w->solverSets.count ); gi( w->shapes.count ); gi( w->contacts.count );
	gi( w->joints.count ); gi( w->islands.count ); gi( w->sensors.count );
	printf( ")\n :sets (" );
	for ( int i = 0; i < w->solverSets.count; ++i )
	{
		b2SolverSet* s = w->solverSets.data + i;
		printf( "(" );
		gi( s->setIndex ); gi( s->bodySims.capacity ); gi( s->bodyStates.capacity ); gi( s->contactSims.capacity );
		gi( s->jointSims.capacity ); gi( s->islandSims.capacity );
		printf( ")" );
	}
	printf( ")\n :pools (" );
	gi( w->bodyIdPool.nextIndex ); gi( w->solverSetIdPool.nextIndex ); gi( w->shapeIdPool.nextIndex );
	gi( w->chainIdPool.nextIndex ); gi( w->contactIdPool.nextIndex ); gi( w->jointIdPool.nextIndex );
	gi( w->islandIdPool.nextIndex );
	printf( ")\n :values (" );
	gf( w->gravity.x ); gf( w->gravity.y ); gf( w->hitEventThreshold ); gf( w->restitutionThreshold );
	gi( w->restitutionIterations ); gb( w->enableRestitutionPropagation ); gf( w->maxLinearSpeed );
	gf( w->contactSpeed ); gf( w->contactHertz ); gf( w->contactDampingRatio ); gf( w->contactRecycleDistance );
	gb( w->enableSleep ); gb( w->locked ); gb( w->enableWarmStarting ); gb( w->enableContinuous );
	gi( w->simdWidth ); gi( w->splitIslandId ); gi( w->endEventArrayIndex ); gi( (long long)w->stepIndex );
	printf( ")\n :workers" );
	gi( b2World_GetWorkerCount( id ) );
	printf( " :task-contexts (" );
	// the port always has one task context (worker count 1): dump context 0
	b2TaskContext* tc = w->taskContexts.data + 0;
	gi( tc->sensorHits.capacity ); gi( tc->contactStateBitSet.blockCapacity ); gi( tc->hitEventBitSet.blockCapacity );
	gi( tc->jointStateBitSet.blockCapacity ); gi( tc->enlargedSimBitSet.blockCapacity );
	gi( tc->awakeIslandBitSet.blockCapacity ); gb( tc->hasHitEvents ); gi( tc->splitIslandId );
	gi( w->sensorTaskContexts.data[0].eventBits.blockCapacity );
	printf( ")\n :counters (" );
	b2Counters c = b2World_GetCounters( id );
	gi( c.bodyCount ); gi( c.shapeCount ); gi( c.contactCount ); gi( c.jointCount ); gi( c.islandCount );
	gi( c.staticTreeHeight ); gi( c.treeHeight ); gi( c.awakeContactCount ); gi( c.recycledContactCount );
	printf( ")" );
	pi( "awake-body-count", b2World_GetAwakeBodyCount( id ) );
	printf( "\n :bounds (" );
	b2AABB bounds = b2World_GetBounds( id );
	gf( bounds.lowerBound.x ); gf( bounds.lowerBound.y ); gf( bounds.upperBound.x ); gf( bounds.upperBound.y );
	printf( "))\n" );
}

static void print_settings( const char* label, b2WorldId id )
{
	float hertz, damping, push;
	b2World_GetContactTuning( id, &hertz, &damping, &push );
	b2Vec2 g = b2World_GetGravity( id );
	printf( "(:settings \"%s\"", label );
	pb( "sleeping", b2World_IsSleepingEnabled( id ) );
	pb( "warm-starting", b2World_IsWarmStartingEnabled( id ) );
	pb( "continuous", b2World_IsContinuousEnabled( id ) );
	pf( "restitution-threshold", b2World_GetRestitutionThreshold( id ) );
	pi( "restitution-iterations", b2World_GetRestitutionIterations( id ) );
	pb( "restitution-propagation", b2World_IsRestitutionPropagationEnabled( id ) );
	pf( "hit-event-threshold", b2World_GetHitEventThreshold( id ) );
	printf( " :contact-tuning (" ); gf( hertz ); gf( damping ); gf( push ); printf( ")" );
	pf( "recycle-distance", b2World_GetContactRecycleDistance( id ) );
	pf( "max-linear-speed", b2World_GetMaxLinearSpeed( id ) );
	printf( " :gravity (" ); gf( g.x ); gf( g.y ); printf( ")" );
	pi( "workers", b2World_GetWorkerCount( id ) );
	pi( "simd-width", b2GetWorldFromId( id )->simdWidth );
	printf( ")\n" );
}

static void print_step_context( b2WorldId id, float dt, int subSteps )
{
	b2World* w = b2GetWorldFromId( id );
	b2StepContext context;
	memset( &context, 0, sizeof context );
	context.dt = dt;
	context.subStepCount = subSteps;
	b2PrepareStepContext( w, &context );
	printf( "(:step-context" );
	gf( dt ); gi( subSteps );
	printf( " :out (" );
	gi( context.subStepCount ); gf( context.inv_dt ); gf( context.h ); gf( context.inv_h );
	gf( context.contactSoftness.biasRate ); gf( context.contactSoftness.massScale );
	gf( context.contactSoftness.impulseScale );
	gf( context.staticSoftness.biasRate ); gf( context.staticSoftness.massScale );
	gf( context.staticSoftness.impulseScale );
	gf( context.restitutionThreshold ); gf( context.maxLinearVelocity ); gb( context.enableWarmStarting );
	gf( w->inv_h ); gf( w->inv_dt );
	printf( "))\n" );
}

static void print_valid( const char* label, int v ) { printf( "(:valid \"%s\"", label ); gb( v ); printf( ")\n" ); }

static void quiet_log( const char* message ) { (void)message; }

int main( void )
{
	b2SetLogCallback( quiet_log );
	// ---- creation, default def
	b2WorldDef def = b2DefaultWorldDef();
	b2WorldId w0 = b2CreateWorld( &def );
	print_state( "default", w0 );
	print_settings( "default", w0 );

	// ---- creation, non-default def (clamping, capacities, worker counts)
	b2WorldDef def1 = b2DefaultWorldDef();
	def1.gravity = (b2Vec2){ 1.5f, -3.25f };
	def1.restitutionThreshold = -2.0f;
	def1.restitutionIterations = 100;
	def1.enableRestitutionPropagation = true;
	def1.hitEventThreshold = 0.25f;
	def1.contactHertz = -5.0f;
	def1.contactDampingRatio = 3.5f;
	def1.contactSpeed = 7.0f;
	def1.maximumLinearSpeed = 123.0f;
	def1.enableSleep = false;
	def1.enableContinuous = false;
	def1.workerCount = 4;
	def1.capacity.staticShapeCount = 40;
	def1.capacity.dynamicShapeCount = 30;
	def1.capacity.staticBodyCount = 20;
	def1.capacity.dynamicBodyCount = 50;
	def1.capacity.contactCount = 200;
	b2WorldId w1 = b2CreateWorld( &def1 );
	print_state( "custom", w1 );
	print_settings( "custom", w1 );

	b2WorldDef def2 = b2DefaultWorldDef();
	def2.workerCount = 100;
	def2.restitutionIterations = 5;
	def2.capacity.dynamicBodyCount = 8;
	def2.capacity.contactCount = 3;
	b2WorldId w2 = b2CreateWorld( &def2 );
	print_state( "workers-100", w2 );

	// ---- invalid defs return the null id
	b2WorldDef bad = b2DefaultWorldDef();
	bad.maximumLinearSpeed = 0.0f;
	b2WorldId nullId = b2CreateWorld( &bad );
	printf( "(:bad-def" ); print_world_id( nullId ); printf( ")\n" );
	bad = b2DefaultWorldDef();
	bad.restitutionIterations = -1;
	nullId = b2CreateWorld( &bad );
	printf( "(:bad-def" ); print_world_id( nullId ); printf( ")\n" );
	bad = b2DefaultWorldDef();
	bad.contactHertz = NAN;
	nullId = b2CreateWorld( &bad );
	printf( "(:bad-def" ); print_world_id( nullId ); printf( ")\n" );

	// ---- setters (w0)
	b2World_EnableSleeping( w0, false );
	b2World_EnableWarmStarting( w0, false );
	b2World_EnableContinuous( w0, false );
	b2World_SetRestitutionThreshold( w0, 2.5f );
	b2World_SetRestitutionIterations( w0, 7 );
	b2World_EnableRestitutionPropagation( w0, true );
	b2World_SetHitEventThreshold( w0, 0.75f );
	b2World_SetContactTuning( w0, 60.0f, 5.0f, 2.0f );
	b2World_SetContactRecycleDistance( w0, 0.125f );
	b2World_SetMaxLinearSpeed( w0, 50.0f );
	b2World_SetGravity( w0, (b2Vec2){ 0.5f, -9.8f } );
	b2World_SetWorkerCount( w0, 6 );
	b2World_EnableSSE2Fallback( w0, true );
	print_settings( "set", w0 );

	// clamping
	b2World_SetRestitutionThreshold( w0, -1.0f );
	b2World_SetRestitutionIterations( w0, 1000 );
	b2World_SetHitEventThreshold( w0, -3.0f );
	b2World_SetContactTuning( w0, -1.0f, -2.0f, -3.0f );
	b2World_SetContactRecycleDistance( w0, -0.5f );
	b2World_SetWorkerCount( w0, 0 );
	b2World_EnableSSE2Fallback( w0, false );
	print_settings( "clamped", w0 );

	b2World_SetWorkerCount( w0, 1000 );
	b2World_EnableSleeping( w0, true );
	print_settings( "workers-1000", w0 );

	// rejected input leaves values unchanged (release build: B2_CHECK_INPUT returns)
	b2World_SetRestitutionThreshold( w0, NAN );
	b2World_SetRestitutionIterations( w0, -4 );
	b2World_SetHitEventThreshold( w0, INFINITY );
	b2World_SetContactTuning( w0, NAN, 1.0f, 1.0f );
	b2World_SetContactRecycleDistance( w0, NAN );
	b2World_SetMaxLinearSpeed( w0, 0.0f );
	b2World_SetMaxLinearSpeed( w0, -1.0f );
	b2World_SetGravity( w0, (b2Vec2){ NAN, 0.0f } );
	print_settings( "rejected", w0 );

	// ---- b2PrepareStepContext
	b2WorldDef sdef = b2DefaultWorldDef();
	b2WorldId ws = b2CreateWorld( &sdef );
	float dts[] = { 1.0f / 60.0f, 1.0f / 30.0f, 1.0f / 240.0f, 0.1f, 1.0f, 0.0f, -1.0f / 60.0f };
	int subs[] = { 4, 1, 8, 0, -3 };
	for ( int i = 0; i < 7; ++i )
	{
		for ( int j = 0; j < 5; ++j )
		{
			print_step_context( ws, dts[i], subs[j] );
		}
	}
	b2World_SetContactTuning( ws, 120.0f, 2.0f, 3.0f );
	b2World_EnableWarmStarting( ws, false );
	b2World_SetRestitutionThreshold( ws, 0.5f );
	b2World_SetMaxLinearSpeed( ws, 10.0f );
	for ( int i = 0; i < 7; ++i )
	{
		print_step_context( ws, dts[i], 4 );
	}
	b2World_SetContactTuning( ws, 0.0f, 2.0f, 3.0f );
	print_step_context( ws, 1.0f / 60.0f, 4 );

	// ---- registry and id validity
	printf( "(:ids" );
	print_world_id( w0 ); print_world_id( w1 ); print_world_id( w2 ); print_world_id( ws );
	printf( ")\n" );
	print_valid( "w0", b2World_IsValid( w0 ) );
	print_valid( "null", b2World_IsValid( (b2WorldId){ 0, 0 } ) );
	print_valid( "index-129", b2World_IsValid( (b2WorldId){ 129, 0 } ) );
	print_valid( "wrong-generation", b2World_IsValid( (b2WorldId){ w0.index1, (uint16_t)( w0.generation + 1 ) } ) );
	print_valid( "never-used-slot", b2World_IsValid( (b2WorldId){ 50, 0 } ) );
	print_valid( "never-used-slot-gen1", b2World_IsValid( (b2WorldId){ 50, 1 } ) );

	b2DestroyWorld( w1 );
	print_valid( "destroyed", b2World_IsValid( w1 ) );
	b2WorldId w1b = b2CreateWorld( &def );
	printf( "(:recreated" ); print_world_id( w1b ); printf( ")\n" );
	print_valid( "recreated", b2World_IsValid( w1b ) );
	print_valid( "stale", b2World_IsValid( w1 ) );

	// other ids in an empty world / a free world slot
	print_valid( "body-empty", b2Body_IsValid( (b2BodyId){ 1, w0.index1 - 1, 0 } ) );
	print_valid( "body-null", b2Body_IsValid( (b2BodyId){ 0, w0.index1 - 1, 0 } ) );
	print_valid( "body-world-out-of-range", b2Body_IsValid( (b2BodyId){ 1, 200, 0 } ) );
	print_valid( "body-free-world", b2Body_IsValid( (b2BodyId){ 1, 60, 0 } ) );
	print_valid( "shape-empty", b2Shape_IsValid( (b2ShapeId){ 1, w0.index1 - 1, 0 } ) );
	print_valid( "shape-free-world", b2Shape_IsValid( (b2ShapeId){ 1, 60, 0 } ) );
	print_valid( "chain-empty", b2Chain_IsValid( (b2ChainId){ 1, w0.index1 - 1, 0 } ) );
	print_valid( "joint-empty", b2Joint_IsValid( (b2JointId){ 1, w0.index1 - 1, 0 } ) );
	print_valid( "contact-empty", b2Contact_IsValid( (b2ContactId){ 1, w0.index1 - 1, 0, 0 } ) );

	// destroy all, then fill every slot: the 129th fails
	b2DestroyWorld( w0 );
	b2DestroyWorld( w2 );
	b2DestroyWorld( ws );
	b2DestroyWorld( w1b );
	b2WorldId ids[B2_MAX_WORLDS];
	for ( int i = 0; i < B2_MAX_WORLDS; ++i )
	{
		ids[i] = b2CreateWorld( &def );
	}
	b2WorldId extra = b2CreateWorld( &def );
	printf( "(:full" );
	print_world_id( ids[0] ); print_world_id( ids[1] ); print_world_id( ids[2] ); print_world_id( ids[3] );
	print_world_id( ids[4] ); print_world_id( ids[B2_MAX_WORLDS - 1] ); print_world_id( extra );
	printf( ")\n" );
	for ( int i = 0; i < B2_MAX_WORLDS; ++i )
	{
		b2DestroyWorld( ids[i] );
	}
	return 0;
}
