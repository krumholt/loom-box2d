// Golden data for src/solver.lisp (named solver-bodies.c so that "solver.c" is box2d's): the body stages of the solver on a world
// without contacts or joints.
//
// solver.c is included to reach its static tasks (the archive's solver.o is
// then never linked: this file defines all its symbols). The world is built
// through the public API (no collide step runs, so there are no contacts),
// then each step is driven by hand, as b2SolverTask / b2BeginFinalize /
// b2BeginBullets would run it with one worker and no constraints:
//
//   prepare the step context (as b2PrepareStepContext and b2BeginSolve do)
//   per sub-step: b2IntegrateVelocitiesTask, b2IntegratePositionsTask
//   b2BeginFinalize's setup, b2FinalizeBodiesTask over all awake bodies
//     (continuous collision of fast non-bullet bodies happens in here)
//   tree refit, b2BulletBodyTask over the bullets
//   b2EndBullets (bullet proxies, sensor hits, island sleep)
//
// The scene (built identically in tests/solver.lisp) covers gravity, damping,
// gravity scale, kinematic bodies, forces and torque, the linear and angular
// speed clamps, fast rotation, sleeping and non-sleeping bodies, a fast body
// through a static sensor, fast bodies hitting static ground (plain TOI, the
// core-polygon and core-capsule fallbacks, the small circle fallback), a bullet
// against a dynamic body, and fast motion along and behind a chain segment.
//
// Line formats (one per stage, STEP from 1):
//   (:step STEP :stage :velocities|:positions :sub SUB :states (STATE ...))
//       STATE = (vx vy w flags dpx dpy qc qs)
//   (:step STEP :stage :finalize :states (...) :sims (SIM ...) :bodies (BODY ...)
//        :events (EVENT ...) :shapes (SHAPE ...) :enlarged (WORD ...)
//        :awake-islands (WORD ...) :split (ID TIME) :sensor-hits (S V ...) :bullets (I ...))
//       SIM = (body-id px py c s cx cy c0x c0y r0c r0s flags fx fy torque)
//       BODY = (flags sleep-time move-index set-index local-index island-id)
//       EVENT = (px py c s index1 generation fell-asleep)
//       SHAPE = (lx ly ux uy flx fly fux fuy)
//   (:step STEP :stage :end :sims (...) :bodies (...) :proxies (PROXY ...)
//        :sensors (HITS ...) :split-island ID :awake-islands (ISLAND-ID ...))
//       PROXY = (lx ly ux uy) of each shape's broad-phase proxy
//       HITS = ((visitor-shape-id generation) ...) per sensor
#include "golden.h"

#include "solver.c"
#include "box2d/box2d.h"

#include <string.h>

static void gu( uint64_t x ) { printf( " %llu", (unsigned long long)x ); }

static b2WorldId g_worldId;
static b2BodyId g_bodies[32];
static int g_bodyCount = 0;

static b2BodyId addBody( b2BodyType type, float x, float y, b2Rot q, b2Vec2 v, float w )
{
	b2BodyDef def = b2DefaultBodyDef();
	def.type = type;
	def.position = (b2Pos){ x, y };
	def.rotation = q;
	def.linearVelocity = v;
	def.angularVelocity = w;
	b2BodyId id = b2CreateBody( g_worldId, &def );
	g_bodies[g_bodyCount++] = id;
	return id;
}

static void printStates( b2BodyState* states, int count )
{
	printf( " :states (" );
	for ( int i = 0; i < count; ++i )
	{
		b2BodyState* s = states + i;
		printf( "(" );
		gf( s->linearVelocity.x ); gf( s->linearVelocity.y ); gf( s->angularVelocity ); gi( s->flags );
		gf( s->deltaPosition.x ); gf( s->deltaPosition.y ); gf( s->deltaRotation.c ); gf( s->deltaRotation.s );
		printf( ")" );
	}
	printf( ")" );
}

static void printSims( b2SolverSet* set )
{
	printf( " :sims (" );
	for ( int i = 0; i < set->bodySims.count; ++i )
	{
		b2BodySim* s = set->bodySims.data + i;
		printf( "(" );
		gi( s->bodyId );
		gd( s->transform.p.x ); gd( s->transform.p.y ); gf( s->transform.q.c ); gf( s->transform.q.s );
		gd( s->center.x ); gd( s->center.y ); gd( s->center0.x ); gd( s->center0.y );
		gf( s->rotation0.c ); gf( s->rotation0.s ); gi( s->flags );
		gf( s->force.x ); gf( s->force.y ); gf( s->torque );
		printf( ")" );
	}
	printf( ")" );
}

static void printBodies( b2World* w )
{
	printf( " :bodies (" );
	for ( int i = 0; i < w->bodies.count; ++i )
	{
		b2Body* b = w->bodies.data + i;
		printf( "(" );
		gi( b->flags ); gf( b->sleepTime ); gi( b->bodyMoveIndex ); gi( b->setIndex ); gi( b->localIndex );
		gi( b->islandId );
		printf( ")" );
	}
	printf( ")" );
}

static void printBits( const char* key, b2BitSet* set )
{
	printf( " :%s (", key );
	for ( uint32_t k = 0; k < set->blockCount; ++k )
		gu( set->bits[k] );
	printf( ")" );
}

static void step( b2World* w, int stepIndex, float dt, int subStepCount )
{
	b2StepContext* ctx = w->stepContext;
	ctx->world = w;
	ctx->dt = dt;
	ctx->subStepCount = subStepCount;
	// b2PrepareStepContext
	ctx->subStepCount = b2MaxInt( 1, ctx->subStepCount );
	ctx->inv_dt = 1.0f / dt;
	ctx->h = dt / ctx->subStepCount;
	ctx->inv_h = ctx->subStepCount * ctx->inv_dt;
	ctx->maxLinearVelocity = w->maxLinearSpeed;
	ctx->enableWarmStarting = w->enableWarmStarting;

	// b2BeginSolve
	b2SolverSet* awakeSet = b2Array_Get( w->solverSets, b2_awakeSet );
	int awakeBodyCount = awakeSet->bodySims.count;
	ctx->awakeBodyCount = awakeBodyCount;
	b2AtomicStoreInt( &ctx->bulletBodyCount, 0 );
	ctx->bulletBodies = b2StackAlloc( &w->stack, awakeBodyCount * sizeof( int ), "bullet bodies" );
	ctx->sims = awakeSet->bodySims.data;
	ctx->states = awakeSet->bodyStates.data;
	b2Array_Resize( w->bodyMoveEvents, awakeBodyCount );
	ctx->workerCount = 1;

	b2SolverBlock block = { .startIndex = 0, .count = (uint16_t)awakeBodyCount, .blockType = b2_bodyBlock };
	for ( int i = 0; i < ctx->subStepCount; ++i )
	{
		b2IntegrateVelocitiesTask( block, ctx );
		printf( "(:step %d :stage :velocities :sub %d", stepIndex, i );
		printStates( ctx->states, awakeBodyCount );
		printf( ")\n" );
		b2IntegratePositionsTask( block, ctx );
		printf( "(:step %d :stage :positions :sub %d", stepIndex, i );
		printStates( ctx->states, awakeBodyCount );
		printf( ")\n" );
	}

	// b2BeginFinalize
	w->splitIslandId = B2_NULL_INDEX;
	b2TaskContext* tc = w->taskContexts.data + 0;
	tc->sensorHits.count = 0;
	b2SetBitCountAndClear( &tc->enlargedSimBitSet, awakeBodyCount );
	b2SetBitCountAndClear( &tc->awakeIslandBitSet, awakeSet->islandSims.count );
	tc->splitIslandId = B2_NULL_INDEX;
	tc->splitSleepTime = 0.0f;
	b2FinalizeBodiesTask( 0, awakeBodyCount, 0, ctx );

	printf( "(:step %d :stage :finalize", stepIndex );
	printStates( ctx->states, awakeBodyCount );
	printf( "\n" );
	printSims( awakeSet );
	printf( "\n" );
	printBodies( w );
	printf( "\n :events (" );
	for ( int i = 0; i < w->bodyMoveEvents.count; ++i )
	{
		b2BodyMoveEvent* e = w->bodyMoveEvents.data + i;
		printf( "(" );
		gd( e->transform.p.x ); gd( e->transform.p.y ); gf( e->transform.q.c ); gf( e->transform.q.s );
		gi( e->bodyId.index1 ); gi( e->bodyId.generation ); gb( e->fellAsleep );
		printf( ")" );
	}
	printf( ")\n :shapes (" );
	for ( int i = 0; i < w->shapes.count; ++i )
	{
		b2Shape* s = w->shapes.data + i;
		b2AABB f = w->fatAABBs.data[i];
		printf( "(" );
		gf( s->aabb.lowerBound.x ); gf( s->aabb.lowerBound.y ); gf( s->aabb.upperBound.x ); gf( s->aabb.upperBound.y );
		gf( f.lowerBound.x ); gf( f.lowerBound.y ); gf( f.upperBound.x ); gf( f.upperBound.y );
		printf( ")" );
	}
	printf( ")\n" );
	printBits( "enlarged", &tc->enlargedSimBitSet );
	printBits( "awake-islands", &tc->awakeIslandBitSet );
	printf( " :split (" ); gi( tc->splitIslandId ); gf( tc->splitSleepTime ); printf( ")" );
	printf( " :sensor-hits (" );
	for ( int i = 0; i < tc->sensorHits.count; ++i )
	{
		gi( tc->sensorHits.data[i].sensorId ); gi( tc->sensorHits.data[i].visitorId );
	}
	printf( ") :bullets (" );
	for ( int i = 0; i < b2AtomicLoadInt( &ctx->bulletBodyCount ); ++i )
		gi( ctx->bulletBodies[i] );
	printf( "))\n" );

	// b2BeginBullets (no joints, no hit events)
	b2DynamicTree_Refit( w->broadPhase.trees + b2_kinematicBody );
	b2DynamicTree_Refit( w->broadPhase.trees + b2_dynamicBody );
	b2BulletBodyTask( 0, b2AtomicLoadInt( &ctx->bulletBodyCount ), 0, ctx );

	b2EndBullets( w, ctx );

	printf( "(:step %d :stage :end", stepIndex );
	printSims( awakeSet );
	printf( "\n" );
	printBodies( w );
	printf( "\n :proxies (" );
	for ( int i = 0; i < w->shapes.count; ++i )
	{
		b2Shape* s = w->shapes.data + i;
		b2AABB b = b2DynamicTree_GetProxyBounds( w->broadPhase.trees + B2_PROXY_TYPE( s->proxyKey ),
												 B2_PROXY_ID( s->proxyKey ) );
		printf( "(" );
		gf( b.lowerBound.x ); gf( b.lowerBound.y ); gf( b.upperBound.x ); gf( b.upperBound.y );
		printf( ")" );
	}
	printf( ")\n :sensors (" );
	for ( int i = 0; i < w->sensors.count; ++i )
	{
		b2Sensor* sensor = w->sensors.data + i;
		printf( "(" );
		for ( int j = 0; j < sensor->hits.count; ++j )
		{
			printf( "(" ); gi( sensor->hits.data[j].shapeId ); gi( sensor->hits.data[j].generation ); printf( ")" );
		}
		printf( ")" );
	}
	printf( ") :split-island" );
	gi( w->splitIslandId );
	printf( " :awake-islands (" );
	for ( int i = 0; i < awakeSet->islandSims.count; ++i )
		gi( awakeSet->islandSims.data[i].islandId );
	printf( "))\n" );
}

static b2ShapeDef shapeDef( bool sensor )
{
	b2ShapeDef def = b2DefaultShapeDef();
	def.enableSensorEvents = true;
	def.isSensor = sensor;
	return def;
}

static void box( b2BodyId body, float hx, float hy, bool sensor )
{
	b2ShapeDef def = shapeDef( sensor );
	b2Polygon p = b2MakeBox( hx, hy );
	b2CreatePolygonShape( body, &def, &p );
}

static void circle( b2BodyId body, float r )
{
	b2ShapeDef def = shapeDef( false );
	b2Circle c = { { 0.0f, 0.0f }, r };
	b2CreateCircleShape( body, &def, &c );
}

int main( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	worldDef.gravity = (b2Vec2){ 0.0f, -10.0f };
	g_worldId = b2CreateWorld( &worldDef );
	b2World* w = b2GetWorldFromId( g_worldId );

	b2Rot q0 = b2Rot_identity;
	b2Vec2 v0 = { 0.0f, 0.0f };

	// 0 static ground
	box( addBody( b2_staticBody, 0.0f, -5.0f, q0, v0, 0.0f ), 20.0f, 0.5f, false );
	// 1 static sensor
	box( addBody( b2_staticBody, 25.0f, 5.0f, q0, v0, 0.0f ), 2.0f, 2.0f, true );
	// 2 static chain segment
	{
		b2BodyId body = addBody( b2_staticBody, -30.0f, -4.0f, q0, v0, 0.0f );
		b2ShapeDef def = shapeDef( false );
		b2ChainSegment cs = { { -11.0f, 0.0f }, { { -10.0f, 0.0f }, { 10.0f, 0.0f } }, { 11.0f, 0.5f }, -1 };
		b2CreateChainSegmentShape( body, &def, &cs );
	}
	// 3 dynamic box
	box( addBody( b2_dynamicBody, 0.0f, 5.0f, q0, v0, 0.0f ), 0.5f, 0.5f, false );
	// 4 damping, gravity scale, rotation
	{
		b2BodyDef def = b2DefaultBodyDef();
		def.type = b2_dynamicBody;
		def.position = (b2Pos){ 2.0f, 5.0f };
		def.rotation = (b2Rot){ 0.6f, 0.8f };
		def.linearVelocity = (b2Vec2){ 3.0f, 1.0f };
		def.angularVelocity = 2.0f;
		def.linearDamping = 0.5f;
		def.angularDamping = 0.3f;
		def.gravityScale = 2.0f;
		b2BodyId id = b2CreateBody( g_worldId, &def );
		g_bodies[g_bodyCount++] = id;
		box( id, 0.5f, 0.25f, false );
	}
	// 5 kinematic
	box( addBody( b2_kinematicBody, 4.0f, 5.0f, q0, (b2Vec2){ 1.0f, 0.0f }, 0.5f ), 0.5f, 0.5f, false );
	// 6 force and torque
	{
		b2BodyId id = addBody( b2_dynamicBody, 6.0f, 5.0f, q0, v0, 0.0f );
		box( id, 0.5f, 0.5f, false );
		b2Body_ApplyForceToCenter( id, (b2Vec2){ 10.0f, 20.0f }, true );
		b2Body_ApplyTorque( id, 5.0f, true );
	}
	// 7 capped speed, through the sensor
	circle( addBody( b2_dynamicBody, 8.0f, 5.0f, q0, (b2Vec2){ 500.0f, 0.0f }, 100.0f ), 0.5f );
	// 8 fast rotation allowed
	{
		b2BodyDef def = b2DefaultBodyDef();
		def.type = b2_dynamicBody;
		def.position = (b2Pos){ 10.0f, 5.0f };
		def.angularVelocity = 100.0f;
		def.allowFastRotation = true;
		b2BodyId id = b2CreateBody( g_worldId, &def );
		g_bodies[g_bodyCount++] = id;
		box( id, 0.5f, 0.5f, false );
	}
	// 9 resting, falls asleep; 10 resting, sleep disabled; 13 resting bullet target
	for ( int k = 0; k < 2; ++k )
	{
		b2BodyDef def = b2DefaultBodyDef();
		def.type = b2_dynamicBody;
		def.position = (b2Pos){ 12.0f + 2.0f * k, 5.0f };
		def.gravityScale = 0.0f;
		def.enableSleep = k == 0;
		b2BodyId id = b2CreateBody( g_worldId, &def );
		g_bodies[g_bodyCount++] = id;
		box( id, 0.5f, 0.5f, false );
	}
	// 11 fast circle onto the ground
	circle( addBody( b2_dynamicBody, -2.0f, -1.5f, q0, (b2Vec2){ 0.0f, -300.0f }, 0.0f ), 0.25f );
	// 12 bullet onto 13
	{
		b2BodyDef def = b2DefaultBodyDef();
		def.type = b2_dynamicBody;
		def.position = (b2Pos){ -5.0f, 3.0f };
		def.linearVelocity = (b2Vec2){ 0.0f, -300.0f };
		def.isBullet = true;
		b2BodyId id = b2CreateBody( g_worldId, &def );
		g_bodies[g_bodyCount++] = id;
		circle( id, 0.25f );
	}
	{
		b2BodyDef def = b2DefaultBodyDef();
		def.type = b2_dynamicBody;
		def.position = (b2Pos){ -5.0f, 0.0f };
		def.gravityScale = 0.0f;
		b2BodyId id = b2CreateBody( g_worldId, &def );
		g_bodies[g_bodyCount++] = id;
		box( id, 0.5f, 0.5f, false );
	}
	// 14 box starting in the ground (core polygon), 15 capsule (core capsule), 16 circle (small circle)
	box( addBody( b2_dynamicBody, -8.0f, -4.1f, q0, (b2Vec2){ 200.0f, -50.0f }, 0.0f ), 0.5f, 0.5f, false );
	{
		b2BodyId id = addBody( b2_dynamicBody, -12.0f, -4.3f, q0, (b2Vec2){ 150.0f, -60.0f }, 0.0f );
		b2ShapeDef def = shapeDef( false );
		b2Capsule c = { { -0.5f, 0.0f }, { 0.5f, 0.0f }, 0.25f };
		b2CreateCapsuleShape( id, &def, &c );
	}
	circle( addBody( b2_dynamicBody, -15.0f, -4.3f, q0, (b2Vec2){ 100.0f, -100.0f }, 0.0f ), 0.3f );
	// 17 fast along the chain, 18 fast from behind the chain
	box( addBody( b2_dynamicBody, -35.0f, -3.4f, q0, (b2Vec2){ 300.0f, 0.0f }, 0.0f ), 0.5f, 0.5f, false );
	box( addBody( b2_dynamicBody, -25.0f, -4.3f, q0, (b2Vec2){ 0.0f, 300.0f }, 0.0f ), 0.25f, 0.25f, false );

	for ( int i = 1; i <= 40; ++i )
		step( w, i, 1.0f / 60.0f, 4 );

	b2DestroyWorld( g_worldId );
	return 0;
}
