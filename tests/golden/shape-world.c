// Golden data for the bookkeeping of shape.c through the public API: shape and
// chain creation with various defs, the getters, every setter, one step (so
// contact and sensor data exist), and destruction of shapes and chains in
// different orders. After each phase the world's shape state is dumped.
//
// The Lisp test (tests/shape.lisp, shape-world-golden) replays the same calls
// and builds the same forms; it is skipped until the world, body, contact and
// broad-phase files are merged.
//
// Ids print as (index1 world0 generation).
//
// (:dump TAG
//   (:shapes count (id ...) ...)   per slot; a free slot prints only (id)
//   (:fat count lx ly ux uy ...)
//   (:shape-pool next-index free...) (:chain-pool next-index free...)
//   (:chains count (id ...) ...)
//   (:bodies (id head-shape shape-count head-chain mass inertia lcx lcy cx cy) ...)
//   (:sensors count shape-id ...))
// (:get TAG shape-id values...)    the getters of one shape

#include "body.h"
#include "physics_world.h"
#include "sensor.h"
#include "shape.h"
#include "solver_set.h"

#include "box2d/box2d.h"

#include "golden.h"

static void pv( b2Vec2 v )
{
	gf( v.x );
	gf( v.y );
}

static void pid( int index1, int world0, int generation )
{
	printf( " (" );
	gi( index1 );
	gi( world0 );
	gi( generation );
	printf( ")" );
}

#define PSHAPEID( id ) pid( ( id ).index1, ( id ).world0, ( id ).generation )

static void pmaterial( b2SurfaceMaterial m )
{
	gf( m.friction );
	gf( m.restitution );
	gf( m.rollingResistance );
	gf( m.tangentSpeed );
	gi( (long long)m.userMaterialId );
	gi( m.customColor );
}

static void pfilter( b2Filter f )
{
	gi( (long long)f.categoryBits );
	gi( (long long)f.maskBits );
	gi( f.groupIndex );
}

static void ppolygon( const b2Polygon* p )
{
	gi( p->count );
	gf( p->radius );
	pv( p->centroid );
	for ( int i = 0; i < p->count; ++i )
		pv( p->vertices[i] );
	for ( int i = 0; i < p->count; ++i )
		pv( p->normals[i] );
}

static void pgeometry( const b2Shape* s )
{
	switch ( s->type )
	{
		case b2_circleShape:
			pv( s->circle.center );
			gf( s->circle.radius );
			break;
		case b2_capsuleShape:
			pv( s->capsule.center1 );
			pv( s->capsule.center2 );
			gf( s->capsule.radius );
			break;
		case b2_polygonShape:
			ppolygon( &s->polygon );
			break;
		case b2_segmentShape:
			pv( s->segment.point1 );
			pv( s->segment.point2 );
			break;
		case b2_chainSegmentShape:
			pv( s->chainSegment.ghost1 );
			pv( s->chainSegment.segment.point1 );
			pv( s->chainSegment.segment.point2 );
			pv( s->chainSegment.ghost2 );
			gi( s->chainSegment.chainId );
			break;
		default:
			break;
	}
}

static void ppool( const char* tag, b2IdPool* pool )
{
	printf( " (%s", tag );
	gi( pool->nextIndex );
	for ( int i = 0; i < pool->freeArray.count; ++i )
		gi( pool->freeArray.data[i] );
	printf( ")" );
}

static void dump( b2World* world, const char* tag )
{
	printf( "(:dump :%s\n (:shapes", tag );
	gi( world->shapes.count );
	for ( int i = 0; i < world->shapes.count; ++i )
	{
		b2Shape* s = world->shapes.data + i;
		printf( "\n  (" );
		gi( s->id );
		if ( s->id == B2_NULL_INDEX )
		{
			printf( ")" );
			continue;
		}
		gi( s->generation );
		gi( s->bodyId );
		gi( s->prevShapeId );
		gi( s->nextShapeId );
		gi( s->sensorIndex );
		gi( s->type );
		gf( s->density );
		gf( s->aabbMargin );
		pv( s->aabb.lowerBound );
		pv( s->aabb.upperBound );
		pv( s->localCentroid );
		gi( s->proxyKey );
		pfilter( s->filter );
		pmaterial( s->material );
		gb( s->enableSensorEvents );
		gb( s->enableContactEvents );
		gb( s->enableCustomFiltering );
		gb( s->enableHitEvents );
		gb( s->enablePreSolveEvents );
		pgeometry( s );
		printf( ")" );
	}
	printf( ")\n (:fat" );
	gi( world->fatAABBs.count );
	for ( int i = 0; i < world->fatAABBs.count; ++i )
	{
		if ( world->shapes.data[i].id == B2_NULL_INDEX )
			continue;
		pv( world->fatAABBs.data[i].lowerBound );
		pv( world->fatAABBs.data[i].upperBound );
	}
	printf( ")\n" );
	ppool( ":shape-pool", &world->shapeIdPool );
	ppool( ":chain-pool", &world->chainIdPool );
	printf( "\n (:chains" );
	gi( world->chainShapes.count );
	for ( int i = 0; i < world->chainShapes.count; ++i )
	{
		b2ChainShape* c = world->chainShapes.data + i;
		printf( " (" );
		gi( c->id );
		if ( c->id != B2_NULL_INDEX )
		{
			gi( c->generation );
			gi( c->bodyId );
			gi( c->nextChainId );
			gi( c->segmentCount );
			for ( int j = 0; j < c->segmentCount; ++j )
				gi( c->shapeIndices[j] );
		}
		printf( ")" );
	}
	printf( ")\n (:bodies" );
	for ( int i = 0; i < world->bodies.count; ++i )
	{
		b2Body* b = world->bodies.data + i;
		if ( b->id == B2_NULL_INDEX )
			continue;
		b2BodySim* sim = b2GetBodySim( world, b );
		printf( " (" );
		gi( b->id );
		gi( b->headShapeId );
		gi( b->shapeCount );
		gi( b->headChainId );
		gf( b->mass );
		gf( b->inertia );
		pv( sim->localCenter );
		gd( sim->center.x );
		gd( sim->center.y );
		printf( ")" );
	}
	printf( ")\n (:sensors" );
	gi( world->sensors.count );
	for ( int i = 0; i < world->sensors.count; ++i )
		gi( world->sensors.data[i].shapeId );
	printf( "))\n" );
}

static void getters( const char* tag, b2ShapeId id )
{
	printf( "(:get :%s", tag );
	PSHAPEID( id );
	b2ShapeType type = b2Shape_GetType( id );
	gi( type );
	b2BodyId bodyId = b2Shape_GetBody( id );
	pid( bodyId.index1, bodyId.world0, bodyId.generation );
	gi( b2Shape_GetWorld( id ).index1 );
	gb( b2Shape_IsSensor( id ) );
	gf( b2Shape_GetDensity( id ) );
	gf( b2Shape_GetFriction( id ) );
	gf( b2Shape_GetRestitution( id ) );
	gi( (long long)b2Shape_GetUserMaterial( id ) );
	pmaterial( b2Shape_GetSurfaceMaterial( id ) );
	pfilter( b2Shape_GetFilter( id ) );
	gb( b2Shape_AreSensorEventsEnabled( id ) );
	gb( b2Shape_AreContactEventsEnabled( id ) );
	gb( b2Shape_ArePreSolveEventsEnabled( id ) );
	gb( b2Shape_AreHitEventsEnabled( id ) );
	b2ChainId chainId = b2Shape_GetParentChain( id );
	pid( chainId.index1, chainId.world0, chainId.generation );
	b2AABB bounds = b2Shape_GetBounds( id );
	pv( bounds.lowerBound );
	pv( bounds.upperBound );
	b2MassData md = b2Shape_ComputeMassData( id );
	gf( md.mass );
	pv( md.center );
	gf( md.rotationalInertia );
	gi( b2Shape_GetContactCapacity( id ) );
	gi( b2Shape_IsSensor( id ) ? b2Shape_GetSensorCapacity( id ) : -1 );
	switch ( type )
	{
		case b2_circleShape:
		{
			b2Circle c = b2Shape_GetCircle( id );
			pv( c.center );
			gf( c.radius );
		}
		break;
		case b2_capsuleShape:
		{
			b2Capsule c = b2Shape_GetCapsule( id );
			pv( c.center1 );
			pv( c.center2 );
			gf( c.radius );
		}
		break;
		case b2_segmentShape:
		{
			b2Segment s = b2Shape_GetSegment( id );
			pv( s.point1 );
			pv( s.point2 );
		}
		break;
		case b2_polygonShape:
		{
			b2Polygon p = b2Shape_GetPolygon( id );
			ppolygon( &p );
		}
		break;
		case b2_chainSegmentShape:
		{
			b2ChainSegment s = b2Shape_GetChainSegment( id );
			pv( s.ghost1 );
			pv( s.segment.point1 );
			pv( s.segment.point2 );
			pv( s.ghost2 );
			gi( s.chainId );
		}
		break;
		default:
			break;
	}
	printf( ")\n" );
}

static void contacts( const char* tag, b2ShapeId id )
{
	b2ContactData data[16];
	int n = b2Shape_GetContactData( id, data, 16 );
	printf( "(:contacts :%s", tag );
	PSHAPEID( id );
	gi( n );
	for ( int i = 0; i < n; ++i )
	{
		printf( " (" );
		PSHAPEID( data[i].shapeIdA );
		PSHAPEID( data[i].shapeIdB );
		gi( data[i].manifold.pointCount );
		pv( data[i].manifold.normal );
		printf( ")" );
	}
	printf( ")\n" );
}

static void sensorData( const char* tag, b2ShapeId id )
{
	b2ShapeId ids[16];
	int n = b2Shape_GetSensorData( id, ids, 16 );
	printf( "(:sensor-data :%s", tag );
	PSHAPEID( id );
	gi( n );
	for ( int i = 0; i < n; ++i )
		PSHAPEID( ids[i] );
	printf( ")\n" );
}

static const b2Vec2 openPoints[6] = {
	{ 0.0f, 0.0f }, { 2.0f, 1.0f }, { 4.0f, 1.0f }, { 6.0f, 0.0f }, { 8.0f, 0.0f }, { 10.0f, 1.0f },
};

static const b2Vec2 loopPoints[4] = {
	{ -2.0f, -3.0f },
	{ 2.0f, -3.0f },
	{ 2.0f, -1.0f },
	{ -2.0f, -1.0f },
};

int main( void )
{
	b2WorldDef worldDef = b2DefaultWorldDef();
	b2WorldId worldId = b2CreateWorld( &worldDef );
	b2World* world = b2GetWorldFromId( worldId );

	// A: dynamic, near the origin. B: static, far away. C: kinematic. D: dynamic
	// resting on B's open chain (contacts after one step).
	b2BodyDef bd = b2DefaultBodyDef();
	bd.type = b2_dynamicBody;
	bd.position = (b2Pos){ 1.0, 2.0 };
	bd.rotation = b2MakeRot( 0.3f );
	b2BodyId bodyA = b2CreateBody( worldId, &bd );

	bd = b2DefaultBodyDef();
	bd.type = b2_staticBody;
	bd.position = (b2Pos){ 1.0e7, -3.0e6 };
	b2BodyId bodyB = b2CreateBody( worldId, &bd );

	bd = b2DefaultBodyDef();
	bd.type = b2_kinematicBody;
	bd.position = (b2Pos){ -5.0, 0.0 };
	b2BodyId bodyC = b2CreateBody( worldId, &bd );

	bd = b2DefaultBodyDef();
	bd.type = b2_dynamicBody;
	bd.position = (b2Pos){ 1.0e7 + 5.0, -3.0e6 + 0.45 };
	b2BodyId bodyD = b2CreateBody( worldId, &bd );

	b2ShapeDef sd = b2DefaultShapeDef();
	sd.density = 2.0f;
	sd.material.friction = 0.3f;
	sd.material.restitution = 0.4f;
	sd.material.rollingResistance = 0.05f;
	sd.material.tangentSpeed = 1.0f;
	sd.material.userMaterialId = 7;
	sd.material.customColor = 0xff00ff;
	sd.filter.categoryBits = 2;
	sd.filter.maskBits = 0xffff;
	sd.filter.groupIndex = -1;
	sd.enableHitEvents = true;
	b2Circle circle = { { 0.5f, 0.25f }, 0.5f };
	b2ShapeId s0 = b2CreateCircleShape( bodyA, &sd, &circle );

	sd = b2DefaultShapeDef();
	sd.isSensor = true;
	sd.enableSensorEvents = true;
	b2Capsule capsule = { { -1.0f, 0.0f }, { 1.0f, 0.5f }, 0.25f };
	b2ShapeId s1 = b2CreateCapsuleShape( bodyA, &sd, &capsule );

	sd = b2DefaultShapeDef();
	sd.density = 0.0f;
	sd.enablePreSolveEvents = true;
	b2Polygon box = b2MakeBox( 0.5f, 0.75f );
	b2ShapeId s2 = b2CreatePolygonShape( bodyA, &sd, &box );

	sd = b2DefaultShapeDef();
	sd.density = 3.0f;
	sd.updateBodyMass = false;
	b2Polygon offsetBox = b2MakeOffsetRoundedBox( 0.4f, 0.3f, (b2Vec2){ 1.0f, -1.0f }, b2MakeRot( 0.7f ), 0.1f );
	b2ShapeId s3 = b2CreatePolygonShape( bodyA, &sd, &offsetBox );

	sd = b2DefaultShapeDef();
	sd.enableContactEvents = false;
	sd.enableSensorEvents = true;
	b2Segment segment = { { -3.0f, -0.5f }, { 3.0f, 0.5f } };
	b2ShapeId s4 = b2CreateSegmentShape( bodyB, &sd, &segment );

	sd = b2DefaultShapeDef();
	sd.invokeContactCreation = true;
	sd.enableCustomFiltering = true;
	b2Circle kcircle = { { 0.0f, 0.0f }, 0.75f };
	b2ShapeId s5 = b2CreateCircleShape( bodyC, &sd, &kcircle );

	sd = b2DefaultShapeDef();
	sd.invokeContactCreation = true;
	sd.enableSensorEvents = true;
	b2Polygon dbox = b2MakeBox( 0.5f, 0.5f );
	b2ShapeId s6 = b2CreatePolygonShape( bodyD, &sd, &dbox );

	// A sensor on B overlapping D
	sd = b2DefaultShapeDef();
	sd.isSensor = true;
	sd.enableSensorEvents = true;
	b2Circle scircle = { { 5.0f, 0.5f }, 1.0f };
	b2ShapeId s7 = b2CreateCircleShape( bodyB, &sd, &scircle );

	b2SurfaceMaterial materials[5];
	for ( int i = 0; i < 5; ++i )
	{
		materials[i] = b2DefaultSurfaceMaterial();
		materials[i].friction = 0.1f * (float)( i + 1 );
		materials[i].userMaterialId = (uint64_t)( i + 1 );
	}

	b2ChainDef cd = b2DefaultChainDef();
	cd.points = openPoints;
	cd.pointCount = 6;
	cd.ghost1 = (b2Vec2){ -2.0f, -1.0f };
	cd.ghost2 = (b2Vec2){ 12.0f, 2.0f };
	cd.materials = materials;
	cd.materialCount = 5;
	cd.filter.categoryBits = 4;
	b2ChainId openChain = b2CreateChain( bodyB, &cd );

	cd = b2DefaultChainDef();
	cd.points = loopPoints;
	cd.pointCount = 4;
	cd.isLoop = true;
	cd.materials = materials + 2;
	cd.materialCount = 1;
	cd.enableSensorEvents = true;
	b2ChainId loopChain = b2CreateChain( bodyB, &cd );

	dump( world, "created" );

	b2ShapeId all[8] = { s0, s1, s2, s3, s4, s5, s6, s7 };
	for ( int i = 0; i < 8; ++i )
		getters( "created", all[i] );

	{
		b2ShapeId segs[8];
		int n = b2Chain_GetSegments( openChain, segs, 8 );
		printf( "(:chain :open" );
		gi( b2Chain_GetWorld( openChain ).index1 );
		gi( b2Chain_GetSegmentCount( openChain ) );
		gi( n );
		for ( int i = 0; i < n; ++i )
		{
			PSHAPEID( segs[i] );
			pmaterial( b2Chain_GetSurfaceMaterial( openChain, i ) );
		}
		printf( ")\n" );
		getters( "segment", segs[0] );
		getters( "segment", segs[4] );
		n = b2Chain_GetSegments( loopChain, segs, 2 );
		printf( "(:chain :loop" );
		gi( b2Chain_GetSegmentCount( loopChain ) );
		gi( n );
		for ( int i = 0; i < n; ++i )
			PSHAPEID( segs[i] );
		printf( ")\n" );
		getters( "loop-segment", segs[1] );
	}

	// s3 was created without updateBodyMass: the step asserts the mass is
	// not dirty (b2FinalizeBodiesTask), so apply it first.
	b2Body_UpdateMassFromShapes( bodyA );

	// One step: proxies move, pairs and sensor overlaps are found.
	b2World_Step( worldId, 1.0f / 60.0f, 4 );
	dump( world, "stepped" );
	contacts( "stepped", s6 );
	contacts( "stepped", s0 );
	sensorData( "stepped", s7 );
	sensorData( "stepped", s1 );
	getters( "stepped", s6 );

	// Setters
	b2Shape_SetDensity( s0, 5.0f, true );
	b2Shape_SetDensity( s2, 1.5f, false );
	b2Shape_SetDensity( s3, 3.0f, true ); // unchanged density: early out
	b2Shape_SetFriction( s6, 0.9f );
	b2Shape_SetRestitution( s6, 0.2f );
	b2Shape_SetUserMaterial( s4, 42 );
	{
		b2SurfaceMaterial m = b2DefaultSurfaceMaterial();
		m.friction = 0.75f;
		m.restitution = 0.125f;
		m.rollingResistance = 0.5f;
		m.tangentSpeed = -2.0f;
		m.userMaterialId = 99;
		m.customColor = 0x123456;
		b2Shape_SetSurfaceMaterial( s5, &m );
		b2Chain_SetSurfaceMaterial( openChain, &m, 2 );
		m.userMaterialId = 98;
		b2Chain_SetAllSurfaceMaterials( loopChain, &m );
	}
	{
		b2Filter f = b2DefaultFilter();
		f.categoryBits = 8;
		f.maskBits = 0xff;
		f.groupIndex = 3;
		b2Shape_SetFilter( s6, f );
		b2Shape_SetFilter( s0, b2Shape_GetFilter( s0 ) ); // unchanged: early out
	}
	b2Shape_EnableSensorEvents( s0, true );
	b2Shape_EnableContactEvents( s2, false );
	b2Shape_EnablePreSolveEvents( s6, true );
	b2Shape_EnableHitEvents( s6, true );
	dump( world, "set-properties" );
	for ( int i = 0; i < 8; ++i )
		getters( "set-properties", all[i] );

	{
		b2Circle c = { { -0.25f, 0.5f }, 0.3f };
		b2Shape_SetCircle( s0, &c );
		b2Capsule k = { { 0.0f, -1.0f }, { 0.0f, 1.0f }, 0.5f };
		b2Shape_SetCapsule( s2, &k ); // polygon to capsule
		b2Segment g = { { -1.0f, 0.0f }, { 1.0f, 0.25f } };
		b2Shape_SetSegment( s5, &g ); // circle to segment
		b2Polygon p = b2MakeOffsetBox( 0.6f, 0.2f, (b2Vec2){ 0.1f, 0.2f }, b2MakeRot( -0.4f ) );
		b2Shape_SetPolygon( s3, &p );
		b2ChainSegment cs = { { -4.0f, -0.5f }, { { -3.0f, -0.5f }, { 3.0f, 0.5f } }, { 4.0f, 0.5f }, B2_NULL_INDEX };
		b2Shape_SetChainSegment( s4, &cs );
	}
	dump( world, "set-geometry" );
	for ( int i = 0; i < 8; ++i )
		getters( "set-geometry", all[i] );

	b2World_Step( worldId, 1.0f / 60.0f, 4 );
	dump( world, "stepped2" );

	// Destruction in mixed orders
	b2DestroyShape( s1, true );		// sensor
	b2DestroyShape( s0, false );	// head of A's list
	b2DestroyChain( loopChain );	// head of B's chain list
	dump( world, "destroyed1" );

	sd = b2DefaultShapeDef();
	b2Circle late = { { 0.0f, 0.0f }, 0.2f };
	b2ShapeId s8 = b2CreateCircleShape( bodyA, &sd, &late ); // reuses a freed id
	getters( "recreated", s8 );
	b2ChainId again = b2CreateChain( bodyC, &cd );
	printf( "(:chain :again" );
	pid( again.index1, again.world0, again.generation );
	printf( ")\n" );
	dump( world, "recreated" );

	b2DestroyChain( openChain );
	b2DestroyShape( s6, true ); // with contacts gone, dynamic
	b2DestroyShape( s7, true ); // static sensor
	b2DestroyShape( s3, true );
	b2DestroyChain( again );
	dump( world, "destroyed2" );

	b2DestroyWorld( worldId );
	return 0;
}
