// Integration scenes: whole worlds built through the public API and stepped.
// For each scene this prints ONE form
//
//   (:scene NAME :dt DT :substeps N :steps STEPS :uses-joints BOOL
//    :world-def (...plist...)
//    :bodies ((:at-step K :def (...) :shapes (...) :chain (...|nil)) ...)
//    :joints ((:kind :revolute|:distance :body-a I :body-b J :def (...)) ...)
//    :frames ((STEP :contacts C :awake-contacts A :islands I :awake (BODY-ID ...)
//              :bodies ((px py c s vx vy w awake) ...)) ...))
//
// Every def is printed with all its fields (plist keys are the Lisp slot
// names), so the Lisp test (tests/scenes.lisp) builds exactly the same world
// from this printout. A body with :at-step K > 0 is created just before step K.
// Frame 0 is the state after creation; frame K the state after step K. Bodies
// are listed in creation order; :awake lists the awake set's body sims (body
// ids, 0-based) in array order.
#include "golden.h"

#include "box2d/box2d.h"
#include "box2d/math_functions.h"

#include "body.h"
#include "physics_world.h"
#include "solver_set.h"

#include <string.h>

// ------------------------------------------------------------------ printing

static void kf( const char* k, float x ) { printf( " :%s", k ); gf( x ); }
static void ki( const char* k, long long x ) { printf( " :%s", k ); gi( x ); }
static void ku( const char* k, unsigned long long x ) { printf( " :%s %llu", k, x ); }
static void kb( const char* k, int x ) { printf( " :%s", k ); gb( x ); }
static void kv( const char* k, b2Vec2 v ) { printf( " :%s (", k ); gf( v.x ); gf( v.y ); printf( ")" ); }
static void kp( const char* k, b2Pos p ) { printf( " :%s (", k ); gd( p.x ); gd( p.y ); printf( ")" ); }
static void kr( const char* k, b2Rot q ) { printf( " :%s (", k ); gf( q.c ); gf( q.s ); printf( ")" ); }
static void kx( const char* k, b2Transform t )
{
	printf( " :%s (", k );
	gf( t.p.x ); gf( t.p.y ); gf( t.q.c ); gf( t.q.s );
	printf( ")" );
}

static void print_material( const char* k, b2SurfaceMaterial m )
{
	printf( " :%s (", k );
	kf( "friction", m.friction );
	kf( "restitution", m.restitution );
	kf( "rolling-resistance", m.rollingResistance );
	kf( "tangent-speed", m.tangentSpeed );
	ku( "user-material-id", m.userMaterialId );
	ku( "custom-color", m.customColor );
	printf( ")" );
}

static void print_filter( const char* k, b2Filter f )
{
	printf( " :%s (", k );
	ku( "category-bits", f.categoryBits );
	ku( "mask-bits", f.maskBits );
	ki( "group-index", f.groupIndex );
	printf( ")" );
}

static void print_world_def( const b2WorldDef* d )
{
	printf( " :world-def (" );
	kv( "gravity", d->gravity );
	kf( "restitution-threshold", d->restitutionThreshold );
	ki( "restitution-iterations", d->restitutionIterations );
	kb( "enable-restitution-propagation", d->enableRestitutionPropagation );
	kf( "hit-event-threshold", d->hitEventThreshold );
	kf( "contact-hertz", d->contactHertz );
	kf( "contact-damping-ratio", d->contactDampingRatio );
	kf( "contact-speed", d->contactSpeed );
	kf( "maximum-linear-speed", d->maximumLinearSpeed );
	kb( "enable-sleep", d->enableSleep );
	kb( "enable-continuous", d->enableContinuous );
	ki( "worker-count", d->workerCount );
	printf( " :capacity (" );
	ki( "static-shape-count", d->capacity.staticShapeCount );
	ki( "dynamic-shape-count", d->capacity.dynamicShapeCount );
	ki( "static-body-count", d->capacity.staticBodyCount );
	ki( "dynamic-body-count", d->capacity.dynamicBodyCount );
	ki( "contact-count", d->capacity.contactCount );
	ki( "arena-byte-count", d->capacity.arenaByteCount );
	printf( ")" );
	ki( "internal-value", d->internalValue );
	printf( ")\n" );
}

static void print_body_def( const b2BodyDef* d )
{
	printf( " :def (" );
	ki( "type", d->type );
	kp( "position", d->position );
	kr( "rotation", d->rotation );
	kv( "linear-velocity", d->linearVelocity );
	kf( "angular-velocity", d->angularVelocity );
	kf( "linear-damping", d->linearDamping );
	kf( "angular-damping", d->angularDamping );
	kf( "gravity-scale", d->gravityScale );
	kf( "sleep-threshold", d->sleepThreshold );
	kf( "safety-factor", d->safetyFactor );
	kb( "fixed-rotation", d->fixedRotation );
	kb( "enable-sleep", d->enableSleep );
	kb( "is-awake", d->isAwake );
	kb( "is-bullet", d->isBullet );
	kb( "is-enabled", d->isEnabled );
	kb( "allow-fast-rotation", d->allowFastRotation );
	kb( "enable-contact-recycling", d->enableContactRecycling );
	ki( "internal-value", d->internalValue );
	printf( ")" );
}

static void print_shape_def( const b2ShapeDef* d )
{
	printf( " :def (" );
	print_material( "material", d->material );
	kf( "density", d->density );
	print_filter( "filter", d->filter );
	kb( "enable-custom-filtering", d->enableCustomFiltering );
	kb( "is-sensor", d->isSensor );
	kb( "enable-sensor-events", d->enableSensorEvents );
	kb( "enable-contact-events", d->enableContactEvents );
	kb( "enable-hit-events", d->enableHitEvents );
	kb( "enable-pre-solve-events", d->enablePreSolveEvents );
	kb( "invoke-contact-creation", d->invokeContactCreation );
	kb( "update-body-mass", d->updateBodyMass );
	ki( "internal-value", d->internalValue );
	printf( ")" );
}

static void print_joint_base( const b2JointDef* d )
{
	kx( "local-frame-a", d->localFrameA );
	kx( "local-frame-b", d->localFrameB );
	kf( "force-threshold", d->forceThreshold );
	kf( "torque-threshold", d->torqueThreshold );
	kf( "constraint-hertz", d->constraintHertz );
	kf( "constraint-damping-ratio", d->constraintDampingRatio );
	kf( "draw-scale", d->drawScale );
	kb( "collide-connected", d->collideConnected );
}

// ------------------------------------------------------------------ scene description

enum { SHAPE_POLYGON, SHAPE_CIRCLE, SHAPE_CAPSULE, SHAPE_SEGMENT };
enum { JOINT_REVOLUTE, JOINT_DISTANCE };

typedef struct SceneShape
{
	int kind;
	b2ShapeDef def;
	b2Polygon polygon;
	b2Circle circle;
	b2Capsule capsule;
	b2Segment segment;
} SceneShape;

#define MAX_SHAPES 4
#define MAX_POINTS 64
#define MAX_BODIES 128
#define MAX_JOINTS 16

typedef struct SceneBody
{
	int atStep;
	b2BodyDef def;
	int shapeCount;
	SceneShape shapes[MAX_SHAPES];
	int hasChain;
	b2ChainDef chain;
	b2Vec2 points[MAX_POINTS];
	b2SurfaceMaterial material;
	b2BodyId id;
} SceneBody;

typedef struct SceneJoint
{
	int kind;
	int bodyA, bodyB;
	b2RevoluteJointDef revolute;
	b2DistanceJointDef distance;
} SceneJoint;

typedef struct Scene
{
	const char* name;
	float dt;
	int substeps;
	int steps;
	b2WorldDef worldDef;
	int bodyCount;
	SceneBody bodies[MAX_BODIES];
	int jointCount;
	SceneJoint joints[MAX_JOINTS];
} Scene;

static Scene g_scene;

static Scene* begin_scene( const char* name, int steps )
{
	Scene* s = &g_scene;
	memset( s, 0, sizeof *s );
	s->name = name;
	s->dt = 1.0f / 60.0f;
	s->substeps = 4;
	s->steps = steps;
	s->worldDef = b2DefaultWorldDef();
	return s;
}

static SceneBody* add_body( Scene* s, int atStep, b2BodyType type, double x, double y, float angle )
{
	SceneBody* b = s->bodies + s->bodyCount++;
	b->atStep = atStep;
	b->def = b2DefaultBodyDef();
	b->def.type = type;
	b->def.position = (b2Pos){ x, y };
	b->def.rotation = b2MakeRot( angle );
	return b;
}

static SceneShape* add_shape( SceneBody* b, int kind )
{
	SceneShape* sh = b->shapes + b->shapeCount++;
	sh->kind = kind;
	sh->def = b2DefaultShapeDef();
	return sh;
}

static void add_polygon( SceneBody* b, b2Polygon p, float density, float friction )
{
	SceneShape* sh = add_shape( b, SHAPE_POLYGON );
	sh->polygon = p;
	sh->def.density = density;
	sh->def.material.friction = friction;
}

static void add_circle( SceneBody* b, b2Vec2 c, float r, float density )
{
	SceneShape* sh = add_shape( b, SHAPE_CIRCLE );
	sh->circle = (b2Circle){ c, r };
	sh->def.density = density;
}

static void add_capsule( SceneBody* b, b2Vec2 c1, b2Vec2 c2, float r, float density )
{
	SceneShape* sh = add_shape( b, SHAPE_CAPSULE );
	sh->capsule = (b2Capsule){ c1, c2, r };
	sh->def.density = density;
}

static void add_segment( SceneBody* b, b2Vec2 p1, b2Vec2 p2 )
{
	SceneShape* sh = add_shape( b, SHAPE_SEGMENT );
	sh->segment = (b2Segment){ p1, p2 };
}

// ------------------------------------------------------------------ running

static void print_scene_body( const SceneBody* b )
{
	printf( "  (:at-step %d", b->atStep );
	print_body_def( &b->def );
	printf( "\n   :shapes (" );
	for ( int i = 0; i < b->shapeCount; ++i )
	{
		const SceneShape* sh = b->shapes + i;
		printf( "\n    (" );
		switch ( sh->kind )
		{
			case SHAPE_POLYGON:
			{
				const b2Polygon* p = &sh->polygon;
				printf( ":kind :polygon :geometry (:vertices (" );
				for ( int k = 0; k < p->count; ++k )
				{
					printf( "(" ); gf( p->vertices[k].x ); gf( p->vertices[k].y ); printf( ")" );
				}
				printf( ") :normals (" );
				for ( int k = 0; k < p->count; ++k )
				{
					printf( "(" ); gf( p->normals[k].x ); gf( p->normals[k].y ); printf( ")" );
				}
				printf( ")" );
				kv( "centroid", p->centroid );
				kf( "radius", p->radius );
				ki( "count", p->count );
				printf( ")" );
			}
			break;
			case SHAPE_CIRCLE:
				printf( ":kind :circle :geometry (" );
				kv( "center", sh->circle.center );
				kf( "radius", sh->circle.radius );
				printf( ")" );
				break;
			case SHAPE_CAPSULE:
				printf( ":kind :capsule :geometry (" );
				kv( "center1", sh->capsule.center1 );
				kv( "center2", sh->capsule.center2 );
				kf( "radius", sh->capsule.radius );
				printf( ")" );
				break;
			case SHAPE_SEGMENT:
				printf( ":kind :segment :geometry (" );
				kv( "point1", sh->segment.point1 );
				kv( "point2", sh->segment.point2 );
				printf( ")" );
				break;
		}
		print_shape_def( &sh->def );
		printf( ")" );
	}
	printf( ")\n   :chain " );
	if ( b->hasChain )
	{
		const b2ChainDef* c = &b->chain;
		printf( "(:points (" );
		for ( int k = 0; k < c->pointCount; ++k )
		{
			printf( "(" ); gf( c->points[k].x ); gf( c->points[k].y ); printf( ")" );
		}
		printf( ")" );
		ki( "point-count", c->pointCount );
		kv( "ghost1", c->ghost1 );
		kv( "ghost2", c->ghost2 );
		printf( " :materials (" );
		for ( int k = 0; k < c->materialCount; ++k )
		{
			print_material( "m", c->materials[k] );
		}
		printf( ")" );
		ki( "material-count", c->materialCount );
		print_filter( "filter", c->filter );
		kb( "is-loop", c->isLoop );
		kb( "enable-sensor-events", c->enableSensorEvents );
		ki( "internal-value", c->internalValue );
		printf( ")" );
	}
	else
	{
		printf( "nil" );
	}
	printf( ")\n" );
}

static void print_scene_joint( const SceneJoint* j )
{
	printf( "  (:kind %s :body-a %d :body-b %d :def (", j->kind == JOINT_REVOLUTE ? ":revolute" : ":distance",
			j->bodyA, j->bodyB );
	if ( j->kind == JOINT_REVOLUTE )
	{
		const b2RevoluteJointDef* d = &j->revolute;
		print_joint_base( &d->base );
		kf( "target-angle", d->targetAngle );
		kb( "enable-spring", d->enableSpring );
		kf( "hertz", d->hertz );
		kf( "damping-ratio", d->dampingRatio );
		kf( "max-spring-torque", d->maxSpringTorque );
		kb( "enable-limit", d->enableLimit );
		kf( "lower-angle", d->lowerAngle );
		kf( "upper-angle", d->upperAngle );
		kb( "enable-motor", d->enableMotor );
		kf( "max-motor-torque", d->maxMotorTorque );
		kf( "motor-speed", d->motorSpeed );
		ki( "internal-value", d->internalValue );
	}
	else
	{
		const b2DistanceJointDef* d = &j->distance;
		print_joint_base( &d->base );
		kf( "length", d->length );
		kb( "enable-spring", d->enableSpring );
		kf( "lower-spring-force", d->lowerSpringForce );
		kf( "upper-spring-force", d->upperSpringForce );
		kf( "hertz", d->hertz );
		kf( "damping-ratio", d->dampingRatio );
		kb( "enable-limit", d->enableLimit );
		kf( "min-length", d->minLength );
		kf( "max-length", d->maxLength );
		kb( "enable-motor", d->enableMotor );
		kf( "max-motor-force", d->maxMotorForce );
		kf( "motor-speed", d->motorSpeed );
		ki( "internal-value", d->internalValue );
	}
	printf( "))\n" );
}

static void create_scene_body( b2WorldId worldId, SceneBody* b )
{
	b->id = b2CreateBody( worldId, &b->def );
	for ( int i = 0; i < b->shapeCount; ++i )
	{
		SceneShape* sh = b->shapes + i;
		switch ( sh->kind )
		{
			case SHAPE_POLYGON:
				b2CreatePolygonShape( b->id, &sh->def, &sh->polygon );
				break;
			case SHAPE_CIRCLE:
				b2CreateCircleShape( b->id, &sh->def, &sh->circle );
				break;
			case SHAPE_CAPSULE:
				b2CreateCapsuleShape( b->id, &sh->def, &sh->capsule );
				break;
			case SHAPE_SEGMENT:
				b2CreateSegmentShape( b->id, &sh->def, &sh->segment );
				break;
		}
	}
	if ( b->hasChain )
	{
		b2CreateChain( b->id, &b->chain );
	}
}

static void print_frame( b2WorldId worldId, int step )
{
	Scene* s = &g_scene;
	b2Counters counters = b2World_GetCounters( worldId );
	printf( "  (%d :contacts %d :awake-contacts %d :islands %d :awake (", step, counters.contactCount,
			counters.awakeContactCount, counters.islandCount );
	b2World* world = b2GetWorldFromId( worldId );
	b2SolverSet* awake = world->solverSets.data + b2_awakeSet;
	for ( int i = 0; i < awake->bodySims.count; ++i )
	{
		gi( awake->bodySims.data[i].bodyId );
	}
	printf( ")\n   :bodies (" );
	for ( int i = 0; i < s->bodyCount; ++i )
	{
		SceneBody* b = s->bodies + i;
		if ( b->atStep > step )
		{
			printf( " nil" );
			continue;
		}
		b2Pos p = b2Body_GetPosition( b->id );
		b2Rot q = b2Body_GetRotation( b->id );
		b2Vec2 v = b2Body_GetLinearVelocity( b->id );
		float w = b2Body_GetAngularVelocity( b->id );
		printf( "\n    (" );
		gd( p.x ); gd( p.y ); gf( q.c ); gf( q.s ); gf( v.x ); gf( v.y ); gf( w );
		gb( b2Body_IsAwake( b->id ) );
		printf( ")" );
	}
	printf( "))\n" );
}

static void run_scene( int withJoints )
{
	Scene* s = &g_scene;
	printf( "(:scene \"%s\"", s->name );
	kf( "dt", s->dt );
	ki( "substeps", s->substeps );
	ki( "steps", s->steps );
	kb( "uses-joints", withJoints );
	printf( "\n" );
	print_world_def( &s->worldDef );
	printf( " :bodies (\n" );
	for ( int i = 0; i < s->bodyCount; ++i )
	{
		print_scene_body( s->bodies + i );
	}
	printf( " )\n :joints (\n" );
	for ( int i = 0; i < s->jointCount; ++i )
	{
		print_scene_joint( s->joints + i );
	}
	printf( " )\n :frames (\n" );

	b2WorldId worldId = b2CreateWorld( &s->worldDef );
	for ( int i = 0; i < s->bodyCount; ++i )
	{
		if ( s->bodies[i].atStep == 0 )
		{
			create_scene_body( worldId, s->bodies + i );
		}
	}
	for ( int i = 0; i < s->jointCount; ++i )
	{
		SceneJoint* j = s->joints + i;
		if ( j->kind == JOINT_REVOLUTE )
		{
			j->revolute.base.bodyIdA = s->bodies[j->bodyA].id;
			j->revolute.base.bodyIdB = s->bodies[j->bodyB].id;
			b2CreateRevoluteJoint( worldId, &j->revolute );
		}
		else
		{
			j->distance.base.bodyIdA = s->bodies[j->bodyA].id;
			j->distance.base.bodyIdB = s->bodies[j->bodyB].id;
			b2CreateDistanceJoint( worldId, &j->distance );
		}
	}

	print_frame( worldId, 0 );
	for ( int step = 1; step <= s->steps; ++step )
	{
		for ( int i = 0; i < s->bodyCount; ++i )
		{
			if ( s->bodies[i].atStep == step )
			{
				create_scene_body( worldId, s->bodies + i );
			}
		}
		b2World_Step( worldId, s->dt, s->substeps );
		print_frame( worldId, step );
	}
	printf( " ))\n" );
	b2DestroyWorld( worldId );
}

// ------------------------------------------------------------------ the scenes

static void ground_box( Scene* s, double x, double y, float hw, float hh )
{
	SceneBody* g = add_body( s, 0, b2_staticBody, x, y, 0.0f );
	add_polygon( g, b2MakeBox( hw, hh ), 0.0f, 0.6f );
}

// (1) a single box falling onto ground
static void scene_single_box( void )
{
	Scene* s = begin_scene( "single-box", 120 );
	ground_box( s, 0.0, -1.0, 20.0f, 1.0f );
	SceneBody* b = add_body( s, 0, b2_dynamicBody, 0.0, 4.0, 0.25f );
	add_polygon( b, b2MakeBox( 0.5f, 0.5f ), 1.0f, 0.6f );
	run_scene( 0 );
}

// (2) a 10-high box stack
static void scene_stack( void )
{
	Scene* s = begin_scene( "stack", 120 );
	ground_box( s, 0.0, -1.0, 20.0f, 1.0f );
	for ( int i = 0; i < 10; ++i )
	{
		SceneBody* b = add_body( s, 0, b2_dynamicBody, 0.01 * ( i % 3 ), 0.5 + 1.0 * i, 0.0f );
		add_polygon( b, b2MakeBox( 0.5f, 0.5f ), 1.0f, 0.6f );
	}
	run_scene( 0 );
}

// (3) a pyramid of 55 boxes
static void scene_pyramid( void )
{
	Scene* s = begin_scene( "pyramid", 120 );
	ground_box( s, 0.0, -1.0, 30.0f, 1.0f );
	int baseCount = 10;
	float h = 0.5f;
	for ( int row = 0; row < baseCount; ++row )
	{
		for ( int col = 0; col < baseCount - row; ++col )
		{
			double x = ( col - 0.5 * ( baseCount - row - 1 ) ) * 2.0 * h;
			double y = h + row * 2.0 * h;
			SceneBody* b = add_body( s, 0, b2_dynamicBody, x, y, 0.0f );
			add_polygon( b, b2MakeSquare( h ), 1.0f, 0.6f );
		}
	}
	run_scene( 0 );
}

// (4) mixed circles, capsules, rounded and offset polygons in a container of segments
static void scene_mixed( void )
{
	Scene* s = begin_scene( "mixed", 120 );
	SceneBody* g = add_body( s, 0, b2_staticBody, 0.0, 0.0, 0.0f );
	add_segment( g, (b2Vec2){ -8.0f, 0.0f }, (b2Vec2){ 8.0f, 0.0f } );
	add_segment( g, (b2Vec2){ -8.0f, 0.0f }, (b2Vec2){ -8.0f, 12.0f } );
	add_segment( g, (b2Vec2){ 8.0f, 0.0f }, (b2Vec2){ 8.0f, 12.0f } );
	add_polygon( g, b2MakeOffsetBox( 1.0f, 0.25f, (b2Vec2){ 0.0f, 3.0f }, b2MakeRot( 0.3f ) ), 0.0f, 0.6f );

	int n = 0;
	for ( int row = 0; row < 4; ++row )
	{
		for ( int col = 0; col < 6; ++col )
		{
			double x = -5.0 + 2.0 * col + 0.1 * row;
			double y = 5.0 + 1.5 * row;
			SceneBody* b = add_body( s, 0, b2_dynamicBody, x, y, 0.1f * n );
			switch ( n % 4 )
			{
				case 0:
					add_circle( b, (b2Vec2){ 0.0f, 0.0f }, 0.5f, 1.0f );
					b->shapes[0].def.material.restitution = 0.3f;
					break;
				case 1:
					add_capsule( b, (b2Vec2){ -0.4f, 0.0f }, (b2Vec2){ 0.4f, 0.0f }, 0.25f, 1.5f );
					b->shapes[0].def.material.rollingResistance = 0.1f;
					break;
				case 2:
					add_polygon( b, b2MakeRoundedBox( 0.4f, 0.3f, 0.1f ), 2.0f, 0.4f );
					break;
				case 3:
					add_polygon( b, b2MakeOffsetBox( 0.3f, 0.5f, (b2Vec2){ 0.2f, 0.0f }, b2MakeRot( 0.5f ) ), 1.0f,
								 0.8f );
					add_circle( b, (b2Vec2){ -0.3f, 0.2f }, 0.2f, 1.0f );
					break;
			}
			n += 1;
		}
	}
	// a fast bullet
	SceneBody* bullet = add_body( s, 0, b2_dynamicBody, -6.0, 2.0, 0.0f );
	bullet->def.isBullet = true;
	bullet->def.linearVelocity = (b2Vec2){ 60.0f, -5.0f };
	add_circle( bullet, (b2Vec2){ 0.0f, 0.0f }, 0.15f, 4.0f );
	run_scene( 0 );
}

// (5) chain shape terrain with rolling circles
static void scene_chain( void )
{
	Scene* s = begin_scene( "chain", 120 );
	SceneBody* g = add_body( s, 0, b2_staticBody, 0.0, 0.0, 0.0f );
	g->hasChain = 1;
	int count = 24;
	for ( int i = 0; i < count; ++i )
	{
		float x = -12.0f + 1.0f * i;
		g->points[i] = (b2Vec2){ x, 0.5f * sinf( 0.5f * x ) - 0.02f * x * x };
	}
	g->chain = b2DefaultChainDef();
	g->chain.points = g->points;
	g->chain.pointCount = count;
	g->chain.ghost1 = (b2Vec2){ -13.0f, g->points[0].y + 1.0f };
	g->chain.ghost2 = (b2Vec2){ 12.0f, g->points[count - 1].y + 1.0f };
	g->material = b2DefaultSurfaceMaterial();
	g->material.friction = 0.7f;
	g->chain.materials = &g->material;
	g->chain.materialCount = 1;

	for ( int i = 0; i < 6; ++i )
	{
		SceneBody* b = add_body( s, 0, b2_dynamicBody, -9.0 + 3.0 * i, 4.0 + 0.5 * i, 0.0f );
		add_circle( b, (b2Vec2){ 0.0f, 0.0f }, 0.4f + 0.05f * i, 1.0f );
		b->def.angularVelocity = -2.0f;
	}
	SceneBody* c = add_body( s, 0, b2_dynamicBody, 2.0, 6.0, 0.7f );
	add_capsule( c, (b2Vec2){ -0.5f, 0.0f }, (b2Vec2){ 0.5f, 0.0f }, 0.3f, 1.0f );
	SceneBody* p = add_body( s, 0, b2_dynamicBody, -3.0, 7.0, -0.4f );
	add_polygon( p, b2MakeBox( 0.6f, 0.3f ), 1.0f, 0.6f );
	run_scene( 0 );
}

// (6) bodies far from the origin: double positions
static void scene_far( void )
{
	Scene* s = begin_scene( "far", 120 );
	double ox = 1.0e6, oy = -1.0e6;
	ground_box( s, ox, oy - 1.0, 20.0f, 1.0f );
	for ( int i = 0; i < 5; ++i )
	{
		SceneBody* b = add_body( s, 0, b2_dynamicBody, ox + 0.02 * i, oy + 0.5 + 1.0 * i, 0.0f );
		add_polygon( b, b2MakeBox( 0.5f, 0.5f ), 1.0f, 0.6f );
	}
	SceneBody* c = add_body( s, 0, b2_dynamicBody, ox + 3.0, oy + 3.0, 0.0f );
	add_circle( c, (b2Vec2){ 0.0f, 0.0f }, 0.5f, 1.0f );
	c->def.linearVelocity = (b2Vec2){ -2.0f, 0.0f };
	run_scene( 0 );
}

// (7) a scene that goes to sleep and is woken by a new body
static void scene_sleep( void )
{
	Scene* s = begin_scene( "sleep", 240 );
	ground_box( s, 0.0, -1.0, 20.0f, 1.0f );
	for ( int i = 0; i < 3; ++i )
	{
		SceneBody* b = add_body( s, 0, b2_dynamicBody, -2.0 + 2.0 * i, 0.5, 0.0f );
		add_polygon( b, b2MakeBox( 0.5f, 0.5f ), 1.0f, 0.6f );
	}
	SceneBody* top = add_body( s, 0, b2_dynamicBody, 0.0, 1.5, 0.0f );
	add_polygon( top, b2MakeBox( 0.5f, 0.5f ), 1.0f, 0.6f );
	// dropped onto the sleeping pile
	SceneBody* drop = add_body( s, 120, b2_dynamicBody, 0.2, 5.0, 0.0f );
	add_polygon( drop, b2MakeBox( 0.5f, 0.5f ), 1.0f, 0.6f );
	run_scene( 0 );
}

// (8) joints: a pendulum chain on revolute joints and a distance joint
static void scene_joints( void )
{
	Scene* s = begin_scene( "joints", 120 );
	ground_box( s, 0.0, -1.0, 20.0f, 1.0f );
	SceneBody* anchor = add_body( s, 0, b2_staticBody, 0.0, 10.0, 0.0f );
	add_polygon( anchor, b2MakeBox( 0.2f, 0.2f ), 0.0f, 0.6f );
	int anchorIndex = s->bodyCount - 1;
	int prev = anchorIndex;
	for ( int i = 0; i < 5; ++i )
	{
		SceneBody* b = add_body( s, 0, b2_dynamicBody, 0.5 + 1.0 * i, 10.0, 0.0f );
		add_capsule( b, (b2Vec2){ -0.5f, 0.0f }, (b2Vec2){ 0.5f, 0.0f }, 0.125f, 1.0f );
		SceneJoint* j = s->joints + s->jointCount++;
		j->kind = JOINT_REVOLUTE;
		j->bodyA = prev;
		j->bodyB = s->bodyCount - 1;
		j->revolute = b2DefaultRevoluteJointDef();
		j->revolute.base.localFrameA.p = i == 0 ? (b2Vec2){ 0.0f, 0.0f } : (b2Vec2){ 0.5f, 0.0f };
		j->revolute.base.localFrameB.p = (b2Vec2){ -0.5f, 0.0f };
		prev = s->bodyCount - 1;
	}
	SceneBody* box = add_body( s, 0, b2_dynamicBody, 4.0, 3.0, 0.0f );
	add_polygon( box, b2MakeBox( 0.5f, 0.5f ), 1.0f, 0.6f );
	SceneJoint* d = s->joints + s->jointCount++;
	d->kind = JOINT_DISTANCE;
	d->bodyA = prev;
	d->bodyB = s->bodyCount - 1;
	d->distance = b2DefaultDistanceJointDef();
	d->distance.length = 2.0f;
	d->distance.enableSpring = true;
	d->distance.hertz = 2.0f;
	d->distance.dampingRatio = 0.5f;
	run_scene( 1 );
}

int main( void )
{
	scene_single_box();
	scene_stack();
	scene_pyramid();
	scene_mixed();
	scene_chain();
	scene_far();
	scene_sleep();
	scene_joints();
	return 0;
}
